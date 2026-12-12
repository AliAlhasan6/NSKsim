#!/usr/bin/env python3
"""Run one B3 attempt: run_one.py --world-path worlds/gen/room_74.sdf --robot 0 --attempt 1.

Live operation requires Ali's package holds and SLAM_TOOLBOX_OVERLAY. All attempts
share a nonblocking lock. A terminal record is immutable; retry with the next
attempt number. runs.tsv indexes those records, including failed attempts.
"""
import argparse
from contextlib import contextmanager, redirect_stderr
import csv
import fcntl
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import xml.etree.ElementTree as ET

import build_offline as offline
import bag_overlap as bo
from run_runtime import ROOT, Runtime, digest
from stage_equiv import RH_GATES, rh_verdicts

sys.path.insert(0, str(ROOT/'experiments/gen'))
sys.path.insert(0, str(ROOT/'experiments/slam'))
from fit_world_transform import WELL_FIT_FLOOR

STAGES = ('preflight', 'simulator', 'recorder', 'explorer', 'stop', 'teardown',
          'seed', 'bag', 'health', 'strip', 'extfix', 'fit', 'coverage', 'graphs')
DEFECTS = {
    'D12_dispatch': r'escape #\d+/\d+ from inflation pocket',
    'D12_end': r'escape #\d+ END', 'D12_cap': r'\d+ consecutive inflation-pocket escapes',
    'D12_pose': 'pocket escape: could not read the pose',
    'D12_costmap': r'costmap diagnostic \(pocket escape\): could not read the costmap snapshots',
    'D12_verdict': 'Verdict: inflation pocket', 'D13_dispatch': r'goal #\d+ -> \(',
    'D13_end': r'goal #\d+ END frontier=', 'D14_audit': r'termination audit after \d+ goals',
    'D14_complete': 'no reachable frontiers remain .*exploration complete after',
    'D14_halted': 'exploration HALTED with', 'D14_defer': 'the planner condemned every candidate',
    'D15': r'precheck cand#.* -> INCONCLUSIVE error_code=0',
    'D16': r'precheck cand#(?=.* -> REACHABLE error_code=)(?=.*raw=254 LETHAL)',
    'D17': 'ran out of probe budget before it ran out of candidates',
}


class ToolFailure(RuntimeError):
    def __init__(self, role, code, path):
        super().__init__(f'{role} exited {code}; see {path}')
        self.code = code


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read(path):
    return path.read_text(errors='replace') if path.exists() else ''


def record_at(path):
    def number(token):
        value = float(token)
        require(math.isfinite(value), f'{path}: nonfinite JSON number {token}')
        return value
    return json.loads(path.read_bytes(), parse_float=number, parse_constant=number)


def coverage_pass(m):
    counts = [m[key] for key in ('reachable', 'free', 'occupied', 'unknown', 'off_map')]
    require(all(type(x) is int and x >= 0 for x in counts), 'invalid coverage counts')
    reachable, free, *_ = counts
    require(reachable > 0 and sum(counts[1:]) == reachable, 'invalid coverage denominator or sum')
    require(type(m['coverage']) in (int, float) and m['coverage'] == free / reachable,
            'coverage fraction disagrees with counts')
    return 100 * free >= 99 * reachable


def fit_score(path, replay, k, names, root, bag, truth_sha):
    fit = record_at(path)
    robot = fit['robots'][f'robot_{k}']
    require(fit['run'] == replay and robot['pgm'] == Path(names['pgm']).name
            and (root/fit['spawn_rev_corroborated_against']).resolve() == bag
            and robot['pgm_md5'] == hashlib.md5(Path(names['pgm']).read_bytes()).hexdigest()
            and fit['room']['truth_sha256'] == truth_sha
            and (root/robot['map_to_odom_path']).resolve() == Path(names['map_to_odom']),
            f'{path}: wrong fitter inputs')
    score, = [c['score'] for c in robot['conventions']['A']['analytic_candidates']
              if c['label'] == 'world_T_odom o inverse(map_T_odom)']
    require(type(score) in (float, int) and 0 <= score <= 1, 'invalid analytic score')
    return score


def coverage_result(measurement, names, robot, world, root, truth_sha):
    require(measurement['robot'] == robot and measurement['replay'] == names['cutrun']
            and measurement['inputs']['truth']['sha256'] == truth_sha,
            'coverage names different inputs')
    for key, path in {'world': world, 'truth': world.with_suffix('.truth.json'),
                      'pgm': Path(names['pgm']), 'yaml': Path(names['yaml']),
                      'tf': Path(names['map_to_odom'])}.items():
        source = measurement['inputs'][key]
        require((root/source['path']).resolve() == path and
                source['sha256'] == digest(path.read_bytes()), f'coverage input mismatch: {key}')
    return coverage_pass(measurement)


def seed_draws(text):
    require(re.search(r'\[nsk_engine\]: Seed:\s+0\s*$', text, re.M), 'engine seed 0 missing')
    rows = sorted(tuple(map(int, row)) for row in re.findall(
        r'Initialised agent (\d+) \(dataset index (\d+), (\d+) nodes\)', text))
    require([a for a, _, _ in rows] == list(range(5)) and all(n > 0 for _, _, n in rows),
            'missing or duplicated engine draw')
    return [dict(agent=a, dataset_index=d, nodes=n) for a, d, n in rows]


def r3(text, k, spawn):
    number = r'([+-]?[0-9.]+)'
    logger = rf'\[truth_odom_tf_robot_{k}\]: '
    anchor = re.search(logger + rf'truth odometry for robot_{k}: [^\n]*anchor A = \('
                       + ', '.join([number]*3) + r' deg\)', text)
    first = re.search(logger + f'first transform: x={number} y={number} yaw={number} deg', text)
    if not (anchor and first):
        return False
    x, y, yaw = map(float, anchor.groups())
    dx, dy, angle = map(float, first.groups())
    require(math.dist((x, y), spawn) <= 0.0001 and abs(yaw) <= 0.0001, 'R3 truth anchor mismatch')
    require(math.hypot(dx, dy) <= 0.01 and abs(angle) <= 0.5, 'R3 first transform outside tolerance')
    return True


def atomic_text(path, text):
    tmp = path.with_suffix(path.suffix + '.tmp')
    with tmp.open('w') as stream:
        stream.write(text)
        stream.flush()
        os.fsync(stream.fileno())
    tmp.replace(path)


INDEX_COLUMNS = (
    'run', 'status', 'failed_stage', 'exit_code', 'attempt', 'robot', 'room_seed',
    'head', 'truth_sha256', 'package_sha256', 'sim_to_wall', 'record', 'bag', 'logs',
    'draws', 'explorer_outcome', 'defect_lines', 'fit_scores', 'coverage', 'graphs', 'stages',
)


def index_row(record):
    row = {}
    for key in INDEX_COLUMNS:
        value = record.get(key)
        if isinstance(value, (dict, list)):
            value = json.dumps(value, separators=(',', ':'))
        row[key] = '' if value is None else str(value)
    return row


def reserved_artifact(folder, maps, run):
    bag = folder/run
    if bag.exists():
        return bag
    for parent, pattern in ((folder, run + '_*'), (maps, run + '_*'), (folder.parent, '*_' + run + '_*')):
        path = next(parent.glob(pattern), None)
        if path is not None:
            return path
    return None


def index_records(folder, records):
    path = folder/'runs.tsv'
    old = read(path)
    names = set()
    if old:
        require(old.splitlines()[0].split('\t') == list(INDEX_COLUMNS), 'unexpected runs.tsv header')
        names = {row['run'] for row in csv.DictReader(io.StringIO(old), delimiter='\t')}
    buf = io.StringIO()
    writer = csv.DictWriter(buf, INDEX_COLUMNS, delimiter='\t', lineterminator='\n')
    if not old:
        writer.writeheader()
    for record in records:
        if record['run'] not in names:
            writer.writerow(index_row(record))
            names.add(record['run'])
    if buf.tell() and names:
        atomic_text(path, old + buf.getvalue())
    return names


class Attempt:
    def __init__(self, world, robot, number, root, runtime):
        self.world, self.k, self.rt = world, robot, runtime
        self.root = root
        self.logs = root/'experiments/logs'
        self.folder = self.logs/'b3'
        self.maps = root/'experiments/maps'
        self.prefix = f'b3_{world.stem}_a{number}'
        self.run = offline.run_name(self.prefix, robot)
        self.path = self.file('record.json')
        self.bag = self.folder/self.run
        self.live = []
        self.record = {
            'run': self.run, 'world': str(world), 'robot': robot, 'attempt': number,
            'owner': runtime.token, 'engine_seed': 0, 'bag': str(self.bag), 'record': self.path.name, 'logs': {},
            'stages': {s: {'status': 'pending', 'exit': None, 'wall_s': None} for s in STAGES},
            'status': 'running', 'failed_stage': None, 'exit_code': None, 'signals': runtime.signals,
            'fit_scores': {}, 'graphs': [], 'draws': None, 'coverage': None,
        }

    def file(self, suffix):
        return self.folder/f'{self.run}_{suffix}'

    def save(self):
        atomic_text(self.path, json.dumps(self.record, indent=2, allow_nan=False) + '\n')

    @contextmanager
    def stage(self, name):
        s = self.record['stages'][name]
        self.record['current_stage'] = name
        s.update(status='running', started_epoch=self.rt.now())
        self.save()
        start = self.rt.monotonic()
        already_interrupted = self.rt.interrupted
        try:
            yield
            if name != 'teardown' or not already_interrupted:
                self.cancel()
        except BaseException as exc:
            code = 130 if isinstance(exc, KeyboardInterrupt) else getattr(exc, 'code', 1)
            s.update(status='interrupted' if code == 130 else 'failed', exit=code, reason=str(exc))
            if self.record['failed_stage'] is None:
                self.record['failed_stage'] = name
            raise
        else:
            s.update(status='passed', exit=0)
        finally:
            s['wall_s'] = round(self.rt.monotonic() - start, 3)
            self.save()

    def cancel(self):
        if self.rt.interrupted:
            raise KeyboardInterrupt(f'interrupted by {self.rt.interrupted}')

    def start(self, role, argv, extra=None):
        log = self.file(role + '.log')
        command = [str(a) for a in argv]
        self.record['logs'][role] = str(log)
        self.record.setdefault('commands', {})[role] = command
        self.save()
        child = self.rt.start(role, command, log, extra)
        if role in ('sim', 'explore', 'record'):
            self.live.append(role)
        self.record.setdefault('leaders', {})[role] = child.pid
        self.save()
        return child

    def wait(self, test, timeout, why):
        end = self.rt.monotonic() + timeout
        while True:
            self.cancel()
            for role in self.live:
                require(self.rt.children[role].poll() is None, f'{role} exited before teardown')
            value = test()
            if value:
                return value
            left = end - self.rt.monotonic()
            require(left > 0, why)
            self.rt.sleep(min(1, left))

    def tool(self, role, argv, *, check=True, observe=None):
        self.cancel()
        p = self.start(role, argv)
        try:
            while p.poll() is None:
                if observe:
                    observe()
                self.cancel()
                self.rt.sleep(0.25)
            self.cancel()
        except BaseException:
            self.rt.stop(role)
            raise
        self.record.setdefault('tool_exits', {})[role] = p.returncode
        if check and p.returncode:
            raise ToolFailure(role, p.returncode, self.file(role + '.log'))
        return p.returncode

    def preflight(self):
        errors = io.StringIO()
        try:
            with redirect_stderr(errors):
                room = bo.load_room(self.world, require=('gw_box_face_totals',))
        except SystemExit as exc:
            raise ValueError(errors.getvalue().strip() or 'invalid SDF/truth pair') from exc
        self.record.update(room_seed=room.data['seed'], truth_sha256=room.truth_sha256,
                           world_sha256=room.world_sha256)
        self.spawn = room.spawns[self.k]
        require([w.get('name') for w in ET.parse(self.world).findall('world')] == [self.world.stem],
                'SDF world name disagrees with the run name')
        head, packages = self.rt.preflight(self.world)
        self.record.update(head=head, package_sha256=digest(packages.encode()))
        baseline = self.folder/'package_versions.tsv'
        if baseline.exists():
            require(baseline.read_text() == packages, 'installed package versions differ from first run')
        else:
            atomic_text(baseline, packages)

    def launch(self):
        rt, k = self.rt, self.k
        with self.stage('simulator'):
            self.start('sim', ['ros2', 'launch', 'nsk_swarm', 'swarm_sim.launch.py', 'headless:=true',
                               f'nav_robots:=[{k}]', f'truth_odom_robots:=[{k}]', 'seed:=0',
                               f'world_path:={self.world}', f'world_name:={self.world.stem}'])
            self.wait(lambda: r3(read(self.file('sim.log')), k, self.spawn), 120, 'R3 missing')
        with self.stage('recorder'):
            self.start('record', ['bash', 'experiments/slam/record_run.sh'],
                       {'RUN': self.run, 'EXPLORER': str(k)})
            def subscribed():
                topics = re.findall(r"Subscribed to topic '([^']+)'", read(self.file('record.log')))
                self.record['subscriptions_before_explore'] = len(set(topics))
                return len(set(topics)) >= 26
            self.wait(subscribed, 120, 'recorder did not subscribe to 26 topics')
        with self.stage('explorer'):
            start = rt.now()
            self.record['explorer_start_epoch'] = start
            self.start('explore', ['ros2', 'launch', 'nsk_swarm', 'explore.launch.py', f'robot_id:={k}',
                                   'scan_matching:=false', 'free_space_relay:=true'])
        with self.stage('stop'):
            def first_goal():
                m = re.search(rf'\[(\d+\.\d+)\] \[robot_{k}\.frontier_explorer\]: '
                              rf'\[robot_{k}\] goal #1 -> \(', read(self.file('explore.log')))
                if m:
                    stamp = float(m[1])
                    require(start <= stamp <= min(rt.now(), start + 300), 'first goal outside 300 s')
                    return stamp
            mark = self.wait(first_goal, max(0, start + 300 - rt.now()), 'no first goal within 300 s')
            stop = mark + 1230 / 0.90
            self.record.update(goal1_epoch=mark, stop_epoch=stop)
            self.wait(lambda: rt.now() >= stop, max(0, stop - rt.now()) + 1, 'stop deadline missed')

    def teardown(self):
        errors = []
        def flushed():
            return 'Recording stopped' in read(self.file('record.log')) and (self.bag/'metadata.yaml').is_file()
        for role in ('record', 'explore', 'sim'):
            if role in self.live:
                try:
                    self.rt.stop(role, flushed if role == 'record' else None)
                    if role == 'record':
                        require(flushed(), 'recorder flush requires Recording stopped and metadata.yaml')
                except Exception as exc:
                    errors.append(str(exc))
        self.live.clear()
        if left := self.rt.conflicts():
            errors.append(f'processes after teardown: {left}')
        try:
            self.record['draws'] = seed_draws(read(self.file('sim.log')))
        except ValueError as exc:
            self.record['seed_evidence_error'] = str(exc)
        text = read(self.file('explore.log'))
        self.record['defect_lines'] = {key: sum(bool(re.search(pat, line)) for line in text.splitlines())
                                       for key, pat in DEFECTS.items()}
        outcomes = [s for s in text.splitlines() if re.search(
            'exploration complete after|exploration HALTED|defer-(world|truncated|unanswered)', s)]
        self.record['explorer_outcome'] = outcomes[-1] if outcomes else 'no terminal outcome logged'
        require(not errors, '; '.join(errors))

    def cuts(self):
        return [offline.cut_names(self.prefix, self.k, c, self.folder, self.maps, self.logs)
                for c in offline.CUTS]

    def offline(self):
        k, world = str(self.k), str(self.world)
        common = ['--robot', k, '--world-path', world]
        raw = ['--bag', self.bag, *common]
        prefix_args = ['--prefix', self.prefix, '--folder', self.folder]
        py = self.root/'venv/bin/python'
        with self.stage('seed'):
            require(self.record['draws'], self.record.get('seed_evidence_error', 'missing seed evidence'))
            # A first K0 shakedown establishes the reference. K1 and subsequent
            # runs compare to the completed shakedowns; batch owns run ordering.
            shakedown = self.world.stem == 'room_knowledge' and self.k in (0, 1)
            self.record['seed_references'] = []
            for robot in (0, 1):
                paths = sorted(self.folder.glob(f'b3_room_knowledge_a[12]_k{robot}_record.json'))
                refs = [record_at(p) for p in paths if p != self.path]
                refs = [r for r in refs if r['status'] == 'complete']
                if not shakedown or robot < self.k:
                    require(refs, f'missing completed K{robot} shakedown seed reference')
                for ref in refs:
                    self.record['seed_references'].append(ref['run'])
                    require(ref['draws'] == self.record['draws'], f"engine draws differ from {ref['run']}")
        with self.stage('bag'):
            self.tool('bag_check', ['python3', offline.CHECK, *raw, '--min-sim', '1200'])
            text = read(self.file('bag_check.log'))
            verdicts = offline.check_verdicts(text)
            self.record['bag_verdicts'] = verdicts
            require(all(v == 'PASS' for v in verdicts.values()), f'bag checks: {verdicts}')
            m = re.search(r'mean RTF over window\s+([0-9.]+)', text)
            require(m and float(m[1]) > 0, 'missing or invalid sim-to-wall ratio')
            self.record['sim_to_wall'] = float(m[1])
        with self.stage('health'):
            baseline = self.logs/'b2maps/b2maps_e0_explore.log'
            advisory = ['--baseline-log', baseline] if baseline.is_file() else []
            self.tool('health', ['python3', 'experiments/analysis/run_health.py', *raw,
                                 '--log', self.file('explore.log'), *advisory, '--truth-tf', '--tf-rates',
                                 '--rig-lag', '--min-sim', '1200', '--save-map',
                                 self.maps/f'{self.run}_online_robot{k}'])
            gates, code = rh_verdicts(read(self.file('health.log')))
            self.record['health_verdicts'] = gates
            require(code == 0 and gates == dict.fromkeys(RH_GATES, 'PASS'), 'incomplete run-health gates')
        self.build_maps(raw, prefix_args)
        with self.stage('fit'):
            out = self.file('fits')
            out.mkdir()
            for cut, names in zip(offline.CUTS, self.cuts()):
                replay = names['cutrun']
                self.tool(f'fit_{cut}', [py, 'experiments/slam/fit_world_transform.py',
                                         *raw, '--run', replay, '--out-dir', out])
                path, = out.glob(f'world_fit_{replay}_*.json')
                score = fit_score(path, replay, k, names, self.root, self.bag, self.record['truth_sha256'])
                self.record['fit_scores'][cut] = {'score': score, 'file': str(path)}
            require(score >= WELL_FIT_FLOOR, f'cut1200 analytic score {score} below {WELL_FIT_FLOOR}')
        with self.stage('coverage'):
            self.tool('coverage', [py, 'experiments/analysis/room_coverage.py', *common,
                                   '--map', names['pgm'], '--tf-path', names['map_to_odom']])
            measurement = record_at(self.file('coverage.log'))
            passed = coverage_result(measurement, names, self.k, self.world, self.root,
                                     self.record['truth_sha256'])
            self.record['coverage'] = measurement
            require(passed, 'cut1200 coverage below 99 percent')
        with self.stage('graphs'):
            out = self.file('graphs')
            self.tool('graphs', [py, 'experiments/corpus/build_graphs.py', *common, *prefix_args, '--out', out])
            graph = record_at(out/'graphs.json')
            stems = [n['map_stem'] for n in self.cuts()]
            require(graph['run'] == self.run and [g['map'] for g in graph['graphs']] == stems,
                    'incomplete or mismatched four-cut graph record')
            walls = out/'graph_walls'
            validation_path, = walls.glob('_validation_*.json')
            require(out/graph['validation'] == validation_path, 'graph record links wrong validation')
            validation = record_at(validation_path)
            require(set(validation['per_map']) == set(stems)
                    and all({'A8', 'A9', 'A10', 'A11'} <= values.keys()
                            for values in validation['per_map'].values())
                    and validation['room']['truth_sha256'] == self.record['truth_sha256'],
                    'incomplete or mismatched graph validation')
            for g in graph['graphs']:
                path = out/'edges'/(g['map'] + '.json')
                require(path == out/g['edges'] and digest(path.read_bytes()) == g['sha256']
                        and record_at(path)['map'] == g['map'], f'{path}: edge record mismatch')
            self.record.update(graphs=graph['graphs'], graph_record=str(out/'graphs.json'))

    def build_maps(self, raw, prefix_args):
        # The builder interleaves strip/replay per cut. Its summary distinguishes a
        # strip failure from a replay failure, including D19's retry/ruling codes.
        path = Path(offline.summary_path(self.prefix, self.k, self.folder))
        self.record['build_record'] = str(path)
        stages = self.record['stages']
        active = 'strip'
        start = self.rt.monotonic()
        observed = None
        self.record['current_stage'] = active
        stages[active].update(status='running', wall_s=0.0)
        self.save()

        def progress():
            nonlocal active, observed, start
            if not path.is_file():
                return
            revision = path.stat().st_mtime_ns
            if revision == observed:
                return
            observed = revision
            cuts = record_at(path)['cuts']
            if not cuts:
                return
            cut = cuts[-1]
            phase = 'extfix' if cut['strip']['exit'] == 0 and Path(
                self.cuts()[offline.CUTS.index(cut['cut'])]['slamin'], 'metadata.yaml').is_file() else 'strip'
            if phase != active:
                stage = stages[active]
                stage.update(status='partial', wall_s=stage['wall_s'] + self.rt.monotonic() - start)
                active, start = phase, self.rt.monotonic()
                stage = stages[active]
                stage.update(status='running', wall_s=stage['wall_s'] or 0.0)
            self.record.update(build_cut=cut['cut'], current_stage=active)
            self.save()

        try:
            rc = self.tool('build', ['python3', 'experiments/corpus/build_offline.py', *raw,
                                    *prefix_args], check=False, observe=progress)
            progress()
            require(rc == 0, f'build_offline exited {rc}; see {path}')
            build = record_at(path)
            entries = build['cuts']
            require(build['run'] == self.run and build['exit_code'] == 0 and build['status'] == 'ok'
                    and [e['cut'] for e in entries] == list(offline.CUTS), 'incomplete offline build')
            for n, e in zip(self.cuts(), entries):
                active = 'strip'
                require(e['cutrun'] == n['cutrun'] and e['strip']['exit'] == 0
                        and Path(n['slamin'], 'metadata.yaml').is_file(), 'missing or failed strip')
                active = 'extfix'
                require(e['status'] == 'built' and all(offline.nonempty(n[key]) for key in
                        ('pgm', 'yaml', 'map_to_odom', 'params', 'slam_log')), 'missing extfix build')
            stages['strip'].update(status='passed', exit=0,
                                  wall_s=sum(e['strip']['wall_s'] for e in entries))
            stages['extfix'].update(status='passed', exit=0,
                                    wall_s=sum(a['wall_s'] for e in entries for a in e['attempts']))
        except BaseException as exc:
            self.record['failed_stage'] = active
            interrupted = isinstance(exc, KeyboardInterrupt)
            code = 130 if interrupted else self.record.get('tool_exits', {}).get('build') or 1
            stage = stages[active]
            stage.update(status='interrupted' if interrupted else 'failed', reason=str(exc), exit=code,
                         wall_s=(stage['wall_s'] or 0.0) + self.rt.monotonic() - start)
            raise
        finally:
            self.save()

    def execute(self):
        try:
            with self.stage('preflight'):
                self.record['head'] = subprocess.check_output(
                    ['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip()
                self.preflight()
            try:
                self.launch()
            finally:
                if self.live:
                    with self.stage('teardown'):
                        self.teardown()
            self.offline()
            self.record.update(status='complete', exit_code=0)
        except (KeyboardInterrupt, SystemExit, Exception) as exc:
            interrupted = isinstance(exc, KeyboardInterrupt) or bool(self.rt.interrupted)
            build_exit = self.record.get('tool_exits', {}).get('build')
            code = build_exit if build_exit in (offline.EXIT_THREE_FAILURES, offline.EXIT_LEFTOVER_SURVIVED) else 1
            self.record.update(status='interrupted' if interrupted else 'failed',
                               exit_code=130 if interrupted else code, reason=str(exc))
        self.save()
        index_records(self.folder, [self.record])
        return self.record['exit_code']


def main(argv=None, *, root=ROOT, runtime=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world-path', type=Path, required=True)
    parser.add_argument('--robot', type=int, required=True, choices=range(5))
    parser.add_argument('--attempt', type=int, required=True, choices=(1, 2))
    args = parser.parse_args(argv)
    world = (root/args.world_path).resolve()
    if world.parent != root/'worlds/gen' or not re.fullmatch(r'room_(?:knowledge|\d+)\.sdf', world.name):
        parser.error('expected a registered worlds/gen/room_<seed or knowledge>.sdf')
    rt = runtime or Runtime()
    a = Attempt(world, args.robot, args.attempt, root, rt)
    a.folder.mkdir(parents=True, exist_ok=True)
    with (a.folder/'.runner.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('another B3 attempt owns the runner lock', file=sys.stderr)
            return 2
        # Repair a journal left by power loss or SIGKILL before admitting a retry.
        reserved = index_records(a.folder, [])
        recovered = []
        for path in sorted(a.folder.glob('b3_*_record.json')):
            if path.name.removesuffix('_record.json') in reserved:
                continue
            old = record_at(path)
            if old['status'] == 'running':
                for name, stage in old['stages'].items():
                    if stage['status'] == 'running':
                        stage.update(status='interrupted', exit=130)
                        old['failed_stage'] = name
                # An uncatchable signal can orphan a launch or a nested replay.
                # Recover only processes carrying this attempt's unique environment token.
                old['recovery_signals'] = rt.recover(old)
                old.update(status='interrupted', exit_code=130, reason='runner exited before finalization',
                           failed_stage=old.get('failed_stage') or old.get('current_stage'))
                atomic_text(path, json.dumps(old, indent=2) + '\n')
            recovered.append(old)
        if recovered:
            reserved = index_records(a.folder, recovered)
        # A partial directory without a journal also reserves its run name.
        if a.run in reserved or reserved_artifact(a.folder, a.maps, a.run):
            print(f'attempt already exists: {a.run}', file=sys.stderr)
            return 2
        previous = {}
        def request_stop(sig, frame):
            rt.interrupted = signal.Signals(sig).name
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous[sig] = signal.signal(sig, request_stop)
        try:
            rc = a.execute()
            print(f'{a.run}: {a.record["status"]} ({a.path})')
            return rc
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)


if __name__ == '__main__':
    sys.exit(main())
