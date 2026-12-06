"""Offline exercises of the single-attempt CLI, with real child sessions and a virtual clock."""
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import sys
import time

import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT/'experiments/corpus'))
import run_one as one
import run_runtime as host


# Invoked in a new OS session for each command. The live stubs stay up until
# signalled; the engine's draw lines and recorder metadata only appear on INT.
LIVE = """
import os, signal, sys, time
from pathlib import Path
role, stamp, scenario, bag = sys.argv[1:]
def stop(sig, frame):
    if role == 'sim':
        print('[nsk_engine]: Seed: 0')
        for k in range(5):
            print(f'Initialised agent {k} (dataset index {900*k}, {20+k} nodes)')
    if role == 'record' and scenario != 'flush':
        (Path(bag)/'metadata.yaml').write_text('ok')
        print('Recording stopped')
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
if role == 'sim':
    print('[truth_odom_tf_robot_0]: truth odometry for robot_0: anchor A = (+0.8600, +0.2800, +0.0000 deg)')
    print('[truth_odom_tf_robot_0]: first transform: x=0 y=0 yaw=0 deg')
if role == 'record':
    Path(bag).mkdir()
    for i in range(25 if scenario == 'subscriptions' else 26):
        print(f"Subscribed to topic '/t{i}'")
if role == 'explore' and scenario != 'deadline':
    print(f'[{stamp}] [robot_0.frontier_explorer]: [robot_0] goal #1 -> (0, 0)')
    print('no reachable frontiers remain — exploration complete after 1 goals')
while True:
    signal.pause()
"""


class Rig(host.Runtime):
    def __init__(self, root, scenario, attempt=1):
        super().__init__()
        self.root, self.scenario = root, scenario
        self.epoch = 1000000.
        self.argv = {}
        self.env = dict(os.environ)
        self.folder = root/'experiments/logs/b3'
        prefix = f'b3_room_knowledge_a{attempt}'
        self.stem = prefix + '_k0'
        self.cut_names = [one.offline.cut_names(prefix, 0, c, self.folder,
                          root/'experiments/maps', self.folder.parent) for c in one.offline.CUTS]
        self.truth = host.digest((root/'worlds/gen/room_knowledge.truth.json').read_bytes())

    def now(self):
        return self.epoch

    monotonic = now

    def sleep(self, seconds):
        self.epoch += seconds
        # Let signal delivery and short-lived fixtures run on real OS time.
        if self.scenario == 'interrupt' and 'explore' in self.children and not self.interrupted:
            os.kill(os.getpid(), signal.SIGTERM)
        if 'explore' not in self.children or self.epoch < 1000120 or seconds < 1:
            time.sleep(.002)

    def preflight(self, world):
        return '8842eb0', 'fixture\t1\n'

    def conflicts(self):
        return {}

    def start(self, role, argv, logfile, extra=None):
        assert role not in self.argv, f'{role} invoked twice'
        self.argv[role] = argv
        if role in ('sim', 'explore', 'record'):
            if role == 'record':
                assert extra == {'RUN': self.stem, 'EXPLORER': '0'}
            args = ['-u', '-c', LIVE, role, str(self.epoch), self.scenario, str(self.folder/self.stem)]
        else:
            text = self.evidence(role, argv)
            code = 3 if role == 'build' and self.scenario == 'replay' else 0
            args = ['-c', 'import sys; print(sys.argv[1]); sys.exit(int(sys.argv[2]))', text, str(code)]
        return super().start(role, [sys.executable, *args], logfile, extra)

    def evidence(self, role, argv):
        if role == 'bag_check':
            verdict = 'NOT EVALUATED' if self.scenario == 'bag' else 'PASS'
            return '\n'.join([f'  C{i}  PASS' for i in (1, 2, 3)] +
                             [f'  C4  {verdict}', 'mean RTF over window   0.97'])
        if role == 'health':
            return '\n'.join(['='*70] + ['  '+g+'  PASS' for g in one.RH_GATES] + ['exit 0', '='*70])
        if role == 'build':
            entries = []
            for cut, n in zip(one.offline.CUTS, self.cut_names):
                strip = Path(n['slamin'])
                strip.mkdir()
                (strip/'metadata.yaml').touch()
                for key in ('pgm', 'yaml', 'map_to_odom', 'params', 'slam_log'):
                    p = Path(n[key])
                    p.parent.mkdir(exist_ok=True)
                    p.write_text(key)
                entries.append(dict(cut=cut, cutrun=n['cutrun'], status='built', strip=dict(exit=0, wall_s=1),
                                    attempts=[dict(wall_s=3)]))
            self.dump(self.folder/(self.stem+'_build_offline.json'), dict(
                cuts=entries, run=self.stem, exit_code=0, status='ok'))
        elif role.startswith('fit_'):
            cut = int(role.split('_')[1])
            n = self.cut_names[one.offline.CUTS.index(cut)]
            replay = argv[argv.index('--run')+1]
            score = 0.79 if self.scenario == 'fit' or cut != 1200 else 0.8
            candidate = {'label': 'world_T_odom o inverse(map_T_odom)', 'score': score}
            robot = dict(pgm=Path(n['pgm']).name, pgm_md5=hashlib.md5(b'pgm').hexdigest(), map_to_odom_path=n['map_to_odom'],
                         conventions={'A': {'analytic_candidates': [candidate]}})
            self.dump(Path(argv[-1])/f'world_fit_{replay}_stamp.json', dict(
                run=replay, spawn_rev_corroborated_against=str(self.folder/self.stem), robots={'robot_0': robot}, room={'truth_sha256': self.truth}))
        elif role == 'coverage':
            n = self.cut_names[-1]
            free = 98 if self.scenario == 'below' else 99
            world = self.root/'worlds/gen/room_knowledge.sdf'
            paths = {'world': world, 'truth': world.with_suffix('.truth.json'),
                     'pgm': Path(n['pgm']), 'yaml': Path(n['yaml']), 'tf': Path(n['map_to_odom'])}
            sources = {k: {'path': str(p), 'sha256': host.digest(p.read_bytes())} for k, p in paths.items()}
            if self.scenario == 'invalid_coverage':
                free = -1
            return json.dumps(dict(robot=0, replay=n['cutrun'], reachable=100, free=free,
                                   occupied=100-free, unknown=0, off_map=0,
                                   coverage=free/100, inputs=sources))
        elif role == 'graphs':
            out = Path(argv[-1])
            (out/'edges').mkdir(parents=True)
            graphs = []
            for n in self.cut_names:
                stem = n['map_stem']
                path = out/'edges'/(stem+'.json')
                self.dump(path, {'map': stem})
                graphs.append(dict(map=stem, edges=str(path.relative_to(out)), sha256=host.digest(path.read_bytes())))
            (out/'graph_walls').mkdir()
            self.dump(out/'graph_walls/_validation_stamp.json', dict(room={'truth_sha256': self.truth},
                      per_map={g['map']: dict.fromkeys(('A8', 'A9', 'A10', 'A11')) for g in graphs}))
            self.dump(out/'graphs.json', dict(run=self.stem, validation='graph_walls/_validation_stamp.json',
                                               graphs=graphs[:-1] if self.scenario == 'graphs' else graphs))
        return 'done'

    @staticmethod
    def dump(path, obj):
        path.write_text(json.dumps(obj))


@pytest.fixture
def root(tmp_path):
    folder = tmp_path/'worlds/gen'
    folder.mkdir(parents=True)
    for name in ('room_knowledge.sdf', 'room_knowledge.truth.json'):
        shutil.copy(ROOT/'worlds/gen'/name, folder/name)
    return tmp_path


def invoke(root, rt):
    return one.main(['--world-path', 'worlds/gen/room_knowledge.sdf', '--robot', '0',
                     '--attempt', '1'], root=root, runtime=rt)


@pytest.mark.parametrize(('scenario', 'stage'), [
    ('ok', None), ('subscriptions', 'recorder'), ('deadline', 'stop'), ('flush', 'teardown'),
    ('bag', 'bag'), ('fit', 'fit'), ('below', 'coverage'), ('graphs', 'graphs'),
    ('interrupt', 'stop'), ('invalid_coverage', 'coverage'), ('replay', 'extfix'),
])
def test_one_attempt(root, scenario, stage):
    rt = Rig(root, scenario)
    rc = invoke(root, rt)
    path = rt.folder/(rt.stem+'_record.json')
    data = json.loads(path.read_bytes())
    assert data['failed_stage'] == stage, data
    assert (rc == 0) == (stage is None)
    if stage is None:
        assert data['status'] == 'complete'
        assert all(s['exit'] == 0 for s in data['stages'].values())
        assert data['coverage']['free'] == 99 and len(data['graphs']) == 4
        assert data['draws'][4] == dict(agent=4, dataset_index=3600, nodes=24)
        assert data['stop_epoch'] - data['goal1_epoch'] == pytest.approx(1230/.90)
        assert data['explorer_start_epoch'] <= data['goal1_epoch']
        assert rt.epoch >= data['stop_epoch'] and data['defect_lines']['D14_complete'] == 1
        assert list(rt.argv) == ['sim', 'record', 'explore', 'bag_check', 'health', 'build',
                                 'fit_60', 'fit_120', 'fit_240', 'fit_1200', 'coverage', 'graphs']
        assert {'seed:=0', 'world_name:=room_knowledge', 'headless:=true', 'nav_robots:=[0]',
                'truth_odom_robots:=[0]'} <= set(rt.argv['sim'])
    else:
        assert data['status'] == ('interrupted' if scenario == 'interrupt' else 'failed')
        assert data['stages'][stage]['exit'] != 0
    assert all(p.poll() is not None for p in rt.children.values())
    if scenario == 'replay':
        assert rc == data['stages']['extfix']['exit'] == 3 and 'fit_60' not in rt.argv
    if scenario == 'subscriptions':
        assert 'explore' not in rt.argv
    if scenario == 'deadline':
        assert rt.now() - data['explorer_start_epoch'] >= 300
    before = path.read_bytes()
    assert invoke(root, rt) == 2 and path.read_bytes() == before
    with (rt.folder/'runs.tsv').open() as f:
        row, = csv.DictReader(f, delimiter='\t')
    assert row['run'] == rt.stem and row['status'] == data['status']


@pytest.mark.parametrize('bad', [
    {'reachable': 0}, {'free': -1}, {'unknown': 1}, {'free': True}, {'coverage': .98},
])
def test_invalid_coverage(bad):
    m = dict(reachable=100, free=99, occupied=1, unknown=0, off_map=0, coverage=.99)
    with pytest.raises(ValueError):
        one.coverage_pass({**m, **bad})


def test_package_change_before_simulator(root):
    rt = Rig(root, 'ok')
    rt.folder.mkdir(parents=True)
    (rt.folder/'package_versions.tsv').write_text('fixture\tolder\n')
    assert invoke(root, rt) == 1
    data = one.record_at(rt.folder/(rt.stem+'_record.json'))
    assert data['failed_stage'] == 'preflight' and 'package versions' in data['reason']
    assert not rt.argv and (rt.folder/'package_versions.tsv').read_text() == 'fixture\tolder\n'


def test_world_name_checked_even_when_pair_hash_is_valid(root):
    rt = Rig(root, 'ok')
    world = root/'worlds/gen/room_knowledge.sdf'
    world.write_bytes(world.read_bytes().replace(b'<world name="room_knowledge"', b'<world name="decoy"'))
    truth = world.with_suffix('.truth.json')
    data = one.record_at(truth)
    data['sdf_sha256'] = host.digest(world.read_bytes())
    rt.dump(truth, data)
    assert invoke(root, rt) == 1 and not rt.argv
    assert 'SDF world name' in one.record_at(rt.folder/(rt.stem+'_record.json'))['reason']


def test_shakedown_seed_difference_fails_after_teardown(root):
    rt = Rig(root, 'ok')
    rt.folder.mkdir(parents=True)
    prior = 'b3_room_knowledge_a2_k0'
    rt.dump(rt.folder/(prior+'_record.json'), dict(run=prior, status='complete', draws=[
        dict(agent=k, dataset_index=900*k, nodes=999) for k in range(5)]))
    assert invoke(root, rt) == 1
    data = one.record_at(rt.folder/(rt.stem+'_record.json'))
    assert data['failed_stage'] == 'seed' and data['seed_references'] == [prior]
    assert data['stages']['teardown']['exit'] == 0 and 'bag_check' not in rt.argv


def test_recover_orphan_and_keep_unrelated_process(root):
    rt = Rig(root, 'ok')
    rt.folder.mkdir(parents=True)
    for owner in ('abandoned', 'unrelated'):
        rt.token = owner
        host.Runtime.start(rt, owner, [sys.executable, '-c', 'import time; time.sleep(120)'],
                           rt.folder/(owner+'.log'))
    orphan, other = rt.children.values()
    path = rt.folder/(rt.stem+'_record.json')
    rt.dump(path, dict(run=rt.stem, status='running', stages={'fit': {'status': 'running'}},
                       commands={'abandoned': []}, leaders={'abandoned': orphan.pid}, owner='abandoned'))
    try:
        # A separate runner takes the released lock and repairs the journal.
        assert invoke(root, Rig(root, 'ok')) == 2
        data = one.record_at(path)
        assert data['status'] == 'interrupted' and data['failed_stage'] == 'fit'
        assert data['recovery_signals'][0][1] == orphan.pid and orphan.wait(timeout=5) != 0
        assert other.poll() is None
        before = (path.read_bytes(), (rt.folder/'runs.tsv').read_bytes())
        assert invoke(root, Rig(root, 'ok')) == 2
        assert before == (path.read_bytes(), (rt.folder/'runs.tsv').read_bytes())
    finally:
        for p in (orphan, other):
            if p.poll() is None:
                p.kill()
            p.wait()


def test_exclusive_lock_prevents_second_run(root):
    rt = Rig(root, 'ok')
    rt.folder.mkdir(parents=True)
    with (rt.folder/'.runner.lock').open('a') as lock:
        one.fcntl.flock(lock, one.fcntl.LOCK_EX)
        assert invoke(root, rt) == 2
    assert not rt.argv and not (rt.folder/'runs.tsv').exists()


@pytest.mark.parametrize('bad_anchor,first', [(0.8, 0), (0.86, 0.02)])
def test_wrong_r3_prevents_recording(bad_anchor, first):
    text = (f'[truth_odom_tf_robot_0]: truth odometry for robot_0: anchor A = ({bad_anchor}, 0.28, 0 deg)\n'
            f'[truth_odom_tf_robot_0]: first transform: x={first} y=0 yaw=0 deg')
    with pytest.raises(ValueError, match='R3'):
        one.r3(text, 0, (0.86, 0.28))


def test_new_attempt_after_interrupt_preserves_first(root):
    first = Rig(root, 'interrupt')
    assert invoke(root, first) == 130
    path = first.folder/(first.stem+'_record.json')
    before = path.read_bytes()
    second = Rig(root, 'ok', attempt=2)
    assert one.main(['--world-path', 'worlds/gen/room_knowledge.sdf', '--robot', '0',
                     '--attempt', '2'], root=root, runtime=second) == 0
    assert path.read_bytes() == before
    with (second.folder/'runs.tsv').open() as f:
        rows = list(csv.DictReader(f, delimiter='\t'))
    assert [(r['run'], r['status']) for r in rows] == [(first.stem, 'interrupted'), (second.stem, 'complete')]


@pytest.mark.parametrize('disk,conflicts,reason', [
    (9_999_999_999, {}, '10 GB'), (10_000_000_000, {123: 'controller_server'}, 'conflicting processes'),
])
def test_host_preflight_refusals(monkeypatch, disk, conflicts, reason):
    from types import SimpleNamespace
    rt = host.Runtime()
    monkeypatch.setattr(host, 'sourced_env', lambda: {})
    monkeypatch.setattr(host, 'source_check', lambda world: 'revision')
    monkeypatch.setattr(one.offline, 'check_overlay', lambda env: True)
    monkeypatch.setattr(shutil, 'disk_usage', lambda path: SimpleNamespace(free=disk))
    monkeypatch.setattr(rt, 'conflicts', lambda: conflicts)
    with pytest.raises(ValueError, match=reason):
        rt.preflight(Path('room_74.sdf'))


def test_stale_installed_launch_refused(monkeypatch, tmp_path):
    monkeypatch.setattr(host, 'ROOT', tmp_path)
    monkeypatch.setattr(host, 'command', lambda *args, **kwargs: '')
    (tmp_path/'install/nsk_swarm/lib/python3.12/site-packages').mkdir(parents=True)
    for folder, data in [(host.PKG, 'source'), (Path('install/nsk_swarm/share/nsk_swarm'), 'stale')]:
        launch = tmp_path/folder/'launch/swarm_sim.launch.py'
        launch.parent.mkdir(parents=True)
        launch.write_text(data)
    with pytest.raises(ValueError, match='install differs'):
        host.source_check(tmp_path/'worlds/gen/room_74.sdf')


@pytest.mark.parametrize('argv,expected', [
    (['bash', '-c', 'SLAM_TOOLBOX_OVERLAY=/src/slam_toolbox_ws_extfix/install python3 run_one.py'], False),
    (['wrapper', '--', 'ros2', 'launch', 'nsk_swarm'], False),
    (['python3', '/opt/ros/jazzy/bin/ros2', 'bag', 'record'], True),
    (['python3', '/opt/ros/jazzy/bin/ros2', 'launch', 'nsk_swarm', 'explore.launch.py'], True),
    (['/opt/ros/jazzy/lib/nav2_controller/controller_server', '--ros-args'], True),
    (['ruby', '/usr/bin/gz', 'sim', '-r'], True),
    (['gz sim server'], True),
    (['/opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node'], True),
    (['bash', 'experiments/slam/record_run.sh'], True),
])
def test_conflicting_command_identifies_running_program(argv, expected):
    assert host.conflicting_command(argv) is expected
