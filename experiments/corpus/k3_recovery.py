"""One offline recovery under SPEC_b3_step2 amendment 5. Called with both runner locks held."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import time
import uuid

from PIL import Image
import yaml

import build_offline as bof
import run_one as one
import run_runtime as runtime
from run_one import require, record_at

RUN = 'b3_room_74_a1_k3'
PREFIX = 'b3_room_74_a1'
ID = RUN + '_cut1200_recovery_01'
MCAP_SHA = '1b22da21376968473f83e3430ec4a2f9daa89b5e73f29e8910f4148acb324907'
REGISTERED_INPUTS = Path(__file__).with_name('k3_recovery_inputs.json')
LIB_SHA = {'libtoolbox_common.so': 'f7171cb029990f756b37792a06f51e6f9b03d39baf659750bde9598fa025acb7',
           'libkartoSlamToolbox.so': 'b2261dc254de0f580e50c607989c03f92ed3daa0fe15f831b77135bd23ec0471'}
FILES = ('pgm', 'yaml', 'params', 'slam_log', 'map_to_odom')
HELPERS = ('run_offline_maps.sh', 'offline_mapping.yaml.template', 'offline_slam.launch.py',
           'bag_range_max.py', 'bag_scan_facts.py', 'save_map.py')


def directory(folder):
    return folder/'recoveries'/ID


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def fingerprint(obj):
    return one.digest(json.dumps(obj, sort_keys=True, separators=(',', ':')).encode())


def sync_dir(path):
    fd = os.open(path, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def publish(path, obj):
    one.atomic_text(path, json.dumps(obj, indent=2, allow_nan=False) + '\n')
    sync_dir(path.parent)


class Recovery:
    def __init__(self, root):
        self.root = root
        self.folder = root/'experiments/logs/b3'
        self.out = directory(self.folder)
        self.world = root/'worlds/gen/room_74.sdf'
        self.bag = self.folder/RUN
        self.maps = self.out/'experiments/maps'
        self.logs = self.out/'experiments/logs'
        self.original = self.cuts(root/'experiments/maps', self.folder.parent)
        self.view = self.cuts(self.maps, self.logs)

    def cuts(self, maps, logs):
        return [bof.cut_names(PREFIX, 3, cut, self.folder, maps, logs) for cut in bof.CUTS]

    def inputs(self):
        # The pinned inventory also binds the failed maps, historical receipts, seed
        # journals and six replay logs. runs.tsv grows, so bind only the reconciled row.
        paths = [self.world, self.world.with_suffix('.truth.json'), self.folder/'.batch'/f'{RUN}.json',
                 self.folder/f'{RUN}_record.json', self.folder/f'{RUN}_build_offline.json']
        paths.extend(self.folder/f'b3_room_knowledge_a1_k{k}_record.json' for k in (0, 1))
        bags = [self.bag]
        for n in self.original:
            paths.extend(Path(n[key]) for key in (*FILES, 'offline_log'))
            bags.append(Path(n['slamin']))
        for number in range(1, 4):
            paths.extend(map(Path, bof.attempt_logs(self.original[-1], number, self.folder)))
        for bag in bags:
            meta = bag/'metadata.yaml'
            mcap = bag/(bag.name+'_0.mcap')
            info = yaml.safe_load(meta.read_bytes())['rosbag2_bagfile_information']
            require(info['storage_identifier'] == 'mcap' and info['relative_file_paths'] == [mcap.name]
                    and sorted(bag.glob('*.mcap')) == [mcap], f'{meta}: wrong segment files')
            paths.extend([meta, mcap])
        result = {}
        for path in paths:
            require(path.resolve() == path and path.is_file(), f'{path}: missing or redirected input')
            result[str(path.relative_to(self.root))] = sha(path)
        segment = bags[-1]
        mcap = segment/(segment.name+'_0.mcap')
        require(result[str(mcap.relative_to(self.root))] == MCAP_SHA, f'{mcap}: wrong registered MCAP hash')
        return result

    def eligibility(self, record):
        build_path = self.folder/f'{RUN}_build_offline.json'
        build = record_at(build_path)
        require(record['status'] == 'failed' and record['failed_stage'] == 'extfix'
                and record['exit_code'] == record['tool_exits']['build'] == record['stages']['extfix']['exit'] == 3
                and record['build_cut'] == 1200 and record['build_record'] == str(build_path)
                and record['seed_references'] == [f'b3_room_knowledge_a1_k{k}' for k in (0, 1)],
                f'{record["record"]}: wrong original failure or references')
        cuts = build['cuts']
        require(build['run'] == RUN and build['status'] == 'three_failures' and build['exit_code'] == 3
                and [e['cut'] for e in cuts] == list(bof.CUTS)
                and [e['status'] for e in cuts] == ['built']*3 + ['failed'],
                f'{build_path}: expected accepted shorter cuts and three cut1200 failures')
        for n, e in zip(self.original, cuts):
            require(e['cutrun'] == n['cutrun'] and e['strip']['exit'] == 0
                    and self.root/e['stripped_bag'] == Path(n['slamin']), f'{e["cutrun"]}: inconsistent strip')
        attempts = cuts[-1]['attempts']
        require(len(attempts) == 3, f'{build_path}: expected three builds')
        for number, a in enumerate(attempts, 1):
            rom, slam = map(Path, bof.attempt_logs(self.original[-1], number, self.folder))
            reason = bof.judge_drops(bof.drop_lines(one.read(slam)), '32.400')
            require(a['attempt'] == number and not a['ok'] and a['rom_exit'] == 0 and not reason[0]
                    and a['gates']['leftover_gate'] == 'pass' and a['gates']['drop_gate'] == 'FAIL'
                    and a['reasons'] == [reason[1]] and 'at rate 1.0, start-offset 0' in one.read(rom),
                    f'{rom}, {slam}: inconsistent original drop-gate failure')
        inputs = self.inputs()
        expected = record_at(REGISTERED_INPUTS)
        for name in inputs.keys() | expected.keys():
            require(inputs.get(name) == expected.get(name),
                    f'{self.root/name}: differs from the original K3 evidence at the pause')
        return inputs

    def prepare(self):
        for path in (self.maps, self.logs, self.out/'experiments/slam', self.out/'fits',
                     self.out/'tmp', self.out/'ros/log', self.out/'cache'):
            path.mkdir(parents=True)
        for name in HELPERS:
            src = self.root/'experiments/slam'/name
            dest = self.out/'experiments/slam'/name
            shutil.copyfile(src, dest)
            registered = subprocess.check_output(['git', 'show', f'8df2bce:experiments/slam/{name}'],
                                                 cwd=one.ROOT)
            require(dest.read_bytes() == registered, f'{src}: differs from the registered replay')
        # Part B takes a single maps/logs directory. Only the three accepted
        # cuts are linked in. The fourth pair and its logs must be created by ROM.
        for n, view in zip(self.original[:-1], self.view[:-1]):
            for key in FILES:
                Path(view[key]).symlink_to(n[key])

    def settings(self, overlay):
        return dict(BAG=self.original[-1]['slamin'], RUN=self.original[-1]['cutrun'],
                    RATE='0.5', SLAM_TOOLBOX_OVERLAY=overlay, SCAN_MATCHING=bof.SCAN_MATCHING,
                    FREE_SPACE_RELAY=bof.FREE_SPACE_RELAY, DETERMINISTIC=bof.DET_MODE)

    def commands(self):
        common = ['--robot', '3', '--world-path', str(self.world)]
        py = str(self.root/'venv/bin/python')
        commands = {'replay': ['bash', str(self.out/'experiments/slam/run_offline_maps.sh'), '3']}
        for cut, n in zip(bof.CUTS, self.view):
            commands[f'fit_{cut}'] = [py, 'experiments/slam/fit_world_transform.py', *common,
                                      '--run', n['cutrun'], '--bag', str(self.bag),
                                      '--maps-dir', str(self.maps), '--tf-path', n['map_to_odom'],
                                      '--out-dir', str(self.out/'fits')]
        n = self.view[-1]
        commands['coverage'] = [py, 'experiments/analysis/room_coverage.py', *common,
                                '--map', n['pgm'], '--tf-path', n['map_to_odom']]
        commands['graphs'] = [py, 'experiments/corpus/build_graphs.py', *common, '--prefix', PREFIX,
                              '--folder', str(self.folder), '--maps-dir', str(self.maps),
                              '--replay-logs', str(self.logs), '--out', str(self.out/'graphs')]
        return commands

    def local(self, path):
        # A symlink or hard link to a prior PGM is not a new replay product.
        require(path.resolve() == path and path.is_relative_to(self.out)
                and path.is_file() and path.stat().st_nlink == 1, f'{path}: expected a recovery-owned file')
        return path

    def replay_gates(self, receipt, libs):
        n = self.view[-1]
        for key in FILES:
            self.local(Path(n[key]))
        rom = one.read(self.local(self.out/'replay.log'))
        slam = one.read(Path(n['slam_log']))
        params = Path(n['params'])
        pgm, sidecar = Path(n['pgm']), Path(n['yaml'])
        library = bof.rom_libraries(rom)
        lib_ok, why = bof.judge_rom_library(library, LIB_SHA['libtoolbox_common.so'][:16])
        first = '32.400'  # registered first header of the digest-bound segment
        lines = bof.drop_lines(slam)
        ok, reason = bof.judge_drops(lines, first)
        occ, free, unk = bof.pgm_counts(str(pgm))
        with Image.open(pgm) as image:
            image.load()
            total = image.width * image.height
        common_lib = next(path for path in libs if Path(path).name == 'libtoolbox_common.so')
        return dict(library=lib_ok and all(path == common_lib and karto == LIB_SHA['libkartoSlamToolbox.so'][:16]
                                          for path, _, karto in library), library_reason=why,
                    parameters=params.read_bytes() == Path(self.original[-1]['params']).read_bytes()
                    and bof.map_variant(params.read_text()) == 'det',
                    rate_and_clock=(f"replaying {n['cutrun']} at rate 0.5, start-offset 0, playback-duration -1" in rom
                                    and 'bag publishes /clock -- replaying without --clock' in rom
                                    and 'replay --delay 3.0' in rom and 'scan_queue_size 4111 --' in rom),
                    relay='relayed 4111 scans' in slam, map_valid='VERIFY OK' in rom and occ >= 50 and free >= 200
                    and occ + free + unk == total and yaml.safe_load(sidecar.read_text())['image'] == pgm.name,
                    cells=[occ, free, unk], drop_gate=ok, drop_reason=reason, drop_lines=lines,
                    no_sigkill=not bof.killed_processes(rom), teardown=receipt['leftovers'] == [],
                    exit_zero=receipt['exit'] == 0)

    def downstream(self, role, truth_sha):
        if role.startswith('fit_'):
            cut = int(role[4:])
            n = self.view[bof.CUTS.index(cut)]
            path, = (self.out/'fits').glob(f"world_fit_{n['cutrun']}_*.json")
            fit = record_at(self.local(path))
            room = record_at(self.folder/f'{RUN}_build_offline.json')['room']
            require(fit['room'] == room and fit['spawn_rev_corroborated_against'] == str(self.bag),
                    f'{path}: wrong fitter room or bag')
            robot = fit['robots']['robot_3']
            for field, key in [('pgm_path', 'pgm'), ('yaml_path', 'yaml'), ('map_to_odom_path', 'map_to_odom')]:
                require(self.root/robot[field] == Path(n[key]), f'{path}: wrong {field}')
            source = self.original[bof.CUTS.index(cut)] if cut != 1200 else n
            score = one.fit_score(path, n['cutrun'], '3', source, self.root, self.bag, truth_sha)
            require(cut != 1200 or score >= one.WELL_FIT_FLOOR, f'{path}: cut1200 fit below floor')
            return {'file': str(path), 'score': score}
        if role == 'coverage':
            path = self.local(self.out/'coverage.log')
            measurement = record_at(path)
            require(one.coverage_result(measurement, self.view[-1], 3, self.world, self.root, truth_sha),
                    f'{path}: cut1200 coverage below 99 percent')
            configs = [self.root/'experiments/nav'/f'nav2_robot{k}.yaml' for k in range(5)]
            require(measurement['inputs']['radius_configs'] == [dict(path=str(p), sha256=sha(p)) for p in configs],
                    f'{path}: coverage radius configuration mismatch')
            return measurement
        return self.graphs()

    def graphs(self):
        out = self.out/'graphs'
        graph = record_at(self.local(out/'graphs.json'))
        stems = [n['map_stem'] for n in self.view]
        require(graph['run'] == RUN and [g['map'] for g in graph['graphs']] == stems,
                f'{out}: expected four ordered cuts')
        val, = (out/'graph_walls').glob('_validation_*.json')
        validation = record_at(self.local(val))
        room = record_at(self.folder/f'{RUN}_build_offline.json')['room']
        require(out/graph['validation'] == val and validation['room'] == room
                and set(validation['per_map']) == set(stems)
                and all({'A8', 'A9', 'A10', 'A11'} <= v.keys() for v in validation['per_map'].values()),
                f'{val}: wrong validation')
        for n, g in zip(self.view, graph['graphs']):
            name = g['map']+'.json'
            wall, schema, edge = [self.local(out/sub/name) for sub in ('graph_walls', 'schema', 'edges')]
            w, s, e = map(record_at, (wall, schema, edge))
            obs, prov = w['observations'], e['provenance']
            require(g['map'] == w['map'] == s['map'] == e['map'] and out/g['edges'] == edge
                    and sha(edge) == g['sha256'] and sha(schema) == prov['schema_file_sha256']
                    and sha(wall) == prov['graph_walls_file_sha256']
                    and sha(Path(n['pgm'])) == w['map_sha256'] == s['map_sha256'] == prov['map_sha256']
                    and self.root/obs['map_T_odom']['source'] == Path(n['map_to_odom'])
                    and self.root/obs['bag'] == Path(n['slamin']), f'{edge}: wrong same-cut graph inputs')
        return graph

    def artifacts(self, *, partial=False):
        # Capture exact file content and location, including each shorter-cut link.
        # Inode identity additionally distinguishes a replaced formal output even
        # if a failed/diagnostic product has identical bytes.
        evidence = {}
        for orig, view in zip(self.original[:-1], self.view[:-1]):
            for key in FILES:
                path = Path(view[key])
                require(path.is_symlink() and path.readlink() == Path(orig[key]),
                        f'{path}: wrong accepted-cut source')
        for key in FILES:
            if partial and not os.path.lexists(self.view[-1][key]):
                continue
            path = self.local(Path(self.view[-1][key]))
            st = path.stat()
            evidence[str(path.relative_to(self.out))] = dict(sha256=sha(path), inode=st.st_ino,
                                                            ctime_ns=st.st_ctime_ns)
        return evidence

    def completion(self, record, inputs):
        reservation = record_at(self.local(self.out/'reservation.json'))
        require(reservation['id'] == ID and reservation['original'] == RUN
                and reservation['inputs'] == inputs and str(uuid.UUID(reservation['nonce'])) == reservation['nonce'],
                f'{self.out}: inconsistent reservation')
        overlay = record_at(self.folder/f'{RUN}_build_offline.json')['overlay']
        libs = {str(Path(overlay['lib']).with_name(k)): v for k, v in LIB_SHA.items()}
        settings = self.settings(overlay['path'])
        require(reservation['libraries'] == libs and reservation['settings'] == settings,
                f'{self.out}: wrong recovery libraries or settings')
        require(all(sha(Path(path)) == expected for path, expected in libs.items()), 'recovery library hash mismatch')
        products = self.artifacts()
        results = {}
        for role, argv in self.commands().items():
            receipt = record_at(self.local(self.out/(role+'.json')))
            require(receipt['nonce'] == reservation['nonce'] and receipt['argv'] == argv
                    and receipt['cwd'] == str(self.root)
                    and type(receipt['exit']) is int and receipt['exit'] == 0
                    and type(receipt['pid']) is int and receipt['pid'] > 0,
                    f'{role}: missing or stale child receipt')
            if role == 'replay':
                actual = self.replay_gates(receipt, libs)
                require(receipt['products'] == products and receipt['log_sha256'] == sha(self.out/'replay.log'),
                        'formal replay products or log were replaced')
            else:
                actual = self.downstream(role, record['truth_sha256'])
            require(receipt['result'] == actual, f'{role}: result disagrees with evidence')
            results[role] = actual
        require_pass(results['replay'])
        # All named scientific outputs and child receipts must still hash to their
        # publication values. ROS may create its own transient log/IPC files.
        paths = [self.out/'reservation.json']
        for role in self.commands():
            paths.extend(self.out/(role+suffix) for suffix in ('.log', '.json'))
        for sub in ('fits', 'graphs', 'experiments/slam'):
            paths.extend(p for p in (self.out/sub).rglob('*') if p.is_file())
        return dict(id=ID, run=RUN, status='complete', nonce=reservation['nonce'],
                    original_failures=3, original_rate=1.0, recovery_rate=0.5,
                    original_inputs_sha256=fingerprint(inputs), products=products, stages=results,
                    files={str(p.relative_to(self.out)): sha(self.local(p)) for p in paths})

    def verify(self, record):
        inputs = self.eligibility(record)
        path = self.out/'completion.json'
        require(self.out.resolve() == self.out, f'{self.out}: redirected recovery')
        if not path.exists():
            state = self.out/'outcome.json'
            reason = one.read(state) or 'incomplete reservation; inspect recovery evidence'
            raise ValueError(f'{self.out}: {reason}')
        require(not (self.out/'outcome.json').exists(), f'{self.out}: conflicting failure outcome')
        expected = self.completion(record, inputs)
        require(fingerprint(record_at(self.local(path))) == fingerprint(expected),
                f'{path}: stale or conflicting completion')

    def execute(self, record, locks, dispatcher):
        inputs = self.eligibility(record)
        require(self.out.resolve() == self.out, f'{self.out}: redirected recovery')
        self.out.parent.mkdir(exist_ok=True)
        self.out.mkdir(mode=0o700)  # Atomic, permanent even if this process is killed before its first write.
        sync_dir(self.out.parent)
        sync_dir(self.folder)
        nonce = str(uuid.uuid4())
        role = 'reservation'
        try:
            overlay = record_at(self.folder/f'{RUN}_build_offline.json')['overlay']
            settings = self.settings(overlay['path'])
            libs = {str(Path(overlay['lib']).with_name(k)): v for k, v in LIB_SHA.items()}
            publish(self.out/'reservation.json', dict(id=ID, original=RUN, nonce=nonce, inputs=inputs,
                                                      settings=settings, libraries=libs,
                                                      revision=subprocess.check_output(
                                                          ['git', 'rev-parse', 'HEAD'], cwd=one.ROOT,
                                                          text=True).strip()))
            self.prepare()
            # sourced_env itself invokes ros2 pkg prefix. Redirect caches before that call.
            env = runtime.sourced_env(dict(ROS_LOG_DIR=str(self.out/'ros/log'), ROS_HOME=str(self.out/'ros'),
                                          TMPDIR=str(self.out/'tmp'), XDG_CACHE_HOME=str(self.out/'cache'),
                                          MPLCONFIGDIR=str(self.out/'cache/matplotlib'), PYTHONDONTWRITEBYTECODE='1'))
            require(env.get('SLAM_TOOLBOX_OVERLAY') == overlay['path'], 'wrong or missing patched overlay')
            bof.check_overlay(env, LIB_SHA['libtoolbox_common.so'][:16])
            require(not any(env.get(k) for k in (*bof.ROM_KNOBS, 'START_3', 'DUR_3')), 'unexpected replay override')
            require(all(sha(Path(path)) == expected for path, expected in libs.items()), 'wrong library hash')
            proc = bof.Proc(bof.Out())
            require(not proc.pgrep() and not runtime.Runtime().conflicts(), 'conflicting replay or live processes')
            for role, argv in self.commands().items():
                if role == 'replay':
                    for key in FILES:
                        require(not os.path.lexists(self.view[-1][key]), f'pre-existing replay output: {self.view[-1][key]}')
                receipt = dict(nonce=nonce, argv=argv, cwd=str(self.root), exit=None)
                path = self.out/(role+'.json')
                publish(path, receipt)
                check_interrupt(dispatcher)
                with (self.out/(role+'.log')).open('xb') as log:
                    child = subprocess.Popen(argv, cwd=self.root, env=dict(env, **settings) if role == 'replay' else env,
                                             stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                             pass_fds=tuple(lock.fileno() for lock in locks))
                    dispatcher.child = child
                    try:
                        receipt.update(pid=child.pid, started_epoch=time.time())
                        publish(path, receipt)
                        if dispatcher.interrupted:
                            child.send_signal(dispatcher.interrupted)
                        receipt.update(exit=child.wait(), finished_epoch=time.time())
                    except BaseException:
                        if child.poll() is None:
                            child.terminate()
                            child.wait()
                        raise
                    finally:
                        dispatcher.child = None
                if role == 'replay':
                    for _ in range(bof.LEFTOVER_TRIES):
                        receipt['leftovers'] = proc.pgrep()
                        if not receipt['leftovers']:
                            break
                        time.sleep(bof.LEFTOVER_PAUSE_S)
                    receipt['products'] = self.artifacts(partial=True)
                    receipt['log_sha256'] = sha(self.out/'replay.log')
                publish(path, receipt)
                check_interrupt(dispatcher)
                require(receipt['exit'] == 0, f'{role}: child exited {receipt["exit"]}')
                if role == 'replay':
                    receipt['result'] = self.replay_gates(receipt, libs)
                    publish(path, receipt)
                    require_pass(receipt['result'])
                else:
                    receipt['result'] = self.downstream(role, record['truth_sha256'])
                    publish(path, receipt)
            require(inputs == self.inputs(), 'original inputs changed during recovery')
            completion = self.completion(record, inputs)
            check_interrupt(dispatcher)
            publish(self.out/'completion.json', completion)
        except BaseException as exc:
            publish(self.out/'outcome.json', dict(id=ID, stage=role, status='paused', reason=str(exc),
                                                  original_failures=3, original_rate=1.0, recovery_rate=0.5))
            raise


def require_pass(result):
    for key in ('library', 'parameters', 'rate_and_clock', 'relay', 'map_valid', 'drop_gate',
                'no_sigkill', 'teardown', 'exit_zero'):
        require(result[key], f'replay failed {key}: {result["drop_reason"]}')


def check_interrupt(dispatcher):
    if dispatcher.interrupted:
        raise InterruptedError(f'interrupted by signal {dispatcher.interrupted}')
