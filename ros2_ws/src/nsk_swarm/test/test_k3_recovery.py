"""Amendment 5 through the batch entry point, with real child processes and no ROS nodes."""
import json
import multiprocessing
import os
from pathlib import Path
import shutil
import signal
import sys
import time

import pytest

from test_run_batch import Rig, batch, one
import k3_recovery as k3


# The child receives the real argv and the replay-only environment. Stage evidence
# is generated from those paths; selecting production roots fails the fit/graph checks.
CHILD = r"""
import hashlib, json, os, signal, sys, time
from pathlib import Path
from shutil import copyfile
root = Path.cwd()
argv = sys.argv[1:]
def arg(k): return argv[argv.index(k)+1]
def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data))
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
mode = (root/'mode').read_text()
with (root/'recovery-calls').open('a') as f: print(json.dumps(argv), file=f)
if argv[0].endswith('run_offline_maps.sh'):
    out = Path(argv[0]).parents[2]
    base = 'b3_room_74_a1_k3_cut1200_gated_extfix'
    assert os.environ['RUN'] == base and os.environ['RATE'] == '0.5' and argv[1:] == ['3']
    assert Path(os.environ['BAG']) == root/'experiments/logs/b3/b3_room_74_a1_k3_cut1200_gated_slamin'
    assert Path(os.environ['TMPDIR']).parent == out
    if mode == 'rom_exit':
        sys.exit(1)
    if mode == 'interrupt':
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(130))
        os.kill(os.getppid(), signal.SIGTERM)
        time.sleep(20)
    if mode == 'hold':
        (root/'playing').touch()
        until = time.monotonic()+15
        while not (root/'release').exists() and time.monotonic() < until: time.sleep(.02)
    lib = Path(os.environ['SLAM_TOOLBOX_OVERLAY'])/'lib'
    print('slam_toolbox library:', lib/'libtoolbox_common.so',
          'sha256='+sha(lib/'libtoolbox_common.so')[:16],
          'libkartoSlamToolbox.so sha256='+sha(lib/'libkartoSlamToolbox.so')[:16])
    print('replaying', base, 'at rate 0.5, start-offset 0, playback-duration -1')
    print('bag publishes /clock -- replaying without --clock\nreplay --delay 3.0\nscan_queue_size 4111 --\nVERIFY OK')
    maps = out/'experiments/maps'
    pgm = maps/(base+'_robot3.pgm')
    pgm.write_bytes(b'P5\n20 20\n255\n'+bytes(50)+bytes([254])*350)
    pgm.with_suffix('.yaml').write_text('image: '+pgm.name)
    logs = out/'experiments/logs'
    params = 'offline_mapping_'+base+'_robot_3.yaml'
    copyfile(root/'experiments/logs'/params, logs/params)
    (logs/('map_to_odom_'+base+'_robot_3.txt')).write_text('fixture TF')
    stamp = '32.400' if mode != 'drop' else '869.000'
    (logs/('offline_slam_'+base+'_robot_3.log')).write_text('relayed 4111 scans\nMessage Filter dropping message at time '+stamp+' for reason tf\n')
else:
    world = Path(arg('--world-path'))
    truth = world.with_suffix('.truth.json')
    room = dict(world=str(world.relative_to(root)), world_sha256=sha(world),
                truth=str(truth.relative_to(root)), truth_sha256=sha(truth))
    if 'fit_world_transform' in argv[0]:
        run = arg('--run')
        pgm = Path(arg('--maps-dir'))/(run+'_robot3.pgm')
        score = .79 if mode == 'bad_fit' and 'cut1200' in run else .8
        robot = dict(pgm=pgm.name, pgm_path=str(pgm), pgm_md5=hashlib.md5(pgm.read_bytes()).hexdigest(),
                   yaml_path=str(pgm.with_suffix('.yaml')), map_to_odom_path=arg('--tf-path'),
                   conventions={'A': {'analytic_candidates': [dict(label='world_T_odom o inverse(map_T_odom)', score=score)]}})
        write(Path(arg('--out-dir'))/('world_fit_'+run+'_time.json'), dict(run=run, room=room,
              spawn_rev_corroborated_against=arg('--bag'), robots={'robot_3': robot}))
    elif 'room_coverage' in argv[0]:
        pgm = Path(arg('--map'))
        paths = dict(pgm=pgm, yaml=pgm.with_suffix('.yaml'), world=world, truth=truth, tf=Path(arg('--tf-path')))
        if mode == 'wrong_coverage':
            paths['pgm'] = root/'diagnostic.pgm'
        sources = {k: dict(path=str(v), sha256=sha(v)) for k, v in paths.items()}
        sources['radius_configs'] = [dict(path=str(p), sha256=sha(p)) for p in sorted((root/'experiments/nav').glob('nav2_robot*.yaml'))]
        print(json.dumps(dict(robot=3, replay=pgm.stem[:-7], reachable=100, free=99, unknown=0, occupied=1, off_map=0,
              coverage=.99, inputs=sources)))
    else:
        out = Path(arg('--out'))
        run = arg('--prefix')+'_k3'
        graphs = []
        checks = {}
        for cut in (60, 120, 240, 1200):
            replay = f'{run}_cut{cut}_gated_extfix'
            stem = replay+'_robot3'
            m = sha(Path(arg('--maps-dir'))/(stem+'.pgm'))
            wall, schema, edge = [out/key/(stem+'.json') for key in ('graph_walls', 'schema', 'edges')]
            write(wall, dict(map=stem, map_sha256=m, observations={'bag': str(Path(arg('--folder'))/(replay[:-7]+'_slamin')),
                     'map_T_odom': {'source': str(Path(arg('--replay-logs'))/('map_to_odom_'+replay+'_robot_3.txt'))}}))
            write(schema, dict(map=stem, map_sha256=m))
            write(edge, dict(map=stem, provenance=dict(map_sha256=m, schema_file_sha256=sha(schema), graph_walls_file_sha256=sha(wall))))
            graphs.append(dict(map=stem, sha256=sha(edge), edges=str(edge.relative_to(out))))
            checks[stem] = dict.fromkeys(('A8', 'A9', 'A10', 'A11'), True)
        if mode == 'partial_graphs':
            graphs.pop()
        val = 'graph_walls/_validation_time.json'
        write(out/val, dict(room=room, per_map=checks))
        write(out/'graphs.json', dict(run=run, graphs=graphs, validation=val))
"""


def recovery(root):
    return batch.main(['--recover', k3.ID], root=root)


def configure(monkeypatch, root, mcap_sha, libraries):
    shim = root/'venv/bin'
    monkeypatch.setattr(k3, 'LIB_SHA', libraries)
    monkeypatch.setattr(k3, 'MCAP_SHA', mcap_sha)
    monkeypatch.setattr(k3, 'REGISTERED_INPUTS', root/'registered-inputs.json')
    monkeypatch.setattr(k3.runtime, 'sourced_env', lambda env: dict(
        env, PATH=str(shim)+':'+os.defpath, SLAM_TOOLBOX_OVERLAY=str(root/'overlay')))
    monkeypatch.setattr(k3.bof.Proc, 'pgrep', lambda self: [])
    monkeypatch.setattr(k3.runtime.Runtime, 'conflicts', lambda self: {})


def isolated_parent(root, mcap_sha, libraries):
    with pytest.MonkeyPatch.context() as monkeypatch:
        configure(monkeypatch, root, mcap_sha, libraries)
        recovery(root)


@pytest.fixture
def case(tmp_path, monkeypatch):
    rig = Rig(tmp_path)
    rig.references()
    for robot in range(3):
        rig.prior(rig.reply('74', robot))
    r = k3.Recovery(tmp_path)
    r.world.parent.mkdir(parents=True)
    r.world.write_text('fixture world')
    truth = r.world.with_suffix('.truth.json')
    truth.write_text('fixture truth')
    nav = tmp_path/'experiments/nav'
    nav.mkdir()
    for robot in range(5):
        (nav/f'nav2_robot{robot}.yaml').write_text('robot_radius: 0.11')
    room = dict(world=str(r.world.relative_to(tmp_path)), world_sha256=k3.sha(r.world),
                truth=str(truth.relative_to(tmp_path)), truth_sha256=k3.sha(truth))
    target = batch.Attempt('74', 3, 1)
    original = rig.reply('74', 3, stage='extfix', code=3)
    build_path = r.folder/(k3.RUN+'_build_offline.json')
    original.update(build_cut=1200, build_record=str(build_path), truth_sha256=k3.sha(truth))
    rig.prior(original)
    receipt = target.receipt(r.folder)
    receipt.parent.mkdir(exist_ok=True)
    receipt.write_text(json.dumps(dict(argv=[sys.executable, *target.command()], exit=3, interrupted=None)))
    def bag(path):
        path.mkdir()
        file = path/(path.name+'_0.mcap')
        file.write_bytes(path.name.encode())
        (path/'metadata.yaml').write_text(json.dumps({'rosbag2_bagfile_information':
                                                    {'storage_identifier': 'mcap', 'relative_file_paths': [file.name]}}))
        return k3.sha(file)
    bag(r.bag)
    cuts = []
    for cut, n in zip(k3.bof.CUTS, r.original):
        mcap_sha = bag(Path(n['slamin']))
        for key in (*k3.FILES, 'offline_log'):
            path = Path(n[key])
            path.parent.mkdir(exist_ok=True)
            path.write_text(f'{key} {cut}')
        cuts.append(dict(cut=cut, cutrun=n['cutrun'], strip={'exit': 0}, stripped_bag=n['slamin'],
                         status='failed' if cut == 1200 else 'built'))
    Path(n['params']).write_text('minimum_travel_distance: 0.0\nminimum_travel_heading: 0.0\n'
                                 'minimum_time_interval: 0.0\nscan_queue_size: 4111\n')
    diag = tmp_path/'diagnostic.pgm'
    diag.write_bytes(b'P5\n20 20\n255\n'+bytes(50)+bytes([254])*350)
    Path(n['pgm']).write_bytes(diag.read_bytes())
    attempts = []
    for number in (1, 2, 3):
        rom, slam = map(Path, k3.bof.attempt_logs(n, number, r.folder))
        rom.write_text('at rate 1.0, start-offset 0')
        line = 'Message Filter dropping message at time 869.000 for reason tf'
        slam.write_text(line)
        attempts.append(dict(attempt=number, ok=False, rom_exit=0, gates=dict(drop_gate='FAIL', leftover_gate='pass'),
                             reasons=[k3.bof.judge_drops([line], '32.400')[1]]))
    cuts[-1]['attempts'] = attempts
    overlay = tmp_path/'overlay'
    (overlay/'lib').mkdir(parents=True)
    (overlay/'setup.bash').touch()
    libs = {}
    for name in k3.LIB_SHA:
        path = overlay/'lib'/name
        path.write_text(name)
        libs[name] = k3.sha(path)
    build_path.write_text(json.dumps(dict(run=k3.RUN, status='three_failures', exit_code=3, cuts=cuts, room=room,
                        overlay=dict(path=str(overlay), lib=str(overlay/'lib/libtoolbox_common.so')))))
    configure(monkeypatch, tmp_path, mcap_sha, libs)
    k3.REGISTERED_INPUTS.write_text(json.dumps(r.inputs()))
    tools = tmp_path/'experiments/slam'
    tools.mkdir()
    for name in k3.HELPERS:
        shutil.copy(one.ROOT/'experiments/slam'/name, tools/name)
    shim = tmp_path/'venv/bin'
    shim.mkdir(parents=True)
    for name in ['bash', 'python']:
        p = shim/name
        p.write_text('#!'+sys.executable+'\n'+CHILD)
        p.chmod(0o755)
    (tmp_path/'mode').write_text('success')
    return rig, r


def calls(r):
    path = r.root/'recovery-calls'
    return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


def test_recovery_and_restart(case):
    rig, r = case
    original = r.inputs()
    index = (r.folder/'runs.tsv').read_bytes()
    assert rig.invoke('trial') == 2 and not rig.calls()
    assert recovery(r.root) == 0 and not rig.calls()
    assert calls(r) == [argv[1:] for argv in r.commands().values()]
    assert r.inputs() == original and (r.folder/'runs.tsv').read_bytes() == index
    assert Path(r.view[-1]['pgm']).read_bytes() == (r.root/'diagnostic.pgm').read_bytes()
    assert not Path(r.view[-1]['pgm']).samefile(r.root/'diagnostic.pgm')
    assert recovery(r.root) == 2 and len(calls(r)) == 7
    completed, pending = batch.plan(r.root, r.folder, 'trial')
    assert pending == batch.Attempt('74', 4, 1) and len(completed) == 4
    row = batch.completed_result('trial', completed[-1], r.folder)
    assert row['original_failures'] == 3 and row['recovery_rate'] == .5 and row['evidence'] == str(r.out/'completion.json')
    # The ordinary CLI can now dispatch K4. Stop the controlled child there.
    rig.prepare(rig.reply('74', 4, stage='simulator', code=130))
    assert rig.invoke('trial') == 130
    assert rig.calls() == [rig.call('74', 4)]
    assert len(calls(r)) == 7


@pytest.mark.parametrize('fault,count', [('wrong_hash', 0), ('original', 0), ('receipt', 0), ('index', 0),
                                          ('drop', 1), ('bad_fit', 5), ('interrupt', 1), ('partial', 0),
                                          ('wrong_coverage', 6), ('partial_graphs', 7), ('late_dispatch', 0),
                                          ('rom_exit', 1), ('overlay', 0), ('seed', 0)])
def test_failure_stays_paused(case, fault, count):
    rig, r = case
    if fault == 'wrong_hash':
        next(Path(r.original[-1]['slamin']).glob('*.mcap')).write_text('mismatch')
    elif fault == 'original':
        path = r.folder/(k3.RUN+'_build_offline.json')
        data = one.record_at(path)
        data['cuts'][-1]['attempts'][1]['gates']['drop_gate'] = 'pass'
        path.write_text(json.dumps(data))
    elif fault == 'receipt':
        (r.folder/'.batch'/(k3.RUN+'.json')).unlink()
    elif fault == 'index':
        path = r.folder/'runs.tsv'
        path.write_text(path.read_text().replace(k3.RUN+'\tfailed', k3.RUN+'\tcomplete'))
    elif fault == 'seed':
        path = r.folder/'b3_room_knowledge_a1_k1_record.json'
        data = one.record_at(path)
        data['draws'][0]['dataset_index'] += 1
        path.write_text(json.dumps(data))
    elif fault == 'overlay':
        (r.root/'overlay/lib/libkartoSlamToolbox.so').write_text('wrong library')
    elif fault == 'late_dispatch':
        rig.prior(rig.reply('74', 4))
    elif fault == 'partial':
        r.out.mkdir(parents=True)
    else:
        (r.root/'mode').write_text(fault)
    for _ in range(2):
        assert recovery(r.root) in (2, 130)
        assert rig.invoke('trial') == 2
        assert not rig.calls() and len(calls(r)) == count
    assert not (r.out/'completion.json').exists()
    if count:
        assert one.record_at(r.out/'outcome.json')['status'] == 'paused'
        receipt = one.record_at(r.out/'replay.json')
        assert receipt['log_sha256'] == k3.sha(r.out/'replay.log')
        if fault == 'drop':
            assert not receipt['result']['drop_gate']
            assert len(receipt['products']) == 5


@pytest.mark.parametrize('tamper', ['forged', 'stale', 'original', 'link', 'copy', 'schema', 'receipt', 'fit'])
def test_tampering_blocks_restart(case, tamper):
    rig, r = case
    path = r.out/'completion.json'
    if tamper == 'forged':
        r.out.mkdir(parents=True)
        path.write_text('{"status":"complete"}')
    else:
        assert recovery(r.root) == 0
        if tamper == 'stale':
            data = one.record_at(path)
            data['nonce'] = 'different'
            path.write_text(json.dumps(data))
        elif tamper == 'original':
            Path(r.original[0]['params']).write_text('modified')
        elif tamper in ('copy', 'link'):
            formal = Path(r.view[-1]['pgm'])
            formal.unlink()
            if tamper == 'link':
                formal.symlink_to(r.root/'diagnostic.pgm')
            else:
                shutil.copyfile(r.root/'diagnostic.pgm', formal)
        elif tamper == 'schema':
            next((r.out/'graphs/schema').glob('*.json')).write_text('{}')
        elif tamper == 'receipt':
            (r.out/'fit_60.json').unlink()
        else:
            next((r.out/'fits').glob('*cut1200*')).write_text('{}')
    assert rig.invoke('trial') == 2 and not rig.calls()
    assert recovery(r.root) == 2 and len(calls(r)) == (0 if tamper == 'forged' else 7)


def test_hard_killed_parent_consumes_reservation_and_child_holds_locks(case):
    rig, r = case
    (r.root/'mode').write_text('hold')
    proc = multiprocessing.get_context('spawn').Process(
        target=isolated_parent, args=(r.root, k3.MCAP_SHA, k3.LIB_SHA))
    proc.start()
    try:
        until = time.monotonic()+10
        while not (r.root/'playing').exists() and time.monotonic() < until:
            time.sleep(.02)
        assert (r.root/'playing').exists()
        assert recovery(r.root) == 2
        os.kill(proc.pid, signal.SIGKILL)
        proc.join(5)
        for lock in ('.batch.lock', '.runner.lock'):
            with pytest.raises(batch.Pause):
                with batch.locked(r.folder/lock):
                    pass
    finally:
        (r.root/'release').touch()
        proc.join(5)
    until = time.monotonic()+5
    while time.monotonic() < until:
        try:
            with batch.locked(r.folder/'.batch.lock'):
                break
        except batch.Pause:
            time.sleep(.02)
    assert recovery(r.root) == 2 and rig.invoke('trial') == 2
    assert len(calls(r)) == 1 and not rig.calls() and not (r.out/'completion.json').exists()
