"""bag_overlap's room pair: a generated room's world and truth files (b1).

docs/specs/SPEC_b3_step2.md v1.1, amendment 1, rulings 1.1-1.4 and 1.11, as
the read-only plan experiments/logs/splice/step2_b_plan.md §7 sets them out
(T1-T7), with T8 and T9 from chat's b-build-1 (24 Oct 2026).

No ROS and no git, apart from T2's second half, which compares with the
launch file at 08617b2 and is skipped where that revision cannot be read.
Every file written goes in pytest's tmp_path; T8 checks that worlds/gen/ is
left as it was.
"""

import argparse
import ast
import csv
import hashlib
import importlib.util
import inspect
import json
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
ANALYSIS = os.path.join(REPO_ROOT, 'experiments', 'analysis')
GEN = os.path.join(REPO_ROOT, 'experiments', 'gen')


def load_module(directory, name):
    """As test_room_gen.py loads room_gen and bag_overlap."""
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(directory, f'{name}.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bo = load_module(ANALYSIS, 'bag_overlap')
rg = load_module(GEN, 'room_gen')

GEN_DIR = Path(REPO_ROOT) / 'worlds' / 'gen'
RKS = GEN_DIR / 'room_knowledge.sdf'
TRK = GEN_DIR / 'room_knowledge.truth.json'
SDF = Path(REPO_ROOT) / 'ros2_ws' / 'src' / 'nsk_swarm' / 'worlds' / 'knowledge_world.sdf'
MANIFEST = GEN_DIR / 'manifest.tsv'
CCT = GEN_DIR / 'clearance_check.tsv'

COMMIT = 'c0ffee1'              # a passed-in commit, as test_room_gen.py's
TRIAL = (74, 105, 842)          # S2 §1.5: the trial rooms, at 2.0 m (CCX:45)
TRIAL_CLEARANCE = 2.0
ROS_MODULES = {'rclpy', 'rosbag2_py', 'geometry_msgs', 'nav_msgs',
               'sensor_msgs', 'tf2_msgs'}


# ─────────────────────────────── helpers ─────────────────────────────────────

def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def refused(capsys, fn, *args, **kwargs):
    """Call fn, expect exit 2 and one stderr line starting REFUSED:."""
    capsys.readouterr()
    with pytest.raises(SystemExit) as exc:
        fn(*args, **kwargs)
    assert exc.value.code == 2
    err = capsys.readouterr().err
    assert err.startswith('REFUSED: ') and err.count('\n') == 1, err
    return err


def copy_pair(folder, stem='room_knowledge'):
    sdf = Path(folder) / f'{stem}.sdf'
    truth = Path(folder) / f'{stem}.truth.json'
    shutil.copyfile(RKS, sdf)
    shutil.copyfile(TRK, truth)
    return sdf, truth


def edit_truth(change):
    """A pair mutation that rewrites the truth file after `change(data)`."""
    def mutate(_sdf, truth):
        data = json.loads(truth.read_text())
        change(data)
        truth.write_text(json.dumps(data, indent=2, sort_keys=True) + '\n')
    return mutate


def listing(folder):
    return {p.name: sha256(p) for p in sorted(Path(folder).iterdir())}


def xml_rects(path):
    """(name, (x0, x1, y0, y1)) of every box model, read with ElementTree and
    BO's arithmetic (BO:496-499), independently of BO's regex."""
    out = []
    for m in ET.parse(path).getroot().find('world').findall('model'):
        pose, size = m.find('pose'), m.find('.//box/size')
        if pose is None or size is None:
            continue
        px, py = (float(v) for v in pose.text.split()[:2])
        sx, sy = (float(v) for v in size.text.split()[:2])
        out.append((m.get('name'),
                    (px - sx / 2, px + sx / 2, py - sy / 2, py + sy / 2)))
    return out


def footprint_gap(room):
    """Largest |truth footprint - BO's parse of the world| over every wall."""
    parsed = bo.world_walls_named(room.world)
    return max(max(abs(a - b) for a, b in zip(fp, rect))
               for (_n, fp), (_m, rect) in zip(room.walls, parsed))


def git_has(rev):
    try:
        return subprocess.run(['git', 'cat-file', '-e', f'{rev}^{{commit}}'],
                              cwd=REPO_ROOT, capture_output=True).returncode == 0
    except FileNotFoundError:
        return False


def read_tsv(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f, delimiter='\t'))


# ─────────────── T1: the existing functions, and no ROS at import ────────────

def test_t1_existing_functions_keep_their_behaviour():
    sig = inspect.signature(bo.resolve_spawn_poses)
    assert list(sig.parameters) == ['rev']
    assert sig.parameters['rev'].default == bo.BAG_ERA_REV == 'fc050c4'
    sig = inspect.signature(bo.world_walls_named)
    assert list(sig.parameters) == ['sdf']
    assert sig.parameters['sdf'].default is None
    assert bo.WORLD_SDF == SDF
    assert bo.world_walls_named() == xml_rects(SDF)
    assert bo.world_walls() == [r for _n, r in xml_rects(SDF)]


def test_t1_no_argument_failure_is_still_die(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(bo, 'WORLD_SDF', tmp_path / 'missing.sdf')
    with pytest.raises(SystemExit) as exc:
        bo.world_walls_named()
    assert exc.value.code == 1
    assert capsys.readouterr().err == (
        f'\nFATAL: world SDF not found, cannot validate spawn poses: '
        f'{tmp_path / "missing.sdf"}\n\n')


def test_t1_no_ros_at_module_level():
    tree = ast.parse(Path(bo.__file__).read_text())
    top = set()
    for node in tree.body:
        if isinstance(node, ast.Import):
            top |= {a.name.split('.')[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom) and node.module:
            top.add(node.module.split('.')[0])
    assert not top & ROS_MODULES, top & ROS_MODULES


# ────────────── T2: room_knowledge's pair is the knowledge world ─────────────

def test_t2_room_knowledge_walls_and_spawns_are_exact():
    room = bo.load_room(RKS)
    assert room.walls == bo.world_walls_named()          # ==: names, order, bits
    assert room.rects() == bo.world_walls()
    assert room.spawns == [(x, y) for x, y, _yaw in rg.SPAWNS]
    assert footprint_gap(room) == 0.0


@pytest.mark.skipif(not git_has('08617b2'), reason='git cannot read 08617b2')
def test_t2_room_knowledge_spawns_are_dot_poses_at_08617b2():
    assert bo.load_room(RKS).spawns == bo.resolve_spawn_poses('08617b2')


# ─────────────── T3: the truth path, and world paths that refuse ─────────────

def test_t3_truth_path_beside_the_world():
    assert bo.truth_path_for('worlds/gen/room_74.sdf') == \
        Path('worlds/gen/room_74.truth.json')
    assert bo.truth_path_for(RKS) == TRK
    assert bo.truth_path_for(Path('a/b.c.sdf')) == Path('a/b.c.truth.json')


def test_t3_world_paths_that_refuse(tmp_path, capsys):
    err = refused(capsys, bo.truth_path_for, 'worlds/gen/room_74.world')
    assert err == 'REFUSED: worlds/gen/room_74.world: a world path names an .sdf file\n'
    err = refused(capsys, bo.load_room, tmp_path / 'room_9.sdf')
    assert err == f'REFUSED: world file not found: {tmp_path / "room_9.sdf"}\n'
    # SDF itself is a world path other than none (S2:199-200): no truth file.
    err = refused(capsys, bo.load_room, SDF)
    assert err == (f'REFUSED: {SDF} has no truth file beside it: '
                   f'{SDF.with_name("knowledge_world.truth.json")} not found '
                   '(S1 §4 item 14)\n')


# ──────────────────────── T4: a pair that does not hold ──────────────────────

def _move_footprint(by):
    def change(data):
        data['walls'][5]['footprint'][0] += by
    return change


def _swap_first_walls(data):
    data['walls'][0], data['walls'][1] = data['walls'][1], data['walls'][0]


CASES = {
    'no truth file': (lambda _s, t: t.unlink(),
                      'has no truth file beside it'),
    'broken JSON': (lambda _s, t: t.write_text('{"walls": ['),
                    'is not a truth file: '),
    'not an object': (lambda _s, t: t.write_text('[]'),
                      'is not a truth file: not a JSON object'),
    'no spawns': (edit_truth(lambda d: d.pop('spawns')),
                  "is not a truth file: missing keys ['spawns']"),
    'a footprint of three': (edit_truth(lambda d: d['walls'][2]['footprint'].pop()),
                             'walls[2] is not a named footprint of four numbers'),
    'one SDF byte': (lambda s, _t: s.write_bytes(
                         s.read_bytes().replace(b'Seed: null.', b'Seed: nul1.')),
                     'records sdf_sha256 7416c531b374…, but'),
    'four spawns': (edit_truth(lambda d: d['spawns'].pop()),
                    ': 4 spawns, need 5'),
    'a yaw of 1e-6': (edit_truth(lambda d: d['spawns'][2].__setitem__(2, 1e-6)),
                      ': robot_2 spawn yaw 1e-06 rad is not 0 (S1 §4 item 10)'),
    'walls reordered': (edit_truth(_swap_first_walls),
                        "walls ['wall_south', 'wall_north',"),
    'a footprint moved 1e-6': (edit_truth(_move_footprint(1e-6)),
                               'maze_h2 footprint differs from'),
}


@pytest.mark.parametrize('case', CASES)
def test_t4_each_refusal(case, tmp_path, capsys):
    mutate, says = CASES[case]
    sdf, truth = copy_pair(tmp_path)
    mutate(sdf, truth)
    before = listing(tmp_path)
    err = refused(capsys, bo.load_room, sdf)
    assert says in err, err
    assert listing(tmp_path) == before                    # nothing written


def test_t4_a_footprint_moved_1e_10_is_accepted(tmp_path):
    sdf, truth = copy_pair(tmp_path)
    edit_truth(_move_footprint(1e-10))(sdf, truth)
    room = bo.load_room(sdf)
    assert 0 < footprint_gap(room) <= bo.ROOM_TOL


def test_t4_gw_also_needs_its_totals(tmp_path, capsys):
    sdf, truth = copy_pair(tmp_path)
    assert bo.load_room(sdf, require=('gw_box_face_totals',)).data[
        'gw_box_face_totals']['faces'] == 32
    edit_truth(lambda d: d.pop('gw_box_face_totals'))(sdf, truth)
    bo.load_room(sdf)                                     # others need no totals
    err = refused(capsys, bo.load_room, sdf, require=('gw_box_face_totals',))
    assert "missing keys ['gw_box_face_totals']" in err


# ───────────────────────────── T5: room_from_args ────────────────────────────

def test_t5_room_from_args(capsys):
    ns = argparse.Namespace(world_path=None, spawn_rev='08617b2')
    before = dict(vars(ns))
    assert bo.room_from_args(ns, {'--spawn-rev': ns.spawn_rev}) is None
    assert vars(ns) == before                             # flags untouched

    ns = argparse.Namespace(world_path=str(RKS), spawn_rev='08617b2')
    err = refused(capsys, bo.room_from_args, ns, {'--spawn-rev': ns.spawn_rev})
    assert err == ('REFUSED: --world-path and --spawn-rev both given: in a '
                   'generated room the spawns come from the truth file '
                   '(S1:267-269)\n')

    ns = argparse.Namespace(world_path=str(RKS), spawn_rev=None)
    assert bo.room_from_args(ns, {'--spawn-rev': None}) == bo.load_room(RKS)


def test_t5_through_a_parser():
    ap = argparse.ArgumentParser()
    bo.add_world_argument(ap)
    ap.add_argument('--spawn-rev', default=None)
    args = ap.parse_args([])
    assert args.world_path is None
    assert bo.room_from_args(args, {'--spawn-rev': args.spawn_rev}) is None
    args = ap.parse_args(['--world-path', str(RKS)])
    room = bo.room_from_args(args, {'--spawn-rev': args.spawn_rev})
    assert room.truth == TRK


# ─────────────────────────── T6: hashes and source ───────────────────────────

def test_t6_hashes_and_source():
    room = bo.load_room(RKS)
    assert room.world_sha256 == sha256(RKS) == room.data['sdf_sha256']
    assert room.truth_sha256 == sha256(TRK)
    row = next(r for r in read_tsv(MANIFEST) if r['seed'] == 'null')
    assert (row['sdf_sha256'], row['truth_sha256']) == \
        (room.world_sha256, room.truth_sha256)
    assert room.world_sha256.startswith('7416c531')
    assert room.truth_sha256.startswith('eb8c3962')
    assert room.source() == ('truth file worlds/gen/room_knowledge.truth.json '
                             f'(sha256 {room.truth_sha256[:12]}…)')


# ──────────────────── T7: corpus inputs and knowledge_world_only ─────────────

CORPUS = ['b3_room_74_a1_k0_cut1200_gated_extfix_robot0',
          'experiments/logs/b3',
          'experiments/logs/b3/runs.tsv',
          'experiments/logs/b3/b3_room_74_a1_k0',
          os.path.join(REPO_ROOT, 'experiments', 'logs', 'b3', 'x'),
          'experiments/maps/b3_room_74_a1_k0_cut60_gated_extfix_robot0.pgm']
NOT_CORPUS = ['b2maps_k0_cut60_robot0', 'b3test_b2rebuild_k0',
              'experiments/logs/b3test/x', 'experiments/logs/b3test',
              'experiments/logs/b2maps/b2maps_k0', 'worlds/gen/room_74.sdf',
              None]


@pytest.mark.parametrize('cwd', ['repo', 'elsewhere'])
def test_t7_corpus_inputs(cwd, tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(REPO_ROOT if cwd == 'repo' else tmp_path)
    for x in CORPUS:
        assert bo.is_corpus_input(x), x
        err = refused(capsys, bo.knowledge_world_only, 'partial_maps', x)
        assert err == ('REFUSED: partial_maps is a knowledge-world tool and '
                       f'takes no corpus input (S2 §1.2, X10): {x}\n')
    for x in NOT_CORPUS:
        assert not bo.is_corpus_input(x), x
    bo.knowledge_world_only('partial_maps', *NOT_CORPUS)


# ───────────── T8: the trial rooms, written by RG into tmp_path ──────────────

def _gen_state():
    return {p.name: sha256(p) for p in sorted(GEN_DIR.iterdir()) if p.is_file()}


@pytest.fixture(scope='module')
def trial_files(tmp_path_factory):
    """Rooms 74, 105 and 842 through RG's own write path, into tmp_path.

    Drawn with draw_room and a pool of our room only: a room's layout depends
    on its seed and clearance alone (the pool decides only whether it is a
    duplicate), and each SDF's sha256 is checked against CCT below. A full
    scan to seed 842 would take about 35 s.
    """
    radius, _where = rg.read_robot_radius()
    folder = tmp_path_factory.mktemp('trial')
    before = _gen_state()
    files = {}
    for seed in TRIAL:
        room = rg.draw_room(seed, TRIAL_CLEARANCE, radius, rg.pool_for(seed, {}))
        assert room['status'] == 'kept', (seed, room['reason'])
        files[seed] = rg.write_room(folder, room, COMMIT)
    assert _gen_state() == before                         # worlds/gen/ untouched
    assert sorted(p.name for p in folder.iterdir()) == sorted(
        f'room_{s}{ext}' for s in TRIAL for ext in ('.sdf', '.truth.json'))
    return files


def test_t8_trial_rooms_load(trial_files):
    cct = {int(r['seed']): r for r in read_tsv(CCT)
           if float(r['clearance_m']) == TRIAL_CLEARANCE}
    worst = 0.0
    for seed, f in trial_files.items():
        assert f['manifest'] is None
        assert f['sdf_sha256'] == cct[seed]['sdf_sha256'], seed   # S2 §1.1 (f)
        room = bo.load_room(f['sdf'])
        assert room.world_sha256 == f['sdf_sha256']
        assert room.truth_sha256 == f['truth_sha256']
        assert room.spawns == [(x, y) for x, y, _yaw in rg.SPAWNS]
        assert [n for n, _r in room.walls][:4] == [
            'wall_north', 'wall_south', 'wall_east', 'wall_west']
        gap = footprint_gap(room)
        print(f'T8 room_{seed}: {len(room.walls)} walls, largest footprint '
              f'difference {gap!r} m')
        worst = max(worst, gap)
    print(f'T8 largest footprint difference over rooms {TRIAL}: {worst!r} m')
    assert worst <= bo.ROOM_TOL


# ─────────────── T9: ruling 1.11, a corpus input needs a world ───────────────

@pytest.mark.parametrize('x', ['experiments/logs/b3/b3_room_74_a1_k0',
                               'b3_room_74_a1_k0_cut1200_gated_extfix_robot0'])
def test_t9_corpus_input_needs_a_world(x, capsys):
    ns = argparse.Namespace(world_path=None, spawn_rev=None)
    err = refused(capsys, bo.room_from_args, ns, {'--spawn-rev': None},
                  inputs=['b2maps_k0', x])
    assert err == (f'REFUSED: {x} is a corpus input and needs --world-path '
                   '(S2 v1.1 ruling 1.11)\n')
    ns = argparse.Namespace(world_path=str(RKS), spawn_rev=None)
    room = bo.room_from_args(ns, {'--spawn-rev': None}, inputs=['b2maps_k0', x])
    assert room.truth == TRK


def test_t9_other_inputs_need_no_world():
    ns = argparse.Namespace(world_path=None, spawn_rev=None)
    assert bo.room_from_args(ns, {'--spawn-rev': None},
                             inputs=NOT_CORPUS) is None
