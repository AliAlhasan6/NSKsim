"""graph_walls.py (GW) in a generated room: --world-path (b3).

docs/specs/SPEC_b3_step2.md v1.1, amendment 1, rulings 1.1-1.4 and 1.11. With
--world-path, A8-A11 read the room through its truth file: its walls for the
faces, its gw_box_face_totals in place of the six pre-registered numbers, and
its spawns for the registration. The validation file records spawn_rev null
and a room block; the graph JSONs do not change. Every refusal, exit 2, comes
before any map, bag or output is opened. Without --world-path, GW's output is
that of GW before b3 (at fcfce28) byte for byte.

main() runs on one synthetic map in tmp_path with --no-obs, so no bag is read.
The registration (robot_divergence.register_map, which reads B2's map->odom
logs) and the git reader of DOT_POSES are replaced by stubs that record what
they were given; the extraction, sdf_wall_faces, face_samples, validate_map
and print_validation are GW's own. No ROS, no corpus; git only for the test
against GW before b3, skipped where git cannot read it.

room_knowledge's walls equal the knowledge world's, so only another room shows
which path ran: trial room 74, drawn and written by room_gen into tmp_path as
b1's T8 and b2's FWT tests do, with robot_0's truth spawn moved so that the
spawns can only have come from its truth file.
"""

import hashlib
import importlib.util
import inspect
import json
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
SCRIPT = os.path.join(REPO_ROOT, 'experiments', 'analysis', 'graph_walls.py')
GEN = os.path.join(REPO_ROOT, 'experiments', 'gen')
GEN_DIR = Path(REPO_ROOT) / 'worlds' / 'gen'
RKS = GEN_DIR / 'room_knowledge.sdf'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gw = load(SCRIPT, 'graph_walls')
rg = load(os.path.join(GEN, 'room_gen.py'), 'room_gen')
# The modules GW imports inside its functions, by the sys.path GW set up.
import bag_overlap as bo                     # noqa: E402
import fit_world_transform as fwt            # noqa: E402
import robot_divergence as rd                # noqa: E402

DOT_POSES_08617B2 = [(0.86, 0.28), (0.0, 0.9), (-0.86, 0.28), (-0.53, -0.73),
                     (0.53, -0.73)]
STEM = 'b2maps_k0_cut1200_gated_extfix_robot0'
MOVED_SPAWN = (1.5, 0.3)
STAMP = ('20261025T000000Z', '2026-10-25T00:00:00+00:00')
RHO, ORIGIN = 0.1, (-4.0, -4.0)

# The validation file's keys as B2 stored them, in order:
# experiments/logs/graph_walls/_validation_20261004T021555Z.json.
B2_KEYS = ['spawn_rev', 'provenance', 'truth_note', 'world', 'predictions',
           'per_map', 'generated_utc']
KNOWLEDGE_TOTALS = (32, 212.0, 16, 209.6, 12, 128.8)


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# ──────────────────────────── inputs and stubs ───────────────────────────────

@pytest.fixture(scope='module')
def room74(tmp_path_factory):
    """Trial room 74 through room_gen's write path, robot_0's spawn moved."""
    folder = tmp_path_factory.mktemp('room74')
    radius, _where = rg.read_robot_radius()
    room = rg.draw_room(74, 2.0, radius, rg.pool_for(74, {}))
    assert room['status'] == 'kept'
    files = rg.write_room(folder, room, 'c0ffee1')
    truth = Path(files['truth'])
    data = json.loads(truth.read_text())
    data['spawns'][0] = [*MOVED_SPAWN, 0.0]
    truth.write_text(json.dumps(data, indent=2) + '\n')
    loaded = bo.load_room(files['sdf'], require=('gw_box_face_totals',))
    assert loaded.rects() != bo.world_walls()            # not the knowledge world
    assert loaded.spawns[0] == MOVED_SPAWN
    return loaded


def copy_pair(room, folder, stem='room_9'):
    """The room's pair under another stem, so its truth file can be edited."""
    folder.mkdir(parents=True, exist_ok=True)
    sdf, truth = folder / f'{stem}.sdf', folder / f'{stem}.truth.json'
    shutil.copyfile(room.world, sdf)
    shutil.copyfile(room.truth, truth)
    return sdf, truth


def edit_truth(truth, change):
    data = json.loads(truth.read_text())
    change(data)
    truth.write_text(json.dumps(data, indent=2) + '\n')


@pytest.fixture
def maps_dir(tmp_path):
    """One synthetic map: a 6 m square of walls, free inside, unknown outside."""
    grid = np.full((80, 80), gw.UNKNOWN, dtype=np.uint8)
    grid[10:70, 10:70] = gw.FREE
    for sl in ((slice(8, 10), slice(8, 72)), (slice(70, 72), slice(8, 72)),
               (slice(8, 72), slice(8, 10)), (slice(8, 72), slice(70, 72))):
        grid[sl] = gw.OCC
    folder = tmp_path / 'maps'
    folder.mkdir()
    h, w = grid.shape
    with open(folder / f'{STEM}.pgm', 'wb') as fh:
        fh.write(f'P5\n{w} {h}\n255\n'.encode())
        fh.write(grid[::-1, :].tobytes())        # convention A: row 0 = max y
    (folder / f'{STEM}.yaml').write_text(
        f'image: {STEM}.pgm\nmode: trinary\nresolution: {RHO!r}\n'
        f'origin: [{ORIGIN[0]!r}, {ORIGIN[1]!r}, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return folder


class Stubs:
    """The registration and DOT_POSES, stubbed; the map and world reads, watched."""

    def __init__(self):
        self.revs, self.registered, self.maps_read = [], [], []
        self.knowledge_reads = 0
        self.spawn_tables = []

    def install(self, monkeypatch, module=gw):
        real_graph = module.graph_and_elements
        real_walls = bo.world_walls_named
        real_validate = module.validate_map

        def graph_and_elements(stem, *a, **kw):
            self.maps_read.append(stem)
            return real_graph(stem, *a, **kw)

        def world_walls_named(sdf=None):
            self.knowledge_reads += sdf is None
            return real_walls(sdf)

        def validate_map(graph, ew, spawn_table, *a, **kw):
            self.spawn_tables.append(list(spawn_table))
            return real_validate(graph, ew, spawn_table, *a, **kw)

        def register_map(k, cut, spawn_xy, variant='', **paths):
            self.registered.append((k, cut, tuple(spawn_xy), variant))
            return {'yaml_origin': list(ORIGIN)}

        def resolve_spawn_poses(rev):
            self.revs.append(rev)
            return list(DOT_POSES_08617B2)

        monkeypatch.setattr(module, 'graph_and_elements', graph_and_elements)
        monkeypatch.setattr(module, 'validate_map', validate_map)
        monkeypatch.setattr(bo, 'world_walls_named', world_walls_named)
        monkeypatch.setattr(rd, 'register_map', register_map)
        monkeypatch.setattr(fwt, 'resolve_spawn_poses', resolve_spawn_poses)
        monkeypatch.setattr(fwt, 'utc_stamp', lambda: STAMP)
        return self


def run_main(monkeypatch, capsys, *args, module=gw):
    """GW's main() on `args`: (exit code, stdout, stderr)."""
    monkeypatch.setattr(sys, 'argv', ['graph_walls.py', *args])
    capsys.readouterr()
    try:
        code = module.main()
    except SystemExit as exc:
        code = exc.code
    out = capsys.readouterr()
    return code, out.out, out.err


def written(folder):
    folder = Path(folder)
    if not folder.exists():
        return None
    return {p.name: p.read_bytes() for p in sorted(folder.iterdir())}


def base_args(maps_dir, out):
    return ['--map', STEM, '--maps-dir', str(maps_dir), '--out', str(out),
            '--no-obs']


# ──────────────────── sdf_wall_faces: the knowledge world ────────────────────

def test_sdf_wall_faces_without_a_room_is_todays(monkeypatch):
    sig = inspect.signature(gw.sdf_wall_faces)
    assert list(sig.parameters) == ['l_min', 'room']
    assert sig.parameters['room'].default is None
    stubs = Stubs().install(monkeypatch)
    world = gw.sdf_wall_faces(gw.L_MIN)
    assert stubs.knowledge_reads == 1                  # the SDF, as before
    assert world == gw.sdf_wall_faces(gw.L_MIN, None)
    assert world['rects'] == bo.world_walls_named()
    totals = (len(world['faces']), sum(f['length'] for f in world['faces']),
              len(world['long_faces']),
              sum(f['length'] for f in world['long_faces']),
              len(world['inward']), world['inward_length_m'])
    assert all(abs(a - b) <= 1e-9 for a, b in zip(totals, KNOWLEDGE_TOTALS))
    assert (gw.SDF_FACES_TOTAL, gw.SDF_LENGTH_TOTAL_M, gw.SDF_LONG_FACES,
            gw.SDF_LONG_LENGTH_M, gw.SDF_INWARD_FACES,
            gw.SDF_INWARD_LENGTH_M) == KNOWLEDGE_TOTALS


def test_without_a_room_a_moved_literal_still_dies_as_today(monkeypatch, capsys):
    monkeypatch.setattr(gw, 'SDF_INWARD_LENGTH_M', 128.9)
    with pytest.raises(SystemExit) as exc:
        gw.sdf_wall_faces(gw.L_MIN)
    assert exc.value.code == 2
    assert capsys.readouterr().err == (
        'graph_walls: the world SDF gives inward m = 128.8, not the '
        'pre-registered 128.9. §1 and A9 are stated in terms of those numbers, '
        'so they no longer describe this world.\n')


# ──────────────────────── sdf_wall_faces: in a room ──────────────────────────

def test_room_knowledge_gives_the_knowledge_worlds_faces_from_its_truth_file(
        monkeypatch):
    room = bo.load_room(RKS, require=('gw_box_face_totals',))
    stubs = Stubs().install(monkeypatch)
    world = gw.sdf_wall_faces(gw.L_MIN, room)
    assert stubs.knowledge_reads == 0                  # the truth file's walls
    assert world == gw.sdf_wall_faces(gw.L_MIN)
    assert gw.room_face_totals(room) == KNOWLEDGE_TOTALS


def test_room_74_gives_its_own_walls_and_totals(room74, monkeypatch):
    stubs = Stubs().install(monkeypatch)
    world = gw.sdf_wall_faces(gw.L_MIN, room74)
    assert stubs.knowledge_reads == 0
    assert world['rects'] == room74.walls
    assert world != gw.sdf_wall_faces(gw.L_MIN)
    want = room74.data['gw_box_face_totals']
    assert gw.room_face_totals(room74) == tuple(want[k] for k in gw.ROOM_TOTAL_KEYS)
    assert (len(world['faces']), len(world['long_faces']), len(world['inward'])) \
        == (want['faces'], want['long_faces'], want['inward_faces']) == (40, 20, 16)
    for got, key in ((sum(f['length'] for f in world['faces']), 'length_m'),
                     (sum(f['length'] for f in world['long_faces']), 'long_length_m'),
                     (world['inward_length_m'], 'inward_length_m')):
        assert abs(got - want[key]) <= gw.SDF_LENGTH_TOL_M, key


@pytest.mark.parametrize('key', ['faces', 'length_m', 'long_faces',
                                 'long_length_m', 'inward_faces',
                                 'inward_length_m'])
def test_a_room_whose_totals_disagree_with_its_walls_is_refused(
        key, room74, tmp_path, capsys):
    sdf, truth = copy_pair(room74, tmp_path)
    edit_truth(truth, lambda d: d['gw_box_face_totals'].__setitem__(
        key, d['gw_box_face_totals'][key] + 1))
    room = bo.load_room(sdf, require=('gw_box_face_totals',))   # R1-R6 hold
    capsys.readouterr()
    with pytest.raises(SystemExit) as exc:
        gw.sdf_wall_faces(gw.L_MIN, room)
    assert exc.value.code == 2
    err = capsys.readouterr().err
    assert err.startswith(f'REFUSED: {truth}: its walls give ') and \
        err.count('\n') == 1, err
    assert f'but its gw_box_face_totals records {key} ' in err


def test_a_room_whose_totals_are_not_numbers_is_refused(room74, tmp_path, capsys):
    sdf, truth = copy_pair(room74, tmp_path)
    edit_truth(truth, lambda d: d['gw_box_face_totals'].update(
        faces=True, inward_length_m='157.16'))
    room = bo.load_room(sdf, require=('gw_box_face_totals',))
    capsys.readouterr()
    with pytest.raises(SystemExit) as exc:
        gw.sdf_wall_faces(gw.L_MIN, room)
    assert exc.value.code == 2
    assert capsys.readouterr().err == (
        f'REFUSED: {truth} is not a truth file: gw_box_face_totals has no '
        "number for ['faces', 'inward_length_m']\n")


# ─────────────── main() with --world-path: walls, spawns, record ─────────────

def test_a_room_gives_its_walls_spawns_and_the_validation_record(
        room74, maps_dir, tmp_path, monkeypatch, capsys):
    stubs = Stubs().install(monkeypatch)
    out = tmp_path / 'room_out'
    code, stdout, err = run_main(monkeypatch, capsys, *base_args(maps_dir, out),
                                 '--world-path', str(room74.world))
    assert (code, err) == (0, ''), err
    # The knowledge world is never read, and no DOT_POSES from git.
    assert stubs.knowledge_reads == 0 and stubs.revs == []
    # The room's spawns: robot_0's moved one for the registration and the
    # elements, and the whole table for A10.
    assert stubs.registered == [(0, 1200, MOVED_SPAWN, '_gated_extfix')]
    assert stubs.spawn_tables == [room74.spawns]
    assert f'  world: {room74.world}; A8-A11 read its walls, totals and ' \
           f'spawns from {room74.source()}' in stdout.splitlines()

    files = written(out)
    assert sorted(files) == sorted([f'{STEM}.json', f'_validation_{STAMP[0]}.json'])
    rec = json.loads(files[f'_validation_{STAMP[0]}.json'])
    assert list(rec) == B2_KEYS[:1] + ['room'] + B2_KEYS[1:]
    assert rec['spawn_rev'] is None
    assert rec['room'] == {'world': str(room74.world.resolve()),
                           'world_sha256': sha256(room74.world),
                           'truth': str(room74.truth.resolve()),
                           'truth_sha256': sha256(room74.truth)}
    want = room74.data['gw_box_face_totals']
    assert (rec['world']['faces'], rec['world']['inward_faces']) == (40, 16)
    assert abs(rec['world']['inward_length_m'] - want['inward_length_m']) <= 1e-6
    assert list(rec['per_map']) == [STEM]

    # The graph JSON reads no world: byte for byte the run without one.
    Stubs().install(monkeypatch)
    out0 = tmp_path / 'noworld_out'
    code, _o, _e = run_main(monkeypatch, capsys, *base_args(maps_dir, out0))
    assert code == 0
    files0 = written(out0)
    assert files0[f'{STEM}.json'] == files[f'{STEM}.json']
    rec0 = json.loads(files0[f'_validation_{STAMP[0]}.json'])
    assert rec0['world'] != rec['world']         # the two paths read two worlds


def test_room_knowledge_names_its_files_by_repo_path(maps_dir, tmp_path,
                                                     monkeypatch, capsys):
    stubs = Stubs().install(monkeypatch)
    out = tmp_path / 'out'
    code, _o, err = run_main(monkeypatch, capsys, *base_args(maps_dir, out),
                             '--world-path', str(RKS))
    assert (code, err) == (0, '')
    assert stubs.registered == [(0, 1200, DOT_POSES_08617B2[0], '_gated_extfix')]
    rec = json.loads(written(out)[f'_validation_{STAMP[0]}.json'])
    assert rec['room'] == {
        'world': 'worlds/gen/room_knowledge.sdf', 'world_sha256': sha256(RKS),
        'truth': 'worlds/gen/room_knowledge.truth.json',
        'truth_sha256': sha256(GEN_DIR / 'room_knowledge.truth.json')}


# ───────── main() without --world-path: GW before b3's output, byte for byte ─────

# b2's commit, where this work began. GW is unchanged there since dc5e2a3.
GW_BEFORE = 'fcfce28'


def gw_before():
    """graph_walls.py at GW_BEFORE, run from its own path so its REPO_ROOT
    holds."""
    try:
        src = subprocess.run(['git', 'show', f'{GW_BEFORE}:experiments/analysis/graph_walls.py'],
                             cwd=REPO_ROOT, capture_output=True, text=True,
                             check=True).stdout
    except (FileNotFoundError, subprocess.CalledProcessError):
        return None
    module = type(sys)('graph_walls_before')
    module.__file__ = SCRIPT
    exec(compile(src, SCRIPT, 'exec'), module.__dict__)
    return module


BEFORE = gw_before()


@pytest.mark.skipif(BEFORE is None, reason=f'git cannot read graph_walls.py at {GW_BEFORE}')
@pytest.mark.parametrize('extra', [[], ['--spawn-rev', '08617b2'],
                                   ['--spawn-rev', 'fc050c4'], ['--no-validate'],
                                   ['--no-json']])
def test_without_a_world_the_output_is_as_before_b3(extra, maps_dir, tmp_path,
                                             monkeypatch, capsys):
    out = tmp_path / 'out'
    runs = {}
    for name, module in (('before', BEFORE), ('now', gw)):
        stubs = Stubs().install(monkeypatch, module)
        code, stdout, err = run_main(monkeypatch, capsys,
                                     *base_args(maps_dir, out), *extra,
                                     module=module)
        runs[name] = (code, stdout, err, written(out), stubs.revs,
                      stubs.registered, stubs.knowledge_reads)
        if out.exists():
            shutil.rmtree(out)
        monkeypatch.undo()
    assert runs['now'] == runs['before']
    code, _stdout, err, files, revs, _reg, reads = runs['now']
    assert (code, err) == (0, '')
    if '--no-validate' in extra or '--no-json' in extra:
        assert files is None or sorted(files) == [f'{STEM}.json']
    else:
        rec = json.loads(files[f'_validation_{STAMP[0]}.json'])
        assert list(rec) == B2_KEYS
        assert rec['spawn_rev'] == revs[0] == (extra[1] if extra else '08617b2')
        assert reads == 1


@pytest.mark.skipif(BEFORE is None, reason=f'git cannot read graph_walls.py at {GW_BEFORE}')
def test_without_a_world_no_validate_skips_the_totals_check_as_before_b3(
        maps_dir, tmp_path, monkeypatch, capsys):
    """At fcfce28 the totals check (sdf_wall_faces) ran only inside A8-A11,
    so --no-validate never ran it; without --world-path it still does not.
    With a pre-registered literal moved, --no-validate exits 0 and writes the
    graph JSON alone, and without it GW stops at the check, exit 2: the same
    for GW at fcfce28 and now, stdout and stderr included."""
    runs = {}
    for name, module in (('before', BEFORE), ('now', gw)):
        for extra in (['--no-validate'], []):
            monkeypatch.setattr(module, 'SDF_INWARD_LENGTH_M', 128.9)
            Stubs().install(monkeypatch, module)
            out = tmp_path / 'out'
            code, stdout, err = run_main(monkeypatch, capsys,
                                         *base_args(maps_dir, out), *extra,
                                         module=module)
            runs[(name, bool(extra))] = (code, stdout, err, written(out))
            if out.exists():
                shutil.rmtree(out)
            monkeypatch.undo()
    for skip in (True, False):
        assert runs[('now', skip)] == runs[('before', skip)]
    code, _o, err, files = runs[('now', True)]
    assert (code, err, sorted(files)) == (0, '', [f'{STEM}.json'])
    code, _o, err, files = runs[('now', False)]
    assert code == 2 and files is None
    assert err.startswith('graph_walls: the world SDF gives inward m = 128.8, not '
                          'the pre-registered 128.9.')


# ─────────── refusals: exit 2, before any map, bag or output is opened ───────

def _no_truth(room, tmp_path):
    world = tmp_path / 'pair' / 'room_9.sdf'
    world.parent.mkdir()
    shutil.copyfile(room.world, world)
    return ['--world-path', str(world)], 'has no truth file beside it'


def _no_totals(room, tmp_path):
    sdf, truth = copy_pair(room, tmp_path / 'pair')
    edit_truth(truth, lambda d: d.pop('gw_box_face_totals'))
    return ['--world-path', str(sdf)], "missing keys ['gw_box_face_totals']"


def _totals_off(room, tmp_path):
    sdf, truth = copy_pair(room, tmp_path / 'pair')
    edit_truth(truth, lambda d: d['gw_box_face_totals'].__setitem__(
        'inward_length_m', 158.16))
    return ['--world-path', str(sdf)], (
        'its walls give inward m = 157.16, but its gw_box_face_totals records '
        'inward_length_m 158.16')


REFUSALS = {
    'a world with no truth file': _no_truth,
    'a truth file without gw_box_face_totals': _no_totals,
    'a room whose totals disagree with its walls': _totals_off,
    '--spawn-rev with --world-path': lambda room, _t: (
        ['--world-path', str(room.world), '--spawn-rev', '08617b2'],
        '--world-path and --spawn-rev both given'),
    'a corpus map stem without --world-path': lambda _r, _t: (
        ['--map', 'b3_room_74_a1_k0_cut1200_gated_extfix_robot0'],
        'b3_room_74_a1_k0_cut1200_gated_extfix_robot0 is a corpus input'),
    'a corpus maps folder without --world-path': lambda _r, t: (
        ['--maps-dir', str(t / 'b3_room_74_a1_k0')],
        f'{t / "b3_room_74_a1_k0"} is a corpus input'),
    # No b3_ in its name: refused for lying under experiments/logs/b3/.
    'an out folder under experiments/logs/b3/ without --world-path': lambda _r, _t: (
        ['--out', 'experiments/logs/b3/x'],
        'experiments/logs/b3/x is a corpus input'),
}


@pytest.mark.parametrize('case', REFUSALS)
def test_refusals_come_before_anything_is_opened(case, room74, maps_dir, tmp_path,
                                                 monkeypatch, capsys):
    extra, says = REFUSALS[case](room74, tmp_path)
    stubs = Stubs().install(monkeypatch)
    out = tmp_path / 'out'
    code, stdout, err = run_main(monkeypatch, capsys, *base_args(maps_dir, out),
                                 *extra)
    assert code == 2
    assert err.startswith('REFUSED: ') and err.count('\n') == 1 and says in err, err
    assert stdout == ''
    assert stubs.maps_read == [] and stubs.registered == [] and stubs.revs == []
    assert written(out) is None
    assert not Path(REPO_ROOT, 'experiments', 'logs', 'b3', 'x').exists()


def test_the_judges_calls_are_unchanged():
    """SJ:2057 and EJ:1426 call sdf_wall_faces(gw.L_MIN): one argument, the
    knowledge world, as today."""
    for rel in ('experiments/analysis/schema_judge.py',
                'experiments/analysis/edges_judge.py'):
        text = Path(REPO_ROOT, rel).read_text()
        assert 'gw.sdf_wall_faces(gw.L_MIN)' in text, rel
        assert 'sdf_wall_faces(gw.L_MIN,' not in text, rel
    assert math.isclose(gw.L_MIN, 0.5)
