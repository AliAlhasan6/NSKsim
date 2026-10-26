"""run_health.py (RH) in a generated room: --world-path (b4).

docs/specs/SPEC_b3_step2.md v1.2: amendment 1, rulings 1.1-1.4 and 1.11, and
amendment 2, rulings 2.3 and 2.6. With --world-path, COVERAGE's boundary walls
are the truth file's walls of the four names RH uses, and R4/R5's anchor is
the truth file's spawn of robot K. Exactly two lines change: R4's anchor line
reads "truth-file spawn", and COVERAGE's boundary-walls line names the truth
file. No line names DOT_POSES or a git revision as the spawn source, on any
path, passing or failing. Every refusal, exit 2, comes before any bag, log or
output is opened. Without --world-path, RH's output is RH before b4's (at
76d94b3) byte for byte.

main() runs with every bag reader stubbed: the analysis window, the truth and
transform series, the truth trajectory and the final map come from small
synthetic inputs, and the two reads of files CI does not install (the burger
SDF, through rate_facts() and lidar_max_range()) return the values the b2maps
logs printed. The git reader of DOT_POSES is a stub that records the revision
it was asked for. No ROS, no corpus; git only for the test against RH before
b4, skipped where git cannot read it.

room_knowledge's walls and spawns equal the knowledge world's, so only another
room shows which path ran: trial room 74, drawn and written by room_gen into
tmp_path as b1's T8 and b2's and b3's tests do, with robot_0's truth spawn
moved, and, for COVERAGE, a copy with wall_north moved 1 m inward.
"""

import hashlib
import importlib.util
import json
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
SCRIPT = os.path.join(REPO_ROOT, 'experiments', 'analysis', 'run_health.py')
GEN = os.path.join(REPO_ROOT, 'experiments', 'gen')
RKS = Path(REPO_ROOT) / 'worlds' / 'gen' / 'room_knowledge.sdf'
RKT = Path(REPO_ROOT) / 'worlds' / 'gen' / 'room_knowledge.truth.json'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


rh = load(SCRIPT, 'run_health')
rg = load(os.path.join(GEN, 'room_gen.py'), 'room_gen')
se = load(os.path.join(REPO_ROOT, 'experiments', 'corpus', 'stage_equiv.py'),
          'stage_equiv')
import bag_overlap as bo                     # noqa: E402  (RH's own, by its sys.path)

DOT_POSES_08617B2 = [(0.86, 0.28), (0.0, 0.9), (-0.86, 0.28), (-0.53, -0.73),
                     (0.53, -0.73)]
MOVED_SPAWN = (1.5, 0.3)
# What rate_facts() and lidar_max_range() read on the rig, as
# experiments/logs/b2maps/b2maps_k0_health.log printed them.
FACTS = {'diffdrive_hz': 50.0, 'diffdrive_nominal_hz': 30.0, 'diffdrive_ignored': True,
         'diffdrive_src': '/opt/ros/jazzy/share/turtlebot3_gazebo/models/'
                          'turtlebot3_burger/model.sdf:394',
         'truth_hz': 20.0,
         'truth_src': 'ros2_ws/src/nsk_swarm/launch/swarm_sim.launch.py:240'}
REACH = (8.0, 'ros2_ws/src/nsk_swarm/launch/swarm_sim.launch.py:102; stock 3.50 m '
              'at model.sdf:153')
# The knowledge world's four boundary walls, (x0, x1, y0, y1), from
# knowledge_world.sdf's poses and sizes (20.2 x 0.1 at +-10 m).
KNOWLEDGE_BOUNDARY = [(-10.1, 10.1, 9.95, 10.05), (-10.1, 10.1, -10.05, -9.95),
                      (9.95, 10.05, -10.1, 10.1), (-10.05, -9.95, -10.1, 10.1)]
# Lines that would name the spawn source as git's or the knowledge world's.
NOT_IN_A_ROOM = ('DOT_POSES', '08617b2', 'fc050c4', 'spawn-rev', 'spawn rev',
                 'revision', 'knowledge_world')
BAG = 'experiments/logs/b2maps/b2maps_k0'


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
    loaded = bo.load_room(files['sdf'])
    assert loaded.rects() != bo.world_walls()            # not the knowledge world
    assert loaded.spawns[0] == MOVED_SPAWN
    assert [n for n, _ in loaded.walls[:4]] == list(rh.BOUNDARY_WALLS)
    return loaded


def edited_pair(room, folder, sdf_edit, truth_edit, stem='room_9'):
    """The room's pair under another stem, both files edited and the truth
    file's sdf_sha256 made the edited world's, so load_room() accepts it."""
    folder.mkdir(parents=True, exist_ok=True)
    sdf, truth = folder / f'{stem}.sdf', folder / f'{stem}.truth.json'
    sdf.write_text(sdf_edit(Path(room.world).read_text()))
    data = json.loads(Path(room.truth).read_text())
    truth_edit(data)
    data['sdf_sha256'] = sha256(sdf)
    truth.write_text(json.dumps(data, indent=2) + '\n')
    return sdf


def move_north_wall(room, folder, dy=-1.0):
    """wall_north moved by dy in both files."""
    def sdf_edit(text):
        block = re.search(r'<model name="wall_north">.*?</model>', text, re.S).group(0)
        pose = re.search(r'<pose>([^<]+)</pose>', block).group(1).split()
        pose[1] = f'{float(pose[1]) + dy:.4f}'
        return text.replace(block, re.sub(r'<pose>[^<]+</pose>',
                                          f'<pose>{" ".join(pose)}</pose>', block))

    def truth_edit(data):
        (wall,) = [w for w in data['walls'] if w['name'] == 'wall_north']
        fp = wall['footprint']
        wall['footprint'] = [fp[0], fp[1], fp[2] + dy, fp[3] + dy]
        wall['centre'][1] += dy
    return edited_pair(room, folder, sdf_edit, truth_edit, 'room_north')


def rename_east_wall(room, folder):
    """wall_east renamed in both files: a pair that holds together but has no
    wall_east."""
    def truth_edit(data):
        for w in data['walls']:
            if w['name'] == 'wall_east':
                w['name'] = 'wall_eask'
    return edited_pair(room, folder,
                       lambda t: t.replace('"wall_east"', '"wall_eask"'),
                       truth_edit, 'room_noeast')


def series(anchor, n=200):
    """A truth-driven robot K: poses near `anchor`, the transforms a correct
    truth_odom_tf publishes for them against `anchor`, and a wheel series that
    drifts a degree a sample (R5)."""
    truth, tf_pairs, wheel = {}, [], []
    a = (anchor[0], anchor[1], 0.0)
    for i in range(n):
        ns = 1_000_000_000 + i * 50_000_000                     # 20 Hz
        pose = (a[0] + i * 0.01, a[1] + i * 0.005, math.radians(i * 1.7))
        truth[ns] = pose
        x, y, t = rh._inv_compose(a, pose)
        tf_pairs.append((ns, x, y, t, 0.0))
        wheel.append((ns, t + math.radians(i * 1.0)))
    return truth, tf_pairs, wheel


WINDOW = rh.window_from(1.0, 9.95, 1790203872.243517, 1790203872.243517 + 9.95 / 0.97,
                        10.95, '/robot_0/cmd_vel')


def a_map():
    w, h = 6, 5
    g = np.full((h, w), -1, dtype=np.int16)
    g[2, 1:4] = 0
    g[3, 1:4] = 100
    return {'count': 85, 'recv_s': 12.0, 'stamp_s': 210.5, 'frame_id': 'robot_0/map',
            'w': w, 'h': h, 'res': 0.5, 'ox': -1.0, 'oy': 2.0, 'yaw': 0.0,
            'data': g.ravel()}


class Stubs:
    """Every bag reader and the DOT_POSES reader, stubbed and watched."""

    def __init__(self, anchor=DOT_POSES_08617B2[0], xy=((0.0, 9.0),), window=True,
                 tf=True, truth=True):
        self.truth, self.tf_pairs, self.wheel = series(anchor)
        if not tf:
            self.tf_pairs = []
        if not truth:
            self.truth = {}
        self.xy = np.array(xy, dtype=float).reshape(-1, 2)
        self.window = window
        self.revs, self.calls = [], []

    def install(self, monkeypatch, module=rh):
        def rate_facts():
            self.calls.append('rate_facts')
            return dict(FACTS)

        def lidar_max_range():
            self.calls.append('lidar_max_range')
            return REACH

        def read_analysis_window(bag, robot, min_sim):
            self.calls.append('window')
            return (WINDOW, None) if self.window else (None, 'no nonzero command')

        def read_truth_tf_series(bag, robot):
            self.calls.append('truth_tf')
            return self.truth, self.tf_pairs, self.wheel, None

        def read_truth_xy(bag, robot):
            self.calls.append('truth_xy')
            return self.xy

        def read_last_map(bag, robot):
            self.calls.append('map')
            return a_map()

        def read_log(path):
            self.calls.append('log')
            return []

        def resolve_spawn_poses(rev):
            self.revs.append(rev)
            return list(DOT_POSES_08617B2)

        for name, fn in (('rate_facts', rate_facts), ('lidar_max_range', lidar_max_range),
                         ('read_analysis_window', read_analysis_window),
                         ('read_truth_tf_series', read_truth_tf_series),
                         ('read_truth_xy', read_truth_xy), ('read_last_map', read_last_map),
                         ('read_log', read_log),
                         ('resolve_spawn_poses', resolve_spawn_poses)):
            monkeypatch.setattr(module, name, fn)
        return self


def run_main(monkeypatch, capsys, *args, module=rh):
    """RH's main() on `args`: (exit code, stdout, stderr)."""
    monkeypatch.setattr(sys, 'argv', ['run_health.py', *args])
    capsys.readouterr()
    try:
        code = module.main()
    except SystemExit as exc:
        code = exc.code
    out = capsys.readouterr()
    return code, out.out, out.err


def lines_with(text, start):
    return [ln for ln in text.split('\n') if ln.startswith(start)]


def written(folder):
    folder = Path(folder)
    if not folder.exists():
        return None
    return {p.name: p.read_bytes() for p in sorted(folder.rglob('*')) if p.is_file()}


# ───────────────── boundary_rects: today's, room_knowledge's, a room's ───────

def test_boundary_rects_without_a_room_is_todays():
    got = rh.boundary_rects()
    assert len(got) == 4
    for rect, want in zip(got, KNOWLEDGE_BOUNDARY):
        assert rect == pytest.approx(want, abs=1e-12)


def test_boundary_rects_for_room_knowledge_equals_todays(monkeypatch):
    room = bo.load_room(RKS)
    reads = []
    real = rh.world_walls_named
    monkeypatch.setattr(rh, 'world_walls_named',
                        lambda *a: reads.append(a) or real(*a))
    assert rh.boundary_rects(room) == rh.boundary_rects()
    assert reads == [()]                     # only today's call read the SDF


def test_closest_approach_keeps_its_values_with_room_knowledge():
    """test_run_health.py's two COVERAGE anchors (b2maps_e0's 3.897 m, and a
    sample 3.0 m from the west wall's inner face), on room_knowledge's walls."""
    rects = rh.boundary_rects(bo.load_room(RKS))
    assert rh.closest_approach([(-6.053, 3.487)], rects) == pytest.approx(3.897, abs=1e-3)
    assert rh.closest_approach([(-6.053, 3.487), (-6.95, 0.0)],
                               rects) == pytest.approx(3.0, abs=1e-6)


def test_boundary_rects_takes_a_rooms_walls_from_its_truth_file(room74, tmp_path):
    room = bo.load_room(move_north_wall(room74, tmp_path))
    got = rh.boundary_rects(room)
    assert got[0] == pytest.approx((-10.1, 10.1, 8.95, 9.05), abs=1e-9)
    assert got[1:] == rh.boundary_rects()[1:]
    assert got == [dict(room.walls)[n] for n in rh.BOUNDARY_WALLS]


def test_boundary_rects_refuses_a_room_without_the_four_walls(room74, capsys):
    room = room74._replace(walls=[w for w in room74.walls if w[0] != 'wall_east'])
    with pytest.raises(SystemExit) as exc:
        rh.boundary_rects(room)
    assert exc.value.code == 2
    err = capsys.readouterr().err
    assert err == (f"REFUSED: {room.truth} has no wall(s) ['wall_east']; the outer "
                   'boundary cannot be identified, so the coverage criterion has no '
                   'target\n')


# ─────── main() in a room: the two relabelled lines, on every path ──────────

ROOM_PATHS = {
    # case: (Stubs kwargs, R4/R5's verdict, COVERAGE's, exit)
    'R4 and COVERAGE pass': (dict(anchor=MOVED_SPAWN), 'PASS', 'PASS', 0),
    'R4 fails on the wrong anchor': (dict(), 'FAIL', 'PASS', 1),
    'R4 fails with no transform': (dict(anchor=MOVED_SPAWN, tf=False), 'FAIL', 'PASS', 1),
    'R4 fails with no truth': (dict(anchor=MOVED_SPAWN, truth=False), 'FAIL', 'PASS', 1),
    'R4 not evaluated, no window': (dict(anchor=MOVED_SPAWN, window=False),
                                    'NOT EVALUATED', 'PASS', 3),
    'COVERAGE fails out of range': (dict(anchor=MOVED_SPAWN, xy=((0.0, 0.0),)),
                                    'PASS', 'FAIL', 1),
    'COVERAGE fails with no samples': (dict(anchor=MOVED_SPAWN, xy=()), 'PASS', 'FAIL', 1),
}


@pytest.mark.parametrize('case', ROOM_PATHS)
def test_in_a_room_no_line_names_dot_poses_or_a_revision(case, room74, monkeypatch,
                                                          capsys):
    kwargs, r45, coverage, exit_code = ROOM_PATHS[case]
    stubs = Stubs(**kwargs).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                              '--truth-tf', '--world-path', str(room74.world))
    assert code == exit_code, out + err
    assert lines_with(out, '  anchor A = ') == [
        '  anchor A = truth-file spawn of robot_0: (+1.5000, +0.3000, +0.0000 deg)']
    assert lines_with(out, '  boundary walls') == [
        '  boundary walls      wall_north, wall_south, wall_east, wall_west  '
        f'({room74.source()})']
    assert f'  R4/R5     {r45}' in out and f'  COVERAGE  {coverage}' in out
    for word in NOT_IN_A_ROOM:
        assert word not in out + err, (word, case)
    assert stubs.revs == []                         # no DOT_POSES read from git
    # The launch file is still read for the lidar range and the truth rate.
    assert {'rate_facts', 'lidar_max_range'} <= set(stubs.calls)


def test_in_a_room_coverage_reads_the_truth_files_walls(room74, tmp_path, monkeypatch,
                                                        capsys):
    """wall_north 1 m inward: a sample at y = 8.0 is 0.95 m from it, against
    1.95 m from the knowledge world's."""
    world = move_north_wall(room74, tmp_path)
    for extra, want in (([], '1.950'), (['--world-path', str(world)], '0.950')):
        Stubs(xy=((0.0, 8.0),)).install(monkeypatch)
        _code, out, _err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                                    *extra)
        assert lines_with(out, '  closest approach') == [
            f'  closest approach    {want} m  at (+0.000, +8.000)'], extra
        monkeypatch.undo()


def test_room_knowledge_changes_exactly_two_lines(tmp_path, monkeypatch, capsys):
    """S2 v1.2, ruling 2.6, at unit scale: with room_knowledge's pair RH
    differs from RH without a world in R4's anchor line and COVERAGE's
    boundary-walls line, and, by each run's own --save-map, R7's four
    output-path lines; stage_equiv.py's gate accepts exactly that."""
    outs, stems = {}, {}
    for name, extra in (('noworld', []), ('world', ['--world-path', str(RKS)])):
        stems[name] = str(tmp_path / name / 'b2maps_k0_online_robot0')
        stubs = Stubs().install(monkeypatch)
        code, outs[name], err = run_main(
            monkeypatch, capsys, '--bag', BAG, '--robot', '0', '--truth-tf',
            '--save-map', stems[name], *extra)
        assert (code, err, stubs.revs) == (0, '', ['08617b2'] if not extra else [])
        monkeypatch.undo()
    a, b = outs['noworld'].split('\n'), outs['world'].split('\n')
    assert len(a) == len(b)
    differ = [(x, y) for x, y in zip(a, b) if x != y]
    source = f'truth file worlds/gen/room_knowledge.truth.json (sha256 {sha256(RKT)[:12]}…)'
    assert differ[0] == ('  anchor A = spawn of robot_0: (+0.8600, +0.2800, +0.0000 deg)',
                         '  anchor A = truth-file spawn of robot_0: '
                         '(+0.8600, +0.2800, +0.0000 deg)')
    assert differ[-1] == (se.RH_WALLS, se.RH_WALLS.replace('(knowledge_world.sdf)',
                                                           f'({source})'))
    assert len(differ) == 6 and all(stems['noworld'] in x for x, _y in differ[1:5])
    ok, detail = se.compare_rh_lines(outs['noworld'], outs['world'],
                                     (stems['noworld'], stems['world']), sha256(RKT))
    assert ok, detail
    kinds = [d['kind'] for d in se.rh_line_differences(
        outs['noworld'], outs['world'], (stems['noworld'], stems['world']),
        sha256(RKT))[0]]
    assert kinds == ["R4's anchor line", "R7's wrote line (pgm)", "R7's wrote line (png)",
                     "R7's wrote line (yaml)", "R7's check-it line",
                     "COVERAGE's boundary-walls line"]


# ──────────────── without --world-path: today's lines and spawn rev ─────────

@pytest.mark.parametrize('extra, rev', [([], '08617b2'),
                                        (['--spawn-rev', '08617b2'], '08617b2'),
                                        (['--spawn-rev', 'fc050c4'], 'fc050c4')])
def test_without_a_world_the_spawn_rev_defaults_to_08617b2(extra, rev, monkeypatch,
                                                           capsys):
    stubs = Stubs().install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                              '--truth-tf', *extra)
    assert (code, err, stubs.revs) == (0, '', [rev])
    assert lines_with(out, '  anchor A = ') == [
        '  anchor A = spawn of robot_0: (+0.8600, +0.2800, +0.0000 deg)']
    assert lines_with(out, '  boundary walls') == [se.RH_WALLS]


# RH as b4 found it: HEAD when b4 began, unchanged there since f14747f.
RH_BEFORE = '76d94b3'


def rh_before():
    """run_health.py at RH_BEFORE, run from its own path so its REPO_ROOT
    holds, with the modules it imports shared with this RH."""
    try:
        src = subprocess.run(['git', 'show', f'{RH_BEFORE}:experiments/analysis/run_health.py'],
                             cwd=REPO_ROOT, capture_output=True, text=True,
                             check=True).stdout
    except (FileNotFoundError, subprocess.CalledProcessError):
        return None
    module = type(sys)('run_health_before')
    module.__file__ = SCRIPT
    exec(compile(src, SCRIPT, 'exec'), module.__dict__)
    return module


BEFORE = rh_before()


@pytest.mark.skipif(BEFORE is None, reason=f'git cannot read run_health.py at {RH_BEFORE}')
@pytest.mark.parametrize('extra, kwargs', [
    ([], {}),
    (['--spawn-rev', '08617b2'], {}),
    (['--spawn-rev', 'fc050c4'], {}),
    (['--save-map', 'MAP'], {}),
    ([], {'anchor': MOVED_SPAWN, 'xy': ((0.0, 0.0),)}),     # R4 and COVERAGE fail
    ([], {'window': False}),                                # R4 not evaluated
    ([], {'xy': ()}),                                       # no truth samples
    (['--log', 'experiments/logs/b2maps/b2maps_k0_explore.log'], {'window': False}),
])
def test_without_a_world_the_output_is_as_before_b4(extra, kwargs, tmp_path, monkeypatch,
                                                    capsys):
    runs = {}
    for name, module in (('before', BEFORE), ('now', rh)):
        args = [str(tmp_path / 'map' / 'm') if a == 'MAP' else a for a in extra]
        stubs = Stubs(**kwargs).install(monkeypatch, module)
        code, out, err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                                  '--truth-tf', *args, module=module)
        runs[name] = (code, out, err, stubs.revs, stubs.calls, written(tmp_path / 'map'))
        if (tmp_path / 'map').exists():
            shutil.rmtree(tmp_path / 'map')
        monkeypatch.undo()
    assert runs['now'] == runs['before']
    assert runs['now'][1].count('\n') > 20


# ─────────── refusals: exit 2, before any bag, log or output is opened ──────

def _no_truth(room, tmp_path):
    world = tmp_path / 'pair' / 'room_9.sdf'
    world.parent.mkdir()
    shutil.copyfile(room.world, world)
    return ['--world-path', str(world)], 'has no truth file beside it'


REFUSALS = {
    'a world with no truth file': _no_truth,
    'a truth file without wall_east': lambda room, t: (
        ['--world-path', str(rename_east_wall(room, t / 'pair'))],
        "has no wall(s) ['wall_east']; the outer boundary cannot be identified"),
    '--spawn-rev with --world-path': lambda room, _t: (
        ['--world-path', str(room.world), '--spawn-rev', '08617b2'],
        '--world-path and --spawn-rev both given'),
    'a corpus --log without --world-path': lambda _r, _t: (
        ['--log', 'experiments/logs/b3/b3_room_74_a1_k0_explore.log'],
        'b3_room_74_a1_k0_explore.log is a corpus input'),
    'a corpus --baseline-log without --world-path': lambda _r, t: (
        ['--log', str(t / 'x.log'), '--baseline-log', str(t / 'b3_room_74_a1_k0_explore.log')],
        'b3_room_74_a1_k0_explore.log is a corpus input'),
    # No b3_ in its name: refused for lying under experiments/logs/b3/.
    'a corpus --bag without --world-path': lambda _r, _t: (
        ['--bag', 'experiments/logs/b3/x'], 'experiments/logs/b3/x is a corpus input'),
    'a corpus --save-map without --world-path': lambda _r, t: (
        ['--save-map', str(t / 'out' / 'b3_room_74_a1_k0_online_robot0')],
        'b3_room_74_a1_k0_online_robot0 is a corpus input'),
}


@pytest.mark.parametrize('case', REFUSALS)
def test_refusals_come_before_anything_is_opened(case, room74, tmp_path, monkeypatch,
                                                 capsys):
    extra, says = REFUSALS[case](room74, tmp_path)
    stubs = Stubs().install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                              '--truth-tf', *extra)
    assert code == 2
    assert err.startswith('REFUSED: ') and err.count('\n') == 1 and says in err, err
    assert out == ''
    assert stubs.calls == [] and stubs.revs == []
    assert written(tmp_path / 'out') is None
    assert not Path(REPO_ROOT, 'experiments', 'logs', 'b3', 'x').exists()


def test_a_corpus_input_with_a_world_runs(room74, tmp_path, monkeypatch, capsys):
    stubs = Stubs(anchor=MOVED_SPAWN).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--bag', str(tmp_path / 'b3_room_74_a1_k0'),
                              '--robot', '0', '--truth-tf', '--world-path', str(room74.world))
    assert (code, err, stubs.revs) == (0, '', [])
    assert 'truth-file spawn of robot_0' in out
