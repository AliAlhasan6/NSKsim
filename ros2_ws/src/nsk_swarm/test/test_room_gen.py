"""Tests for experiments/gen/room_gen.py (RG), B3 step 1's generator.

docs/specs/SPEC_b3_step1.md v1.1 (S1), §3: T1-T20 as §3.2 states them,
G1's seven checks (§1.12) on room_knowledge written to a temporary folder,
G1's comparison with the committed room_knowledge files (§4 item 18), and
§3.3's determinism in one process and in two fresh ones. Beside them: the
clearance check's mechanics on seeds 0-49 (§4 items 5 and 16) and its
verdict on made-up figures, branch by branch; the command line's three
modes.

Files are read back with xml.etree; bag_overlap's regex is used only where a
check names BO. Modules are loaded by location (TSJ:98-106). The commit is
passed in wherever a test writes (C11). The commit check (T17) runs in a
temporary git repo holding copies of RG's own files, so no test writes into
the real worlds/gen/, and a guard fails the module if one did. Tests that
need git skip without it; the one that reads the real repo's HEAD also
skips without its .git (C11). G1's comparison skips while the committed
files do not exist.
"""

import ast
import hashlib
import importlib.util
import json
import math
import os
import random
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections import Counter, deque
from fractions import Fraction

import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
GEN = os.path.join(REPO_ROOT, 'experiments', 'gen')
ANALYSIS = os.path.join(REPO_ROOT, 'experiments', 'analysis')
TEST_DIR = os.path.dirname(os.path.abspath(__file__))
SDF_PATH = os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'nsk_swarm', 'worlds',
                        'knowledge_world.sdf')
SIM_PATH = os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'nsk_swarm', 'launch',
                        'swarm_sim.launch.py')


def load_module(directory, name):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(directory, f'{name}.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


rg = load_module(GEN, 'room_gen')
rt, gw = rg.rt, rg.gw
sj = load_module(ANALYSIS, 'schema_judge')
bo = load_module(ANALYSIS, 'bag_overlap')

COMMIT = 'c0ffee1'
OTHER = 'deadbeefcafe'
TOL = 1e-9
SEEDS = range(50)                     # the clearance check's mechanics too
CLEARANCES = (2.0, 1.0)
SDF_ORDER = ['ground_plane', 'wall_north', 'wall_south', 'wall_east',
             'wall_west', 'maze_h1', 'maze_h2', 'maze_v1', 'maze_v2']
FOUR_DP = re.compile(r'-?\d+\.\d{4}')


# ─────────────────────────────── helpers ─────────────────────────────────────

def xml_models(path):
    """(name, pose or None, size or None) for every model, in file order."""
    world = ET.parse(path).getroot().find('world')
    out = []
    for m in world.findall('model'):
        pose = m.find('pose')
        sizes = {s.text.strip() for s in m.findall('.//box/size')}
        assert len(sizes) <= 1, m.get('name')
        out.append((m.get('name'),
                    None if pose is None
                    else [float(v) for v in pose.text.split()],
                    [float(v) for v in sizes.pop().split()] if sizes
                    else None))
    return out


def xml_walls(path):
    """name -> (centre x y z, size x y z, roll, pitch, yaw) of the boxes."""
    return {n: (p[:3], s, p[3], p[4], p[5])
            for n, p, s in xml_models(path) if s is not None}


def bo_walls(path, monkeypatch):
    """BO's own parser (BO:472-503) on the given file."""
    monkeypatch.setattr(bo, 'WORLD_SDF', rg.Path(path))
    return bo.world_walls_named()


def rect_gap(a, b):
    dx = max(0.0, a[0] - b[1], b[0] - a[1])
    dy = max(0.0, a[2] - b[3], b[2] - a[3])
    return math.hypot(dx, dy)


def plain(x):
    if isinstance(x, dict):
        return {k: plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    return x


def assert_on_keys(got, want, where):
    """`got` equals `want` on `want`'s keys; numbers within 1e-9."""
    if isinstance(want, dict):
        for k, v in want.items():
            assert k in got, f'{where}.{k} missing'
            assert_on_keys(got[k], v, f'{where}.{k}')
    elif isinstance(want, list):
        assert isinstance(got, list) and len(got) == len(want), where
        for i, (g, w) in enumerate(zip(got, want)):
            assert_on_keys(g, w, f'{where}[{i}]')
    elif isinstance(want, (bool, str)) or want is None:
        assert got == want, (where, got, want)
    else:
        assert abs(got - want) <= TOL, (where, got, want)


def layout_of(img):
    """Image tuples (dir, cx, cy, L) back into a named layout."""
    return rg.name_slabs([{'dir': d, 'cx_cm': x, 'cy_cm': y, 'L_cm': L}
                          for d, x, y, L in img])


@pytest.fixture(scope='module')
def radius():
    value, _where = rg.read_robot_radius()
    return value


@pytest.fixture(scope='module')
def rooms(radius):
    """Seeds 0-39 at 2.0 m and at 1.0 m, each clearance with its own pool."""
    out = []
    for c in CLEARANCES:
        kept = {}
        for seed in SEEDS:
            r = rg.draw_room(seed, c, radius, rg.pool_for(seed, kept))
            out.append(r)
            if r['status'] == 'kept':
                kept[seed] = r['layout']
    return out


@pytest.fixture(scope='module')
def kept(rooms):
    return [r for r in rooms if r['status'] == 'kept']


@pytest.fixture(scope='module')
def knowledge(radius):
    return rg.knowledge_room(radius)


@pytest.fixture(scope='module')
def g1_files(knowledge, tmp_path_factory):
    folder = tmp_path_factory.mktemp('g1')
    return rg.write_room(folder, knowledge, COMMIT)


# ── worlds/gen/: the real one is never written; git in temporary repos ───────

REAL_GEN = os.path.join(REPO_ROOT, 'worlds', 'gen')
GIT = shutil.which('git')
needs_git = pytest.mark.skipif(GIT is None, reason='git is not on PATH (C11)')
needs_repo_git = pytest.mark.skipif(
    GIT is None or not os.path.exists(os.path.join(REPO_ROOT, '.git')),
    reason='git or the repo\'s .git is absent (C11)')
NAV_FILES = [f'experiments/nav/nav2_robot{k}.yaml' for k in range(5)]
# §4 item 9, read transitively (reading 18): trinary_map comes in with GW;
# and the five NAV files robot_radius is read from (reading 27).
OWN = sorted(['experiments/analysis/edges_walls.py',
              'experiments/analysis/graph_walls.py',
              'experiments/analysis/room_truth.py',
              'experiments/analysis/schema_walls.py',
              'experiments/analysis/trinary_map.py',
              'experiments/gen/room_gen.py',
              'ros2_ws/src/nsk_swarm/worlds/knowledge_world.sdf']
             + NAV_FILES)


def listing(path):
    if not os.path.isdir(path):
        return None
    return sorted((n, os.stat(os.path.join(path, n)).st_mtime_ns)
                  for n in os.listdir(path))


@pytest.fixture(scope='module', autouse=True)
def the_real_worlds_gen_is_untouched():
    before = listing(REAL_GEN)
    yield
    assert listing(REAL_GEN) == before, 'a test wrote into worlds/gen/'


def git_env():
    env = {k: v for k, v in os.environ.items() if k not in rg.GIT_REDIRECTS}
    env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM='1',
               GIT_AUTHOR_NAME='test', GIT_AUTHOR_EMAIL='test@example.invalid',
               GIT_COMMITTER_NAME='test',
               GIT_COMMITTER_EMAIL='test@example.invalid')
    return env


def git(repo, *args):
    return subprocess.run(['git', '-C', str(repo), *args], env=git_env(),
                          check=True, capture_output=True,
                          text=True).stdout.strip()


@pytest.fixture(scope='module')
def own():
    return rg.own_files()


@pytest.fixture
def repo(tmp_path, own):
    """A git repo holding copies of RG's own files, the NAV files among them,
    all committed: the real repo's stand-in, so worlds/gen/ is a temporary
    one. RG runs from it with nothing else, so `own` misses no file RG needs.
    """
    root = tmp_path / 'repo'
    for rel in own:
        dst = root / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(os.path.join(REPO_ROOT, rel), dst)
    git(root, 'init', '-q')
    git(root, 'add', '-A')
    git(root, 'commit', '-q', '-m', 'copy')
    return root


def cli(root, *args):
    """The copied RG's command line, in a fresh process."""
    return subprocess.run([sys.executable,
                           str(root / 'experiments' / 'gen' / 'room_gen.py'),
                           *args], capture_output=True, text=True,
                          timeout=600, cwd=str(root.parent))


def test_the_fixture_is_not_empty(rooms, kept):
    assert len(rooms) == 100 and len(kept) >= 75
    assert {len(r['layout']) for r in kept} == {2, 3, 4, 5, 6}


# ─────────────────────────── T1-T3, T7: sampling ─────────────────────────────

def test_t1_count(rooms):
    for r in rooms:
        u = random.Random(r['seed']).random()
        assert r['u_count'] == u and r['count'] == 2 + math.floor(5 * u)
        assert 2 <= r['count'] <= 6
        if r['status'] == 'kept':
            assert len(r['layout']) == r['count']


def test_t2_t3_t7_every_draw_replays_from_the_seed(rooms):
    """Each draw takes four fresh u's in §1.6's order, after the count's."""
    for r in rooms:
        rng = random.Random(r['seed'])
        rng.random()
        for d in r['draws']:
            u = [rng.random() for _ in range(4)]
            assert d['u'] == u, r['seed']
            assert d['dir'] == ('x' if u[0] < 0.5 else 'y')           # T2
            assert d['L_cm'] == 500 + math.floor(201 * u[1])          # T3
            assert 500 <= d['L_cm'] <= 700
            along = rg.along_range(d['L_cm'])                         # T7
            xr, yr = ((along, (-885, 885)) if d['dir'] == 'x'
                      else ((-885, 885), along))
            assert d['cx_cm'] == xr[0] + math.floor((xr[1] - xr[0] + 1) * u[2])
            assert d['cy_cm'] == yr[0] + math.floor((yr[1] - yr[0] + 1) * u[3])
            assert xr[0] <= d['cx_cm'] <= xr[1]
            assert yr[0] <= d['cy_cm'] <= yr[1]
            assert all(isinstance(d[k], int) for k in ('L_cm', 'cx_cm',
                                                       'cy_cm'))


def test_t2_both_directions_and_yaw_zero(kept, tmp_path):
    dirs = {s['dir'] for r in kept for s in r['layout']}
    assert dirs == {'x', 'y'}
    for r in kept:
        assert all(b[3] == 0.0 for b in rg.boxes(r['layout']))
    files = rg.write_room(tmp_path, kept[0], COMMIT)
    for _c, _s, roll, pitch, yaw in xml_walls(files['sdf']).values():
        assert roll == pitch == yaw == 0.0


def test_t2_the_yaw_guard_fires_on_a_rotated_wall():
    with pytest.raises(ValueError, match='yaw'):
        rg.wall_model('maze_h1', (0.0, 3.0, 0.15), (7.0, 0.2, 0.3), 0.01,
                      'slab')
    walls = rg.boxes(rg.knowledge_layout())
    walls[5] = walls[5][:3] + (math.radians(90),)
    with pytest.raises(ValueError, match='yaw'):
        rg.sdf_text('room_x', 1, walls)
    assert '<pose>0.0000 3.0000 0.1500 0.0000 0.0000 0.0000</pose>' in \
        rg.wall_model('maze_h1', (0.0, 3.0, 0.15), (7.0, 0.2, 0.3), 1e-10,
                      'slab')


def test_t7_the_ranges_and_odd_lengths():
    """§1.6: ceil(-895 + L/2) to floor(895 - L/2) cm, exactly."""
    assert rg.along_range(700) == (-545, 545)
    assert rg.along_range(501) == (-644, 644)
    assert rg.along_range(500) == (-645, 645)
    assert rg.ACROSS_CM == (-885, 885)
    for L in range(500, 701):
        h = Fraction(L, 2)
        assert rg.along_range(L) == (math.ceil(-995 + 100 + h),
                                     math.floor(995 - 100 - h)), L
        # at either end of its range a slab is still 1.0 m from the walls
        for cx in rg.along_range(L):
            s = {'dir': 'x', 'L_cm': L, 'cx_cm': cx, 'cy_cm': 885}
            assert rg.draw_fails(s, [(n, rg.footprint(c, z))
                                     for n, c, z in rg.OUTER], 0.0) is None


# ─────────────────────────── T4-T6: the rules ────────────────────────────────

def test_t4_thickness_height_and_z(kept, tmp_path):
    for r in kept:
        for name, centre, size, _yaw in rg.boxes(r['layout'])[4:]:
            assert centre[2] == 0.15 and size[2] == 0.3
            assert sorted(size[:2])[0] == 0.2, name
    files = rg.write_room(tmp_path, kept[1], COMMIT)
    for name, (c, s, *_r) in xml_walls(files['sdf']).items():
        if name.startswith('maze_'):
            assert c[2] == 0.15 and s[2] == 0.3 and min(s[:2]) == 0.2


def test_t5_gap(kept):
    for r in kept:
        walls = rg.room_walls(r['layout'])
        for i, (a, ra) in enumerate(walls):
            for b, rb in walls[i + 1:]:
                if a.startswith('wall_') and b.startswith('wall_'):
                    continue                       # exempt, they overlap
                assert rect_gap(ra, rb) >= 1.0 - TOL, (r['seed'], a, b)
    walls = [(n, rg.footprint(c, s)) for n, c, s in rg.OUTER]
    assert rect_gap(walls[0][1], walls[2][1]) == 0.0
    walls.append(('slab', rg.footprint((0.0, 6.0, 0.15), (6.0, 0.2, 0.3))))
    at = {'dir': 'x', 'L_cm': 600, 'cx_cm': 0, 'cy_cm': 720}     # 1.00 m
    near = dict(at, cy_cm=719)                                  # 0.99 m
    assert rg.draw_fails(at, walls, 0.0) is None
    assert rg.draw_fails(near, walls, 0.0) == 'gap to slab'


def test_t6_clearance(rooms, kept, knowledge):
    for r in kept:
        assert min(rg.spot_clearances(r['layout'])) >= r['clearance'] - TOL
    c = rg.spot_clearances(knowledge['layout'])
    assert abs(c[1] - 2.0) <= TOL                      # robot_1, maze_h1
    assert [round(v, 2) for v in c] == [2.62, 2.0, 2.62, 2.17, 2.17]
    assert rg.rule_failures(knowledge['layout'], 2.0, 0.11) == []
    walls = [(n, rg.footprint(c_, s)) for n, c_, s in rg.OUTER]
    # robot_1 at (0, 0.9): a slab whose near face is at y 2.90 or 2.89
    at = {'dir': 'x', 'L_cm': 600, 'cx_cm': 0, 'cy_cm': 300}
    assert rg.draw_fails(at, walls, 2.0) is None
    assert rg.draw_fails(dict(at, cy_cm=299), walls, 2.0) == \
        'clearance of robot_1'
    rejected = [d['rejected'] for r in rooms for d in r['draws']
                if d['rejected']]
    assert any(x.startswith('clearance') for x in rejected)


# ──────────────────────────── T8: draw limit ─────────────────────────────────

def test_t8_a_room_not_completed_in_1000_draws_is_dropped(radius):
    r = rg.draw_room(7, 50.0, radius, rg.pool_for(7, {}))
    assert r['status'] == 'dropped' and r['draws_used'] == 1000
    assert r['reason'] == f'draw limit: 0 of {r["count"]} slabs in 1000 draws'
    assert all(d['rejected'].startswith('clearance') for d in r['draws'])
    assert r['layout'] is None


def test_t8_draws_used_counts_every_slab_draw(rooms):
    for r in rooms:
        n_ok = sum(d['rejected'] is None for d in r['draws'])
        assert r['draws_used'] == len(r['draws']) <= 1000
        if r['status'] == 'kept':
            assert n_ok == r['count']
            assert r['draws'][-1]['rejected'] is None


# ──────────────────────────── T9: duplicates ─────────────────────────────────

# The square's eight symmetries, restated here: (x, y) -> image, and
# whether a slab along x comes out along y.
EIGHT = [(lambda x, y: (x, y), False), (lambda x, y: (-y, x), True),
         (lambda x, y: (-x, -y), False), (lambda x, y: (y, -x), True),
         (lambda x, y: (-x, y), False), (lambda x, y: (x, -y), False),
         (lambda x, y: (y, x), True), (lambda x, y: (-y, -x), True)]


def test_t9_a_room_matches_each_of_its_eight_images(kept):
    assert len(rg.SYMMETRIES) == 8
    a = max(kept, key=lambda r: len(r['layout']))['layout']
    for k, (f, swap) in enumerate(EIGHT):
        b = rg.name_slabs(
            [{'dir': ({'x': 'y', 'y': 'x'}[s['dir']] if swap else s['dir']),
              'cx_cm': f(s['cx_cm'], s['cy_cm'])[0],
              'cy_cm': f(s['cx_cm'], s['cy_cm'])[1], 'L_cm': s['L_cm']}
             for s in a])
        assert rg.same_room(b, a) is not None, k
        assert rg.duplicate_of(b, [('a', a)]) == 'a', k


def test_t9_reflections_are_needed(kept):
    """A mirror image of a room with no symmetry matches only by a
    reflection, so leaving reflections out would miss it (C9)."""
    rotations = ('identity', 'rot90', 'rot180', 'rot270')
    for r in kept:
        a = r['layout']
        if not any(rg._paired(rg.image(a, s), rg.image(a, 'identity'))
                   for s in rg.SYMMETRIES if s != 'identity'):
            b = layout_of(rg.image(a, 'mirror_x'))
            hits = {s for s in rg.SYMMETRIES
                    if rg._paired(rg.image(b, s), rg.image(a, 'identity'))}
            assert hits and not hits & set(rotations), r['seed']
            return
    pytest.fail('no kept room without a symmetry')


def test_t9_a_shift_over_0_05_m_does_not_match(knowledge):
    a = knowledge['layout']
    for key in ('cx_cm', 'cy_cm', 'L_cm'):
        for by, match in ((5, True), (6, False), (-6, False)):
            b = [dict(s) for s in a]
            b[0][key] += by
            assert (rg.same_room(b, a) is not None) is match, (key, by)


def test_t9_the_lower_seed_is_kept_and_our_room_is_earliest(knowledge,
                                                            kept, radius):
    a = kept[0]['layout']
    b = layout_of(rg.image(a, 'rot90'))
    assert rg.duplicate_of(b, rg.pool_for(9, {3: a})) == 'room_3'
    assert rg.duplicate_of(a, rg.pool_for(3, {9: b})) is None
    assert rg.pool_for(9, {3: a, 12: b})[0][0] == 'room_knowledge'
    assert [p[0] for p in rg.pool_for(9, {12: b, 3: a})] == \
        ['room_knowledge', 'room_3']
    ours = layout_of(rg.image(knowledge['layout'], 'mirror_y'))
    assert rg.duplicate_of(ours, rg.pool_for(0, {})) == 'room_knowledge'
    # and draw_room drops the later copy with its reason
    first = rg.draw_room(kept[0]['seed'], kept[0]['clearance'], radius, [])
    again = rg.draw_room(kept[0]['seed'], kept[0]['clearance'], radius,
                         [('room_x', first['layout'])])
    assert first['status'] == 'kept'
    assert (again['status'], again['reason']) == ('dropped',
                                                  'duplicate of room_x')


def test_t9_different_slab_counts_never_match(knowledge):
    a = knowledge['layout']
    assert rg.same_room(a[:3], a) is None


# ─────────────────────────── T10: reachability ───────────────────────────────

POCKET = rg.name_slabs([{'dir': 'x', 'L_cm': 420, 'cx_cm': 600, 'cy_cm': 400},
                        {'dir': 'x', 'L_cm': 420, 'cx_cm': 600, 'cy_cm': 800},
                        {'dir': 'y', 'L_cm': 420, 'cx_cm': 400, 'cy_cm': 600},
                        {'dir': 'y', 'L_cm': 420, 'cx_cm': 800,
                         'cy_cm': 600}])


def bfs_count(free, start):
    """A plain 4-connected breadth-first fill, cell by cell."""
    ny, nx = free.shape
    seen = {start}
    todo = deque([start])
    while todo:
        j, i = todo.popleft()
        for jj, ii in ((j - 1, i), (j + 1, i), (j, i - 1), (j, i + 1)):
            if (0 <= jj < ny and 0 <= ii < nx and free[jj, ii]
                    and (jj, ii) not in seen):
                seen.add((jj, ii))
                todo.append((jj, ii))
    return len(seen)


def test_t10_our_room_passes(knowledge, radius):
    rep = rg.reachability(knowledge['layout'], radius,
                          knowledge['truth']['faces'])
    assert rep['ok'] and rep['reasons'] == []
    assert rep['grid'] == [398, 398]                   # §1.8: 398 x 398
    assert rep['reached_cells'] == rep['free_cells']
    assert rep['spots_reached'] == [True] * 5
    assert rep['faces_unreached'] == []
    assert len(knowledge['truth']['faces']) == 20      # §4 item 4
    free = rg.free_cells(rg.room_walls(knowledge['layout']), radius)
    start = rg.cell_of(rg.SPAWNS[0][:2])
    assert bfs_count(free, start) == rep['reached_cells']


def test_t10_a_sealed_pocket_fails(radius):
    faces = rt.room_truth(rg.boxes(POCKET))['faces']
    rep = rg.reachability(POCKET, radius, faces)
    assert not rep['ok']
    assert rep['reached_cells'] < rep['free_cells']
    assert rep['reasons'][0].endswith('free cells not reached')
    assert set(rep['faces_unreached']) == {'maze_h1+y', 'maze_h2-y',
                                           'maze_v1+x', 'maze_v2-x'}
    free = rg.free_cells(rg.room_walls(POCKET), radius)
    assert bfs_count(free, rg.cell_of(rg.SPAWNS[0][:2])) == \
        rep['reached_cells']
    assert 'free cells not reached' in ' '.join(
        rg.rule_failures(POCKET, 1.0, radius))


def test_t10_disagreeing_nav_radii_stop_it(tmp_path):
    for k in range(5):
        shutil.copy(os.path.join(REPO_ROOT, 'experiments', 'nav',
                                 f'nav2_robot{k}.yaml'), tmp_path)
    assert rg.read_robot_radius(tmp_path)[0] == 0.11
    p = tmp_path / 'nav2_robot3.yaml'
    text = p.read_text()
    assert text.count('robot_radius: 0.11') >= 1
    p.write_text(text.replace('robot_radius: 0.11', 'robot_radius: 0.12', 1))
    with pytest.raises(SystemExit):
        rg.read_robot_radius(tmp_path)


# ──────────────────────── T11 central share, T12 names ───────────────────────

def test_t11_central_share(knowledge):
    inside, total = rg.central_share(knowledge['layout'])
    assert abs(inside - 22.0) <= TOL and abs(total - 24.0) <= TOL
    assert abs(rg.pooled_share([knowledge['layout']]) - 22 / 24) <= TOL
    far = [{'dir': 'x', 'L_cm': 600, 'cx_cm': 0, 'cy_cm': 600}]
    assert rg.central_share(far) == (0.0, 6.0)
    edge = [{'dir': 'y', 'L_cm': 600, 'cx_cm': 500, 'cy_cm': 400}]
    assert rg.central_share(edge) == pytest.approx((4.0, 6.0), abs=TOL)
    assert rg.pooled_share([knowledge['layout'], far]) == \
        pytest.approx(22 / 30, abs=TOL)


def test_t12_names():
    shuffled = list(reversed(rg.KNOWLEDGE_SLABS))
    named = rg.name_slabs(shuffled)
    assert [(s['name'], s['cx_cm'] / 100, s['cy_cm'] / 100) for s in named] \
        == [('maze_h1', -2.5, 3.0), ('maze_h2', 2.5, -3.0),
            ('maze_v1', -4.0, -1.5), ('maze_v2', 4.0, 1.5)]
    same_x = rg.name_slabs([{'dir': 'x', 'L_cm': 500, 'cx_cm': 0,
                             'cy_cm': 400},
                            {'dir': 'x', 'L_cm': 500, 'cx_cm': 0,
                             'cy_cm': -400}])
    assert [s['cy_cm'] for s in same_x] == [-400, 400]


# ──────────────────────────────── T15: SDF ───────────────────────────────────

def test_t15_the_sdf(kept, tmp_path, monkeypatch):
    room = max(kept, key=lambda r: len(r['layout']))
    files = rg.write_room(tmp_path, room, COMMIT)
    text = files['sdf'].read_text(encoding='utf-8')
    seed = room['seed']
    # BO's regex and an XML parser read the same walls
    xml = {n: rg.footprint(c, s) for n, (c, s, *_r)
           in xml_walls(files['sdf']).items()}
    assert dict(bo_walls(files['sdf'], monkeypatch)) == xml
    assert [n for n, *_ in xml_models(files['sdf'])] == (
        SDF_ORDER[:5] + [s['name'] for s in room['layout']])
    # the header gives the seed and no commit, and none of SDF:5-7
    head = text[:text.index('-->')]
    assert f'Seed: {seed}.' in head
    assert COMMIT not in text and not re.search(r'[0-9a-f]{7,40}', head)
    with open(SDF_PATH, encoding='utf-8') as f:
        sdf_lines = f.read().splitlines(keepends=True)
    for ln in sdf_lines[4:7]:
        assert ln.strip() not in text, ln
    # SDF:13-66 verbatim (item 17), world name, real_time_factor
    assert ''.join(sdf_lines[12:66]) in text
    world = ET.parse(files['sdf']).getroot().find('world')
    assert world.get('name') == f'room_{seed}'
    assert world.find('physics/real_time_factor').text == '1.0'
    # four decimals on every pose and size number RG writes
    for tag in ('pose', 'size'):
        for el in world.findall(f'model/{tag}') + world.findall(
                f'model/link/*/geometry/box/{tag}'):
            for v in el.text.split():
                assert FOUR_DP.fullmatch(v), (tag, v)
    # the truth file names this SDF
    truth = json.loads(files['truth'].read_text())
    assert truth['sdf_sha256'] == \
        hashlib.sha256(files['sdf'].read_bytes()).hexdigest()
    assert (truth['seed'], truth['commit'], truth['clearance_m']) == (
        seed, COMMIT, room['clearance'])


def test_write_room_refusals(knowledge, tmp_path):
    # worlds/gen/ takes no passed-in commit, and its subfolders are refused,
    # both before git is asked (readings 11 and 20)
    with pytest.raises(ValueError, match='never passed in'):
        rg.write_room(rg.GEN_DIR, knowledge, COMMIT)
    with pytest.raises(ValueError, match='under worlds/gen'):
        rg.write_room(rg.GEN_DIR / 'sub', knowledge, COMMIT)
    for bad in ('HEAD', 'C0FFEE1', 'abc', None):
        with pytest.raises(ValueError, match='hex'):
            rg.write_room(tmp_path, knowledge, bad)
    rg.write_room(tmp_path, knowledge, COMMIT)
    with pytest.raises(ValueError, match='overwritten'):
        rg.write_room(tmp_path, knowledge, COMMIT)
    dropped = rg.draw_room(7, 50.0, 0.11, [])
    with pytest.raises(ValueError, match='dropped'):
        rg.room_bytes(dropped, COMMIT)


# ───────────────────────── T18 names, T19 spawn drift ────────────────────────

@pytest.mark.parametrize('test_file, func', [
    ('test_schema_walls.py', 'test_w22_the_module_names_no_truth_function'),
    ('test_edges_walls.py', 'test_e23_the_module_names_no_truth_function')])
def test_t18_the_name_lists_hold_room_truth_and_truth_json(test_file, func):
    with open(os.path.join(TEST_DIR, test_file), encoding='utf-8') as f:
        tree = ast.parse(f.read())
    fn = next(n for n in tree.body
              if isinstance(n, ast.FunctionDef) and n.name == func)
    loop = next(n for n in ast.walk(fn) if isinstance(n, ast.For))
    names = ast.literal_eval(loop.iter)
    assert {'room_truth', 'truth.json'} <= set(names)


def test_t19_spawns_equal_sim_at_head():
    rg.check_spawns(SIM_PATH)
    assert rg.SPAWN_REV == '08617b2'
    assert [tuple(p) for p in rg.sim_dot_poses(SIM_PATH)] == list(rg.SPAWNS)
    with open(os.path.join(ANALYSIS, 'bag_overlap.py'), encoding='utf-8') as f:
        assert f"r'{rg.DOT_POSES_PATTERN}'" in f.read()     # BO:97


def test_t19_drift_fails(tmp_path):
    with open(SIM_PATH, encoding='utf-8') as f:
        text = f.read()
    moved = tmp_path / 'swarm_sim.launch.py'
    drifted, n = re.subn(r'\(0\.86,(\s*)0\.28,', r'(0.87,\g<1>0.28,', text,
                         count=1)
    assert n == 1
    moved.write_text(drifted)
    with pytest.raises(ValueError, match='08617b2'):
        rg.check_spawns(moved)
    gone = tmp_path / 'none.py'
    gone.write_text('POSES = []\n')
    with pytest.raises(ValueError, match='no DOT_POSES'):
        rg.check_spawns(gone)


# ───────────────────── G1 (§1.12) on room_knowledge ──────────────────────────

def test_g1_1_the_same_model_names(g1_files):
    ours = [n for n, *_ in xml_models(g1_files['sdf'])]
    theirs = [n for n, *_ in xml_models(SDF_PATH)]
    assert ours == theirs == SDF_ORDER


def test_g1_2_every_wall_within_1_mm(g1_files):
    ours, theirs = xml_walls(g1_files['sdf']), xml_walls(SDF_PATH)
    assert sorted(ours) == sorted(theirs) and len(ours) == 8
    for name, (c, s, roll, pitch, yaw) in ours.items():
        tc, ts, *_ = theirs[name]
        assert all(abs(a - b) <= 1e-3 for a, b in zip(c + s, tc + ts)), name
        assert abs(yaw) <= TOL and roll == pitch == 0.0          # item 10


def test_g1_3_bo_reads_the_same_walls(g1_files, monkeypatch):
    ours = bo_walls(g1_files['sdf'], monkeypatch)
    theirs = bo_walls(SDF_PATH, monkeypatch)
    assert ours == theirs and len(ours) == 8


def test_g1_4_the_truth_file_gives_s_71_85s_counts(g1_files):
    t = json.loads(g1_files['truth'].read_text())
    kinds = [w['kind'] for w in t['walls']]
    assert (kinds.count('boundary'), kinds.count('slab')) == (4, 4)  # S:71
    c = t['counts']
    assert (c['observable_faces'], c['inside_corners'], c['outside_corners'],
            c['slabs'], c['slab_ends']) == (20, 4, 16, 4, 8)   # S:79-85
    assert t['seed'] is None and t['clearance_m'] == 2.0
    # S:81: no two observable faces share a line and a facing
    faces = list(t['faces'].values())
    for i, a in enumerate(faces):
        for b in faces[i + 1:]:
            if a['axis'] == b['axis'] and abs(a['v'] - b['v']) <= TOL:
                assert min(a['hi'], b['hi']) <= max(a['lo'], b['lo'])


def test_g1_5_the_truth_file_equals_sj_truth(g1_files):
    t = json.loads(g1_files['truth'].read_text())
    want = plain(sj.truth(gw.sdf_wall_faces(gw.L_MIN)))
    mine = {n: f for n, f in t['faces'].items() if f['tag'] != 'cap'}
    assert sorted(mine) == sorted(want['faces'])
    assert_on_keys(mine, want['faces'], 'faces')
    for key in ('corners', 'slabs', 'counts', 'min_same_facing_gap'):
        assert_on_keys(t[key], want[key], key)


def test_g1_6_the_spawns_are_sims(g1_files):
    t = json.loads(g1_files['truth'].read_text())
    assert t['spawns'] == [list(p) for p in rg.SPAWNS]
    rg.check_spawns(SIM_PATH)


def test_g1_7_our_room_passes_every_rule_at_2_m(knowledge, radius):
    assert rg.rule_failures(knowledge['layout'], 2.0, radius) == []
    assert rg.duplicate_of(knowledge['layout'], []) is None


def test_g1_truth_file_holds_the_sdf_sha256(g1_files):
    t = json.loads(g1_files['truth'].read_text())
    assert t['sdf_sha256'] == g1_files['sdf_sha256'] == \
        hashlib.sha256(g1_files['sdf'].read_bytes()).hexdigest()
    assert t['commit'] == COMMIT
    assert g1_files['truth_sha256'] == \
        hashlib.sha256(g1_files['truth'].read_bytes()).hexdigest()


# ──────────────────────────── §3.3: determinism ──────────────────────────────

DET_SEED = 11
FRESH = r'''
import hashlib, sys
sys.path.insert(0, sys.argv[1])
import room_gen as rg
rr = rg.read_robot_radius()[0]
seed = int(sys.argv[2])
room = (rg.knowledge_room(rr) if seed < 0
        else rg.draw_room(seed, 2.0, rr, rg.pool_for(seed, {})))
sdf, truth = rg.room_bytes(room, sys.argv[3])
print(hashlib.sha256(sdf).hexdigest(), hashlib.sha256(truth).hexdigest())
'''


def in_process(seed, commit, radius):
    room = (rg.knowledge_room(radius) if seed < 0
            else rg.draw_room(seed, 2.0, radius, rg.pool_for(seed, {})))
    return rg.room_bytes(room, commit)


def test_s3_3_determinism_in_one_process(radius, tmp_path):
    for seed in (DET_SEED, -1):
        sdf_a, truth_a = in_process(seed, COMMIT, radius)
        sdf_b, truth_b = in_process(seed, COMMIT, radius)
        sdf_c, truth_c = in_process(seed, OTHER, radius)
        assert sdf_a == sdf_b == sdf_c                 # whatever the commit
        assert truth_a == truth_b                      # same seed and commit
        a, c = json.loads(truth_a), json.loads(truth_c)
        assert a.pop('commit') == COMMIT and c.pop('commit') == OTHER
        assert a == c
    room = rg.draw_room(DET_SEED, 2.0, radius, rg.pool_for(DET_SEED, {}))
    one = rg.write_room(tmp_path / 'one', room, COMMIT)
    two = rg.write_room(tmp_path / 'two', room, COMMIT)
    assert one['sdf'].read_bytes() == two['sdf'].read_bytes()
    assert one['truth'].read_bytes() == two['truth'].read_bytes()


@pytest.mark.parametrize('seed', [DET_SEED, -1])
def test_s3_3_determinism_in_two_fresh_processes(seed, radius):
    sdf, truth = in_process(seed, COMMIT, radius)
    want = [hashlib.sha256(sdf).hexdigest(), hashlib.sha256(truth).hexdigest()]
    for hash_seed in ('0', '4242'):
        env = dict(os.environ, PYTHONHASHSEED=hash_seed)
        out = subprocess.run([sys.executable, '-c', FRESH, GEN, str(seed),
                              COMMIT], capture_output=True, text=True,
                             env=env, check=True, timeout=120)
        assert out.stdout.split() == want, hash_seed


# ═══════════════ step 1's third piece: worlds/gen/, seeds, check ═════════════

NINE = ['seed', 'clearance_m', 'slab_count', 'draws_used', 'sdf_sha256',
        'truth_sha256', 'narrowest_gap_m', 'status', 'drop_reason']  # §1.2
RT_KEYS = {'l_min', 'rho', 'walls', 'faces', 'corners', 'slabs',
           'outside_corners', 'caps', 'boundary_length_m', 'facing_pairs',
           'gw_box_face_totals', 'narrowest_gap', 'min_same_facing_gap',
           'counts'}
RG_KEYS = {'spawns', 'seed', 'commit', 'clearance_m', 'sdf_sha256'}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def tsv_rows(path):
    """A TSV read with str.split, not RG's reader: [header, *rows]."""
    with open(path, encoding='utf-8') as f:
        text = f.read()
    assert text.endswith('\n')
    return [ln.split('\t') for ln in text[:-1].split('\n')]


@pytest.fixture(scope='module')
def dropped(radius, kept):
    """A draw-limit drop (T8) and a duplicate drop."""
    limit = rg.draw_room(7, 50.0, radius, rg.pool_for(7, {}))
    first = kept[0]
    dup = rg.draw_room(first['seed'], first['clearance'], radius,
                       [('room_x', first['layout'])])
    assert limit['status'] == dup['status'] == 'dropped'
    return [limit, dup]


# ───────────────────── T8's manifest part, T16 the manifest ──────────────────

def test_t8_a_draw_limit_drop_has_its_line_in_the_manifest(tmp_path,
                                                            dropped):
    limit = dropped[0]
    path = rg.manifest_add(tmp_path, [limit], COMMIT)
    head, row = tsv_rows(path)
    assert head == NINE
    assert dict(zip(NINE, row)) == {
        'seed': '7', 'clearance_m': '50.0', 'slab_count': str(limit['count']),
        'draws_used': '1000', 'sdf_sha256': '-', 'truth_sha256': '-',
        'narrowest_gap_m': '-', 'status': 'dropped',
        'drop_reason': f'draw limit: 0 of {limit["count"]} slabs in 1000 '
                       'draws'}


def test_t16_one_line_per_room_all_nine_columns(tmp_path, knowledge, rooms,
                                                dropped):
    # rooms[0] is left out: the duplicate drop has its seed and clearance
    assert (dropped[1]['seed'], dropped[1]['clearance']) == (
        rooms[0]['seed'], rooms[0]['clearance'])
    batch = [knowledge] + rooms[1:7] + dropped
    path = rg.manifest_add(tmp_path, batch, COMMIT)
    rows = tsv_rows(path)
    assert rows[0] == NINE and len(rows) == 1 + len(batch)
    for room, row in zip(batch, rows[1:]):
        assert len(row) == 9 and all(row), row
        line = dict(zip(NINE, row))
        assert line['seed'] == ('null' if room['seed'] is None
                                else str(room['seed']))
        assert float(line['clearance_m']) == room['clearance']
        assert int(line['slab_count']) == (
            len(room['layout']) if room['seed'] is None else room['count'])
        assert line['draws_used'] == ('-' if room['seed'] is None
                                      else str(room['draws_used']))
        assert line['status'] == room['status']
        if room['status'] == 'kept':
            sdf, truth = rg.room_bytes(room, COMMIT)
            assert (line['sdf_sha256'], line['truth_sha256']) == (sha(sdf),
                                                                  sha(truth))
            gap = json.loads(truth)['narrowest_gap'][0]
            assert float(line['narrowest_gap_m']) == gap
            assert line['drop_reason'] == '-'
        else:
            assert line['sdf_sha256'] == line['truth_sha256'] == '-'
            assert line['drop_reason'] == room['reason']
    assert rows[1][:4] == ['null', '2.0', '4', '-']        # room_knowledge
    assert rows[1][6] == '1.9'                             # B3:94


def test_t16_lines_are_appended_never_replaced(tmp_path, knowledge, rooms):
    path = rg.manifest_add(tmp_path, [knowledge], COMMIT)
    rg.manifest_add(tmp_path, rooms[:2], COMMIT)
    assert [r[0] for r in tsv_rows(path)] == ['seed', 'null',
                                              str(rooms[0]['seed']),
                                              str(rooms[1]['seed'])]
    before = path.read_bytes()
    with pytest.raises(ValueError, match='never replaced'):
        rg.manifest_add(tmp_path, [rooms[1]], COMMIT)
    with pytest.raises(ValueError, match='never replaced'):
        rg.manifest_add(tmp_path, [rooms[3], rooms[3]], COMMIT)
    assert path.read_bytes() == before
    # the same seed at the other clearance is another room
    other = next(r for r in rooms if r['seed'] == rooms[1]['seed']
                 and r['clearance'] != rooms[1]['clearance'])
    rg.manifest_add(tmp_path, [other], COMMIT)
    assert len(tsv_rows(path)) == 5
    foreign = tmp_path / 'foreign'
    foreign.mkdir()
    (foreign / 'manifest.tsv').write_text('seed\tsha\n')
    with pytest.raises(ValueError, match='nine columns'):
        rg.manifest_add(foreign, [knowledge], COMMIT)
    with pytest.raises(ValueError, match='never passed in'):
        rg.manifest_add(rg.GEN_DIR, [knowledge], COMMIT)


# ───────────────────────── T14, the truth file's part ────────────────────────

def test_t14_the_truth_file(g1_files, knowledge):
    data = g1_files['truth'].read_bytes()
    t = json.loads(data)
    assert set(t) == RT_KEYS | RG_KEYS                       # every field
    assert set(knowledge['truth']) == RT_KEYS
    line = rg.room_line(knowledge, COMMIT)
    # the truth hash is the file's sha256 (B3:151); the SDF's is stored
    assert g1_files['truth_sha256'] == sha(data) == line['truth_sha256']
    assert t['sdf_sha256'] == sha(g1_files['sdf'].read_bytes()) == \
        line['sdf_sha256']
    # our room, read from the file: GW's totals (GW:298-303)
    g = t['gw_box_face_totals']
    assert (g['faces'], g['long_faces'], g['inward_faces']) == (
        gw.SDF_FACES_TOTAL, gw.SDF_LONG_FACES, gw.SDF_INWARD_FACES) == (
        32, 16, 12)
    for got, want in ((g['length_m'], gw.SDF_LENGTH_TOTAL_M),
                      (g['long_length_m'], gw.SDF_LONG_LENGTH_M),
                      (g['inward_length_m'], gw.SDF_INWARD_LENGTH_M)):
        assert abs(got - want) <= gw.SDF_LENGTH_TOL_M
    # 8 caps and 19.9 m (EJ:652-660); 20 and 12 faces; 16 outside corners
    assert len(t['caps']) == t['counts']['caps'] == 8
    assert t['boundary_length_m'] == {n: 19.9 for n in 'ENSW'}
    assert Counter(f['tag'] for f in t['faces'].values()) == {
        'boundary': 4, 'long': 8, 'cap': 8}
    assert (t['counts']['observable_faces'], t['counts']['faces']) == (20, 12)
    assert len(t['outside_corners']) == t['counts']['outside_corners'] == 16
    # F*'s registered 12 pairs and widths (E:151-169), read as
    # test_room_truth reads them
    trt = load_module(TEST_DIR, 'test_room_truth')
    want = trt.registered_fstar()
    got = {(p['i'], p['j']): p['width_m'] for p in t['facing_pairs']}
    assert set(got) == set(want) and t['counts']['facing_pairs'] == 12
    for pair, width in want.items():
        assert abs(got[pair] - width) <= TOL, pair


# ──────────────────────────────── T17 commit ─────────────────────────────────

def test_t17_the_own_files_are_item_9s(own):
    """Reading 18: RG, RT, SDF and the repo modules RG and RT import, read
    transitively, so trinary_map (GW:191) is among them. Reading 27: the
    five NAV files GW's reader opens."""
    assert own == OWN
    assert rg.repo_modules() == [f for f in OWN if f.endswith('.py')]
    assert [p.resolve().relative_to(REPO_ROOT).as_posix()
            for p in rg.nav_files()] == NAV_FILES


WORK = r'''
import sys
from pathlib import Path
root = Path(sys.argv[1])
sys.path.insert(0, sys.argv[2])
import room_gen as rg


def repo():
    return sorted({Path(m.__file__).resolve().relative_to(root).as_posix()
                   for m in list(sys.modules.values())
                   if getattr(m, '__file__', None)
                   and root in Path(m.__file__).resolve().parents})


before = repo()
rr = rg.read_robot_radius()[0]
rg.room_bytes(rg.knowledge_room(rr), 'c0ffee1')
rg.clearance_run(1.0, rr, 'c0ffee1', 3)
rg.corpus(1, 2.0, rr, kept={})
rg.split(range(1000, 1015))
print(before == repo())
'''


def test_t17_rg_work_loads_no_further_repo_module():
    """Reading 18: the import's modules are all RG's work loads."""
    out = subprocess.run([sys.executable, '-c', WORK, REPO_ROOT, GEN],
                         capture_output=True, text=True, check=True,
                         timeout=300)
    assert out.stdout.split() == ['True'], out.stderr


@needs_repo_git
def test_t17_the_own_files_are_tracked_at_head(own):
    out = git(REPO_ROOT, 'ls-tree', '-r', '--name-only', 'HEAD', '--', *own)
    assert sorted(out.split('\n')) == own


@needs_git
def test_t17_the_check_gives_head_when_the_files_equal_it(repo, monkeypatch,
                                                          tmp_path):
    monkeypatch.setattr(rg, 'REPO_ROOT', repo)
    head = git(repo, 'rev-parse', 'HEAD')
    assert rg.commit_check() == head and re.fullmatch(r'[0-9a-f]{40}', head)
    # git's redirecting variables are cleared: it reads the repo RG is in
    other = tmp_path / 'other'
    other.mkdir()
    git(other, 'init', '-q')
    git(other, 'commit', '-q', '--allow-empty', '-m', 'other')
    monkeypatch.setenv('GIT_DIR', str(other / '.git'))
    assert rg.commit_check() == head
    # only the top of the work tree
    monkeypatch.delenv('GIT_DIR')
    monkeypatch.setattr(rg, 'REPO_ROOT', repo / 'experiments')
    with pytest.raises(rg.Refused, match='not the top'):
        rg.commit_check()


@needs_git
@pytest.mark.parametrize('rel', OWN)
def test_t17_each_own_file_that_differs_from_head_is_refused(repo,
                                                             monkeypatch, rel):
    monkeypatch.setattr(rg, 'REPO_ROOT', repo)
    with open(repo / rel, 'ab') as f:
        f.write(b'\n')
    with pytest.raises(rg.Refused,
                       match=re.escape(f'{rel} differs from HEAD')):
        rg.commit_check()


@needs_git
@pytest.mark.parametrize('change, words', [
    ('staged', 'differs from HEAD'), ('untracked', 'is not in HEAD'),
    ('missing', 'is missing')])
def test_t17_staged_untracked_and_missing_files_are_refused(repo, monkeypatch,
                                                            change, words):
    monkeypatch.setattr(rg, 'REPO_ROOT', repo)
    rel = 'experiments/analysis/trinary_map.py'
    if change == 'staged':
        with open(repo / rel, 'ab') as f:
            f.write(b'\n')
        git(repo, 'add', rel)
    elif change == 'untracked':
        git(repo, 'rm', '-q', '--cached', rel)
        git(repo, 'commit', '-q', '-m', 'untrack')
    else:
        (repo / rel).unlink()
    with pytest.raises(rg.Refused, match=re.escape(f'{rel} {words}')):
        rg.commit_check()


def test_t17_no_git_no_worlds_gen(monkeypatch, knowledge, tmp_path):
    gen = tmp_path / 'worlds' / 'gen'
    monkeypatch.setattr(rg, 'GEN_DIR', gen)
    monkeypatch.setattr(rg.shutil, 'which', lambda *_a, **_k: None)
    with pytest.raises(rg.Refused, match='not on PATH'):
        rg.commit_check()
    with pytest.raises(rg.Refused, match='not on PATH'):
        rg.write_room(gen, knowledge)
    with pytest.raises(rg.Refused, match='not on PATH'):
        rg.manifest_add(gen, [knowledge])
    assert not gen.exists()


def test_t17_elsewhere_the_commit_is_passed_in(tmp_path, knowledge,
                                               monkeypatch):
    """No git is asked: commit_check would fail if it were."""
    monkeypatch.setattr(rg, 'commit_check', lambda *_a: pytest.fail('git'))
    out = rg.write_room(tmp_path, knowledge, COMMIT)
    assert json.loads(out['truth'].read_text())['commit'] == COMMIT
    assert out['manifest'] is None and out['commit'] == COMMIT
    assert sorted(os.listdir(tmp_path)) == ['room_knowledge.sdf',
                                            'room_knowledge.truth.json']


@needs_git
def test_t17_knowledge_mode_writes_behind_the_check(repo, knowledge):
    gen = repo / 'worlds' / 'gen'
    out = cli(repo, 'knowledge')
    assert out.returncode == 0, out.stderr
    head = git(repo, 'rev-parse', 'HEAD')
    assert sorted(os.listdir(gen)) == ['manifest.tsv', 'room_knowledge.sdf',
                                       'room_knowledge.truth.json']
    sdf, truth = rg.room_bytes(knowledge, head)
    assert (gen / 'room_knowledge.sdf').read_bytes() == sdf
    assert (gen / 'room_knowledge.truth.json').read_bytes() == truth
    assert json.loads(truth)['commit'] == head
    assert rg.read_tsv(gen / 'manifest.tsv') == [rg.room_line(knowledge,
                                                              head)]
    before = {n: (gen / n).read_bytes() for n in os.listdir(gen)}
    again = cli(repo, 'knowledge')
    assert again.returncode == 1 and 'never overwritten' in again.stderr
    assert {n: (gen / n).read_bytes() for n in os.listdir(gen)} == before


@needs_git
def test_t17_an_edited_nav_file_refuses_a_worlds_gen_write(repo):
    """Reading 27: robot_radius decides which rooms are kept, so an edited
    NAV file refuses the write, even when all five still agree and GW's
    reader would pass them (C7)."""
    gen = repo / 'worlds' / 'gen'
    nav = [repo / rel for rel in NAV_FILES]
    for p in nav:
        text = p.read_text()
        assert 'robot_radius: 0.11' in text
        p.write_text(text.replace('robot_radius: 0.11', 'robot_radius: 0.12'))
    assert rg.read_robot_radius(repo / 'experiments' / 'nav')[0] == 0.12
    out = cli(repo, 'knowledge')
    assert out.returncode == 1
    for rel in NAV_FILES:
        assert f'{rel} differs from HEAD' in out.stderr, rel
    assert not gen.exists()
    # one file, a comment only: still refused, for room mode too
    git(repo, 'checkout', '--', 'experiments/nav')
    with open(nav[2], 'a') as f:
        f.write('# changed\n')
    out = cli(repo, 'room', '3', '--clearance', '2.0', '--out', str(gen))
    assert out.returncode == 1
    assert 'experiments/nav/nav2_robot2.yaml differs from HEAD' in out.stderr
    assert 'nav2_robot0.yaml' not in out.stderr
    assert not gen.exists()
    # committed, the write goes through
    git(repo, 'commit', '-q', '-am', 'comment in nav2_robot2.yaml')
    out = cli(repo, 'knowledge')
    assert out.returncode == 0, out.stderr
    assert (gen / 'room_knowledge.sdf').exists()


@needs_git
def test_t17_room_mode_into_worlds_gen(repo, radius):
    gen = repo / 'worlds' / 'gen'
    out = cli(repo, 'room', '3', '--clearance', '2.0', '--out', str(gen))
    assert out.returncode == 0, out.stderr
    head = git(repo, 'rev-parse', 'HEAD')
    room = rg.room_at(3, 2.0, radius)
    sdf, truth = rg.room_bytes(room, head)
    assert (gen / 'room_3.sdf').read_bytes() == sdf
    assert (gen / 'room_3.truth.json').read_bytes() == truth
    assert rg.read_tsv(gen / 'manifest.tsv') == [rg.room_line(room, head)]
    manifest = (gen / 'manifest.tsv').read_bytes()
    # an own file differs from HEAD: refused, nothing written
    with open(repo / 'experiments' / 'analysis' / 'graph_walls.py', 'a') as f:
        f.write('# changed\n')
    out = cli(repo, 'room', '4', '--clearance', '2.0', '--out', str(gen))
    assert out.returncode == 1
    assert 'experiments/analysis/graph_walls.py differs from HEAD' in \
        out.stderr
    assert not (gen / 'room_4.sdf').exists()
    assert (gen / 'manifest.tsv').read_bytes() == manifest
    # committed, it passes with the new HEAD; a passed-in commit never does
    git(repo, 'commit', '-q', '-am', 'change graph_walls')
    out = cli(repo, 'room', '4', '--clearance', '2.0', '--out', str(gen),
              '--commit', COMMIT)
    assert out.returncode == 1 and 'never passed in' in out.stderr
    out = cli(repo, 'room', '4', '--clearance', '2.0', '--out', str(gen))
    assert out.returncode == 0, out.stderr
    new = git(repo, 'rev-parse', 'HEAD')
    assert new != head
    assert json.loads((gen / 'room_4.truth.json').read_text())['commit'] == new
    assert [ln['seed'] for ln in rg.read_tsv(gen / 'manifest.tsv')] == ['3',
                                                                         '4']
    out = cli(repo, 'room', '5', '--clearance', '2.0', '--out',
              str(gen / 'sub'), '--commit', COMMIT)
    assert out.returncode == 1 and 'under worlds/gen' in out.stderr


def test_room_mode_elsewhere(tmp_path, radius, monkeypatch, capsys):
    out = tmp_path / 'out'
    assert rg.main(['room', '2', '--clearance', '1.0', '--out', str(out),
                    '--commit', COMMIT]) == 0
    room = rg.room_at(2, 1.0, radius)
    sdf, truth = rg.room_bytes(room, COMMIT)
    assert (out / 'room_2.sdf').read_bytes() == sdf
    assert (out / 'room_2.truth.json').read_bytes() == truth
    assert sorted(os.listdir(out)) == ['room_2.sdf', 'room_2.truth.json']
    assert rg.main(['room', '2', '--clearance', '1.0', '--out',
                    str(tmp_path / 'none')]) == 1             # no commit
    assert 'hex' in capsys.readouterr().err
    for bad in (['room', '2', '--clearance', '1.5', '--out', str(out)],
                ['room', '-1', '--clearance', '1.0', '--out', str(out)],
                ['room', '2', '--out', str(out)], ['corpus']):
        with pytest.raises(SystemExit) as e:
            rg.main(bad)
        assert e.value.code == 2, bad
    # a dropped room writes nothing and exits 3
    monkeypatch.setattr(rg, 'room_at', lambda s, c, r: rg.draw_room(
        7, 50.0, r, []))
    assert rg.main(['room', '7', '--clearance', '2.0', '--out',
                    str(tmp_path / 'drop'), '--commit', COMMIT]) == 3
    assert 'dropped: draw limit' in capsys.readouterr().err
    assert not (tmp_path / 'drop').exists()


def test_room_at_draws_the_lower_seeds_first(rooms, radius):
    """Reading 25: room mode's room is the scan's, with item 5's pool."""
    by = {(r['clearance'], r['seed']): r for r in rooms}
    for seed in (0, 6):
        room = rg.room_at(seed, 1.0, radius)
        assert room['layout'] == by[(1.0, seed)]['layout']
        assert room['status'] == by[(1.0, seed)]['status']


# ─────────────── the clearance check: T20, mechanics, verdict ────────────────

N_CC = len(SEEDS)                     # seeds 0-49


@pytest.fixture(scope='module')
def clearance_files(tmp_path_factory):
    folder = tmp_path_factory.mktemp('clearance')
    out = rg.write_clearance_check(folder, COMMIT, n_seeds=N_CC)
    out['folder'] = folder
    return out


def test_t20_one_line_per_seed_at_each_clearance(clearance_files, rooms):
    rows = tsv_rows(clearance_files['tsv'])
    assert rows[0] == NINE
    assert [(r[1], r[0]) for r in rows[1:]] == [
        (str(c), str(s)) for c in (1.0, 2.0) for s in range(N_CC)]
    assert all(len(r) == 9 and all(r) for r in rows)
    assert {r[7] for r in rows[1:]} <= {'kept', 'dropped'}
    # each line is the room's own, drawn with its clearance's pool
    by = {(r['clearance'], r['seed']): r for r in rooms}
    for line in rg.read_tsv(clearance_files['tsv']):
        room = by[(float(line['clearance_m']), int(line['seed']))]
        assert line == rg.room_line(room, COMMIT)


def test_item16_no_room_file_is_written(clearance_files, rooms):
    assert sorted(os.listdir(clearance_files['folder'])) == [
        'clearance_check.tsv', 'clearance_check.txt']
    lines = {(ln['clearance_m'], ln['seed']): ln
             for ln in rg.read_tsv(clearance_files['tsv'])}
    for r in rooms:
        if r['status'] == 'kept':
            sdf, truth = rg.room_bytes(r, COMMIT)
            line = lines[(str(r['clearance']), str(r['seed']))]
            assert (line['sdf_sha256'], line['truth_sha256']) == (sha(sdf),
                                                                  sha(truth))


def test_item5_each_clearance_run_has_its_own_pool(radius, rooms,
                                                   monkeypatch):
    """Every room's pool is our room, then each kept room with a lower seed
    drawn at the same clearance: the rooms fixture's, built independently."""
    by = {(r['clearance'], r['seed']): r for r in rooms}
    seen = []
    real = rg.draw_room

    def spy(seed, clearance, robot_radius, pool):
        seen.append((clearance, seed, list(pool)))
        return real(seed, clearance, robot_radius, pool)

    monkeypatch.setattr(rg, 'draw_room', spy)
    for c in rg.CLEARANCES:
        assert len(rg.clearance_run(c, radius, COMMIT, 6)['lines']) == 6
    for c in rg.CLEARANCES:
        mine = [s for s in seen if s[0] == c]
        assert [s[1] for s in mine] == list(range(6))
        for _c, seed, pool in mine:
            assert pool == [('room_knowledge', rg.knowledge_layout())] + [
                (f'room_{s}', by[(c, s)]['layout']) for s in range(seed)
                if by[(c, s)]['status'] == 'kept']
    # the two runs' pools differ: some seed draws another layout at each
    assert any(by[(1.0, s)]['layout'] != by[(2.0, s)]['layout']
               for s in range(5))
    # a corpus seed's pool holds the kept rooms of seeds 0-999 given to it
    seen.clear()
    given = {5: by[(2.0, 5)]['layout'], 900: rg.knowledge_layout()}
    rg.corpus(1, 2.0, radius, kept=given)
    assert seen[0][1] == 1000
    assert [n for n, _lay in seen[0][2]] == ['room_knowledge', 'room_5',
                                             'room_900']


def test_the_summary_holds_b3s_figures(clearance_files, rooms):
    txt = clearance_files['txt'].read_text(encoding='utf-8')
    figures = clearance_files['figures']
    tsv = clearance_files['tsv'].read_bytes()
    assert f'generator commit      {COMMIT}\n' in txt
    assert f'sha256 {sha(tsv)}\n' in txt
    assert f'seeds                 0-{N_CC - 1} at each clearance\n' in txt

    def row(label):
        m = re.search(rf'^{re.escape(label)} +(\S+(?: %)?) +(\S+(?: %)?)$',
                      txt, re.M)
        assert m, label
        return m.groups()

    lines = rg.read_tsv(clearance_files['tsv'])
    for k, c in enumerate((1.0, 2.0)):
        mine = [r for r in rooms if r['clearance'] == c]
        kept = [r for r in mine if r['status'] == 'kept']
        f = figures[c]
        assert f['seeds'] == N_CC and f['kept'] == len(kept)
        assert f['dropped'] == N_CC - len(kept) == sum(
            ln['status'] == 'dropped' for ln in lines
            if ln['clearance_m'] == str(c))
        assert row('seeds')[k] == str(N_CC)
        assert row('kept')[k] == str(len(kept))
        assert row('dropped')[k] == str(N_CC - len(kept))
        n_by = Counter(len(r['layout']) for r in kept)
        for n in range(2, 7):
            assert f['kept_by_count'][n] == n_by[n]
            assert row(f'kept with {n} slabs')[k] == str(n_by[n])
        # §1.9's pooled share, from the layouts, as T11's function gives it
        inside, total = (sum(rg.central_share(r['layout'])[i] for r in kept)
                         for i in (0, 1))
        assert abs(f['central_inside_hcm'] / 200 - inside) <= 1e-6
        assert abs(f['central_total_hcm'] / 200 - total) <= 1e-6
        share = rg.pooled_share([r['layout'] for r in kept])
        assert abs(float(row('central share')[k]) - share) <= 5e-7 + TOL
    v = clearance_files['verdict']
    assert txt.rstrip().endswith(f'verdict               {v["clearance"]} m')
    # 50 seeds keep fewer than 150 rooms at every count: 1.0 m
    assert v['clearance'] == 1.0 and set(v['thin_counts']) == set(range(2, 7))
    assert 'a slab count (2-6) keeps fewer than 150 rooms     yes' in txt


def test_the_central_share_in_half_centimetres(kept, knowledge):
    assert rg.central_half_cm(knowledge['layout']) == (4400, 4800)  # 22/24
    for r in kept:
        i, t = rg.central_half_cm(r['layout'])
        fi, ft = rg.central_share(r['layout'])
        assert abs(i / 200 - fi) <= TOL and abs(t / 200 - ft) <= TOL


def test_the_clearance_check_refuses_to_overwrite(clearance_files):
    with pytest.raises(ValueError, match='never overwritten'):
        rg.write_clearance_check(clearance_files['folder'], COMMIT, 2)


def test_head_moving_during_the_clearance_check_writes_nothing(tmp_path,
                                                               monkeypatch):
    gen = tmp_path / 'worlds' / 'gen'
    monkeypatch.setattr(rg, 'GEN_DIR', gen)
    heads = iter(['a' * 40, 'b' * 40])
    monkeypatch.setattr(rg, 'commit_check', lambda *_a: next(heads))
    with pytest.raises(rg.Refused, match='HEAD moved'):
        rg.write_clearance_check(gen, n_seeds=2)
    assert not gen.exists()


@needs_git
def test_clearance_check_mode_writes_into_worlds_gen(repo, monkeypatch,
                                                     capsys):
    gen = repo / 'worlds' / 'gen'
    monkeypatch.setattr(rg, 'REPO_ROOT', repo)
    monkeypatch.setattr(rg, 'GEN_DIR', gen)
    monkeypatch.setattr(rg, 'CLEARANCE_N', 4)
    assert rg.main(['clearance-check']) == 0
    head = git(repo, 'rev-parse', 'HEAD')
    assert sorted(os.listdir(gen)) == ['clearance_check.tsv',
                                       'clearance_check.txt']
    lines = rg.read_tsv(gen / 'clearance_check.tsv')
    assert [(ln['clearance_m'], ln['seed']) for ln in lines] == [
        (c, s) for c in ('1.0', '2.0') for s in '0123']
    assert f'generator commit      {head}\n' in \
        (gen / 'clearance_check.txt').read_text()
    assert 'verdict 1.0 m' in capsys.readouterr().out
    assert rg.main(['clearance-check']) == 1
    assert 'never overwritten' in capsys.readouterr().err


def made_up(clearance, **change):
    """Figures for one run, as clearance_run gives them: 1,000 seeds, none
    dropped, 200 kept per count, central share 0.5 at 1.0 m and 0.4 at 2.0."""
    f = {'clearance': clearance, 'seeds': 1000, 'dropped': 0,
         'dropped_by': {k: 0 for k in rg.DROP_KINDS},
         'drawn_by_count': {k: 200 for k in range(2, 7)},
         'kept_by_count': {k: 200 for k in range(2, 7)},
         'central_inside_hcm': 5000 if clearance == 1.0 else 4000,
         'central_total_hcm': 10000}
    f.update(change)
    f['kept'] = f['seeds'] - f['dropped']
    return f


THIN = {2: 200, 3: 200, 4: 149, 5: 200, 6: 200}
EVEN = {k: 150 for k in range(2, 7)}


@pytest.mark.parametrize('change, want', [
    ({}, (2.0, False, {}, False)),
    ({'dropped': 100}, (2.0, False, {}, False)),          # 10 %: not more
    ({'dropped': 101}, (1.0, True, {}, False)),
    ({'kept_by_count': EVEN}, (2.0, False, {}, False)),   # 150: not fewer
    ({'kept_by_count': THIN}, (1.0, False, {4: 149}, False)),
    ({'kept_by_count': {2: 200, 3: 200, 4: 200, 5: 200}},
     (1.0, False, {6: 0}, False)),                        # none with 6
    ({'central_inside_hcm': 2500}, (2.0, False, {}, False)),  # half: not under
    ({'central_inside_hcm': 2499}, (1.0, False, {}, True)),
    ({'dropped': 101, 'kept_by_count': THIN, 'central_inside_hcm': 0},
     (1.0, True, {4: 149}, True)),
])
def test_the_verdict_on_made_up_figures(change, want):
    v = rg.verdict(made_up(1.0), made_up(2.0, **change))
    assert (v['clearance'], v['too_many_drops'], v['thin_counts'],
            v['central_share_low']) == want
    # and the summary says so, line by line
    runs = {1.0: {'lines': [], 'figures': made_up(1.0)},
            2.0: {'lines': [], 'figures': made_up(2.0, **change)}}
    _tsv, txt = rg.clearance_texts(runs, v, COMMIT, 0.11, 'nav:1')
    flags = re.findall(r'^  .{50}(yes|no) ', txt, re.M)
    assert flags == ['yes' if x else 'no' for x in want[1:]]
    assert txt.rstrip().endswith(f'verdict               {want[0]} m')


def test_the_verdict_reads_only_the_2_m_runs_drops_and_counts():
    at_1 = made_up(1.0, dropped=600, kept_by_count={2: 10})
    assert rg.verdict(at_1, made_up(2.0))['clearance'] == 2.0
    # a higher 1.0 m share raises the bar: 0.4 is under half of 0.9
    at_1 = made_up(1.0, central_inside_hcm=9000)
    assert rg.verdict(at_1, made_up(2.0))['clearance'] == 1.0
    with pytest.raises(ValueError, match='undefined'):
        rg.verdict(made_up(1.0), made_up(2.0, central_total_hcm=0))


# ─────────────────────── T13 seeds (§1.10), the corpus ───────────────────────

SPLIT_FRESH = r'''
import sys
sys.path.insert(0, sys.argv[1])
import room_gen as rg
print(rg.split(range(1000, 1040)))
'''


def test_t13_the_test_and_validation_draw_is_reproducible():
    seeds = list(range(1000, 1040))
    a = rg.split(seeds)
    assert a == rg.split(list(reversed(seeds))) == rg.split(seeds)
    want = sorted(seeds)
    random.Random(20261022).shuffle(want)
    assert (a['test'], a['validation'], a['training'], a['dropped']) == (
        want[:10], want[10:15], want[15:], [])
    for hash_seed in ('0', '4242'):
        out = subprocess.run([sys.executable, '-c', SPLIT_FRESH, GEN],
                             capture_output=True, text=True, check=True,
                             env=dict(os.environ, PYTHONHASHSEED=hash_seed),
                             timeout=120)
        assert ast.literal_eval(out.stdout) == a
    with pytest.raises(ValueError, match='take 15'):
        rg.split(range(1000, 1014))
    with pytest.raises(ValueError, match='repeated'):
        rg.split([1000] * 20)


def test_t13_a_replacement_takes_the_next_unused_kept_seed_in_its_role():
    kept_seeds = list(range(1000, 1048, 2))              # 24 kept seeds
    roles = rg.split(kept_seeds[:20])
    t3 = roles['test'][3]
    r1, report = rg.replace(roles, t3, 'coverage failed twice', kept_seeds)
    assert r1['test'][3] == kept_seeds[20]
    assert r1['test'][:3] + r1['test'][4:] == roles['test'][:3] + \
        roles['test'][4:]
    assert (r1['validation'], r1['training']) == (roles['validation'],
                                                  roles['training'])
    assert report == (f'room_{t3} (test) dropped: coverage failed twice; '
                      f'replaced by room_{kept_seeds[20]}')
    assert roles['test'][3] == t3 and roles['dropped'] == []   # not mutated
    v0 = r1['validation'][0]
    r2, _ = rg.replace(r1, v0, 'stage failed twice', kept_seeds)
    assert r2['validation'][0] == kept_seeds[21]
    # the replacement dropped in its turn: the next one, the same role
    r3, _ = rg.replace(r2, kept_seeds[20], 'coverage failed twice',
                       kept_seeds)
    assert r3['test'][3] == kept_seeds[22]
    tr0 = r3['training'][0]
    r4, _ = rg.replace(r3, tr0, 'stage failed twice', kept_seeds)
    assert r4['training'][0] == kept_seeds[23]
    assert [(d['seed'], d['role'], d['replaced_by']) for d in r4['dropped']] \
        == [(t3, 'test', kept_seeds[20]), (v0, 'validation', kept_seeds[21]),
            (kept_seeds[20], 'test', kept_seeds[22]),
            (tr0, 'training', kept_seeds[23])]
    assert [len(r4[k]) for k in rg.ROLES] == [10, 5, 5]
    with pytest.raises(ValueError, match='scan further'):
        rg.replace(r4, r4['test'][0], 'x', kept_seeds)
    with pytest.raises(ValueError, match='no role'):
        rg.replace(r4, t3, 'x', kept_seeds + [2000])       # dropped already
    with pytest.raises(ValueError, match='reason'):
        rg.replace(r4, r4['test'][0], '', kept_seeds + [2000])


def test_t13_the_corpus_is_the_first_n_kept_seeds_from_1000(radius,
                                                            tmp_path):
    seeds, reached = rg.corpus(3, 2.0, radius, kept={})
    assert [r['seed'] for r in reached] == list(range(1000, 1000 +
                                                      len(reached)))
    assert seeds == [r['seed'] for r in reached
                     if r['status'] == 'kept'] and len(seeds) == 3
    assert reached[-1]['seed'] == seeds[-1]
    kept_here = {}
    for r in reached:
        again = rg.draw_room(r['seed'], 2.0, radius,
                             rg.pool_for(r['seed'], kept_here))
        assert (again['status'], again['layout']) == (r['status'],
                                                      r['layout'])
        if again['status'] == 'kept':
            kept_here[r['seed']] = again['layout']
    # §4 item 6: every room the scan reaches goes in the manifest
    path = rg.manifest_add(tmp_path, reached, COMMIT)
    assert [r[0] for r in tsv_rows(path)[1:]] == [str(r['seed'])
                                                  for r in reached]
    with pytest.raises(ValueError, match='not below'):
        rg.corpus(1, 2.0, radius, kept={1000: []})
    with pytest.raises(ValueError, match='needs the kept rooms'):
        next(rg.scan(2.0, radius, first=5))


# ──────────── G1's comparison with the committed files (§4 item 18) ──────────

def committed(name):
    path = os.path.join(REAL_GEN, name)
    if not os.path.isfile(path):
        pytest.skip(f'worlds/gen/{name} does not exist yet; the knowledge '
                    'mode writes it (S1 §1.12, §4 item 18)')
    with open(path, 'rb') as f:
        return f.read()


def test_g1_the_committed_sdf_is_the_rebuilt_one(knowledge):
    data = committed('room_knowledge.sdf')
    assert data == rg.room_bytes(knowledge, COMMIT)[0]


def test_g1_the_committed_truth_file_differs_only_in_its_commit(knowledge):
    data = committed('room_knowledge.truth.json')
    theirs = json.loads(data)
    mine = json.loads(rg.room_bytes(knowledge, COMMIT)[1])
    assert re.fullmatch(r'[0-9a-f]{40}', theirs.pop('commit'))
    assert mine.pop('commit') == COMMIT
    assert mine == theirs
    # with its own commit, the same bytes (§1.16)
    assert rg.room_bytes(knowledge, json.loads(data)['commit'])[1] == data


def test_g1_the_committed_manifest_line_differs_only_in_its_truth_sha(
        knowledge):
    data = committed('manifest.tsv')
    truth = committed('room_knowledge.truth.json')
    rows = [ln.split('\t') for ln in data.decode('utf-8').splitlines()]
    assert rows[0] == NINE
    ours = [dict(zip(NINE, r)) for r in rows[1:] if r[0] == 'null']
    assert len(ours) == 1
    theirs, mine = ours[0], rg.room_line(knowledge, COMMIT)
    their_sha = theirs.pop('truth_sha256')
    mine.pop('truth_sha256')
    assert mine == theirs
    assert their_sha == sha(truth)                          # reading 26
