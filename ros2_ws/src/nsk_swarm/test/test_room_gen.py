"""Tests for experiments/gen/room_gen.py (RG), B3 step 1's generator core.

docs/specs/SPEC_b3_step1.md v1.1 (S1), §3: T1-T12 as §3.2 states them (T8
without its manifest part), T15, T18's two name lists, T19, G1's seven
checks (§1.12) on room_knowledge written to a temporary folder, and §3.3's
determinism in one process and in two fresh ones. T13, T14's file part,
T16, T17, T20 and G1's comparison with the committed files come with the
next piece, which writes into worlds/gen/.

Files are read back with xml.etree; bag_overlap's regex is used only where a
check names BO. Modules are loaded by location (TSJ:98-106). No test needs
git: the commit is passed in (C11).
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
from collections import deque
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
SEEDS = range(40)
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


def test_the_fixture_is_not_empty(rooms, kept):
    assert len(rooms) == 80 and len(kept) >= 60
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
    with pytest.raises(ValueError, match='worlds/gen'):
        rg.write_room(rg.GEN_DIR, knowledge, COMMIT)
    with pytest.raises(ValueError, match='worlds/gen'):
        rg.write_room(rg.GEN_DIR / 'sub', knowledge, COMMIT)
    assert not rg.GEN_DIR.exists()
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
