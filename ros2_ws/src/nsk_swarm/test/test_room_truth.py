"""Tests for experiments/analysis/room_truth.py (RT), B3 step 1's first piece.

docs/specs/SPEC_b3_step1.md v1.1 (S1): §1.3, §1.3.1, §1.16 and §4 items 11,
15 and 19. The generator and its tests (G1, T1-T20) come later; this file
holds:

  1. RT on our room against schema_judge.truth, on SJ.truth's keys, each
     number within 1e-9 (§4 item 11);
  2. T14's our-room part: GW's totals (GW:298-303), 8 caps and 19.9 m
     (EJ:652-660), 20 and 12 faces (S:79, S:256), 16 outside corners
     (S:83) and F*'s registered 12 pairs and widths (E:151-169);
  3. GW's face counts on a hand-built room with two slabs (§1.3);
  4. byte-identical JSON from two calls on the same boxes (§1.16).

Beside them: F* against edges_judge's own cast, §1.16's format, §4 items 15
and 19, and the boxes RT refuses.

Our room's boxes are read from knowledge_world.sdf with an XML parser, not
bag_overlap's regex, so item 1 compares two parsers as well as two codes. The
modules are loaded by location, as test_schema_judge.py does (TSJ:98-106).
"""

import ast
import importlib.util
import json
import math
import os
import re
import xml.etree.ElementTree as ET
from collections import Counter

import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
ANALYSIS = os.path.join(REPO_ROOT, 'experiments', 'analysis')
SDF_PATH = os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'nsk_swarm', 'worlds',
                        'knowledge_world.sdf')
EDGES_SPEC_PATH = os.path.join(REPO_ROOT, 'docs', 'specs', 'SPEC_b2_edges.md')


def load_module(name):
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(ANALYSIS, f'{name}.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


rt = load_module('room_truth')
sj = load_module('schema_judge')
ej = load_module('edges_judge')
gw, ew = rt.gw, rt.ew

TOL = 1e-9                       # §4 item 11
ROUND_TOL = 0.5e-6 + 1e-12       # what rounding to 6 decimals may move (§1.16)
BOUNDARY_M = 19.9                # E:122, C7: the exposed boundary face
N_CAPS = 8                       # E:81-82: "the 8 slab end caps"

SDF_ORDER = ['wall_north', 'wall_south', 'wall_east', 'wall_west', 'maze_h1',
             'maze_h2', 'maze_v1', 'maze_v2']            # SDF:70-184
TRUE_NAMES = ['E', 'N', 'S', 'W', 'maze_h1+y', 'maze_h1-y', 'maze_h2+y',
              'maze_h2-y', 'maze_v1+x', 'maze_v1-x', 'maze_v2+x', 'maze_v2-x']


def sdf_boxes(path=SDF_PATH):
    """(name, centre, size, yaw) for every box model, in file order.

    Read with xml.etree. A model without a <box> (the ground plane) is
    skipped. Collision and visual sizes must agree, and roll and pitch be 0.
    """
    world = ET.parse(path).getroot().find('world')
    out = []
    for model in world.findall('model'):
        sizes = model.findall('.//box/size')
        if not sizes:
            continue
        got = {tuple(float(v) for v in s.text.split()) for s in sizes}
        assert len(got) == 1, model.get('name')
        size = got.pop()
        pose = [float(v) for v in model.find('pose').text.split()]
        assert len(pose) == 6 and len(size) == 3, model.get('name')
        assert pose[3] == pose[4] == 0.0, model.get('name')
        out.append((model.get('name'), tuple(pose[:3]), size, pose[5]))
    return out


OUTER = [('wall_north', (0.0, 10.0, 0.15), (20.2, 0.1, 0.3), 0.0),
         ('wall_south', (0.0, -10.0, 0.15), (20.2, 0.1, 0.3), 0.0),
         ('wall_east', (10.0, 0.0, 0.15), (0.1, 20.2, 0.3), 0.0),
         ('wall_west', (-10.0, 0.0, 0.15), (0.1, 20.2, 0.3), 0.0)]

# Two slabs, n = 2: a 6 m slab along x and a 5 m slab along y, apart.
TWO_SLABS = OUTER + [('maze_h1', (-2.0, 4.0, 0.15), (6.0, 0.2, 0.3), 0.0),
                     ('maze_v1', (5.0, -3.0, 0.15), (0.2, 5.0, 0.3), 0.0)]


@pytest.fixture(scope='module')
def boxes():
    return sdf_boxes()


@pytest.fixture(scope='module')
def truth(boxes):
    return rt.room_truth(boxes)


@pytest.fixture(scope='module')
def world():
    return gw.sdf_wall_faces(gw.L_MIN)


@pytest.fixture(scope='module')
def sj_truth(world):
    return sj.truth(world)


def plain(x):
    """SJ.truth's tuples as lists, as JSON would hold them."""
    if isinstance(x, dict):
        return {k: plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    return x


def assert_on_keys(got, want, where, tol=TOL):
    """`got` equals `want` on `want`'s keys: numbers within tol, the rest
    exactly. `got` may hold keys `want` lacks."""
    if isinstance(want, dict):
        assert isinstance(got, dict), where
        for k, v in want.items():
            assert k in got, f'{where}.{k} missing'
            assert_on_keys(got[k], v, f'{where}.{k}', tol)
    elif isinstance(want, list):
        assert isinstance(got, list) and len(got) == len(want), where
        for i, (g, w) in enumerate(zip(got, want)):
            assert_on_keys(g, w, f'{where}[{i}]', tol)
    elif isinstance(want, bool) or want is None or isinstance(want, str):
        assert got == want, (where, got, want)
    elif isinstance(want, (int, float)):
        assert isinstance(got, (int, float)) and not isinstance(got, bool), \
            where
        assert abs(got - want) <= tol, (where, got, want)
    else:
        raise AssertionError(f'{where}: unexpected {type(want).__name__}')


def registered_fstar():
    """E:151-169: §5.1's 12 pairs and v0.1 widths, then v0.2's four drops.

    Read from the registered text: the table under "| pair | width under v0.1
    (m) |" and the sentence naming the pairs whose widths drop.
    """
    with open(EDGES_SPEC_PATH, encoding='utf-8') as f:
        lines = f.read().splitlines()
    head = lines.index('| pair | width under v0.1 (m) |')
    rows = {}
    for ln in lines[head + 2:]:
        if not ln.startswith('|'):
            break
        m = re.fullmatch(r'\| (\S+) – (\S+) \| (\d+\.\d\d) \|', ln)
        assert m, ln
        rows[(m.group(1), m.group(2))] = float(m.group(3))
    text = ' '.join(lines)
    m = re.search(r'four widths drop by ([0-9.]+) m: (.+?)\. No pair is '
                  r'created or lost\.', ' '.join(text.split()))
    assert m
    drop = float(m.group(1))
    dropped = [tuple(s.split(' – ')) for s in re.split(r', | and ',
                                                       m.group(2))]
    assert len(rows) == 12 and len(dropped) == 4 and drop == 0.25
    assert all(p in rows for p in dropped)
    return {p: w - (drop if p in dropped else 0.0) for p, w in rows.items()}


# ─────────────────────── 0. the boxes the tests read ─────────────────────────

def test_the_xml_parser_reads_our_eight_walls(boxes):
    assert [b[0] for b in boxes] == SDF_ORDER
    assert all(b[3] == 0.0 for b in boxes)
    by = {b[0]: b for b in boxes}
    assert by['maze_h1'][1:3] == ((-2.5, 3.0, 0.15), (7.0, 0.2, 0.3))
    assert by['wall_east'][1:3] == ((10.0, 0.0, 0.15), (0.1, 20.2, 0.3))


# ──────────────── 1. RT against schema_judge.truth (§4 item 11) ──────────────

def test_item11_rt_equals_sj_truth_on_its_keys(truth, sj_truth):
    """Faces by name (SJ:567-584), corners (SJ:585-592), slabs (SJ:593-609),
    counts (SJ:619-621) and the minimum same-facing gap (SJ:610-618).

    SJ's `shift` is left out: it is SJ's input, (0, 0) for real truth and
    (0.5, 0.5) for X-S1's decoy (SJ:562-563), not a field of truth.
    """
    want = plain(sj_truth)
    assert set(want) == {'shift', 'faces', 'corners', 'slabs', 'counts',
                         'min_same_facing_gap'}
    assert want['shift'] == [0.0, 0.0]
    mine = {n: f for n, f in truth['faces'].items()
            if f['tag'] in ('boundary', 'long')}
    assert sorted(mine) == sorted(want['faces']) == TRUE_NAMES
    assert_on_keys(mine, want['faces'], 'faces')
    for key in ('corners', 'slabs', 'counts', 'min_same_facing_gap'):
        assert_on_keys(truth[key], want[key], key)
    assert truth['min_same_facing_gap'] == [6.0, 'maze_h1+y', 'maze_h2+y']


# ──────────────────────── 2. T14, our room's part ────────────────────────────

def test_t14_gw_totals(truth, world):
    """GW:298-303's six registered totals, and GW's own sdf_wall_faces."""
    t = truth['gw_box_face_totals']
    got = (t['faces'], t['length_m'], t['long_faces'], t['long_length_m'],
           t['inward_faces'], t['inward_length_m'])
    want = (gw.SDF_FACES_TOTAL, gw.SDF_LENGTH_TOTAL_M, gw.SDF_LONG_FACES,
            gw.SDF_LONG_LENGTH_M, gw.SDF_INWARD_FACES, gw.SDF_INWARD_LENGTH_M)
    assert got[0::2] == want[0::2] == (32, 16, 12)
    for g, w in zip(got[1::2], want[1::2]):
        assert abs(g - w) <= gw.SDF_LENGTH_TOL_M, (g, w)
    theirs = (len(world['faces']), sum(f['length'] for f in world['faces']),
              len(world['long_faces']),
              sum(f['length'] for f in world['long_faces']),
              len(world['inward']), sum(f['length'] for f in world['inward']))
    assert got[0::2] == theirs[0::2]
    for g, w in zip(got[1::2], theirs[1::2]):
        assert abs(g - w) <= TOL, (g, w)


def test_t14_eight_caps_and_19_9_m(truth):
    """EJ:652-660: 8 caps (E:81-82) and every boundary face 19.9 m (E:122)."""
    caps = truth['caps']
    assert len(caps) == truth['counts']['caps'] == N_CAPS
    assert [(c['slab'], c['end']) for c in caps] == [
        (s, e) for s in ('maze_h1', 'maze_h2', 'maze_v1', 'maze_v2')
        for e in (0, 1)]
    assert caps[0]['p0'] == [-6.0, 2.9] and caps[0]['p1'] == [-6.0, 3.1]
    assert caps[0]['face'] == 'maze_h1-x'
    assert sorted(truth['boundary_length_m']) == ['E', 'N', 'S', 'W']
    for name, length in truth['boundary_length_m'].items():
        assert abs(length - BOUNDARY_M) <= ew.SLACK, name
        assert truth['faces'][name]['length_m'] == length


def test_t14_twenty_and_twelve_faces(truth):
    """S:79's 20 carry all three tags; S:256's 12 are boundary and long."""
    faces = truth['faces']
    assert Counter(f['tag'] for f in faces.values()) == {
        'boundary': 4, 'long': 8, 'cap': 8}
    assert len(faces) == truth['counts']['observable_faces'] == 20
    twelve = sorted(n for n, f in faces.items() if f['tag'] != 'cap')
    assert twelve == TRUE_NAMES and truth['counts']['faces'] == 12
    assert faces['N']['ends'] == [[-9.95, 9.95], [9.95, 9.95]]
    assert faces['N']['n'] == [0.0, -1.0]
    assert faces['maze_v1-y']['tag'] == 'cap'
    assert faces['maze_v1-y']['length_m'] == pytest.approx(0.2, abs=TOL)


def test_t14_sixteen_outside_corners(truth):
    """S:83: 16, at the slabs' corners, each a free end of a long face."""
    oc = truth['outside_corners']
    assert len(oc) == truth['counts']['outside_corners'] == 16
    assert len({tuple(c['p']) for c in oc}) == 16
    faces = truth['faces']
    for c in oc:
        long_face, cap = c['faces']
        assert faces[long_face]['tag'] == 'long'
        assert faces[cap]['tag'] == 'cap'
        assert c['p'] in faces[long_face]['ends'], c
        assert c['p'] in faces[cap]['ends'], c


def test_t14_fstar_registered_pairs_and_widths(truth):
    """E:151-169: §5.1's 12 pairs; under v0.2 four widths 0.25 m lower."""
    want = registered_fstar()
    got = {(p['i'], p['j']): p for p in truth['facing_pairs']}
    assert set(got) == set(want) and truth['counts']['facing_pairs'] == 12
    rho = truth['rho']
    for pair, width in want.items():
        p = got[pair]
        assert abs(p['width_m'] - width) <= TOL, (pair, p['width_m'], width)
        assert p['n_ij'] + p['n_ji'] == round(2.0 * width / rho), pair
    assert got[('E', 'W')]['overlap_m'] == 19.9
    assert got[('E', 'maze_v1+x')]['overlap_m'] == 5.0
    assert got[('maze_h1-y', 'maze_h2+y')]['overlap_m'] == 2.0


def test_fstar_equals_the_judges_own_cast(truth, world):
    """Beside T14: RT's cast is edges_judge's G-E1 item 2 cast (EJ:1266),
    sample for sample. Floats differ only by RT's rounding to 6 decimals."""
    G2 = ej.truth_graph(world, ej.TRUTH_RHO)
    theirs = ej.fstar_of(G2)
    mine = {(p['i'], p['j']): p for p in truth['facing_pairs']}
    assert list(mine) == list(theirs)
    for pair, a in theirs.items():
        p = mine[pair]
        assert (p['n_ij'], p['n_ji']) == (a['n_ij'], a['n_ji']), pair
        for k in ('width_m', 'gap_m', 'offset_m', 'bearing_deg'):
            assert abs(p[k] - a[k]) <= ROUND_TOL, (pair, k, p[k], a[k])


# ─────────────── 3. GW's counts on a hand-built two-slab room ────────────────

def test_gw_counts_follow_n_on_a_two_slab_room():
    """S1 §1.3: n slabs give 4(4 + n) box faces, 2(4 + n) long, 4 + 2n inward.

    Lengths by hand: four boundary walls of 2 x 20.2 + 2 x 0.1 = 40.6 m, a
    6 m slab of 12.4 m and a 5 m slab of 10.4 m: 185.2 m. Long: 8 x 20.2 +
    12 + 10 = 183.6 m. Inward: 4 x 20.2 + 12 + 10 = 102.8 m.
    """
    n = 2
    t = rt.room_truth(TWO_SLABS)['gw_box_face_totals']
    assert (t['faces'], t['long_faces'], t['inward_faces']) == (
        4 * (4 + n), 2 * (4 + n), 4 + 2 * n) == (24, 12, 8)
    assert t['length_m'] == pytest.approx(185.2, abs=TOL)
    assert t['long_length_m'] == pytest.approx(183.6, abs=TOL)
    assert t['inward_length_m'] == pytest.approx(102.8, abs=TOL)


# ───────────────────── 4. byte-identical JSON (§1.16) ────────────────────────

@pytest.mark.parametrize('room', ['ours', 'two_slabs'])
def test_two_calls_give_byte_identical_json(room, boxes):
    b = boxes if room == 'ours' else TWO_SLABS
    first = rt.to_json(rt.room_truth(b)).encode('utf-8')
    second = rt.to_json(rt.room_truth(b)).encode('utf-8')
    assert first == second


def test_json_is_sorted_two_space_and_six_decimals(truth):
    """§1.16: sorted keys, two-space indent, floats at 6 decimals; RT's
    result is already JSON's (lists, not tuples) and survives a round trip."""
    text = rt.to_json(truth)
    assert text == json.dumps(json.loads(text), sort_keys=True,
                              indent=2) + '\n'
    assert json.loads(text) == truth

    def walk(x):
        if isinstance(x, dict):
            for v in x.values():
                walk(v)
        elif isinstance(x, list):
            for v in x:
                walk(v)
        elif isinstance(x, float):
            assert round(x, 6) == x and math.isfinite(x), x
        else:
            assert x is None or isinstance(x, (bool, int, str)), type(x)

    walk(truth)


# ─────────────────────── §4 items 15 and 19, refusals ────────────────────────

def test_item15_l_min_and_rho_are_arguments_and_written(boxes, truth):
    assert truth['l_min'] == gw.L_MIN == 0.5 and truth['rho'] == 0.1
    # Below the 0.2 m slab caps and above the 0.1 m boundary ends, GW's long
    # and inward faces gain the 8 slab caps.
    t = rt.room_truth(boxes, l_min=0.15, rho=0.05)
    assert t['l_min'] == 0.15 and t['rho'] == 0.05
    g = t['gw_box_face_totals']
    assert (g['faces'], g['long_faces'], g['inward_faces']) == (32, 24, 20)
    assert g['inward_length_m'] == pytest.approx(128.8 + 1.6, abs=TOL)
    # The tags are geometric; only GW's totals and F*'s samples move.
    assert t['faces'] == truth['faces']
    # E sees W where neither maze_v1 (y -4..1) nor maze_v2 (y -1..4) is in
    # the way: |y| > 4 on the 19.9 m face. Samples sit at -9.95 + (k + 1/2)
    # rho, so 59 per side at rho 0.1 (11.8 m, E:153) and 119 at 0.05 (11.9 m).
    w = {(p['i'], p['j']): p for p in t['facing_pairs']}
    assert (w[('E', 'W')]['n_ij'], w[('E', 'W')]['n_ji']) == (238, 238)
    assert w[('E', 'W')]['width_m'] == 11.9


def test_item19_imports(truth):
    """RT imports edges_walls and the standard library (§4 items 9, 19);
    graph_walls, schema_walls and edges_walls do not import RT."""
    with open(os.path.join(ANALYSIS, 'room_truth.py'), encoding='utf-8') as f:
        tree = ast.parse(f.read())
    mods = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            mods |= {a.name.split('.')[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom):
            mods.add(node.module.split('.')[0])
    assert mods == {'__future__', 'collections', 'edges_walls', 'json',
                    'math', 'pathlib', 'sys'}
    for name in ('graph_walls', 'schema_walls', 'edges_walls'):
        with open(os.path.join(ANALYSIS, f'{name}.py'),
                  encoding='utf-8') as f:
            assert 'room_truth' not in f.read(), name


def _edit(boxes, which, change):
    out = []
    for n, c, s, y in boxes:
        if n == which:
            n, c, s, y = (change.get('name', n), change.get('centre', c),
                          change.get('size', s), change.get('yaw', y))
        out.append((n, c, s, y))
    return out


@pytest.mark.parametrize('change, words', [
    (('maze_h1', {'yaw': 0.01}), 'yaw'),
    (('maze_h1', {'name': 'slab_h1'}), 'not a wall_'),
    (('maze_h1', {'name': 'maze_v1'}), 'repeated'),
    (('wall_west', {'name': 'maze_w'}), 'missing'),
    (('maze_h1', {'size': (0.2, 0.2, 0.3)}), 'square'),
    (('maze_h1', {'centre': (-6.0, 9.95, 0.15)}), 'inside'),
    (('maze_h1', {'size': (7.0, 0.0, 0.3)}), 'not positive'),
])
def test_rt_refuses_boxes_it_cannot_read(change, words):
    which, edit = change
    with pytest.raises(ValueError, match=words):
        rt.room_truth(_edit(TWO_SLABS, which, edit))
