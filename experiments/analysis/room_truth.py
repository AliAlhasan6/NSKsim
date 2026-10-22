#!/usr/bin/env python3
"""A room's truth, computed from its wall boxes: SPEC_b3_step1 §1.3.

docs/specs/SPEC_b3_step1.md v1.1 (S1): §1.3, §1.3.1, §1.16 and §4 items 11,
15 and 19. One function, `room_truth`, takes the room's walls as boxes and
returns every derived field of §1.3's table, plus `l_min` and `rho` (§4 item
15). The spawns, the seed, the generator commit, the clearance and the SDF's
sha256 are the generator's to add; the generator writes the file and readers
read it (§1.3).

WHAT IS RESTATED HERE, AND WHAT IS REUSED.

    graph_walls.sdf_wall_faces     GW's box faces, long faces and inward faces
                                   and their totals, GW:2149-2180, on the given
                                   boxes. Not its asserts (GW:2145-2147,
                                   GW:2181-2187): they hold only for our room.
    schema_judge.truth             the 12 faces, the inside corners, the slabs,
                                   the counts and the minimum same-facing gap,
                                   SJ:565-624, with no shift
    edges_judge.truth_faces,       E §3.3's faces and occluders on truth,
    _face, truth_occluders         EJ:494-555
    edges_walls.cast,              E §3.3's cast itself, reused as EJ:602-603
    facing_edges                   uses it: rho 0.1, v0.2, caps as occluders

Restated, not imported. schema_judge.truth and graph_walls.sdf_wall_faces read
only knowledge_world.sdf, and §4 item 11 compares this file against
schema_judge.truth, which would prove nothing if one called the other. §4 item
9 counts this file's imports among the generator's own files and names EW, SW
and GW, so schema_judge and edges_judge are not imported either.

IMPORTS. edges_walls, and through it schema_walls and graph_walls (§4 item
19), and the standard library. graph_walls must never import this file; it
reads the truth file instead (§4 item 19). This file does not read
`robot_radius`; the generator does, through GW's reader (§4 item 19).

INPUT. Each box is (name, centre, size, yaw), or a mapping with those keys, as
the truth file's `walls` holds them: centre and size are (x, y, z) in metres,
yaw in radians, Gazebo world frame. The four boundary walls are `wall_north`,
`wall_south`, `wall_east` and `wall_west`; every other box is a slab named
`maze_*` (S1 §1.11). Boxes are kept in the order given, as GW and SJ keep the
SDF's file order (§4 item 12). The footprint is bag_overlap's (BO:497-498):
centre ± size/2 in x and y, so every yaw must be 0 within 1e-9 rad (B3:115-117;
S1 §4 item 10). RT refuses, with ValueError, any box it cannot read that way.

OUTPUT. A dict ready for JSON (S1 §1.16): lists, not tuples; every float
rounded to 6 decimals. `to_json` writes it with sorted keys and a two-space
indent.

READINGS OF S1, accepted as written on 22 Oct 2026.
  1. Overlap (§1.3.1) is measured along the line both faces run along:
     facing faces have opposite axes and share none. Boundary faces span
     their exposed 19.9 m (E:122).
  2. The tags boundary, long and cap are fixed by geometry; l_min moves only
     GW's totals (§4 item 15). At 0.5 the boundary and long faces are SJ's
     12, which come from GW's inward faces (test 1).
  3. "Long" has two meanings: the tag, a slab's long faces (8 in our room),
     and GW's long faces, length >= l_min (16). The tags sit on `faces`,
     GW's counts under `gw_box_face_totals`.
  4. Shapes S1 leaves open: both gaps as [m, name, name], SJ's shape; slab
     ends inside each slab record, as SJ keeps them; `boundary_length_m`
     per face; -0.0 written as 0.0.
  5. Refusals S1 does not rule for RT: a yaw over 1e-9 rad (item 10's, G1's
     tolerance); a name other than the four wall_* or a maze_*; a repeated
     name; a missing boundary wall; a square or non-positive box; a slab not
     strictly inside the boundary walls.
  6. GW's, SJ's and EJ's logic is restated here, not imported (above).
     Tests 1 and 2 guard the restatement against SJ.truth, GW's totals and
     E's registered F*.
  7. SJ.truth's `shift` key is left out of item 11's comparison: it is SJ's
     input for X-S1's decoy (SJ:562-563), not a field of truth.
"""

from __future__ import annotations

import json
import math
import sys
from collections.abc import Mapping
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / 'experiments' / 'analysis'))

import edges_walls as ew                                      # noqa: E402

sw = ew.sw
gw = sw.gw

# ── parameters (S1 §4 item 15) ───────────────────────────────────────────────
L_MIN = gw.L_MIN         # GW:232, 0.5 m: the long-face cut of GW's totals
RHO = 0.1                # E:100-101; EJ:118's TRUTH_RHO: F*'s sample spacing

# ── conventions ──────────────────────────────────────────────────────────────
DECIMALS = 6             # S1 §1.16
YAW_TOL = 1e-9           # rad; S1 §1.5's float tolerance, as §4 item 10 rules
INWARD_OFF = 1e-3        # GW:2169: a hair off the surface, on the free side

BOUNDARY_FACE = {'wall_north': 'N', 'wall_south': 'S', 'wall_east': 'E',
                 'wall_west': 'W'}                              # SJ:161-162
BOUNDARY_SIDE = {'wall_north': 'south', 'wall_south': 'north',
                 'wall_east': 'west', 'wall_west': 'east'}      # inner face
OUTWARD_SUFFIX = {'south': '-y', 'north': '+y', 'west': '-x',
                  'east': '+x'}                                 # SJ:163
SLAB_PREFIX = 'maze_'
AXIS_INDEX = {(float(d[2]), float(d[3])): k for k, d in enumerate(gw.DIRS)}

TAGS = ('boundary', 'long', 'cap')                              # S1 §1.3


# ─────────────────────────────── the input ───────────────────────────────────

def _box(b) -> tuple[str, list[float], list[float], float]:
    if isinstance(b, Mapping):
        name, centre, size, yaw = b['name'], b['centre'], b['size'], b['yaw']
    else:
        name, centre, size, yaw = b
    centre = [float(v) for v in centre]
    size = [float(v) for v in size]
    yaw = float(yaw)
    if not isinstance(name, str) or not name:
        raise ValueError(f'a box has no name: {b!r}')
    if len(centre) != 3 or len(size) != 3:
        raise ValueError(f'{name}: centre and size must be (x, y, z)')
    if not all(math.isfinite(v) for v in centre + size + [yaw]):
        raise ValueError(f'{name}: a number is not finite')
    if min(size) <= 0.0:
        raise ValueError(f'{name}: size {size} is not positive')
    if abs(yaw) > YAW_TOL:
        raise ValueError(f'{name}: yaw {yaw} rad is not 0; the footprint is '
                         'read as axis-aligned (B3:115-117)')
    return name, centre, size, yaw


def _walls(boxes) -> list[dict]:
    """The boxes as wall records, in the order given, or a ValueError."""
    walls = []
    for b in boxes:
        name, (cx, cy, cz), (sx, sy, sz), yaw = _box(b)
        if name in BOUNDARY_FACE:
            kind = 'boundary'
        elif name.startswith(SLAB_PREFIX):
            kind = 'slab'
            if sx == sy:
                raise ValueError(f'{name}: a square footprint runs along '
                                 'neither x nor y (B3:81)')
        else:
            raise ValueError(f'{name}: not a wall_* boundary wall or a maze_* '
                             'slab (B3:73-74)')
        rect = (cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2)  # BO:497
        walls.append({'name': name, 'kind': kind, 'centre': [cx, cy, cz],
                      'size': [sx, sy, sz], 'yaw': yaw, 'rect': rect})
    names = [w['name'] for w in walls]
    if len(set(names)) != len(names):
        raise ValueError(f'a name is repeated: {names}')
    missing = sorted(set(BOUNDARY_FACE) - set(names))
    if missing:
        raise ValueError(f'the boundary walls {missing} are missing')
    return walls


def _interior(by_name: dict) -> tuple[float, float, float, float]:
    """GW:2160-2164: inside all four boundary walls' inner faces."""
    xw = by_name['wall_west'][1]
    xe = by_name['wall_east'][0]
    ys = by_name['wall_south'][3]
    yn = by_name['wall_north'][2]
    if not (xw < xe and ys < yn):
        raise ValueError(f'the boundary walls enclose nothing: x {xw}..{xe}, '
                         f'y {ys}..{yn}')
    return xw, xe, ys, yn


# ──────────────────────── GW's box faces (GW:2149-2180) ──────────────────────

def _box_faces(name: str, rect) -> list[dict]:
    """GW:2150-2156: a box's four faces, in GW's order."""
    x0, x1, y0, y1 = rect
    return [{'model': name, 'side': side, 'p0': p0, 'p1': p1, 'n': n,
             'length': float(length)}
            for side, p0, p1, n, length in (
                ('south', (x0, y0), (x1, y0), (0.0, -1.0), x1 - x0),
                ('north', (x0, y1), (x1, y1), (0.0, 1.0), x1 - x0),
                ('west', (x0, y0), (x0, y1), (-1.0, 0.0), y1 - y0),
                ('east', (x1, y0), (x1, y1), (1.0, 0.0), y1 - y0))]


def gw_box_face_totals(rects: list, interior, l_min: float) -> dict:
    """GW's six totals by GW's own definition, GW:2149-2180, asserting none.

    Every box face; the long ones, length >= l_min; and of those the inward
    ones, whose midpoint, moved 1e-3 m along the outward normal, lies strictly
    inside the interior. Summed in GW's order, so on the same boxes in the
    same order the sums are GW's to the bit. With n slabs inside the boundary
    and l_min between a cap and a slab's length, that is 4(4 + n), 2(4 + n)
    and 4 + 2n faces (S1 §1.3).
    """
    xw, xe, ys, yn = interior
    faces = [f for name, rect in rects for f in _box_faces(name, rect)]
    long_faces = [f for f in faces if f['length'] >= l_min]
    inward = []
    for f in long_faces:
        mx = (f['p0'][0] + f['p1'][0]) / 2.0 + INWARD_OFF * f['n'][0]
        my = (f['p0'][1] + f['p1'][1]) / 2.0 + INWARD_OFF * f['n'][1]
        if xw < mx < xe and ys < my < yn:
            inward.append(f)
    return {'faces': len(faces),
            'length_m': sum(f['length'] for f in faces),
            'long_faces': len(long_faces),
            'long_length_m': sum(f['length'] for f in long_faces),
            'inward_faces': len(inward),
            'inward_length_m': sum(f['length'] for f in inward)}


# ─────────────────────── faces, corners and slabs (SJ) ───────────────────────

def _face(f: dict, interior, tag: str) -> dict:
    """One tagged face, its fields SJ:569-584's, with its two ends added.

    A boundary face runs over its exposed extent, between the two inside
    corners on it; a slab face over the whole face (S:256-258).
    """
    xw, xe, ys, yn = interior
    ax = 'y' if f['n'][0] == 0.0 else 'x'
    v = f['p0'][1] if ax == 'y' else f['p0'][0]
    if tag == 'boundary':
        name = BOUNDARY_FACE[f['model']]
        lo, hi = (xw, xe) if ax == 'y' else (ys, yn)
    else:
        name = f['model'] + OUTWARD_SUFFIX[f['side']]
        i = 0 if ax == 'y' else 1
        lo, hi = sorted((f['p0'][i], f['p1'][i]))
    ends = [[lo, v], [hi, v]] if ax == 'y' else [[v, lo], [v, hi]]
    return {'name': name, 'tag': tag, 'source': f'{f["model"]}.{f["side"]}',
            'ax': ax, 'axis': AXIS_INDEX[f['n']],
            'n': [float(f['n'][0]), float(f['n'][1])],
            'v': v, 'lo': lo, 'hi': hi, 'length_m': float(hi - lo),
            'ends': ends}


def _faces(walls: list, interior) -> dict:
    """S:79's 20 faces in our room: each boundary wall's inner face, tagged
    `boundary`, and every slab face, `long` along the slab and `cap` at its
    ends. The `boundary` and `long` ones are S:256's 12, which SJ reads."""
    xw, xe, ys, yn = interior
    out = {}
    for w in walls:
        x0, x1, y0, y1 = w['rect']
        if w['kind'] == 'boundary':
            sides = {BOUNDARY_SIDE[w['name']]: 'boundary'}
        else:
            if not (xw < x0 and x1 < xe and ys < y0 and y1 < yn):
                raise ValueError(f'{w["name"]}: the slab is not strictly '
                                 'inside the boundary walls (S:71-85)')
            horiz = (x1 - x0) > (y1 - y0)                     # SJ:597
            along = ('south', 'north') if horiz else ('west', 'east')
            sides = {s: ('long' if s in along else 'cap')
                     for s in ('south', 'north', 'west', 'east')}
        for f in _box_faces(w['name'], w['rect']):
            if f['side'] in sides:
                face = _face(f, interior, sides[f['side']])
                out[face['name']] = face
    return out


def _corners(interior) -> list[dict]:
    """SJ:585-592: the four inside corners, each with its two boundary faces.
    """
    xw, xe, ys, yn = interior
    out = []
    for sgx, x in ((-1, xw), (1, xe)):
        for sgy, y in ((-1, ys), (1, yn)):
            ew_, ns_ = ('E' if sgx > 0 else 'W'), ('N' if sgy > 0 else 'S')
            out.append({'name': ew_ + ns_, 'p': [x, y], 'faces': [ew_, ns_]})
    return out


def _slabs(walls: list) -> list[dict]:
    """SJ:593-609: each slab's two long faces, its two ends and the two outside
    corners at each end; and the cap face at each end, in the same order."""
    out = []
    for w in walls:
        if w['kind'] != 'slab':
            continue
        name = w['name']
        x0, x1, y0, y1 = w['rect']
        horiz = (x1 - x0) > (y1 - y0)
        if horiz:
            faces_of = [name + '-y', name + '+y']
            caps = [name + '-x', name + '+x']
            ends = [x0, x1]
            outside = [[[x0, y0], [x0, y1]], [[x1, y0], [x1, y1]]]
        else:
            faces_of = [name + '-x', name + '+x']
            caps = [name + '-y', name + '+y']
            ends = [y0, y1]
            outside = [[[x0, y0], [x1, y0]], [[x0, y1], [x1, y1]]]
        out.append({'name': name, 'horiz': horiz, 'faces': faces_of,
                    'ends': ends, 'outside': outside, 'cap_faces': caps})
    return out


def _outside_corners(slabs: list) -> list[dict]:
    """S:83, S:262: two at each slab end. Each ends one long face of the slab
    (the first point the `-` face, the second the `+` face) and bounds the
    cap at that end."""
    return [{'p': p, 'slab': s['name'], 'end': end,
             'faces': [s['faces'][k], s['cap_faces'][end]]}
            for s in slabs for end in (0, 1)
            for k, p in enumerate(s['outside'][end])]


def _caps(slabs: list) -> list[dict]:
    """EJ:548-554: the 8 slab end caps of our room, as E §3.3's occluders on
    truth: slabs by name, end 0 then 1, each the segment between the end's
    two outside corners."""
    out = []
    for s in sorted(slabs, key=lambda z: z['name']):
        for end in (0, 1):
            a, b = s['outside'][end]
            out.append({'slab': s['name'], 'end': end,
                        'face': s['cap_faces'][end],
                        'p0': [float(a[0]), float(a[1])],
                        'p1': [float(b[0]), float(b[1])]})
    return out


def _min_same_facing_gap(faces12: dict):
    """SJ:610-618: the nearest two faces that look the same way and overlap
    along their line, as [gap_m, name, name], or None."""
    gaps = []
    names = sorted(faces12)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            fa, fb = faces12[a], faces12[b]
            if fa['axis'] != fb['axis']:
                continue
            if min(fa['hi'], fb['hi']) - max(fa['lo'], fb['lo']) > 0:
                gaps.append((abs(fa['v'] - fb['v']), a, b))
    return list(min(gaps)) if gaps else None


def _rect_gap(a, b) -> float:
    """S1 §1.5: the Euclidean distance between two footprints, 0 if they
    touch or overlap."""
    dx = max(0.0, a[0] - b[1], b[0] - a[1])
    dy = max(0.0, a[2] - b[3], b[2] - a[3])
    return math.hypot(dx, dy)


def _narrowest_gap(walls: list):
    """S1 §1.5 (C1): the smallest gap over every pair of walls that includes
    a slab, as [gap_m, name, name] with the names in order, or None. Pairs of
    boundary walls are exempt; they overlap by design (S:71)."""
    gaps = []
    for i, a in enumerate(walls):
        for b in walls[i + 1:]:
            if a['kind'] == b['kind'] == 'boundary':
                continue
            n1, n2 = sorted((a['name'], b['name']))
            gaps.append((_rect_gap(a['rect'], b['rect']), n1, n2))
    return list(min(gaps)) if gaps else None


# ─────────────────────────── F* (S1 §1.3.1, E §3.3) ──────────────────────────

def _cast_faces(faces12: dict) -> list[dict]:
    """EJ:494-524: the 12 faces as `edges_walls.cast` takes them, by name.

    n is the outward normal, u = (n_y, -n_x), q0 the end with the smaller
    t = p . u, and the span the face's exposed extent (E:122, C7).
    """
    out = []
    for name in sorted(faces12):
        f = faces12[name]
        n = (float(f['n'][0]), float(f['n'][1]))
        u = (n[1], -n[0])
        if f['ax'] == 'y':
            a, b = (f['lo'], f['v']), (f['hi'], f['v'])
        else:
            a, b = (f['v'], f['lo']), (f['v'], f['hi'])
        q0, q1 = (a, b) if ew.dot(a, u) <= ew.dot(b, u) else (b, a)
        axis = gw.DIRS[f['axis']][4]
        if ew.AXIS_VEC[axis] != n:
            raise ValueError(f'{name}: the normal {n} is not the axis {axis}')
        t0, t1 = ew.dot(q0, u), ew.dot(q1, u)
        out.append({'key': name, 'own': (ew.SEGMENT, name), 'axis': axis,
                    'n_hat': n, 'u': u, 'q0': q0, 'q1': q1, 'L': t1 - t0,
                    'm': ((q0[0] + q1[0]) / 2.0, (q0[1] + q1[1]) / 2.0),
                    'span': (u, t0, t1)})
    return out


def _cast_occluders(cast_faces: list, caps: list) -> list[dict]:
    """EJ:545-555: each face's own segment, then every cap (v0.2, E:11)."""
    out = [{'key': [ew.SEGMENT, f['key']], 'kind': 'segment',
            'p0': [f['q0'][0], f['q0'][1]], 'p1': [f['q1'][0], f['q1'][1]]}
           for f in cast_faces]
    out += [{'key': [ew.CAP, c['slab'], c['end']], 'kind': 'cap',
             'p0': list(c['p0']), 'p1': list(c['p1'])} for c in caps]
    return out


def facing_pairs(faces12: dict, caps: list, rho: float) -> list[dict]:
    """A room's F* (S1 §1.3.1, C13): E §3.3's cast on its truth at rho, under
    v0.2, caps as occluders, through `edges_walls.cast` as EJ:602-603 casts.

    One record per facing edge, the lower name as i, with E §3.3's attributes
    (w_ij = rho (|V_ij| + |V_ji|) / 2, E:96-98) and `overlap_m`: the length
    over which the two faces' spans along their shared line overlap
    (S1 §1.3.1, for B3:297-298).
    """
    faces = _cast_faces(faces12)
    V, _tally = ew.cast(faces, _cast_occluders(faces, caps), rho)
    edges, _below = ew.facing_edges(faces, V, rho)
    out = []
    for e in edges:
        fi, fj = faces12[e['i']], faces12[e['j']]
        overlap = max(0.0, min(fi['hi'], fj['hi']) - max(fi['lo'], fj['lo']))
        out.append({'i': e['i'], 'j': e['j'], **e['attrs'],
                    'overlap_m': overlap})
    return out


# ──────────────────────────────── the truth ──────────────────────────────────

def room_truth(boxes, l_min: float = L_MIN, rho: float = RHO) -> dict:
    """Every derived field of S1 §1.3's table, from the room's wall boxes.

    l_min sets GW's long faces (GW:2170) and so GW's totals; rho sets F*'s
    sample spacing (E:84-85). Both default as S1 §4 item 15 rules and are
    written into the result. Keys:

        l_min, rho            the two parameters (§4 item 15)
        walls                 each box: centre, size, yaw, footprint
                              [x0, x1, y0, y1] (B3:122)
        faces                 by name, every face tagged boundary, long or
                              cap, with its two ends and outward normal; the
                              boundary and long ones are SJ's 12 (S:256)
        corners               the inside corners and their faces (SJ:585-592)
        slabs                 SJ's slab records (SJ:593-609), plus cap_faces
        outside_corners       S:83, S:262
        caps                  E §3.3's caps on truth (EJ:548-554, EJ:657)
        boundary_length_m     each boundary face's exposed length (E:122)
        facing_pairs          F*, with widths and overlaps (§1.3.1)
        gw_box_face_totals    GW's six totals (GW:298-303, GW:2149-2180)
        narrowest_gap         [m, name, name] (§1.5)
        min_same_facing_gap   [m, name, name], as SJ:610-618
        counts                SJ's five counts (SJ:619-621), plus walls,
                              observable_faces (S:79), caps and facing_pairs
    """
    l_min, rho = float(l_min), float(rho)
    if not (math.isfinite(l_min) and l_min > 0.0):
        raise ValueError(f'l_min {l_min} is not a positive length')
    if not (math.isfinite(rho) and rho > 0.0):
        raise ValueError(f'rho {rho} is not a positive length')
    walls = _walls(boxes)
    rects = [(w['name'], w['rect']) for w in walls]
    interior = _interior(dict(rects))
    faces = _faces(walls, interior)
    faces12 = {n: f for n, f in faces.items() if f['tag'] != 'cap'}
    slabs = _slabs(walls)
    corners = _corners(interior)
    outside = _outside_corners(slabs)
    caps = _caps(slabs)
    fstar = facing_pairs(faces12, caps, rho)
    counts = {'walls': len(walls), 'slabs': len(slabs),
              'inside_corners': len(corners), 'slab_ends': 2 * len(slabs),
              'outside_corners': len(outside), 'faces': len(faces12),
              'observable_faces': len(faces), 'caps': len(caps),
              'facing_pairs': len(fstar)}
    return _ready({
        'l_min': l_min,
        'rho': rho,
        'walls': [{'name': w['name'], 'kind': w['kind'],
                   'centre': w['centre'], 'size': w['size'], 'yaw': w['yaw'],
                   'footprint': list(w['rect'])} for w in walls],
        'faces': faces,
        'corners': corners,
        'slabs': slabs,
        'outside_corners': outside,
        'caps': caps,
        'boundary_length_m': {n: faces[n]['length_m']
                              for n in sorted(BOUNDARY_FACE.values())},
        'facing_pairs': fstar,
        'gw_box_face_totals': gw_box_face_totals(rects, interior, l_min),
        'narrowest_gap': _narrowest_gap(walls),
        'min_same_facing_gap': _min_same_facing_gap(faces12),
        'counts': counts,
    })


# ─────────────────────────────── JSON (§1.16) ────────────────────────────────

def _ready(x):
    """Lists for tuples, floats rounded to DECIMALS, -0.0 written as 0.0."""
    if x is None or isinstance(x, (bool, str)):
        return x
    if isinstance(x, int):
        return int(x)
    if isinstance(x, float):
        if not math.isfinite(x):
            raise ValueError(f'{x} cannot be written to JSON')
        r = round(float(x), DECIMALS)
        return 0.0 if r == 0.0 else r
    if isinstance(x, Mapping):
        if not all(isinstance(k, str) for k in x):
            raise TypeError(f'a key is not a string: {sorted(map(str, x))}')
        return {k: _ready(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_ready(v) for v in x]
    raise TypeError(f'{type(x).__name__} cannot be written to JSON')


def to_json(truth: dict) -> str:
    """S1 §1.16: sorted keys, two-space indent, a final newline."""
    return json.dumps(truth, sort_keys=True, indent=2, allow_nan=False) + '\n'
