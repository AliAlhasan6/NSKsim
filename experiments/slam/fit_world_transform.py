#!/usr/bin/env python3
"""Determine empirically which PGM row convention and which direction of the
map->odom transform place the five offline SLAM maps into world coordinates.

Hand-composing the transform failed in both directions -- 7.4/1.5/12.8/2.9/40.8%
and 9.0/12.7/6.9/0.9/78.0% on-wall, both far below the free-search baselines --
so the error is not the direction of that one transform alone. Rather than argue
the composition out, this measures it: free-fit each map into the world with no
prior, then ask which of four analytic candidates (2 row conventions x 2
transform directions) reproduces the best free fit that map admits.

Best across BOTH conventions, not within each. A mirrored reading judged only
against other mirrored placements passes on being the best of them, however far
behind the upright reading of the same map it is -- which is how a 99.5% A and
an 80.4% B were once both called winners (see candidate_gate).

The verdict rests only on maps that actually fit the world (see WELL_FIT_FLOOR).
A map that does not is fitting its own noise, and its free fit is not a
reference any analytic candidate could be expected to reproduce; those robots
are printed as diagnostics instead. If no candidate agrees even on the
well-fitting maps, this says so rather than promoting the nearest miss.

Candidates that land on the same placement are merged before the verdict is
formed (see MERGE_XY_M), so one placement reached two ways cannot report itself
as an ambiguity between two.

Pure numpy / scipy / PyYAML / PIL -- no rclpy, no rosbag2_py, no ROS at all.
Runs inside the venv:

    venv/bin/python experiments/slam/fit_world_transform.py [--run RUN] [--spawn-rev REV]
        [--world-path <room>.sdf] [--out-dir DIR]

The wall geometry and the on-wall scorer are imported from
experiments/analysis/bag_overlap.py, never reimplemented. A second scorer would
make every comparison against the existing baselines meaningless.

Writes to experiments/logs/ only, or to --out-dir: one JSON and one PNG per
robot. Never /tmp.

A GENERATED ROOM (SPEC_b3_step2 v1.1, amendment 1, rulings 1.1-1.4, 1.11).
--world-path names a room's world file. The walls (wall mask, candidates,
scores and PNG) and the spawns then come from the truth file beside it, read by
bag_overlap.load_room(), which refuses a pair that does not hold together at
exit 2, before any map or output is opened. --bag still corroborates the spawns
against parked robots, its lines naming each one "truth-file spawn" where they
read "DOT_POSES" without a room. The self-check is skipped, since its
remembered figures belong to the knowledge world's phaseB_run1 map
(SPEC_b3.md:170), and the JSON records it as skipped, with spawn_rev null,
spawn_source the truth file and a room block naming both files and their
sha256s. --spawn-rev beside
--world-path refuses, as does a corpus input (a b3_ run, bag or out-dir, or a
path under experiments/logs/b3/) without it. Without --world-path nothing
changes: walls from the knowledge world, DOT_POSES at --spawn-rev (fc050c4 when
not given), and the same JSON, keys and all.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import yaml

# PIL and scipy are imported inside the three functions that use them --
# load_map, coarse_search and render -- not here. CI imports this module only
# to reach placements_coincide() and merge_groups() for the merge tests
# (test_fit_world_transform.py). Nothing in ros-core, navigation2,
# nav2-bringup or slam-toolbox pulls python3-scipy, and the pip installs in
# ci.yml name scipy only as an extra (torch_geometric[full],
# networkx[default]), so SCIPY IS ABSENT THERE. Pillow is installed, but on
# purpose and for run_health.py's write_png (a32bc6c), not for this file --
# nothing here may assume it stays. A module-level import of either is a
# COLLECTION error that takes the whole nsk_swarm suite down, not just these
# tests, which is what happened on 03d666c. numpy and yaml stay here: both
# are present in that container, and every function in this file needs numpy
# anyway.
#
# THE RULE FOR TESTS: a test that calls into load_map, coarse_search or render
# needs that library at CALL time and must be skipped without it -- deferring
# the import moves the failure from collection into the test, it does not
# remove it. Mark such a test the way needs_scipy marks the coarse_search one
# in test_fit_world_transform.py. Every other function here is numpy-only and
# its tests must keep running in CI.
#
# Same convention bag_overlap.py already uses for rosbag2_py and the ROS
# message types (bag_overlap.py:157, 242).

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / 'experiments' / 'analysis'))

# The single definition of "this point landed on a known wall" for this project.
# ON_WALL_TOL is 0.15 m; dist_to_nearest_wall is exact rectangle distance over
# the world's box models. Deliberately NOT a cKDTree over sampled wall surfaces:
# that would be a second scorer (a point inside a box would score nonzero where
# this scores 0) and the numbers below would no longer be comparable to the
# 7.4/1.5/12.8/2.9/40.8% and 96.4% baselines that motivated this script.
from bag_overlap import (  # noqa: E402
    BAG_ERA_REV,
    NUM_ROBOTS,
    ON_WALL_TOL,
    add_world_argument,
    check_spawn_against_truth,
    die,
    dist_to_nearest_wall,
    read_first_truth_poses,
    resolve_spawn_poses,
    room_from_args,
    world_walls,
)

# Where a cell sits, from the one definition. This file keeps its own
# occupied-only PIL reader rather than calling trinary_map.classify -- that
# independence is deliberate and test_robot_divergence pins the two occupied sets
# equal -- but the LATTICE is not a second opinion anybody wants: cell_points used
# to place cells at origin + (i+0.5)*res while diagnose_karto placed them at
# origin + i*res, and only one of those can be where Karto put them.
from trinary_map import (  # noqa: E402
    cell_centre,
    cell_centre_provenance,
)

MAPS_DIR = REPO_ROOT / 'experiments' / 'maps'
LOGS_DIR = REPO_ROOT / 'experiments' / 'logs'   # inputs: map_to_odom_{RUN}_robot_N.txt
OUT_DIR = LOGS_DIR                              # outputs: the JSON and the PNGs (--out-dir)

# What the JSON says of the self-check in a generated room: skipped, and why.
SELF_CHECK_SKIPPED = {'skipped': 'SPEC_b3.md:170'}
DEFAULT_RUN = 'phaseB_run1'
RUN = DEFAULT_RUN                # both rebound from --run in main()
MAP_STEM = f'{DEFAULT_RUN}_robot'

# ── coarse search ────────────────────────────────────────────────────────────
COARSE_CELL = 0.1       # m, lattice for the FFT correlation
THETA_STEP = 1.0        # deg, over the full -180..+180 range
NMS_RADIUS = 0.5        # m, translation-space non-maximum suppression
N_PEAKS = 5
TOPK_PER_THETA = 20     # local maxima kept per theta before the global NMS
MASK_MARGIN = 1.0       # m, padding past the world bounds

# ── refinement ───────────────────────────────────────────────────────────────
REFINE_THETA = 1.0      # deg, +/- about each coarse peak
REFINE_THETA_STEP = 0.1
REFINE_XY = 0.15        # m, +/- about each coarse peak
REFINE_XY_STEP = 0.02

# ── agreement thresholds for the four analytic candidates ────────────────────
# The translation threshold is 0.25 m, not 0.1 m. Sub-cell agreement was never
# reachable: the coarse lattice is COARSE_CELL = 0.1 m, so a free fit is seeded
# at a peak already quantised to 0.1 m and the refinement only searches
# +/-REFINE_XY around it. A 0.1 m gate therefore asked a 0.1 m-quantised search
# to agree to within one quantum of itself. 0.25 m is above that floor while
# still being a small fraction of the errors actually seen (robots 0/1/3 miss by
# metres under every candidate).
AGREE_THETA_DEG = 1.0
AGREE_XY_M = 0.25

# ── coincident candidates ────────────────────────────────────────────────────
# The two directions are different compositions but not always different
# PLACEMENTS. world_T_odom o map_T_odom and world_T_odom o inverse(map_T_odom)
# land on the same spot whenever map_T_odom is its own inverse. Identity is the
# common case -- every run with the matcher off has it -- but it is NOT the
# only one: any involution does it, a 180 deg rotation included. So the test is
# on the resulting placement, never on "map->odom is identity".
#
# Counting one placement twice made it two winners, and the verdict came out
# AMBIGUOUS explaining that the world is too symmetric to separate them. That
# explanation was false: there was one placement, not two the wall overlap
# could not tell apart. Coincident candidates are therefore merged before the
# verdict is formed.
#
# Half a map cell and 0.1 deg. This is a duplicate test, not an agreement test,
# so it is far tighter than AGREE_XY_M above: candidates that coincide do so to
# floating-point noise, while distinct ones are nowhere near (arm C's two
# directions differ by 0.98 m and 0.44 deg, twenty cells away).
MERGE_XY_M = 0.05        # half of COARSE_CELL
MERGE_THETA_DEG = 0.1

# ── which maps the verdict is allowed to rest on ─────────────────────────────
# A map that does not fit the world at all has a free fit that is fitting its
# own noise, so its "optimum" is not a reference any analytic candidate could be
# expected to reproduce. Only maps whose best free fit clears this floor gate
# the verdict; the rest are printed as diagnostics. At the time of writing this
# selects robot_2 (88.2%) and robot_4 (97.2%), and excludes robot_0 (49.6%),
# robot_1 (67.2%) and robot_3 (41.9%) -- robot_3 is a genuinely broken map and
# robot_1 partly so. Expressed as a score floor rather than a list of robot ids
# so that it stays meaningful if the maps are regenerated.
WELL_FIT_FLOOR = 0.80

# ── self-check ───────────────────────────────────────────────────────────────
# robot_4 scored 96.4% at -3.0 deg under an earlier +/-45 deg search. That run
# is not in the repo -- no committed script or log contains either figure -- so
# this reproduces a remembered result. If it cannot be reproduced the port is
# broken and nothing below is worth reading, so it aborts.
#
# The score is checked as specified, at 1 percentage point. The angle is NOT
# checked at +/-0.5 deg, because this objective cannot resolve that: robot_4's
# map has 250 occupied cells, so one cell is 0.4 pp, and the on-wall score sits
# on a flat plateau from about -3.5 to -1.0 deg where every angle scores within
# two cells of every other (-3.5 deg scores exactly 96.4%). A 0.5 deg gate would
# be testing which grid point a search happened to stop on, not whether it found
# the same solution. So the angle test is: the remembered angle and the measured
# optimum must be joined by a contiguous run of angles along which the score
# never falls more than CHECK_SCORE_TOL below the optimum -- i.e. they are the
# same solution. The strict +/-0.5 deg figure is still computed and printed.
CHECK_ROBOT = 4
CHECK_CONVENTION = 'A'
CHECK_THETA_LIMIT = 45.0
CHECK_SCORE = 0.964
CHECK_THETA = -3.0
CHECK_SCORE_TOL = 0.01
CHECK_THETA_TOL = 0.5    # reported only, not gated on -- see above
PLATEAU_STEP = 0.1       # deg
PLATEAU_XY = 0.30        # m, dx/dy re-optimised at each angle along the walk
PLATEAU_MAX = 45.0       # deg, walk no further than the search itself went

# ── how an analytic candidate is judged ──────────────────────────────────────
# By its own score against the best free fit, at CHECK_SCORE_TOL -- the rule
# the self-check above already applies to itself, for the same reason.
#
# The rule it replaces compared (theta, dx, dy) against the nearest of five
# peaks at AGREE_THETA_DEG = 1.0 deg. Two things made that unachievable rather
# than strict:
#
#   The peak list can be missing the answer. coarse_search suppresses in
#   TRANSLATION only (deliberately, so five peaks are five places rather than
#   one place at five angles), so a 180 deg twin that needs the SAME
#   translation is deleted as a duplicate. On b2maps_e0t_kp the spawn
#   candidate sat 0.307 m from peak 1 -- inside NMS_RADIUS -- and its twin
#   never entered the list; misfit() then matched it to peak 5, 86.9 deg and
#   9.13 m away, because misfit takes the MAX of the normalised deltas and
#   1 deg of angle outweighs metres of translation. Seeding the candidate
#   placements into the peak list before NMS fixes the list; the gate below
#   fixes what is asked of it.
#
#   A 1 deg gate is finer than this objective resolves. On b2maps_e0_kp the
#   candidate landed 0.036 m and 0.071 m from a peak scoring EXACTLY what the
#   best free fit scores, and failed on 1.4 deg of angle -- while the free
#   fit's own optimum sits 1.4 deg from truth. The self-check documents this
#   as a plateau: one occupied cell is a few tenths of a percentage point, so
#   a range of angles scores within noise of each other.
#
# So: a candidate passes when it scores within CHECK_SCORE_TOL of the best
# free fit AND clears the same WELL_FIT_FLOOR the free fit must clear. The
# angle, the offset, the peak it lands on and the plateau it sits on are all
# still computed and printed -- they are how a passing candidate is read --
# but none of them decides the verdict.
CANDIDATE_SCORE_TOL = CHECK_SCORE_TOL

# PNG rendering
PX_PER_M = 40


def utc_stamp() -> tuple[str, str]:
    """(filename-safe stamp, full ISO 8601) for this run."""
    now = datetime.now(timezone.utc).replace(microsecond=0)
    return now.strftime('%Y%m%dT%H%M%SZ'), now.isoformat()


def wrap_deg(a: float) -> float:
    """Fold an angle difference into (-180, +180] so +179 and -179 are close."""
    return (a + 180.0) % 360.0 - 180.0


def rel(p: Path) -> str:
    """Repo-relative path for printing, or the absolute one if it sits outside."""
    try:
        return str(p.relative_to(REPO_ROOT))
    except ValueError:
        return str(p)


# ─────────────────────────────── inputs ─────────────────────────────────────

def load_map(n: int, stem: str | None = None, *, maps_dir: Path | None = None) -> dict:
    """Occupied cells plus every YAML field the placement depends on.

    resolution is read, never assumed: these maps carry 0.10000000149011612,
    not 0.1, and the difference is a third of a cell across an 88-cell map.
    stem defaults to MAP_STEM (i.e. the --run being fitted); the self-check
    passes the phaseB_run1 stem explicitly because its expected figures belong
    to that map.
    """
    from PIL import Image

    stem = MAP_STEM if stem is None else stem
    maps_dir = MAPS_DIR if maps_dir is None else maps_dir
    pgm = maps_dir / f'{stem}{n}.pgm'
    meta_path = maps_dir / f'{stem}{n}.yaml'
    for p in (pgm, meta_path):
        if not p.is_file():
            die(f'map input not found: {p}')

    meta = yaml.safe_load(meta_path.read_text())
    res = float(meta['resolution'])
    origin = [float(v) for v in meta['origin']]
    negate = int(meta['negate'])
    occupied_thresh = float(meta['occupied_thresh'])

    img = np.asarray(Image.open(pgm))
    if img.ndim != 2:
        die(f'{pgm.name} is not greyscale (shape {img.shape})')
    # map_server's occupancy convention: negate flips which end of the range
    # means "occupied".
    p_occ = (img / 255.0) if negate else ((255.0 - img) / 255.0)
    rows, cols = np.nonzero(p_occ > occupied_thresh)
    if rows.size == 0:
        die(f'{pgm.name} has no cells above occupied_thresh={occupied_thresh}')

    return {
        'robot': n,
        'pgm': pgm,
        'yaml': meta_path,
        'md5': hashlib.md5(pgm.read_bytes()).hexdigest(),
        'height': int(img.shape[0]),
        'width': int(img.shape[1]),
        'resolution': res,
        'origin': origin,
        'negate': negate,
        'occupied_thresh': occupied_thresh,
        'rows': rows,
        'cols': cols,
        'n_occupied': int(rows.size),
    }


def cell_points(m: dict, convention: str) -> np.ndarray:
    """Lift occupied cells to points in the map frame under one row convention.

    x is the same either way; the conventions differ only in whether row 0 is
    the top of the image (A, map_server's bottom-left origin) or the bottom (B).

    Cell centres come from trinary_map.cell_centre, i.e. origin + i*res, because
    these maps carry a Karto grid offset as their origin. Reading them the ROS way
    put every occupied cell 0.05 m too far in +x and +y, which is a translation of
    the whole point cloud and therefore lands straight in the fitted dx/dy.
    """
    res, (ox, oy) = m['resolution'], m['origin'][:2]
    x = cell_centre(ox, m['cols'], res)
    if convention == 'A':
        y = cell_centre(oy, m['height'] - 1 - m['rows'], res)
    elif convention == 'B':
        y = cell_centre(oy, m['rows'], res)
    else:
        die(f'unknown convention {convention!r}')
    return np.column_stack([x, y])


def load_map_to_odom(n: int) -> tuple[tuple[float, float, float], Path]:
    """((x, y, yaw), resolved path) of the map->odom transform from tf2_echo.

    The files repeat the same sample several times. Every block is checked
    rather than trusting the first: a file whose blocks disagree would mean the
    transform was still moving when it was captured, and a single number would
    not describe it.
    """
    path = LOGS_DIR / f'map_to_odom_{RUN}_robot_{n}.txt'
    if not path.is_file():
        # Only the default run may fall back to the legacy pre-RUN filename;
        # other runs never wrote one, and falling back would silently read
        # phaseB data into a different run's fit.
        legacy = LOGS_DIR / f'map_to_odom_robot_{n}.txt'
        if RUN == DEFAULT_RUN and legacy.is_file():
            path = legacy
        elif RUN == DEFAULT_RUN:
            die(f'map->odom log not found: {path} (nor legacy {legacy})')
        else:
            die(f'map->odom log not found: {path}')
    return read_map_to_odom(path)


def read_map_to_odom(path: Path) -> tuple[tuple[float, float, float], Path]:
    """Parse the capture at this exact path, without consulting the fitter's RUN."""
    if not path.is_file():
        die(f'map->odom log not found: {path}')
    text = path.read_text()

    trans = re.findall(r'Translation: \[\s*(-?[\d.]+),\s*(-?[\d.]+),', text)
    yaws = re.findall(r'RPY \(radian\) \[\s*-?[\d.]+,\s*-?[\d.]+,\s*(-?[\d.]+)\]', text)
    if not trans or len(trans) != len(yaws):
        die(f'could not parse a translation+RPY pair out of {path.name} '
            f'({len(trans)} translations, {len(yaws)} yaws)')

    blocks = {(t[0], t[1], y) for t, y in zip(trans, yaws)}
    if len(blocks) != 1:
        die(f'{path.name} holds {len(blocks)} differing map->odom samples; the '
            'transform was not settled, so no single value describes it')

    return (float(trans[0][0]), float(trans[0][1]), float(yaws[0])), path


# ───────────────────────── placement parameterisation ───────────────────────
#
# A placement is (theta, dx, dy):
#
#     world_p = R(theta) . (p_map - c) + c + (dx, dy)
#
# with c the centroid of that map's occupied cloud. Identity (0, 0, 0) leaves
# the map at its own YAML origin, and rotation about c keeps the cloud in place
# so dx/dy stay interpretable as "how far the map moved". Any rigid transform
# decomposes into this form uniquely, so the free fits and the analytic
# candidates are directly comparable.


def place(pts: np.ndarray, c: np.ndarray, theta_deg: float,
          dx: float, dy: float) -> np.ndarray:
    t = math.radians(theta_deg)
    ct, st = math.cos(t), math.sin(t)
    q = pts - c
    return np.column_stack([
        c[0] + dx + q[:, 0] * ct - q[:, 1] * st,
        c[1] + dy + q[:, 0] * st + q[:, 1] * ct,
    ])


def rigid(x: float, y: float, yaw: float) -> np.ndarray:
    ct, st = math.cos(yaw), math.sin(yaw)
    return np.array([[ct, -st, x], [st, ct, y], [0.0, 0.0, 1.0]])


def invert(m: np.ndarray) -> np.ndarray:
    r, t = m[:2, :2], m[:2, 2]
    out = np.eye(3)
    out[:2, :2] = r.T
    out[:2, 2] = -r.T @ t
    return out


def to_placement(m: np.ndarray, c: np.ndarray) -> tuple[float, float, float]:
    """Express a 3x3 rigid transform in the (theta, dx, dy) parameterisation."""
    theta = math.degrees(math.atan2(m[1, 0], m[0, 0]))
    moved = m @ np.array([c[0], c[1], 1.0])
    return theta, float(moved[0] - c[0]), float(moved[1] - c[1])


# ────────────────────────────── exact scorer ────────────────────────────────

def score_exact(pts: np.ndarray, rects) -> float:
    """Fraction of points within ON_WALL_TOL of a wall. The imported scorer."""
    return float(np.count_nonzero(dist_to_nearest_wall(pts, rects) < ON_WALL_TOL) / len(pts))


def score_many(clouds: np.ndarray, rects) -> np.ndarray:
    """score_exact over a (K, N, 2) stack, in one call to the scorer."""
    k, n, _ = clouds.shape
    d = dist_to_nearest_wall(clouds.reshape(k * n, 2), rects)
    return (d.reshape(k, n) < ON_WALL_TOL).mean(axis=1)


# ─────────────────────── coarse search: FFT correlation ─────────────────────

def build_wall_mask(rects) -> tuple[np.ndarray, float, float]:
    """Rasterise "within ON_WALL_TOL of a wall" once, at COARSE_CELL.

    Built with the imported scorer on the cell centres, so "on wall" has one
    definition in the coarse pass and the exact pass alike.
    """
    x0 = min(r[0] for r in rects) - MASK_MARGIN
    x1 = max(r[1] for r in rects) + MASK_MARGIN
    y0 = min(r[2] for r in rects) - MASK_MARGIN
    y1 = max(r[3] for r in rects) + MASK_MARGIN

    xs = np.arange(x0, x1 + COARSE_CELL, COARSE_CELL)
    ys = np.arange(y0, y1 + COARSE_CELL, COARSE_CELL)
    gx, gy = np.meshgrid(xs, ys)
    d = dist_to_nearest_wall(np.column_stack([gx.ravel(), gy.ravel()]), rects)
    return (d < ON_WALL_TOL).reshape(gy.shape), float(xs[0]), float(ys[0])


def coarse_search(pts, c, mask, wx0, wy0, thetas,
                  seeds=()) -> tuple[list[dict], dict]:
    """Score every (dx, dy) at every theta by cross-correlation.

    Brute-forcing this pose space point-by-point is hours. Instead, for each
    fixed theta one fftconvolve yields the on-wall count at *every* translation
    at once. Because the whole correlation comes out regardless, the shifts are
    not cropped to a box: the full output is kept. A +/-5 m box anchored at the
    YAML origin provably excludes the analytic candidates for robot_1 and
    robot_3 (robot_3 by up to 11.6 m), which would make their comparison a
    boundary artefact rather than a fit.

    Coarse scores are quantised twice -- theta to THETA_STEP, translation to
    COARSE_CELL -- so they seed the refinement and are never reported as
    results.
    """
    from scipy.ndimage import maximum_filter
    from scipy.signal import fftconvolve

    mask_f = mask.astype(np.float64)
    mh, mw = mask.shape
    nms_cells = int(round(NMS_RADIUS / COARSE_CELL))
    n_pts = len(pts)

    cand = []
    dx_span, dy_span = [], []
    q = pts - c
    for theta in thetas:
        t = math.radians(theta)
        ct, st = math.cos(t), math.sin(t)
        qx = c[0] + q[:, 0] * ct - q[:, 1] * st
        qy = c[1] + q[:, 0] * st + q[:, 1] * ct

        # Counts, not a binary image: after rotation two occupied cells can land
        # in one lattice cell, and the score is a fraction of points.
        px0, py0 = qx.min(), qy.min()
        iv = np.rint((qx - px0) / COARSE_CELL).astype(np.int64)
        iu = np.rint((qy - py0) / COARSE_CELL).astype(np.int64)
        img = np.zeros((iu.max() + 1, iv.max() + 1), dtype=np.float64)
        np.add.at(img, (iu, iv), 1.0)
        ph, pw = img.shape

        corr = np.rint(fftconvolve(mask_f, img[::-1, ::-1], mode='full'))

        # corr[i, j] pairs point-image cell (u, v) with mask cell
        # (i - (ph-1) + u, j - (pw-1) + v), so the world translation is:
        #   dx = wx0 + (j - (pw-1)) * cell - px0
        # The full output spans every shift where the two images touch at all:
        ch, cw = corr.shape
        dx_span += [wx0 - (pw - 1) * COARSE_CELL - px0,
                    wx0 + (cw - pw) * COARSE_CELL - px0]
        dy_span += [wy0 - (ph - 1) * COARSE_CELL - py0,
                    wy0 + (ch - ph) * COARSE_CELL - py0]

        local_max = maximum_filter(corr, size=2 * nms_cells + 1)
        hits = (corr == local_max) & (corr > 0)
        flat = np.flatnonzero(hits.ravel())
        if flat.size == 0:
            continue
        vals = corr.ravel()[flat]
        if flat.size > TOPK_PER_THETA:
            keep = np.argpartition(vals, -TOPK_PER_THETA)[-TOPK_PER_THETA:]
            flat, vals = flat[keep], vals[keep]
        ii, jj = np.unravel_index(flat, corr.shape)
        dxs = wx0 + (jj - (pw - 1)) * COARSE_CELL - px0
        dys = wy0 + (ii - (ph - 1)) * COARSE_CELL - py0
        for v, dx, dy in zip(vals, dxs, dys):
            cand.append((v / n_pts, float(theta), float(dx), float(dy)))

    if not cand:
        die('coarse search found no placement with a single point on a wall')

    # Greedy non-maximum suppression in translation. Suppressing across theta
    # too is deliberate: without it the five "peaks" would be one location at
    # theta, theta+1, theta-1, ... rather than five distinct placements.
    cand.sort(key=lambda r: -r[0])
    peaks = []
    for sc, th, dx, dy in cand:
        if any(math.hypot(dx - p['dx'], dy - p['dy']) < NMS_RADIUS for p in peaks):
            continue
        peaks.append({'theta': th, 'dx': dx, 'dy': dy, 'coarse_score': sc,
                      'seeded': False})
        if len(peaks) == N_PEAKS:
            break

    # Seeded placements, appended AFTER the NMS and exempt from it. They are
    # the analytic candidates' own placements, and the whole point is that the
    # suppression above can delete exactly these: a 180 deg twin needs the same
    # translation as the peak it twins, so NMS reads it as a duplicate
    # location. Appended rather than inserted, and never allowed to suppress a
    # correlation peak, so the free search's own five answers are untouched --
    # 'seeded' marks them, and the free-fit optimum is taken from the
    # unseeded ones.
    for s in seeds:
        peaks.append({'theta': float(s['theta']), 'dx': float(s['dx']),
                      'dy': float(s['dy']), 'coarse_score': None,
                      'seeded': True})

    bounds = {
        'theta_deg': [float(min(thetas)), float(max(thetas))],
        'theta_step_deg': THETA_STEP,
        'dx_m': [float(min(dx_span)), float(max(dx_span))],
        'dy_m': [float(min(dy_span)), float(max(dy_span))],
        'translation_step_m': COARSE_CELL,
        'note': 'all shifts of the full correlation, not cropped to a box',
    }
    return peaks, bounds


# ──────────────────────────── exact refinement ──────────────────────────────

def refine(pts, c, peak, rects) -> dict:
    """Exhaustive exact search in a small box around one coarse peak."""
    thetas = peak['theta'] + np.arange(-REFINE_THETA, REFINE_THETA + 1e-9,
                                       REFINE_THETA_STEP)
    offs = np.arange(-REFINE_XY, REFINE_XY + 1e-9, REFINE_XY_STEP)
    ox, oy = np.meshgrid(offs, offs)
    shifts = np.column_stack([ox.ravel(), oy.ravel()])

    best = None
    q = pts - c
    for theta in thetas:
        t = math.radians(theta)
        ct, st = math.cos(t), math.sin(t)
        rot = np.column_stack([
            c[0] + peak['dx'] + q[:, 0] * ct - q[:, 1] * st,
            c[1] + peak['dy'] + q[:, 0] * st + q[:, 1] * ct,
        ])
        scores = score_many(rot[None, :, :] + shifts[:, None, :], rects)
        k = int(np.argmax(scores))
        if best is None or scores[k] > best['score']:
            best = {
                'score': float(scores[k]),
                'theta': float(theta),
                'dx': float(peak['dx'] + shifts[k, 0]),
                'dy': float(peak['dy'] + shifts[k, 1]),
            }
    best['coarse_score'] = peak['coarse_score']
    best['coarse_theta'] = peak['theta']
    best['coarse_dx'] = peak['dx']
    best['coarse_dy'] = peak['dy']
    # A seeded peak is refined exactly like any other -- the refinement is what
    # turns "the candidate's placement" into "the local optimum beside it",
    # which is what makes the reported offset mean something.
    best['seeded'] = bool(peak.get('seeded', False))
    return best


def free_fit(pts, c, mask, wx0, wy0, rects, thetas, seeds=()):
    peaks, bounds = coarse_search(pts, c, mask, wx0, wy0, thetas, seeds)
    refined = sorted((refine(pts, c, p, rects) for p in peaks),
                     key=lambda r: -r['score'])
    return refined, bounds


def free_optimum(refined: list[dict]) -> dict:
    """The best peak the FREE search found, ignoring any seeded ones.

    The reference for both the gate and the reported deltas. A seeded peak is
    the candidate's own placement, so measuring the candidate against it would
    be measuring it against itself.
    """
    return next(p for p in refined if not p.get('seeded'))


def best_free_convention(refined_by_conv: dict[str, list[dict]]) -> tuple[str, float]:
    """(convention, score) of the best free optimum across the conventions fitted.

    THE one definition of the reference a candidate is judged against, read by
    both the gate in main() and the well-fit floor in report(). Those two used
    to compute it separately and disagree: report() took the max over
    conventions while the gate took the candidate's own convention.

    Ties go to the first convention in the mapping's order -- A when both were
    fitted, since main() builds it in `conventions` order. The accumulator this
    replaces broke ties the same way, comparing with a strict `>`.
    """
    conv = max(refined_by_conv,
               key=lambda cv: free_optimum(refined_by_conv[cv])['score'])
    return conv, free_optimum(refined_by_conv[conv])['score']


def convention_margin_pp(refined_by_conv: dict[str, list[dict]]) -> float | None:
    """Best A minus best B free fit, in percentage points. None unless both.

    How far apart the two readings of one map are. REPORTED ONLY -- no verdict
    turns on it. It is what makes a passing B candidate readable: on
    b2maps_k4_cut1200 the mirrored reading is 18.8 pp behind the upright one,
    which is not a world symmetry the wall overlap cannot resolve.
    """
    if not {'A', 'B'} <= set(refined_by_conv):
        return None
    return 100.0 * (free_optimum(refined_by_conv['A'])['score']
                    - free_optimum(refined_by_conv['B'])['score'])


def gate_all_conventions(refined_by_conv: dict[str, list[dict]],
                         cands_by_conv: dict[str, list[dict]]) -> dict:
    """Judge every candidate of one map against ONE reference. Pure.

    This is the whole of what the two-pass structure in main() buys: every
    convention is fitted before anything is judged, and then every candidate --
    whatever convention it belongs to -- is gated against the best free score
    across the conventions fitted. Only own_convention_score varies between
    them, and that is reported, never gated.

    Split out of main() so that wiring is testable without running a search:
    main() does the fitting, this decides, report() reads the result.
    """
    ref_conv, ref_score = best_free_convention(refined_by_conv)
    for conv, cands in cands_by_conv.items():
        own = free_optimum(refined_by_conv[conv])['score']
        for cand in cands:
            cand['gate'] = candidate_gate(cand['score'], ref_score,
                                          reference_convention=ref_conv,
                                          own_convention_score=own)
    return {'reference_convention': ref_conv, 'reference_score': ref_score,
            'convention_margin_pp': convention_margin_pp(refined_by_conv)}


def candidate_gate(cand_score: float, reference_score: float,
                   tol: float = CANDIDATE_SCORE_TOL,
                   floor: float = WELL_FIT_FLOOR,
                   reference_convention: str | None = None,
                   own_convention_score: float | None = None) -> dict:
    """Whether a candidate passes, judged on its own score. Pure.

    Two conditions, both about the score alone: it must be within `tol` of the
    best free fit across the conventions fitted for this map, and it must clear
    the same floor the free fit has to clear for the map to gate anything at
    all. The second is not redundant -- a map whose free fit is 40% has a best
    the candidate could match while neither is a fit of the world.

    THE REFERENCE IS THE BEST ACROSS CONVENTIONS, not the free optimum of the
    candidate's own convention. Gating a B candidate against B's own optimum
    asks only "is this the best mirrored placement of this map", never "is a
    mirrored reading of this map competitive at all" -- and B's optimum can
    clear the floor while sitting well under A's. On b2maps_k4_cut1200 it did:
    A fits at 99.5% and B at 80.7%, so B's 80.4% candidate passed on 0.3 pp of
    its own convention and the verdict came out AMBIGUOUS, blaming world
    symmetry for a 19.1 pp difference. Against the best across conventions it
    fails and the verdict is RESOLVED A.

    reference_convention names which convention supplied the reference.
    own_convention_score, when given, records the comparison this gate no
    longer makes: the same gap against the candidate's own convention.
    REPORTED ONLY -- nothing here reads it back.
    """
    # 1e-9 of slack, the same the self-check uses on its plateau bounds: a
    # score exactly one tolerance below the best differs from -tol by float
    # representation alone (0.945 - 0.955 is -0.010000000000000009), and an
    # edge that rejects on that is not the edge it claims to be.
    gap = cand_score - reference_score
    return {
        'score': cand_score,
        'reference_score': reference_score,
        'reference_convention': reference_convention,
        'score_gap': gap, 'tol': tol, 'floor': floor,
        'own_convention_score': own_convention_score,
        'own_convention_gap': (None if own_convention_score is None
                               else cand_score - own_convention_score),
        'within_tol': bool(gap >= -tol - 1e-9),
        'clears_floor': bool(cand_score >= floor - 1e-9),
        'pass': bool(gap >= -tol - 1e-9 and cand_score >= floor - 1e-9),
    }


# ───────────────────────── the four analytic candidates ─────────────────────

def analytic_candidates(m: dict, convention: str, spawn, mto, rects) -> list[dict]:
    """world_T_odom composed with map_T_odom, and with its inverse.

    map_T_odom carries odom-frame coordinates into the map frame, so mapping a
    map-frame point out to odom is the inverse. Both are scored anyway: which
    direction the logged transform actually represents is the open question.
    """
    pts = cell_points(m, convention)
    c = pts.mean(axis=0)
    w_t_o = rigid(spawn[0], spawn[1], 0.0)   # yaw 0, see main()
    m_t_o = rigid(*mto)

    out = []
    for label, comp in (('world_T_odom o map_T_odom', w_t_o @ m_t_o),
                        ('world_T_odom o inverse(map_T_odom)', w_t_o @ invert(m_t_o))):
        theta, dx, dy = to_placement(comp, c)
        out.append({
            'label': label,
            'convention': convention,
            'theta': theta, 'dx': dx, 'dy': dy,
            'score': score_exact(place(pts, c, theta, dx, dy), rects),
        })
    return out


def deltas(cand: dict, fit: dict) -> tuple[float, float, float]:
    return (wrap_deg(cand['theta'] - fit['theta']),
            cand['dx'] - fit['dx'],
            cand['dy'] - fit['dy'])


def misfit(cand: dict, fit: dict) -> float:
    """Distance in units of the agreement thresholds. <= 1 means it agrees."""
    dth, ddx, ddy = deltas(cand, fit)
    return max(abs(dth) / AGREE_THETA_DEG,
               abs(ddx) / AGREE_XY_M, abs(ddy) / AGREE_XY_M)


def agrees(cand: dict, fit: dict) -> bool:
    return misfit(cand, fit) <= 1.0


def placements_coincide(a: dict, b: dict) -> bool:
    """Whether two candidates land on the same placement.

    Asked of the placement itself, so it catches every transform that is its
    own inverse rather than only the identity that prompted it.
    """
    return (abs(wrap_deg(a['theta'] - b['theta'])) <= MERGE_THETA_DEG
            and abs(a['dx'] - b['dx']) <= MERGE_XY_M
            and abs(a['dy'] - b['dy']) <= MERGE_XY_M)


def merge_groups(cands: list[dict]) -> list[list[str]]:
    """Candidate labels grouped by the placement they land on.

    A group of more than one is the same answer reached two ways, and must be
    counted once. Grouping is by first match; with two candidates per
    convention a chain cannot arise, and at this tolerance one would mean they
    were all coincident anyway.
    """
    groups: list[list[int]] = []
    for i, cand in enumerate(cands):
        for g in groups:
            if placements_coincide(cands[g[0]], cand):
                g.append(i)
                break
        else:
            groups.append([i])
    return [[cands[i]['label'] for i in g] for g in groups]


def best_match(cand: dict, peaks: list[dict]) -> dict:
    """Which of the free fit's peaks the candidate actually lands on.

    Peak 1 alone is not a safe reference. This world is a square room with a
    symmetric maze, so placements come in near-exact 180 deg twins that score
    identically -- robot_4 convention A has two peaks at 97.2%, at +178.4 and
    -1.5 deg -- and which of a tied pair sorts first is arbitrary. Comparing a
    candidate only against peak 1 would make agreement a coin flip on those.
    """
    k = min(range(len(peaks)), key=lambda i: misfit(cand, peaks[i]))
    dth, ddx, ddy = deltas(cand, peaks[k])
    return {'peak_rank': k + 1, 'peak_score': peaks[k]['score'],
            'delta_theta_deg': dth, 'delta_dx_m': ddx, 'delta_dy_m': ddy,
            'agrees': bool(agrees(cand, peaks[k]))}


# ──────────────────────────────── rendering ─────────────────────────────────

def render(m: dict, convention: str, fit: dict, rects, out_path: Path) -> None:
    """SDF walls plus the map's occupied cells at the best transform.

    Required output, not decoration: metrics alone were misleading about
    robot_2 (good map, wrong placement) and robot_3 (genuinely broken).
    Drawn with PIL to stay inside this script's dependency list.
    """
    from PIL import Image, ImageDraw

    x0 = min(r[0] for r in rects) - MASK_MARGIN
    x1 = max(r[1] for r in rects) + MASK_MARGIN
    y0 = min(r[2] for r in rects) - MASK_MARGIN
    y1 = max(r[3] for r in rects) + MASK_MARGIN
    w = int((x1 - x0) * PX_PER_M)
    h = int((y1 - y0) * PX_PER_M)

    def to_px(x, y):
        # +y is up in the world, down in the image.
        return ((x - x0) * PX_PER_M, (y1 - y) * PX_PER_M)

    img = Image.new('RGB', (w, h + 34), 'white')
    draw = ImageDraw.Draw(img)
    for rx0, rx1, ry0, ry1 in rects:
        a, b = to_px(rx0, ry1), to_px(rx1, ry0)
        draw.rectangle([a, b], fill=(170, 170, 170), outline=(110, 110, 110))

    pts = cell_points(m, convention)
    world = place(pts, pts.mean(axis=0), fit['theta'], fit['dx'], fit['dy'])
    on = dist_to_nearest_wall(world, rects) < ON_WALL_TOL
    for (x, y), hit in zip(world, on):
        px, py = to_px(x, y)
        # red = off-wall, blue = on-wall, so a wrong placement is visible at a
        # glance rather than only in the percentage.
        col = (30, 90, 220) if hit else (220, 40, 40)
        draw.ellipse([px - 1.6, py - 1.6, px + 1.6, py + 1.6], fill=col)

    draw.text((6, h + 6),
              f"robot_{m['robot']}  convention {convention}  "
              f"theta={fit['theta']:+.2f} deg  dx={fit['dx']:+.3f}  dy={fit['dy']:+.3f}  "
              f"on-wall {100 * fit['score']:.1f}%  "
              f"(blue on-wall, red off; grey = SDF walls)",
              fill=(0, 0, 0))
    img.save(out_path)


# ──────────────────────────────── self-check ────────────────────────────────

def best_score_at_theta(pts, c, rects, theta, dx, dy) -> float:
    """Best on-wall score at a fixed angle, dx/dy re-optimised around (dx, dy)."""
    offs = np.arange(-PLATEAU_XY, PLATEAU_XY + 1e-9, REFINE_XY_STEP)
    ox, oy = np.meshgrid(offs, offs)
    shifts = np.column_stack([ox.ravel(), oy.ravel()])
    t = math.radians(theta)
    ct, st = math.cos(t), math.sin(t)
    q = pts - c
    rot = np.column_stack([c[0] + dx + q[:, 0] * ct - q[:, 1] * st,
                           c[1] + dy + q[:, 0] * st + q[:, 1] * ct])
    return float(score_many(rot[None, :, :] + shifts[:, None, :], rects).max())


def plateau_span(pts, c, rects, best, floor) -> tuple[float, float]:
    """Widest contiguous run of angles about best['theta'] scoring >= floor."""
    lo = hi = best['theta']
    for direction in (-PLATEAU_STEP, PLATEAU_STEP):
        theta = best['theta']
        while abs(theta - best['theta']) < PLATEAU_MAX:
            theta += direction
            if best_score_at_theta(pts, c, rects, theta,
                                   best['dx'], best['dy']) < floor:
                break
            lo, hi = min(lo, theta), max(hi, theta)
    return lo, hi


def self_check(mask, wx0, wy0, rects) -> dict:
    # Always the phaseB_run1 map, whatever --run says: CHECK_SCORE/CHECK_THETA
    # are remembered figures for that map, and checking any other run's map
    # against them would fail for reasons that say nothing about the port.
    m = load_map(CHECK_ROBOT, stem=f'{DEFAULT_RUN}_robot')
    pts = cell_points(m, CHECK_CONVENTION)
    c = pts.mean(axis=0)
    thetas = np.arange(-CHECK_THETA_LIMIT, CHECK_THETA_LIMIT + 1e-9, THETA_STEP)
    refined, _ = free_fit(pts, c, mask, wx0, wy0, rects, thetas)
    best = refined[0]

    d_score = best['score'] - CHECK_SCORE
    d_theta = wrap_deg(best['theta'] - CHECK_THETA)
    score_ok = abs(d_score) <= CHECK_SCORE_TOL

    floor = best['score'] - CHECK_SCORE_TOL
    lo, hi = plateau_span(pts, c, rects, best, floor)
    at_expected = best_score_at_theta(pts, c, rects, CHECK_THETA,
                                      best['dx'], best['dy'])
    theta_ok = lo - 1e-9 <= CHECK_THETA <= hi + 1e-9
    ok = score_ok and theta_ok

    print('self-check -- robot_4, convention A, theta restricted to '
          f'+/-{CHECK_THETA_LIMIT:.0f} deg')
    print(f'  expected: {100 * CHECK_SCORE:.1f}% on-wall at {CHECK_THETA:+.1f} deg')
    print(f'  measured: {100 * best["score"]:.1f}% on-wall at {best["theta"]:+.2f} deg '
          f'(dx={best["dx"]:+.3f}, dy={best["dy"]:+.3f})')
    print(f'  score:    {100 * d_score:+.1f} pp vs expected '
          f'(tol {100 * CHECK_SCORE_TOL:.0f} pp) -> {"ok" if score_ok else "FAIL"}')
    print(f'  angle:    plateau within {100 * CHECK_SCORE_TOL:.0f} pp of the optimum '
          f'spans {lo:+.1f}..{hi:+.1f} deg; expected {CHECK_THETA:+.1f} deg scores '
          f'{100 * at_expected:.1f}%')
    print(f'            -> expected angle is {"on" if theta_ok else "NOT on"} '
          'the same plateau as the measured optimum')
    print(f'            (strict |dtheta| = {abs(d_theta):.2f} deg vs the '
          f'{CHECK_THETA_TOL} deg figure: reported, not gated -- one occupied cell')
    print(f'             is {100 / m["n_occupied"]:.1f} pp here, so the plateau is flat '
          'to within a couple of cells)')
    print('  note: the expected figures are not recorded anywhere in the repo, so')
    print('        this reproduces a remembered result. A failure is a broken port')
    print('        OR a difference in how that earlier ad-hoc search was set up.')
    print(f'  -> {"PASS" if ok else "FAIL"}\n')

    result = {'expected_score': CHECK_SCORE, 'expected_theta_deg': CHECK_THETA,
              'measured': best, 'delta_score': d_score,
              'delta_theta_deg': d_theta,
              'strict_theta_tol_deg': CHECK_THETA_TOL,
              'strict_theta_criterion_pass': bool(abs(d_theta) <= CHECK_THETA_TOL),
              'plateau_deg': [lo, hi],
              'score_at_expected_theta': at_expected,
              'score_pass': bool(score_ok), 'theta_pass': bool(theta_ok),
              'pass': bool(ok)}
    if not ok:
        die('self-check FAILED. The port of the scorer or the placement '
            'parameterisation disagrees with the earlier +/-45 deg result, so no '
            'other number this script could print is worth reading. Nothing was '
            'written.')
    return result


# ────────────────────────────────── main ────────────────────────────────────

def main() -> None:
    global RUN, MAP_STEM

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--convention', choices=['A', 'B', 'both'], default='both',
                    help='row convention to fit (default both -- the comparison '
                         'needs both to be meaningful)')
    ap.add_argument('--robot', type=int, action='append',
                    help='restrict to robot N (repeatable; default all five)')
    ap.add_argument('--run', default=DEFAULT_RUN,
                    help='offline-SLAM run name: maps are experiments/maps/'
                         '<RUN>_robot<N>.* and map->odom logs are experiments/'
                         'logs/map_to_odom_<RUN>_robot_<N>.txt '
                         '(default %(default)s)')
    ap.add_argument('--spawn-rev', default=None,
                    help='git rev whose launch-file DOT_POSES gives the spawn '
                         f'poses for this run (default {BAG_ERA_REV}, the '
                         'phaseB bag era). Not with --world-path')
    ap.add_argument('--bag',
                    help='bag this run was mapped from. Used only to '
                         'corroborate --spawn-rev against robots that never '
                         'moved; without it the spawn table is unverified. '
                         'Reading a bag needs the ROS environment, so this is '
                         'the one flag that does not run from a bare venv')
    add_world_argument(ap)
    ap.add_argument('--out-dir', default=None,
                    help='where the JSON and the PNGs are written (default '
                         'experiments/logs/)')
    ap.add_argument('--maps-dir', type=Path, help='directory containing this replay’s map pair')
    ap.add_argument('--tf-path', type=Path, help='exact TF capture for a single robot')
    args = ap.parse_args()
    if args.tf_path is not None and (not args.robot or len(args.robot) != 1
            or args.tf_path.name != f'map_to_odom_{args.run}_robot_{args.robot[0]}.txt'):
        ap.error('--tf-path requires one robot and its run-specific capture')

    RUN = args.run
    MAP_STEM = f'{RUN}_robot'

    conventions = ['A', 'B'] if args.convention == 'both' else [args.convention]
    robots = sorted(set(args.robot)) if args.robot else list(range(NUM_ROBOTS))
    for n in robots:
        if not 0 <= n < NUM_ROBOTS:
            die(f'--robot {n} is out of range 0..{NUM_ROBOTS - 1}')

    # The room, or None for the knowledge world. Every refusal (exit 2) comes
    # here, before any map, bag or output is opened.
    room = room_from_args(args, {'--spawn-rev': args.spawn_rev},
                          inputs=(args.run, args.bag, args.out_dir, args.maps_dir, args.tf_path))
    if room is None and args.spawn_rev is None:
        args.spawn_rev = BAG_ERA_REV
    out_dir = OUT_DIR if args.out_dir is None else Path(args.out_dir)
    # What the spawns are, as printed and checked: the table's revision, or
    # the room's truth file.
    spawn_label = args.spawn_rev if room is None else room.source()

    stamp, iso = utc_stamp()
    out_dir.mkdir(parents=True, exist_ok=True)

    rects = world_walls() if room is None else room.rects()
    mask, wx0, wy0 = build_wall_mask(rects)

    # ── self-check first: nothing else runs if the scorer port is broken ──
    # Not in a generated room: its figures are the knowledge world's
    # phaseB_run1 map's, and SPEC_b3.md:170 skips it there.
    if room is None:
        check = self_check(mask, wx0, wy0, rects)
    else:
        check = dict(SELF_CHECK_SKIPPED)
        print('self-check -- skipped in a generated room (SPEC_b3.md:170): its '
              'expected figures')
        print('  belong to the knowledge world\'s phaseB_run1 map, not to '
              f'{rel(room.world.resolve())}\n')

    # world_T_odom. bag_overlap's parser reads DOT_POSES at --spawn-rev and
    # drops the table's yaw. That is only sound while the spawn action passes
    # ros_gz_sim just -x -y -z; resolve_spawn_poses() verifies that at the
    # requested rev and dies if the launch file passes '-Y'. At BAG_ERA_REV it
    # is also an empirical finding (applying the yaw collapsed robot_1
    # 45.1% -> 0.3%), so world_T_odom is a pure translation. A room's truth
    # file is held to the same: load_room() refuses a spawn yaw that is not 0.
    spawn = resolve_spawn_poses(args.spawn_rev) if room is None else room.spawns
    print(f'world_T_odom (pure translation, spawn yaw 0 -- '
          f'{"DOT_POSES @ " if room is None else ""}{spawn_label}):')
    for n in robots:
        print(f'  robot_{n}: x={spawn[n][0]:+.3f}  y={spawn[n][1]:+.3f}')

    # The free fit never sees these poses -- it searches the full correlation
    # at every theta -- so a wrong table cannot move a score. It moves the
    # analytic candidates instead, and the eras are 3.15 m apart against an
    # AGREE_XY_M of 0.25, so every candidate misses and the run reports
    # UNRESOLVED: a frame-chain bug that was never there. Hence this gate.
    spawn_checked = False
    # In a room the lines of this check name the truth file's spawns, never
    # DOT_POSES or a revision; without one they are as before.
    checked = 'spawn-rev' if room is None else 'truth-file spawn'
    if args.bag:
        first_pose, max_disp = (read_first_truth_poses(args.bag) if room is None
                                else read_first_truth_poses(args.bag, room=room))
        # In a room its lines label the spawns "truth-file spawn", not
        # DOT_POSES; without one they are as before.
        ok, lines, parked = check_spawn_against_truth(
            first_pose, max_disp, spawn, spawn_label, room=room)
        print(f'\n{checked} corroboration against {rel(Path(args.bag))}:')
        for line in lines:
            print(line)
        if not ok:
            if room is None:
                die(f'the spawn table at {args.spawn_rev} does not describe '
                    f'{args.bag}. Re-run with the revision that does.')
            die(f'the spawns in {spawn_label} do not describe {args.bag}: '
                'this bag was not recorded in that room. Nothing was written.')
        if not parked:
            print('  no robot was parked, so the '
                  f'{"revision stays" if room is None else "truth-file spawns stay"}'
                  ' unverified')
        spawn_checked = bool(parked)
    else:
        print('\n  spawn table UNVERIFIED -- pass --bag to corroborate it '
              'against the parked robots' if room is None else
              '\n  truth-file spawns UNVERIFIED -- pass --bag to corroborate '
              'them against the parked robots')

    print(f'\nwall mask: {mask.shape[1]} x {mask.shape[0]} cells @ {COARSE_CELL} m, '
          f'origin ({wx0:.1f}, {wy0:.1f}), {int(mask.sum())} on-wall cells')
    thetas = np.arange(-180.0, 180.0, THETA_STEP)
    print(f'coarse: {len(thetas)} thetas x every shift of the full correlation\n')

    results, png_paths = {}, {}
    for n in robots:
        m = load_map(n) if args.maps_dir is None else load_map(n, maps_dir=args.maps_dir)
        mto, mto_path = (load_map_to_odom(n) if args.tf_path is None
                         else read_map_to_odom(args.tf_path))
        print(f'robot_{n}: {m["width"]}x{m["height"]} cells, {m["n_occupied"]} occupied, '
              f'res={m["resolution"]!r}, md5={m["md5"][:12]}...')
        print(f'  map_T_odom: x={mto[0]:+.3f} y={mto[1]:+.3f} yaw={math.degrees(mto[2]):+.2f} deg '
              f'({rel(mto_path)})')

        entry = {
            'pgm': m['pgm'].name, 'pgm_md5': m['md5'],
            'pgm_path': rel(m['pgm']), 'yaml_path': rel(m['yaml']),
            'map_to_odom_path': rel(mto_path),
            'width': m['width'], 'height': m['height'],
            'n_occupied': m['n_occupied'],
            'resolution': m['resolution'], 'origin': m['origin'],
            'negate': m['negate'], 'occupied_thresh': m['occupied_thresh'],
            'map_T_odom': {'x': mto[0], 'y': mto[1], 'yaw_rad': mto[2],
                           'yaw_deg': math.degrees(mto[2])},
            'world_T_odom': {'x': spawn[n][0], 'y': spawn[n][1], 'yaw_rad': 0.0},
            'conventions': {},
        }

        # ── pass 1: fit every convention, judge nothing yet ──
        # Nothing may be gated until all of them are in, because the reference
        # is the best free fit ACROSS conventions. Fitting and gating in one
        # pass is what compared a mirrored reading only with other mirrored
        # placements (see candidate_gate).
        fits: dict[str, dict] = {}
        for conv in conventions:
            pts = cell_points(m, conv)
            c = pts.mean(axis=0)
            # Candidates first: their placements are seeded into the peak list
            # so the free search cannot suppress the very placement being
            # tested (see coarse_search).
            cands = analytic_candidates(m, conv, spawn[n], mto, rects)
            refined, bounds = free_fit(pts, c, mask, wx0, wy0, rects, thetas,
                                       seeds=cands)
            optimum = free_optimum(refined)
            fits[conv] = {'pts': pts, 'c': c, 'cands': cands,
                          'refined': refined, 'bounds': bounds,
                          'optimum': optimum}
            print(f'  convention {conv}: free fit {100 * optimum["score"]:5.1f}% at '
                  f'theta={optimum["theta"]:+7.2f} dx={optimum["dx"]:+6.3f} '
                  f'dy={optimum["dy"]:+6.3f}')

        # ── the gate: one reference for every candidate of this map ──
        gate_info = gate_all_conventions(
            {cv: f['refined'] for cv, f in fits.items()},
            {cv: f['cands'] for cv, f in fits.items()})
        ref_conv = gate_info['reference_convention']
        ref_score = gate_info['reference_score']
        margin = gate_info['convention_margin_pp']
        if len(conventions) > 1:
            print(f'  reference for every candidate below: convention {ref_conv} at '
                  f'{100 * ref_score:.1f}%'
                  + (f' (A-B margin {margin:+.1f} pp)' if margin is not None else ''))

        # ── pass 2: everything that is reported rather than gated ──
        # cand['gate'], which the verdict rests on and nothing else here does,
        # was attached above. All of this is measured against the candidate's
        # OWN convention, which is the frame each of these numbers belongs to.
        for conv in conventions:
            f = fits[conv]
            pts, c, cands, optimum = f['pts'], f['c'], f['cands'], f['optimum']
            for cand in cands:
                dth, ddx, ddy = deltas(cand, optimum)
                cand['delta_theta_deg'] = dth
                cand['delta_dx_m'] = ddx
                cand['delta_dy_m'] = ddy
                cand['agrees_with_optimum'] = agrees(cand, optimum)
                cand['best_match'] = best_match(cand, f['refined'])
                # The plateau stays a fact about THIS convention's own
                # objective: it is the angular width of the optimum the
                # candidate is sitting in, not a comparison between readings,
                # and measuring it against another convention's score would
                # make it empty wherever that convention fits better.
                cand['plateau_deg'] = list(plateau_span(
                    pts, c, rects, cand,
                    optimum['score'] - CANDIDATE_SCORE_TOL))
            groups = merge_groups(cands)
            for cand in cands:
                g = next(g for g in groups if cand['label'] in g)
                cand['coincides_with'] = [lb for lb in g if lb != cand['label']]
            entry['conventions'][conv] = {
                'refined_peaks': f['refined'],
                'analytic_candidates': cands,
                'merged_groups': groups,
                'search_bounds': f['bounds'],
            }

        entry.update(gate_info)

        # The best free fit across conventions IS the reference, so the PNG is
        # rendered at it rather than from a second accumulator.
        conv, fit = ref_conv, fits[ref_conv]['optimum']
        png = out_dir / f'world_fit_{RUN}_robot{n}_{stamp}.png'
        render(m, conv, fit, rects, png)
        png_paths[n] = png
        entry['best_free_fit'] = {'convention': conv, **fit}
        entry['png'] = png.name
        results[n] = entry
        print(f'  wrote {rel(png)}\n')

    verdict = report(results, robots, conventions)

    out = {
        'generated_utc': iso,
        'run': RUN,
        'spawn_rev': args.spawn_rev,
        'scorer': {
            'source': 'experiments/analysis/bag_overlap.py',
            'function': 'dist_to_nearest_wall',
            'on_wall_tol_m': ON_WALL_TOL,
            'note': 'imported unchanged; exact rectangle distance, no cKDTree',
        },
        'spawn_poses': {f'robot_{n}': {'x': spawn[n][0], 'y': spawn[n][1], 'yaw_rad': 0.0}
                        for n in range(NUM_ROBOTS)},
        'spawn_source': (f'bag_overlap.resolve_spawn_poses({args.spawn_rev!r}) '
                         f'-- DOT_POSES @ {args.spawn_rev}, yaw not applied'
                         if room is None else room.source()),
        'spawn_rev_corroborated': spawn_checked,
        'spawn_rev_corroborated_against': args.bag,
        'coarse': {'cell_m': COARSE_CELL, 'theta_step_deg': THETA_STEP,
                   'theta_range_deg': [-180.0, 180.0], 'n_peaks': N_PEAKS,
                   'nms_radius_m': NMS_RADIUS},
        'refinement': {'theta_halfwidth_deg': REFINE_THETA,
                       'theta_step_deg': REFINE_THETA_STEP,
                       'xy_halfwidth_m': REFINE_XY, 'xy_step_m': REFINE_XY_STEP},
        'agreement_thresholds': {'theta_deg': AGREE_THETA_DEG, 'xy_m': AGREE_XY_M,
                                 'xy_note': 'above the 0.1 m coarse lattice, which '
                                            'made sub-cell agreement unreachable',
                                 'note': 'REPORTED ONLY since the candidate gate '
                                         'moved to the score; see verdict.gate',
                                 'well_fit_floor': WELL_FIT_FLOOR},
        'candidate_gate': {'score_tol': CANDIDATE_SCORE_TOL,
                           'well_fit_floor': WELL_FIT_FLOOR,
                           'reference': 'the best free fit across the '
                                        'conventions fitted, per map',
                           'seeded_peaks': 'analytic placements are added to '
                                           'the peak list before NMS'},
        'provenance': {'cell_centre': cell_centre_provenance()},
        'self_check': check,
        'verdict': verdict,
        'robots': {f'robot_{n}': results[n] for n in robots},
    }
    if room is not None:
        out = with_room(out, room)
    json_path = out_dir / f'world_fit_{RUN}_{stamp}.json'
    json_path.write_text(json.dumps(out, indent=2, sort_keys=False))
    print(f'wrote {rel(json_path)}')
    for n in robots:
        print(f'wrote {rel(png_paths[n])}')


def room_record(room) -> dict:
    """The JSON's room block: both files of the pair, by path and sha256."""
    return {'world': rel(room.world.resolve()),
            'world_sha256': room.world_sha256,
            'truth': rel(room.truth.resolve()),
            'truth_sha256': room.truth_sha256}


def with_room(out: dict, room) -> dict:
    """`out` with the room block placed after spawn_source. Only in a room:
    without --world-path the JSON keeps today's keys, no more."""
    items = list(out.items())
    at = [key for key, _ in items].index('spawn_source') + 1
    return dict(items[:at] + [('room', room_record(room))] + items[at:])


def report(results, robots, conventions) -> dict:
    """The summary table, and the verdict that is the point of the script."""
    print('=' * 100)
    print('free fit (exact, refined) -- best of five peaks per robot per convention')
    print(f'{"":>9}{"conv":>6}{"on-wall":>9}{"theta":>9}{"dx":>8}{"dy":>8}   '
          f'{"peaks 2..5 (on-wall %)":<28}')
    for n in robots:
        for conv in conventions:
            pk = results[n]['conventions'][conv]['refined_peaks']
            rest = ' '.join(f'{100 * p["score"]:.1f}' for p in pk[1:])
            print(f'  robot_{n}{conv:>6}{100 * pk[0]["score"]:8.1f}%{pk[0]["theta"]:9.2f}'
                  f'{pk[0]["dx"]:8.3f}{pk[0]["dy"]:8.3f}   {rest:<28}')

    print()
    print('=' * 100)
    print('analytic candidates vs the best free fit across conventions')
    print('  GATED on the candidate\'s own on-wall score: within '
          f'{100 * CANDIDATE_SCORE_TOL:.0f} pp of the best free')
    print('  fit ACROSS CONVENTIONS -- not the candidate\'s own convention -- '
          'AND at or above')
    print(f'  the {100 * WELL_FIT_FLOOR:.0f}% floor. A mirrored reading judged only '
          'against other mirrored')
    print('  placements passes on being the best of them, however far behind the')
    print('  upright reading of the same map it is.')
    print('  Everything else here is reported, never gated: the gap to the')
    print('  candidate\'s OWN convention (the "own" column, which is what the gate')
    print('  used to read), dtheta/ddx/ddy against that own optimum, the peak the')
    print('  candidate lands on (seeded placements included, so its own local')
    print('  optimum is in the list), and the angular plateau it sits on.')
    print(f'{"":>9}{"conv":>6}{"direction":>21}{"on-wall":>9}{"gap":>7}{"own":>7}'
          f'{"dtheta":>9}{"ddx":>8}{"ddy":>8} |'
          f'{"pk":>4}{"dtheta":>9}{"ddx":>8}{"ddy":>8}{"plateau":>16}  pass')

    def refined_by_conv(n):
        return {c: results[n]['conventions'][c]['refined_peaks']
                for c in conventions}

    def best_free(n):
        # The same helper the gate reads, so the floor here and the reference
        # there cannot drift apart again.
        return best_free_convention(refined_by_conv(n))[1]

    def reference_convention(n):
        return best_free_convention(refined_by_conv(n))[0]

    def margin_pp(n):
        return convention_margin_pp(refined_by_conv(n))

    def best_free_line(n):
        margin = margin_pp(n)
        extra = '' if margin is None else f'   A-B margin {margin:+.1f} pp'
        return (f'     robot_{n} at {100 * best_free(n):.1f}% '
                f'(convention {reference_convention(n)}){extra}')

    gating = [n for n in robots if best_free(n) >= WELL_FIT_FLOOR]
    diagnostic = [n for n in robots if n not in gating]

    def rows(subset):
        for n in subset:
            for conv in conventions:
                for cand in results[n]['conventions'][conv]['analytic_candidates']:
                    label = cand['label'].replace('world_T_odom o ', '')
                    bm = cand['best_match']
                    g = cand['gate']
                    lo, hi = cand['plateau_deg']
                    own = g.get('own_convention_gap')
                    print(f'  robot_{n}{conv:>6}{label:>21}{100 * cand["score"]:8.1f}%'
                          f'{100 * g["score_gap"]:+7.1f}'
                          f'{"-" if own is None else f"{100 * own:+.1f}":>7}'
                          f'{cand["delta_theta_deg"]:9.2f}{cand["delta_dx_m"]:8.3f}'
                          f'{cand["delta_dy_m"]:8.3f} |{bm["peak_rank"]:>4}'
                          f'{bm["delta_theta_deg"]:9.2f}{bm["delta_dx_m"]:8.3f}'
                          f'{bm["delta_dy_m"]:8.3f}{f"{lo:+.1f}..{hi:+.1f}":>16}  '
                          f'{"YES" if g["pass"] else "no"}')
            print()

    print(f'\n-- gating the verdict: free fit >= {100 * WELL_FIT_FLOOR:.0f}% --')
    for n in gating:
        print(best_free_line(n))
    rows(gating)

    if diagnostic:
        print(f'-- diagnostic only: free fit < {100 * WELL_FIT_FLOOR:.0f}%, so the free fit '
              'is largely fitting the map\'s own')
        print('   noise and is not a reference the analytic candidates must reproduce --')
        for n in diagnostic:
            print(best_free_line(n))
        rows(diagnostic)

    def candidate(n, conv, label):
        return next(c for c in results[n]['conventions'][conv]['analytic_candidates']
                    if c['label'] == label)

    # ── coincident candidates, merged before the verdict is formed ──
    merges = [(n, conv, g)
              for n in robots for conv in conventions
              for g in results[n]['conventions'][conv]['merged_groups']
              if len(g) > 1]
    if merges:
        print(f'-- coincident candidates merged (within {MERGE_XY_M} m and '
              f'{MERGE_THETA_DEG} deg) --')
        print('   The two directions are different compositions but not different')
        print('   placements here: map_T_odom is its own inverse, so composing with')
        print('   either lands on the same spot. That is one placement reached two')
        print('   ways, not two placements the wall overlap cannot separate, so it')
        print('   is counted once below.')
        for n, conv, g in merges:
            first = candidate(n, conv, g[0])
            joined = ' = '.join(lb.replace('world_T_odom o ', '') for lb in g)
            print(f'     robot_{n} convention {conv}: {joined}')
            print(f'       at theta={first["theta"]:+.2f} dx={first["dx"]:+.3f} '
                  f'dy={first["dy"]:+.3f}')
        print()

    # ── the verdict, on the gating maps only ──
    labels = ['world_T_odom o map_T_odom', 'world_T_odom o inverse(map_T_odom)']
    winners: list[tuple[str, list[str]]] = []
    for conv in conventions:
        agreed = []
        for label in labels:
            hits = [any(c['label'] == label and c['gate']['pass']
                        for c in results[n]['conventions'][conv]['analytic_candidates'])
                    for n in gating]
            if hits and all(hits):
                agreed.append(label)
        # Two directions collapse into one winner only when they coincide for
        # EVERY gating robot. Coinciding for one and not another is a real
        # ambiguity across maps and is left standing.
        for label in agreed:
            for w_conv, labs in winners:
                if w_conv == conv and all(
                        placements_coincide(candidate(n, conv, labs[0]),
                                            candidate(n, conv, label))
                        for n in gating):
                    labs.append(label)
                    break
            else:
                winners.append((conv, [label]))

    gate_names = ', '.join(f'robot_{n}' for n in gating)
    tol = (f'{100 * CANDIDATE_SCORE_TOL:.0f} pp of the best free fit across '
           f'conventions, at or above {100 * WELL_FIT_FLOOR:.0f}%')
    print('=' * 100)
    if not gating:
        print(f'NO VERDICT: no map clears the {100 * WELL_FIT_FLOOR:.0f}% free-fit floor, so')
        print('  there is nothing to test a candidate against.')
    elif len(winners) == 1:
        conv, labs = winners[0]
        print(f'RESOLVED: convention {conv}, {labs[0]}')
        for lb in labs[1:]:
            print(f'  = {lb}')
        if len(labs) > 1:
            print('  MERGED: map_T_odom coincides with its own inverse here, so these')
            print('  are one placement, not two answers. This run does not')
            print('  discriminate the direction, and does not need to.')
        print(f'  scores within {tol} for the well-fitting')
        print(f'  maps ({gate_names}).')
    elif not winners:
        print('UNRESOLVED: no analytic candidate scores within')
        print(f'  {tol}, even restricted to the well-fitting maps')
        print(f'  ({gate_names}). The closest candidates are NOT reported as an answer --')
        print('  the composition is wrong in some way this script does not cover (a')
        print('  further frame in the chain, or a non-rigid discrepancy).')
        print('  Read the PNGs before theorising.')
    else:
        print(f'AMBIGUOUS: {len(winners)} candidates agree for {gate_names}:')
        for conv, labs in winners:
            print(f'  convention {conv}, {" = ".join(labs)}')
        print('  The world geometry is symmetric enough that these are not')
        print('  distinguishable by wall overlap alone.')
        if any(len(labs) > 1 for _, labs in winners):
            print('  Coincident candidates were already merged above, so these are')
            print('  distinct placements rather than one counted twice.')
    print('=' * 100)
    print()

    return {
        'gate': {
            'rule': 'candidate on-wall score within score_tol of the best '
                    'free fit ACROSS THE CONVENTIONS FITTED, and at or above '
                    'well_fit_floor',
            'reference': 'the best free optimum over conventions_considered, '
                         'not the candidate\'s own convention: a mirrored '
                         'reading judged only against other mirrored '
                         'placements passes on being the best of them',
            'score_tol': CANDIDATE_SCORE_TOL,
            'well_fit_floor': WELL_FIT_FLOOR,
            'reported_not_gated': ['delta_theta_deg', 'delta_dx_m',
                                   'delta_dy_m', 'best_match', 'plateau_deg',
                                   'agrees_with_optimum',
                                   'gate.own_convention_score',
                                   'gate.own_convention_gap',
                                   'convention_margin_pp'],
        },
        'resolved': len(winners) == 1,
        # False whenever the single winner is a merged pair: the placement is
        # settled, which direction produced it is not, and this run had no way
        # to tell because both produced it.
        'direction_discriminated': bool(len(winners) == 1
                                        and len(winners[0][1]) == 1),
        'winners': [{'convention': c, 'direction': labs[0], 'directions': labs}
                    for c, labs in winners],
        'merged_candidates': [{'robot': f'robot_{n}', 'convention': conv,
                               'directions': g} for n, conv, g in merges],
        'merge_tolerance': {'xy_m': MERGE_XY_M, 'theta_deg': MERGE_THETA_DEG},
        'gating_robots': [f'robot_{n}' for n in gating],
        'diagnostic_robots': [f'robot_{n}' for n in diagnostic],
        'well_fit_floor': WELL_FIT_FLOOR,
        'best_free_fit': {f'robot_{n}': best_free(n) for n in robots},
        'reference_convention': {f'robot_{n}': reference_convention(n)
                                 for n in robots},
        # Reported only. None whenever a single convention was fitted, which is
        # also the case in which this script cannot say anything about the
        # other reading of the map.
        'convention_margin_pp': {f'robot_{n}': margin_pp(n) for n in robots},
        'robots_considered': [f'robot_{n}' for n in robots],
        'conventions_considered': conventions,
    }


if __name__ == '__main__':
    main()
