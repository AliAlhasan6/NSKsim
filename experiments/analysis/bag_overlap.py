#!/usr/bin/env python3
"""Pairwise spatial overlap between the five robots' observed regions in
``experiments/bags/phaseB_run1``.

Question this answers (B1.7): can this bag produce five *usefully divergent*
maps for offline SLAM? If all five robots swept substantially the same region,
five separate SLAM instances yield five near-identical maps and there is
nothing for the reconciliation experiment to reconcile.

Read-only. No ROS runtime, no node, no spin -- just rosbag2_py.SequentialReader
plus rclpy.serialization. Requires ``source /opt/ros/jazzy/setup.bash``.

Writes exactly one file: experiments/logs/bag_overlap_phaseB_run1.csv.

    source /opt/ros/jazzy/setup.bash
    python3 experiments/analysis/bag_overlap.py

The ROS imports are function-scoped inside read_bag() rather than module-scoped
so that the parts of this file which need no bag -- resolve_spawn_poses(),
world_walls(), dist_to_nearest_wall() -- can be imported from a plain venv with
no ROS on the path. They are the definition of "on a known wall" for this
project, and a caller that reimplemented them would produce numbers that could
not be compared against the ones this script reports.

load_room() and the rest of step 6b read a generated room's world and truth
pair for the tools that take --world-path (SPEC_b3_step2 v1.1, amendment 1).
They need no ROS either.
"""

from __future__ import annotations

import argparse
import ast
import csv
import hashlib
import json
import math
import re
import subprocess
import sys
from pathlib import Path
from typing import NamedTuple, NoReturn

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
BAG_DIR = REPO_ROOT / 'experiments' / 'bags' / 'phaseB_run1'
OUT_CSV = REPO_ROOT / 'experiments' / 'logs' / 'bag_overlap_phaseB_run1.csv'
WORLD_SDF = REPO_ROOT / 'ros2_ws' / 'src' / 'nsk_swarm' / 'worlds' / 'knowledge_world.sdf'

LAUNCH_REL = 'ros2_ws/src/nsk_swarm/launch/swarm_sim.launch.py'

# The launch revision in effect when this bag was recorded (2026-07-22 01:20).
#
# DO NOT repoint this at HEAD. HEAD's DOT_POSES is a 0.9 m pentagon introduced
# 2026-07-25 by e864ae7 ("cluster spawn poses so all robot pairs start within
# comm_range"), three days AFTER this bag was recorded. Using it silently
# produces a wrong overlap report: transformed under HEAD's table only 4.4% of
# scan points land on a known wall (median 1.52 m off), versus 44.1% (median
# 0.20 m) under the ring below. The validate_against_world() gate at the bottom
# of this script exists to catch exactly that mistake.
BAG_ERA_REV = 'fc050c4'

NUM_ROBOTS = 5
CELL = 0.1            # m, raster resolution
MAX_RANGE = 3.5       # m, matches the bag's LaserScan.range_max
ON_WALL_TOL = 0.15    # m, "this point landed on a known wall"
ON_WALL_FLOOR = 0.15  # aggregate on-wall fraction below which we abort


def die(msg: str) -> None:
    """Fail loudly: no partial output, non-zero exit."""
    print(f'\nFATAL: {msg}\n', file=sys.stderr)
    sys.exit(1)


# ─────────────────────────── step 1: spawn poses ────────────────────────────

def resolve_spawn_poses(rev: str = BAG_ERA_REV) -> list[tuple[float, float]]:
    """Parse DOT_POSES out of the launch file *as it was at ``rev``*.

    Returns five (x, y) world offsets. Yaw is deliberately not returned -- and
    never applied: if the launch file at ``rev`` passes a yaw ('-Y') to the
    ros_gz_sim spawn, this dies rather than pretend the yaw-0 assumption holds.
    """
    target = f'{rev}:{LAUNCH_REL}'
    searched = [
        f'git show {target}   (from {REPO_ROOT})',
        f'{REPO_ROOT / LAUNCH_REL}   (HEAD -- WRONG for a run recorded at {rev})',
    ]

    try:
        src = subprocess.run(
            ['git', 'show', target],
            cwd=REPO_ROOT, capture_output=True, text=True, check=True,
        ).stdout
    except FileNotFoundError:
        die('git is not on PATH, so the bag-era launch file cannot be read.\n'
            'Searched:\n  ' + '\n  '.join(searched))
    except subprocess.CalledProcessError as exc:
        die(f'could not read {target!r} from git.\n'
            f'git said: {exc.stderr.strip()}\n'
            'Searched:\n  ' + '\n  '.join(searched))

    match = re.search(r'^DOT_POSES\s*=\s*(\[.*?\])', src, re.M | re.S)
    if not match:
        die(f'no DOT_POSES assignment found in {target!r}.\n'
            'Searched:\n  ' + '\n  '.join(searched))

    try:
        table = ast.literal_eval(match.group(1))
    except (ValueError, SyntaxError) as exc:
        die(f'DOT_POSES in {target!r} is not a literal: {exc}\n'
            'Searched:\n  ' + '\n  '.join(searched))

    if len(table) < NUM_ROBOTS:
        die(f'DOT_POSES in {target!r} has {len(table)} entries, need {NUM_ROBOTS}.\n'
            'Searched:\n  ' + '\n  '.join(searched))

    # The third column is dropped on purpose, and that this is safe is checked
    # per rev rather than assumed: the spawn action must pass ros_gz_sim
    # `create` only `-x -y -z` (no '-Y'), so Gazebo spawns every robot at yaw 0
    # and each odom frame is axis-aligned with the world. Confirmed empirically
    # at BAG_ERA_REV: applying the table's yaw collapses the wall fit
    # (robot_1 45.1% -> 0.3%, robot_4 81.4% -> 1.2%). Spawn composition is
    # therefore a pure translation.
    spawn_args = re.search(
        r"executable=['\"]create['\"].*?arguments=\[(.*?)\]", src, re.S)
    if not spawn_args:
        die(f'could not locate the ros_gz_sim create spawn arguments in '
            f'{target!r}, so the yaw-0 spawn assumption cannot be verified.\n'
            'Searched:\n  ' + '\n  '.join(searched))
    if re.search(r"['\"]-Y['\"]", spawn_args.group(1)):
        die(f"the launch file at {rev!r} passes a yaw ('-Y') to the ros_gz_sim "
            'spawn, so the yaw-0 assumption does not hold for that run. A spawn '
            'yaw is never applied here; every composition built on these poses '
            'would be wrong.')

    return [(float(x), float(y)) for x, y, _yaw in table[:NUM_ROBOTS]]


# ───────────────── step 1b: corroborate the revision against a bag ──────────
#
# resolve_spawn_poses() will happily return a table from the wrong era. The
# default BAG_ERA_REV is a 3.8 m ring; everything recorded after e864ae7
# (2026-07-25) is a 0.9 m pentagon, and the two put robot_0 3.15 m apart. A
# parked robot's ground-truth pose IS its spawn pose, so any robot that never
# moved pins the revision exactly.

STATIC_EPS_M = 0.01   # total displacement below which a robot counts as parked
SPAWN_TOL_M = 0.05
SPAWN_TOL_DEG = 0.5


def read_first_truth_poses(bag, room=None) -> tuple[dict, dict]:
    """First ground-truth pose and furthest excursion per robot.

    Returns (first_pose, max_disp): first_pose[n] -> (x, y, yaw), and
    max_disp[n] -> the largest distance from that first pose over the bag.
    Robots without a /model/robot_N/pose topic are simply absent.

    `room`, as load_room() returns it, is the generated room whose truth-file
    spawns the bag will be held to: a bag with no pose topic then names those,
    not a spawn revision. Without one, every message is as before.

    Like read_bag(), this is a ROS-touching function, so its imports live in
    it: see the module docstring.
    """
    import rosbag2_py
    from geometry_msgs.msg import PoseStamped
    from rclpy.serialization import deserialize_message

    bag = Path(bag)
    if not bag.is_dir():
        die(f'bag not found: {bag}')

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
        rosbag2_py.ConverterOptions('', ''),
    )
    available = {t.name for t in reader.get_all_topics_and_types()}
    wanted = [f'/model/robot_{n}/pose' for n in range(NUM_ROBOTS)
              if f'/model/robot_{n}/pose' in available]
    if not wanted:
        what = ('spawn revision' if room is None
                else f'spawns in {room.source()}')
        die(f'bag {bag.name} carries no /model/robot_N/pose topic, so the '
            f'{what} cannot be corroborated against it. Bags recorded '
            f'before 662abe2 (2026-09-10) have no ground truth.')
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))

    first_pose: dict[int, tuple[float, float, float]] = {}
    max_disp: dict[int, float] = {}
    while reader.has_next():
        topic, data, _recv = reader.read_next()
        n = int(re.fullmatch(r'/model/robot_(\d)/pose', topic).group(1))
        msg = deserialize_message(data, PoseStamped)
        p, q = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if n not in first_pose:
            first_pose[n] = (p.x, p.y, yaw)
            max_disp[n] = 0.0
        d = math.hypot(p.x - first_pose[n][0], p.y - first_pose[n][1])
        if d > max_disp[n]:
            max_disp[n] = d
    return first_pose, max_disp


def check_spawn_against_truth(first_pose, max_disp, spawn,
                              rev, room=None) -> tuple[bool, list[str], int]:
    """Do the parked robots sit on this DOT_POSES table?

    Pure: no I/O, no bag, so both the fitter and the truth-pose rewriter can
    share one implementation. Returns (ok, report_lines, n_parked); ok is
    False only on a genuine mismatch, so a bag where nothing is parked returns
    (True, ..., 0) and leaves the "inconclusive" policy to the caller.

    `room` is the generated room whose truth file gave `spawn`, as load_room()
    returns it. With one, each parked robot's line labels its spawn
    "truth-file spawn" where it reads "DOT_POSES", with the same numbers, and
    both summaries name the room's truth file, never `rev`: a mismatch is a
    bag from another room, not a spawn table from the wrong era. Without one,
    every line is as before.
    """
    label = 'DOT_POSES' if room is None else 'truth-file spawn'
    lines, parked, bad = [], 0, 0
    for n in sorted(first_pose):
        x, y, yaw = first_pose[n]
        disp = max_disp[n]
        if disp >= STATIC_EPS_M:
            lines.append(f'  robot_{n}: moved {disp:7.3f} m -- not a witness')
            continue
        parked += 1
        dx = math.hypot(x - spawn[n][0], y - spawn[n][1])
        dyaw = abs(math.degrees((yaw + math.pi) % (2 * math.pi) - math.pi))
        ok = dx <= SPAWN_TOL_M and dyaw <= SPAWN_TOL_DEG
        bad += not ok
        lines.append(
            f'  robot_{n}: parked ({disp:.4f} m), truth ({x:+.3f}, {y:+.3f}) vs '
            f'{label} ({spawn[n][0]:+.3f}, {spawn[n][1]:+.3f}) -- '
            f'{dx * 1000:.1f} mm, {dyaw:.3f} deg  {"ok" if ok else "MISMATCH"}')
    if bad and room is None:
        lines.append(f'  {bad} parked robot(s) do not match DOT_POSES @ {rev}: '
                     f'the spawn table is from the wrong era for this bag.')
    elif bad:
        lines.append(f'  {bad} parked robot(s) do not match the spawns in '
                     f'{room.source()}: this bag was not recorded in that room.')
    elif parked:
        lines.append(f'  ok -- {parked} parked robot(s) corroborate '
                     f'{rev if room is None else room.source()}')
    return bad == 0, lines, parked


# ────────────────────────────── step 2: read ────────────────────────────────

def read_bag():
    """One pass over the bag. Returns (odom, scans, lidar_dxdy).

    odom[n]  -> (N, 4) float array of (t, x, y, yaw), time-sorted
    scans[n] -> list of (t, angle_min, angle_increment, range_min, ranges)
    lidar_dxdy[n] -> (dx, dy) of base_scan in base_link

    This is the only function here that touches ROS, so its imports live in it:
    see the module docstring.
    """
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage

    if not BAG_DIR.is_dir():
        die(f'bag not found: {BAG_DIR}')

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(BAG_DIR), storage_id='mcap'),
        rosbag2_py.ConverterOptions('', ''),
    )

    available = {t.name for t in reader.get_all_topics_and_types()}
    wanted = (
        [f'/robot_{n}/odom' for n in range(NUM_ROBOTS)]
        + [f'/robot_{n}/scan' for n in range(NUM_ROBOTS)]
        + ['/tf_static']
    )
    missing = [t for t in wanted if t not in available]
    if missing:
        die(f'bag {BAG_DIR.name} is missing required topics: {missing}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))

    odom_rows: list[list] = [[] for _ in range(NUM_ROBOTS)]
    scans: list[list] = [[] for _ in range(NUM_ROBOTS)]
    lidar_dxdy: dict[int, tuple[float, float]] = {}

    while reader.has_next():
        topic, data, _recv = reader.read_next()

        if topic == '/tf_static':
            for tr in deserialize_message(data, TFMessage).transforms:
                m = re.fullmatch(r'robot_(\d)/base_link', tr.header.frame_id)
                if m and tr.child_frame_id == f'robot_{m.group(1)}/base_scan':
                    lidar_dxdy[int(m.group(1))] = (
                        tr.transform.translation.x, tr.transform.translation.y)
            continue

        n = int(topic[len('/robot_')])

        if topic.endswith('/odom'):
            msg = deserialize_message(data, Odometry)
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            # Planar sim: roll/pitch are zero, so yaw reduces to this.
            yaw = math.atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            odom_rows[n].append((stamp, p.x, p.y, yaw))
        else:
            msg = deserialize_message(data, LaserScan)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            scans[n].append((stamp, msg.angle_min, msg.angle_increment,
                             msg.range_min, np.asarray(msg.ranges, dtype=float)))

    for n in range(NUM_ROBOTS):
        if not odom_rows[n]:
            die(f'/robot_{n}/odom carried no messages')
        if not scans[n]:
            die(f'/robot_{n}/scan carried no messages')

    absent = [n for n in range(NUM_ROBOTS) if n not in lidar_dxdy]
    if absent:
        die('/tf_static has no robot_N/base_link -> robot_N/base_scan transform '
            f'for robot(s) {absent}. Refusing to assume a zero lidar offset -- '
            'the true offset is a recorded fact of this bag, not a guess.')

    odom = [np.array(sorted(rows), dtype=float) for rows in odom_rows]
    return odom, scans, lidar_dxdy


# ──────────────────────────── step 3: transform ─────────────────────────────

def scan_rays_world(odom, scans, spawn, lidar):
    """Transform every in-range return to world coords, keeping its direction.

    Composition is spawn_offset o odom_pose o lidar_offset o scan_point, with
    the spawn step a pure translation (spawn yaw is 0, see resolve_spawn_poses).

    The lidar is NOT coincident with base_link: this bag's /tf_static puts
    base_scan at x = -0.032 m, y = 0.0 m in base_link. Both components are read
    from the bag and applied. The z component (0.172 m) is dropped -- this is a
    planar analysis and the scan plane projects straight down onto it.

    Returns (points, bearings, clamped). bearings[n] is aligned row-for-row
    with points[n] and holds the world-frame direction each ray travelled, in
    radians. That is exactly odom_yaw + scan_angle: spawn is a pure translation
    so odom yaw is world yaw, and the lidar offset moves the ray's origin
    without rotating it. Consumed by bag_viewpoint_diversity.py.
    """
    points, bearings, clamped = [], [], []

    for n in range(NUM_ROBOTS):
        a = odom[n]
        t_odom, x_odom, y_odom = a[:, 0], a[:, 1], a[:, 2]
        # Unwrap before interpolating so the track does not tear at +/-pi.
        yaw_odom = np.unwrap(a[:, 3])
        sx, sy = spawn[n]
        dx, dy = lidar[n]

        n_clamped = 0
        chunks, dirs = [], []
        for stamp, angle_min, angle_inc, range_min, ranges in scans[n]:
            # np.interp clamps to the endpoints rather than extrapolating. A
            # handful of scans sit ~10 ms outside the odom span; clamping is
            # right there, but count them so the report can show it is small.
            if stamp < t_odom[0] or stamp > t_odom[-1]:
                n_clamped += 1
            px = np.interp(stamp, t_odom, x_odom)
            py = np.interp(stamp, t_odom, y_odom)
            th = np.interp(stamp, t_odom, yaw_odom)

            keep = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= MAX_RANGE)
            if not keep.any():
                continue
            idx = np.nonzero(keep)[0]
            ang = angle_min + angle_inc * idx
            rng = ranges[idx]

            # scan frame -> base_link
            lx = rng * np.cos(ang) + dx
            ly = rng * np.sin(ang) + dy
            # base_link -> odom frame
            c, s = math.cos(th), math.sin(th)
            bx = px + lx * c - ly * s
            by = py + lx * s + ly * c
            # odom frame -> world (pure translation by the spawn pose)
            chunks.append(np.column_stack([sx + bx, sy + by]))
            dirs.append(th + ang)

        points.append(np.vstack(chunks))
        bearings.append(np.concatenate(dirs))
        clamped.append(n_clamped)

    return points, bearings, clamped


def scan_points_world(odom, scans, spawn, lidar):
    """scan_rays_world without the bearings, for callers that only want points."""
    points, _bearings, clamped = scan_rays_world(odom, scans, spawn, lidar)
    return points, clamped


def path_world(odom, spawn):
    """Robot positions in world coords, one row per odom sample."""
    return [np.column_stack([odom[n][:, 1] + spawn[n][0],
                             odom[n][:, 2] + spawn[n][1]])
            for n in range(NUM_ROBOTS)]


# ──────────────────────────── step 4: rasterize ─────────────────────────────

def make_grid(points, paths):
    """One shared grid for all five robots, so cell indices are comparable.

    Spans the union of the observed points and every path disc, plus a margin.
    """
    xs = np.concatenate([p[:, 0] for p in points] + [q[:, 0] for q in paths])
    ys = np.concatenate([p[:, 1] for p in points] + [q[:, 1] for q in paths])
    x0 = math.floor((xs.min() - MAX_RANGE - CELL) / CELL) * CELL
    y0 = math.floor((ys.min() - MAX_RANGE - CELL) / CELL) * CELL
    nx = int(math.ceil((xs.max() + MAX_RANGE + CELL - x0) / CELL)) + 1
    ny = int(math.ceil((ys.max() + MAX_RANGE + CELL - y0) / CELL)) + 1
    return (x0, y0), (ny, nx)


def _cells(pts, origin, shape):
    ix = np.floor((pts[:, 0] - origin[0]) / CELL).astype(np.int64)
    iy = np.floor((pts[:, 1] - origin[1]) / CELL).astype(np.int64)
    ok = (ix >= 0) & (ix < shape[1]) & (iy >= 0) & (iy < shape[0])
    return ix[ok], iy[ok]


def rasterize_observed(pts, origin, shape):
    grid = np.zeros(shape, dtype=bool)
    ix, iy = _cells(pts, origin, shape)
    grid[iy, ix] = True
    return grid


def rasterize_disc(path, origin, shape):
    """The cruder baseline: a MAX_RANGE disc swept along the path.

    Ignores occlusion entirely -- every cell within 3.5 m of anywhere the robot
    stood counts as "covered", whether or not a wall was in the way.
    """
    ix, iy = _cells(path, origin, shape)
    centres = np.unique(np.column_stack([ix, iy]), axis=0)

    r = int(math.ceil(MAX_RANGE / CELL))
    ody, odx = np.mgrid[-r:r + 1, -r:r + 1]
    mask = (odx * odx + ody * ody) <= r * r
    odx, ody = odx[mask], ody[mask]

    grid = np.zeros(shape, dtype=bool)
    for cx, cy in centres:
        gx, gy = cx + odx, cy + ody
        ok = (gx >= 0) & (gx < shape[1]) & (gy >= 0) & (gy < shape[0])
        grid[gy[ok], gx[ok]] = True
    return grid


# ───────────────────────────── step 5: metrics ──────────────────────────────

def jaccard_matrix(grids):
    m = np.zeros((NUM_ROBOTS, NUM_ROBOTS))
    for i in range(NUM_ROBOTS):
        for j in range(NUM_ROBOTS):
            union = np.count_nonzero(grids[i] | grids[j])
            m[i, j] = np.count_nonzero(grids[i] & grids[j]) / union if union else 0.0
    return m


def asymmetric_matrix(grids):
    """m[i, j] = fraction of i's cells that j also covered."""
    m = np.zeros((NUM_ROBOTS, NUM_ROBOTS))
    for i in range(NUM_ROBOTS):
        own = np.count_nonzero(grids[i])
        for j in range(NUM_ROBOTS):
            m[i, j] = np.count_nonzero(grids[i] & grids[j]) / own if own else 0.0
    return m


def path_lengths(odom):
    return [float(np.hypot(np.diff(a[:, 1]), np.diff(a[:, 2])).sum()) for a in odom]


# ──────────────────────── step 6: validation gate ───────────────────────────

def world_walls_named(sdf: Path | None = None):
    """(model name, (x0, x1, y0, y1)) for every box model in the world.

    The parse world_walls() is built on, kept separate only because some
    callers need to tell the four outer boundary walls (wall_north, wall_south,
    wall_east, wall_west) from the four interior maze walls, and a bare
    rectangle cannot say which it is. One parser, so a caller that selects a
    subset and a caller that takes all of them cannot disagree about the
    geometry.

    The ground plane uses <plane> rather than <box> and carries no <pose>, so
    requiring both naturally excludes it.

    `sdf` names another world file: a generated room's, which load_room()
    checks against its truth file. A problem with it is refused at exit 2.
    None, the default and every other caller's, reads WORLD_SDF as before.
    """
    path = WORLD_SDF if sdf is None else Path(sdf)
    fail = die if sdf is None else refuse
    if not path.is_file():
        fail(f'world SDF not found, cannot validate spawn poses: {path}')

    text = path.read_text()
    walls = []
    for model in re.finditer(r'<model name="([^"]+)">(.*?)</model>', text, re.S):
        body = model.group(2)
        pose = re.search(r'<pose>([^<]+)</pose>', body)
        size = re.search(r'<box>\s*<size>([^<]+)</size>\s*</box>', body)
        if not (pose and size):
            continue
        px, py = (float(v) for v in pose.group(1).split()[:2])
        sx, sy = (float(v) for v in size.group(1).split()[:2])
        walls.append((model.group(1),
                      (px - sx / 2, px + sx / 2, py - sy / 2, py + sy / 2)))

    if not walls:
        fail(f'parsed no box models from {path}; cannot validate spawn poses')
    return walls


def world_walls():
    """Axis-aligned (x0, x1, y0, y1) rectangles for every box model in the world."""
    return [rect for _name, rect in world_walls_named()]


def dist_to_nearest_wall(pts, rects):
    best = np.full(len(pts), np.inf)
    for x0, x1, y0, y1 in rects:
        dx = np.maximum(np.maximum(x0 - pts[:, 0], pts[:, 0] - x1), 0.0)
        dy = np.maximum(np.maximum(y0 - pts[:, 1], pts[:, 1] - y1), 0.0)
        np.minimum(best, np.hypot(dx, dy), out=best)
    return best


def validate_against_world(points):
    """Cross-check the resolved spawn poses against the known world geometry.

    If the poses are wrong the whole cloud sits in the wrong place and almost
    nothing lands on a wall. This is warn-and-report per robot, hard-fail only
    on the aggregate: a robot that spends the run in open space legitimately
    scores low, because most of its rays return inf and many of its finite
    returns are the other four robots, which are not in the SDF.
    """
    rects = world_walls()
    per_robot, hits, total = [], 0, 0
    for n in range(NUM_ROBOTS):
        d = dist_to_nearest_wall(points[n], rects)
        on = int(np.count_nonzero(d < ON_WALL_TOL))
        per_robot.append((on / len(d), float(np.median(d))))
        hits += on
        total += len(d)
    return per_robot, hits / total


# ───────────── step 6b: a generated room's world and truth pair ─────────────
#
# SPEC_b3_step2 v1.1, amendment 1, rulings 1.1-1.4 and 1.11. A tool given
# --world-path reads the room's walls and spawns from the truth file beside
# the world file, and refuses, at exit 2, a pair that does not hold together.
# Without --world-path nothing here runs, and every function above keeps
# today's behaviour: world_walls_named() reads WORLD_SDF and
# resolve_spawn_poses() the launch file at a git rev.

TRUTH_SUFFIX = '.truth.json'      # room_gen.write_room writes the pair (RG:800-801)
REFUSE_EXIT = 2                   # ruling 1.2
ROOM_TOL = 1e-9                   # m, and rad for a spawn yaw (S1 C2; S1 §4 item 10)
TRUTH_KEYS = ('walls', 'spawns', 'sdf_sha256')                  # ruling 1.3
B3_PREFIX = 'b3_'                 # every corpus run name (S2 §1.2, X5)
B3_LOGS = REPO_ROOT / 'experiments' / 'logs' / 'b3'             # where REC writes them


def refuse(msg: str) -> NoReturn:
    """Refuse an input at exit 2, before anything is opened (ruling 1.2).

    Its own code, apart from die()'s 1, so a refused input cannot be read as a
    failed check. The line starts "REFUSED:".
    """
    print(f'REFUSED: {msg}', file=sys.stderr)
    sys.exit(REFUSE_EXIT)


def _repo_rel(p: Path) -> str:
    try:
        return str(Path(p).resolve().relative_to(REPO_ROOT))
    except ValueError:
        return str(p)


def truth_path_for(world) -> Path:
    """The truth file beside a world file: <stem>.sdf -> <stem>.truth.json."""
    world = Path(world)
    if world.suffix != '.sdf':
        refuse(f'{world}: a world path names an .sdf file')
    return world.with_name(world.stem + TRUTH_SUFFIX)


class Room(NamedTuple):
    """A generated room's pair, as load_room() read and checked it."""
    world: Path
    world_sha256: str
    truth: Path
    truth_sha256: str
    walls: list[tuple[str, tuple[float, float, float, float]]]   # truth file's, file order
    spawns: list[tuple[float, float]]                              # truth file's, robot order
    data: dict                                                     # the whole truth file

    def rects(self) -> list[tuple[float, float, float, float]]:
        """The walls as world_walls() gives them: rectangles, no names."""
        return [rect for _name, rect in self.walls]

    def source(self) -> str:
        """What a record says the walls and spawns came from."""
        return (f'truth file {_repo_rel(self.truth)} '
                f'(sha256 {self.truth_sha256[:12]}…)')


def _is_number(v) -> bool:
    return (isinstance(v, (int, float)) and not isinstance(v, bool)
            and math.isfinite(v))


def _truth_walls(truth: Path, walls) -> list:
    """The truth file's walls as (name, (x0, x1, y0, y1)), or refuse (R3)."""
    if not isinstance(walls, list):
        refuse(f'{truth} is not a truth file: walls is not a list')
    out = []
    for i, w in enumerate(walls):
        fp = w.get('footprint') if isinstance(w, dict) else None
        if (not isinstance(w, dict) or not isinstance(w.get('name'), str)
                or not isinstance(fp, list) or len(fp) != 4
                or not all(_is_number(v) for v in fp)):
            refuse(f'{truth} is not a truth file: walls[{i}] is not a named '
                   'footprint of four numbers')
        out.append((w['name'], tuple(float(v) for v in fp)))
    return out


def _truth_spawns(truth: Path, spawns) -> list:
    """The truth file's spawns as (x, y, yaw), or refuse (R3)."""
    if not isinstance(spawns, list):
        refuse(f'{truth} is not a truth file: spawns is not a list')
    out = []
    for k, s in enumerate(spawns):
        if (not isinstance(s, list) or len(s) != 3
                or not all(_is_number(v) for v in s)):
            refuse(f'{truth} is not a truth file: spawns[{k}] is not '
                   '[x, y, yaw]')
        out.append(tuple(float(v) for v in s))
    return out


def load_room(world, require=()) -> Room:
    """Read a generated room's world and truth pair, or refuse at exit 2.

    Ruling 1.3's checks, in this order, before the caller opens anything:
      R1 the world path names an existing .sdf file;
      R2 its truth file, <stem>.truth.json beside it, exists;
      R3 the truth file is JSON with walls, spawns and sdf_sha256, plus any
         key in `require` (GW's gw_box_face_totals);
      R4 the world file's sha256 is the truth file's sdf_sha256;
      R5 five spawns, each yaw within ROOM_TOL of 0;
      R6 the truth walls are BO's parse of the world file: the same names in
         the same order, every footprint coordinate within ROOM_TOL.
    Walls and spawns come from the truth file (ruling 1.4); the world file is
    read only for R4 and R6.
    """
    world = Path(world)
    truth = truth_path_for(world)                                   # R1
    if not world.is_file():
        refuse(f'world file not found: {world}')                    # R1
    if not truth.is_file():
        refuse(f'{world} has no truth file beside it: {truth} not found '
               '(S1 §4 item 14)')                                   # R2

    raw = truth.read_bytes()                                        # R3
    try:
        data = json.loads(raw.decode('utf-8'))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        refuse(f'{truth} is not a truth file: {exc}')
    if not isinstance(data, dict):
        refuse(f'{truth} is not a truth file: not a JSON object')
    missing = [k for k in (*TRUTH_KEYS, *require) if k not in data]
    if missing:
        refuse(f'{truth} is not a truth file: missing keys {missing}')
    walls = _truth_walls(truth, data['walls'])
    spawns = _truth_spawns(truth, data['spawns'])

    world_sha = hashlib.sha256(world.read_bytes()).hexdigest()      # R4
    recorded = data['sdf_sha256']
    if recorded != world_sha:
        refuse(f'{truth} records sdf_sha256 {str(recorded)[:12]}…, but '
               f"{world} hashes {world_sha[:12]}…: not this world's truth "
               'file')

    if len(spawns) != NUM_ROBOTS:                                   # R5
        refuse(f'{truth}: {len(spawns)} spawns, need {NUM_ROBOTS}')
    for k, (_x, _y, yaw) in enumerate(spawns):
        if abs(yaw) > ROOM_TOL:
            refuse(f'{truth}: robot_{k} spawn yaw {yaw!r} rad is not 0 '
                   '(S1 §4 item 10)')

    parsed = world_walls_named(world)                               # R6
    names = [n for n, _ in walls]
    parsed_names = [n for n, _ in parsed]
    if names != parsed_names:
        refuse(f"{truth}: walls {names} differ from {world}'s "
               f'{parsed_names}')
    for (name, fp), (_name, rect) in zip(walls, parsed):
        d = max(abs(a - b) for a, b in zip(fp, rect))
        if d > ROOM_TOL:
            refuse(f"{truth}: {name} footprint differs from {world}'s by "
                   f'{d:.3g} m (> {ROOM_TOL:g})')

    return Room(world=world, world_sha256=world_sha, truth=truth,
                truth_sha256=hashlib.sha256(raw).hexdigest(), walls=walls,
                spawns=[(x, y) for x, y, _yaw in spawns], data=data)


def add_world_argument(ap: argparse.ArgumentParser) -> None:
    """--world-path, ruling 1.1's one option. Default None: the knowledge world."""
    ap.add_argument('--world-path', dest='world_path', metavar='SDF',
                    default=None,
                    help="a generated room's world file; its truth file, "
                         '<stem>.truth.json, must sit beside it. Without it '
                         'the knowledge world is used, as before '
                         '(SPEC_b3_step2 v1.1, amendment 1)')


def is_corpus_input(x) -> bool:
    """Ruling 1.11's test: a file, folder or stem whose name starts b3_, or a
    path under experiments/logs/b3/.

    Compared by path components, so b3test_ names and experiments/logs/b3test/
    are not corpus inputs. A relative path is tried from the working directory
    and from the repo root.
    """
    if x is None:
        return False
    p = Path(str(x))
    if any(part.startswith(B3_PREFIX) for part in p.parts):
        return True
    b3 = B3_LOGS.resolve()
    bases = [p] if p.is_absolute() else [Path.cwd() / p, REPO_ROOT / p]
    for base in bases:
        q = base.resolve()
        if q == b3 or b3 in q.parents:
            return True
    return False


def room_from_args(args, flags: dict, inputs=(), require=()) -> Room | None:
    """The room a command line names, or None for the knowledge world.

    `flags` maps each option that also sets spawns, e.g. {'--spawn-rev':
    args.spawn_rev}, to its parsed value, None when not given. `inputs` are
    the paths and stems the tool reads or writes.
      - No --world-path: None, but a corpus input refuses (ruling 1.11).
      - --world-path: any flag given refuses (ruling 1.3); else load_room().
    Nothing in `args` is changed.
    """
    world = getattr(args, 'world_path', None)
    if world is None:
        for x in inputs:
            if is_corpus_input(x):
                refuse(f'{x} is a corpus input and needs --world-path '
                       '(S2 v1.1 ruling 1.11)')
        return None
    given = [flag for flag, value in flags.items() if value is not None]
    if given:
        refuse(f"--world-path and {', '.join(given)} both given: in a "
               'generated room the spawns come from the truth file '
               '(S1:267-269)')
    return load_room(world, require)


def knowledge_world_only(tool: str, *inputs) -> None:
    """X10: a knowledge-world tool refuses any corpus input (ruling 1.9)."""
    for x in inputs:
        if is_corpus_input(x):
            refuse(f'{tool} is a knowledge-world tool and takes no corpus '
                   f'input (S2 §1.2, X10): {x}')


# ────────────────────────────── step 7: output ──────────────────────────────

def fmt_matrix(title, m, labels):
    out = [title, '        ' + ''.join(f'{l:>9}' for l in labels)]
    for i, l in enumerate(labels):
        out.append(f'{l:>8}' + ''.join(f'{m[i, j]:9.3f}' for j in range(len(labels))))
    return '\n'.join(out)


def write_csv(rows):
    OUT_CSV.parent.mkdir(parents=True, exist_ok=True)
    with OUT_CSV.open('w', newline='') as fh:
        csv.writer(fh).writerows(rows)


def main() -> None:
    labels = [f'robot_{n}' for n in range(NUM_ROBOTS)]

    # ── step 1 ──
    spawn = resolve_spawn_poses()
    print(f'spawn poses (world), parsed from DOT_POSES @ {BAG_ERA_REV}:{LAUNCH_REL}')
    print(f'  (HEAD\'s table is the 0.9 m pentagon from e864ae7, 3 days after this')
    print(f'   bag was recorded -- it does not describe this run)')
    for n, (x, y) in enumerate(spawn):
        print(f'  robot_{n}:  x={x:+.3f}  y={y:+.3f}  yaw=0.000  (yaw not applied at spawn)')

    # ── step 2 ──
    print(f'\nreading {BAG_DIR} ...')
    odom, scans, lidar = read_bag()
    dx, dy = lidar[0]
    print(f'  lidar offset from /tf_static: base_scan at x={dx:+.3f} m, y={dy:+.3f} m '
          f'in base_link (read from the bag, not assumed)')
    for n in range(NUM_ROBOTS):
        span = odom[n][-1, 0] - odom[n][0, 0]
        print(f'  robot_{n}: {len(odom[n]):5d} odom, {len(scans[n]):4d} scans, {span:6.2f} s')

    # ── steps 3-4 ──
    points, clamped = scan_points_world(odom, scans, spawn, lidar)
    paths = path_world(odom, spawn)
    origin, shape = make_grid(points, paths)
    print(f'\ngrid: {shape[1]} x {shape[0]} cells @ {CELL} m, origin '
          f'({origin[0]:.1f}, {origin[1]:.1f})')
    if any(clamped):
        print(f'  scans clamped to the odom time span (no extrapolation): '
              f'{ {f"robot_{n}": c for n, c in enumerate(clamped) if c} }')

    observed = [rasterize_observed(points[n], origin, shape) for n in range(NUM_ROBOTS)]
    discs = [rasterize_disc(paths[n], origin, shape) for n in range(NUM_ROBOTS)]

    # ── step 6 (before reporting numbers that depend on the poses) ──
    per_robot, aggregate = validate_against_world(points)
    print('\nspawn-pose validation vs knowledge_world.sdf '
          f'(points within {ON_WALL_TOL} m of a wall)')
    for n, (frac, med) in enumerate(per_robot):
        print(f'  robot_{n}: {100 * frac:5.1f}% on-wall   median dist {med:5.3f} m')
    verdict = 'PASS' if aggregate >= ON_WALL_FLOOR else 'FAIL'
    print(f'  aggregate: {100 * aggregate:5.1f}%  (floor {100 * ON_WALL_FLOOR:.0f}%)  -> {verdict}')
    if aggregate < ON_WALL_FLOOR:
        die(f'only {100 * aggregate:.1f}% of scan points land on a known wall. The spawn '
            f'poses resolved from {BAG_ERA_REV} do not describe this bag -- every overlap '
            'number below would be wrong, so nothing was written.')

    # ── step 5 ──
    lengths = path_lengths(odom)
    print('\nper robot')
    print(f'{"":>8}{"path_m":>9}{"cells":>8}{"area_m2":>9}   bounding box (x0,y0)-(x1,y1)')
    per_rows = []
    for n in range(NUM_ROBOTS):
        p = points[n]
        bb = (p[:, 0].min(), p[:, 1].min(), p[:, 0].max(), p[:, 1].max())
        cells = int(np.count_nonzero(observed[n]))
        print(f'{labels[n]:>8}{lengths[n]:9.2f}{cells:8d}{cells * CELL * CELL:9.2f}   '
              f'({bb[0]:+.2f},{bb[1]:+.2f})-({bb[2]:+.2f},{bb[3]:+.2f})')
        per_rows.append([labels[n], f'{lengths[n]:.3f}', cells, f'{cells * CELL * CELL:.3f}',
                         f'{bb[0]:.3f}', f'{bb[1]:.3f}', f'{bb[2]:.3f}', f'{bb[3]:.3f}',
                         int(np.count_nonzero(discs[n]))])

    obs_j, obs_a = jaccard_matrix(observed), asymmetric_matrix(observed)
    dsc_j, dsc_a = jaccard_matrix(discs), asymmetric_matrix(discs)

    print()
    print(fmt_matrix('Jaccard overlap -- observed cells', obs_j, labels))
    print()
    print(fmt_matrix('asymmetric overlap -- fraction of row i\'s cells also seen by column j',
                     obs_a, labels))
    print()
    print(fmt_matrix('Jaccard overlap -- 3.5 m disc swept along path (ignores occlusion)',
                     dsc_j, labels))
    print()
    print(fmt_matrix('asymmetric overlap -- disc method', dsc_a, labels))
    print()
    print(fmt_matrix('disc minus observed (Jaccard) -- how much occlusion the disc misses',
                     dsc_j - obs_j, labels))

    off_diag = ~np.eye(NUM_ROBOTS, dtype=bool)
    print(f'\nmean off-diagonal Jaccard:  observed {obs_j[off_diag].mean():.3f}   '
          f'disc {dsc_j[off_diag].mean():.3f}   '
          f'(disc overstates by {dsc_j[off_diag].mean() - obs_j[off_diag].mean():+.3f})')

    # ── step 7 ──
    rows = [
        ['# bag', str(BAG_DIR)],
        ['# spawn_poses_from', f'{BAG_ERA_REV}:{LAUNCH_REL}'],
        ['# spawn_pose_note', 'HEAD DOT_POSES (pentagon, e864ae7) postdates this bag'],
        ['# lidar_offset_m', f'x={dx:.4f}', f'y={dy:.4f}', 'source=/tf_static'],
        ['# cell_size_m', CELL],
        ['# max_range_m', MAX_RANGE],
        ['# grid_cells', f'{shape[1]}x{shape[0]}'],
        ['# grid_origin', f'{origin[0]:.2f}', f'{origin[1]:.2f}'],
        ['# validation_on_wall_aggregate', f'{aggregate:.4f}'],
        [],
        ['spawn_pose', 'x', 'y', 'yaw'],
        *[[labels[n], f'{spawn[n][0]:.3f}', f'{spawn[n][1]:.3f}', '0.0']
          for n in range(NUM_ROBOTS)],
        [],
        ['per_robot', 'path_length_m', 'observed_cells', 'observed_area_m2',
         'bbox_x_min', 'bbox_y_min', 'bbox_x_max', 'bbox_y_max', 'disc_cells'],
        *per_rows,
        [],
        ['validation', 'on_wall_fraction', 'median_dist_to_wall_m'],
        *[[labels[n], f'{per_robot[n][0]:.4f}', f'{per_robot[n][1]:.4f}']
          for n in range(NUM_ROBOTS)],
    ]
    for title, mat in (
        ('jaccard_observed', obs_j),
        ('asymmetric_observed_row_seen_by_col', obs_a),
        ('jaccard_disc', dsc_j),
        ('asymmetric_disc_row_seen_by_col', dsc_a),
    ):
        rows.append([])
        rows.append([title] + labels)
        rows.extend([labels[i]] + [f'{mat[i, j]:.4f}' for j in range(NUM_ROBOTS)]
                    for i in range(NUM_ROBOTS))

    write_csv(rows)
    print(f'\nwrote {OUT_CSV.relative_to(REPO_ROOT)}')

    print('\ncaveats')
    print('  - recording starts mid-run: the first odom sample is already ~0.66 m from')
    print('    spawn, so pre-recording travel is not represented. These numbers describe')
    print('    the recorded window only, not the whole run.')
    print('  - odom drift is uncorrected. Best-fit per-robot yaw corrections reach')
    print('    0.14 rad, ~0.5 m of point error at 3.5 m range (5 cells). Conclusions hold')
    print('    at the metre scale; do not over-read cell-exact figures.')
    print('  - "observed" means "returned a hit within 3.5 m", not "had line of sight".')
    print('  - the disc/observed gap is not purely occlusion. Observed cells are ~1-cell-')
    print('    thick surface traces (where a ray terminated), whereas the disc is filled')
    print('    area, so the disc reads higher even in a wide-open room. Read the gap as an')
    print('    upper bound on enclosure, and compare gaps between pairs rather than')
    print('    treating the absolute ratio as an occlusion measure.')


if __name__ == '__main__':
    main()
