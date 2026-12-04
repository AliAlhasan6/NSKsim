#!/usr/bin/env python3
"""Stage 13 (SPEC_b3_step2 §1.4). Measure one cut1200 gated extfix map.

Supply --map PGM, --robot K, --tf-path TXT and --world-path SDF. The YAML
and truth JSON are siblings of the PGM and SDF respectively. On success stdout
is one JSON measurement. Invalid inputs give a diagnostic and no measurement.
"""
import argparse
import hashlib
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import yaml

EXPERIMENTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(EXPERIMENTS / 'analysis'))
sys.path.insert(0, str(EXPERIMENTS / 'gen'))
sys.path.insert(0, str(EXPERIMENTS / 'slam'))

import bag_overlap as bo
import graph_walls as gw
import room_gen as rg
import trinary_map as tm
from fit_world_transform import invert, rigid


def replay_name(pgm: Path, robot: int, tf_path: Path) -> str:
    """Match both robot IDs and the entire replay stem (including attempt)."""
    match = re.fullmatch(
        rf'([A-Za-z0-9_]+_k{robot}_cut1200_gated_extfix)_robot{robot}\.pgm',
        pgm.name)
    if robot not in range(bo.NUM_ROBOTS) or not match:
        raise ValueError(f'{pgm}: expected a cut1200 gated extfix map for robot {robot}')
    replay = match[1]
    expected = f'map_to_odom_{replay}_robot_{robot}.txt'
    if tf_path.name != expected:
        raise ValueError(f'{tf_path}: expected TF capture {expected}')
    return replay


def _tf_vector(line: str, field: str, where: str) -> tuple[float, ...]:
    match = re.fullmatch(re.escape(field) + r'\s*\[([^\[\]]+)\]', line)
    if not match:
        raise ValueError(f'{where}: expected {field} followed by a vector')
    try:
        values = tuple(float(v) for v in match[1].split(','))
    except ValueError as exc:
        raise ValueError(f'{where}: malformed {field} vector') from exc
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        raise ValueError(f'{where}: expected three finite {field} components')
    return values


def planar_capture(data: bytes, path: Path) -> tuple[float, float, float]:
    """Read *each* tf2_echo sample. Only Translation and radian RPY are used.

    Compare all six printed numbers at the precision of the capture. A
    partial block cannot borrow a field from its neighbour. Other echo output
    (quaternion, degrees, matrix and ROS diagnostics) is redundant here.
    """
    samples = re.split(r'(?m)^[ \t]*At time\b', data.decode('utf-8'))
    if len(samples) == 1 or re.search(r'(?m)^[ \t]*- (Translation|Rotation)', samples[0]):
        raise ValueError(f'{path}: missing TF sample header')
    first = None
    for number, sample in enumerate(samples[1:], 1):
        lines = sample.splitlines()
        where = f'{path}, TF sample {number}'
        if not lines or not re.fullmatch(r'\d+(?:\.\d+)?', lines[0].strip()):
            raise ValueError(f'{where}: malformed timestamp')
        vectors = [line.strip() for line in lines[1:] if line.lstrip().startswith(
            ('- Translation', '- Rotation: in RPY (radian'))]
        if len(vectors) != 2:
            raise ValueError(f'{where}: expected one Translation and one radian RPY vector')
        translation = _tf_vector(vectors[0], '- Translation:', where)
        rotation = _tf_vector(vectors[1], '- Rotation: in RPY (radian)', where)
        z = translation[2]
        roll, pitch, _ = rotation
        if z != 0 or roll != 0 or pitch != 0:
            raise ValueError(f'{where}: nonplanar TF (z={z}, roll={roll}, pitch={pitch})')
        values = translation + rotation
        if first is None:
            first = values
        elif values != first:
            raise ValueError(f'{where}: unsettled TF capture')
    return first[0], first[1], first[5]


def reachable_points(room: bo.Room, radius: float) -> np.ndarray:
    free = rg.free_cells(room.walls, radius)
    start = rg.cell_of(room.spawns[0])
    rows, cols = np.nonzero(rg.reached_cells(free, start))
    west, _, south, _ = rg.interior()
    return np.column_stack((west + (cols + 0.5) * rg.CELL_M,
                            south + (rows + 0.5) * rg.CELL_M))


def world_to_map(points, spawn, map_T_odom):
    """Transform an N × 2 array of truth points into map-frame metres."""
    map_T_world = rigid(*map_T_odom) @ invert(rigid(*spawn, 0.0))
    return points @ map_T_world[:2, :2].T + map_T_world[:2, 2]


def grid_indices(map_xy, origin, resolution):
    """Bottom-up (rows, cols). YAML origin locates Karto cell (0, 0)."""
    grid_T_map = invert(rigid(*origin))
    xy = map_xy @ grid_T_map[:2, :2].T + grid_T_map[:2, 2]
    rows = tm.cell_index(xy[:, 1], 0, resolution)
    cols = tm.cell_index(xy[:, 0], 0, resolution)
    return rows, cols


def count_points(grid, rows, cols):
    reachable = rows.size
    if not reachable:
        raise ValueError('zero reachable truth points from robot 0 spawn')
    height, width = grid.shape
    inside = (rows >= 0) & (rows < height) & (cols >= 0) & (cols < width)
    states = grid[rows[inside], cols[inside]]
    free = int(np.count_nonzero(states == tm.FREE))
    occupied = int(np.count_nonzero(states == tm.OCC))
    unknown = int(np.count_nonzero(states == tm.UNKNOWN))
    off_map = reachable - states.size
    if free + occupied + unknown + off_map != reachable:
        raise ValueError('classified grid contains an unexpected cell state')
    return dict(reachable=reachable, free=free, occupied=occupied, unknown=unknown,
                off_map=off_map, coverage=free / reachable)


def source(path, sha256):
    return {'path': str(path), 'sha256': sha256}


def check_b2_knowledge_pair(room: bo.Room) -> None:
    """The rebuilt knowledge room is the seed-null entry in the registered manifest."""
    manifest = rg.GEN_DIR / rg.MANIFEST
    entries = [row for row in rg.read_tsv(manifest) if row['seed'] == 'null']
    if len(entries) != 1 or entries[0]['status'] != 'kept':
        raise ValueError(f'{manifest}: expected one kept room_knowledge entry for B2 calibration')
    entry = entries[0]
    for path, digest, name, expected in (
            (room.world, room.world_sha256, 'room_knowledge.sdf', entry['sdf_sha256']),
            (room.truth, room.truth_sha256, 'room_knowledge.truth.json', entry['truth_sha256'])):
        if digest != expected:
            raise ValueError(f'B2 calibration: {path} has SHA-256 {digest}; '
                             f'expected registered {name} SHA-256 {expected}')


def measure(pgm: Path, robot: int, tf_path: Path, world: Path) -> dict:
    replay = replay_name(pgm, robot, tf_path)
    room = bo.load_room(world)
    if replay == f'b2maps_k{robot}_cut1200_gated_extfix':
        check_b2_knowledge_pair(room)
    if replay.startswith('b3_') and not re.fullmatch(
            rf'b3_{re.escape(world.stem)}_a[12]_k{robot}_cut1200_gated_extfix', replay):
        raise ValueError(f'{pgm}: corpus replay does not match world {world.stem}')
    capture = tf_path.read_bytes()
    tf = planar_capture(capture, tf_path)

    sidecar = pgm.with_suffix('.yaml')
    yaml_bytes = sidecar.read_bytes()
    meta = yaml.safe_load(yaml_bytes)
    image = meta.get('image') if isinstance(meta, dict) else None
    if not isinstance(image, str) or (sidecar.parent / image).resolve() != pgm.resolve():
        raise ValueError(f'{sidecar}: expected image {pgm.name}')
    origin = tuple(float(v) for v in meta['origin'])
    resolution = float(meta['resolution'])
    if len(origin) != 3 or not all(math.isfinite(v) for v in origin):
        raise ValueError(f'{sidecar}: expected finite origin [x, y, yaw]')
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError(f'{sidecar}: expected positive finite resolution')
    grid = gw.load_grid(pgm.stem, pgm.parent)

    radius, radius_source = rg.read_robot_radius()
    spawn = room.spawns[robot]
    map_xy = world_to_map(reachable_points(room, radius), spawn, tf)
    rows, cols = grid_indices(map_xy, origin, resolution)
    counts = count_points(grid['grid'], rows, cols)
    nav_files = [gw.NAV_DIR / f'nav2_robot{k}.yaml' for k in range(bo.NUM_ROBOTS)]
    return {
        'replay': replay, 'robot': robot, **counts,
        'robot_radius_m': radius, 'radius_source': radius_source,
        'spawn_xy_m': spawn, 'map_T_odom': dict(x_m=tf[0], y_m=tf[1], yaw_rad=tf[2]),
        'inputs': {
            'world': source(room.world, room.world_sha256),
            'truth': source(room.truth, room.truth_sha256),
            'pgm': source(pgm, grid['sha256']),
            'yaml': source(sidecar, hashlib.sha256(yaml_bytes).hexdigest()),
            'tf': source(tf_path, hashlib.sha256(capture).hexdigest()),
            'radius_configs': [source(p, hashlib.sha256(p.read_bytes()).hexdigest())
                               for p in nav_files],
        },
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, required=True, metavar='PGM')
    parser.add_argument('--robot', type=int, required=True, choices=range(bo.NUM_ROBOTS))
    parser.add_argument('--tf-path', type=Path, required=True, metavar='TXT')
    parser.add_argument('--world-path', type=Path, required=True, metavar='SDF')
    args = parser.parse_args(argv)
    try:
        result = measure(args.map, args.robot, args.tf_path, args.world_path)
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
        bo.refuse(str(exc))
    print(json.dumps(result, allow_nan=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
