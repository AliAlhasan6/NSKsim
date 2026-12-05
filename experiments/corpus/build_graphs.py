#!/usr/bin/env python3
"""Stage 14: build four cut graphs for one explorer, offline (SPEC_b3_step2 §1.8).

--folder is the strip destination given to build_offline. ROM's replay logs
and map outputs have separate roots. --out must be new; only graphs.json marks
a complete run. The three per-map file types have separate directories.
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

import build_offline as offline
import bag_overlap as bo
import divergence_walls as dw
import edges_walls as ew
import graph_walls as gw
import schema_walls as sw
from fit_world_transform import rel, room_record


def file_commit(filename: str, rev: str = 'HEAD') -> str:
    """The judge's provenance: last commit touching this file at the given rev."""
    path = f'experiments/analysis/{filename}'
    if rev == 'HEAD':
        diff = subprocess.run(['git', 'diff', '--quiet', 'HEAD', '--', path], cwd=gw.REPO_ROOT)
        if diff.returncode:
            raise ValueError(f'cannot label the working copy of {path} with its Git commit')
    commit = dw._git('log', '-1', '--format=%h', rev, '--', path)
    if not commit:
        raise ValueError(f'cannot determine the commit for {path} at {rev}')
    return commit


def check_wall_graph(path: Path, names: dict) -> None:
    stem = names['map_stem']
    graph = json.loads(path.read_bytes())
    obs = graph.get('observations', {})
    if (graph.get('map') != stem
            or obs.get('bag') != rel(Path(names['slamin']))
            or obs.get('map_T_odom', {}).get('source') != rel(Path(names['map_to_odom']))
            or any(not isinstance(s.get('obs'), dict) for s in graph['segments'])):
        raise ValueError(f'{path}: expected a Part B graph for {stem} and its bag and TF')


def build(robot: int, prefix: str, folder: Path, out: Path, world: Path | None,
          maps_dir: Path, replay_logs: Path) -> dict:
    if robot not in range(gw.NUM_ROBOTS):
        raise ValueError(f'invalid robot {robot}')
    if not re.fullmatch(r'[A-Za-z0-9]+(?:_[A-Za-z0-9]+)*', prefix):
        raise ValueError(f'invalid run prefix {prefix!r}')
    room = bo.room_from_args(argparse.Namespace(world_path=world), {},
                             inputs=(prefix, folder, maps_dir, replay_logs, out),
                             require=('gw_box_face_totals',))
    if prefix.startswith('b3_') and prefix not in (f'b3_{world.stem}_a1', f'b3_{world.stem}_a2'):
        raise ValueError(f'{prefix}: expected room {world.stem} and attempt 1 or 2')

    cuts = [offline.cut_names(prefix, robot, cut, folder.resolve(),
                              maps_dir.resolve(), replay_logs.resolve())
            for cut in offline.CUTS]
    stems = {n['map_stem'] for n in cuts}
    for names in cuts:
        for key in ('pgm', 'yaml', 'params', 'slam_log', 'map_to_odom'):
            if not Path(names[key]).is_file():
                raise ValueError(f'missing {key}: {names[key]}')
        if not Path(names['slamin']).is_dir():
            raise ValueError(f'missing stripped bag: {names["slamin"]}')

    gw_commit = file_commit('graph_walls.py')
    builder_commit = file_commit('edges_walls.py')
    out.mkdir(parents=True, exist_ok=False)
    walls = out / 'graph_walls'
    argv = ['--prefix', prefix, '--folder', str(folder), '--maps-dir', str(maps_dir),
            '--replay-logs', str(replay_logs), '--out', str(walls)]
    if room is not None:
        argv.extend(['--world-path', str(room.world)])
    for names in cuts:
        argv.extend(['--map', names['map_stem']])
    if gw.main(argv) != 0:
        raise ValueError('graph_walls did not complete')

    validations = list(walls.glob('_validation_*.json'))
    if len(validations) != 1:
        raise ValueError(f'{walls}: expected one validation record, found {len(validations)}')
    validation = json.loads(validations[0].read_bytes())
    per_map = validation['per_map']
    if (set(per_map) != stems or any(not {'A8', 'A9', 'A10', 'A11'} <= v.keys()
                                     for v in per_map.values())):
        raise ValueError(f'{validations[0]}: incomplete four-cut validation')
    if room is not None and validation.get('room') != room_record(room):
        raise ValueError(f'{validations[0]}: validation names a different room')
    for names in cuts:
        check_wall_graph(walls / (names['map_stem'] + '.json'), names)

    records = []
    for names in cuts:
        stem = names['map_stem']
        graph_path = walls / f'{stem}.json'
        side = dw.load_side(stem, graph_dir=walls, maps_dir=maps_dir)
        schema_path, written_sha = sw.write_record(sw.schema_for_map(side, gw_commit),
                                                   out / 'schema')
        schema, graph, sha, graph_sha = ew.read_inputs(schema_path, graph_path)
        if sha != written_sha or schema['map'] != stem or graph['map'] != stem:
            raise ValueError(f'{stem}: written schema and Part B inputs do not match')
        edge = ew.edges_for_map(schema, graph, {
            'schema_file_sha256': sha, 'graph_walls_file_sha256': graph_sha,
            'builder_commit': builder_commit,
        })
        edge_path, edge_sha = ew.write_record(edge, out / 'edges')
        records.append({'map': stem, 'edges': str(edge_path.relative_to(out)), 'sha256': edge_sha})

    result = {'run': offline.run_name(prefix, robot), 'graphs': records,
              'validation': str(validations[0].relative_to(out))}
    pending = out / 'graphs.json.tmp'
    pending.write_text(json.dumps(result, indent=2) + '\n')
    pending.rename(out / 'graphs.json')
    return result


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', type=int, required=True, choices=range(gw.NUM_ROBOTS))
    parser.add_argument('--prefix', default=gw.RUN_PREFIX)
    parser.add_argument('--folder', type=Path, default=gw.BAGS_DIR)
    parser.add_argument('--maps-dir', type=Path, default=gw.MAPS_DIR_DEFAULT)
    parser.add_argument('--replay-logs', type=Path, default=gw.LOGS_DIR)
    parser.add_argument('--out', type=Path, required=True)
    bo.add_world_argument(parser)
    args = parser.parse_args(argv)
    try:
        build(args.robot, args.prefix, args.folder, args.out,
              Path(args.world_path) if args.world_path else None, args.maps_dir, args.replay_logs)
    except (OSError, ValueError, KeyError) as exc:
        bo.refuse(str(exc))
    print(f'Completed four cut graphs: {args.out / "graphs.json"}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
