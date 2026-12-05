#!/usr/bin/env python3
"""Offline X6 check for stage 14. Run in the ROS Jazzy environment at a committed revision."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

import build_graphs as driver
from stage_equiv import json_diff, sha256_file

ROOT = driver.gw.REPO_ROOT
LOGS = ROOT / 'experiments/logs'
MAPS = ROOT / 'experiments/maps'
WORLD = ROOT / 'worlds/gen/room_knowledge.sdf'
SCHEMA_RUN = LOGS / 'schema/judge_5a72769_20261018T103953Z'
EDGE_RUN = LOGS / 'edges/judge_e2ae698_20261019T084358Z'
SCHEMAS = SCHEMA_RUN / 'schema_maps_20261018T104009Z'
EDGES = EDGE_RUN / 'edges_maps_20261019T084358Z'
SCHEMA_INDEX = SCHEMA_RUN / 'schema_judge_20261018T104734Z.json'
EDGE_INDEX = EDGE_RUN / 'edges_judge_20261019T084358Z.json'
INDEX_HASHES = {
    SCHEMA_INDEX: '84ffdb5a5d6a75ee9e50bb27658df1878353ea0227dfe6eac98ecc3ae5379f18',
    EDGE_INDEX: '348a5a4bba1f7a035e47e59d47f2ab2fd38ddb7a05f37d103fa32220d89747e7',
}


def equal(where, expected, actual):
    """Report the first differing field with both values; lists retain their order."""
    diffs = json_diff(expected, actual)
    if diffs:
        raise ValueError(f'{where}: {diffs[0]}')
    # json_diff already checks types and treats paired NaNs as equal. Serializing
    # also distinguishes signed zeros (including in coordinates and timestamps).
    if json.dumps(expected, sort_keys=True) != json.dumps(actual, sort_keys=True):
        if isinstance(expected, dict):
            for key in expected:
                equal(f'{where}.{key}', expected[key], actual[key])
        elif isinstance(expected, list):
            for index, (left, right) in enumerate(zip(expected, actual)):
                equal(f'{where}[{index}]', left, right)
        raise ValueError(f'{where}: {expected!r} and {actual!r}')


def verify_index(index, directory, stems):
    equal(index, INDEX_HASHES[index], sha256_file(index))
    rows = json.loads(index.read_bytes())['per_map_files']
    equal(f'{index} stems', sorted(stems), sorted(r['map'] for r in rows))
    equal(directory, sorted(stems), sorted(p.stem for p in directory.glob('*.json')))
    for row in rows:
        path = directory / (row['map'] + '.json')
        equal(path, path.name, row['file'])
        equal(path, row['sha256'], sha256_file(path))
        record = json.loads(path.read_bytes())
        equal(path, row['map'], record['map'])
        equal(f'{path} counts', row['counts'], record['counts'])


def linked_records(stem, schema_dir, edge_dir, wall_dir, pgm_sha, gw_commit, builder_commit):
    """Authenticate each pointer against the bytes at its own stem on this side."""
    name = stem + '.json'
    schema, wall, schema_sha, wall_sha = driver.ew.read_inputs(schema_dir / name, wall_dir / name)
    edge = json.loads((edge_dir / name).read_bytes())
    for record in (schema, wall, edge):
        equal(f'{stem} map', stem, record['map'])
    for record in (schema, wall):
        equal(f'{stem} map_sha256', pgm_sha, record['map_sha256'])
    equal(f'{stem} schema.graph_walls_commit', gw_commit, schema['graph_walls_commit'])
    equal(f'{stem} edge.provenance', {
        'map_sha256': pgm_sha, 'schema_file_sha256': schema_sha,
        'graph_walls_file_sha256': wall_sha, 'graph_walls_commit': gw_commit,
        'builder_commit': builder_commit,
    }, edge['provenance'])
    return schema, edge, wall


def compare_map(stem, run, archive_commits, current_commits):
    pgm_sha = sha256_file(MAPS / (stem + '.pgm'))
    old_s, old_e, old_w = linked_records(stem, SCHEMAS, EDGES, LOGS / 'graph_walls',
                                         pgm_sha, *archive_commits)
    new_s, new_e, new_w = linked_records(stem, run / 'schema', run / 'edges',
                                         run / 'graph_walls', pgm_sha, *current_commits)
    old_p, new_p = old_e['provenance'], new_e['provenance']
    if old_p['graph_walls_file_sha256'] != new_p['graph_walls_file_sha256']:
        equal(f'{stem} graph_walls', old_w, new_w)
        equal(f'{stem} graph_walls bytes', old_p['graph_walls_file_sha256'],
              new_p['graph_walls_file_sha256'])

    # Only update the specific independently verified leaves on the reference.
    # Prove the schema hash change is explained by that one commit label by
    # reproducing the on-disk schema bytes with the original writer's format.
    differences = {}
    if old_s['graph_walls_commit'] != new_s['graph_walls_commit']:
        differences['schema.graph_walls_commit'] = [old_s['graph_walls_commit'], new_s['graph_walls_commit']]
    old_s['graph_walls_commit'] = new_s['graph_walls_commit']
    equal(f'{stem} schema', old_s, new_s)
    blob = (json.dumps(old_s, indent=2, sort_keys=True) + '\n').encode()
    equal(f'{stem} schema bytes', hashlib.sha256(blob).hexdigest(), new_p['schema_file_sha256'])
    for key in ('graph_walls_commit', 'builder_commit', 'schema_file_sha256'):
        if old_p[key] != new_p[key]:
            differences[f'edges.provenance.{key}'] = [old_p[key], new_p[key]]
            old_p[key] = new_p[key]
    equal(f'{stem} edges', old_e, new_e)
    return differences


def check(out, report):
    expected = {f'b2maps_k{k}_cut{cut}_gated_extfix_robot{k}'
                for k in range(5) for cut in (60, 120, 240, 1200)}
    verify_index(SCHEMA_INDEX, SCHEMAS, expected)
    verify_index(EDGE_INDEX, EDGES, expected)
    archive_commits = (driver.file_commit('graph_walls.py', '5a72769'),
                       driver.file_commit('edges_walls.py', 'e2ae698'))
    current_commits = (driver.file_commit('graph_walls.py'), driver.file_commit('edges_walls.py'))
    report['judge_index_sha256'] = {str(p.relative_to(ROOT)): h for p, h in INDEX_HASHES.items()}
    for k in range(5):
        run = out / f'k{k}'
        cmd = [sys.executable, '-B', 'experiments/corpus/build_graphs.py', '--robot', str(k),
               '--prefix', 'b2maps', '--folder', str(LOGS / 'b2maps'), '--world-path', str(WORLD),
               '--maps-dir', str(MAPS), '--replay-logs', str(LOGS), '--out', str(run)]
        report['commands'].append(shlex.join(cmd))
        with (out / f'k{k}.log').open('x') as log:
            subprocess.run(cmd, check=True, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        rows = json.loads((run / 'graphs.json').read_bytes())['graphs']
        stems = {s for s in expected if s.endswith(f'_robot{k}')}
        equal(f'k{k} completion', sorted(stems), sorted(r['map'] for r in rows))
        for row in rows:
            stem = row['map']
            equal(f'{stem} edge path', f'edges/{stem}.json', row['edges'])
            equal(f'{stem} completed edge hash', sha256_file(run / row['edges']), row['sha256'])
            report['comparisons'][stem] = compare_map(stem, run, archive_commits, current_commits)
        print(f'k{k}: four schema and four edge comparisons passed', flush=True)
    equal('completed stems', sorted(expected), sorted(report['comparisons']))


def main():
    if subprocess.check_output(['git', 'status', '--porcelain', '-uno'], cwd=ROOT):
        sys.exit('X6 needs committed tracked inputs to record the implementation revision')
    parent = LOGS / 'b3test'
    parent.mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='stage14_x6_', dir=parent))
    print(out, flush=True)
    report = {'revision': driver.dw._git('rev-parse', 'HEAD'), 'commands': [], 'comparisons': {}}
    try:
        check(out, report)
        report['verdict'] = 'PASS'
    except (OSError, KeyError, ValueError, subprocess.CalledProcessError) as exc:
        report.update(verdict='FAIL', reason=str(exc))
        print(exc, file=sys.stderr)
    total = len(report['comparisons'])
    report.update(distinct_stems=total, schema_comparisons=total, edge_comparisons=total)
    (out / 'verdict.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'{report["verdict"]}: {total} stems, {total} schema and {total} edge comparisons')
    return int(report['verdict'] != 'PASS')


if __name__ == '__main__':
    sys.exit(main())
