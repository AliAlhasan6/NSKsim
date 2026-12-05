"""Stage 14 with real map extraction/registration and deterministic decoded bag messages."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'experiments/corpus'))
import build_graphs as driver
import graph_records_check as x6

PREFIX = 'b3_room_knowledge_a2'
ROBOT = 3
CUTS = (60, 120, 240, 1200)
WORLD = ROOT / 'worlds/gen/room_knowledge.sdf'


def stem(cut):
    return f'{PREFIX}_k3_cut{cut}_gated_extfix_robot3'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.fixture
def replay(tmp_path, monkeypatch):
    folder, logs, maps = [tmp_path / d for d in ('strips', 'rom', 'maps')]
    for directory in (folder, logs, maps):
        directory.mkdir()
    pixels = np.full((40, 40), 205, dtype=np.uint8)
    pixels[4:36, 4:36] = 0
    pixels[5:35, 5:35] = 254
    for attempt in (1, 2):
        for cut in CUTS:
            base = f'b3_room_knowledge_a{attempt}_k3_cut{cut}_gated'
            run = base + '_extfix'
            name = run + '_robot3'
            bag = folder / (base + '_slamin')
            bag.mkdir()
            (bag / 'stamp').write_text(str(cut + attempt))
            # The decoy has its own bytes, range ceiling, relay count and TF.
            (maps / (name + '.pgm')).write_bytes(
                f'P5\n# attempt {attempt}\n40 40\n255\n'.encode() + pixels[::-1].tobytes())
            (maps / (name + '.yaml')).write_text(
                f'image: {name}.pgm\nresolution: 0.1\norigin: [-2., -2., 0.]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
            (logs / f'offline_mapping_{run}_robot_3.yaml').write_text(
                f'max_laser_range: {attempt + 5}.0\n')
            (logs / f'offline_slam_{run}_robot_3.log').write_text(f'relayed {attempt} scans\n')
            (logs / f'map_to_odom_{run}_robot_3.txt').write_text(
                f'At time 1.0\n- Translation: [{2-attempt}, 0, 0]\n'
                '- Rotation: in RPY (radian) [0, -0.000, 0]\n')

    def read_bag(path, k):
        assert k == ROBOT
        t = float((path / 'stamp').read_text())
        zero = (0., 0., 0., 0., 0.)
        return {'stamps': np.array([t, t + 1]),
                'ranges': np.array([[1.5, 1.5, 1.6, 1.6]] * 2),
                'geom': {'frame': 'robot_3/base_scan', 'n_beams': 4, 'range_min': .1,
                         'angle_min': 0., 'angle_increment': np.pi / 2},
                'tf': np.array([[t, 0., 0., 0.], [t + 1, 0., 0., 0.]]),
                'static': {('robot_3/base_footprint', 'robot_3/base_link'): zero,
                           ('robot_3/base_link', 'robot_3/base_scan'): zero},
                'tf_max_tilt': 0.}

    monkeypatch.setattr(driver.gw, 'read_bag', read_bag)
    monkeypatch.setattr(driver, 'file_commit', lambda filename: 'fixture-' + filename)
    return dict(robot=ROBOT, prefix=PREFIX, folder=folder, out=tmp_path / 'graphs',
                world=WORLD, maps_dir=maps, replay_logs=logs)


def test_four_cuts_use_attempt_two_and_verified_written_inputs(replay):
    result = driver.build(**replay)
    out = replay['out']
    assert json.loads((out / 'graphs.json').read_bytes()) == result
    assert [r['map'] for r in result['graphs']] == [stem(c) for c in CUTS]
    validation = json.loads((out / result['validation']).read_bytes())
    assert set(validation['per_map']) == {stem(c) for c in CUTS}
    assert validation['room']['truth_sha256'] == digest(WORLD.with_suffix('.truth.json'))
    for cut, row in zip(CUTS, result['graphs']):
        name = stem(cut)
        graph_path = out / 'graph_walls' / (name + '.json')
        wall = json.loads(graph_path.read_bytes())
        obs = wall['observations']
        assert obs['bag'] == str(replay['folder'] / f'{PREFIX}_k3_cut{cut}_gated_slamin')
        assert obs['map_T_odom']['source'] == str(
            replay['replay_logs'] / f'map_to_odom_{PREFIX}_k3_cut{cut}_gated_extfix_robot_3.txt')
        assert wall['checks']['B3_scans_relayed'] == 2 and obs['r_max']['value'] == 7.
        edge = json.loads((out / row['edges']).read_bytes())
        assert digest(out / row['edges']) == row['sha256']
        assert edge['provenance']['graph_walls_file_sha256'] == digest(graph_path)
        assert edge['provenance']['schema_file_sha256'] == digest(out / 'schema' / (name + '.json'))
        assert edge['provenance']['map_sha256'] == digest(replay['maps_dir'] / (name + '.pgm'))
        assert any(n['t_first'] == cut + 2 and n['t_last'] == cut + 3
                   and sum(n['bearing_hist']) > 0 for n in edge['nodes'])
    with pytest.raises(FileExistsError):
        driver.build(**replay)

    # Same geometry, same counts, same PGM. Only the same-stem schema is admissible.
    first, other = (out / 'edges' / (stem(c) + '.json') for c in CUTS[:2])
    edge = json.loads(first.read_bytes())
    decoy = json.loads(other.read_bytes())
    assert edge['counts'] == decoy['counts']
    edge['provenance']['schema_file_sha256'] = decoy['provenance']['schema_file_sha256']
    first.write_text(json.dumps(edge))
    with pytest.raises(ValueError, match='schema_file_sha256'):
        x6.linked_records(stem(60), out / 'schema', out / 'edges', out / 'graph_walls',
                          edge['provenance']['map_sha256'], edge['provenance']['graph_walls_commit'],
                          edge['provenance']['builder_commit'])


@pytest.mark.parametrize('missing', ['pgm', 'tf'])
def test_missing_cut_with_decoy_fails(replay, missing):
    path = (replay['maps_dir'] / (stem(240) + '.pgm') if missing == 'pgm' else
            replay['replay_logs'] / f'map_to_odom_{PREFIX}_k3_cut240_gated_extfix_robot_3.txt')
    path.unlink()
    with pytest.raises(ValueError, match='missing'):
        driver.build(**replay)
    assert not replay['out'].exists()


def test_refuse_nonidentity_and_room_mismatch(replay, capsys):
    with pytest.raises(ValueError, match='expected room'):
        driver.build(**dict(replay, prefix='b3_room_74_a2'))
    path = replay['replay_logs'] / f'map_to_odom_{PREFIX}_k3_cut60_gated_extfix_robot_3.txt'
    path.write_text(path.read_text().replace('Translation: [0', 'Translation: [1'))
    with pytest.raises(SystemExit):
        driver.build(**replay)
    assert 'not identity' in capsys.readouterr().err
    assert not (replay['out'] / 'graphs.json').exists()


@pytest.mark.parametrize('fault', ['missing_graph', 'incomplete_validation', 'wrong_schema'])
def test_partial_or_misbound_output_is_not_completed(replay, monkeypatch, fault):
    out = replay['out']
    real_gw, real_write = driver.gw.main, driver.sw.write_record

    def incomplete(argv):
        status = real_gw(argv)
        walls = out / 'graph_walls'
        if fault == 'missing_graph':
            (walls / (stem(1200) + '.json')).unlink()
        if fault == 'incomplete_validation':
            path = next(walls.glob('_validation_*.json'))
            validation = json.loads(path.read_bytes())
            del validation['per_map'][stem(1200)]
            path.write_text(json.dumps(validation))
        return status

    def swap(record, directory):
        path, sha = real_write(record, directory)
        if record['map'] == stem(120):
            other = path.with_name(stem(60) + '.json')
            assert json.loads(other.read_bytes())['counts'] == record['counts']
            return other, digest(other)
        return path, sha

    monkeypatch.setattr(driver.gw, 'main', incomplete)
    monkeypatch.setattr(driver.sw, 'write_record', swap)
    with pytest.raises((ValueError, FileNotFoundError), match='cut1200|incomplete|do not match'):
        driver.build(**replay)
    assert not (out / 'graphs.json').exists()


@pytest.mark.parametrize(('field', 'reference', 'changed'), [
    ('t_first', 62., 62.01),
    ('bearing_hist', [2, 0], [0, 2]),
    ('q0', [0., 1.], [-0., 1.]),
])
def test_x6_reports_scientific_field_with_same_counts(field, reference, changed):
    with pytest.raises(ValueError, match=rf'k3 edges.*nodes.*0.*{field}'):
        x6.equal('k3 edges', {'nodes': [{field: reference}]}, {'nodes': [{field: changed}]})
