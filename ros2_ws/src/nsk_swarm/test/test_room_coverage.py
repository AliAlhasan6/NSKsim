"""Portable stage 13 checks, including the hand-calculated frame example."""
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'experiments' / 'analysis'))
import room_coverage as coverage


def sample(translation='0, 0, 0', rpy='0, 0, 0'):
    return (f'At time 703.0\n- Translation: [{translation}]\n'
            f'- Rotation: in RPY (radian) [{rpy}]\n')


def write_map(pgm, pixels, origin, resolution):
    pixels = np.asarray(pixels, dtype=np.uint8)  # stored row order
    h, w = pixels.shape
    pgm.write_bytes(f'P5\n{w} {h}\n255\n'.encode() + pixels.tobytes())
    pgm.with_suffix('.yaml').write_text(yaml.safe_dump({
        'image': pgm.name, 'resolution': resolution, 'origin': list(origin),
        'mode': 'trinary', 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25,
    }))


@pytest.fixture
def replay(tmp_path):
    # A closed pocket. At radius 0.11 the only reachable centres from spawn
    # zero have y=.025 and x=.025, .075, .125, .175. K=1 is outside it.
    walls = [('bottom', 0.1, -0.2, 1, 0.2), ('top', 0.1, 0.25, 1, 0.2),
             ('left', -0.2, 0.025, 0.2, 0.5), ('right', 0.4, 0.025, 0.2, 0.5)]
    world = tmp_path / 'room_74.sdf'
    models, footprints = [], []
    for name, x, y, w, h in walls:
        models.append(f'<model name="{name}"><pose>{x} {y} 0 0 0 0</pose>'
                      f'<link name="link"><collision name="wall"><geometry><box>'
                      f'<size>{w} {h} 1</size></box></geometry></collision></link></model>')
        footprints.append(dict(name=name, footprint=[x-w/2, x+w/2, y-h/2, y+h/2]))
    world.write_text('<sdf version="1.8"><world name="room_74">' + ''.join(models)
                     + '</world></sdf>')
    truth = dict(walls=footprints, spawns=[[0.025, 0.025, 0], [1, -2, 0],
                                          [2, 0, 0], [3, 0, 0], [4, 0, 0]],
                 sdf_sha256=hashlib.sha256(world.read_bytes()).hexdigest())
    world.with_suffix('.truth.json').write_text(json.dumps(truth))
    run = 'b3_room_74_a1_k1_cut1200_gated_extfix'
    pgm = tmp_path / f'{run}_robot1.pgm'
    write_map(pgm, [[0, 205, 254]], (-0.925, 2.025, 0), 0.05)
    tf = tmp_path / f'map_to_odom_{run}_robot_1.txt'
    tf.write_text(sample() + sample('-0.0, +0, -0', '-0.000, 0, -0.0'))
    return pgm, 1, tf, world


def arguments(pgm, robot, tf, world):
    return ['--map', str(pgm), '--robot', str(robot), '--tf-path', str(tf),
            '--world-path', str(world)]


def test_four_outcomes_from_truth_spawn_zero_placed_by_robot_one(replay, capsys):
    assert coverage.main(arguments(*replay)) == 0
    result = json.loads(capsys.readouterr().out)
    outcomes = ('reachable', 'free', 'occupied', 'unknown', 'off_map')
    assert [result[k] for k in outcomes] == [4, 1, 1, 1, 1]
    assert result['coverage'] == 0.25
    assert result['robot'] == 1
    assert result['spawn_xy_m'] == [1, -2]
    assert result['robot_radius_m'] == 0.11
    assert result['radius_source'].startswith('nav2_robot0.yaml:')
    assert result['map_T_odom'] == dict(x_m=0, y_m=0, yaw_rad=0)
    pgm, _, tf, world = replay
    for key, path in dict(world=world, truth=world.with_suffix('.truth.json'),
                          pgm=pgm, yaml=pgm.with_suffix('.yaml'), tf=tf).items():
        assert result['inputs'][key] == {
            'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def test_reviewed_asymmetric_transform(replay):
    # Both directions land in bounds. Only the correct one is free.
    pgm, _, tf, _ = replay
    pixels = np.zeros((6, 7), dtype=np.uint8)
    pixels[1, 3], pixels[4, 0] = 254, 205
    origin = (-1, -1, 0)
    write_map(pgm, pixels, origin, 1)
    tf.write_text(sample('2, 1, 0', f'0, 0, {math.pi/2}') * 2)
    pose = coverage.planar_capture(tf.read_bytes(), tf)
    map_xy = coverage.world_to_map(np.array([[3, -2]]), (1, -2), pose)
    np.testing.assert_allclose(map_xy, [[2, 3]])
    rows, cols = coverage.grid_indices(map_xy, origin, 1)
    assert (rows.tolist(), cols.tolist()) == ([4], [3])
    assert (5 - rows[0], cols[0]) == (1, 3)
    grid = coverage.gw.load_grid(pgm.stem, pgm.parent)['grid']
    assert grid[4, 3] == coverage.tm.FREE
    assert grid[1, 0] == coverage.tm.UNKNOWN  # inverse applied to (2, 0)
    assert coverage.count_points(grid, rows, cols)['coverage'] == 1.0


def test_rotated_yaml_origin_independent_of_capture(replay):
    pgm, _, tf, _ = replay
    # Odom x = -.975..-.825, y = 2.025. TF +90 degrees and (2,1) gives
    # map x=-.025, y=.025.. .175. A +90-degree YAML origin puts these on
    # the increasing columns of row zero, with the first centre off-map.
    tf.write_text(sample('2, 1, 0', f'0, 0, {math.pi/2}'))
    write_map(pgm, [[254, 0, 254]], (-0.025, 0.075, math.pi/2), 0.05)
    result = coverage.measure(*replay)
    assert (result['free'], result['occupied'], result['off_map']) == (2, 1, 1)
    assert result['coverage'] == 0.5


def test_tf2_echo_log_with_diagnostics_and_redundant_pose_formats():
    block = ('At time 703.0\n- Translation: [2.0, 1e0, -0.000]\n'
             '- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.707, 0.707]\n'
             '- Rotation: in RPY (radian) [0.000, -0.000, 1.571]\n'
             '- Rotation: in RPY (degree) [0.000, -0.000, 90.000]\n'
             '- Matrix:\n  0.000 -1.000 0.000 2.000\n  1.000 0.000 0.000 1.000\n'
             '  0.000 0.000 1.000 0.000\n  0.000 0.000 0.000 1.000\n')
    capture = '[INFO] waiting for transform\n' + block + block.replace('-0.000', '0')
    capture += '[INFO] [rclcpp]: signal_handler(SIGINT/SIGTERM)\n'
    assert coverage.planar_capture(capture.encode(), Path('tf.txt')) == (2, 1, 1.571)


@pytest.mark.parametrize(('pixel', 'n_free'), [(0, 0), (254, 4)])
def test_all_four_points_count_when_they_share_a_map_cell(replay, pixel, n_free):
    write_map(replay[0], [[pixel]], (-0.9, 2.025, 0), 1)
    result = coverage.measure(*replay)
    assert (result['reachable'], result['free'], result['off_map']) == (4, n_free, 0)
    assert result['coverage'] == n_free / 4


def assert_refused(args, capsys, reason):
    with pytest.raises(SystemExit) as exc:
        coverage.main(arguments(*args))
    assert exc.value.code == 2
    captured = capsys.readouterr()
    assert captured.out == ''
    assert reason in captured.err


def test_zero_reachable(replay, capsys):
    truth_path = replay[3].with_suffix('.truth.json')
    truth = json.loads(truth_path.read_text())
    truth['spawns'][0] = [-0.2, 0, 0]  # inside left wall
    truth_path.write_text(json.dumps(truth))
    assert_refused(replay, capsys, 'zero reachable')


@pytest.mark.parametrize(('text', 'reason'), [
    (None, 'No such file'), ('waiting for transform\n', 'missing TF sample'),
    (sample() + 'At time 2\n', 'Translation'),
    (sample() + sample().split('- Rotation')[0], 'RPY'),
    (sample() + '- Translation: [0, 0, 0]\n', 'one Translation'),
    (sample() + 'At time 2\n- Rotation: in RPY (radian) [0, 0, 0]\n'
     '- Translation: [0, 0, 0]\n', 'expected - Translation'),
    ('At time 1\n- Translation: [1, 2, 0]\nAt time 2\n'
     '- Rotation: in RPY (radian) [0, 0, 0]\n', 'RPY'),
    (sample() + sample('bad, 0, 0'), 'malformed'),
    (sample() + sample('0, 0'), 'three finite'),
    (sample() + sample('0, 0, nan'), 'finite'),
    (sample(rpy='inf, 0, 0'), 'finite'),
    (sample(rpy='0, 0, 0, 0'), 'three finite'),
    (sample() + sample('1, 0, 0'), 'unsettled'),
    (sample() + sample(rpy='0, 0, 0.2'), 'unsettled'),
    (sample() + sample('0, 0, .001'), 'nonplanar'),
    (sample(rpy='.001, 0, 0'), 'nonplanar'), (sample(rpy='0, -.2, 0'), 'nonplanar'),
])
def test_invalid_capture_produces_no_measurement(replay, capsys, text, reason):
    tf = replay[2]
    if text is None:
        tf.unlink()
    else:
        tf.write_text(text)
    assert_refused(replay, capsys, reason)


@pytest.mark.parametrize(('part', 'old', 'new', 'reason'), [
    (0, 'cut1200', 'cut120', 'cut1200'), (0, 'gated_extfix', 'gated', 'extfix'),
    (0, '_k1_', '_k2_', 'robot 1'), (0, 'robot1', 'robot0', 'robot 1'),
    (2, 'robot_1', 'robot_2', 'TF capture'), (2, '_a1_', '_a2_', 'TF capture'),
])
def test_mismatched_replay(replay, capsys, part, old, new, reason):
    args = list(replay)
    path = args[part]
    args[part] = path.rename(path.with_name(path.name.replace(old, new)))
    assert_refused(args, capsys, reason)


def test_sidecar_names_another_map(replay, capsys):
    path = replay[0].with_suffix('.yaml')
    path.write_text(path.read_text().replace('robot1.pgm', 'robot2.pgm'))
    assert_refused(replay, capsys, 'expected image')


def test_invalid_world_truth_pair(replay, capsys):
    world = replay[3]
    world.write_text(world.read_text() + '\n')
    assert_refused(replay, capsys, 'not this world')


def test_valid_pair_for_a_different_corpus_room(replay, capsys):
    pgm, robot, tf, world = replay
    other = world.rename(world.with_name('room_75.sdf'))
    world.with_suffix('.truth.json').rename(other.with_suffix('.truth.json'))
    assert_refused((pgm, robot, tf, other), capsys, 'does not match world')


def b2_inputs(folder, robot):
    replay = f'b2maps_k{robot}_cut1200_gated_extfix'
    pgm = folder / f'{replay}_robot{robot}.pgm'
    write_map(pgm, [[254]], (0, 0, 0), 0.1)
    tf = folder / f'map_to_odom_{replay}_robot_{robot}.txt'
    tf.write_text(sample())
    return pgm, robot, tf


@pytest.mark.parametrize('robot', range(5))
def test_b2_refuses_valid_room_74_pair(replay, tmp_path, robot, capsys):
    args = (*b2_inputs(tmp_path, robot), replay[3])
    assert_refused(args, capsys, 'expected registered room_knowledge.sdf')


def test_b2_accepts_copy_and_checks_truth_hash_independently(tmp_path, capsys):
    registered = ROOT / 'worlds' / 'gen'
    world = tmp_path / 'copy.sdf'
    truth = tmp_path / 'copy.truth.json'
    world.write_bytes((registered / 'room_knowledge.sdf').read_bytes())
    truth.write_bytes((registered / 'room_knowledge.truth.json').read_bytes())
    args = (*b2_inputs(tmp_path, 3), world)
    assert coverage.main(arguments(*args)) == 0
    result = json.loads(capsys.readouterr().out)
    assert result['inputs']['world']['path'] == str(world)
    assert result['inputs']['truth']['path'] == str(truth)
    assert result['reachable'] > 0

    # Still valid JSON paired to the same SDF, but different registered bytes.
    truth.write_bytes(truth.read_bytes() + b'\n')
    assert_refused(args, capsys, 'expected registered room_knowledge.truth.json')
