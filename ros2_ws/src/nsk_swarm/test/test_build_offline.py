"""experiments/corpus/build_offline.py, without ROS (SPEC_b3_step2 §1.9).

build_offline.py runs check_run_bag.py, the strip and run_offline_maps.sh (ROM)
for one run's four cuts. Here every process it would start goes to FakeProc,
which answers with lines taken verbatim from B2's offline logs. They are
embedded, each cited by file:line, because CI has no logs. Covered:

  - names: BAT's, with a prefix and a folder. On BAT's own prefix and folder
    they are B2's files, checked on disk where the corpus exists;
  - the --start check (A1): CRB's lines read as BAT reads them, the reference
    at --min-sim 1200, and a run that stops when --start moves;
  - the hash checks (X7): the overlay's before the first build, and the
    library ROM prints after each;
  - the gates (X7) and killed processes (X2), on lines from B2's logs,
    including all four D19 cases;
  - redos (X2, A2): a failed build is redone from the same stripped bag with
    leftovers stopped first; a third failure stops the run with exit 3, and a
    leftover that survives SIGKILL stops it with exit 4.

ROM's 60 s grace is tested in test_run_offline_maps_grace.py.
"""

import hashlib
import importlib.util
import io
import json
import os
import re
import signal
import sys
from types import SimpleNamespace

import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
DRIVER = os.path.join(REPO_ROOT, 'experiments', 'corpus', 'build_offline.py')


def _load():
    spec = importlib.util.spec_from_file_location('build_offline', DRIVER)
    mod = importlib.util.module_from_spec(spec)
    sys.modules.setdefault('build_offline', mod)
    spec.loader.exec_module(mod)
    return mod


bo = _load()

# ─────────────────────────── B2's lines, verbatim ────────────────────────────

# experiments/logs/b2maps/b2maps_k0_cut60_gated_check.log:40-65
CRB_K0_CUT60 = '\n'.join([
    'C3 PROLOGUE -- bag starts >= 5 s and 50 pose samples before robot_0 was commanded',
    '  first nonzero command at bag t=54.59 s (threshold 0.001 m/s, 0.001 rad/s)',
    '  prologue length      54.59 s  (need >= 5.0)  ok',
    '  pose samples           974    (need >= 50)  ok',
    '  max displacement      0.16 cm (need <= 1)  ok',
    '  max |yaw|            0.000 deg(need <= 0.5)  ok',
    '  -> PASS',
    '',
    'C4 BUDGET -- at least 60 s of SIM time after robot_0 was first commanded',
    '  first nonzero command at 54.591 s (strip convention: from the first kept message)',
    '  sim at that command   105.850 s',
    '  sim span of window      60.000000 s  (need >= 60 and < 60.1)  ok',
    '  bag span of window      67.389 s',
    '  mean RTF over window    0.8904',
    '  strip this segment with:',
    '    --start 54.591 --duration 67.389',
    '  -> PASS',
    '',
    '======================================================================',
    '  C1  PASS',
    '  C2  PASS',
    '  C3  PASS',
    '  C4  PASS',
    '',
    'all 4 checks passed',
    '======================================================================',
]) + '\n'

# What k0's four cuts printed: b2maps_k0_cut<C>_gated_check.log:49 and :55.
K0_START = '54.591'
K0_DURATIONS = {60: '67.389', 120: '128.479', 240: '250.019', 1200: '1215.433'}

# experiments/logs/b2maps/b2maps_k0_cut60_gated_extfix_offline.log:1-38
ROM_K0_CUT60 = '\n'.join([
    'scan acceptance: minimum_travel_distance 0.0, minimum_travel_heading 0.0, minimum_time_interval 0.0; replay --delay 3.0   (DETERMINISTIC=true)',
    "scan queue: scan_queue_size = the segment's own scan count, per robot",
    'SLAM_TOOLBOX_OVERLAY=/home/lawlite/src/slam_toolbox_ws_extfix/install sourced',
    'slam_toolbox library: /home/lawlite/src/slam_toolbox_ws_extfix/install/slam_toolbox/lib/libtoolbox_common.so sha256=f7171cb029990f75 libkartoSlamToolbox.so sha256=b2261dc254de0f58',
    'bag publishes /clock -- replaying without --clock',
    'bag range_max 8 -- relay threshold 7.9',
    '',
    '════════════════════════════════════════════════════════════',
    '  robot_0',
    '════════════════════════════════════════════════════════════',
    '  slam_toolbox library: /home/lawlite/src/slam_toolbox_ws_extfix/install/slam_toolbox/lib/libtoolbox_common.so sha256=f7171cb029990f75 libkartoSlamToolbox.so sha256=b2261dc254de0f58',
    '  scan_queue_size 290 -- every scan in the segment fits, so none can be evicted',
    '[1/4] starting slam_toolbox (log: experiments/logs/offline_slam_b2maps_k0_cut60_gated_extfix_robot_0.log)',
    "[2/4] waiting for lifecycle 'active' .",
    '[3/4] starting free_space_relay for robot_0  (threshold 7.9 m)',
    '[3/4] replaying b2maps_k0_cut60_gated_extfix at rate 1.0, start-offset 0, playback-duration -1',
    '      settling 8s for the final map publish',
    '      stopping 332403: /usr/bin/python3 /home/lawlite/Desktop/NSKsim/install/nsk_swarm/lib/ns',
    '      stopping 332397: /usr/bin/python3 /opt/ros/jazzy/bin/ros2 run nsk_swarm free_space_rela',
    '[INFO] [1791063711.271248587] [free_space_relay]: 200 scans, 14175/72000 beams filled (19.7%), fill 7.950 m',
    '[4/4] saving map',
    'At time 166.0',
    '- Translation: [-0.000, 0.000, 0.000]',
    '- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]',
    '- Rotation: in RPY (radian) [0.000, -0.000, 0.000]',
    '- Rotation: in RPY (degree) [0.000, -0.000, 0.000]',
    '- Matrix:',
    '  1.000 -0.000  0.000 -0.000',
    '  0.000  1.000  0.000  0.000',
    '      stopping 332342: /home/lawlite/src/slam_toolbox_ws_extfix/install/slam_toolbox/lib/slam',
    '      stopping 332317: /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch /home/lawlite/Desktop/',
    '  grid 122x82 = 10004 cells: 436 occupied, 5872 free, 3696 unknown',
    '  VERIFY OK',
    '  wrote experiments/maps/b2maps_k0_cut60_gated_extfix_robot0.pgm / .yaml',
    '',
    '════════════════════════════════════════════════════════════',
    '  all requested robots mapped and verified',
    '-rw-rw-r-- 1 lawlite lawlite 10018 Oct  4 00:42 /home/lawlite/Desktop/NSKsim/experiments/maps/b2maps_k0_cut60_gated_extfix_robot0.pgm',
]) + '\n'

# experiments/logs/b2maps/b2maps_k4_cut1200_gated_extfix_offline.log:1-39, the
# extfix case of D19: ROM SIGKILLed the relay node (line 20) and exited 0.
ROM_K4_CUT1200_KILLED = '\n'.join([
    'scan acceptance: minimum_travel_distance 0.0, minimum_travel_heading 0.0, minimum_time_interval 0.0; replay --delay 3.0   (DETERMINISTIC=true)',
    "scan queue: scan_queue_size = the segment's own scan count, per robot",
    'SLAM_TOOLBOX_OVERLAY=/home/lawlite/src/slam_toolbox_ws_extfix/install sourced',
    'slam_toolbox library: /home/lawlite/src/slam_toolbox_ws_extfix/install/slam_toolbox/lib/libtoolbox_common.so sha256=f7171cb029990f75 libkartoSlamToolbox.so sha256=b2261dc254de0f58',
    'bag publishes /clock -- replaying without --clock',
    'bag range_max 8 -- relay threshold 7.9',
    '',
    '════════════════════════════════════════════════════════════',
    '  robot_4',
    '════════════════════════════════════════════════════════════',
    '  slam_toolbox library: /home/lawlite/src/slam_toolbox_ws_extfix/install/slam_toolbox/lib/libtoolbox_common.so sha256=f7171cb029990f75 libkartoSlamToolbox.so sha256=b2261dc254de0f58',
    '  scan_queue_size 3151 -- every scan in the segment fits, so none can be evicted',
    '[1/4] starting slam_toolbox (log: experiments/logs/offline_slam_b2maps_k4_cut1200_gated_extfix_robot_4.log)',
    "[2/4] waiting for lifecycle 'active' .",
    '[3/4] starting free_space_relay for robot_4  (threshold 7.9 m)',
    '[3/4] replaying b2maps_k4_cut1200_gated_extfix at rate 1.0, start-offset 0, playback-duration -1',
    '      settling 8s for the final map publish',
    '      stopping 441046: /usr/bin/python3 /home/lawlite/Desktop/NSKsim/install/nsk_swarm/lib/ns',
    '      stopping 441040: /usr/bin/python3 /opt/ros/jazzy/bin/ros2 run nsk_swarm free_space_rela',
    '      SIGKILL 441046: /usr/bin/python3 /home/lawlite/Desktop/NSKsim/install/nsk_swarm/lib/ns',
    '[INFO] [1791076458.678291725] [free_space_relay]: 3000 scans, 273263/1080000 beams filled (25.3%), fill 7.950 m',
    '[4/4] saving map',
    'At time 736.400000000',
    '- Translation: [0.000, -0.000, 0.000]',
    '- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]',
    '- Rotation: in RPY (radian) [0.000, -0.000, 0.000]',
    '- Rotation: in RPY (degree) [0.000, -0.000, 0.000]',
    '- Matrix:',
    '  1.000 -0.000  0.000  0.000',
    '  0.000  1.000  0.000 -0.000',
    '      stopping 440982: /home/lawlite/src/slam_toolbox_ws_extfix/install/slam_toolbox/lib/slam',
    '      stopping 440959: /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch /home/lawlite/Desktop/',
    '  grid 201x201 = 40401 cells: 2172 occupied, 38072 free, 157 unknown',
    '  VERIFY OK',
    '  wrote experiments/maps/b2maps_k4_cut1200_gated_extfix_robot4.pgm / .yaml',
    '',
    '════════════════════════════════════════════════════════════',
    '  all requested robots mapped and verified',
    '-rw-rw-r-- 1 lawlite lawlite 40416 Oct  4 04:24 /home/lawlite/Desktop/NSKsim/experiments/maps/b2maps_k4_cut1200_gated_extfix_robot4.pgm',
]) + '\n'

OVL_LIB_B2 = ('/home/lawlite/src/slam_toolbox_ws_extfix/install/slam_toolbox/lib/'
              'libtoolbox_common.so')

# The four D19 cases (S2 §1.9; IN2:492-496): (file:line, line, what was killed).
RELAY_NODE = '/usr/bin/python3 /home/lawlite/Desktop/NSKsim/install/nsk_swarm/lib/ns'
D19 = [
    ('b2maps_k4_cut1200_gated_extfix_offline.log:20',
     '      SIGKILL 441046: ' + RELAY_NODE, 441046, RELAY_NODE, 'free_space_relay'),
    ('b2maps_k0_cut60_gated_offline.log:17',
     '      SIGKILL 343511: ' + RELAY_NODE, 343511, RELAY_NODE, 'free_space_relay'),
    ('b2maps_k1_cut240_gated_offline.log:17',
     '      SIGKILL 365084: ' + RELAY_NODE, 365084, RELAY_NODE, 'free_space_relay'),
    ('b2maps_k3_cut1200_gated_offline.log:29',
     '      SIGKILL 404988: /opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node --ros-args -r ',
     404988, '/opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node --ros-args -r ',
     'slam_toolbox'),
]

# experiments/logs/offline_slam_b2maps_k1_cut60_gated_extfix_robot_1.log:10,
# the one drop BAT allows: the segment's first scan, at 44.200 (BAT:398-405).
DROP_AT_FIRST = ("[async_slam_toolbox_node-1] [INFO] [1791069228.911923643] "
                 "[slam_toolbox]: Message Filter dropping message: frame "
                 "'robot_1/base_scan' at time 44.200 for reason 'the timestamp "
                 "on the message is earlier than all the data in the transform "
                 "cache'")
# experiments/logs/offline_slam_b2maps_e0t_kp_robot_0.log:8, a queue-full drop.
DROP_QUEUE_FULL = ("[async_slam_toolbox_node-1] [INFO] [1789910216.992398442] "
                   "[slam_toolbox]: Message Filter dropping message: frame "
                   "'robot_0/base_scan' at time 225.000 for reason 'discarding "
                   "message because the queue is full'")

# experiments/logs/offline_mapping_b2maps_k0_cut60_gated_extfix_robot_0.yaml:61-63, 88-90
PARAMS_DET = ('    minimum_travel_distance: 0.0\n'
              '    minimum_travel_heading: 0.0\n'
              '\n'
              '    use_scan_barycenter: true\n'
              '    minimum_time_interval: 0.0\n'
              '    scan_queue_size: 290\n')


def crb_text(min_sim, start=K0_START, verdicts=None):
    """CRB's lines for k0 at `min_sim`: the cut60 log with that cut's numbers."""
    dur = K0_DURATIONS.get(min_sim, '67.389')
    text = (CRB_K0_CUT60
            .replace('at least 60 s of SIM', f'at least {min_sim} s of SIM')
            .replace('command at 54.591 s', f'command at {start} s')
            .replace('--start 54.591 --duration 67.389',
                     f'--start {start} --duration {dur}'))
    for c, v in (verdicts or {}).items():
        text = text.replace(f'  {c}  PASS', f'  {c}  {v}')
    return text


# ──────────────────────────────── names ──────────────────────────────────────

B2_LOGS = 'experiments/logs/b2maps'


@pytest.mark.parametrize('cut', [60, 120, 240, 1200])
def test_names_on_bats_prefix_and_folder_are_b2s_names(cut):
    n = bo.cut_names('b2maps', 0, cut, B2_LOGS)
    assert n == {
        'run': 'b2maps_k0',
        'bagrun': f'b2maps_k0_cut{cut}_gated',
        'cutrun': f'b2maps_k0_cut{cut}_gated_extfix',
        'map_stem': f'b2maps_k0_cut{cut}_gated_extfix_robot0',
        'slamin': f'experiments/logs/b2maps/b2maps_k0_cut{cut}_gated_slamin',
        'pgm': f'experiments/maps/b2maps_k0_cut{cut}_gated_extfix_robot0.pgm',
        'yaml': f'experiments/maps/b2maps_k0_cut{cut}_gated_extfix_robot0.yaml',
        'slam_log': f'experiments/logs/offline_slam_b2maps_k0_cut{cut}_gated_extfix_robot_0.log',
        'params': f'experiments/logs/offline_mapping_b2maps_k0_cut{cut}_gated_extfix_robot_0.yaml',
        'map_to_odom': f'experiments/logs/map_to_odom_b2maps_k0_cut{cut}_gated_extfix_robot_0.txt',
        'check_log': f'experiments/logs/b2maps/b2maps_k0_cut{cut}_gated_check.log',
        'strip_log': f'experiments/logs/b2maps/b2maps_k0_cut{cut}_gated_strip.log',
        'offline_log': f'experiments/logs/b2maps/b2maps_k0_cut{cut}_gated_extfix_offline.log',
        'ref_check_log': 'experiments/logs/b2maps/b2maps_k0_check_ref1200.log',
    }


@pytest.mark.skipif(not os.path.isdir(os.path.join(REPO_ROOT, B2_LOGS, 'b2maps_k0')),
                    reason='B2 corpus absent (gitignored, .gitignore:8-9)')
@pytest.mark.parametrize('cut', [60, 120, 240, 1200])
def test_names_on_bats_prefix_are_files_b2_wrote(cut):
    n = bo.cut_names('b2maps', 0, cut, B2_LOGS)
    for key in ('slamin', 'pgm', 'yaml', 'slam_log', 'params', 'map_to_odom',
                'check_log', 'strip_log', 'offline_log', 'ref_check_log'):
        assert os.path.exists(os.path.join(REPO_ROOT, n[key])), (key, n[key])


def test_names_with_the_test_prefix_and_folder():
    n = bo.cut_names('b3test_b2rebuild', 0, 1200, 'experiments/logs/b3test')
    assert n['slamin'] == 'experiments/logs/b3test/b3test_b2rebuild_k0_cut1200_gated_slamin'
    assert n['pgm'] == 'experiments/maps/b3test_b2rebuild_k0_cut1200_gated_extfix_robot0.pgm'
    assert n['check_log'] == 'experiments/logs/b3test/b3test_b2rebuild_k0_cut1200_gated_check.log'
    assert n['offline_log'] == ('experiments/logs/b3test/'
                                'b3test_b2rebuild_k0_cut1200_gated_extfix_offline.log')
    assert n['slam_log'] == ('experiments/logs/'
                             'offline_slam_b3test_b2rebuild_k0_cut1200_gated_extfix_robot_0.log')
    assert n['ref_check_log'] == 'experiments/logs/b3test/b3test_b2rebuild_k0_check_ref1200.log'
    assert bo.summary_path('b3test_b2rebuild', 0, 'experiments/logs/b3test') == (
        'experiments/logs/b3test/b3test_b2rebuild_k0_build_offline.json')
    assert bo.attempt_logs(n, 2, 'experiments/logs/b3test') == (
        'experiments/logs/b3test/b3test_b2rebuild_k0_cut1200_gated_extfix_offline_attempt2.log',
        'experiments/logs/b3test/b3test_b2rebuild_k0_cut1200_gated_extfix_slam_attempt2.log')


def test_map_stem_is_s2s_example():
    # SPEC_b3_step2.md:182-183
    n = bo.cut_names('b3_room_74_a1', 0, 1200, 'experiments/logs/b3')
    assert n['map_stem'] == 'b3_room_74_a1_k0_cut1200_gated_extfix_robot0'
    assert n['run'] == 'b3_room_74_a1_k0'


@pytest.mark.parametrize('k', range(5))
def test_the_bag_carries_the_gated_name_and_the_replay_the_binary(k):
    for cut in (60, 120, 240, 1200):
        n = bo.cut_names('p', k, cut, 'F')
        for key in ('slamin', 'check_log', 'strip_log'):     # BAT:661-669
            assert '_extfix' not in n[key] and f'cut{cut}_gated' in n[key]
        for key in ('pgm', 'yaml', 'slam_log', 'params', 'map_to_odom', 'offline_log'):
            assert f'_cut{cut}_gated_extfix' in n[key]
        assert n['pgm'].endswith(f'_robot{k}.pgm')
        assert n['slam_log'].endswith(f'_robot_{k}.log')


# ───────────────────────────── the --start check ─────────────────────────────

def test_segment_is_read_from_crbs_line():
    assert bo.parse_segment(CRB_K0_CUT60) == ('54.591', '67.389')


@pytest.mark.parametrize('cut,dur', sorted(K0_DURATIONS.items()))
def test_segment_of_each_k0_cut(cut, dur):
    assert bo.parse_segment(crb_text(cut)) == (K0_START, dur)


def test_segment_missing_or_unreadable():
    with pytest.raises(ValueError, match='printed no --start'):
        bo.parse_segment(CRB_K0_CUT60.replace('    --start 54.591 --duration 67.389\n', ''))
    with pytest.raises(ValueError, match='could not read'):
        bo.parse_segment(CRB_K0_CUT60.replace('--start 54.591', '--start 54'))


def test_reference_is_c4s_line_not_c3s():
    # check.log:41 (C3, 'at bag t=54.59 s') against :49 (C4, strip convention).
    assert bo.parse_ref_start(CRB_K0_CUT60) == '54.591'
    no_c4 = ''.join(ln for ln in CRB_K0_CUT60.splitlines(keepends=True)
                    if 'strip convention' not in ln)
    assert bo.parse_ref_start(no_c4) is None


def test_start_is_compared_as_bat_compares_it():
    assert bo.start_matches('54.591', '54.591')
    assert not bo.start_matches('54.591', '54.592')
    assert not bo.start_matches('54.591', '54.5910')    # strings (BAT:804)


def test_verdicts_are_the_last_cn_lines():
    assert bo.check_verdicts(CRB_K0_CUT60) == dict.fromkeys(('C1', 'C2', 'C3', 'C4'), 'PASS')
    v = bo.check_verdicts(crb_text(60, verdicts={'C3': 'FAIL', 'C4': 'NOT EVALUATED'}))
    assert (v['C3'], v['C4']) == ('FAIL', 'NOT EVALUATED')
    assert bo.check_verdicts('') == dict.fromkeys(('C1', 'C2', 'C3', 'C4'))


# ─────────────────────────────── the hash checks ─────────────────────────────

def make_overlay(root, layout='isolated', content=b'a patched libtoolbox_common.so'):
    os.makedirs(root, exist_ok=True)
    with open(os.path.join(root, 'setup.bash'), 'w') as f:
        f.write('# overlay\n')
    libdir = (os.path.join(root, 'slam_toolbox', 'lib') if layout == 'isolated'
              else os.path.join(root, 'lib'))
    os.makedirs(libdir)
    lib = os.path.join(libdir, 'libtoolbox_common.so')
    with open(lib, 'wb') as f:
        f.write(content)
    return str(root), lib, hashlib.sha256(content).hexdigest()[:16]


def test_rom_library_lines_from_b2s_k0_log():
    libs = bo.rom_libraries(ROM_K0_CUT60)        # lines 4 and 11
    assert libs == [(OVL_LIB_B2, 'f7171cb029990f75', 'b2261dc254de0f58')] * 2
    ok, why = bo.judge_rom_library(libs)
    assert ok and 'sha256=f7171cb029990f75 == EXTFIX_LIB_SHA' in why


def test_rom_library_of_the_upgraded_deb_is_refused():
    libs = bo.rom_libraries(ROM_K0_CUT60.replace('f7171cb029990f75', 'd58bd64e1141e1e4'))
    ok, why = bo.judge_rom_library(libs)
    assert not ok and 'd58bd64e1141e1e4' in why and '2026-10-08 upgrade' in why


def test_rom_library_lines_must_agree():
    lines = ROM_K0_CUT60.splitlines()
    lines[10] = lines[10].replace('b2261dc254de0f58', '0123456789abcdef')
    ok, why = bo.judge_rom_library(bo.rom_libraries('\n'.join(lines)))
    assert not ok and 'disagree' in why


def test_rom_library_line_missing():
    text = ''.join(ln for ln in ROM_K0_CUT60.splitlines(keepends=True)
                   if 'slam_toolbox library:' not in ln)
    ok, why = bo.judge_rom_library(bo.rom_libraries(text))
    assert not ok and 'printed no' in why


@pytest.mark.parametrize('layout', ['isolated', 'merged'])
def test_overlay_check_accepts_the_pinned_hash(tmp_path, layout):
    ovl, lib, sha = make_overlay(tmp_path / 'ovl', layout)
    assert bo.check_overlay({'SLAM_TOOLBOX_OVERLAY': ovl}, expected=sha) == (ovl, lib, sha)


def test_overlay_check_refuses_any_other_build(tmp_path):
    ovl, _lib, sha = make_overlay(tmp_path / 'ovl')
    with pytest.raises(bo.Fatal, match=f'sha256={sha} \\(a build this script has never seen\\)'):
        bo.check_overlay({'SLAM_TOOLBOX_OVERLAY': ovl})      # EXTFIX_LIB_SHA


def test_overlay_check_refusals(tmp_path):
    with pytest.raises(bo.Fatal, match='SLAM_TOOLBOX_OVERLAY set in the environment'):
        bo.check_overlay({})
    empty = tmp_path / 'empty'
    empty.mkdir()
    with pytest.raises(bo.Fatal, match='has no setup.bash'):
        bo.check_overlay({'SLAM_TOOLBOX_OVERLAY': str(empty)})
    (empty / 'setup.bash').write_text('')
    with pytest.raises(bo.Fatal, match='no libtoolbox_common.so'):
        bo.check_overlay({'SLAM_TOOLBOX_OVERLAY': str(empty)})


def test_the_pinned_and_refused_hashes():
    assert bo.EXTFIX_LIB_SHA == 'f7171cb029990f75'                     # BAT:146
    assert 'installed deb' in bo.describe_sha('991de233df7137bc')       # BAT:588
    assert 'UNPATCHED' in bo.describe_sha('5718fbe8c08b0e73')           # BAT:589
    assert '2026-10-08' in bo.describe_sha('d58bd64e1141e1e4')          # S2 §1.11


# ─────────────────────── the gates, and killed processes ─────────────────────

def test_no_drop_passes():
    assert bo.drop_lines('[INFO] something\n[INFO] else\n') == []
    assert bo.judge_drops([], None) == (True, 'no scan was dropped')


def test_one_drop_at_the_first_scan_passes():
    lines = bo.drop_lines('[INFO] up\n' + DROP_AT_FIRST + '\n[INFO] down\n')
    assert lines == [DROP_AT_FIRST]
    ok, why = bo.judge_drops(lines, '44.200')
    assert ok and why == "1 drop, at the segment's first scan (44.200 s) -- structural, allowed"
    assert bo.judge_drops(lines, '44.2005')[0]          # within 1 ms (BAT:454)
    assert not bo.judge_drops(lines, '44.400')[0]       # the next scan but one


def test_a_drop_after_the_first_scan_fails():
    ok, why = bo.judge_drops([DROP_QUEUE_FULL], '106.000')
    assert not ok and "1 of them NOT at the segment's first scan" in why and 'sim 225.000' in why


def test_two_drops_both_at_the_first_scan_fail():
    ok, why = bo.judge_drops([DROP_AT_FIRST, DROP_AT_FIRST], '44.200')
    assert not ok and 'tf2 does not do' in why


def test_a_first_scan_that_cannot_be_read_fails():
    ok, why = bo.judge_drops([DROP_AT_FIRST], '', 'Traceback: no such bag')
    assert not ok and 'could not be read' in why and 'no such bag' in why


def test_a_drop_line_without_its_time_fails():
    line = DROP_AT_FIRST.replace(' at time 44.200', '')
    ok, why = bo.judge_drops([line], '44.200')
    assert not ok and "readable 'at time'" in why


@pytest.mark.parametrize('where,line,pid,cmd,kind', D19, ids=[d[0] for d in D19])
def test_each_d19_kill_is_found(where, line, pid, cmd, kind):
    assert bo.killed_processes(line + '\n') == [{'pid': pid, 'cmd': cmd, 'kind': kind}]


def test_a_full_log_with_a_kill_and_one_without():
    assert [k['pid'] for k in bo.killed_processes(ROM_K4_CUT1200_KILLED)] == [441046]
    # 'stopping' lines (k0 cut60 extfix, lines 18-19 and 30-31) are not kills.
    assert bo.killed_processes(ROM_K0_CUT60) == []


def test_params_variant():
    assert bo.map_variant(PARAMS_DET) == 'det'
    assert bo.map_variant(PARAMS_DET.replace('    scan_queue_size: 290\n', '')) == 'det/q1'
    assert bo.map_variant(PARAMS_DET.replace('distance: 0.0', 'distance: 0.1')) == 'base'
    assert bo.map_variant('') == '?'
    assert bo.map_variant(None) == '?'


def test_pgrep_output():
    out = ('4242 /usr/bin/python3 /x/nsk_swarm/lib/nsk_swarm/free_space_relay --ros-args\n'
           '4300 /opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node\n')
    assert bo.parse_pgrep(out) == [
        (4242, '/usr/bin/python3 /x/nsk_swarm/lib/nsk_swarm/free_space_relay --ros-args'),
        (4300, '/opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node')]
    assert bo.parse_pgrep('') == []


def write_pgm(path, occ=60, free=300, unk=40):
    px = bytes([0] * occ + [254] * free + [205] * unk)
    with open(path, 'wb') as f:
        f.write(b'P5\n# CREATOR: test\n20 20\n255\n' + px)


def test_pgm_counts(tmp_path):
    write_pgm(tmp_path / 'm.pgm')
    assert bo.pgm_counts(str(tmp_path / 'm.pgm')) == (60, 300, 40)


# ───────────────────────────── the arguments ─────────────────────────────────

def test_arguments():
    good = os.path.join(REPO_ROOT, 'experiments', 'logs', 'b3test')
    argv = ['build_offline.py', '--prefix', 'b3test_b2rebuild']
    assert bo.argument_problems(0, 'b3test_b2rebuild', good, argv) == []
    assert bo.argument_problems(4, 'b3_room_74_a1', good, argv) == []
    assert 'robot id' in bo.argument_problems(5, 'p', good, argv)[0]
    for bad in ('', '_p', 'p_', 'p__q', 'p-q', 'p q'):
        assert bo.argument_problems(0, bad, good, argv), bad
    for folder in (os.path.join(REPO_ROOT, 'experiments', 'maps'),
                   os.path.join(REPO_ROOT, 'experiments', 'logs')):
        assert 'not inside experiments/logs/' in bo.argument_problems(0, 'p', folder, argv)[0]
    # The overlay on a command line would stop ROM at its preflight (ROM:475).
    probs = bo.argument_problems(
        0, 'p', good, argv + ['--bag', '/home/x/slam_toolbox_ws_extfix/install'])
    assert len(probs) == 1 and 'ROM:475' in probs[0]


# ───────────────── Proc itself, on bash and python3 (no ROS) ─────────────────

def test_proc_runs_a_step_to_its_log_and_the_batch_log(tmp_path):
    stream = io.StringIO()
    out = bo.Out(stream, str(tmp_path / 'batch.log'))
    rc, text = bo.Proc(out).run(['bash', '-c', 'echo one; echo two >&2; exit 3'],
                                str(tmp_path / 'step.log'), shown='the step')
    out.close()
    assert rc == 3 and sorted(text.splitlines()) == ['one', 'two']
    assert (tmp_path / 'step.log').read_text() == text
    batch = (tmp_path / 'batch.log').read_text()
    assert '  + the step\n' in batch and batch.endswith(text) and stream.getvalue() == batch


def test_proc_tells_a_live_process_from_a_gone_or_recycled_one():
    import subprocess
    proc = bo.Proc(bo.Out(io.StringIO()))
    child = subprocess.Popen(['python3', '-c', 'import time; time.sleep(30)'])
    try:
        ident = proc.identity(child.pid)
        assert ident and proc.alive(child.pid, ident)
        assert not proc.alive(child.pid, ident + '0')       # another process, same PID
        assert not proc.alive(child.pid, None)
        proc.signal(child.pid, signal.SIGTERM)
        child.wait(timeout=10)
        assert not proc.alive(child.pid, ident)
        assert proc.identity(child.pid) is None
    finally:
        if child.poll() is None:
            child.kill()


def test_proc_pgrep_does_not_find_itself():
    found = bo.Proc(bo.Out(io.StringIO())).pgrep()
    assert not any('pgrep' in cmd for _pid, cmd in found)     # BAT:188-191


# ───────────────── the driver, on FakeProc (no process is started) ───────────

LEAK_CMD = ('/usr/bin/python3 /home/lawlite/Desktop/NSKsim/install/nsk_swarm/lib/'
            'nsk_swarm/free_space_relay --ros-args -p robot_id:=0')


class FakeProc:
    """Stands in for build_offline.Proc. Each ROM call takes the next outcome
    listed for its cut ('ok' when none is left):

      ok             the map, B2's k0 cut60 log, no drop, nothing left behind
      killed         as ok, but ROM's log is B2's k4 cut1200 one: a SIGKILL
      exit1          ROM exits 1 after printing its library, and no map
      stray_drop     as ok, with a queue-full drop past the first scan
      wronglib       as ok, but ROM loaded the upgraded deb
      base           as ok, but the params file is not 'det'
      leak           as ok, and a relay is left behind that obeys SIGTERM
      leak_brief     ... that is on its way out: gone by the third look
      leak_stubborn  ... that ignores SIGTERM and dies on SIGKILL
      leak_immortal  ... that survives SIGKILL
      interrupt      Ctrl-C arrives during ROM
      terminate      SIGTERM arrives during ROM
    """

    def __init__(self, maps, slamlogs, lib_sha, rom=None, starts=None,
                 crb_verdicts=None, procs=None, first_stamp='44.200'):
        self.maps, self.slamlogs, self.lib_sha = maps, slamlogs, lib_sha
        self.rom = {c: list(v) for c, v in (rom or {}).items()}
        self.starts = starts or {}
        self.crb_verdicts = crb_verdicts or {}
        self.procs = procs or {}
        self.first_stamp = first_stamp
        self.calls = []
        self.slept = 0.0

    def which(self, name):
        return f'/usr/bin/{name}'

    def capture(self, argv, env=None):
        self.calls.append(('capture', list(argv)))
        if argv[0] == 'git':
            return 0, ('ad2b7f4\n' if 'rev-parse' in argv else ''), ''
        if argv[:2] == ['python3', '-c']:
            return 0, '', ''
        if argv[:3] == ['ros2', 'pkg', 'executables']:
            return 0, 'nsk_swarm free_space_relay\n', ''
        if argv[:3] == ['ros2', 'pkg', 'prefix']:
            return 0, '/repo/install/nsk_swarm\n', ''
        if len(argv) > 1 and argv[1] == bo.SCAN_FACTS:
            return 0, self.first_stamp + '\n', ''
        raise AssertionError(f'unexpected command {argv}')

    def run(self, argv, log_path, env=None, shown=None):
        self.calls.append(('run', list(argv), log_path, dict(env) if env else None))
        script = argv[1]
        if script == bo.CHECK:
            cut = int(argv[argv.index('--min-sim') + 1])
            text = crb_text(cut, self.starts.get(cut, K0_START), self.crb_verdicts.get(cut))
            rc = 0 if set(bo.check_verdicts(text).values()) == {'PASS'} else 1
        elif script == bo.STRIP:
            os.makedirs(argv[3])
            with open(os.path.join(argv[3], 'metadata.yaml'), 'w') as f:
                f.write('rosbag2_bagfile_information: {}\n')
            rc, text = 0, 'done\n'
        elif script == bo.OFFLINE:
            rc, text = self.rom_build(argv, env)
        else:
            raise AssertionError(f'unexpected step {argv}')
        with open(log_path, 'w') as f:
            f.write(text)
        return rc, text

    def rom_build(self, argv, env):
        k, run = int(argv[2]), env['RUN']
        cut = int(re.search(r'_cut(\d+)_', run).group(1))
        outcome = self.rom[cut].pop(0) if self.rom.get(cut) else 'ok'
        if outcome == 'interrupt':
            raise KeyboardInterrupt
        if outcome == 'terminate':
            raise bo.Terminated
        stem = os.path.join(self.maps, f'{run}_robot{k}')
        for ext in ('pgm', 'yaml'):                     # ROM:620
            if os.path.exists(f'{stem}.{ext}'):
                os.remove(f'{stem}.{ext}')
        sha = 'd58bd64e1141e1e4' if outcome == 'wronglib' else self.lib_sha
        source = ROM_K4_CUT1200_KILLED if outcome == 'killed' else ROM_K0_CUT60
        text = source.replace(bo.EXTFIX_LIB_SHA, sha)
        params = PARAMS_DET.replace('distance: 0.0', 'distance: 0.1') if outcome == 'base' else PARAMS_DET
        with open(os.path.join(self.slamlogs, f'offline_mapping_{run}_robot_{k}.yaml'), 'w') as f:
            f.write(params)
        if outcome == 'exit1':
            return 1, ''.join(text.splitlines(keepends=True)[:6]) + '\nFATAL: kill these first\n'
        with open(os.path.join(self.slamlogs, f'offline_slam_{run}_robot_{k}.log'), 'w') as f:
            f.write('[INFO] registered\n')
            if outcome == 'stray_drop':
                f.write(DROP_QUEUE_FULL + '\n')
        write_pgm(f'{stem}.pgm')
        with open(f'{stem}.yaml', 'w') as f:
            f.write(f'image: {os.path.basename(stem)}.pgm\nmode: trinary\n')
        dies = {'leak': {signal.SIGTERM}, 'leak_brief': set(),
                'leak_stubborn': {signal.SIGKILL}, 'leak_immortal': set()}
        if outcome in dies:
            self.procs[5000] = {'cmd': LEAK_CMD, 'alive': True, 'dies_on': dies[outcome],
                                'ttl': 2 if outcome == 'leak_brief' else None}
        return 0, text

    def pgrep(self):
        self.calls.append(('pgrep',))
        found = []
        for pid, p in sorted(self.procs.items()):
            if not p['alive']:
                continue
            if p.get('ttl') is not None:
                if p['ttl'] <= 0:
                    p['alive'] = False
                    continue
                p['ttl'] -= 1
            found.append((pid, p['cmd']))
        return found

    def identity(self, pid):
        p = self.procs.get(pid)
        return f'start-{pid}' if p and p['alive'] else None

    def alive(self, pid, ident):
        p = self.procs.get(pid)
        return bool(p and p['alive'] and ident == f'start-{pid}')

    def signal(self, pid, sig):
        self.calls.append(('signal', pid, sig))
        p = self.procs.get(pid)
        if p and sig in p['dies_on']:
            p['alive'] = False

    def sleep(self, seconds):
        self.slept += seconds


@pytest.fixture
def rig(tmp_path):
    def make(environ=None, expected_sha=None, **fake_kw):
        ovl, _lib, sha = make_overlay(tmp_path / 'overlay')
        bag = tmp_path / 'raw' / 'b2maps_k0'
        bag.mkdir(parents=True)
        (bag / 'metadata.yaml').write_text('rosbag2_bagfile_information: {}\n')
        folder = tmp_path / 'logs' / 'b3test'
        folder.mkdir(parents=True)
        maps, slamlogs = tmp_path / 'maps', tmp_path / 'slamlogs'
        maps.mkdir()
        slamlogs.mkdir()
        fake = FakeProc(str(maps), str(slamlogs), sha, **fake_kw)
        stream = io.StringIO()
        env = {'SLAM_TOOLBOX_OVERLAY': ovl, 'PATH': '/usr/bin'}
        env.update(environ or {})
        builder = bo.Builder(str(bag), 0, 'b3test_b2rebuild', str(folder), fake,
                             bo.Out(stream), environ=env, mapdir=str(maps),
                             slamlogs=str(slamlogs),
                             expected_lib_sha=expected_sha or sha)
        return SimpleNamespace(builder=builder, fake=fake, stream=stream, bag=str(bag),
                               folder=str(folder), overlay=ovl, sha=sha)
    return make


def runs(fake, script=None):
    return [c for c in fake.calls if c[0] == 'run' and (script is None or c[1][1] == script)]


def roms_of(r, cut):
    return [c for c in runs(r.fake, bo.OFFLINE)
            if c[3]['RUN'] == r.builder.names[cut]['cutrun']]


def strips_of(r, cut):
    return [c for c in runs(r.fake, bo.STRIP) if c[1][3] == r.builder.names[cut]['slamin']]


def summary(r):
    with open(r.builder.summary_file) as f:
        return json.load(f)


def summary_cut(r, cut):
    return next(c for c in summary(r)['cuts'] if c['cut'] == cut)


def test_four_cuts_built_in_bats_order_with_bats_arguments(rig):
    r = rig()
    assert bo.execute(r.builder) == bo.EXIT_OK == 0
    names = r.builder.names
    scripts = [os.path.basename(c[1][1]) for c in runs(r.fake)]
    assert scripts == (['check_run_bag.py', 'check_run_bag.py',
                        'strip_bag_for_offline_slam.py', 'run_offline_maps.sh']
                       + ['check_run_bag.py', 'strip_bag_for_offline_slam.py',
                          'run_offline_maps.sh'] * 3)
    # CRB at each cut, and once more at 1200 for the reference (BAT:756-757, :792-793).
    checks = runs(r.fake, bo.CHECK)
    assert [c[1][-1] for c in checks] == ['60', '1200', '120', '240', '1200']
    assert checks[0][1] == ['python3', bo.CHECK, '--bag', r.bag, '--robot', '0',
                            '--spawn-rev', '08617b2', '--min-sim', '60']
    assert [c[2] for c in checks] == [names[60]['check_log'], names[60]['ref_check_log'],
                                      names[120]['check_log'], names[240]['check_log'],
                                      names[1200]['check_log']]
    for cut, call in zip(bo.CUTS, runs(r.fake, bo.STRIP)):      # BAT:857-858
        n = names[cut]
        assert call[1] == ['python3', bo.STRIP, r.bag, n['slamin'], '--start', K0_START,
                           '--duration', K0_DURATIONS[cut], '--travel-gate', '0']
        assert call[2] == n['strip_log']
    for cut, call in zip(bo.CUTS, runs(r.fake, bo.OFFLINE)):    # BAT:869-871
        n = names[cut]
        assert call[1] == ['bash', bo.OFFLINE, '0'] and call[2] == n['offline_log']
        env = call[3]
        assert {v: env[v] for v in ('SLAM_TOOLBOX_OVERLAY', 'BAG', 'RUN', 'SCAN_MATCHING',
                                    'FREE_SPACE_RELAY', 'DETERMINISTIC')} == {
            'SLAM_TOOLBOX_OVERLAY': r.overlay, 'BAG': n['slamin'], 'RUN': n['cutrun'],
            'SCAN_MATCHING': 'false', 'FREE_SPACE_RELAY': 'true', 'DETERMINISTIC': 'true'}
    # The overlay is in the environment and in no argv (BAT:93-101; ROM:475).
    for call in runs(r.fake):
        assert not any('slam_toolbox' in a or r.overlay in a for a in call[1])

    s = summary(r)
    assert (s['status'], s['exit_code'], s['run']) == ('ok', 0, 'b3test_b2rebuild_k0')
    assert s['reference_start'] == K0_START
    assert s['reference_source'] == names[60]['ref_check_log']
    assert s['overlay']['sha256_16'] == r.sha
    assert [c['cut'] for c in s['cuts']] == [60, 120, 240, 1200]
    for c in s['cuts']:
        n = names[c['cut']]
        assert c['status'] == 'built'
        assert (c['start'], c['duration']) == (K0_START, K0_DURATIONS[c['cut']])
        assert c['map'] == {'pgm': n['pgm'], 'yaml': n['yaml']}
        assert c['check']['verdicts'] == dict.fromkeys(('C1', 'C2', 'C3', 'C4'), 'PASS')
        assert c['library'] == {'path': OVL_LIB_B2, 'sha256_16': r.sha,
                                'karto_sha256_16': 'b2261dc254de0f58'}
        g = c['gates']
        assert (g['drops'], g['drop_gate'], g['leftovers'], g['leftover_gate']) == (0, 'pass', 0, 'pass')
        assert c['grid'] == {'occupied': 60, 'free': 300, 'unknown': 40}
        assert [a['ok'] for a in c['attempts']] == [True]
    assert r.fake.slept == 0.0
    # No drop, so the stripped bag is never opened for its first stamp (BAT:430-431).
    assert not any(x[0] == 'capture' and x[1][1:2] == [bo.SCAN_FACTS] for x in r.fake.calls)


def test_one_drop_at_the_first_scan_reads_the_stripped_bag(rig, monkeypatch):
    r = rig()
    orig = r.fake.rom_build

    def with_first_drop(argv, env):
        rc, text = orig(argv, env)
        log = os.path.join(r.fake.slamlogs, f"offline_slam_{env['RUN']}_robot_0.log")
        with open(log, 'a') as f:
            f.write(DROP_AT_FIRST + '\n')
        return rc, text
    monkeypatch.setattr(r.fake, 'rom_build', with_first_drop)
    assert bo.execute(r.builder) == 0
    facts = [c[1] for c in r.fake.calls if c[0] == 'capture' and c[1][1] == bo.SCAN_FACTS]
    assert facts[0] == ['python3', bo.SCAN_FACTS, r.builder.names[60]['slamin'], '0',
                        '--first-stamp']                       # BAT:434
    assert summary_cut(r, 60)['gates']['drop_reason'].startswith('1 drop, at the segment')


def test_a_sigkilled_relay_is_a_failed_build_redone_from_the_same_bag(rig):
    r = rig(rom={120: ['killed', 'ok']})
    assert bo.execute(r.builder) == 0
    n = r.builder.names[120]
    assert len(strips_of(r, 120)) == 1
    assert [c[3]['BAG'] for c in roms_of(r, 120)] == [n['slamin'], n['slamin']]
    c = summary_cut(r, 120)
    assert c['status'] == 'built'
    assert [a['ok'] for a in c['attempts']] == [False, True]
    first = c['attempts'][0]
    assert first['killed'] == [{'pid': 441046, 'cmd': RELAY_NODE, 'kind': 'free_space_relay'}]
    assert first['reasons'] == ['run_offline_maps.sh SIGKILLed free_space_relay (pid 441046)']
    offline, slam = bo.attempt_logs(n, 1, r.folder)
    assert first['preserved_logs'] == [offline, slam]
    with open(offline) as f:
        assert 'SIGKILL 441046' in f.read()
    with open(n['offline_log']) as f:
        assert 'SIGKILL' not in f.read()        # BAT's name holds the build that stood


def test_a_third_build_that_passes_is_kept(rig):
    r = rig(rom={60: ['exit1', 'stray_drop', 'ok']})
    assert bo.execute(r.builder) == 0
    c = summary_cut(r, 60)
    assert [a['ok'] for a in c['attempts']] == [False, False, True]
    assert c['attempts'][0]['reasons'] == ['run_offline_maps.sh exited 1']
    assert "NOT at the segment's first scan" in c['attempts'][1]['reasons'][0]
    assert len(strips_of(r, 60)) == 1 and len(roms_of(r, 60)) == 3


def test_three_failed_builds_stop_the_run_with_exit_3(rig):
    r = rig(rom={240: ['killed', 'exit1', 'stray_drop']})
    assert bo.execute(r.builder) == bo.EXIT_THREE_FAILURES == 3
    assert len(strips_of(r, 240)) == 1 and len(roms_of(r, 240)) == 3
    assert [c[1][-1] for c in runs(r.fake, bo.CHECK)] == ['60', '1200', '120', '240']
    s = summary(r)
    assert (s['status'], s['exit_code']) == ('three_failures', 3)
    assert 'chat ruling' in s['message'] and 'X2' in s['message']
    c = s['cuts'][-1]
    assert (c['cut'], c['status'], len(c['attempts'])) == (240, 'failed', 3)
    assert 'STOPPED FOR A CHAT RULING' in r.stream.getvalue()


def test_a_leftover_fails_the_gate_and_is_stopped_before_the_redo(rig):
    r = rig(rom={60: ['leak', 'ok']})
    assert bo.execute(r.builder) == 0
    c = summary_cut(r, 60)
    first = c['attempts'][0]
    assert first['reasons'] == ['1 free_space_relay/slam_toolbox process(es) left behind']
    assert first['gates']['leftover_list'] == [{'pid': 5000, 'cmd': LEAK_CMD}]
    calls = r.fake.calls
    rom_at = [i for i, x in enumerate(calls) if x[0] == 'run' and x[1][1] == bo.OFFLINE]
    sig_at = [i for i, x in enumerate(calls) if x[0] == 'signal']
    assert [calls[i][1:] for i in sig_at] == [(5000, signal.SIGTERM)]
    assert rom_at[0] < sig_at[0] < rom_at[1]
    assert c['leftovers_stopped'] == [{'before_build': 2,
                                       'found': [{'pid': 5000, 'cmd': LEAK_CMD}],
                                       'sigterm': [5000], 'sigkill': [], 'survivors': []}]
    assert r.fake.slept == 5 * 2.0                    # five looks, 2 s apart (BAT:910-913)


def test_a_leftover_on_its_way_out_is_not_one(rig):
    r = rig(rom={60: ['leak_brief']})
    assert bo.execute(r.builder) == 0
    assert [a['ok'] for a in summary_cut(r, 60)['attempts']] == [True]
    assert r.fake.slept == 2 * 2.0                    # gone at the third look (BAT:906-914)


def test_a_leftover_deaf_to_sigterm_is_sigkilled_30_s_later(rig):
    r = rig(rom={60: ['leak_stubborn', 'ok']})
    assert bo.execute(r.builder) == 0
    sigs = [x[1:] for x in r.fake.calls if x[0] == 'signal']
    assert sigs == [(5000, signal.SIGTERM), (5000, signal.SIGKILL)]
    assert r.fake.slept == 5 * 2.0 + 30.0             # A2; S2 §1.7
    assert summary_cut(r, 60)['leftovers_stopped'][0]['sigkill'] == [5000]


def test_a_leftover_that_survives_sigkill_stops_the_run_with_exit_4(rig):
    r = rig(rom={60: ['leak_immortal']})
    assert bo.execute(r.builder) == bo.EXIT_LEFTOVER_SURVIVED == 4
    assert len(roms_of(r, 60)) == 1
    s = summary(r)
    assert (s['status'], s['exit_code']) == ('leftover_survived', 4)
    assert 'chat ruling' in s['message'] and 'A2' in s['message']
    assert s['cuts'][0]['leftovers_stopped'][0]['survivors'] == [{'pid': 5000, 'cmd': LEAK_CMD}]
    assert s['cuts'][0]['status'] == 'stopped'
    assert r.fake.slept == 5 * 2.0 + 30.0 + 5.0


def test_a_start_that_moves_stops_the_run(rig):
    r = rig(starts={120: '54.592'})
    assert bo.execute(r.builder) == bo.EXIT_FATAL == 1
    assert len(runs(r.fake, bo.STRIP)) == 1 and strips_of(r, 120) == []
    s = summary(r)
    assert s['status'] == 'stopped' and s['cuts'][-1]['status'] == 'stopped'
    assert '--start 54.592 but --min-sim 1200 gives 54.591' in s['message']


def test_the_reference_is_the_run_at_min_sim_1200(rig):
    r = rig(starts={1200: '54.600'})
    assert bo.execute(r.builder) == 1
    assert runs(r.fake, bo.STRIP) == []
    assert '--start 54.591 but --min-sim 1200 gives 54.600' in summary(r)['message']


def test_a_crb_check_that_fails_stops_the_run(rig):
    r = rig(crb_verdicts={60: {'C2': 'FAIL'}})
    assert bo.execute(r.builder) == 1
    assert runs(r.fake, bo.STRIP) == []
    assert 'C2 is FAIL, not PASS' in summary(r)['message']


def test_the_wrong_library_after_a_build_stops_the_run(rig):
    r = rig(rom={60: ['wronglib']})
    assert bo.execute(r.builder) == 1
    assert len(roms_of(r, 60)) == 1                   # not redone: same binary again
    assert 'd58bd64e1141e1e4' in summary(r)['message']


def test_a_params_file_that_is_not_det_stops_the_run(rig):
    r = rig(rom={60: ['base']})
    assert bo.execute(r.builder) == 1
    assert "params file reads 'base', not 'det'" in summary(r)['message']


def test_an_existing_output_is_refused_before_anything_runs(rig):
    r = rig()
    with open(r.builder.names[240]['pgm'], 'w') as f:
        f.write('B2 map\n')
    assert bo.execute(r.builder) == 1
    assert runs(r.fake, None) == []
    assert not os.path.exists(r.builder.summary_file)
    assert r.builder.names[240]['pgm'] in r.stream.getvalue()


@pytest.mark.parametrize('var', ['RATE', 'SCAN_QUEUE_SIZE', 'BAG_RANGE_MAX', 'DUR_0', 'START_0'])
def test_a_rom_setting_in_the_environment_is_refused(rig, var):
    r = rig(environ={var: '2'})
    assert bo.execute(r.builder) == 1
    assert runs(r.fake) == [] and f'{var}=2' in r.stream.getvalue()


def test_another_robots_window_is_not_a_setting_of_this_one(rig):
    r = rig(environ={'DUR_3': '100'})
    assert bo.execute(r.builder) == 0


def test_a_leftover_at_the_start_is_refused_and_not_killed(rig):
    r = rig(procs={77: {'cmd': LEAK_CMD, 'alive': True, 'dies_on': {signal.SIGTERM}}})
    assert bo.execute(r.builder) == 1
    assert runs(r.fake) == [] and not any(x[0] == 'signal' for x in r.fake.calls)
    assert 'already running' in r.stream.getvalue()


def test_an_overlay_of_another_build_is_refused_before_anything_runs(rig):
    r = rig(expected_sha=bo.EXTFIX_LIB_SHA)
    assert bo.execute(r.builder) == 1
    assert runs(r.fake) == [] and 'never seen' in r.stream.getvalue()


def test_the_dry_run_builds_nothing(rig):
    r = rig()
    assert bo.execute(r.builder, dry_run=True) == 0
    assert runs(r.fake) == [] and not os.path.exists(r.builder.summary_file)
    out = r.stream.getvalue()
    for cut in bo.CUTS:
        assert r.builder.names[cut]['slamin'] in out and r.builder.names[cut]['pgm'] in out


@pytest.mark.parametrize('outcome,code,status', [('interrupt', 130, 'interrupted'),
                                                 ('terminate', 143, 'terminated')])
def test_a_signal_during_a_build_is_recorded(rig, outcome, code, status):
    r = rig(rom={120: [outcome]})
    assert bo.execute(r.builder) == code
    s = summary(r)
    assert (s['status'], s['exit_code']) == (status, code)
    assert [c['status'] for c in s['cuts']] == ['built', 'running']


# ───────── P§8: a missing script stops the preflight (BOF:730-733) ───────────
#
# experiments/logs/splice/step2_b_plan.md §8, built in b2.

@pytest.mark.parametrize('name', ['CHECK', 'STRIP', 'OFFLINE', 'SCAN_FACTS'])
def test_a_missing_script_stops_the_preflight(name, rig, monkeypatch):
    missing = f'experiments/slam/no_such_{name.lower()}.py'
    assert not os.path.exists(os.path.join(REPO_ROOT, missing))
    monkeypatch.setattr(bo, name, missing)
    r = rig()
    assert bo.execute(r.builder) == bo.EXIT_FATAL == 1
    assert f'\nFAILED: missing script: {missing}\n' in r.stream.getvalue()
    assert runs(r.fake) == []
    assert not os.path.exists(r.builder.summary_file)


# ───── a generated room's world (SPEC_b3_step2 v1.1, amendment 1, ruling 1.8) ─
#
# b2. --world-path loads the room's pair before anything runs, goes to CRB in
# place of --spawn-rev 08617b2, and gives the summary spawn_rev null and a room
# block. Without it, CRB's argv and the summary are today's:
# test_four_cuts_built_in_bats_order_with_bats_arguments above, unchanged, and
# the first test below.

bov = sys.modules[bo.room_from_args.__module__]      # the BO build_offline imported
RKS_REL = 'worlds/gen/room_knowledge.sdf'
TRK_REL = 'worlds/gen/room_knowledge.truth.json'
SUMMARY_KEYS = ['tool', 'spec', 'started_utc', 'finished_utc', 'repo_head', 'bag',
                'robot', 'prefix', 'folder', 'run', 'batch_log', 'settings',
                'overlay', 'reference_start', 'reference_source', 'status',
                'exit_code', 'message', 'cuts']


def file_sha256(rel):
    with open(os.path.join(REPO_ROOT, rel), 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def knowledge_room():
    """room_knowledge's pair as main() hands it to Builder: repo-relative paths."""
    from pathlib import Path
    room = bov.load_room(os.path.join(REPO_ROOT, RKS_REL))
    return room._replace(world=Path(RKS_REL), truth=Path(TRK_REL))


def test_without_a_world_crb_argv_and_the_summary_are_todays(rig):
    r = rig()
    assert r.builder.room is None
    assert bo.execute(r.builder) == 0
    checks = runs(r.fake, bo.CHECK)
    assert len(checks) == 5
    for call in checks:
        assert call[1][4:8] == ['--robot', '0', '--spawn-rev', '08617b2']
        assert '--world-path' not in call[1]
    s = summary(r)
    assert list(s) == SUMMARY_KEYS
    assert s['settings']['spawn_rev'] == '08617b2'
    assert '  spawn-rev      08617b2 (fixed, BAT:118)\n' in r.stream.getvalue()


def test_with_a_world_crb_gets_it_in_place_of_the_spawn_rev(rig):
    r = rig()
    r.builder.room = room = knowledge_room()
    assert bo.execute(r.builder) == 0
    checks = runs(r.fake, bo.CHECK)
    assert [c[1][-1] for c in checks] == ['60', '1200', '120', '240', '1200']
    assert checks[0][1] == ['python3', bo.CHECK, '--bag', r.bag, '--robot', '0',
                            '--world-path', RKS_REL, '--min-sim', '60']
    for call in checks:
        assert call[1][4:8] == ['--robot', '0', '--world-path', RKS_REL]
        assert '--spawn-rev' not in call[1] and bo.SPAWN_REV not in call[1]
    s = summary(r)
    assert list(s) == SUMMARY_KEYS[:12] + ['room'] + SUMMARY_KEYS[12:]
    assert s['settings']['spawn_rev'] is None
    assert s['room'] == {'world': RKS_REL, 'world_sha256': file_sha256(RKS_REL),
                         'truth': TRK_REL, 'truth_sha256': file_sha256(TRK_REL)}
    assert (s['status'], s['exit_code']) == ('ok', 0)
    out = r.stream.getvalue()
    assert '  spawn-rev ' not in out
    assert f'  world          {RKS_REL} (sha256 {file_sha256(RKS_REL)[:16]})\n' in out
    assert f'  spawns         {room.source()}; CRB gets --world-path' in out


@pytest.fixture
def main_rig(tmp_path, monkeypatch):
    """main() with everything after its own checks stubbed: nothing is run,
    created, opened or changed into. Records what reached Builder."""
    seen = {}

    class FakeOut:
        def __init__(self, stream=None, log_path=None):
            seen['batch_log'] = log_path

        def say(self, text=''):
            pass

        def close(self):
            pass

    class FakeBuilder:
        def __init__(self, bag, robot, prefix, folder, proc, out, **kw):
            seen['builder'] = dict(bag=bag, robot=robot, prefix=prefix,
                                   folder=folder, **kw)

    monkeypatch.setattr(bo.os, 'chdir', lambda p: seen.setdefault('chdir', []).append(p))
    monkeypatch.setattr(bo.os, 'makedirs',
                        lambda p, exist_ok=False: seen.setdefault('makedirs', []).append(p))
    monkeypatch.setattr(bo, 'Out', FakeOut)
    monkeypatch.setattr(bo, 'Proc', lambda out: None)
    monkeypatch.setattr(bo, 'Builder', FakeBuilder)
    monkeypatch.setattr(bo, 'execute', lambda builder, dry_run=False: 0)
    monkeypatch.setattr(bo.signal, 'signal', lambda *a: None)
    bag = tmp_path / 'b2maps_k0'
    bag.mkdir()
    base = ['--bag', str(bag), '--robot', '0', '--prefix', 'b3test_unit',
            '--folder', os.path.join(REPO_ROOT, 'experiments', 'logs', 'b3test',
                                     'unit_never_made')]
    return SimpleNamespace(seen=seen, base=base, tmp=tmp_path)


def test_main_hands_builder_the_room_by_repo_paths(main_rig):
    assert bo.main(main_rig.base + ['--world-path', os.path.join(REPO_ROOT, RKS_REL)]) == 0
    room = main_rig.seen['builder']['room']
    assert (str(room.world), str(room.truth)) == (RKS_REL, TRK_REL)
    assert (room.world_sha256, room.truth_sha256) == (file_sha256(RKS_REL),
                                                      file_sha256(TRK_REL))
    assert main_rig.seen['chdir'] == [bo.REPO_ROOT]


def test_main_without_a_world_hands_builder_no_room(main_rig):
    assert bo.main(main_rig.base) == 0
    assert main_rig.seen['builder']['room'] is None


def _main_no_truth(tmp):
    import shutil
    world = tmp / 'room_9.sdf'
    shutil.copyfile(os.path.join(REPO_ROOT, RKS_REL), world)
    return ['--world-path', str(world)], 'has no truth file beside it'


MAIN_REFUSALS = {
    'a world with no truth file': _main_no_truth,
    'the knowledge world itself': lambda _t: (
        ['--world-path', os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'nsk_swarm',
                                      'worlds', 'knowledge_world.sdf')],
        'has no truth file beside it'),
    'a corpus bag without --world-path': lambda _t: (
        ['--bag', 'experiments/logs/b3/b3_room_74_a1_k0'],
        'experiments/logs/b3/b3_room_74_a1_k0 is a corpus input'),
    'a corpus prefix without --world-path': lambda _t: (
        ['--prefix', 'b3_room_74_a1'], 'b3_room_74_a1 is a corpus input'),
    'a corpus folder without --world-path': lambda _t: (
        ['--folder', os.path.join(REPO_ROOT, 'experiments', 'logs', 'b3', 'b3_room_74_a1')],
        'b3_room_74_a1 is a corpus input'),
}


@pytest.mark.parametrize('case', MAIN_REFUSALS)
def test_main_refuses_before_anything_runs(case, main_rig, capsys):
    extra, says = MAIN_REFUSALS[case](main_rig.tmp)
    capsys.readouterr()
    with pytest.raises(SystemExit) as exc:
        bo.main(main_rig.base + extra)
    assert exc.value.code == 2
    err = capsys.readouterr().err
    assert err.startswith('REFUSED: ') and err.count('\n') == 1 and says in err, err
    assert main_rig.seen == {}            # no chdir, folder, batch log or Builder
