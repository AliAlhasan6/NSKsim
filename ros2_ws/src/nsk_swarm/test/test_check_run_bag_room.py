"""check_run_bag.py (CRB) in a generated room: --world-path (b2).

docs/specs/SPEC_b3_step2.md v1.1, amendment 1, rulings 1.1-1.4 and 1.11. CRB
takes --world-path; C2 and C3 then use the spawns of the truth file beside the
world file, and C2's header names that file. Without --world-path the spawns
are DOT_POSES at --spawn-rev, which defaults to None and then to 08617b2, and
the output is today's. In a room no line names DOT_POSES or a git revision as
the spawn source: C2's spawn line reads "truth-file spawn" (b-fix-2).

main() runs on a bag that is not there: every function that would read one is
replaced by a stub that serves a parked robot_0, a quiet prologue and 200 s of
/clock. No ROS, no git (resolve_spawn_poses is stubbed with DOT_POSES at
08617b2), no file written outside pytest's tmp_path.
"""

import importlib.util
import json
import math
import os
import shutil
import sys
from pathlib import Path

import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
CHECKER = os.path.join(REPO_ROOT, 'experiments', 'slam', 'check_run_bag.py')
GEN_DIR = Path(REPO_ROOT) / 'worlds' / 'gen'
RKS = GEN_DIR / 'room_knowledge.sdf'
TRK = GEN_DIR / 'room_knowledge.truth.json'
SDF = Path(REPO_ROOT) / 'ros2_ws' / 'src' / 'nsk_swarm' / 'worlds' / 'knowledge_world.sdf'


def load_checker():
    spec = importlib.util.spec_from_file_location('check_run_bag', CHECKER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


crb = load_checker()

# DOT_POSES at 08617b2, as room_knowledge's truth file holds them (b1's T2).
DOT_POSES_08617B2 = [(0.86, 0.28), (0.0, 0.9), (-0.86, 0.28), (-0.53, -0.73),
                     (0.53, -0.73)]
BAG = 'experiments/logs/b2maps/b2maps_k0'
CORPUS_BAG = 'experiments/logs/b3/b3_room_74_a1_k0'
BAG_START = 1000.0
T_CMD = BAG_START + 60.0
TRUTH_HZ = 16.57
MIN_SIM = '60'


# ─────────────────────────────── the stub bag ────────────────────────────────

class StubBag:
    """Serves CRB's four bag readers, and records every call to them."""

    def __init__(self, robot0_xy=(0.858, 0.280), missing=()):
        self.xy = robot0_xy
        self.missing = set(missing)             # topics the bag lacks
        self.calls = []
        self.revs = []

    def install(self, monkeypatch):
        monkeypatch.setattr(crb, 'read_metadata', self.read_metadata)
        monkeypatch.setattr(crb, 'read_prologue_series', self.read_prologue_series)
        monkeypatch.setattr(crb, 'read_first_truth_poses', self.read_first_truth_poses)
        monkeypatch.setattr(crb, 'strip_reference_time', self.strip_reference_time)
        monkeypatch.setattr(crb, 'read_clock_series', self.read_clock_series)
        monkeypatch.setattr(crb, 'resolve_spawn_poses', self.resolve_spawn_poses)
        return self

    def read_metadata(self, bag):
        self.calls.append(('read_metadata', str(bag)))
        counts = {t: 0 if t in self.missing else 100 for t in crb.expected_topics(0)}
        return counts, BAG_START, BAG_START + 300.0

    def read_prologue_series(self, bag, k):
        self.calls.append(('read_prologue_series', str(bag), k))
        n = int(60.0 * TRUTH_HZ)
        poses = [(BAG_START + i / TRUTH_HZ, self.xy[0], self.xy[1], 0.0)
                 for i in range(n)]
        cmds = [(BAG_START + 10.0, 0.0, 0.0), (T_CMD, 0.2, 0.0)]
        return cmds, poses

    def read_first_truth_poses(self, bag):
        self.calls.append(('read_first_truth_poses', str(bag)))
        first = {n: (*DOT_POSES_08617B2[n], 0.0) for n in range(5)}
        first[0] = (self.xy[0], self.xy[1], 0.0)
        return first, {n: 0.0 for n in range(5)}

    def strip_reference_time(self, bag):
        self.calls.append(('strip_reference_time', str(bag)))
        return BAG_START

    def read_clock_series(self, bag):
        self.calls.append(('read_clock_series', str(bag)))
        return ((BAG_START + i / 100, 10.0 + i / 100) for i in range(20001))

    def resolve_spawn_poses(self, rev):
        self.revs.append(rev)
        return list(DOT_POSES_08617B2)


def run_main(monkeypatch, capsys, *args):
    """CRB's main() on `args`: (exit code, stdout lines)."""
    monkeypatch.setattr(sys, 'argv', ['check_run_bag.py', *args])
    capsys.readouterr()
    try:
        code = crb.main()
    except SystemExit as exc:
        code = exc.code
    out = capsys.readouterr()
    return code, out.out.split('\n'), out.err


def c2_header(source):
    return (f'C2 SPAWN -- robot_0 first truth pose within 1 cm and 0.5 deg '
            f'of {source}')


def room_copy(folder, spawns=None):
    """room_knowledge's pair in `folder`, its truth spawns replaced if given."""
    sdf = Path(folder) / 'room_knowledge.sdf'
    truth = Path(folder) / 'room_knowledge.truth.json'
    shutil.copyfile(RKS, sdf)
    data = json.loads(TRK.read_text())
    if spawns is not None:
        data['spawns'] = [[x, y, 0.0] for x, y in spawns]
    truth.write_text(json.dumps(data, indent=2) + '\n')
    return sdf


def bo():
    return sys.modules['bag_overlap']


# ───────────────── without --world-path: today's spawns, today's lines ───────

def test_spawn_rev_defaults_to_08617b2(monkeypatch, capsys):
    bag = StubBag().install(monkeypatch)
    code, lines, err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                                '--min-sim', MIN_SIM)
    assert (code, err) == (0, '')
    assert bag.revs == ['08617b2', '08617b2']                 # C2, then C3
    assert c2_header('DOT_POSES @ 08617b2') in lines
    assert '  DOT_POSES (+0.860, +0.280) yaw +0.00 deg' in lines
    assert lines[-3] == 'all 4 checks passed'


def test_an_explicit_spawn_rev_is_read_as_today(monkeypatch, capsys):
    bag = StubBag().install(monkeypatch)
    code, lines, _err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                                 '--spawn-rev', 'fc050c4', '--min-sim', MIN_SIM)
    assert code == 0
    assert bag.revs == ['fc050c4', 'fc050c4']
    assert c2_header('DOT_POSES @ fc050c4') in lines


# ───── with room_knowledge: the same lines but C2's header and spawn label ────

def test_room_knowledge_changes_c2s_header_and_spawn_label_only(monkeypatch, capsys):
    StubBag().install(monkeypatch)
    _c0, today, _e0 = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                               '--min-sim', MIN_SIM)
    bag = StubBag().install(monkeypatch)
    code, room_lines, err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                                     '--world-path', str(RKS), '--min-sim', MIN_SIM)
    assert (code, err) == (0, '')
    assert bag.revs == []                                     # no DOT_POSES read
    room = bo().load_room(RKS)
    assert len(room_lines) == len(today)
    differ = [(a, b) for a, b in zip(today, room_lines) if a != b]
    assert differ == [(c2_header('DOT_POSES @ 08617b2'), c2_header(room.source())),
                      ('  DOT_POSES (+0.860, +0.280) yaw +0.00 deg',
                       '  truth-file spawn (+0.860, +0.280) yaw +0.00 deg')]
    assert room.source().startswith('truth file worlds/gen/room_knowledge.truth.json')


def test_c2_and_c3_take_the_rooms_spawns(tmp_path, monkeypatch, capsys):
    moved = list(DOT_POSES_08617B2)
    moved[0] = (1.5, 0.3)                       # robot_0 0.64 m from DOT_POSES
    world = room_copy(tmp_path, spawns=moved)
    room = bo().load_room(world)
    assert room.spawns[0] == (1.5, 0.3)

    bag = StubBag(robot0_xy=(1.5, 0.3)).install(monkeypatch)
    code, lines, _err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                                 '--world-path', str(world), '--min-sim', MIN_SIM)
    assert code == 0 and bag.revs == []
    at = lines.index(c2_header(room.source()))
    assert lines[at + 1:at + 5] == ['  truth     (+1.500, +0.300) yaw +0.00 deg',
                                    '  truth-file spawn (+1.500, +0.300) yaw +0.00 deg',
                                    '  off by    0.000 m (0.00 cm), 0.00 deg',
                                    '  -> PASS']
    assert '  max displacement      0.00 cm (need <= 1)  ok' in lines   # C3

    # The same bag against DOT_POSES at 08617b2 fails C2 and C3: the spawns
    # above came from the truth file and nowhere else.
    StubBag(robot0_xy=(1.5, 0.3)).install(monkeypatch)
    code, lines, _err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                                 '--min-sim', MIN_SIM)
    off = math.hypot(1.5 - 0.86, 0.3 - 0.28)
    assert code == 1
    assert f'  off by    {off:.3f} m ({off * 100:.2f} cm), 0.00 deg' in lines
    assert lines[-7:-1] == ['  C2  FAIL', '  C3  FAIL', '  C4  PASS', '',
                            '2 check(s) FAILED: C2, C3', '=' * 70]


def test_in_a_room_no_line_names_dot_poses_or_a_revision(tmp_path, monkeypatch, capsys):
    """C2 passing, C2 failing and C2 not evaluated: the spawn is the truth
    file's in every line, and its numbers are the truth file's."""
    moved = list(DOT_POSES_08617B2)
    moved[0] = (1.5, 0.3)
    world = room_copy(tmp_path, spawns=moved)
    cases = [  # (world, bag, exit, the spawn line or None where C2 cannot run)
        (RKS, StubBag(), 0, '  truth-file spawn (+0.860, +0.280) yaw +0.00 deg'),
        (world, StubBag(), 1, '  truth-file spawn (+1.500, +0.300) yaw +0.00 deg'),
        (RKS, StubBag(missing={'/model/robot_0/pose'}), 1, None),
    ]
    for case_world, bag, want_code, spawn_line in cases:
        bag.install(monkeypatch)
        code, lines, err = run_main(monkeypatch, capsys, '--bag', BAG, '--robot', '0',
                                    '--world-path', str(case_world), '--min-sim', MIN_SIM)
        assert (code, err, bag.revs) == (want_code, '', [])
        named = [ln for ln in lines
                 if any(s in ln for s in ('DOT_POSES', ' @ ', '08617b2', 'fc050c4'))]
        assert named == [], named
        c2 = lines.index(c2_header(bo().load_room(case_world).source()))
        if spawn_line is None:
            assert lines[c2 + 2] == '  -> NOT EVALUATED'
            assert not any(ln.startswith('  truth-file spawn') for ln in lines)
        else:
            assert lines[c2 + 2] == spawn_line
            assert [ln for ln in lines if ln.startswith('  truth-file spawn')] == [spawn_line]


# ─────────────── refusals: exit 2, before the bag is opened ──────────────────

def _no_truth(tmp_path):
    world = tmp_path / 'room_9.sdf'
    shutil.copyfile(RKS, world)
    return ['--world-path', str(world)], 'has no truth file beside it'


REFUSALS = {
    'a world with no truth file': _no_truth,
    'the knowledge world itself': lambda _t: (['--world-path', str(SDF)],
                                              'has no truth file beside it'),
    '--spawn-rev with --world-path': lambda _t: (
        ['--world-path', str(RKS), '--spawn-rev', '08617b2'],
        '--world-path and --spawn-rev both given'),
    'a corpus bag without --world-path': lambda _t: (
        ['--bag', CORPUS_BAG],
        f'{CORPUS_BAG} is a corpus input and needs --world-path'),
}


@pytest.mark.parametrize('case', REFUSALS)
def test_refusals_come_before_the_bag(case, tmp_path, monkeypatch, capsys):
    extra, says = REFUSALS[case](tmp_path)
    bag = StubBag().install(monkeypatch)
    args = ['--bag', BAG, '--robot', '0', '--min-sim', MIN_SIM] + extra
    code, lines, err = run_main(monkeypatch, capsys, *args)
    assert code == 2
    assert err.startswith('REFUSED: ') and err.count('\n') == 1 and says in err, err
    assert lines == ['']                                      # not even "checking"
    assert bag.calls == [] and bag.revs == []


def test_a_corpus_bag_with_a_world_is_checked(monkeypatch, capsys):
    bag = StubBag().install(monkeypatch)
    code, lines, _err = run_main(monkeypatch, capsys, '--bag', CORPUS_BAG,
                                 '--robot', '0', '--world-path', str(RKS),
                                 '--min-sim', MIN_SIM)
    assert code == 0
    assert lines[0] == f'checking {CORPUS_BAG} as a single-explorer run, robot_0'
    assert bag.calls[0] == ('read_metadata', CORPUS_BAG)
