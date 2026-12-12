"""fit_world_transform.py (FWT) in a generated room: --world-path, --out-dir (b2).

docs/specs/SPEC_b3_step2.md v1.1, amendment 1, rulings 1.1-1.4 and 1.11. With
--world-path, FWT takes the room's walls for its wall mask, candidates, scores
and PNG, and the room's spawns; --bag still corroborates them; the self-check
is skipped and recorded so (SPEC_b3.md:170); the JSON has spawn_rev null,
spawn_source the truth file and a room block. --out-dir moves the outputs.
Without --world-path the JSON keeps today's keys and values.

main() runs with the slow and library-bound steps replaced by stubs that
record what they were given: load_map and render (PIL), free_fit (scipy),
plateau_span, the self-check, the bag reader and the git reader of DOT_POSES.
The wall mask, the analytic candidates, their scores, the gate and the report
are FWT's own. So nothing here needs scipy, PIL, ROS or git, and every file is
written in pytest's tmp_path.

The room with walls other than the knowledge world's is trial room 74, drawn
and written by room_gen into tmp_path as b1's T8 does, with robot_0's truth
spawn moved so that the spawns can only have come from its truth file.
"""

import hashlib
import importlib.util
import json
import os
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
FITTER = os.path.join(REPO_ROOT, 'experiments', 'slam', 'fit_world_transform.py')
GEN = os.path.join(REPO_ROOT, 'experiments', 'gen')
GEN_DIR = Path(REPO_ROOT) / 'worlds' / 'gen'
RKS = GEN_DIR / 'room_knowledge.sdf'
TRK = GEN_DIR / 'room_knowledge.truth.json'


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


fwt = load(FITTER, 'fit_world_transform')
rg = load(os.path.join(GEN, 'room_gen.py'), 'room_gen')
bo = sys.modules[fwt.room_from_args.__module__]     # the BO that FWT imported

DOT_POSES_08617B2 = [(0.86, 0.28), (0.0, 0.9), (-0.86, 0.28), (-0.53, -0.73),
                     (0.53, -0.73)]
RUN = 'b2maps_k0_cut1200_gated_extfix'
BAG = 'experiments/logs/b2maps/b2maps_k0'
MOVED_SPAWN = (1.5, 0.3)

# The keys of B2's stored fits, in order, e.g.
# experiments/logs/world_fit_b2maps_k0_cut1200_gated_extfix_20261003T231224Z.json.
B2_KEYS = ['generated_utc', 'run', 'spawn_rev', 'scorer', 'spawn_poses',
           'spawn_source', 'spawn_rev_corroborated',
           'spawn_rev_corroborated_against', 'coarse', 'refinement',
           'agreement_thresholds', 'candidate_gate', 'provenance', 'self_check',
           'verdict', 'robots']


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# ─────────────────────────────── the stubs ───────────────────────────────────

class Stubs:
    """FWT's slow, bag-, git- and library-bound steps, recording their inputs."""

    def __init__(self, tmp_path, parked=None, fail_world=False, moved=False):
        self.tmp = tmp_path
        self.parked = parked                    # where the bag's robots sit
        self.moved = moved                      # every robot drove off: none parked
        self.fail_world = fail_world            # the knowledge world must not be read
        self.rects = []                         # (step, rects) for every wall use
        self.spawns = []                        # spawns analytic_candidates got
        self.revs = []
        self.calls = []

    def install(self, monkeypatch):
        self.real_mask = fwt.build_wall_mask
        self.real_cands = fwt.analytic_candidates
        self.real_walls = fwt.world_walls
        for name in ('load_map', 'load_map_to_odom', 'free_fit', 'plateau_span',
                     'render', 'self_check', 'read_first_truth_poses',
                     'resolve_spawn_poses', 'build_wall_mask',
                     'analytic_candidates', 'world_walls'):
            monkeypatch.setattr(fwt, name, getattr(self, name))
        monkeypatch.setattr(fwt, 'OUT_DIR', self.tmp / 'default_out')
        monkeypatch.setattr(fwt, 'RUN', fwt.RUN)          # main() rebinds both
        monkeypatch.setattr(fwt, 'MAP_STEM', fwt.MAP_STEM)
        return self

    def world_walls(self):
        self.calls.append('world_walls')
        assert not self.fail_world, 'the knowledge world was read in a room'
        return self.real_walls()

    def resolve_spawn_poses(self, rev):
        self.revs.append(rev)
        return list(DOT_POSES_08617B2)

    def build_wall_mask(self, rects):
        self.rects.append(('build_wall_mask', rects))
        return self.real_mask(rects)

    def analytic_candidates(self, m, convention, spawn, mto, rects):
        self.rects.append(('analytic_candidates', rects))
        self.spawns.append(tuple(spawn))
        return self.real_cands(m, convention, spawn, mto, rects)

    def load_map(self, n, stem=None):
        self.calls.append(('load_map', n, stem))
        rows, cols = np.array([0, 0, 1, 1, 2, 2]), np.array([0, 1, 1, 2, 2, 3])
        return {'robot': n, 'pgm': self.tmp / f'{RUN}_robot{n}.pgm',
                'yaml': self.tmp / f'{RUN}_robot{n}.yaml', 'md5': '0' * 32,
                'height': 10, 'width': 10, 'resolution': 0.1,
                'origin': [0.0, 0.0, 0.0], 'negate': 0, 'occupied_thresh': 0.65,
                'rows': rows, 'cols': cols, 'n_occupied': 6}

    def load_map_to_odom(self, n):
        self.calls.append(('load_map_to_odom', n))
        return (0.0, 0.0, 0.0), self.tmp / f'map_to_odom_{RUN}_robot_{n}.txt'

    def free_fit(self, pts, c, mask, wx0, wy0, rects, thetas, seeds=()):
        self.rects.append(('free_fit', rects))
        peak = {'score': 0.9, 'theta': 0.0, 'dx': 0.0, 'dy': 0.0,
                'coarse_score': 0.9, 'coarse_theta': 0.0, 'coarse_dx': 0.0,
                'coarse_dy': 0.0, 'seeded': False}
        return [peak], {'note': 'stub'}

    def plateau_span(self, pts, c, rects, best, floor):
        self.rects.append(('plateau_span', rects))
        return -0.5, 0.5

    def render(self, m, convention, fit, rects, out_path):
        self.rects.append(('render', rects))
        Path(out_path).write_bytes(b'png stub\n')

    def self_check(self, mask, wx0, wy0, rects):
        self.rects.append(('self_check', rects))
        return {'stub': True, 'pass': True}

    def read_first_truth_poses(self, bag, **kw):
        self.calls.append(('read_first_truth_poses', bag))
        self.read_kw = kw                       # room= passed in a room only
        first = {n: (x, y, 0.0) for n, (x, y) in enumerate(self.parked)}
        return first, {n: (1.0 if self.moved else 0.0) for n in range(5)}


def run_main(monkeypatch, capsys, *args):
    """FWT's main() on `args`: (exit code, stdout, stderr)."""
    monkeypatch.setattr(sys, 'argv', ['fit_world_transform.py', *args])
    capsys.readouterr()
    try:
        fwt.main()
        code = 0
    except SystemExit as exc:
        code = exc.code
    out = capsys.readouterr()
    return code, out.out, out.err


def outputs(folder):
    folder = Path(folder)
    return sorted(p.name for p in folder.iterdir()) if folder.exists() else None


def the_json(folder):
    (path,) = Path(folder).glob(f'world_fit_{RUN}_*.json')
    return json.loads(path.read_text())


@pytest.fixture(scope='module')
def room74(tmp_path_factory):
    """Trial room 74 through room_gen's write path, robot_0's spawn moved."""
    folder = tmp_path_factory.mktemp('room74')
    radius, _where = rg.read_robot_radius()
    room = rg.draw_room(74, 2.0, radius, rg.pool_for(74, {}))
    assert room['status'] == 'kept'
    files = rg.write_room(folder, room, 'c0ffee1')
    truth = Path(files['truth'])
    data = json.loads(truth.read_text())
    data['spawns'][0] = [*MOVED_SPAWN, 0.0]
    truth.write_text(json.dumps(data, indent=2) + '\n')
    loaded = bo.load_room(files['sdf'])
    assert loaded.rects() != bo.world_walls()           # not the knowledge world
    assert loaded.spawns[0] == MOVED_SPAWN
    return loaded


def room_spawns():
    s = list(DOT_POSES_08617B2)
    s[0] = MOVED_SPAWN
    return s


# ────────────── with --world-path: the room's walls, spawns and record ───────

def test_a_room_gives_walls_spawns_and_the_record(room74, tmp_path, monkeypatch, capsys):
    stubs = Stubs(tmp_path, parked=room_spawns(), fail_world=True).install(monkeypatch)
    out_dir = tmp_path / 'out'
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              '--world-path', str(room74.world), '--bag', BAG,
                              '--out-dir', str(out_dir))
    assert (code, err) == (0, '')

    # Walls: the room's, at every step that uses walls; never the knowledge
    # world's. The self-check never ran.
    assert 'world_walls' not in stubs.calls
    steps = [step for step, _r in stubs.rects]
    assert set(steps) == {'build_wall_mask', 'analytic_candidates', 'free_fit',
                          'plateau_span', 'render'}
    assert all(r == room74.rects() for _s, r in stubs.rects)
    # Spawns: the truth file's, and no DOT_POSES read from git.
    assert stubs.revs == [] and stubs.spawns == [MOVED_SPAWN, MOVED_SPAWN]
    assert ('read_first_truth_poses', BAG) in stubs.calls

    # Written to --out-dir only: one JSON and one PNG.
    assert outputs(tmp_path / 'default_out') is None
    rec = the_json(out_dir)
    png = rec['robots']['robot_0']['png']
    stamp = png[:-len('.png')].rsplit('_', 1)[1]
    assert outputs(out_dir) == sorted([f'world_fit_{RUN}_{stamp}.json', png])
    assert png == f'world_fit_{RUN}_robot0_{stamp}.png'

    assert list(rec) == B2_KEYS[:6] + ['room'] + B2_KEYS[6:]
    assert rec['spawn_rev'] is None
    assert rec['spawn_source'] == room74.source()
    assert rec['self_check'] == {'skipped': 'SPEC_b3.md:170'}
    assert rec['room'] == {'world': str(room74.world.resolve()),
                           'world_sha256': sha256(room74.world),
                           'truth': str(room74.truth.resolve()),
                           'truth_sha256': sha256(room74.truth)}
    assert rec['spawn_poses']['robot_0'] == {'x': 1.5, 'y': 0.3, 'yaw_rad': 0.0}
    assert rec['robots']['robot_0']['world_T_odom'] == {'x': 1.5, 'y': 0.3,
                                                        'yaw_rad': 0.0}
    assert (rec['spawn_rev_corroborated'], rec['spawn_rev_corroborated_against']) \
        == (True, BAG)
    assert 'self-check -- skipped in a generated room (SPEC_b3.md:170)' in out


def test_room_knowledge_names_its_files_by_repo_path(tmp_path, monkeypatch, capsys):
    Stubs(tmp_path, parked=DOT_POSES_08617B2, fail_world=True).install(monkeypatch)
    code, _out, _err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                                '--world-path', str(RKS), '--bag', BAG,
                                '--out-dir', str(tmp_path / 'out'))
    assert code == 0
    room = the_json(tmp_path / 'out')['room']
    assert room == {'world': 'worlds/gen/room_knowledge.sdf',
                    'world_sha256': sha256(RKS),
                    'truth': 'worlds/gen/room_knowledge.truth.json',
                    'truth_sha256': sha256(TRK)}


def test_a_bag_from_another_room_is_refused_and_nothing_written(
        room74, tmp_path, monkeypatch, capsys):
    Stubs(tmp_path, parked=DOT_POSES_08617B2, fail_world=True).install(monkeypatch)
    out_dir = tmp_path / 'out'
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              '--world-path', str(room74.world), '--bag', BAG,
                              '--out-dir', str(out_dir))
    assert code == 1
    assert f'the spawns in {room74.source()} do not describe {BAG}' in err
    assert outputs(out_dir) == []
    assert 'MISMATCH' in out


def test_the_bag_check_names_the_truth_files_spawns(room74, tmp_path, monkeypatch,
                                                    capsys):
    """In a room FWT passes its room to BO's spawn check, whose lines then read
    "truth-file spawn" and never DOT_POSES; without one they read DOT_POSES."""
    Stubs(tmp_path, parked=room_spawns(), fail_world=True).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              '--world-path', str(room74.world), '--bag', BAG,
                              '--out-dir', str(tmp_path / 'room'))
    assert (code, err) == (0, '')
    assert 'DOT_POSES' not in out
    parked = [ln for ln in out.splitlines() if ': parked (' in ln]
    assert len(parked) == 5 and all(' vs truth-file spawn (' in ln for ln in parked)
    assert parked[0] == ('  robot_0: parked (0.0000 m), truth (+1.500, +0.300) '
                         'vs truth-file spawn (+1.500, +0.300) -- 0.0 mm, '
                         '0.000 deg  ok')
    assert f'  ok -- 5 parked robot(s) corroborate {room74.source()}' in out

    monkeypatch.undo()                  # a fresh set of stubs, the real FWT under them
    Stubs(tmp_path, parked=DOT_POSES_08617B2).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              '--spawn-rev', '08617b2', '--bag', BAG,
                              '--out-dir', str(tmp_path / 'noroom'))
    assert (code, err) == (0, '')
    parked = [ln for ln in out.splitlines() if ': parked (' in ln]
    assert len(parked) == 5 and all(' vs DOT_POSES (' in ln for ln in parked)
    assert parked[0] == ('  robot_0: parked (0.0000 m), truth (+0.860, +0.280) '
                         'vs DOT_POSES (+0.860, +0.280) -- 0.0 mm, 0.000 deg  ok')
    assert '  ok -- 5 parked robot(s) corroborate 08617b2' in out


# ─────────────── without --world-path: today's walls, spawns, keys ───────────

@pytest.mark.parametrize('given,rev', [(['--spawn-rev', '08617b2'], '08617b2'),
                                       ([], 'fc050c4')])
def test_without_a_world_the_record_is_todays(given, rev, tmp_path, monkeypatch, capsys):
    stubs = Stubs(tmp_path, parked=DOT_POSES_08617B2).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              *given, '--bag', BAG)
    assert (code, err) == (0, '')
    assert stubs.calls.count('world_walls') == 1
    knowledge = stubs.real_walls()
    assert all(r == knowledge for _s, r in stubs.rects)
    assert 'self_check' in [s for s, _r in stubs.rects]
    assert stubs.revs == [rev]

    names = outputs(tmp_path / 'default_out')         # FWT's OUT_DIR, as today
    assert len(names) == 2
    rec = the_json(tmp_path / 'default_out')
    assert list(rec) == B2_KEYS
    assert rec['spawn_rev'] == rev
    assert rec['spawn_source'] == (f'bag_overlap.resolve_spawn_poses({rev!r}) '
                                   f'-- DOT_POSES @ {rev}, yaw not applied')
    assert rec['self_check'] == {'stub': True, 'pass': True}
    assert f'world_T_odom (pure translation, spawn yaw 0 -- DOT_POSES @ {rev}):' in out


def test_out_dir_without_a_world(tmp_path, monkeypatch, capsys):
    Stubs(tmp_path, parked=DOT_POSES_08617B2).install(monkeypatch)
    code, _out, _err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                                '--spawn-rev', '08617b2', '--bag', BAG,
                                '--out-dir', str(tmp_path / 'b3test' / 'x'))
    assert code == 0
    assert outputs(tmp_path / 'default_out') is None
    assert len(outputs(tmp_path / 'b3test' / 'x')) == 2
    assert list(the_json(tmp_path / 'b3test' / 'x')) == B2_KEYS


# ─────────── refusals: exit 2, before any map, bag or output is opened ───────

def _no_truth(tmp_path):
    world = tmp_path / 'room_9.sdf'
    shutil.copyfile(RKS, world)
    return ['--world-path', str(world)], 'has no truth file beside it'


REFUSALS = {
    'a world with no truth file': _no_truth,
    '--spawn-rev with --world-path': lambda _t: (
        ['--world-path', str(RKS), '--spawn-rev', '08617b2'],
        '--world-path and --spawn-rev both given'),
    'a corpus run without --world-path': lambda _t: (
        ['--run', 'b3_room_74_a1_k0_cut1200_gated_extfix'],
        'b3_room_74_a1_k0_cut1200_gated_extfix is a corpus input'),
    'a corpus bag without --world-path': lambda _t: (
        ['--bag', 'experiments/logs/b3/b3_room_74_a1_k0'],
        'experiments/logs/b3/b3_room_74_a1_k0 is a corpus input'),
}


@pytest.mark.parametrize('case', REFUSALS)
def test_refusals_come_before_anything_is_opened(case, tmp_path, monkeypatch, capsys):
    extra, says = REFUSALS[case](tmp_path)
    stubs = Stubs(tmp_path, parked=DOT_POSES_08617B2).install(monkeypatch)
    out_dir = tmp_path / 'out'
    args = ['--run', RUN, '--robot', '0', '--bag', BAG, '--out-dir', str(out_dir)]
    code, out, err = run_main(monkeypatch, capsys, *args, *extra)
    assert code == 2
    assert err.startswith('REFUSED: ') and err.count('\n') == 1 and says in err, err
    assert out == ''
    assert stubs.calls == [] and stubs.rects == [] and stubs.revs == []
    assert outputs(out_dir) is None and outputs(tmp_path / 'default_out') is None


# ───── b-fix-3: in a room, no spawn line names DOT_POSES or a revision ───────

FORBIDDEN = ('DOT_POSES', '08617b2', 'fc050c4', 'spawn-rev', 'revision')


def no_spawn_rev_named(text):
    return [w for w in FORBIDDEN if w in text]


def test_the_corroboration_header_names_the_truth_files_spawns(
        room74, tmp_path, monkeypatch, capsys):
    """fit_world_transform.py, the --bag check's header (`checked`, printed
    as "<checked> corroboration against <bag>:"), and the room passed to
    read_first_truth_poses: the passing path in a room."""
    stubs = Stubs(tmp_path, parked=room_spawns(), fail_world=True).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              '--world-path', str(room74.world), '--bag', BAG,
                              '--out-dir', str(tmp_path / 'room'))
    assert (code, err) == (0, '')
    assert f'\ntruth-file spawn corroboration against {BAG}:\n' in out
    assert no_spawn_rev_named(out) == []
    assert stubs.read_kw['room'].truth == room74.truth

    monkeypatch.undo()
    stubs = Stubs(tmp_path, parked=DOT_POSES_08617B2).install(monkeypatch)
    code, out, _err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                               '--spawn-rev', '08617b2', '--bag', BAG,
                               '--out-dir', str(tmp_path / 'noroom'))
    assert code == 0
    assert f'\nspawn-rev corroboration against {BAG}:\n' in out
    assert stubs.read_kw == {}                  # called as before, bag alone


def test_the_mismatch_path_in_a_room_names_no_revision(
        room74, tmp_path, monkeypatch, capsys):
    """The failing path in a room: bag_overlap.py check_spawn_against_truth's
    mismatch summary (the room branch, "do not match the spawns in ...") and
    fit_world_transform.py's die for a bag from another room. Neither stdout
    nor stderr names DOT_POSES or a revision. Without a room, the same bag
    against the knowledge world's table prints both lines as before."""
    Stubs(tmp_path, parked=DOT_POSES_08617B2, fail_world=True).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              '--world-path', str(room74.world), '--bag', BAG,
                              '--out-dir', str(tmp_path / 'room'))
    assert code == 1
    assert (f'  1 parked robot(s) do not match the spawns in {room74.source()}: '
            'this bag was not recorded in that room.') in out.splitlines()
    assert f'the spawns in {room74.source()} do not describe {BAG}' in err
    assert no_spawn_rev_named(out + err) == []

    monkeypatch.undo()
    Stubs(tmp_path, parked=room_spawns()).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              '--spawn-rev', '08617b2', '--bag', BAG,
                              '--out-dir', str(tmp_path / 'noroom'))
    assert code == 1
    assert ('  1 parked robot(s) do not match DOT_POSES @ 08617b2: the spawn '
            'table is from the wrong era for this bag.') in out.splitlines()
    assert (f'the spawn table at 08617b2 does not describe {BAG}. Re-run with '
            'the revision that does.') in err


def test_no_parked_robot_in_a_room_leaves_the_truth_files_spawns_unverified(
        room74, tmp_path, monkeypatch, capsys):
    """fit_world_transform.py, the --bag check's "no robot was parked" line."""
    Stubs(tmp_path, parked=room_spawns(), fail_world=True,
          moved=True).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              '--world-path', str(room74.world), '--bag', BAG,
                              '--out-dir', str(tmp_path / 'room'))
    assert (code, err) == (0, '')
    assert '  no robot was parked, so the truth-file spawns stay unverified' \
        in out.splitlines()
    assert no_spawn_rev_named(out) == []

    monkeypatch.undo()
    Stubs(tmp_path, parked=DOT_POSES_08617B2, moved=True).install(monkeypatch)
    code, out, _err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                               '--spawn-rev', '08617b2', '--bag', BAG,
                               '--out-dir', str(tmp_path / 'noroom'))
    assert code == 0
    assert '  no robot was parked, so the revision stays unverified' in out.splitlines()


def test_no_bag_in_a_room_leaves_the_truth_files_spawns_unverified(
        room74, tmp_path, monkeypatch, capsys):
    """fit_world_transform.py, the line printed when --bag is not given."""
    Stubs(tmp_path, fail_world=True).install(monkeypatch)
    code, out, err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                              '--world-path', str(room74.world),
                              '--out-dir', str(tmp_path / 'room'))
    assert (code, err) == (0, '')
    assert ('  truth-file spawns UNVERIFIED -- pass --bag to corroborate them '
            'against the parked robots') in out.splitlines()
    assert no_spawn_rev_named(out) == []

    monkeypatch.undo()
    Stubs(tmp_path).install(monkeypatch)
    code, out, _err = run_main(monkeypatch, capsys, '--run', RUN, '--robot', '0',
                               '--spawn-rev', '08617b2',
                               '--out-dir', str(tmp_path / 'noroom'))
    assert code == 0
    assert ('  spawn table UNVERIFIED -- pass --bag to corroborate it against '
            'the parked robots') in out.splitlines()


def test_explicit_recovery_map_and_tf_reach_fitter(room74, tmp_path, monkeypatch, capsys):
    load = fwt.load_map
    Stubs(tmp_path, parked=room_spawns()).install(monkeypatch)
    monkeypatch.setattr(fwt, 'load_map', load)
    run = 'b3_room_74_a1_k3_cut1200_gated_extfix'
    pgm = tmp_path / f'{run}_robot3.pgm'
    pgm.write_bytes(b'P5\n2 2\n255\n' + bytes([0, 0, 0, 254]))
    pgm.with_suffix('.yaml').write_text('resolution: 0.1\norigin: [0, 0, 0]\n'
                                       'negate: 0\noccupied_thresh: 0.65\n')
    tf = tmp_path / f'map_to_odom_{run}_robot_3.txt'
    tf.write_text('- Translation: [0.2, 0.1, 0]\n- Rotation: in RPY (radian) [0, 0, 0.1]\n')
    out = tmp_path / 'fits'
    code, _, err = run_main(monkeypatch, capsys, '--run', run, '--robot', '3', '--world-path',
                            str(room74.world), '--maps-dir', str(tmp_path), '--tf-path', str(tf),
                            '--out-dir', str(out))
    assert (code, err) == (0, '')
    record, = out.glob(f'world_fit_{run}_*.json')
    robot = json.loads(record.read_text())['robots']['robot_3']
    assert (robot['pgm_path'], robot['yaml_path'], robot['map_to_odom_path']) == (
        str(pgm), str(pgm.with_suffix('.yaml')), str(tf))
    assert robot['map_T_odom']['yaw_rad'] == 0.1
