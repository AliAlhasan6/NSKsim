"""experiments/corpus/stage_equiv.py: its compare functions and command lines (b2).

docs/specs/SPEC_b3_step2.md v1.1, amendment 1, ruling 1.6: the slow runs on
B2's data are one check script, run by hand; its compare functions are
unit-tested here on small synthetic inputs. Also covered: the B2 command lines
it runs and how it settles them against a stored record, its PARTIAL verdict,
and its refusals (exit 2) of usage errors and an existing folder. Nothing
here runs a tool or reads a bag; every file is in pytest's tmp_path.
"""

import datetime
import hashlib
import importlib.util
import json
import os

import pytest

# test/ -> nsk_swarm -> src -> ros2_ws -> repo root
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.dirname(os.path.abspath(__file__))))))
SCRIPT = os.path.join(REPO_ROOT, 'experiments', 'corpus', 'stage_equiv.py')


def _load():
    spec = importlib.util.spec_from_file_location('stage_equiv', SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


se = _load()

# experiments/logs/b2maps/b2maps_k0_check_ref1200.log, abridged: lines 1-2,
# 33-38 and 57-65, as CRB wrote them.
CRB_LOG = '\n'.join([
    'checking experiments/logs/b2maps/b2maps_k0 as a single-explorer run, robot_0',
    '',
    'C2 SPAWN -- robot_0 first truth pose within 1 cm and 0.5 deg of DOT_POSES @ 08617b2',
    '  truth     (+0.858, +0.280) yaw +0.00 deg',
    '  DOT_POSES (+0.860, +0.280) yaw +0.00 deg',
    '  off by    0.002 m (0.16 cm), 0.00 deg',
    '  -> PASS',
    '',
    'C4 BUDGET -- at least 1200 s of SIM time after robot_0 was first commanded',
    '  -> PASS',
    '',
    '======================================================================',
    '  C1  PASS',
    '',
    'all 4 checks passed',
    '======================================================================',
]).encode() + b'\n'
ROOM_HEADER = (b'C2 SPAWN -- robot_0 first truth pose within 1 cm and 0.5 deg of '
               b'truth file worlds/gen/room_knowledge.truth.json (sha256 eb8c3962aaaa\xe2\x80\xa6)')


def room_log(text=CRB_LOG):
    return text.replace(text.split(b'\n')[2], ROOM_HEADER)


def relabelled(text):
    """C2's spawn line as CRB prints it in a room (b-fix-2)."""
    return text.replace(b'  DOT_POSES (', b'  truth-file spawn (')


# ──────────────────────────────── compare_bytes ──────────────────────────────

def test_bytes_equal():
    assert se.compare_bytes(b'ab\ncd\n', b'ab\ncd\n') == (True, 'byte-equal (6 bytes)')


def test_bytes_differ_where_they_start():
    ok, detail = se.compare_bytes(b'ab\ncd\n', b'ab\ncX\n')
    assert not ok and detail == 'differ from byte 4 (line 2); 6 and 6 bytes'


def test_bytes_one_a_prefix_of_the_other():
    ok, detail = se.compare_bytes(b'ab\n', b'ab\nc')
    assert not ok and detail == 'differ from byte 3 (line 2); 3 and 4 bytes'


# ────────────────────────────── compare_crb_lines ────────────────────────────

def test_crb_lines_identical():
    assert se.compare_crb_lines(CRB_LOG, CRB_LOG) == (True, 'equal line for line (16 lines)')


def test_crb_lines_c2_header_may_differ():
    ok, detail = se.compare_crb_lines(CRB_LOG, room_log())
    assert ok and detail == "equal line for line (16 lines) but line 3 (C2's header)"


def test_crb_lines_any_other_line_may_not():
    other = room_log().replace(b'(+0.860, +0.280)', b'(+0.861, +0.280)')
    ok, detail = se.compare_crb_lines(CRB_LOG, other)
    assert not ok and detail.startswith(
        "1 line(s) differ besides C2's header and spawn line, first line 5:")


def test_crb_lines_a_c2_line_that_is_not_the_header_may_not():
    other = CRB_LOG.replace(b'  -> PASS\n\nC4', b'  -> FAIL\n\nC4')
    assert not se.compare_crb_lines(CRB_LOG, other)[0]
    # the header may change only into another C2 header
    other = CRB_LOG.replace(CRB_LOG.split(b'\n')[2], b'C3 SPAWN -- robot_0')
    assert not se.compare_crb_lines(CRB_LOG, other)[0]


def test_crb_gate_allows_the_header_and_spawn_label_only_and_records_scripts(tmp_path):
    world = relabelled(room_log())
    ok, detail = se.compare_crb_lines(CRB_LOG, world)
    assert ok and detail == ("equal line for line (16 lines) but line 3 (C2's header), "
                             'line 5 (spawn line relabelled)')
    allowed, other = se.crb_line_differences(CRB_LOG, world)
    assert other == [] and [(d['line'], d['kind']) for d in allowed] == [
        (3, "C2's header"), (5, 'spawn line relabelled')]
    assert allowed[1] == {'line': 5, 'kind': 'spawn line relabelled',
                          'without': '  DOT_POSES (+0.860, +0.280) yaw +0.00 deg',
                          'with': '  truth-file spawn (+0.860, +0.280) yaw +0.00 deg'}
    # And no others: other numbers after the new label, the new label on
    # another line, another label, and the relabel run backwards.
    for bad in (world.replace(b'spawn (+0.860', b'spawn (+0.861'),
                world.replace(b'  truth     (', b'  truth-file spawn ('),
                room_log().replace(b'  DOT_POSES (', b'  spawn (')):
        ok, detail = se.compare_crb_lines(CRB_LOG, bad)
        assert not ok and "differ besides C2's header and spawn line" in detail
    assert not se.compare_crb_lines(world, CRB_LOG)[0]

    # The verdict records this script's sha256 and each tool script's it runs.
    def sha(rel):
        with open(os.path.join(REPO_ROOT, rel), 'rb') as f:
            return hashlib.sha256(f.read()).hexdigest()
    for tool, script in (('crb', 'experiments/slam/check_run_bag.py'),
                         ('fwt', 'experiments/slam/fit_world_transform.py')):
        folder = tmp_path / tool
        folder.mkdir()
        se.Check(tool, [0], [1200], {'k': [0]}, folder, {})
        rec = json.loads((folder / 'verdict.json').read_text())
        assert rec['scripts_sha256'] == {
            'experiments/corpus/stage_equiv.py': sha('experiments/corpus/stage_equiv.py'),
            script: sha(script)}


def test_crb_lines_counts_must_match():
    ok, detail = se.compare_crb_lines(CRB_LOG, CRB_LOG + b'extra\n')
    assert not ok and detail == '17 and 18 lines'
    assert not se.compare_crb_lines(CRB_LOG, CRB_LOG.rstrip(b'\n'))[0]


# ───────────────────────────────── json_diff ─────────────────────────────────

FIT = {'generated_utc': '2026-10-03T23:12:24+00:00', 'run': 'r', 'spawn_rev': '08617b2',
       'spawn_source': 'DOT_POSES', 'self_check': {'pass': True},
       'robots': {'robot_0': {'png': 'a_20261003T231224Z.png', 'score': 0.5,
                              'peaks': [1.0, 2.0], 'margin': None}}}


def fit(**changes):
    out = json.loads(json.dumps(FIT))
    for path, value in changes.items():
        *keys, last = path.split('__')
        node = out
        for key in keys:
            node = node[key]
        node[last] = value
    return out


def test_json_equal_but_the_ignored_fields():
    room = fit(generated_utc='x', spawn_rev=None, spawn_source='truth file',
               self_check={'skipped': 'SPEC_b3.md:170'},
               robots__robot_0__png='b_20261024T000000Z.png')
    room['room'] = {'world': 'w', 'world_sha256': 'a'}
    assert se.json_diff(FIT, room, se.FWT_PAIR_IGNORES) == []
    ok, detail = se.compare_json(FIT, room, se.FWT_PAIR_IGNORES)
    assert ok and detail == ('equal but generated_utc, spawn_rev, spawn_source, '
                             'self_check, robots.*.png, room')


def test_json_the_b2_comparison_ignores_less():
    room = fit(generated_utc='x', spawn_rev=None)
    assert se.json_diff(FIT, room, se.FWT_B2_IGNORES) == ['spawn_rev: \'08617b2\' (str) and None (NoneType)']
    assert se.json_diff(FIT, fit(generated_utc='x', robots__robot_0__png='p'),
                        se.FWT_B2_IGNORES) == []


def test_json_a_wildcard_matches_one_key_only():
    other = fit(robots__robot_0__score=0.6)
    assert se.json_diff(FIT, other, (('robots', '*', 'png'),)) == [
        'robots.robot_0.score: 0.5 and 0.6']
    assert se.json_diff(FIT, other, (('robots', '*'),)) == []


def test_json_keys_present_on_one_side():
    other = fit()
    other['extra'] = 1
    del other['run']
    assert se.json_diff(FIT, other) == ['run: only in the first', 'extra: only in the second']


def test_json_strict_types_lists_and_nan():
    assert se.json_diff({'a': 1}, {'a': 1.0}) == ['a: 1 (int) and 1.0 (float)']
    assert se.json_diff({'a': True}, {'a': 1}) == ['a: True (bool) and 1 (int)']
    assert se.json_diff([1.0, 2.0], [1.0, 2.0, 3.0]) == ['<top>: 2 and 3 items']
    assert se.json_diff(fit(robots__robot_0__peaks=[1.0, 2.5]), FIT) == [
        'robots.robot_0.peaks.1: 2.5 and 2.0']
    nan = float('nan')
    assert se.json_diff({'a': nan}, {'a': nan}) == []
    assert se.json_diff({'a': nan}, {'a': 0.0}) == ['a: nan and 0.0']
    assert se.json_diff(0.1 + 0.2, 0.3) == ['<top>: 0.30000000000000004 and 0.3']


def test_compare_json_reports_the_first_three():
    a = {f'k{i}': i for i in range(5)}
    b = {f'k{i}': -i for i in range(5)}
    ok, detail = se.compare_json(a, b, ())
    assert not ok
    assert detail.startswith('4 difference(s): k1: 1 and -1; k2:')
    assert detail.endswith('; and 1 more')
    ok, detail = se.compare_json(a, b, (('k1',), ('k2',), ('k3',), ('k4',)))
    assert ok and detail == 'equal but k1, k2, k3, k4'
    assert se.compare_json(a, a, ()) == (True, 'equal')


# ──────────────────────── B2's command lines, settled ────────────────────────

def test_crb_argv_is_bats_and_rdms():
    assert se.crb_argv(0) == ['python3', 'experiments/slam/check_run_bag.py',
                              '--bag', 'experiments/logs/b2maps/b2maps_k0',
                              '--robot', '0', '--spawn-rev', '08617b2',
                              '--min-sim', '1200']
    assert se.with_world(se.crb_argv(3)) == [
        'python3', 'experiments/slam/check_run_bag.py',
        '--bag', 'experiments/logs/b2maps/b2maps_k3', '--robot', '3',
        '--world-path', 'worlds/gen/room_knowledge.sdf', '--min-sim', '1200']


def test_fwt_argv_is_bats_and_rdms():
    argv = se.fwt_argv(0, 1200)
    assert argv == ['venv/bin/python', 'experiments/slam/fit_world_transform.py',
                    '--run', 'b2maps_k0_cut1200_gated_extfix', '--robot', '0',
                    '--spawn-rev', '08617b2', '--bag', 'experiments/logs/b2maps/b2maps_k0']
    assert se.with_out_dir(se.with_world(argv), 'o') == [
        'venv/bin/python', 'experiments/slam/fit_world_transform.py',
        '--run', 'b2maps_k0_cut1200_gated_extfix', '--robot', '0',
        '--world-path', 'worlds/gen/room_knowledge.sdf',
        '--bag', 'experiments/logs/b2maps/b2maps_k0', '--out-dir', 'o']


def test_settle_crb():
    assert se.settle_crb(CRB_LOG, 0) == []
    problems = se.settle_crb(CRB_LOG, 1)
    assert len(problems) == 3                     # first line, C2 and C4 name robot_0
    other = CRB_LOG.replace(b'DOT_POSES @ 08617b2', b'DOT_POSES @ fc050c4')
    assert se.settle_crb(other, 0) == [
        "its C2 header [b'C2 SPAWN -- robot_0 first truth pose within 1 cm and "
        "0.5 deg of DOT_POSES @ fc050c4'] does not name robot_0 and DOT_POSES @ 08617b2"]
    other = CRB_LOG.replace(b'at least 1200 s', b'at least 2400 s')
    assert se.settle_crb(other, 0) == ['it has no C4 header at --min-sim 1200']


STORED = {'run': 'b2maps_k0_cut1200_gated_extfix', 'spawn_rev': '08617b2',
          'spawn_rev_corroborated_against': 'experiments/logs/b2maps/b2maps_k0',
          'robots': {'robot_0': {}},
          'verdict': {'conventions_considered': ['A', 'B']}}


def test_settle_fwt():
    assert se.settle_fwt(STORED, 0, 1200) == []
    assert se.settle_fwt(STORED, 0, 240) == [
        "run is 'b2maps_k0_cut1200_gated_extfix', not 'b2maps_k0_cut240_gated_extfix'"]
    other = dict(STORED, spawn_rev='fc050c4', verdict={'conventions_considered': ['A']},
                 spawn_rev_corroborated_against=None)
    assert len(se.settle_fwt(other, 0, 1200)) == 3
    assert se.settle_fwt({}, 0, 1200)[3] == "robots is [], not ['robot_0']"


def test_stored_fits_by_name(tmp_path):
    for name in ('world_fit_b2maps_k0_cut120_gated_extfix_20261003T224527Z.json',
                 'world_fit_b2maps_k0_cut120_gated_extfix_robot0_20261003T224527Z.png',
                 'world_fit_b2maps_k0_cut1200_gated_extfix_20261003T231224Z.json',
                 'world_fit_b2maps_k0_cut120_gated_extfix_old.json'):
        (tmp_path / name).write_text('{}')
    assert [p.name for p in se.stored_fits(tmp_path, 'b2maps_k0_cut120_gated_extfix')] == [
        'world_fit_b2maps_k0_cut120_gated_extfix_20261003T224527Z.json']
    assert se.stored_fits(tmp_path, 'b2maps_k0_cut60_gated_extfix') == []


def test_the_two_maps_b2_never_fitted():
    assert se.NO_STORED_FIT == {(0, 60), (2, 60)}
    assert len(se.KS) * len(se.CUTS) - len(se.NO_STORED_FIT) == 18


# ─────────────────────────── the verdict and refusals ────────────────────────

def test_verdict_word():
    assert se.verdict_word(False, 0) == 'PASS'
    assert se.verdict_word(False, 2) == 'FAIL'
    assert se.verdict_word(True, 0) == 'PARTIAL PASS'
    assert se.verdict_word(True, 1) == 'PARTIAL FAIL'


def test_ignored_fields_are_named():
    assert se.ignored_fields('fwt') == {
        'world vs no world': ['generated_utc', 'spawn_rev', 'spawn_source',
                              'self_check', 'robots.*.png', 'room'],
        'no world vs B2': ['generated_utc', 'robots.*.png']}
    assert se.ignored_fields('crb')['no world vs B2'] == []


NOW = datetime.datetime(2026, 10, 24, 20, 0, 0, tzinfo=datetime.timezone.utc)


def test_an_existing_folder_is_refused(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(se, 'OUT_ROOT', tmp_path)
    (tmp_path / 'equiv_crb_20261024T200000Z').mkdir()
    before = sorted(p.name for p in tmp_path.iterdir())
    with pytest.raises(SystemExit) as exc:
        se.main(['--tool', 'crb', '--k', '0'], now=NOW)
    assert exc.value.code == 2
    err = capsys.readouterr().err
    assert err.startswith('REFUSED: ') and 'exists; this check overwrites nothing' in err
    assert sorted(p.name for p in tmp_path.iterdir()) == before


def test_a_failed_preflight_runs_and_writes_nothing(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(se, 'OUT_ROOT', tmp_path)
    monkeypatch.setattr(se, 'preflight', lambda *a: (['x not found'], {}))
    with pytest.raises(SystemExit) as exc:
        se.main(['--tool', 'fwt', '--k', '1', '--cut', '60'], now=NOW)
    assert exc.value.code == 2
    assert 'REFUSED: nothing was run:\n  x not found' in capsys.readouterr().err
    assert list(tmp_path.iterdir()) == []


@pytest.mark.parametrize('argv', [[], ['--tool', 'gw'], ['--tool', 'crb', '--cut', '60'],
                                  ['--tool', 'fwt', '--k', '5'],
                                  ['--tool', 'fwt', '--cut', '100']])
def test_usage_errors_exit_2(argv, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(se, 'OUT_ROOT', tmp_path)
    with pytest.raises(SystemExit) as exc:
        se.main(argv, now=NOW)
    assert exc.value.code == 2
    assert list(tmp_path.iterdir()) == []
