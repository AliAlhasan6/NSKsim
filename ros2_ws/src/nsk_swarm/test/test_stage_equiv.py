"""experiments/corpus/stage_equiv.py: its compare functions and command lines
(b2, and --tool gw in b3).

docs/specs/SPEC_b3_step2.md v1.1, amendment 1, ruling 1.6: the slow runs on
B2's data are one check script, run by hand; its compare functions are
unit-tested here on small synthetic inputs. Also covered: the B2 command lines
it runs and how it settles them against a stored record, its PARTIAL verdict,
and its refusals (exit 2) of usage errors and an existing folder. For GW also:
the second comparison, reported and not gated, with the commits it lists, and
one whole GW check over synthetic outputs. Nothing here runs a tool or reads a
bag; every file is in pytest's tmp_path.
"""

import datetime
import hashlib
import importlib.util
import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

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


@pytest.mark.parametrize('argv', [[], ['--tool', 'bo'], ['--tool', 'crb', '--cut', '60'],
                                  ['--tool', 'rh', '--cut', '60'],
                                  ['--tool', 'fwt', '--k', '5'],
                                  ['--tool', 'fwt', '--cut', '100']])
def test_usage_errors_exit_2(argv, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(se, 'OUT_ROOT', tmp_path)
    with pytest.raises(SystemExit) as exc:
        se.main(argv, now=NOW)
    assert exc.value.code == 2
    assert list(tmp_path.iterdir()) == []


# ─────────────────────────── --tool gw (b3) ──────────────────────────────────

GW_STEMS = [f'b2maps_k{k}_cut{c}_gated_extfix_robot{k}'
            for k in range(5) for c in (60, 120, 240, 1200)]
GW_VALIDATION_NAME = '_validation_20261004T021555Z.json'


def gw_section(maps_dir, stems, wrote_dir, validation_name):
    """One GW run as its log prints it, abridged."""
    return [
        "wall faces out of each robot's own trinary grid -- Part A of "
        'SPEC_b2_wall_predicate',
        '  g = 2*robot_radius = 0.22 m, read from nav2_robot0.yaml:167',
        f'  maps: {maps_dir}',
        '',
        *(f'{s} segs    4  length    24.30 m  unclassified   192 cells' for s in stems),
        '',
        *(f'{s} scans  1200( 0 dropped)  kept   123456' for s in stems),
        f'wrote {len(stems)} graph JSON files to {wrote_dir}',
        f'wrote {wrote_dir}/{validation_name}',
    ]


def gw_stored_run():
    """A synthetic stored GW run that settles B2's GW line: (validation,
    graphs, pgm sha256s, log text)."""
    validation = {'spawn_rev': '08617b2', 'per_map': {s: {'A8': {}} for s in GW_STEMS},
                  'generated_utc': '2026-10-04T02:15:55+00:00'}
    graphs, pgm_sha = {}, {}
    for i, s in enumerate(GW_STEMS):
        k, cut = s.split('_')[1][1:], s.split('_')[2][3:]
        graphs[s] = {'map': s, 'map_sha256': f'{i:064x}',
                     'observations': {
                         'bag': f'experiments/logs/b2maps/b2maps_k{k}_cut{cut}_gated_slamin',
                         'broken_on_purpose': None}}
        pgm_sha[s] = f'{i:064x}'
    maps = f'{se.REPO_ROOT}/experiments/maps'
    out = f'{se.REPO_ROOT}/experiments/logs/graph_walls'
    log = '\n'.join(
        ['=== an earlier run, stopped ===']
        + gw_section('/elsewhere/maps', GW_STEMS[:3], out, '_validation_20261004T021248Z.json')
        + ['=== the run ===']
        + gw_section(maps, GW_STEMS, out, GW_VALIDATION_NAME)) + '\n'
    return validation, graphs, pgm_sha, log


def test_gw_stems_bags_and_argv():
    assert se.gw_stem(3, 240) == 'b2maps_k3_cut240_gated_extfix_robot3'
    assert se.gw_bag(3, 240) == 'experiments/logs/b2maps/b2maps_k3_cut240_gated_slamin'
    pairs = se.gw_pairs(se.KS, se.CUTS)
    assert [se.gw_stem(k, c) for k, c in pairs] == GW_STEMS     # B2's order, K first
    argv = se.gw_argv(pairs)
    assert argv[:2] == ['python3', 'experiments/analysis/graph_walls.py']
    assert argv[2::2] == ['--map'] * 20 and argv[3::2] == GW_STEMS
    assert se.with_out(se.with_world_path(se.gw_argv([(0, 1200)])), 'o') == [
        'python3', 'experiments/analysis/graph_walls.py',
        '--map', 'b2maps_k0_cut1200_gated_extfix_robot0',
        '--world-path', 'worlds/gen/room_knowledge.sdf', '--out', 'o']
    assert se.with_out(se.gw_argv(se.gw_pairs([1], [60, 240])), 'o')[2:] == [
        '--map', 'b2maps_k1_cut60_gated_extfix_robot1',
        '--map', 'b2maps_k1_cut240_gated_extfix_robot1', '--out', 'o']


def test_gw_log_section_is_the_run_that_wrote_the_file():
    *_rest, log = gw_stored_run()
    section = se.gw_log_section(log, GW_VALIDATION_NAME)
    assert section[0].startswith(se.GW_HEADER)
    assert section[2] == f'  maps: {se.REPO_ROOT}/experiments/maps'
    assert section[-1].endswith('/' + GW_VALIDATION_NAME)
    earlier = se.gw_log_section(log, '_validation_20261004T021248Z.json')
    assert earlier[2] == '  maps: /elsewhere/maps'
    assert se.gw_log_section(log, '_validation_x.json') is None
    assert se.gw_log_section(f'wrote /a/{GW_VALIDATION_NAME}\n', GW_VALIDATION_NAME) is None


def test_settle_gw():
    validation, graphs, pgm_sha, log = gw_stored_run()
    assert se.settle_gw(validation, graphs, pgm_sha, log) == []

    def problems(**change):
        v, g, p, text = gw_stored_run()
        for what, fn in change.items():
            fn({'v': v, 'g': g, 'p': p}[what[0]]) if what != 'log' else None
        if 'log' in change:
            text = change['log'](text)
        return se.settle_gw(v, g, p, text)

    s0, s9 = GW_STEMS[0], GW_STEMS[9]
    assert problems(v_rev=lambda v: v.update(spawn_rev='fc050c4')) == [
        "its validation's spawn_rev is 'fc050c4', not '08617b2'"]
    assert problems(v_order=lambda v: v.update(per_map=dict(reversed(list(v['per_map'].items()))))) == [
        "its validation's per_map does not list the 20 gated extfix maps in B2's order"]
    assert problems(g_gone=lambda g: g.pop(s9)) == [
        f'no stored graph JSON experiments/logs/graph_walls/{s9}.json']
    assert problems(g_noobs=lambda g: g[s0].update(observations=None)) == [
        f'{s0}.json has no observations: Part B did not run (--no-obs)']
    bad = problems(g_bag=lambda g: g[s0]['observations'].update(bag='experiments/logs/b2maps/x'))
    assert len(bad) == 1 and bad[0].startswith(f"{s0}.json's Part B read 'experiments/logs/b2maps/x'")
    assert len(problems(g_brk=lambda g: g[s0]['observations'].update(
        broken_on_purpose='convention-b'))) == 1
    assert problems(g_map=lambda g: g[s9].update(map='other')) == [
        f"{s9}.json is the graph of 'other'"]
    bad = problems(p_sha=lambda p: p.update({s9: 'f' * 64}))
    assert len(bad) == 1 and bad[0].endswith(f'not experiments/maps/{s9}.pgm')
    assert problems(log=lambda t: t.replace(GW_VALIDATION_NAME, '_validation_y.json')) == [
        'experiments/logs/graph_walls/stage_f_extfix_20261004T015923Z.log has no GW '
        f'run that wrote {GW_VALIDATION_NAME}']
    bad = problems(log=lambda t: t.replace(f'  maps: {se.REPO_ROOT}/experiments/maps',
                                           '  maps: experiments/maps'))
    assert bad == [f"its run log has no line '  maps: {se.REPO_ROOT}/experiments/maps'"]
    bad = problems(log=lambda t: t.replace(f'{s9} segs', 'b2maps_k2_cut60_robot2 segs'))
    assert len(bad) == 1 and bad[0].startswith('its run log extracted')
    bad = problems(log=lambda t: t.replace('wrote 20 graph JSON files', 'wrote 19 graph JSON files'))
    assert bad == ["its run log has no line 'wrote 20 graph JSON files to "
                   f"{se.REPO_ROOT}/experiments/logs/graph_walls'"]


def test_stored_validation_for_a_full_and_a_partial_run():
    validation, *_rest = gw_stored_run()
    validation['predictions'] = {'A8_on_wall': {'held': True}}
    ref, ignores = se.stored_validation_for(validation, GW_STEMS, False)
    assert ref is validation and ignores == (('generated_utc',),)
    ref, ignores = se.stored_validation_for(validation, [GW_STEMS[3]], True)
    assert list(ref['per_map']) == [GW_STEMS[3]]
    assert ignores == (('generated_utc',), ('predictions',))
    assert list(validation['per_map']) == GW_STEMS            # the stored one untouched
    run = {'spawn_rev': '08617b2', 'per_map': {GW_STEMS[3]: {'A8': {}}},
           'generated_utc': 'x', 'predictions': {'A8_on_wall': {'held': False}}}
    assert se.json_diff(run, ref, ignores) == []


def test_json_file_differences():
    a = json.dumps({'map': 'm', 'segments': [{'p0': [0.0, 1.0]}]}, indent=2).encode()
    assert se.json_file_differences(a, a) == []
    b = json.dumps({'map': 'm', 'segments': [{'p0': [0.0, 1.5]}]}, indent=2).encode()
    assert se.json_file_differences(a, b) == ['segments.0.p0.1: 1.0 and 1.5']
    c = json.dumps({'map': 'm', 'segments': [{'p0': [0.0, 1.0]}]}).encode()
    (only,) = se.json_file_differences(a, c)
    assert only.startswith('equal in every field but not byte for byte: differ from byte')
    v1 = json.dumps({'generated_utc': 'a', 'x': 1}).encode()
    v2 = json.dumps({'generated_utc': 'b', 'x': 1}).encode()
    assert se.json_file_differences(v1, v2, (('generated_utc',),)) == []
    (only,) = se.json_file_differences(b'{"a": 1}', b'not json')
    assert only.startswith('not both JSON (') and 'differ from byte 0 (line 1)' in only


def test_listed_names_the_commits():
    commits = [{'commit': 'cdba182'}, {'commit': 'dc5e2a3'}]
    assert se.listed([], commits, 's') == 'equal'
    assert se.listed(['a: 1 and 2'], commits, '2026-10-04T02:15:55+00:00') == (
        '1 difference(s): a: 1 and 2 [GW and RD commits since '
        '2026-10-04T02:15:55+00:00: cdba182, dc5e2a3]')
    line = se.listed([f'k{i}' for i in range(5)], [], 's')
    assert line == '5 difference(s): k0; k1; k2; and 2 more [GW and RD commits since s: none]'
    assert se.listed(['a'], None, 's').endswith('[GW and RD commits since s: git log unavailable]')


def test_parse_git_log_and_commits_since(monkeypatch):
    text = ('dc5e2a3\t2026-10-13T02:31:12+03:00\tS11 stage: a\tsubject with a tab\n'
            '\n'
            'cdba182\t2026-10-04T05:48:33+03:00\tstage E\n')
    assert se.parse_git_log(text) == [
        {'commit': 'dc5e2a3', 'date': '2026-10-13T02:31:12+03:00',
         'subject': 'S11 stage: a\tsubject with a tab'},
        {'commit': 'cdba182', 'date': '2026-10-04T05:48:33+03:00', 'subject': 'stage E'}]
    logs = {'gw.py': 'dc5e2a3\t2026-10-13T02:31:12+03:00\tS11\n'
                     'cdba182\t2026-10-04T05:48:33+03:00\tstage E\n',
            # one commit made in another zone: 02:00Z, after cdba182's 02:48Z
            'rd.py': 'cdba182\t2026-10-04T05:48:33+03:00\tstage E\n'
                     'aaaaaaa\t2026-10-04T03:00:00+01:00\tother zone\n'}
    seen = []

    class Done:
        def __init__(self, out):
            self.stdout, self.returncode = out, 0

    def fake_run(argv, **kw):
        seen.append(argv)
        return Done(logs[argv[-1]])
    monkeypatch.setattr(se.subprocess, 'run', fake_run)
    got = se.commits_since('2026-10-04T02:15:55+00:00', ('gw.py', 'rd.py'))
    assert [(c['commit'], c['paths']) for c in got] == [
        ('aaaaaaa', ['rd.py']), ('cdba182', ['gw.py', 'rd.py']), ('dc5e2a3', ['gw.py'])]
    assert seen[0][3:] == ['log', '--since=2026-10-04T02:15:55+00:00',
                           '--format=%h%x09%cI%x09%s', '--', 'gw.py']
    monkeypatch.setattr(se.subprocess, 'run',
                        lambda *a, **k: type('R', (), {'returncode': 128, 'stdout': ''})())
    assert se.commits_since('x', ('gw.py',)) is None


def test_gw_record_names_its_scripts_and_inputs(tmp_path):
    def sha(rel):
        with open(os.path.join(REPO_ROOT, rel), 'rb') as f:
            return hashlib.sha256(f.read()).hexdigest()
    se.Check('gw', [0], [1200], {'k': [0], 'cut': [1200]}, tmp_path, {})
    rec = json.loads((tmp_path / 'verdict.json').read_text())
    assert rec['scripts_sha256'] == {
        'experiments/corpus/stage_equiv.py': sha('experiments/corpus/stage_equiv.py'),
        'experiments/analysis/graph_walls.py': sha('experiments/analysis/graph_walls.py')}
    assert list(rec['inputs_sha256']) == [
        'experiments/analysis/bag_overlap.py', 'experiments/slam/fit_world_transform.py',
        'experiments/analysis/robot_divergence.py', 'experiments/analysis/trinary_map.py',
        'worlds/gen/room_knowledge.sdf', 'worlds/gen/room_knowledge.truth.json']
    assert rec['partial'] is True
    assert se.ignored_fields('gw')['world vs no world'] == [
        'graph JSONs: none, byte for byte', 'validation: generated_utc',
        'validation: spawn_rev', 'validation: room']


# A whole GW check over synthetic outputs: Check.run replaced by a writer of
# what GW would write, and the base tree by one that extracts nothing, so
# nothing runs.

GRAPH = {s: (json.dumps({'map': s, 'segments': [{'p0': [0.0, 1.0]}]}, indent=2)
             + '\n').encode() for s in GW_STEMS}
VALIDATION = {'spawn_rev': '08617b2', 'provenance': {'cell_centre': 'k'},
              'world': {'faces': 32}, 'predictions': {'A8_on_wall': {'held': True}},
              'per_map': {s: {'A8': {'share_assigned': 0.99}} for s in GW_STEMS},
              'generated_utc': '2026-10-25T00:00:00+00:00'}
COMMITS = [{'commit': 'cdba182', 'date': '2026-10-04T05:48:33+03:00',
            'subject': 'stage E', 'paths': ['gw', 'rd']}]
BASE = {'rev': 'HEAD', 'commit': 'f' * 40,
        'script': 'experiments/analysis/graph_walls.py', 'script_sha256': 'a' * 64}


class FakeTree:
    """BaseTree without git: an empty root, the links only recorded."""

    def __init__(self, commit, root, repo=None):
        self.commit, self.root, self.links = commit, Path(root), {}

    def extract(self):
        self.root.mkdir(parents=True)

    def link(self, inputs, writes):
        self.links = {i: f'/repo/{i}' for i in inputs}


class BrokenTree(FakeTree):
    def link(self, inputs, writes):
        raise se.BaseTreeError('experiments/maps, an input, is not in /repo')


def gw_check(tmp_path, monkeypatch, pairs, world_graph=None, world_validation=None,
             base_graph=None, base_validation=None, tree=FakeTree):
    stems = [se.gw_stem(k, c) for k, c in pairs]

    def fake_run(self, name, argv, log, cwd=None):
        base = '--out' not in argv                     # B2's line itself: the base run
        out = (Path(cwd) / 'experiments' / 'logs' / 'graph_walls' if base
               else Path(argv[argv.index('--out') + 1]))
        out.mkdir(parents=True)
        room = '--world-path' in argv
        for s in stems:
            data = GRAPH[s]
            if room and world_graph:
                data = world_graph(s, data)
            if base and base_graph:
                data = base_graph(s, data)
            (out / f'{s}.json').write_bytes(data)
        v = json.loads(json.dumps(VALIDATION))
        v['per_map'] = {s: v['per_map'][s] for s in stems}
        if room:
            v = {'spawn_rev': None, 'room': {'world': 'w'},
                 **{k: x for k, x in v.items() if k != 'spawn_rev'}}
            v['generated_utc'] = '2026-10-25T00:00:13+00:00'
            if world_validation:
                world_validation(v)
        if base:
            v['generated_utc'] = '2026-10-25T00:00:26+00:00'
            if base_validation:
                base_validation(v)
        (out / '_validation_20261025T000000Z.json').write_text(json.dumps(v, indent=2))
        Path(log).write_text('')
        entry = {'name': name, 'argv': argv, 'log': str(log), 'exit': 0,
                 'cwd': str(cwd)}
        self.record['runs'].append(entry)
        return entry

    monkeypatch.setattr(se.Check, 'run', fake_run)
    monkeypatch.setattr(se, 'BaseTree', tree)
    monkeypatch.setattr(se, 'commits_since', lambda since, paths: COMMITS)
    stored_graphs = dict(GRAPH)
    stored_graphs[GW_STEMS[3]] = (json.dumps(
        {'map': GW_STEMS[3], 'segments': [{'p0': [0.0, 1.5]}]}, indent=2) + '\n').encode()
    stored = {'validation': dict(VALIDATION, generated_utc='2026-10-04T02:15:55+00:00',
                                 predictions={'A8_on_wall': {'held': False}}),
              'graph_bytes': stored_graphs, 'base': dict(BASE)}
    folder = tmp_path / 'equiv'
    folder.mkdir()
    ks = sorted({k for k, _c in pairs})
    cuts = sorted({c for _k, c in pairs})
    check = se.Check('gw', ks, cuts, {'k': ks, 'cut': cuts}, folder, {})
    check.gw(pairs, stored)
    return check, {c['name']: c for c in check.record['comparisons']}


def test_the_gw_check_gates_its_runs_and_only_reports_b2(tmp_path, monkeypatch, capsys):
    check, by = gw_check(tmp_path, monkeypatch, [(0, 240), (0, 1200)])
    s240, s1200 = GW_STEMS[2], GW_STEMS[3]
    for s in (s240, s1200):
        assert by[f'gw {s} world vs no world, graph JSON']['result'] == 'PASS'
        assert by[f'gw {s} base vs no world, graph JSON']['result'] == 'PASS'
    v = by['gw world vs no world, validation']
    assert (v['result'], v['gated']) == ('PASS', True)
    assert v['detail'] == 'equal but generated_utc, spawn_rev, room (exits 0 and 0)'
    b = by['gw base vs no world, validation']
    assert (b['result'], b['gated'], b['detail']) == (
        'PASS', True, 'equal but generated_utc (exits 0 and 0)')
    # The base run: B2's line itself, from the base tree, its inputs linked;
    # the commit's full hash and its GW's sha256 recorded.
    base_run = check.record['runs'][0]
    assert base_run['argv'] == se.gw_argv([(0, 240), (0, 1200)])
    assert base_run['cwd'] == str(tmp_path / 'equiv' / 'base')
    rec = check.record['base']
    assert (rec['commit'], rec['script_sha256'], rec['not_run']) == ('f' * 40, 'a' * 64, None)
    assert rec['writes'] == ['experiments/logs/graph_walls']
    assert list(rec['links']) == se.gw_base_inputs([(0, 240), (0, 1200)])
    # B2's: k0 cut240 equal; k0 cut1200 differs, listed with the commits and
    # marked as in the base run too.
    same = by[f'gw {s240} no world vs B2, graph JSON']
    assert (same['result'], same['gated'], same['differences']) == ('SAME', False, [])
    diff = by[f'gw {s1200} no world vs B2, graph JSON']
    assert (diff['result'], diff['gated']) == ('DIFF', False)
    assert diff['differences'] == [{'difference': 'segments.0.p0.1: 1.0 and 1.5',
                                    'in_base_run': True}]
    assert diff['commits'] == ['cdba182']
    assert diff['detail'] == (
        '1 difference(s): segments.0.p0.1: 1.0 and 1.5 (also in the base run) '
        '[GW and RD commits since 2026-10-04T02:15:55+00:00: cdba182]')
    # Partial: the stored predictions differ, and are left out with the other maps.
    b2v = by['gw no world vs B2 _validation_20261004T021555Z.json']
    assert (b2v['result'], b2v['ignored']) == ('SAME', ['generated_utc', 'predictions'])
    assert check.record['b2_comparison']['commits_since'] == COMMITS

    capsys.readouterr()
    assert check.finish() == 0                     # a DIFF never fails the check
    out = capsys.readouterr().out
    assert 'PARTIAL PASS: 6 passed, 0 failed, 0 not available; not gated, against B2: ' \
           '2 equal, 1 differ;' in out
    assert check.record['counts'] == {'PASS': 6, 'FAIL': 0, 'N/A': 0, 'SAME': 2, 'DIFF': 1}
    names = sorted(p.name for p in (tmp_path / 'equiv').iterdir())
    assert names == ['base', 'gw_base.log', 'gw_noworld.log', 'gw_world.log', 'noworld',
                     'verdict.json', 'world']


def test_the_gw_check_fails_on_any_other_difference(tmp_path, monkeypatch, capsys):
    s = GW_STEMS[19]
    check, by = gw_check(
        tmp_path, monkeypatch, [(4, 1200)],
        world_graph=lambda stem, data: data.replace(b'0.0,', b'0.1,'),
        world_validation=lambda v: v['world'].update(faces=40))
    g = by[f'gw {s} world vs no world, graph JSON']
    assert g['result'] == 'FAIL' and g['detail'].startswith('differ from byte')
    v = by['gw world vs no world, validation']
    assert v['result'] == 'FAIL' and 'world.faces: 32 and 40' in v['detail']
    capsys.readouterr()
    assert check.finish() == 1
    assert check.record['verdict'] == 'PARTIAL FAIL'


def test_the_base_run_catches_a_change_that_moves_both_runs(tmp_path, monkeypatch, capsys):
    """The base commit's GW wrote other bytes: the world pair still agrees,
    the base gates fail, and B2's difference is marked as not in the base run."""
    s = GW_STEMS[3]
    check, by = gw_check(
        tmp_path, monkeypatch, [(0, 1200)],
        base_graph=lambda stem, data: data.replace(b'1.0\n', b'1.5\n'),
        base_validation=lambda v: v['per_map'][s]['A8'].update(share_assigned=0.5))
    assert by[f'gw {s} world vs no world, graph JSON']['result'] == 'PASS'
    assert by[f'gw {s} base vs no world, graph JSON']['result'] == 'FAIL'
    b = by['gw base vs no world, validation']
    assert b['result'] == 'FAIL'
    assert f'per_map.{s}.A8.share_assigned: 0.5 and 0.99' in b['detail']
    # B2 stored 1.5, as the base run wrote: the difference is not in the base run.
    diff = by[f'gw {s} no world vs B2, graph JSON']
    assert diff['differences'] == [{'difference': 'segments.0.p0.1: 1.0 and 1.5',
                                    'in_base_run': False}]
    assert '(not in the base run)' in diff['detail']
    capsys.readouterr()
    assert check.finish() == 1


def test_a_base_tree_that_cannot_be_built_fails_its_gates(tmp_path, monkeypatch, capsys):
    s = GW_STEMS[3]
    check, by = gw_check(tmp_path, monkeypatch, [(0, 1200)], tree=BrokenTree)
    why = 'no base run: experiments/maps, an input, is not in /repo'
    assert by[f'gw {s} base vs no world, graph JSON'] == {
        'name': f'gw {s} base vs no world, graph JSON', 'result': 'FAIL',
        'detail': f'not written ({why})', 'gated': True}
    assert by['gw base vs no world, validation']['result'] == 'FAIL'
    assert check.record['base']['not_run'] == 'experiments/maps, an input, is not in /repo'
    assert [r['name'] for r in check.record['runs']] == [
        'gw without --world-path', 'gw with --world-path']
    diff = by[f'gw {s} no world vs B2, graph JSON']
    assert diff['differences'][0]['in_base_run'] is None
    assert by[f'gw {s} world vs no world, graph JSON']['result'] == 'PASS'


def test_gw_takes_cut_and_its_preflight_refuses_before_anything(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(se, 'OUT_ROOT', tmp_path)
    seen = []
    monkeypatch.setattr(se, 'preflight', lambda tool, ks, cuts, env, base_rev: (
        seen.append((tool, ks, cuts, base_rev)) or (['x not found'], {})))
    with pytest.raises(SystemExit) as exc:
        se.main(['--tool', 'gw', '--k', '0', '--cut', '1200', '--cut', '60'], now=NOW)
    assert exc.value.code == 2
    assert seen == [('gw', [0], [60, 1200], 'HEAD')]
    assert 'REFUSED: nothing was run:\n  x not found' in capsys.readouterr().err
    assert list(tmp_path.iterdir()) == []
    with pytest.raises(SystemExit):
        se.main(['--tool', 'gw', '--base-rev', 'fcfce28'], now=NOW)
    assert seen[-1][3] == 'fcfce28'


@pytest.mark.parametrize('argv', [['--tool', 'crb', '--base-rev', 'HEAD'],
                                  ['--tool', 'fwt', '--base-rev', 'HEAD']])
def test_base_rev_is_for_gw_and_rh_only(argv, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(se, 'OUT_ROOT', tmp_path)
    with pytest.raises(SystemExit) as exc:
        se.main(argv, now=NOW)
    assert exc.value.code == 2
    assert '--base-rev is for --tool gw and rh' in capsys.readouterr().err
    assert list(tmp_path.iterdir()) == []


def test_mark_in_base():
    marks = se.mark_in_base(['a: 1 and 2', 'b: 3 and 4'], ['a: 1 and 2', 'c'])
    assert marks == [{'difference': 'a: 1 and 2', 'in_base_run': True},
                     {'difference': 'b: 3 and 4', 'in_base_run': False}]
    assert se.mark_in_base(['a'], None) == [{'difference': 'a', 'in_base_run': None}]
    assert se.marked(marks + se.mark_in_base(['a'], None)) == [
        'a: 1 and 2 (also in the base run)', 'b: 3 and 4 (not in the base run)',
        'a (base run not available)']


# ─────────── the base commit and its tree, on a small synthetic repo ─────────

TOOL = """\
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'experiments' / 'analysis'))
import helper
out = ROOT / 'experiments' / 'logs' / 'out'
out.mkdir(parents=True, exist_ok=True)
data = (ROOT / 'experiments' / 'logs' / 'in.txt').read_text()
(out / 'result.txt').write_text(helper.VERSION + ' ' + data)
"""
GW_PATH = 'experiments/analysis/graph_walls.py'
GIT = shutil.which('git') is not None


def git(repo, *args):
    return subprocess.run(['git', '-C', str(repo), *args], capture_output=True,
                          text=True, check=True).stdout.strip()


@pytest.fixture
def repo(tmp_path):
    """A small git repo: GW's path, a tool and the helper it imports (VERSION
    v1 committed, v2 in the working tree), an untracked input and folder."""
    r = tmp_path / 'repo'
    (r / 'experiments' / 'analysis').mkdir(parents=True)
    (r / 'experiments' / 'logs').mkdir()
    (r / GW_PATH).write_text('# GW v1\n')
    (r / 'experiments' / 'analysis' / 'tool.py').write_text(TOOL)
    (r / 'experiments' / 'analysis' / 'helper.py').write_text("VERSION = 'v1'\n")
    (r / 'experiments' / 'logs' / 'tracked.log').write_text('kept\n')
    git(tmp_path, 'init', '-q', str(r))
    git(r, 'add', '.')
    git(r, '-c', 'user.name=t', '-c', 'user.email=t@t', 'commit', '-q', '-m', 'base')
    (r / 'experiments' / 'analysis' / 'helper.py').write_text("VERSION = 'v2'\n")
    (r / 'experiments' / 'logs' / 'in.txt').write_text('data\n')
    (r / 'experiments' / 'data').mkdir()
    (r / 'experiments' / 'data' / 'x.txt').write_text('x\n')
    past = time.time_ns() - 3_600_000_000_000
    for f in (r / 'experiments').rglob('*'):
        os.utime(f, ns=(past, past), follow_symlinks=False)
    return r


@pytest.mark.skipif(not GIT, reason='no git')
def test_resolve_base_refuses_a_gw_that_is_the_working_trees(repo):
    head = git(repo, 'rev-parse', 'HEAD')
    assert se.resolve_base('HEAD', GW_PATH, repo) == (None, (
        f'{GW_PATH} at --base-rev HEAD ({head}) is byte-identical to the '
        "working tree's: a base run would compare it with itself, which proves "
        'nothing. Name the commit before its change with --base-rev'))
    (repo / GW_PATH).write_text('# GW v2\n')
    base, why = se.resolve_base('HEAD', GW_PATH, repo)
    assert why is None and len(base['commit']) == 40
    assert base == {'rev': 'HEAD', 'commit': head, 'script': GW_PATH,
                    'script_sha256': hashlib.sha256(b'# GW v1\n').hexdigest()}
    assert se.resolve_base('nosuchrev', GW_PATH, repo) == (
        None, '--base-rev nosuchrev: git names no such commit')
    assert se.resolve_base('HEAD', 'experiments/analysis/none.py', repo)[1] == (
        f'experiments/analysis/none.py is not in --base-rev HEAD ({head})')


@pytest.mark.skipif(not GIT, reason='no git')
def test_main_refuses_a_base_whose_gw_is_the_working_trees(repo, tmp_path, monkeypatch,
                                                            capsys):
    monkeypatch.setattr(se, 'REPO_ROOT', repo)
    monkeypatch.setattr(se, 'OUT_ROOT', tmp_path / 'out')
    with pytest.raises(SystemExit) as exc:
        se.main(['--tool', 'gw', '--k', '0', '--cut', '1200'], now=NOW)
    assert exc.value.code == 2
    err = capsys.readouterr().err
    assert err.startswith('REFUSED: nothing was run:')
    assert f'{GW_PATH} at --base-rev HEAD (' in err and 'is byte-identical' in err
    assert not (tmp_path / 'out').exists()


@pytest.mark.skipif(not GIT, reason='no git')
def test_a_base_tree_runs_a_tool_as_it_was_and_writes_only_inside(repo):
    head = git(repo, 'rev-parse', 'HEAD')
    check = repo / 'experiments' / 'logs' / 'b3test' / 'equiv_x'
    check.mkdir(parents=True)
    since = se.fs_now_ns()
    tree = se.BaseTree(head, check / 'base', repo)
    tree.extract()
    tree.link(['experiments/logs/in.txt'], ['experiments/logs/out'])
    assert tree.links == {'experiments/logs/in.txt': str(repo / 'experiments/logs/in.txt')}
    assert (tree.root / 'experiments' / 'logs' / 'tracked.log').is_file()
    assert not (tree.root / 'experiments' / 'logs').is_symlink()
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
    subprocess.run([sys.executable, 'experiments/analysis/tool.py'], cwd=tree.root,
                   env=env, check=True)
    # Its import is the commit's (v1, where the working tree has v2), its
    # input the linked one, and its output in the base tree only.
    assert (tree.root / 'experiments/logs/out/result.txt').read_text() == 'v1 data\n'
    assert not (repo / 'experiments' / 'logs' / 'out').exists()
    assert se.written_outside(repo / 'experiments', check, since, base=repo) == []

    # The links it refuses: a write folder or one that holds it, a path the
    # commit tracks, an input that does not exist, a path under another link.
    for inputs, says in ((['experiments/logs'], 'is or holds experiments/logs/out'),
                         (['experiments/logs/out'], 'is or holds experiments/logs/out'),
                         (['experiments/analysis/helper.py'], "'s tree already"),
                         (['experiments/logs/none.txt'], 'an input, is not in')):
        with pytest.raises(se.BaseTreeError) as exc:
            tree.link(inputs, ['experiments/logs/out'])
        assert says in str(exc.value), inputs
    tree.link(['experiments/data'], [])
    with pytest.raises(se.BaseTreeError) as exc:
        tree.link(['experiments/data/x.txt'], [])
    assert 'would sit under the link experiments/data' in str(exc.value)
    with pytest.raises(se.BaseTreeError):
        se.BaseTree(head, check / 'base', repo).extract()          # it exists


# ─────────────── every --tool: nothing written outside its folder ────────────

def test_written_outside_names_new_files_and_links_only(tmp_path):
    root = tmp_path / 'experiments'
    for rel_path in ('a/old.txt', 'a/touched.txt', 'logs/b3test/equiv_x/old.txt'):
        (root / rel_path).parent.mkdir(parents=True, exist_ok=True)
        (root / rel_path).write_text('old\n')
    outside = tmp_path / 'elsewhere'
    outside.mkdir()
    past = time.time_ns() - 3_600_000_000_000
    for f in [p for p in root.rglob('*') if p.is_file()]:
        os.utime(f, ns=(past, past))
    since = se.fs_now_ns()
    skip = root / 'logs' / 'b3test' / 'equiv_x'
    (skip / 'new.json').write_text('{}')                      # inside the check: fine
    (root / 'a' / 'touched.txt').write_text('new\n')          # rewritten
    (root / 'b').mkdir()
    (root / 'b' / 'new.pyc').write_bytes(b'')                 # written
    (root / 'b' / 'dangling').symlink_to(tmp_path / 'nowhere')
    (outside / 'in_a_linked_folder.txt').write_text('x')
    (root / 'c').symlink_to(outside)                          # a link: named, not followed
    assert se.written_outside(root, skip, since) == [
        'a/touched.txt', 'b/dangling', 'b/new.pyc', 'c']
    assert se.written_outside(root, skip, since, base=tmp_path) == [
        'experiments/a/touched.txt', 'experiments/b/dangling', 'experiments/b/new.pyc',
        'experiments/c']
    assert se.written_outside(root, skip, time.time_ns() + 10**12) == []


@pytest.mark.parametrize('tool', ['crb', 'fwt', 'gw', 'rh'])
def test_every_tool_fails_on_a_file_written_outside_its_folder(tool, tmp_path, capsys):
    root = tmp_path / 'experiments'
    folder = root / 'logs' / 'b3test' / f'equiv_{tool}_x'
    folder.mkdir(parents=True)
    check = se.Check(tool, [0], [1200], {'k': [0]}, folder, {})
    (folder / 'run.log').write_text('')                       # its own folder: fine
    assert check.start_ns <= (folder / 'run.log').stat().st_mtime_ns
    check.outside_writes(root)
    (first,) = check.record['comparisons']
    assert first['result'] == 'PASS' and first['files'] == []
    assert ('gated' in first) == (tool in ('gw', 'rh'))
    (root / 'stray.txt').write_text('')
    check.outside_writes(root)
    last = check.record['comparisons'][-1]
    assert (last['result'], last['files']) == ('FAIL', ['experiments/stray.txt'])
    assert last['detail'] == "1 file(s) newer than the check's start: experiments/stray.txt"
    capsys.readouterr()
    assert check.finish() == 1


def test_stage_equivs_imports_write_no_bytecode(tmp_path):
    """Loaded first, stage_equiv.py turns bytecode off for every import after
    it; without it the same import writes __pycache__."""
    corpus = tmp_path / 'experiments' / 'corpus'
    corpus.mkdir(parents=True)
    copy = corpus / 'stage_equiv.py'
    copy.write_text(Path(SCRIPT).read_text())
    (corpus / 'probe_mod.py').write_text('X = 1\n')
    env = {k: v for k, v in os.environ.items() if k != 'PYTHONDONTWRITEBYTECODE'}

    def probe(first):
        code = (f'import runpy, sys; sys.path.insert(0, {str(corpus)!r}); {first}'
                'import probe_mod')
        subprocess.run([sys.executable, '-c', code], env=env, check=True)
    probe(f'runpy.run_path({str(copy)!r}); ')
    assert not (corpus / '__pycache__').exists()
    probe('')
    assert (corpus / '__pycache__').is_dir()                  # the control


# ─────────────────────────── --tool rh (b4) ──────────────────────────────────
# S2 v1.2, amendment 2, rulings 2.2, 2.4 and 2.6. RH's output is lines, so
# its gates compare lines: R7's output-path lines excused by pattern when each
# names its own run's --save-map, and in a room exactly R4's anchor line and
# COVERAGE's boundary-walls line besides.

TRUTH_SHA = hashlib.sha256(
    Path(REPO_ROOT, 'worlds/gen/room_knowledge.truth.json').read_bytes()).hexdigest()
ALL_PASS = dict.fromkeys(('R9', 'R2', 'R4/R5', 'R10', 'R7', 'COVERAGE'), 'PASS')


def rh_out(stem, room_sha=None, verdicts=None, code=0,
           anchor='0: (+0.8600, +0.2800, +0.0000 deg)', r4='  compared  10  transforms',
           r10=True):
    """RH's output, abridged, as its sections print it."""
    verdicts = ALL_PASS if verdicts is None else verdicts
    lines = ['transform rate being replaced: DiffDrive 50 Hz', '',
             'R4 THE TRANSFORM IS THE TRUTH',
             (se.RH_ANCHOR_ROOM if room_sha else se.RH_ANCHOR) + anchor,
             r4, '  -> PASS', '',
             *(['R10 IS THE RIG TRANSFORM ON TIME FOR THE CONSUMERS THAT READ IT?',
                '  -> PASS', ''] if r10 else []),
             'R7 THE FINAL MAP, OUT OF THE BAG',
             f'  wrote  {stem}.pgm', f'         {stem}.png', f'         {stem}.yaml',
             f'  check it independently: python3 experiments/analysis/pgm_extent.py {stem}.pgm',
             '  -> PASS', '',
             'COVERAGE -- the true trajectory reaches the outer boundary',
             se.rh_walls_room(room_sha) if room_sha else se.RH_WALLS,
             '  -> PASS', '', '=' * 70,
             *(f'  {g:<10}{v}' for g, v in verdicts.items()),
             *([f'exit {code}'] if code is not None else []), '=' * 70]
    return '\n'.join(lines) + '\n'


def test_rh_argv_is_rdms_line():
    assert se.rh_argv(2) == [
        'python3', 'experiments/analysis/run_health.py',
        '--log', 'experiments/logs/b2maps/b2maps_k2_explore.log',
        '--baseline-log', 'experiments/logs/b2maps/b2maps_e0_explore.log',
        '--bag', 'experiments/logs/b2maps/b2maps_k2', '--robot', '2',
        '--truth-tf', '--tf-rates', '--min-sim', '1200', '--rig-lag',
        '--save-map', 'experiments/maps/b2maps_k2_online_robot2']
    assert se.rh_argv(2, 'x/y')[-2:] == ['--save-map', 'x/y']
    assert se.with_world_path(se.rh_argv(0))[-2:] == [
        '--world-path', 'worlds/gen/room_knowledge.sdf']
    assert se.rh_stored_log(4) == 'experiments/logs/b2maps/b2maps_k4_health.log'
    assert se.rh_base_inputs() == ['experiments/logs/b2maps']
    assert se.RH_WRITES == ('experiments/maps',)


def test_settle_rh_on_rdm_itself_and_a_moved_one():
    rdm = Path(REPO_ROOT, se.RDM).read_text()
    assert se.settle_rh(rdm) == []
    lines = rdm.split('\n')

    def changed(n, new):
        return '\n'.join(lines[:n - 1] + [new] + lines[n:])
    got = se.settle_rh(changed(490, '    --truth-tf --tf-rates --min-sim 1200 \\'))
    assert got == ["RDM:486-491 is not the run_health.py line this check runs: "
                   "RDM:490 reads '    --truth-tf --tf-rates --min-sim 1200 \\\\'"]
    assert se.settle_rh(changed(241, 'LOGS=experiments/logs/b3')) == [
        "RDM:241 reads 'LOGS=experiments/logs/b3', not 'LOGS=experiments/logs/b2maps'"]
    assert 'RDM:509 is not the gate table line' in se.settle_rh(
        changed(509, '| R9 | k2 fails |'))[0]
    shifted = se.settle_rh('\n' + rdm)                  # every cited line moved
    assert len(shifted) == 6 and shifted[0].startswith('RDM:486-491 is not')


def test_settle_rh_stored():
    log = rh_out(se.rh_save_map(1), r10=False, code=None).replace('\n\nR4 ', (
        '\n\nbaseline: experiments/logs/b2maps/b2maps_e0_explore.log (98.96 min)\n'
        'R9 TF TIMING HEALTH\nR2 ONE OWNER PER FRAME PAIR\n\nR4 '))
    log = log.replace('  -> PASS\n\n===', '  truth samples       47043  from '
                      '/model/robot_1/pose\n  -> PASS\n\n===')
    assert se.settle_rh_stored(log, 1) == []
    assert se.settle_rh_stored(log, 2) == [
        "it has no R7's map '  wrote  experiments/maps/b2maps_k2_online_robot2.pgm'",
        "its COVERAGE does not read robot_2's truth ('from /model/robot_2/pose')"]
    assert se.settle_rh_stored(log.replace('R2 ONE', 'R2 TWO'), 1) == [
        "it has no R2 section 'R2 ONE OWNER PER FRAME PAIR'"]


def test_rh_verdicts_reads_the_closing_block():
    assert se.rh_verdicts(rh_out('m')) == (ALL_PASS, 0)
    out = rh_out('m', verdicts=dict(ALL_PASS, R10='NOT EVALUATED'), code=3).replace(
        'exit 3', '\nno gate failed, but R10 could not run -- the run is not '
        'verified, and this is not a pass\nexit 3')
    assert se.rh_verdicts(out) == (dict(ALL_PASS, R10='NOT EVALUATED'), 3)
    assert se.rh_verdicts(rh_out('m', code=None))[1] is None     # B2's logs print no exit
    assert se.rh_verdicts('REFUSED: x\n') == (None, None)


def test_compare_rh_verdicts():
    want = se.RH_EXPECTED[0]
    assert want == {'verdicts': ALL_PASS, 'exit': 0}
    assert all(se.RH_EXPECTED[k] == want for k in range(5))
    ok, detail = se.compare_rh_verdicts(ALL_PASS, 0, 0, want)
    assert ok and detail == ('R9, R2, R4/R5, R10, R7, COVERAGE PASS, exit 0, as ruling '
                             '2.2 has them (RDM:507-515)')
    for verdicts, printed, code, says in (
            (dict(ALL_PASS, R9='FAIL'), 1, 1,
             'R9 FAIL, not PASS; printed exit 1, not 0; exit code 1, not 0'),
            ({g: v for g, v in ALL_PASS.items() if g != 'R10'}, 0, 0, 'R10 absent, not PASS'),
            (dict(ALL_PASS, R11='PASS'), 0, 0, 'R11 PASS, not absent'),
            (ALL_PASS, 0, 3, 'exit code 3, not 0'),
            (None, None, 2, 'no closing verdict block; printed exit None, not 0')):
        ok, detail = se.compare_rh_verdicts(verdicts, printed, code, want)
        assert not ok
        assert detail.startswith('verdicts differ from RDM:507-515: stop for chat: ')
        assert says in detail, detail
    assert set(se.RH_EXPECTED_SOURCES) == {*ALL_PASS, 'exit'}


def test_rh_lines_base_vs_no_world():
    stems = ('experiments/maps/b2maps_k0_online_robot0', 'equiv/noworld/b2maps_k0_online_robot0')
    a, b = rh_out(stems[0]), rh_out(stems[1])
    assert se.compare_rh_lines(a, a, stems) == (True, 'equal line for line (30 lines)')
    ok, detail = se.compare_rh_lines(a, b, stems)
    assert ok and detail == (
        "equal line for line (30 lines) but line 12 (R7's wrote line (pgm)), line 13 "
        "(R7's wrote line (png)), line 14 (R7's wrote line (yaml)), line 15 (R7's "
        "check-it line)")
    # Excused only with each run's own --save-map, in that order.
    assert not se.compare_rh_lines(a, b, stems[::-1])[0]
    assert not se.compare_rh_lines(a, rh_out('elsewhere/m'), stems)[0]
    # Any other line, a room's lines included, may not differ.
    ok, detail = se.compare_rh_lines(a, rh_out(stems[1], r4='  compared  11  transforms'),
                                     stems)
    assert not ok and detail.startswith('1 line(s) differ besides the excused ones, '
                                        'first line 5:')
    assert not se.compare_rh_lines(a, rh_out(stems[1], room_sha=TRUTH_SHA), stems)[0]
    assert se.compare_rh_lines(a, rh_out(stems[1], r10=False), stems) == (
        False, '31 and 28 lines')


def test_rh_lines_world_vs_no_world():
    stems = ('e/noworld/m', 'e/world/m')
    a, b = rh_out(stems[0]), rh_out(stems[1], room_sha=TRUTH_SHA)
    ok, detail = se.compare_rh_lines(a, b, stems, TRUTH_SHA)
    assert ok, detail
    assert detail.startswith("equal line for line (30 lines) but line 4 (R4's anchor line), "
                             "line 12 (R7's wrote line (pgm))")
    assert detail.endswith("line 19 (COVERAGE's boundary-walls line)")
    excused, other = se.rh_line_differences(a, b, stems, TRUTH_SHA)
    assert other == [] and [d['line'] for d in excused] == [4, 12, 13, 14, 15, 19]
    assert excused[0] == {'line': 4, 'kind': "R4's anchor line",
                          'first': '  anchor A = spawn of robot_0: (+0.8600, +0.2800, +0.0000 deg)',
                          'second': '  anchor A = truth-file spawn of robot_0: '
                                    '(+0.8600, +0.2800, +0.0000 deg)'}
    assert se.rh_walls_room(TRUTH_SHA) == (
        '  boundary walls      wall_north, wall_south, wall_east, wall_west  (truth file '
        f'worlds/gen/room_knowledge.truth.json (sha256 {TRUTH_SHA[:12]}…))')
    # Exactly the two room lines: neither may be missing, and each is
    # relabelled with the rest of the line equal.
    no_walls = b.replace(se.rh_walls_room(TRUTH_SHA), se.RH_WALLS)
    ok, detail = se.compare_rh_lines(a, no_walls, stems, TRUTH_SHA)
    assert not ok and detail == ('the room\'s lines are ["R4\'s anchor line"]: it must '
                                 "change exactly R4's anchor line and COVERAGE's "
                                 'boundary-walls line (S2 v1.2, ruling 2.6)')
    assert not se.compare_rh_lines(a, rh_out(stems[1]), stems, TRUTH_SHA)[0]
    moved = rh_out(stems[1], room_sha=TRUTH_SHA, anchor='0: (+1.5000, +0.3000, +0.0000 deg)')
    assert not se.compare_rh_lines(a, moved, stems, TRUTH_SHA)[0]
    assert not se.compare_rh_lines(a, rh_out(stems[1], room_sha='0' * 64), stems,
                                   TRUTH_SHA)[0]


def test_rh_as_rdm_paths_reads_only_r7s_lines():
    out = rh_out('e/noworld/m') + 'e/noworld/m elsewhere\n'
    got = se.rh_as_rdm_paths(out, 'e/noworld/m', 3)
    assert got == rh_out('experiments/maps/b2maps_k3_online_robot3') + 'e/noworld/m elsewhere\n'
    assert se.rh_as_rdm_paths(out, 'other', 3) == out


def test_line_hunks_and_rh_mark_in_base():
    b2 = 'a\nb\nc\nd\n'
    hunks = se.line_hunks(b2, 'a\nB\nc\nd\ne\n')
    assert [h['text'] for h in hunks] == [
        "B2 line 2, run line 2, changed: 'b'",
        "B2 none (after line 4), run line 5, only in this run: 'e'"]
    assert se.line_hunks(b2, 'a\nd\n')[0]['text'] == "B2 lines 2-3, run none (after line 1), " \
                                                     "only in B2: 'b'"
    assert se.line_hunks(b2, b2) == []
    base = se.line_hunks(b2, 'x\na\nB\nc\nd\n')          # B shifted by a line
    marks = se.rh_mark_in_base(hunks, base)
    assert [m['in_base_run'] for m in marks] == [True, False]
    assert marks[0] == {'difference': "B2 line 2, run line 2, changed: 'b'",
                        'in_base_run': True, 'b2_lines': ['b'], 'run_lines': ['B']}
    assert [m['in_base_run'] for m in se.rh_mark_in_base(hunks, None)] == [None, None]


def test_listed_names_the_tool():
    assert se.listed(['x'], [], 's', 'RH') == '1 difference(s): x [RH commits since s: none]'


def test_rh_record_names_its_scripts_inputs_and_ignored_lines(tmp_path):
    def sha(rel):
        return hashlib.sha256(Path(REPO_ROOT, rel).read_bytes()).hexdigest()
    se.Check('rh', [0], [], {'k': [0]}, tmp_path, {})
    rec = json.loads((tmp_path / 'verdict.json').read_text())
    assert rec['scripts_sha256'] == {
        'experiments/corpus/stage_equiv.py': sha('experiments/corpus/stage_equiv.py'),
        'experiments/analysis/run_health.py': sha('experiments/analysis/run_health.py')}
    assert list(rec['inputs_sha256']) == [
        'experiments/analysis/bag_overlap.py', 'experiments/slam/check_run_bag.py',
        'experiments/analysis/trinary_map.py', 'experiments/analysis/attribute_tf_drop.py',
        'worlds/gen/room_knowledge.sdf', 'worlds/gen/room_knowledge.truth.json']
    assert rec['spec'].startswith('docs/specs/SPEC_b3_step2.md v1.2')
    ign = se.ignored_fields('rh')
    assert ign['world vs no world'][:2] == [
        "R4's anchor line, 'truth-file spawn' for 'spawn', the rest of the line equal",
        "COVERAGE's boundary-walls line, the truth file for knowledge_world.sdf"]
    assert len(ign['world vs no world']) == 6 and len(ign['base vs no world']) == 4
    assert ign['no world, verdicts'] == []


# A whole RH check over synthetic outputs: Check.run replaced by a writer of
# what RH would print and save, and the base tree by FakeTree.

RH_BASE = {'rev': 'HEAD', 'commit': 'e' * 40,
           'script': 'experiments/analysis/run_health.py', 'script_sha256': 'b' * 64}
RH_COMMITS = [{'commit': '8c002a4', 'date': '2026-09-28T13:29:42+03:00',
               'subject': 'run_health: gate R4 on the analysis window', 'paths': ['rh']}]


def rh_check(tmp_path, monkeypatch, ks, change=None, tree=FakeTree):
    """`change(kind, k, text)` edits what one run prints, kind 'base',
    'noworld' or 'world'; it may return (text, exit)."""
    def fake_run(self, name, argv, log, cwd=None):
        kind = 'base' if cwd is not None else (
            'world' if '--world-path' in argv else 'noworld')
        k = int(argv[argv.index('--robot') + 1])
        stem = argv[argv.index('--save-map') + 1]
        where = Path(cwd) if cwd is not None else se.REPO_ROOT
        assert (where / stem).resolve().is_relative_to(tmp_path)   # never the repo
        for ext in ('.pgm', '.png', '.yaml'):
            f = where / f'{stem}{ext}'
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_bytes(b'map')
        text = rh_out(stem, room_sha=TRUTH_SHA if kind == 'world' else None,
                      anchor=f'{k}: (+0.8600, +0.2800, +0.0000 deg)')
        code = 0
        if change:
            got = change(kind, k, text)
            text, code = got if isinstance(got, tuple) else (got, code)
        Path(log).write_text(text)
        entry = {'name': name, 'argv': argv, 'log': str(log), 'exit': code,
                 'cwd': str(where)}
        self.record['runs'].append(entry)
        return entry

    monkeypatch.setattr(se.Check, 'run', fake_run)
    monkeypatch.setattr(se, 'BaseTree', tree)
    monkeypatch.setattr(se, 'commits_since', lambda since, paths: RH_COMMITS)
    stored = {'base': dict(RH_BASE), 'rdm_sha256': 'd' * 64,
              'logs': {k: rh_out(se.rh_save_map(k), r4='  at the recording edge  32',
                                 anchor=f'{k}: (+0.8600, +0.2800, +0.0000 deg)',
                                 r10=False, code=None,
                                 verdicts={g: v for g, v in ALL_PASS.items() if g != 'R10'})
                       for k in ks},
              'since': {k: '2026-09-22T23:17:28+00:00' for k in ks}}
    folder = tmp_path / 'equiv'
    folder.mkdir()
    check = se.Check('rh', ks, [], {'k': ks}, folder, {})
    check.rh(ks, stored)
    return check, {c['name']: c for c in check.record['comparisons']}


def test_the_rh_check_gates_its_runs_and_only_reports_b2(tmp_path, monkeypatch, capsys):
    check, by = rh_check(tmp_path, monkeypatch, [0, 3])
    for k in (0, 3):
        w = by[f'rh k{k} world vs no world, lines']
        assert (w['result'], w['gated']) == ('PASS', True)
        assert [d['line'] for d in w['excused_lines']] == [4, 12, 13, 14, 15, 19]
        b = by[f'rh k{k} base vs no world, lines']
        assert (b['result'], b['gated']) == ('PASS', True)
        assert [d['kind'] for d in b['excused_lines']] == [
            "R7's wrote line (pgm)", "R7's wrote line (png)", "R7's wrote line (yaml)",
            "R7's check-it line"]
        for pair in ('world vs no world', 'base vs no world'):
            assert by[f'rh k{k} {pair}, exit codes']['detail'] == '0 and 0'
        v = by[f'rh k{k} no world, verdicts (S2 v1.2, ruling 2.2)']
        assert (v['result'], v['verdicts'], v['printed_exit']) == ('PASS', ALL_PASS, 0)
    # The base run: RDM's line itself, from the base tree; this tree's runs
    # with --save-map under the check's folder, the world's with --world-path.
    folder = tmp_path / 'equiv'
    names = [r['name'] for r in check.record['runs']]
    assert names == ['rh k0 at base eeeeeeeeeeee without --world-path',
                     'rh k0 without --world-path', 'rh k0 with --world-path',
                     'rh k3 at base eeeeeeeeeeee without --world-path',
                     'rh k3 without --world-path', 'rh k3 with --world-path']
    base0, no0, world0 = check.record['runs'][:3]
    assert base0['argv'] == se.rh_argv(0) and base0['cwd'] == str(folder / 'base')
    assert no0['argv'] == se.rh_argv(0, str(folder / 'noworld' / 'b2maps_k0_online_robot0'))
    assert world0['argv'] == se.with_world_path(
        se.rh_argv(0, str(folder / 'world' / 'b2maps_k0_online_robot0')))
    assert len(base0['outputs_sha256']) == 3
    assert list(base0['outputs_sha256'])[0].endswith(
        'base/experiments/maps/b2maps_k0_online_robot0.pgm')
    rec = check.record
    assert (rec['base']['commit'], rec['base']['writes'], list(rec['base']['links'])) == (
        'e' * 40, ['experiments/maps'], ['experiments/logs/b2maps'])
    assert rec['expected_verdicts']['per_k'] == {'k0': se.RH_EXPECTED[0],
                                                 'k3': se.RH_EXPECTED[3]}
    assert rec['rdm'] == {'path': se.RDM, 'sha256': 'd' * 64, 'flags': 'RDM:486-491',
                          'gate_table': 'RDM:507-515'}
    # B2's stored log: R4's line changed and R10 added since (difflib takes
    # them as one hunk), and the R10 and exit lines, all also in the base run,
    # listed with RH's commits; R7's paths read as RDM:491's, so not listed.
    d = by['rh k0 no world vs B2 b2maps_k0_health.log']
    assert (d['result'], d['gated'], d['commits']) == ('DIFF', False, ['8c002a4'])
    assert [m['difference'] for m in d['differences']] == [
        "B2 line 5, run lines 5-8, changed: '  at the recording edge  32'",
        "B2 none (after line 22), run line 26, only in this run: '  R10       PASS'",
        "B2 none (after line 24), run line 29, only in this run: 'exit 0'"]
    assert all(m['in_base_run'] for m in d['differences'])
    assert d['detail'].endswith('[RH commits since 2026-09-22T23:17:28+00:00: 8c002a4]')
    assert rec['b2_comparison']['per_k']['k0']['commits_since'] == RH_COMMITS

    capsys.readouterr()
    assert check.finish() == 0                     # a DIFF never fails the check
    out = capsys.readouterr().out
    assert 'PARTIAL PASS: 10 passed, 0 failed, 0 not available; not gated, against B2: ' \
           '0 equal, 2 differ;' in out
    assert sorted(p.name for p in folder.iterdir()) == [
        'base', 'noworld', 'rh_k0_base.log', 'rh_k0_noworld.log', 'rh_k0_world.log',
        'rh_k3_base.log', 'rh_k3_noworld.log', 'rh_k3_world.log', 'verdict.json', 'world']


def test_the_rh_check_fails_on_any_other_line(tmp_path, monkeypatch, capsys):
    def change(kind, k, text):
        return text.replace('DiffDrive 50 Hz', 'DiffDrive 51 Hz') if kind == 'world' else text
    check, by = rh_check(tmp_path, monkeypatch, [1], change)
    w = by['rh k1 world vs no world, lines']
    assert w['result'] == 'FAIL' and w['other_lines'][0]['line'] == 1
    assert by['rh k1 base vs no world, lines']['result'] == 'PASS'
    capsys.readouterr()
    assert check.finish() == 1


def test_the_rh_base_run_catches_a_change_that_moves_both_runs(tmp_path, monkeypatch,
                                                                capsys):
    """RH at the base commit printed R4 otherwise: the world pair agrees, the
    base gate fails, and B2's difference there is not in the base run."""
    def change(kind, k, text):
        if kind == 'base':
            return text.replace('  compared  10  transforms', '  at the recording edge  32'), 1
        return text
    check, by = rh_check(tmp_path, monkeypatch, [0], change)
    assert by['rh k0 world vs no world, lines']['result'] == 'PASS'
    b = by['rh k0 base vs no world, lines']
    assert b['result'] == 'FAIL' and b['other_lines'][0]['line'] == 5
    assert by['rh k0 base vs no world, exit codes'] == {
        'name': 'rh k0 base vs no world, exit codes', 'result': 'FAIL',
        'detail': '1 and 0', 'gated': True}
    marks = by['rh k0 no world vs B2 b2maps_k0_health.log']['differences']
    assert [m['in_base_run'] for m in marks] == [False, True, True]


def test_rh_verdicts_that_differ_stop_the_check_for_chat(tmp_path, monkeypatch, capsys):
    def change(kind, k, text):
        if kind != 'world':
            return text.replace('  R9        PASS', '  R9        FAIL').replace(
                'exit 0', 'exit 1'), 1
        return text.replace('  R9        PASS', '  R9        FAIL').replace(
            'exit 0', 'exit 1'), 1
    check, by = rh_check(tmp_path, monkeypatch, [2, 3, 4], change)
    v = by['rh k2 no world, verdicts (S2 v1.2, ruling 2.2)']
    assert v['result'] == 'FAIL'
    assert v['detail'] == ('verdicts differ from RDM:507-515: stop for chat: R9 FAIL, not '
                           'PASS; printed exit 1, not 0; exit code 1, not 0')
    assert by['rh k2 world vs no world, lines']['result'] == 'PASS'
    assert {r['name'].split()[1] for r in check.record['runs']} == {'k2'}
    assert check.record['stopped_for_chat'] == {
        'at': 'k2', 'why': 'verdicts differ from RDM:507-515: stop for chat',
        'not_run': ['k3', 'k4']}
    capsys.readouterr()
    assert check.finish() == 1
    out = capsys.readouterr().out
    assert out.startswith('STOPPED at k2: verdicts differ from RDM:507-515: stop for chat; '
                          'not run: k3, k4\nPARTIAL FAIL: ')


def test_an_rh_base_tree_that_cannot_be_built_fails_its_gates(tmp_path, monkeypatch, capsys):
    check, by = rh_check(tmp_path, monkeypatch, [0], tree=BrokenTree)
    why = 'no base run: experiments/maps, an input, is not in /repo'
    for what in ('lines', 'exit codes'):
        assert by[f'rh k0 base vs no world, {what}'] == {
            'name': f'rh k0 base vs no world, {what}', 'result': 'FAIL', 'detail': why,
            'gated': True}
    assert [r['name'] for r in check.record['runs']] == [
        'rh k0 without --world-path', 'rh k0 with --world-path']
    marks = by['rh k0 no world vs B2 b2maps_k0_health.log']['differences']
    assert {m['in_base_run'] for m in marks} == {None}
    assert by['rh k0 world vs no world, lines']['result'] == 'PASS'


def test_rh_takes_k_and_base_rev_and_its_preflight_refuses_before_anything(
        tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(se, 'OUT_ROOT', tmp_path)
    seen = []
    monkeypatch.setattr(se, 'preflight', lambda tool, ks, cuts, env, base_rev: (
        seen.append((tool, ks, base_rev)) or (['x not found'], {})))
    for argv in (['--tool', 'rh', '--k', '0'], ['--tool', 'rh', '--base-rev', '76d94b3']):
        with pytest.raises(SystemExit) as exc:
            se.main(argv, now=NOW)
        assert exc.value.code == 2
    assert seen == [('rh', [0], 'HEAD'), ('rh', [0, 1, 2, 3, 4], '76d94b3')]
    assert 'REFUSED: nothing was run:\n  x not found' in capsys.readouterr().err
    assert list(tmp_path.iterdir()) == []


def test_preflight_rh_settles_rdm_and_b2s_logs(tmp_path, monkeypatch):
    root = tmp_path / 'repo'
    (root / se.RDM).parent.mkdir(parents=True)
    shutil.copyfile(Path(REPO_ROOT, se.RDM), root / se.RDM)
    logs = root / se.B2_LOGS
    (logs / 'b2maps_k1').mkdir(parents=True)
    (logs / 'b2maps_k1' / 'metadata.yaml').write_text('x')
    for name in ('b2maps_k1_explore.log', 'b2maps_e0_explore.log'):
        (logs / name).write_text('x')
    stored_log = rh_out(se.rh_save_map(1), r10=False, code=None).replace('\n\nR4 ', (
        '\n\nbaseline: experiments/logs/b2maps/b2maps_e0_explore.log (98.96 min)\n'
        'R9 TF TIMING HEALTH\nR2 ONE OWNER PER FRAME PAIR\n\nR4 ')).replace(
        '  -> PASS\n\n===', '  truth samples  9  from /model/robot_1/pose\n  -> PASS\n\n===')
    (logs / 'b2maps_k1_health.log').write_text(stored_log)
    stamp = 1790118000
    os.utime(logs / 'b2maps_k1_health.log', (stamp, stamp))
    monkeypatch.setattr(se, 'REPO_ROOT', root)
    monkeypatch.setattr(se, 'resolve_base', lambda rev, script: (dict(RH_BASE, rev=rev), None))
    problems, stored = se.preflight_rh([1], [], 'HEAD')
    assert problems == []
    assert stored['logs'] == {1: stored_log}
    assert stored['since'] == {1: '2026-09-22T23:00:00+00:00'}
    assert stored['rdm_sha256'] == hashlib.sha256((root / se.RDM).read_bytes()).hexdigest()
    (logs / 'b2maps_k1_health.log').unlink()
    (logs / 'b2maps_e0_explore.log').unlink()
    (root / se.RDM).write_text('\n' + Path(REPO_ROOT, se.RDM).read_text())
    problems, _stored = se.preflight_rh([1], [], 'HEAD')
    assert problems[0].startswith(f"{se.RDM} does not settle RH's line or verdicts: "
                                  'RDM:486-491 is not')
    assert 'experiments/logs/b2maps/b2maps_e0_explore.log not found' in problems
    assert problems[-1] == 'experiments/logs/b2maps/b2maps_k1_health.log not found'
