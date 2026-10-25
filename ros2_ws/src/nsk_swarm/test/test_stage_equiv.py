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


@pytest.mark.parametrize('argv', [[], ['--tool', 'rh'], ['--tool', 'crb', '--cut', '60'],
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
def test_base_rev_is_for_gw_only(argv, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(se, 'OUT_ROOT', tmp_path)
    with pytest.raises(SystemExit) as exc:
        se.main(argv, now=NOW)
    assert exc.value.code == 2
    assert '--base-rev is for --tool gw' in capsys.readouterr().err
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


@pytest.mark.parametrize('tool', ['crb', 'fwt', 'gw'])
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
    assert ('gated' in first) == (tool == 'gw')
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
