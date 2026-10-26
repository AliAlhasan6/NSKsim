#!/usr/bin/env python3
"""Stage equivalence on B2's data, for CRB, FWT, GW and RH (SPEC_b3_step2 v1.2,
amendment 1, rulings 1.5 and 1.6, and amendment 2; item (b), b2 to b4).

Each B2 input is run twice by the same code: without --world-path, on the
command line that made B2's stored output, and with --world-path
worlds/gen/room_knowledge.sdf in place of --spawn-rev 08617b2, as
build_offline.py passes it (ruling 1.8), or added where B2's line gives no
--spawn-rev, as GW's does not. room_knowledge is the knowledge world
written as a generated room, so the two runs must agree in every field but the
provenance fields named below (X6). For CRB and FWT the run without
--world-path is also held to B2's stored output, which postdates both tools'
last commits (ruling 1.5); GW's stored output predates later commits to GW and
RD, so there the second comparison is reported, not gated.

  --tool crb   check_run_bag.py on B2's five raw bags, k0-k4, at --min-sim 1200:
               python3 experiments/slam/check_run_bag.py \\
                   --bag experiments/logs/b2maps/b2maps_k<K> --robot <K> \\
                   --spawn-rev 08617b2 --min-sim 1200
               (BAT:791-792, run from the repo root, BAT:113; RDM:460-461;
               the stored log's own first line, C2 and C4 headers).
               - the two runs equal line for line but C2's header and
                 C2's spawn line, labelled "truth-file spawn" in place of
                 "DOT_POSES" with the rest of the line equal; the verdict
                 lists those lines by number;
               - their exit codes equal;
               - the run without --world-path byte-equal to
                 experiments/logs/b2maps/b2maps_k<K>_check_ref1200.log.
  --tool fwt   fit_world_transform.py on the 20 gated extfix cut maps,
               k0-k4 x cuts 60, 120, 240, 1200:
               venv/bin/python experiments/slam/fit_world_transform.py \\
                   --run b2maps_k<K>_cut<C>_gated_extfix --robot <K> \\
                   --spawn-rev 08617b2 --bag experiments/logs/b2maps/b2maps_k<K>
               (BAT:929-930 with BAT:186; RDM:716-717; the stored JSON's run,
               spawn_rev, robots, spawn_rev_corroborated_against and
               conventions), plus --out-dir under this check's folder.
               - the two JSONs equal but generated_utc, spawn_rev,
                 spawn_source, self_check, robots.*.png and room;
               - the two PNGs byte-equal;
               - where B2 stored a fit (18 of 20; not k0 or k2 cut60, P§6.3),
                 the run without --world-path equals its JSON but
                 generated_utc and robots.*.png, and its PNG byte for byte.
  --tool gw    graph_walls.py, Parts A and B and A8-A11, on the 20 gated
               extfix cut maps in one run, k0-k4 x cuts 60, 120, 240, 1200:
               python3 experiments/analysis/graph_walls.py \\
                   --map b2maps_k0_cut60_gated_extfix_robot0 ... \\
                   --map b2maps_k4_cut1200_gated_extfix_robot4
               (RDM names no GW line, so it is settled by the stored outputs'
               own records: the validation file's spawn_rev and per_map, each
               graph JSON's map, map_sha256 and observations, and the maps
               folder, map order and output folder in the run log that wrote
               them), plus --out under this check's folder. --k and --cut keep
               only their maps' --map arguments.
               - the two runs' graph JSONs byte-equal, map by map;
               - their validation files equal but generated_utc, spawn_rev
                 and room;
               - a base run, which shows ruling 1.2 against GW as it was:
                 GW at --base-rev (default HEAD) on B2's line itself, with
                 the same --k and --cut, run from that commit's tracked
                 files, extracted with git archive into this check's base/,
                 so that its imports are that commit's. The inputs it reads
                 that git does not track are linked in (experiments/maps,
                 experiments/logs/b2maps and each map's replay config,
                 relay log and map->odom log); no folder it writes to is
                 linked, so its outputs land in base/experiments/logs/
                 graph_walls/. Its graph JSONs byte-equal the run without
                 --world-path, and its validation file equals that run's
                 but generated_utc. A --base-rev whose GW is the working
                 tree's, byte for byte, is refused at exit 2; the verdict
                 records the commit's full hash and its GW's sha256;
               - reported, not gated: the run without --world-path against
                 experiments/logs/graph_walls/_validation_20261004T021555Z.json
                 (but generated_utc) and the graph JSONs beside it, every
                 difference listed with the GW and RD commits since that
                 file's generated_utc (git log), and marked as present in
                 the base run or not. With --k or --cut only the maps run are
                 compared, and the validation's predictions, which are taken
                 over the maps run, are left out.
  --tool rh    run_health.py on B2's five runs, k0-k4, on RDM:486-491's flags
               (RUN and LOGS as RDM:240-241 set them):
               python3 experiments/analysis/run_health.py \\
                   --log experiments/logs/b2maps/b2maps_k<K>_explore.log \\
                   --baseline-log experiments/logs/b2maps/b2maps_e0_explore.log \\
                   --bag experiments/logs/b2maps/b2maps_k<K> --robot <K> \\
                   --truth-tf --tf-rates --min-sim 1200 --rig-lag \\
                   --save-map experiments/maps/b2maps_k<K>_online_robot<K>
               settled against RDM's text and B2's stored health log. Per K
               three runs, each writing its --save-map under this check's
               folder: a base run, RH at --base-rev (default HEAD) on that
               line itself, from that commit's tree as for GW (its
               experiments/maps/ inside the tree; experiments/logs/b2maps
               linked in); and this tree's RH, with --save-map moved to
               noworld/ and world/, without --world-path and with
               --world-path worlds/gen/room_knowledge.sdf (S2 v1.2, amendment
               2, rulings 2.4 and 2.6).
               - world vs no world: lines equal but exactly R4's anchor line
                 ("truth-file spawn" for "spawn", the rest equal) and
                 COVERAGE's boundary-walls line (the truth file for
                 knowledge_world.sdf); exit codes equal;
               - base vs no world: lines equal; exit codes equal;
               - in both, R7's output-path lines, which name each run's own
                 --save-map, are excused by the patterns RH_PATH_LINES fixes,
                 and only when each line names its own run's --save-map; the
                 verdict lists every excused line by number. RH prints no
                 wall-clock time;
               - the run without --world-path gives ruling 2.2's verdicts:
                 R9, R2, R4/R5, R10, R7 and COVERAGE PASS and exit 0. Any
                 difference fails the check with "verdicts differ from
                 RDM:507-515: stop for chat", and the check stops there: no
                 later K is run;
               - reported, not gated: the run without --world-path against
                 experiments/logs/b2maps/b2maps_k<K>_health.log, which
                 predates later RH commits (P§6.1), with its R7 output path
                 read as RDM:491's; every difference listed with the RH
                 commits since that log's mtime (git log), and marked as
                 present in the base run or not.

Every --tool, after its runs: a file under experiments/ but outside this
check's folder that is newer than the check's start fails the check, by name.
This script's own imports write no bytecode.

Before anything runs, every input is checked and each command line is settled
against the stored output's own record; if one cannot be, nothing runs and the
script stops at exit 2 with the reason.

It writes only under experiments/logs/b3test/equiv_<tool>_<UTC stamp>/, which
must not exist: the runs' logs, FWT's, GW's and RH's outputs (noworld/ and
world/; the base run's in base/) and verdict.json. The verdict records its own
sha256 and that of each tool script it runs (scripts_sha256), and those of the
modules the tool imports (bag_overlap.py; for GW also fit_world_transform.py,
robot_divergence.py and trinary_map.py; for RH also check_run_bag.py,
trinary_map.py and attribute_tf_drop.py) and the world pair (inputs_sha256).
It prints one line per comparison on stdout, progress on stderr. --k, and
--cut for FWT and GW, select inputs; they are recorded in the verdict, which
then says PARTIAL.

Exit 0 every gated comparison passed, 1 any failed, 2 usage or refusal.

Every tool reads bags, so source ROS first (BAT:540-549):

    source /opt/ros/jazzy/setup.bash
    source ros2_ws/install/setup.bash
    python3 experiments/corpus/stage_equiv.py --tool crb [--k K ...]
    python3 experiments/corpus/stage_equiv.py --tool fwt [--k K ...] [--cut C ...]
    python3 experiments/corpus/stage_equiv.py --tool gw [--k K ...] [--cut C ...] \\
        [--base-rev REV]
    python3 experiments/corpus/stage_equiv.py --tool rh [--k K ...] [--base-rev REV]
"""

from __future__ import annotations

import sys

# Nothing this script imports may leave bytecode under experiments/: every
# check fails on a file written there outside its own folder.
sys.dont_write_bytecode = True

import argparse  # noqa: E402
import datetime  # noqa: E402
import difflib  # noqa: E402
import hashlib  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import os  # noqa: E402
import re  # noqa: E402
import shlex  # noqa: E402
import subprocess  # noqa: E402
import tempfile  # noqa: E402
import time  # noqa: E402
from pathlib import Path, PurePosixPath  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]

OUT_ROOT = REPO_ROOT / 'experiments' / 'logs' / 'b3test'   # ruling 1.6
B2_LOGS = 'experiments/logs/b2maps'                         # BAT:176
FIT_LOGS = 'experiments/logs'                               # FWT's OUT_DIR (FWT:110-111)
MAPS = 'experiments/maps'                                   # FWT's MAPS_DIR
WORLD = 'worlds/gen/room_knowledge.sdf'
TRUTH = 'worlds/gen/room_knowledge.truth.json'
SPAWN_REV = '08617b2'                                       # BAT:118; RDM:725
REF_MIN_SIM = 1200                                          # BAT:174
KS = (0, 1, 2, 3, 4)
CUTS = (60, 120, 240, 1200)
CRB = 'experiments/slam/check_run_bag.py'
FWT = 'experiments/slam/fit_world_transform.py'
GW = 'experiments/analysis/graph_walls.py'
BO = 'experiments/analysis/bag_overlap.py'
RD = 'experiments/analysis/robot_divergence.py'
TM = 'experiments/analysis/trinary_map.py'
RH = 'experiments/analysis/run_health.py'
ATD = 'experiments/analysis/attribute_tf_drop.py'
SELF = 'experiments/corpus/stage_equiv.py'
TOOL_SCRIPTS = {'crb': (CRB,), 'fwt': (FWT,), 'gw': (GW,),
                'rh': (RH,)}                                # what each --tool runs
# The modules each tool imports from the repo, hashed beside the world pair.
TOOL_INPUTS = {'crb': (BO,), 'fwt': (BO,), 'gw': (BO, FWT, RD, TM),
               'rh': (BO, CRB, TM, ATD)}
CRB_PY = 'python3'                                          # BAT:791
FWT_PY = 'venv/bin/python'                                  # BAT:186, BAT:929
# GW's own usage line (GW's docstring). B2's records name no interpreter; with
# ROS sourced, python3 and venv/bin/python (--system-site-packages) load the
# same numpy, PyYAML and rosbag2_py.
GW_PY = 'python3'

# B2's stored GW run: GW's default --out, the validation file S2:91-93 names,
# and the run log that printed it (P§3, GW item (e)).
GW_STORED = 'experiments/logs/graph_walls'
GW_STORED_VALIDATION = f'{GW_STORED}/_validation_20261004T021555Z.json'
GW_STORED_LOG = f'{GW_STORED}/stage_f_extfix_20261004T015923Z.log'
GW_HEADER = "wall faces out of each robot's own trinary grid"   # GW's first line
# The one folder B2's GW line writes to: GW's default --out. The base run
# links no folder that is or holds it, so its outputs land in its own tree.
GW_WRITES = ('experiments/logs/graph_walls',)

# RH's line in B2's recipe, RDM:486-491, as RDM writes it, with the RUN and
# LOGS it sets at RDM:240-241; rh_argv() expands it. settle_rh() reads RDM
# before anything runs, so a recipe that moved stops the check.
RDM = 'experiments/runs/b2maps/README.md'
RH_PY = 'python3'                                           # RDM:486
RDM_RH_AT = 486
RDM_RH_BLOCK = (
    'python3 experiments/analysis/run_health.py \\',
    '    --log $LOGS/${RUN}_explore.log \\',
    '    --baseline-log $LOGS/b2maps_e0_explore.log \\',
    '    --bag $LOGS/$RUN --robot $K \\',
    '    --truth-tf --tf-rates --min-sim 1200 --rig-lag \\',
    '    --save-map experiments/maps/${RUN}_online_robot$K')
RDM_RH_VARS = {240: 'RUN=b2maps_k${K}', 241: f'LOGS={B2_LOGS}'}
# RDM's gate table (S2 v1.2, amendment 2, ruling 2.1): its header, and the two
# rows that state k0-k4's verdicts (RDM:509, RDM:513; ruling 2.2).
RDM_TABLE = {507: ('| gate | what it must say |', None),
             509: ('| R9 |', 'k0–k4 all pass'),
             513: ('| R10 |', 'k0–k4 pass')}
# The one folder B2's RH line writes to: its --save-map's (RDM:491). The base
# run links no folder that is or holds it, so its maps land in its own tree.
RH_WRITES = ('experiments/maps',)
# R7's output-path lines, as RH's report_map prints them: each names the
# run's own --save-map stem. They are the only lines two runs may differ in
# by path (ruling 2.6), and a pair of lines is excused only when both match
# the same pattern, each with its own run's --save-map as `stem`.
RH_PATH_LINES = (
    ("R7's wrote line (pgm)", re.compile(r'  wrote  (?P<stem>.+)\.pgm')),
    ("R7's wrote line (png)", re.compile(r'         (?P<stem>.+)\.png')),
    ("R7's wrote line (yaml)", re.compile(r'         (?P<stem>.+)\.yaml')),
    ("R7's check-it line", re.compile(
        r'  check it independently: python3 '
        r'experiments/analysis/pgm_extent\.py (?P<stem>.+)\.pgm')))
# The two lines a room changes (ruling 2.6), as RH prints them without one,
# and how it prints them with room_knowledge's pair.
RH_ANCHOR = '  anchor A = spawn of robot_'
RH_ANCHOR_ROOM = '  anchor A = truth-file spawn of robot_'
RH_WALLS = ('  boundary walls      wall_north, wall_south, wall_east, wall_west  '
            '(knowledge_world.sdf)')
RH_ROOM_KINDS = ("R4's anchor line", "COVERAGE's boundary-walls line")
# RH's closing block: a rule, one line per gate, its exit, a rule.
RH_RULE = '=' * 70
RH_GATE_LINE = re.compile(r'  (?P<gate>\S+)\s+(?P<verdict>PASS|FAIL|NOT EVALUATED)')
RH_EXIT_LINE = re.compile(r'exit (?P<code>\d+)')

# FWT's two cut maps that B2 never fitted (P§6.3): ruling 1.5 rests them on
# the same-commit comparison alone.
NO_STORED_FIT = frozenset({(0, 60), (2, 60)})

C2_HEADER = b'C2 SPAWN -- '
# C2's spawn line: labelled DOT_POSES without --world-path, and
# "truth-file spawn" with it, the numbers after the label unchanged.
SPAWN_LINE = b'  DOT_POSES ('
SPAWN_LINE_ROOM = b'  truth-file spawn ('

# The fields each comparison ignores, all provenance (X6; ruling 1.5). A path
# is a tuple of keys; '*' matches any one key.
FWT_PAIR_IGNORES = (('generated_utc',), ('spawn_rev',), ('spawn_source',),
                    ('self_check',), ('robots', '*', 'png'), ('room',))
FWT_B2_IGNORES = (('generated_utc',), ('robots', '*', 'png'))
GW_PAIR_IGNORES = (('generated_utc',), ('spawn_rev',), ('room',))
GW_B2_IGNORES = (('generated_utc',),)
# With --k or --cut: the predictions are taken over the maps run, so they are
# compared only on a full run.
GW_B2_PARTIAL_IGNORES = GW_B2_IGNORES + (('predictions',),)
# GW at the base commit against this tree's GW, both without --world-path.
GW_BASE_IGNORES = (('generated_utc',),)

EXIT_PASS, EXIT_FAIL, EXIT_USAGE = 0, 1, 2
PASS, FAIL, NA = 'PASS', 'FAIL', 'N/A'
# The second comparison of GW and RH, reported and never gated (ruling 1.5).
SAME, DIFF = 'SAME', 'DIFF'

# RH's verdicts without --world-path on RDM:486-491's flags, for each of k0-k4
# (S2 v1.2, amendment 2, ruling 2.2), in the order RH prints its gates, with
# their sources. Any difference fails the check and stops it for chat.
RH_GATES = ('R9', 'R2', 'R4/R5', 'R10', 'R7', 'COVERAGE')
RH_EXPECTED = {k: {'verdicts': {g: PASS for g in RH_GATES}, 'exit': 0} for k in KS}
RH_EXPECTED_SOURCES = {
    'R9': 'RDM:509 ("k0–k4 all pass"); c1f3830 ("k0 to k4 PASS")',
    'R2': 'the stored health logs of 23-26 Sep',
    'R4/R5': '8c002a4 ("All five b2maps bags: R4 PASS"); RH reports R4 and R5 '
             'as one verdict',
    'R10': 'RDM:513 ("k0–k4 pass"); d28a3df ("k0 to k4 PASS")',
    'R7': 'the stored health logs of 23-26 Sep',
    'COVERAGE': 'the stored health logs of 23-26 Sep',
    'exit': 'ruling 2.2: exit 0'}
RH_STOP = 'verdicts differ from RDM:507-515: stop for chat'


def refuse(msg: str):
    print(f'REFUSED: {msg}', file=sys.stderr)
    sys.exit(EXIT_USAGE)


def note(msg: str) -> None:
    print(msg, file=sys.stderr, flush=True)


def rel(p) -> str:
    p = Path(p)
    try:
        return str(p.resolve().relative_to(REPO_ROOT))
    except ValueError:
        return str(p)


def sha256_file(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def utc_now() -> datetime.datetime:
    return datetime.datetime.now(datetime.timezone.utc)


# ─────────────────────────── B2's command lines ──────────────────────────────

def b2_bag(k: int) -> str:
    return f'{B2_LOGS}/b2maps_k{k}'                         # BAT:648


def fwt_run(k: int, cut: int) -> str:
    return f'b2maps_k{k}_cut{cut}_gated_extfix'            # BAT:667


def crb_ref_log(k: int) -> str:
    return f'{B2_LOGS}/b2maps_k{k}_check_ref{REF_MIN_SIM}.log'   # BAT:788


def crb_argv(k: int) -> list[str]:
    """The command line that wrote B2's crb_ref_log(k) (BAT:791-792)."""
    return [CRB_PY, CRB, '--bag', b2_bag(k), '--robot', str(k),
            '--spawn-rev', SPAWN_REV, '--min-sim', str(REF_MIN_SIM)]


def fwt_argv(k: int, cut: int) -> list[str]:
    """The command line that wrote B2's fit of one cut map (BAT:929-930)."""
    return [FWT_PY, FWT, '--run', fwt_run(k, cut), '--robot', str(k),
            '--spawn-rev', SPAWN_REV, '--bag', b2_bag(k)]


def with_world(argv: list[str], world: str = WORLD) -> list[str]:
    """The same command line in a room: --world-path where --spawn-rev was."""
    i = argv.index('--spawn-rev')
    return argv[:i] + ['--world-path', world] + argv[i + 2:]


def with_out_dir(argv: list[str], out_dir: str) -> list[str]:
    return argv + ['--out-dir', out_dir]


def gw_stem(k: int, cut: int) -> str:
    return f'b2maps_k{k}_cut{cut}_gated_extfix_robot{k}'   # BAT:667-668; GW's _STEM_RE


def gw_bag(k: int, cut: int) -> str:
    """The stripped bag GW's Part B reads for this map (GW's bag_variant_of)."""
    return f'{B2_LOGS}/b2maps_k{k}_cut{cut}_gated_slamin'    # BAT:669


def gw_pairs(ks, cuts) -> list[tuple[int, int]]:
    """(K, cut) in B2's order, K first: the order of its validation's per_map."""
    return [(k, cut) for k in ks for cut in cuts]


def gw_argv(pairs) -> list[str]:
    """B2's GW command line, keeping the --map of each (K, cut) in `pairs`.

    With every pair it is the line that wrote B2's stored run: all defaults
    (--maps-dir, --out, --spawn-rev 08617b2, Parts A and B and A8-A11 on) and
    the 20 stems in B2's order. settle_gw() checks that against the record.
    """
    argv = [GW_PY, GW]
    for k, cut in pairs:
        argv += ['--map', gw_stem(k, cut)]
    return argv


def with_world_path(argv: list[str], world: str = WORLD) -> list[str]:
    """A line with no --spawn-rev, in a room: --world-path added."""
    return argv + ['--world-path', world]


def with_out(argv: list[str], out: str) -> list[str]:
    return argv + ['--out', out]


def rh_map_name(k: int) -> str:
    return f'b2maps_k{k}_online_robot{k}'                   # RDM:491, RUN at RDM:240


def rh_save_map(k: int) -> str:
    """RDM:491's --save-map: the R7 stem B2's line writes."""
    return f'{MAPS}/{rh_map_name(k)}'


def rh_stored_log(k: int) -> str:
    return f'{B2_LOGS}/b2maps_k{k}_health.log'


def rh_argv(k: int, save_map: str | None = None) -> list[str]:
    """RDM:486-491's line for robot K, with RUN and LOGS as RDM:240-241 set
    them; `save_map` in place of its --save-map, where given."""
    run = f'b2maps_k{k}'
    return [RH_PY, RH,
            '--log', f'{B2_LOGS}/{run}_explore.log',
            '--baseline-log', f'{B2_LOGS}/b2maps_e0_explore.log',
            '--bag', b2_bag(k), '--robot', str(k),
            '--truth-tf', '--tf-rates', '--min-sim', str(REF_MIN_SIM), '--rig-lag',
            '--save-map', rh_save_map(k) if save_map is None else save_map]


def rh_base_inputs() -> list[str]:
    """What RH's B2 line reads that git does not track: the explore logs and
    the bags, all in experiments/logs/b2maps. The launch file and the nav2
    params are tracked, and the burger SDF is ROS's own."""
    return [B2_LOGS]


# ──────────────────── settling a command line by its record ──────────────────

def settle_crb(text: bytes, k: int) -> list[str]:
    """What in B2's stored CRB log contradicts crb_argv(k); empty if nothing.

    The log carries its bag, robot, spawn rev and --min-sim in its first line
    and its C2 and C4 headers.
    """
    lines = text.split(b'\n')
    problems = []
    first = f'checking {b2_bag(k)} as a single-explorer run, robot_{k}'.encode()
    if lines[0] != first:
        problems.append(f'its first line is {lines[0]!r}, not {first!r}')
    c2 = [ln for ln in lines if ln.startswith(C2_HEADER)]
    tail = f'of DOT_POSES @ {SPAWN_REV}'.encode()
    if len(c2) != 1 or not c2[0].startswith(f'C2 SPAWN -- robot_{k} '.encode()) \
            or not c2[0].endswith(tail):
        problems.append(f'its C2 header {c2!r} does not name robot_{k} and '
                        f'DOT_POSES @ {SPAWN_REV}')
    c4 = (f'C4 BUDGET -- at least {REF_MIN_SIM} s of SIM time after '
          f'robot_{k} was first commanded').encode()
    if c4 not in lines:
        problems.append(f'it has no C4 header at --min-sim {REF_MIN_SIM}')
    return problems


def settle_fwt(record: dict, k: int, cut: int) -> list[str]:
    """What in B2's stored fit contradicts fwt_argv(k, cut); empty if nothing."""
    verdict = record.get('verdict') if isinstance(record.get('verdict'), dict) else {}
    robots = record.get('robots') if isinstance(record.get('robots'), dict) else {}
    want = [('run', record.get('run'), fwt_run(k, cut)),
            ('spawn_rev', record.get('spawn_rev'), SPAWN_REV),
            ('spawn_rev_corroborated_against',
             record.get('spawn_rev_corroborated_against'), b2_bag(k)),
            ('robots', sorted(robots), [f'robot_{k}']),
            ('verdict.conventions_considered',
             verdict.get('conventions_considered'), ['A', 'B'])]
    return [f'{name} is {got!r}, not {exp!r}' for name, got, exp in want
            if got != exp]


def stored_fits(logs_dir: Path, run: str) -> list[Path]:
    """B2's fits of one run: world_fit_<run>_<stamp>.json (FWT:1169)."""
    pat = re.compile(rf'world_fit_{re.escape(run)}_\d{{8}}T\d{{6}}Z\.json')
    return sorted(p for p in Path(logs_dir).glob(f'world_fit_{run}_*.json')
                  if pat.fullmatch(p.name))


def gw_log_section(text: str, validation_name: str) -> list[str] | None:
    """The lines of the GW run in a log that wrote `validation_name`: from
    GW's first line to its 'wrote ...' line naming that file. None if no run
    in the log wrote it."""
    lines = text.split('\n')
    end = next((i for i in range(len(lines) - 1, -1, -1)
                if lines[i].startswith('wrote ')
                and lines[i].endswith('/' + validation_name)), None)
    if end is None:
        return None
    start = next((i for i in range(end, -1, -1)
                  if lines[i].startswith(GW_HEADER)), None)
    return None if start is None else lines[start:end + 1]


def settle_gw(validation: dict, graphs: dict, pgm_sha: dict,
              log_text: str) -> list[str]:
    """What in B2's stored GW run contradicts gw_argv() over all 20 maps;
    empty if nothing.

    `graphs` maps each stem to its stored graph JSON, parsed, and `pgm_sha` to
    the sha256 of experiments/maps/<stem>.pgm today. The records carry: the
    spawn rev (validation spawn_rev); the maps and their order (per_map, the
    log's summary lines); Part B on (each graph's observations, read from
    GW's default bags folder); the maps folder (the log's maps line, and each
    graph's map_sha256 against the map there); the output folder (where the
    files sit, and the log's wrote line).
    """
    pairs = gw_pairs(KS, CUTS)
    stems = [gw_stem(k, cut) for k, cut in pairs]
    problems = []
    if validation.get('spawn_rev') != SPAWN_REV:
        problems.append(f"its validation's spawn_rev is "
                        f"{validation.get('spawn_rev')!r}, not {SPAWN_REV!r}")
    per_map = validation.get('per_map')
    if not isinstance(per_map, dict) or list(per_map) != stems:
        problems.append("its validation's per_map does not list the 20 gated "
                        "extfix maps in B2's order")
    for (k, cut), stem in zip(pairs, stems):
        g = graphs.get(stem)
        if not isinstance(g, dict):
            problems.append(f'no stored graph JSON {GW_STORED}/{stem}.json')
            continue
        if g.get('map') != stem:
            problems.append(f'{stem}.json is the graph of {g.get("map")!r}')
        obs = g.get('observations')
        if not isinstance(obs, dict):
            problems.append(f'{stem}.json has no observations: Part B did not '
                            'run (--no-obs)')
        elif obs.get('bag') != gw_bag(k, cut) or obs.get('broken_on_purpose') is not None:
            problems.append(f"{stem}.json's Part B read {obs.get('bag')!r}, "
                            f"broken_on_purpose {obs.get('broken_on_purpose')!r}, "
                            f'not {gw_bag(k, cut)!r} unbroken')
        if pgm_sha.get(stem) is None or g.get('map_sha256') != pgm_sha[stem]:
            problems.append(f'{stem}.json was made from a map with sha256 '
                            f'{str(g.get("map_sha256"))[:12]}…, not '
                            f'{MAPS}/{stem}.pgm')
    name = Path(GW_STORED_VALIDATION).name
    section = gw_log_section(log_text, name)
    if section is None:
        problems.append(f'{GW_STORED_LOG} has no GW run that wrote {name}')
        return problems
    maps_line = f'  maps: {REPO_ROOT / MAPS}'
    if maps_line not in section:
        problems.append(f'its run log has no line {maps_line!r}')
    order = [ln.split()[0] for ln in section
             if len(ln.split()) > 1 and ln.split()[1] == 'segs']
    if order != stems:
        problems.append('its run log extracted '
                        f'{order[:2]}… ({len(order)} maps), not the 20 gated '
                        "extfix maps in B2's order")
    wrote = f'wrote {len(stems)} graph JSON files to {REPO_ROOT / GW_STORED}'
    if wrote not in section:
        problems.append(f'its run log has no line {wrote!r}')
    return problems


def settle_rh(rdm_text: str) -> list[str]:
    """What in RDM's text contradicts rh_argv() and ruling 2.2's sources;
    empty if nothing. RDM:486-491 must be the line rh_argv() expands, with
    RUN and LOGS as RDM:240-241 set them, and RDM:507-515 the gate table whose
    R9 and R10 rows state k0-k4's verdicts (rulings 2.1 and 2.2)."""
    lines = rdm_text.split('\n')

    def line(n):
        return lines[n - 1] if 0 < n <= len(lines) else None
    problems = []
    end = RDM_RH_AT + len(RDM_RH_BLOCK) - 1
    got = tuple(lines[RDM_RH_AT - 1:end])
    if got != RDM_RH_BLOCK:
        first = next((RDM_RH_AT + i for i, (a, b) in enumerate(zip(got, RDM_RH_BLOCK))
                      if a != b), RDM_RH_AT + min(len(got), len(RDM_RH_BLOCK)))
        problems.append(f'RDM:{RDM_RH_AT}-{end} is not the run_health.py line this '
                        f'check runs: RDM:{first} reads {line(first)!r}')
    for n, want in RDM_RH_VARS.items():
        text = line(n)
        if text is None or text.split('#')[0].strip() != want:
            problems.append(f'RDM:{n} reads {text!r}, not {want!r}')
    for n, (start, says) in RDM_TABLE.items():
        text = line(n)
        if text is None or not text.startswith(start) or (says and says not in text):
            want = f'{start} ... {says}' if says else start
            problems.append(f'RDM:{n} is not the gate table line {want!r} '
                            '(S2 v1.2, rulings 2.1-2.2)')
    return problems


def settle_rh_stored(text: str, k: int) -> list[str]:
    """What in B2's stored health log contradicts rh_argv(k); empty if nothing.
    The log predates R10 and R9's window, so it shows only what RH printed
    then: the baseline log (--baseline-log), R9 (--log), R2 (--tf-rates), R4
    (--truth-tf), R7's map (--save-map) and COVERAGE's robot (--bag, --robot)."""
    lines = text.split('\n')
    problems = []
    for want, what in ((f'baseline: {B2_LOGS}/b2maps_e0_explore.log (', 'baseline line'),
                       ('R9 TF TIMING HEALTH', 'R9 section'),
                       ('R2 ONE OWNER PER FRAME PAIR', 'R2 section'),
                       ('R4 THE TRANSFORM IS THE TRUTH', 'R4 section'),
                       (f'  wrote  {rh_save_map(k)}.pgm', "R7's map")):
        if not any(ln.startswith(want) for ln in lines):
            problems.append(f'it has no {what} {want!r}')
    tail = f'from /model/robot_{k}/pose'
    if not any(ln.startswith('  truth samples') and ln.endswith(tail) for ln in lines):
        problems.append(f"its COVERAGE does not read robot_{k}'s truth ({tail!r})")
    return problems


def stored_validation_for(stored: dict, stems: list[str], partial: bool):
    """(B2's stored validation as a run over `stems` compares with it, the
    fields left out). With --k or --cut only those maps' per_map entries, and
    no predictions, which are taken over the maps run."""
    if not partial:
        return stored, GW_B2_IGNORES
    out = dict(stored)
    out['per_map'] = {s: stored['per_map'][s] for s in stems
                      if s in stored.get('per_map', {})}
    return out, GW_B2_PARTIAL_IGNORES


def parse_git_log(text: str) -> list[dict]:
    """`git log --format=%h%x09%cI%x09%s` lines as {commit, date, subject}."""
    out = []
    for line in text.splitlines():
        if line.strip():
            commit, date, subject = line.split('\t', 2)
            out.append({'commit': commit, 'date': date, 'subject': subject})
    return out


def commits_since(since: str, paths) -> list[dict] | None:
    """The commits since `since` (committer date) that touch any of `paths`,
    oldest first, each with the paths it touches. None if git cannot say."""
    found: dict[str, dict] = {}
    for path in paths:
        try:
            p = subprocess.run(['git', '-C', str(REPO_ROOT), 'log',
                                f'--since={since}', '--format=%h%x09%cI%x09%s',
                                '--', path], capture_output=True, text=True)
        except FileNotFoundError:
            return None
        if p.returncode != 0:
            return None
        for c in parse_git_log(p.stdout):
            found.setdefault(c['commit'], dict(c, paths=[]))['paths'].append(path)
    return sorted(found.values(),
                  key=lambda c: (datetime.datetime.fromisoformat(c['date']),
                                 c['commit']))


# ──────────────────── a base run: a tool as it was at a commit ───────────────

def resolve_base(rev: str, script: str, repo: Path | None = None):
    """(the base run's commit, None) or (None, why it is refused).

    The commit is recorded with its full hash and the sha256 of `script` there.
    A script byte-identical to the working tree's is refused: a base run would
    compare the tool with itself, which proves nothing.
    """
    repo = REPO_ROOT if repo is None else Path(repo)

    def git(*a):
        return subprocess.run(['git', '-C', str(repo), *a], capture_output=True)
    try:
        p = git('rev-parse', '--verify', '--quiet', f'{rev}^{{commit}}')
        if p.returncode:
            return None, f'--base-rev {rev}: git names no such commit'
        commit = p.stdout.decode().strip()
        q = git('show', f'{commit}:{script}')
    except FileNotFoundError:
        return None, 'git is not on PATH, so no base commit can be read'
    if q.returncode:
        return None, f'{script} is not in --base-rev {rev} ({commit})'
    work = repo / script
    if work.is_file() and work.read_bytes() == q.stdout:
        return None, (f"{script} at --base-rev {rev} ({commit}) is byte-identical "
                      "to the working tree's: a base run would compare it with "
                      'itself, which proves nothing. Name the commit before its '
                      'change with --base-rev')
    return {'rev': rev, 'commit': commit, 'script': script,
            'script_sha256': hashlib.sha256(q.stdout).hexdigest()}, None


class BaseTreeError(Exception):
    """A base tree that could not be built as asked."""


class BaseTree:
    """One commit's tracked files, extracted with git archive, so that a tool
    runs as it was at that commit: run from this tree, its REPO_ROOT is the
    tree and its imports come from it. The inputs it reads that git does not
    track (maps, bags, logs) are linked in by their repo paths. A folder the
    tool writes to, or one that holds such a folder, is never linked, so its
    outputs land in the tree and nowhere else. GW's base run uses it; RH's
    can (b4).
    """

    def __init__(self, commit: str, root: Path, repo: Path | None = None):
        self.commit, self.root = commit, Path(root)
        self.repo = REPO_ROOT if repo is None else Path(repo)
        self.links: dict[str, str] = {}

    def extract(self) -> None:
        """git archive <commit> | tar -x, into a root that must not exist."""
        try:
            self.root.mkdir(parents=True)
        except FileExistsError:
            raise BaseTreeError(f'{self.root} exists') from None
        git = subprocess.Popen(['git', '-C', str(self.repo), 'archive',
                                '--format=tar', self.commit],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        tar = subprocess.run(['tar', '-x', '-C', str(self.root)],
                             stdin=git.stdout, capture_output=True)
        git.stdout.close()
        err = git.stderr.read().decode(errors='replace').strip()
        git.stderr.close()
        if git.wait() or tar.returncode:
            raise BaseTreeError(f'git archive {self.commit} | tar -x failed: '
                                f'{err or tar.stderr.decode(errors="replace").strip()}')

    def link(self, inputs, writes) -> None:
        """Link each repo-relative input path into the tree, refusing one that
        is or holds a folder in `writes`, one already in the commit's tree, one
        that would sit under another link, and one that does not exist."""
        for rel_path in inputs:
            p = PurePosixPath(rel_path)
            for w in writes:
                wp = PurePosixPath(w)
                if p == wp or p in wp.parents:
                    raise BaseTreeError(f'{rel_path} is or holds {w}, which the '
                                        'tool writes to: it is never linked')
            target = self.repo / rel_path
            if not (target.exists() or target.is_symlink()):
                raise BaseTreeError(f'{rel_path}, an input, is not in {self.repo}')
            dest = self.root / rel_path
            q = self.root
            for part in p.parent.parts:
                q = q / part
                if q.is_symlink():
                    raise BaseTreeError(f'{rel_path} would sit under the link '
                                        f'{q.relative_to(self.root)}, outside the tree')
            if dest.exists() or dest.is_symlink():
                raise BaseTreeError(f"{rel_path} is in {self.commit}'s tree already")
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.symlink_to(target)
            self.links[rel_path] = str(target)


def gw_base_inputs(pairs) -> list[str]:
    """What B2's GW line reads that git does not track, for the maps of
    `pairs`: the maps folder, the bags folder (Part B's stripped bags), and per
    map its replay config, its relay log and its map->odom log."""
    out = [MAPS, B2_LOGS]
    for k, cut in pairs:
        run = fwt_run(k, cut)
        out += [f'{FIT_LOGS}/offline_mapping_{run}_robot_{k}.yaml',
                f'{FIT_LOGS}/offline_slam_{run}_robot_{k}.log',
                f'{FIT_LOGS}/map_to_odom_{run}_robot_{k}.txt']
    return out


def mark_in_base(diffs: list[str], base_diffs: list[str] | None) -> list[dict]:
    """Each difference from B2's stored output, marked by whether the base run
    shows the same one (None where the base run left nothing to compare)."""
    return [{'difference': d,
             'in_base_run': None if base_diffs is None else d in base_diffs}
            for d in diffs]


def marked(marks: list[dict]) -> list[str]:
    """The marks as listed() prints them."""
    word = {True: 'also in the base run', False: 'not in the base run',
            None: 'base run not available'}
    return [f"{m['difference']} ({word[m['in_base_run']]})" for m in marks]


# ──────────────────────── what a check wrote outside ─────────────────────────

def fs_now_ns() -> int:
    """Now, as the kernel stamps a file: the mtime of a file just made.

    The kernel stamps files from a coarse clock that runs up to a tick behind
    time.time_ns(), so a file written just after a time.time_ns() start can
    carry an earlier mtime than that start. Read from a file, the start is on
    the same clock as every mtime compared with it.
    """
    with tempfile.NamedTemporaryFile() as f:
        return os.fstat(f.fileno()).st_mtime_ns


def written_outside(root: Path, skip: Path, since_ns: int,
                    base: Path | None = None) -> list[str]:
    """Every file under `root` (a link counted as a file, never followed) but
    not under `skip`, whose mtime is at or after `since_ns` (one clock tick is
    the clock's resolution, so a file of the start's own tick counts); by path
    relative to `base` (default root), sorted. Directories are not counted.
    """
    root, skip = Path(root), Path(skip)
    base = root if base is None else Path(base)
    found = []
    for dirpath, dirnames, filenames in os.walk(root):
        d = Path(dirpath)
        keep = []
        for name in dirnames:
            sub = d / name
            if sub == skip:
                continue
            (filenames if sub.is_symlink() else keep).append(name)
        dirnames[:] = keep
        for name in filenames:
            f = d / name
            try:
                st = f.lstat()
            except FileNotFoundError:
                continue
            if st.st_mtime_ns >= since_ns:
                found.append(str(f.relative_to(base)))
    return sorted(found)


# ───────────────────────────── the comparisons ───────────────────────────────

def compare_bytes(a: bytes, b: bytes) -> tuple[bool, str]:
    """Byte for byte. On a difference, where it starts."""
    if a == b:
        return True, f'byte-equal ({len(a)} bytes)'
    n = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y),
             min(len(a), len(b)))
    line = a[:n].count(b'\n') + 1
    return False, (f'differ from byte {n} (line {line}); '
                   f'{len(a)} and {len(b)} bytes')


def _allowed_crb_difference(x: bytes, y: bytes) -> str | None:
    """Why line x (without --world-path) may differ from line y (with it):
    C2's header, which names the spawn source, or C2's spawn line relabelled
    with the same numbers. None for any other difference."""
    if x.startswith(C2_HEADER) and y.startswith(C2_HEADER):
        return "C2's header"
    if (x.startswith(SPAWN_LINE) and y.startswith(SPAWN_LINE_ROOM)
            and x[len(SPAWN_LINE):] == y[len(SPAWN_LINE_ROOM):]):
        return 'spawn line relabelled'
    return None


def crb_line_differences(a: bytes, b: bytes):
    """(allowed, other): every line where CRB's output without --world-path
    (a) and with it (b) differ, by number, split by the gate. Each entry gives
    the line number, both lines and, if allowed, why. None if the line counts
    differ."""
    la, lb = a.split(b'\n'), b.split(b'\n')
    if len(la) != len(lb):
        return None
    allowed, other = [], []
    for i, (x, y) in enumerate(zip(la, lb), 1):
        if x == y:
            continue
        entry = {'line': i, 'without': x.decode(errors='replace'),
                 'with': y.decode(errors='replace')}
        kind = _allowed_crb_difference(x, y)
        if kind is None:
            other.append(entry)
        else:
            allowed.append({'line': i, 'kind': kind, **entry})
    return allowed, other


def compare_crb_lines(a: bytes, b: bytes) -> tuple[bool, str]:
    """Equal line for line, but C2's header and C2's relabelled spawn line."""
    diffs = crb_line_differences(a, b)
    la, lb = a.split(b'\n'), b.split(b'\n')
    if diffs is None:
        return False, f'{len(la)} and {len(lb)} lines'
    allowed, other = diffs
    n = len(la) - (la[-1] == b'')
    if other:
        first = other[0]
        return False, (f"{len(other)} line(s) differ besides C2's header and "
                       f"spawn line, first line {first['line']}: "
                       f"{first['without']!r} and {first['with']!r}")
    if allowed:
        return True, (f'equal line for line ({n} lines) but '
                      + ', '.join(f"line {d['line']} ({d['kind']})" for d in allowed))
    return True, f'equal line for line ({n} lines)'


def rh_walls_room(truth_sha256: str, truth: str = TRUTH) -> str:
    """COVERAGE's boundary-walls line as RH prints it with room_knowledge's
    pair: the truth file's source (bag_overlap.Room.source()) in place of
    knowledge_world.sdf."""
    return RH_WALLS.replace('(knowledge_world.sdf)',
                            f'(truth file {truth} (sha256 {truth_sha256[:12]}…))')


def _excused_rh_difference(x: str, y: str, stems: tuple[str, str],
                           room_sha: str | None) -> str | None:
    """Why line x (first run) may differ from line y (second run): one of R7's
    output-path lines, each naming its own run's --save-map `stems`; and with
    `room_sha` (the second run in room_knowledge), R4's anchor line or
    COVERAGE's boundary-walls line, relabelled with the rest equal. None for
    any other difference."""
    for kind, pat in RH_PATH_LINES:
        mx, my = pat.fullmatch(x), pat.fullmatch(y)
        if mx and my and (mx['stem'], my['stem']) == stems:
            return kind
    if room_sha is not None:
        if x.startswith(RH_ANCHOR) and y == RH_ANCHOR_ROOM + x[len(RH_ANCHOR):]:
            return RH_ROOM_KINDS[0]
        if x == RH_WALLS and y == rh_walls_room(room_sha):
            return RH_ROOM_KINDS[1]
    return None


def rh_line_differences(a: str, b: str, stems: tuple[str, str],
                        room_sha: str | None = None):
    """(excused, other): every line where two RH outputs differ, by number,
    split by _excused_rh_difference(). None if the line counts differ."""
    la, lb = a.split('\n'), b.split('\n')
    if len(la) != len(lb):
        return None
    excused, other = [], []
    for i, (x, y) in enumerate(zip(la, lb), 1):
        if x == y:
            continue
        entry = {'line': i, 'first': x, 'second': y}
        kind = _excused_rh_difference(x, y, stems, room_sha)
        if kind is None:
            other.append(entry)
        else:
            excused.append({'line': i, 'kind': kind, **entry})
    return excused, other


def compare_rh_lines(a: str, b: str, stems: tuple[str, str],
                     room_sha: str | None = None) -> tuple[bool, str]:
    """Equal line for line but R7's output-path lines (ruling 2.6); with
    `room_sha`, also exactly R4's anchor line and COVERAGE's boundary-walls
    line, one each, which must differ."""
    diffs = rh_line_differences(a, b, stems, room_sha)
    la, lb = a.split('\n'), b.split('\n')
    if diffs is None:
        return False, f'{len(la)} and {len(lb)} lines'
    excused, other = diffs
    n = len(la) - (la[-1] == '')
    if other:
        first = other[0]
        return False, (f'{len(other)} line(s) differ besides the excused ones, '
                       f"first line {first['line']}: {first['first']!r} and "
                       f"{first['second']!r}")
    if room_sha is not None:
        found = [d['kind'] for d in excused if d['kind'] in RH_ROOM_KINDS]
        if sorted(found) != sorted(RH_ROOM_KINDS):
            return False, (f"the room's lines are {found or 'none'}: it must change "
                           f"exactly {' and '.join(RH_ROOM_KINDS)} (S2 v1.2, ruling 2.6)")
    if excused:
        return True, (f'equal line for line ({n} lines) but '
                      + ', '.join(f"line {d['line']} ({d['kind']})" for d in excused))
    return True, f'equal line for line ({n} lines)'


def rh_verdicts(text: str):
    """(verdicts by gate, the exit RH printed) from RH's closing block, between
    its last two rules; (None, None) without one."""
    lines = text.split('\n')
    rules = [i for i, ln in enumerate(lines) if ln == RH_RULE]
    if len(rules) < 2:
        return None, None
    verdicts, code = {}, None
    for ln in lines[rules[-2] + 1:rules[-1]]:
        m = RH_GATE_LINE.fullmatch(ln)
        if m:
            verdicts[m['gate']] = m['verdict']
            continue
        m = RH_EXIT_LINE.fullmatch(ln)
        if m:
            code = int(m['code'])
    return verdicts, code


def compare_rh_verdicts(verdicts: dict | None, printed: int | None, exit_code: int,
                        expected: dict) -> tuple[bool, str]:
    """Ruling 2.2: every gate's verdict, the exit RH printed and its exit code
    as the table has them for this K. Any difference names RH_STOP."""
    want = expected['verdicts']
    problems = []
    if verdicts is None:
        problems.append('no closing verdict block')
    else:
        gates = list(want) + [g for g in verdicts if g not in want]
        problems += [f'{g} {verdicts.get(g, "absent")}, not {want.get(g, "absent")}'
                     for g in gates if verdicts.get(g) != want.get(g)]
    if printed != expected['exit']:
        problems.append(f'printed exit {printed}, not {expected["exit"]}')
    if exit_code != expected['exit']:
        problems.append(f'exit code {exit_code}, not {expected["exit"]}')
    if problems:
        return False, f'{RH_STOP}: ' + '; '.join(problems)
    return True, (f"{', '.join(want)} {', '.join(sorted(set(want.values())))}, "
                  f"exit {expected['exit']}, as ruling 2.2 has them (RDM:507-515)")


def rh_as_rdm_paths(text: str, stem: str, k: int) -> str:
    """A run's output with its R7 output-path lines read as RDM:491's: `stem`,
    the run's own --save-map, replaced by rh_save_map(k) in lines that match
    RH_PATH_LINES with that stem, and nowhere else."""
    out = []
    for ln in text.split('\n'):
        for _kind, pat in RH_PATH_LINES:
            m = pat.fullmatch(ln)
            if m and m['stem'] == stem:
                ln = ln[:m.start('stem')] + rh_save_map(k) + ln[m.end('stem'):]
                break
        out.append(ln)
    return '\n'.join(out)


def _span(lo: int, hi: int) -> str:
    if hi - lo == 1:
        return f'line {hi}'
    return f'lines {lo + 1}-{hi}' if hi > lo else f'none (after line {lo})'


def line_hunks(a: str, b: str) -> list[dict]:
    """Every difference between a stored log (a) and a run's output (b), as
    difflib's hunks: where each sits in both, and its lines."""
    la, lb = a.split('\n'), b.split('\n')
    word = {'replace': 'changed', 'delete': 'only in B2', 'insert': 'only in this run'}
    out = []
    for tag, i1, i2, j1, j2 in difflib.SequenceMatcher(
            None, la, lb, autojunk=False).get_opcodes():
        if tag == 'equal':
            continue
        first = (la[i1:i2] or lb[j1:j2])[0]
        out.append({'text': f'B2 {_span(i1, i2)}, run {_span(j1, j2)}, {word[tag]}: '
                            f'{first!r}',
                    'kind': tag, 'b2_lines': la[i1:i2], 'run_lines': lb[j1:j2]})
    return out


def rh_mark_in_base(hunks: list[dict], base_hunks: list[dict] | None) -> list[dict]:
    """mark_in_base() for line hunks: a hunk is in the base run when the base
    run's output differs from B2's in the same lines the same way, wherever
    it sits."""
    key = lambda h: (h['kind'], tuple(h['b2_lines']), tuple(h['run_lines']))  # noqa: E731
    keys = None if base_hunks is None else {key(h) for h in base_hunks}
    return [{'difference': h['text'],
             'in_base_run': None if keys is None else key(h) in keys,
             'b2_lines': h['b2_lines'], 'run_lines': h['run_lines']}
            for h in hunks]


def _dotted(path) -> str:
    return '.'.join(str(p) for p in path) or '<top>'


def _ignored(path, ignores) -> bool:
    return any(len(p) == len(path) and all(q == '*' or q == x
                                           for q, x in zip(p, path))
               for p in ignores)


def json_diff(a, b, ignores=(), path=()) -> list[str]:
    """Every difference between two parsed JSON values, outside `ignores`.

    Strict: types must match (1 is not 1.0, True is not 1), lists compare
    item by item, and NaN equals NaN, as json.dumps writes it twice alike.
    """
    if _ignored(path, ignores):
        return []
    if isinstance(a, dict) and isinstance(b, dict):
        out = []
        for key in list(a) + [key for key in b if key not in a]:
            sub = path + (key,)
            if _ignored(sub, ignores):
                continue
            if key not in b:
                out.append(f'{_dotted(sub)}: only in the first')
            elif key not in a:
                out.append(f'{_dotted(sub)}: only in the second')
            else:
                out += json_diff(a[key], b[key], ignores, sub)
        return out
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return [f'{_dotted(path)}: {len(a)} and {len(b)} items']
        out = []
        for i, (x, y) in enumerate(zip(a, b)):
            out += json_diff(x, y, ignores, path + (i,))
        return out
    if type(a) is not type(b):
        return [f'{_dotted(path)}: {a!r} ({type(a).__name__}) and '
                f'{b!r} ({type(b).__name__})']
    if isinstance(a, float) and math.isnan(a) and math.isnan(b):
        return []
    return [] if a == b else [f'{_dotted(path)}: {a!r} and {b!r}']


def compare_json(a, b, ignores) -> tuple[bool, str]:
    """json_diff's verdict in one line, naming the fields it ignored."""
    diffs = json_diff(a, b, ignores)
    named = ', '.join(_dotted(p) for p in ignores)
    if not diffs:
        return True, f'equal but {named}' if ignores else 'equal'
    shown = '; '.join(diffs[:3]) + (f'; and {len(diffs) - 3} more' if len(diffs) > 3 else '')
    where = f' outside {named}' if ignores else ''
    return False, f'{len(diffs)} difference(s){where}: {shown}'


def json_file_differences(a: bytes, b: bytes, ignores=()) -> list[str]:
    """Every difference between two JSON files outside `ignores`, for a
    comparison that lists them rather than gates them. Byte-equal files have
    none; files equal in every field but not in bytes (key order, float text)
    have one, saying so; a file that is not JSON has one, saying where the
    bytes part."""
    if a == b:
        return []
    try:
        ja, jb = json.loads(a), json.loads(b)
    except ValueError as e:
        return [f'not both JSON ({e}); {compare_bytes(a, b)[1]}']
    diffs = json_diff(ja, jb, ignores)
    if not diffs and not ignores:
        return [f'equal in every field but not byte for byte: '
                f'{compare_bytes(a, b)[1]}']
    return diffs


def listed(diffs: list[str], commits: list[dict] | None, since: str,
           tools: str = 'GW and RD') -> str:
    """One line for a reported comparison: its differences, then the commits
    to `tools` that could explain them."""
    if not diffs:
        return 'equal'
    shown = '; '.join(diffs[:3]) + (f'; and {len(diffs) - 3} more' if len(diffs) > 3 else '')
    who = ('git log unavailable' if commits is None else
           ', '.join(c['commit'] for c in commits) or 'none')
    return (f'{len(diffs)} difference(s): {shown} [{tools} commits since '
            f'{since}: {who}]')


def verdict_word(partial: bool, failed: int) -> str:
    return ('PARTIAL ' if partial else '') + (FAIL if failed else PASS)


# ───────────────────────────── the check itself ──────────────────────────────

class Check:
    """One run of this script: its folder, runs, comparisons and verdict."""

    def __init__(self, tool: str, ks: list[int], cuts: list[int],
                 filters: dict, folder: Path, env: dict,
                 start_ns: int | None = None):
        self.tool, self.ks, self.cuts = tool, ks, cuts
        self.folder, self.env = folder, env
        self.t0 = time.monotonic()
        # The check's start, on the clock that stamps files, against which
        # outside_writes() reads mtimes.
        self.start_ns = fs_now_ns() if start_ns is None else start_ns
        self.record = {
            'script': 'experiments/corpus/stage_equiv.py',
            'spec': 'docs/specs/SPEC_b3_step2.md v1.2, amendment 1, rulings '
                    '1.5 and 1.6 (X6), and amendment 2',
            'tool': tool,
            'started_utc': utc_now().isoformat(timespec='seconds'),
            'finished_utc': None,
            'repo': repo_state(),
            # This script's sha256 and each tool script's it runs; then the
            # module both tools import and the world pair they are given.
            'scripts_sha256': {f: sha256_file(REPO_ROOT / f)
                               for f in (SELF, *TOOL_SCRIPTS[tool])},
            'inputs_sha256': {f: sha256_file(REPO_ROOT / f)
                              for f in (*TOOL_INPUTS[tool], WORLD, TRUTH)},
            'world_path': WORLD,
            'filters': filters,
            'partial': any(v is not None for v in filters.values()),
            'ignored_fields': ignored_fields(tool),
            'runs': [], 'comparisons': [],
            'counts': None, 'verdict': None, 'exit_code': None,
            'wall_s': None,
        }
        self.write()

    def write(self) -> None:
        tmp = self.folder / 'verdict.json.tmp'
        tmp.write_text(json.dumps(self.record, indent=2) + '\n')
        os.replace(tmp, self.folder / 'verdict.json')

    def run(self, name: str, argv: list[str], log: Path,
            cwd: Path | None = None) -> dict:
        cwd = REPO_ROOT if cwd is None else Path(cwd)
        where = '' if cwd == REPO_ROOT else f' (in {rel(cwd)})'
        note(f'  running {name}: {shlex.join(argv)}{where}')
        t0 = time.monotonic()
        with open(log, 'wb') as f:
            rc = subprocess.run(argv, cwd=cwd, stdout=f,
                                stderr=subprocess.STDOUT, env=self.env).returncode
        secs = round(time.monotonic() - t0, 1)
        note(f'    exit {rc}, {secs} s, log {rel(log)}')
        entry = {'name': name, 'argv': argv, 'command': shlex.join(argv),
                 'cwd': str(cwd), 'env_added': {'PYTHONDONTWRITEBYTECODE': '1'},
                 'log': rel(log), 'exit': rc, 'wall_s': secs}
        self.record['runs'].append(entry)
        self.write()
        return entry

    def compare(self, name: str, result: str, detail: str, **extra) -> None:
        print(f'{result:<4}  {name}: {detail}', flush=True)
        self.record['comparisons'].append(
            {'name': name, 'result': result, 'detail': detail, **extra})
        self.write()

    def outside_writes(self, root: Path | None = None) -> None:
        """Every --tool, after its runs: a file under experiments/ (or `root`)
        but outside this check's folder that is newer than the check's start
        fails the check, by name."""
        root = REPO_ROOT / 'experiments' if root is None else Path(root)
        base = REPO_ROOT if REPO_ROOT in (root, *root.parents) else root.parent
        found = written_outside(root, self.folder, self.start_ns, base=base)
        extra = {'gated': True} if self.tool in ('gw', 'rh') else {}
        name = f'nothing written under {rel(root)}/ outside {rel(self.folder)}/'
        if found:
            shown = ', '.join(found[:5]) + (f' and {len(found) - 5} more'
                                            if len(found) > 5 else '')
            self.compare(name, FAIL, f"{len(found)} file(s) newer than the "
                         f"check's start: {shown}", files=found, **extra)
        else:
            self.compare(name, PASS, "no file there is newer than the check's "
                         'start', files=[], **extra)

    def finish(self) -> int:
        results = [c['result'] for c in self.record['comparisons']]
        counts = {PASS: results.count(PASS), FAIL: results.count(FAIL),
                  NA: results.count(NA)}
        tail = ''
        if self.tool in ('gw', 'rh'):
            # The second comparison is reported beside the verdict, never in it.
            counts.update({SAME: results.count(SAME), DIFF: results.count(DIFF)})
            tail = (f'; not gated, against B2: {counts[SAME]} equal, '
                    f'{counts[DIFF]} differ')
        word = verdict_word(self.record['partial'], counts[FAIL])
        code = EXIT_FAIL if counts[FAIL] else EXIT_PASS
        self.record.update(counts=counts, verdict=word, exit_code=code,
                           finished_utc=utc_now().isoformat(timespec='seconds'),
                           wall_s=round(time.monotonic() - self.t0, 1))
        self.write()
        stopped = self.record.get('stopped_for_chat')
        if stopped:
            print(f"STOPPED at {stopped['at']}: {RH_STOP}; not run: "
                  f"{', '.join(stopped['not_run']) or 'none'}", flush=True)
        print(f'{word}: {counts[PASS]} passed, {counts[FAIL]} failed, '
              f'{counts[NA]} not available{tail}; '
              f'{rel(self.folder / "verdict.json")}', flush=True)
        return code

    # ── CRB ──

    def crb(self, k: int) -> None:
        stored = (REPO_ROOT / crb_ref_log(k)).read_bytes()
        argv0 = crb_argv(k)
        argv1 = with_world(argv0)
        r0 = self.run(f'crb k{k} without --world-path', argv0,
                      self.folder / f'crb_k{k}_noworld.log')
        r1 = self.run(f'crb k{k} with --world-path', argv1,
                      self.folder / f'crb_k{k}_world.log')
        out0 = (REPO_ROOT / r0['log']).read_bytes()
        out1 = (REPO_ROOT / r1['log']).read_bytes()
        ok, detail = compare_crb_lines(out0, out1)
        allowed, other = crb_line_differences(out0, out1) or ([], [])
        self.compare(f'crb k{k} world vs no world, lines', PASS if ok else FAIL,
                     detail, allowed_lines=allowed, other_lines=other[:20])
        same = r0['exit'] == r1['exit']
        self.compare(f'crb k{k} world vs no world, exit codes',
                     PASS if same else FAIL,
                     f"{r0['exit']} and {r1['exit']}")
        ok, detail = compare_bytes(out0, stored)
        self.compare(f'crb k{k} no world vs B2 {crb_ref_log(k)}',
                     PASS if ok else FAIL, detail)

    # ── FWT ──

    def fwt_output(self, out_dir: Path, k: int, cut: int):
        """(record, json path, png path) a run wrote, or a reason it did not."""
        found = stored_fits(out_dir, fwt_run(k, cut))
        if len(found) != 1:
            return None, f'{len(found)} JSON(s) for {fwt_run(k, cut)} in {rel(out_dir)}'
        rec = json.loads(found[0].read_text())
        png = out_dir / rec['robots'][f'robot_{k}']['png']
        return (rec, found[0], png), None

    def fwt(self, k: int, cut: int, stored) -> None:
        tag = f'fwt k{k} cut{cut}'
        dirs = {'noworld': self.folder / 'noworld', 'world': self.folder / 'world'}
        argv0 = with_out_dir(fwt_argv(k, cut), rel(dirs['noworld']))
        argv1 = with_out_dir(with_world(fwt_argv(k, cut)), rel(dirs['world']))
        r0 = self.run(f'{tag} without --world-path', argv0,
                      self.folder / f'fwt_k{k}_cut{cut}_noworld.log')
        r1 = self.run(f'{tag} with --world-path', argv1,
                      self.folder / f'fwt_k{k}_cut{cut}_world.log')
        got0, why0 = self.fwt_output(dirs['noworld'], k, cut)
        got1, why1 = self.fwt_output(dirs['world'], k, cut)
        for got, r in ((got0, r0), (got1, r1)):
            if got:
                r.update(json=rel(got[1]), json_sha256=sha256_file(got[1]),
                         png=rel(got[2]), png_sha256=sha256_file(got[2]))
        self.write()
        exits = f"exits {r0['exit']} and {r1['exit']}"

        if got0 and got1:
            ok, detail = compare_json(got0[0], got1[0], FWT_PAIR_IGNORES)
            self.compare(f'{tag} world vs no world, JSON', PASS if ok else FAIL,
                         f'{detail} ({exits})')
            ok, detail = compare_bytes(got0[2].read_bytes(), got1[2].read_bytes())
            self.compare(f'{tag} world vs no world, PNG', PASS if ok else FAIL, detail)
        else:
            why = '; '.join(w for w in (why0, why1) if w)
            self.compare(f'{tag} world vs no world, JSON', FAIL, f'{why} ({exits})')
            self.compare(f'{tag} world vs no world, PNG', FAIL, why)

        if stored is None:
            why = ('B2 stored no fit of this map (P§6.3); ruling 1.5 rests it '
                   'on the same-commit comparison alone')
            self.compare(f'{tag} no world vs B2, JSON', NA, why)
            self.compare(f'{tag} no world vs B2, PNG', NA, why)
            return
        rec_b2, json_b2, png_b2 = stored
        if not got0:
            self.compare(f'{tag} no world vs B2 {json_b2.name}', FAIL, why0)
            self.compare(f'{tag} no world vs B2 {png_b2.name}', FAIL, why0)
            return
        ok, detail = compare_json(got0[0], rec_b2, FWT_B2_IGNORES)
        self.compare(f'{tag} no world vs B2 {json_b2.name}', PASS if ok else FAIL,
                     detail)
        ok, detail = compare_bytes(got0[2].read_bytes(), png_b2.read_bytes())
        self.compare(f'{tag} no world vs B2 {png_b2.name}', PASS if ok else FAIL,
                     detail)

    # ── GW ──

    def base_tree(self, base: dict, inputs, writes) -> tuple[BaseTree, str | None]:
        """base['commit']'s own tree, extracted into this check's folder, with
        `inputs` linked in and no folder in `writes` linked, and recorded.
        (tree, why it could not be built or None)."""
        tree = BaseTree(base['commit'], self.folder / 'base')
        why = None
        try:
            tree.extract()
            tree.link(inputs, writes)
        except BaseTreeError as e:
            why = str(e)
        self.record['base'] = dict(base, tree=rel(tree.root), links=tree.links,
                                   writes=list(writes), not_run=why)
        self.write()
        if why is not None:
            note(f'  base run not made: {why}')
        return tree, why

    def base_run(self, name: str, base: dict, argv: list[str], inputs,
                 writes, log: Path) -> tuple[BaseTree, dict | None, str | None]:
        """Run `argv` from base['commit']'s own tree (base_tree()).
        (tree, run entry or None, why it did not run or None)."""
        tree, why = self.base_tree(base, inputs, writes)
        if why is not None:
            return tree, None, why
        return tree, self.run(name, argv, log, cwd=tree.root), None

    def gw(self, pairs: list[tuple[int, int]], stored: dict) -> None:
        stems = [gw_stem(k, cut) for k, cut in pairs]
        dirs = {'noworld': self.folder / 'noworld', 'world': self.folder / 'world'}
        argv0 = with_out(gw_argv(pairs), rel(dirs['noworld']))
        argv1 = with_out(with_world_path(gw_argv(pairs)), rel(dirs['world']))
        # The base run: GW as it was at the base commit, from that commit's
        # own tree, on B2's line itself, so it writes to its default --out
        # inside that tree.
        base = stored['base']
        tree, rb, why_base = self.base_run(
            f"gw at base {base['commit'][:12]} without --world-path",
            base, gw_argv(pairs), gw_base_inputs(pairs), GW_WRITES,
            self.folder / 'gw_base.log')
        dirs['base'] = tree.root / GW_WRITES[0]
        runs = {'noworld': self.run('gw without --world-path', argv0,
                                    self.folder / 'gw_noworld.log'),
                'world': self.run('gw with --world-path', argv1,
                                  self.folder / 'gw_world.log')}
        if rb is not None:
            runs['base'] = rb
        got = {}
        for key, r in runs.items():
            got[key] = gw_outputs(dirs[key], stems)
            r['outputs_sha256'] = ({p.name: sha256_file(p)
                                    for p in sorted(dirs[key].iterdir())}
                                   if dirs[key].is_dir() else None)
        if rb is None:
            got['base'] = ({}, None, [f'no base run: {why_base}'])
        self.write()
        exits = f"exits {runs['noworld']['exit']} and {runs['world']['exit']}"
        exits_b = (f"exits {rb['exit']} and {runs['noworld']['exit']}"
                   if rb is not None else f'no base run: {why_base}')
        (g0, v0, why0), (g1, v1, why1) = got['noworld'], got['world']
        gb, vb, whyb = got['base']

        # ── gated: the two runs of this tree ──
        for stem in stems:
            name = f'gw {stem} world vs no world, graph JSON'
            if stem in g0 and stem in g1:
                ok, detail = compare_bytes(g0[stem], g1[stem])
                self.compare(name, PASS if ok else FAIL, detail, gated=True)
            else:
                self.compare(name, FAIL, f'not written ({exits})', gated=True)
        name = 'gw world vs no world, validation'
        if v0 and v1:
            ok, detail = compare_json(json.loads(v0[1]), json.loads(v1[1]),
                                      GW_PAIR_IGNORES)
            self.compare(name, PASS if ok else FAIL, f'{detail} ({exits})',
                         gated=True, files=[rel(v0[0]), rel(v1[0])])
        else:
            self.compare(name, FAIL, f"{'; '.join(why0 + why1)} ({exits})",
                         gated=True)

        # ── gated: the base commit's GW against this tree's, no world ──
        for stem in stems:
            name = f'gw {stem} base vs no world, graph JSON'
            if stem in gb and stem in g0:
                ok, detail = compare_bytes(gb[stem], g0[stem])
                self.compare(name, PASS if ok else FAIL, detail, gated=True)
            else:
                self.compare(name, FAIL, f'not written ({exits_b})', gated=True)
        name = 'gw base vs no world, validation'
        if vb and v0:
            ok, detail = compare_json(json.loads(vb[1]), json.loads(v0[1]),
                                      GW_BASE_IGNORES)
            self.compare(name, PASS if ok else FAIL, f'{detail} ({exits_b})',
                         gated=True, files=[rel(vb[0]), rel(v0[0])])
        else:
            self.compare(name, FAIL, f"{'; '.join(whyb + why0)} ({exits_b})",
                         gated=True)

        # ── reported, not gated: the run without --world-path against B2,
        #    each difference marked as in the base run or not ──
        since = stored['validation']['generated_utc']
        commits = commits_since(since, (GW, RD))
        self.record['b2_comparison'] = {
            'gated': False, 'stored_validation': GW_STORED_VALIDATION,
            'stored_graphs': GW_STORED, 'since': since,
            'commits_since': commits, 'commit_paths': [GW, RD]}
        hashes = None if commits is None else [c['commit'] for c in commits]
        for stem in stems:
            name = f'gw {stem} no world vs B2, graph JSON'
            if stem not in g0:
                self.compare(name, NA, f'not written ({exits})', gated=False)
                continue
            ref = stored['graph_bytes'][stem]
            diffs = json_file_differences(g0[stem], ref)
            marks = mark_in_base(diffs, json_file_differences(gb[stem], ref)
                                 if stem in gb else None)
            self.compare(name, DIFF if diffs else SAME,
                         listed(marked(marks), commits, since) if diffs
                         else compare_bytes(g0[stem], ref)[1],
                         gated=False, differences=marks, commits=hashes)
        name = f'gw no world vs B2 {Path(GW_STORED_VALIDATION).name}'
        if not v0:
            self.compare(name, NA, f"{'; '.join(why0)} ({exits})", gated=False)
            return
        ref, ignores = stored_validation_for(stored['validation'], stems,
                                             self.record['partial'])
        diffs = json_diff(json.loads(v0[1]), ref, ignores)
        marks = mark_in_base(diffs, json_diff(json.loads(vb[1]), ref, ignores)
                             if vb else None)
        named = ', '.join(_dotted(p) for p in ignores)
        self.compare(name, DIFF if diffs else SAME,
                     listed(marked(marks), commits, since) + f' (but {named})',
                     gated=False, differences=marks, commits=hashes,
                     ignored=[_dotted(p) for p in ignores])

    # ── RH ──

    def rh(self, ks: list[int], stored: dict) -> None:
        """Per K, RH's three runs and their comparisons; one base tree for
        all. A K whose verdicts differ from ruling 2.2's stops the check: no
        later K is run."""
        self.record['rdm'] = {'path': RDM, 'sha256': stored['rdm_sha256'],
                              'flags': f'RDM:{RDM_RH_AT}-{RDM_RH_AT + len(RDM_RH_BLOCK) - 1}',
                              'gate_table': 'RDM:507-515'}
        self.record['expected_verdicts'] = {
            'ruling': 'docs/specs/SPEC_b3_step2.md v1.2, amendment 2, ruling 2.2',
            'per_k': {f'k{k}': RH_EXPECTED[k] for k in ks},
            'sources': RH_EXPECTED_SOURCES}
        self.record['b2_comparison'] = {'gated': False, 'commit_paths': [RH],
                                        'since_from': "the stored log's mtime",
                                        'per_k': {}}
        tree, why_base = self.base_tree(stored['base'], rh_base_inputs(), RH_WRITES)
        for i, k in enumerate(ks):
            if not self.rh_k(k, stored, tree, why_base):
                self.record['stopped_for_chat'] = {
                    'at': f'k{k}', 'why': RH_STOP,
                    'not_run': [f'k{x}' for x in ks[i + 1:]]}
                self.write()
                note(f'  stopped at k{k}: {RH_STOP}')
                return

    def rh_k(self, k: int, stored: dict, tree: BaseTree, why_base: str | None) -> bool:
        """One K: the base run, then this tree's runs without and with the
        world; the gates, then B2's stored log reported. True when ruling
        2.2's verdicts held."""
        tag = f'rh k{k}'
        stems = {'base': rh_save_map(k),
                 'noworld': rel(self.folder / 'noworld' / rh_map_name(k)),
                 'world': rel(self.folder / 'world' / rh_map_name(k))}
        runs = {}
        if why_base is None:
            runs['base'] = self.run(
                f"{tag} at base {stored['base']['commit'][:12]} without --world-path",
                rh_argv(k), self.folder / f'rh_k{k}_base.log', cwd=tree.root)
        runs['noworld'] = self.run(f'{tag} without --world-path',
                                   rh_argv(k, stems['noworld']),
                                   self.folder / f'rh_k{k}_noworld.log')
        runs['world'] = self.run(f'{tag} with --world-path',
                                 with_world_path(rh_argv(k, stems['world'])),
                                 self.folder / f'rh_k{k}_world.log')
        out = {}
        for key, r in runs.items():
            out[key] = (REPO_ROOT / r['log']).read_bytes().decode('utf-8', 'replace')
            cwd = Path(r.get('cwd') or REPO_ROOT)
            files = [cwd / f'{stems[key]}{ext}' for ext in ('.pgm', '.png', '.yaml')]
            r['outputs_sha256'] = {rel(f): sha256_file(f) for f in files if f.is_file()}
        self.write()
        r0, r1, rb = runs['noworld'], runs['world'], runs.get('base')

        # ── gated: this tree's two runs ──
        room_sha = sha256_file(REPO_ROOT / TRUTH)
        pair = (stems['noworld'], stems['world'])
        ok, detail = compare_rh_lines(out['noworld'], out['world'], pair, room_sha)
        excused, other = (rh_line_differences(out['noworld'], out['world'], pair, room_sha)
                          or ([], []))
        self.compare(f'{tag} world vs no world, lines', PASS if ok else FAIL, detail,
                     gated=True, excused_lines=excused, other_lines=other[:20])
        self.compare(f'{tag} world vs no world, exit codes',
                     PASS if r0['exit'] == r1['exit'] else FAIL,
                     f"{r0['exit']} and {r1['exit']}", gated=True)

        # ── gated: the base commit's RH against this tree's, no world ──
        if rb is None:
            for what in ('lines', 'exit codes'):
                self.compare(f'{tag} base vs no world, {what}', FAIL,
                             f'no base run: {why_base}', gated=True)
        else:
            pair = (stems['base'], stems['noworld'])
            ok, detail = compare_rh_lines(out['base'], out['noworld'], pair)
            excused, other = (rh_line_differences(out['base'], out['noworld'], pair)
                              or ([], []))
            self.compare(f'{tag} base vs no world, lines', PASS if ok else FAIL, detail,
                         gated=True, excused_lines=excused, other_lines=other[:20])
            self.compare(f'{tag} base vs no world, exit codes',
                         PASS if rb['exit'] == r0['exit'] else FAIL,
                         f"{rb['exit']} and {r0['exit']}", gated=True)

        # ── gated: ruling 2.2's verdicts, without the world ──
        verdicts, printed = rh_verdicts(out['noworld'])
        held, detail = compare_rh_verdicts(verdicts, printed, r0['exit'], RH_EXPECTED[k])
        self.compare(f'{tag} no world, verdicts (S2 v1.2, ruling 2.2)',
                     PASS if held else FAIL, detail, gated=True, verdicts=verdicts,
                     printed_exit=printed, expected=RH_EXPECTED[k])

        # ── reported, not gated: B2's stored health log, R7's path read as
        #    RDM:491's; each difference marked as in the base run or not ──
        name = f'{tag} no world vs B2 {Path(rh_stored_log(k)).name}'
        since = stored['since'][k]
        commits = commits_since(since, (RH,))
        self.record['b2_comparison']['per_k'][f'k{k}'] = {
            'stored_log': rh_stored_log(k), 'since': since, 'commits_since': commits}
        ref = stored['logs'][k]
        hunks = line_hunks(ref, rh_as_rdm_paths(out['noworld'], stems['noworld'], k))
        base_hunks = (None if rb is None else
                      line_hunks(ref, rh_as_rdm_paths(out['base'], stems['base'], k)))
        marks = rh_mark_in_base(hunks, base_hunks)
        hashes = None if commits is None else [c['commit'] for c in commits]
        self.compare(name, DIFF if hunks else SAME,
                     listed(marked(marks), commits, since, 'RH') if hunks
                     else 'equal line for line',
                     gated=False, differences=marks, commits=hashes)
        return held


def gw_outputs(out_dir: Path, stems: list[str]):
    """What one GW run wrote: ({stem: graph JSON bytes}, (validation path,
    bytes) or None, [what is missing])."""
    graphs, missing = {}, []
    for stem in stems:
        path = out_dir / f'{stem}.json'
        if path.is_file():
            graphs[stem] = path.read_bytes()
        else:
            missing.append(f'no {stem}.json in {rel(out_dir)}')
    found = sorted(out_dir.glob('_validation_*.json')) if out_dir.is_dir() else []
    if len(found) == 1:
        return graphs, (found[0], found[0].read_bytes()), missing
    return graphs, None, missing + [f'{len(found)} validation files in {rel(out_dir)}']


def ignored_fields(tool: str) -> dict:
    paths = [f"{kind}, naming each run's own --save-map: {pat.pattern}"
             for kind, pat in RH_PATH_LINES]
    if tool == 'rh':
        return {'world vs no world': [
                    "R4's anchor line, 'truth-file spawn' for 'spawn', the rest "
                    'of the line equal',
                    "COVERAGE's boundary-walls line, the truth file for "
                    'knowledge_world.sdf', *paths],
                'base vs no world': paths,
                'no world, verdicts': [],
                'no world vs B2, not gated': [
                    "R7's output-path lines read as RDM:491's --save-map"]}
    if tool == 'gw':
        return {'world vs no world': ['graph JSONs: none, byte for byte',
                                      *(f'validation: {_dotted(p)}'
                                        for p in GW_PAIR_IGNORES)],
                'base vs no world': ['graph JSONs: none, byte for byte',
                                     *(f'validation: {_dotted(p)}'
                                       for p in GW_BASE_IGNORES)],
                'no world vs B2, not gated': [
                    'graph JSONs: none',
                    *(f'validation: {_dotted(p)}' for p in GW_B2_IGNORES),
                    'validation, with --k or --cut: predictions, and per_map '
                    'but the maps run']}
    if tool == 'crb':
        return {'world vs no world': ["C2's header line, which names the "
                                      'spawn source',
                                      "C2's spawn line, labelled 'truth-file "
                                      "spawn' for 'DOT_POSES', the rest of "
                                      'the line equal'],
                'no world vs B2': []}
    return {'world vs no world': [_dotted(p) for p in FWT_PAIR_IGNORES],
            'no world vs B2': [_dotted(p) for p in FWT_B2_IGNORES]}


def repo_state() -> dict:
    def git(*a):
        try:
            p = subprocess.run(['git', '-C', str(REPO_ROOT), *a],
                               capture_output=True, text=True)
        except FileNotFoundError:
            return None
        return p.stdout.rstrip('\n') if p.returncode == 0 else None
    changed = git('status', '--porcelain', '--untracked-files=no')
    return {'head': git('rev-parse', '--short', 'HEAD'),
            'tracked_changes': None if changed is None else changed.splitlines()}


# ───────────────────────────── before anything runs ──────────────────────────

def preflight(tool: str, ks: list[int], cuts: list[int], env: dict,
              base_rev: str = 'HEAD'):
    """(problems, stored fits). Every input present, every command line settled."""
    problems, stored = [], {}
    extra = {'gw': (GW, RD, TM), 'rh': (RH, TM, ATD, RDM)}.get(tool, ())
    for f in (CRB, FWT, BO, WORLD, TRUTH, *extra):
        if not (REPO_ROOT / f).is_file():
            problems.append(f'{f} not found')
    py, probe = {'crb': (CRB_PY, 'import rosbag2_py'),
                 'fwt': (FWT_PY, 'import numpy, scipy, PIL, yaml, rosbag2_py'),
                 'gw': (GW_PY, 'import numpy, yaml, rosbag2_py'),
                 'rh': (RH_PY, 'import numpy, yaml, PIL, rosbag2_py')}[tool]
    try:
        rc = subprocess.run([py, '-c', probe], cwd=REPO_ROOT, env=env,
                            capture_output=True).returncode
    except OSError as e:
        rc = str(e)
    if rc != 0:
        problems.append(f"{py} cannot '{probe}' (exit {rc}): source "
                        '/opt/ros/jazzy/setup.bash first (BAT:540-549)')
    if tool == 'gw':
        return preflight_gw(ks, cuts, problems, base_rev)
    if tool == 'rh':
        return preflight_rh(ks, problems, base_rev)
    for k in ks:
        if not (REPO_ROOT / b2_bag(k) / 'metadata.yaml').is_file():
            problems.append(f'{b2_bag(k)} is not a bag (no metadata.yaml)')
    if tool == 'crb':
        for k in ks:
            log = REPO_ROOT / crb_ref_log(k)
            if not log.is_file():
                problems.append(f'{crb_ref_log(k)} not found')
                continue
            problems += [f'{crb_ref_log(k)} does not settle {shlex.join(crb_argv(k))}: {p}'
                         for p in settle_crb(log.read_bytes(), k)]
        return problems, stored
    for k in ks:
        for cut in cuts:
            run = fwt_run(k, cut)
            for f in (f'{MAPS}/{run}_robot{k}.pgm', f'{MAPS}/{run}_robot{k}.yaml',
                      f'{FIT_LOGS}/map_to_odom_{run}_robot_{k}.txt'):
                if not (REPO_ROOT / f).is_file():
                    problems.append(f'{f} not found')
            found = stored_fits(REPO_ROOT / FIT_LOGS, run)
            if len(found) > 1:
                problems.append(f'{len(found)} stored fits of {run}, so its B2 '
                                f'command line cannot be settled: '
                                f'{", ".join(p.name for p in found)}')
                continue
            if not found:
                if (k, cut) not in NO_STORED_FIT:
                    problems.append(f'no stored fit of {run} in {FIT_LOGS}/, '
                                    'and ruling 1.5 names only k0 and k2 cut60 '
                                    'as missing')
                stored[(k, cut)] = None
                continue
            try:
                rec = json.loads(found[0].read_text())
            except (OSError, ValueError) as e:
                problems.append(f'{rel(found[0])} is not JSON: {e}')
                continue
            bad = settle_fwt(rec, k, cut)
            problems += [f'{rel(found[0])} does not settle '
                         f'{shlex.join(fwt_argv(k, cut))}: {p}' for p in bad]
            if bad:
                continue
            png = REPO_ROOT / FIT_LOGS / rec['robots'][f'robot_{k}']['png']
            if not png.is_file():
                problems.append(f'{rel(png)}, named by {found[0].name}, not found')
                continue
            stored[(k, cut)] = (rec, found[0], png)
    return problems, stored


def preflight_gw(ks: list[int], cuts: list[int], problems: list[str],
                 base_rev: str = 'HEAD'):
    """preflight() for GW: (problems, B2's stored run and the base commit).
    Every input of the maps run present; the base commit read, its GW not the
    working tree's; B2's stored outputs read, and its command line settled by
    them."""
    base, why = resolve_base(base_rev, GW)
    if why:
        problems.append(why)
    for k in ks:
        for cut in cuts:
            stem, run = gw_stem(k, cut), fwt_run(k, cut)
            for f in (f'{MAPS}/{stem}.pgm', f'{MAPS}/{stem}.yaml',
                      f'{FIT_LOGS}/offline_mapping_{run}_robot_{k}.yaml',
                      f'{FIT_LOGS}/offline_slam_{run}_robot_{k}.log',
                      f'{FIT_LOGS}/map_to_odom_{run}_robot_{k}.txt',
                      f'{gw_bag(k, cut)}/metadata.yaml'):
                if not (REPO_ROOT / f).is_file():
                    problems.append(f'{f} not found')
    stored = {'validation': None, 'graph_bytes': {}, 'base': base}
    try:
        validation = json.loads((REPO_ROOT / GW_STORED_VALIDATION).read_text())
    except (OSError, ValueError) as e:
        problems.append(f'{GW_STORED_VALIDATION} cannot be read: {e}')
        return problems, stored
    if not isinstance(validation, dict) or 'generated_utc' not in validation:
        problems.append(f'{GW_STORED_VALIDATION} has no generated_utc')
        return problems, stored
    graphs, pgm_sha = {}, {}
    for k, cut in gw_pairs(KS, CUTS):
        stem = gw_stem(k, cut)
        path = REPO_ROOT / GW_STORED / f'{stem}.json'
        try:
            stored['graph_bytes'][stem] = path.read_bytes()
            graphs[stem] = json.loads(stored['graph_bytes'][stem])
        except (OSError, ValueError):
            graphs[stem] = None                  # settle_gw names it
        pgm = REPO_ROOT / MAPS / f'{stem}.pgm'
        pgm_sha[stem] = sha256_file(pgm) if pgm.is_file() else None
    try:
        log_text = (REPO_ROOT / GW_STORED_LOG).read_text(errors='replace')
    except OSError:
        log_text = ''                            # settle_gw names it
    problems += [f"B2's GW command line ({GW_PY} {GW} --map <stem> for the 20 "
                 f'gated extfix maps) is not settled by its stored run: {p}'
                 for p in settle_gw(validation, graphs, pgm_sha, log_text)]
    stored['validation'] = validation
    return problems, stored


def file_utc(path) -> str:
    """A file's mtime in UTC, to the second: when B2's stored log was written."""
    return datetime.datetime.fromtimestamp(
        Path(path).stat().st_mtime, datetime.timezone.utc).isoformat(timespec='seconds')


def preflight_rh(ks: list[int], problems: list[str], base_rev: str = 'HEAD'):
    """preflight() for RH: (problems, the base commit, RDM's hash and B2's
    stored logs). The base commit read, its RH not the working tree's; RDM's
    line and gate table settled (settle_rh); per K, every input present and
    B2's stored health log read and settled against rh_argv(k)."""
    base, why = resolve_base(base_rev, RH)
    if why:
        problems.append(why)
    stored = {'base': base, 'rdm_sha256': None, 'logs': {}, 'since': {}}
    try:
        rdm = (REPO_ROOT / RDM).read_text()
    except (OSError, UnicodeDecodeError) as e:
        problems.append(f'{RDM} cannot be read: {e}')
    else:
        stored['rdm_sha256'] = sha256_file(REPO_ROOT / RDM)
        problems += [f'{RDM} does not settle RH\'s line or verdicts: {p}'
                     for p in settle_rh(rdm)]
    for k in ks:
        for f in (f'{b2_bag(k)}/metadata.yaml', f'{B2_LOGS}/b2maps_k{k}_explore.log',
                  f'{B2_LOGS}/b2maps_e0_explore.log'):
            if not (REPO_ROOT / f).is_file():
                problems.append(f'{f} not found')
        log = REPO_ROOT / rh_stored_log(k)
        try:
            text = log.read_bytes().decode('utf-8', 'replace')
        except OSError:
            problems.append(f'{rh_stored_log(k)} not found')
            continue
        bad = settle_rh_stored(text, k)
        problems += [f'{rh_stored_log(k)} does not settle {shlex.join(rh_argv(k))}: {p}'
                     for p in bad]
        stored['logs'][k] = text
        stored['since'][k] = file_utc(log)
    return problems, stored


def main(argv: list[str] | None = None, now: datetime.datetime | None = None) -> int:
    start_ns = fs_now_ns()              # outside_writes() reads mtimes against it
    ap = argparse.ArgumentParser(
        description=__doc__.splitlines()[0],
        epilog='See the module docstring for the command lines and gates.')
    ap.add_argument('--tool', required=True, choices=['crb', 'fwt', 'gw', 'rh'],
                    help='the stage to check')
    ap.add_argument('--k', type=int, action='append', choices=KS,
                    help='only this explorer K (repeatable); the verdict then '
                         'says PARTIAL')
    ap.add_argument('--cut', type=int, action='append', choices=CUTS,
                    help='FWT and GW only: only this cut (repeatable); the '
                         'verdict then says PARTIAL')
    ap.add_argument('--base-rev', metavar='REV',
                    help="GW and RH only: the commit whose tool makes the base "
                         'run, from its own tree (default HEAD). Refused where '
                         "that tool is the working tree's, byte for byte")
    args = ap.parse_args(argv)
    if args.tool == 'crb' and args.cut:
        ap.error("--cut is for --tool fwt: CRB's references are at "
                 f'--min-sim {REF_MIN_SIM} only')            # exit 2
    if args.tool == 'rh' and args.cut:
        ap.error('--cut is for --tool fwt and gw: RH reads the whole run, '
                 f'at --min-sim {REF_MIN_SIM}')              # exit 2
    if args.base_rev is not None and args.tool not in ('gw', 'rh'):
        ap.error('--base-rev is for --tool gw and rh')        # exit 2
    base_rev = 'HEAD' if args.base_rev is None else args.base_rev

    ks = sorted(set(args.k)) if args.k else list(KS)
    cuts = (sorted(set(args.cut)) if args.cut and args.tool in ('fwt', 'gw')
            else list(CUTS))
    filters = {'k': ks if args.k else None}
    if args.tool in ('fwt', 'gw'):
        filters['cut'] = cuts if args.cut else None

    stamp = (now or utc_now()).strftime('%Y%m%dT%H%M%SZ')
    folder = OUT_ROOT / f'equiv_{args.tool}_{stamp}'
    if folder.exists() or folder.is_symlink():
        refuse(f'{rel(folder)} exists; this check overwrites nothing (ruling 1.6)')
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
    problems, stored = preflight(args.tool, ks, cuts, env, base_rev)
    if problems:
        refuse('nothing was run:\n' + '\n'.join(f'  {p}' for p in problems))
    try:
        folder.mkdir(parents=True)
    except FileExistsError:
        refuse(f'{rel(folder)} exists; this check overwrites nothing (ruling 1.6)')

    check = Check(args.tool, ks, cuts, filters, folder, env, start_ns)
    note(f'stage equivalence, {args.tool}: {rel(folder)}')
    if args.tool == 'crb':
        for k in ks:
            check.crb(k)
    elif args.tool == 'gw':
        check.gw(gw_pairs(ks, cuts), stored)
    elif args.tool == 'rh':
        check.rh(ks, stored)
    else:
        for k in ks:
            for cut in cuts:
                check.fwt(k, cut, stored[(k, cut)])
    check.outside_writes()
    return check.finish()


if __name__ == '__main__':
    sys.exit(main())
