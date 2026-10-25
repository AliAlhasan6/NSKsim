#!/usr/bin/env python3
"""Stage equivalence on B2's data, for CRB and FWT (SPEC_b3_step2 v1.1,
amendment 1, rulings 1.5 and 1.6; item (b), b2).

Each B2 input is run twice by the same code: without --world-path, on the
command line that made B2's stored output, and with --world-path
worlds/gen/room_knowledge.sdf in place of --spawn-rev 08617b2, as
build_offline.py passes it (ruling 1.8). room_knowledge is the knowledge world
written as a generated room, so the two runs must agree in every field but the
provenance fields named below (X6). The run without --world-path is also held
to B2's stored output, which postdates both tools' last commits (ruling 1.5).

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

Before anything runs, every input is checked and each command line is settled
against the stored output's own record; if one cannot be, nothing runs and the
script stops at exit 2 with the reason.

It writes only under experiments/logs/b3test/equiv_<tool>_<UTC stamp>/, which
must not exist: the runs' logs, FWT's outputs (noworld/ and world/) and
verdict.json. The verdict records its own sha256 and that of each tool script
it runs (scripts_sha256), and those of bag_overlap.py and the world pair
(inputs_sha256). It prints one line per comparison on stdout, progress on stderr.
--k and --cut (FWT only) select inputs; they are recorded in the verdict,
which then says PARTIAL.

Exit 0 every comparison passed, 1 any failed, 2 usage or refusal.

Both tools read bags, so source ROS first (BAT:540-549):

    source /opt/ros/jazzy/setup.bash
    source ros2_ws/install/setup.bash
    python3 experiments/corpus/stage_equiv.py --tool crb [--k K ...]
    python3 experiments/corpus/stage_equiv.py --tool fwt [--k K ...] [--cut C ...]
"""

from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import math
import os
import re
import shlex
import subprocess
import sys
import time
from pathlib import Path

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
BO = 'experiments/analysis/bag_overlap.py'
SELF = 'experiments/corpus/stage_equiv.py'
TOOL_SCRIPTS = {'crb': (CRB,), 'fwt': (FWT,)}               # what each --tool runs
CRB_PY = 'python3'                                          # BAT:791
FWT_PY = 'venv/bin/python'                                  # BAT:186, BAT:929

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

EXIT_PASS, EXIT_FAIL, EXIT_USAGE = 0, 1, 2
PASS, FAIL, NA = 'PASS', 'FAIL', 'N/A'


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


def verdict_word(partial: bool, failed: int) -> str:
    return ('PARTIAL ' if partial else '') + (FAIL if failed else PASS)


# ───────────────────────────── the check itself ──────────────────────────────

class Check:
    """One run of this script: its folder, runs, comparisons and verdict."""

    def __init__(self, tool: str, ks: list[int], cuts: list[int],
                 filters: dict, folder: Path, env: dict):
        self.tool, self.ks, self.cuts = tool, ks, cuts
        self.folder, self.env = folder, env
        self.t0 = time.monotonic()
        self.record = {
            'script': 'experiments/corpus/stage_equiv.py',
            'spec': 'docs/specs/SPEC_b3_step2.md v1.1, amendment 1, rulings '
                    '1.5 and 1.6 (X6)',
            'tool': tool,
            'started_utc': utc_now().isoformat(timespec='seconds'),
            'finished_utc': None,
            'repo': repo_state(),
            # This script's sha256 and each tool script's it runs; then the
            # module both tools import and the world pair they are given.
            'scripts_sha256': {f: sha256_file(REPO_ROOT / f)
                               for f in (SELF, *TOOL_SCRIPTS[tool])},
            'inputs_sha256': {f: sha256_file(REPO_ROOT / f)
                              for f in (BO, WORLD, TRUTH)},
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

    def run(self, name: str, argv: list[str], log: Path) -> dict:
        note(f'  running {name}: {shlex.join(argv)}')
        t0 = time.monotonic()
        with open(log, 'wb') as f:
            rc = subprocess.run(argv, cwd=REPO_ROOT, stdout=f,
                                stderr=subprocess.STDOUT, env=self.env).returncode
        secs = round(time.monotonic() - t0, 1)
        note(f'    exit {rc}, {secs} s, log {rel(log)}')
        entry = {'name': name, 'argv': argv, 'command': shlex.join(argv),
                 'cwd': str(REPO_ROOT), 'env_added': {'PYTHONDONTWRITEBYTECODE': '1'},
                 'log': rel(log), 'exit': rc, 'wall_s': secs}
        self.record['runs'].append(entry)
        self.write()
        return entry

    def compare(self, name: str, result: str, detail: str, **extra) -> None:
        print(f'{result:<4}  {name}: {detail}', flush=True)
        self.record['comparisons'].append(
            {'name': name, 'result': result, 'detail': detail, **extra})
        self.write()

    def finish(self) -> int:
        results = [c['result'] for c in self.record['comparisons']]
        counts = {PASS: results.count(PASS), FAIL: results.count(FAIL),
                  NA: results.count(NA)}
        word = verdict_word(self.record['partial'], counts[FAIL])
        code = EXIT_FAIL if counts[FAIL] else EXIT_PASS
        self.record.update(counts=counts, verdict=word, exit_code=code,
                           finished_utc=utc_now().isoformat(timespec='seconds'),
                           wall_s=round(time.monotonic() - self.t0, 1))
        self.write()
        print(f'{word}: {counts[PASS]} passed, {counts[FAIL]} failed, '
              f'{counts[NA]} not available; {rel(self.folder / "verdict.json")}',
              flush=True)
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


def ignored_fields(tool: str) -> dict:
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

def preflight(tool: str, ks: list[int], cuts: list[int], env: dict):
    """(problems, stored fits). Every input present, every command line settled."""
    problems, stored = [], {}
    for f in (CRB, FWT, BO, WORLD, TRUTH):
        if not (REPO_ROOT / f).is_file():
            problems.append(f'{f} not found')
    py, probe = ((CRB_PY, 'import rosbag2_py') if tool == 'crb' else
                 (FWT_PY, 'import numpy, scipy, PIL, yaml, rosbag2_py'))
    try:
        rc = subprocess.run([py, '-c', probe], cwd=REPO_ROOT, env=env,
                            capture_output=True).returncode
    except OSError as e:
        rc = str(e)
    if rc != 0:
        problems.append(f"{py} cannot '{probe}' (exit {rc}): source "
                        '/opt/ros/jazzy/setup.bash first (BAT:540-549)')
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


def main(argv: list[str] | None = None, now: datetime.datetime | None = None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__.splitlines()[0],
        epilog='See the module docstring for the command lines and gates.')
    ap.add_argument('--tool', required=True, choices=['crb', 'fwt'],
                    help='the stage to check (b3 and b4 add gw and rh)')
    ap.add_argument('--k', type=int, action='append', choices=KS,
                    help='only this explorer K (repeatable); the verdict then '
                         'says PARTIAL')
    ap.add_argument('--cut', type=int, action='append', choices=CUTS,
                    help='FWT only: only this cut (repeatable); the verdict '
                         'then says PARTIAL')
    args = ap.parse_args(argv)
    if args.tool == 'crb' and args.cut:
        ap.error("--cut is for --tool fwt: CRB's references are at "
                 f'--min-sim {REF_MIN_SIM} only')            # exit 2

    ks = sorted(set(args.k)) if args.k else list(KS)
    cuts = sorted(set(args.cut)) if args.cut and args.tool == 'fwt' else list(CUTS)
    filters = {'k': ks if args.k else None}
    if args.tool == 'fwt':
        filters['cut'] = cuts if args.cut else None

    stamp = (now or utc_now()).strftime('%Y%m%dT%H%M%SZ')
    folder = OUT_ROOT / f'equiv_{args.tool}_{stamp}'
    if folder.exists() or folder.is_symlink():
        refuse(f'{rel(folder)} exists; this check overwrites nothing (ruling 1.6)')
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE='1')
    problems, stored = preflight(args.tool, ks, cuts, env)
    if problems:
        refuse('nothing was run:\n' + '\n'.join(f'  {p}' for p in problems))
    try:
        folder.mkdir(parents=True)
    except FileExistsError:
        refuse(f'{rel(folder)} exists; this check overwrites nothing (ruling 1.6)')

    check = Check(args.tool, ks, cuts, filters, folder, env)
    note(f'stage equivalence, {args.tool}: {rel(folder)}')
    if args.tool == 'crb':
        for k in ks:
            check.crb(k)
    else:
        for k in ks:
            for cut in cuts:
                check.fwt(k, cut, stored[(k, cut)])
    return check.finish()


if __name__ == '__main__':
    sys.exit(main())
