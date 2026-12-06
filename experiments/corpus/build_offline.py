#!/usr/bin/env python3
"""The offline extfix maps of one run, per cut (SPEC_b3_step2 §1.9; §1.1 item a).

Given one run's RAW bag, its exploring robot K, a prefix P and a folder F, this
builds the run's four extfix maps, cuts 60, 120, 240 and 1200 s of sim, on the
knowledge world, the way experiments/slam/run_b2maps_cuts.sh (BAT) built B2's.
Per cut C:

  [1/4] check_run_bag.py --min-sim C on the raw bag, with BAT's spawn rev, or
        with --world-path in its place when this run is in a generated room.
        C1-C4 must PASS, and the --start/--duration it prints are the only
        source for the strip (BAT:11-13, BAT:753-776).
  [2/4] that --start must equal the run's --start at --min-sim 1200; the run
        stops if it moves (A1; BAT:14-17, BAT:778-806).
  [3/4] strip_bag_for_offline_slam.py with the travel gate (BAT:835-861).
  [4/4] run_offline_maps.sh (ROM) through the extfix overlay with BAT's settings
        (BAT:863-872), then BAT's per-cut gates: at most one dropped scan, the
        segment's first, and no free_space_relay or slam_toolbox left behind
        (BAT:890-921). The library hash ROM prints must be the overlay's (X7),
        and a process ROM had to SIGKILL fails the build (X2).

BAT built B2 in two passes: the gated pass stripped each cut and replayed it
through the installed slam_toolbox, and --extfix replayed the gated pass's
stripped bag through the overlay (BAT:76-91). This driver does both in one pass
and builds no non-extfix map (S2 §1.9). BAT is unchanged.

NAMES are BAT's, with P in place of 'b2maps' and F in place of
experiments/logs/b2maps (S2 §1.2, X5):

  run           P_kK                                    BAT:647
  bag run       P_kK_cutC_gated                         BAT:656, BAT:660, BAT:666
  cut run       P_kK_cutC_gated_extfix                  BAT:667
  stripped bag  F/<bag run>_slamin                      BAT:669
  map           experiments/maps/<cut run>_robotK       BAT:668; ROM:551
  logs          F/<bag run>_check.log, _strip.log       BAT:671-672
                F/<cut run>_offline.log                 BAT:673
                F/P_kK_check_ref1200.log                BAT:788
                F/batch_<stamp>.log                     BAT:279-288
  ROM's own     experiments/logs/offline_slam_<cut run>_robot_K.log,
                offline_mapping_<cut run>_robot_K.yaml,
                map_to_odom_<cut run>_robot_K.txt       ROM:549-550, ROM:718

The check and strip logs carry the bag run's name and the replay log the cut
run's, as B2's do: BAT's gated pass wrote the first two and its --extfix pass
the third. Also written, and not by BAT: F/P_kK_build_offline.json, the summary,
and F/<cut run>_offline_attempt<N>.log and F/<cut run>_slam_attempt<N>.log,
copies of a failed build's two logs, which the next build overwrites.

REDOS (X2, A2). A failed build -- ROM exiting nonzero, ROM SIGKILLing a process,
a failed gate, or no map after ROM -- is redone from the same stripped bag, with
any free_space_relay or slam_toolbox left behind stopped first: SIGTERM, then
SIGKILL 30 s later (S2 §1.7). If a cut's third build fails, the run stops with
exit 3; a leftover that survives SIGKILL stops it with exit 4. Both need a chat
ruling. Anything else that goes wrong stops the run at once with exit 1, as
BAT stops at the first failure (BAT:48-50): the preflight, CRB, the --start
check, the strip, ROM's printed hash, or a params file that is not 'det'.

NOTHING IS OVERWRITTEN. BAT skips a map that exists, or supersedes it under
--force (BAT:52-61). This driver refuses to start if any file it would write
already exists, so a run is built once under a prefix.

Exit status: 0 every cut built; 1 refused or stopped; 2 bad arguments; 3 a cut
failed three builds (chat ruling, X2); 4 a leftover survived SIGKILL (chat
ruling, A2); 130 SIGINT and 143 SIGTERM (BAT:377-378).

Usage, from a shell that has sourced ROS and the repo-root install (BAT:36-46),
with the overlay exported in the ENVIRONMENT and never on a command line, where
ROM:475 would see it (BAT:93-101):

    source /opt/ros/jazzy/setup.bash
    source ~/Desktop/NSKsim/install/setup.bash
    export SLAM_TOOLBOX_OVERLAY=$HOME/src/slam_toolbox_ws_extfix/install
    python3 experiments/corpus/build_offline.py \\
        --bag experiments/logs/b2maps/b2maps_k0 --robot 0 \\
        --prefix b3test_b2rebuild --folder experiments/logs/b3test [--dry-run] \\
        [--world-path <room>.sdf]

--dry-run runs the preflight and lists the planned builds, as BAT's does
(BAT:103-105); nothing is checked, stripped or replayed.

A GENERATED ROOM (SPEC_b3_step2 v1.1, amendment 1, rulings 1.8, 1.11).
--world-path names the room's world file. Its pair is loaded, and refused at
exit 2 if it does not hold together, before anything runs or is written. CRB
then gets --world-path where it got --spawn-rev 08617b2, and the summary
records spawn_rev null and a room block with both files' paths and sha256s. A
corpus input (a bag, prefix or folder named b3_..., or a path under
experiments/logs/b3/) without --world-path is refused the same way. Without
--world-path, CRB's command line and the summary are what they were.
"""

from __future__ import annotations

import argparse
import datetime
import glob
import hashlib
import json
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))

# A generated room's pair, read as CRB reads it (SPEC_b3_step2 v1.1, amendment
# 1, ruling 1.8). bag_overlap needs no ROS.
sys.path.insert(0, os.path.join(REPO_ROOT, 'experiments', 'analysis'))
from bag_overlap import add_world_argument, room_from_args  # noqa: E402

# ── fixed settings: BAT's, none of them a flag ──────────────────────────────
CUTS = (60, 120, 240, 1200)            # S2 §1.9; BAT's README cuts (BAT:200-201)
SPAWN_REV = '08617b2'                  # BAT:118
DET_MODE = 'true'                      # BAT:133
EXTFIX_LIB_SHA = 'f7171cb029990f75'    # BAT:146
# BAT:170 reads TRAVEL_GATE from the environment, default false. B2's extfix
# maps replay the gated pass's bags (BAT:608-609), so here it is always on.
TRAVEL_GATE = True
REF_MIN_SIM = 1200                     # BAT:174
SCAN_MATCHING = 'false'                # BAT:870
FREE_SPACE_RELAY = 'true'              # BAT:870

LOGS_ROOT = 'experiments/logs'         # gitignored (.gitignore:8); BAT:176's parent
SLAMLOGS = 'experiments/logs'          # ROM:34; BAT:177
MAPDIR = 'experiments/maps'            # ROM:33; BAT:178

CHECK = 'experiments/slam/check_run_bag.py'                 # BAT:181
STRIP = 'experiments/slam/strip_bag_for_offline_slam.py'    # BAT:182
OFFLINE = 'experiments/slam/run_offline_maps.sh'            # BAT:183
SCAN_FACTS = 'experiments/slam/bag_scan_facts.py'           # BAT:185

# Bracketed so pgrep cannot match itself (BAT:188-191).
LEFTOVER_RE = '[f]ree_space_relay|[s]lam_toolbox'
DROP_MARK = 'Message Filter dropping message'               # BAT:422
DROP_TOL_S = 0.001                                          # BAT:413-417, BAT:454

# The values EXTFIX_LIB_SHA must never be (BAT:144-145, BAT:587-591), and the
# installed deb since the 2026-10-08 upgrade (S2 §1.11).
KNOWN_LIB_SHAS = {
    '991de233df7137bc': 'the installed deb -- no overlay is in play',
    'd58bd64e1141e1e4': ('the installed deb since the 2026-10-08 upgrade '
                         '(SPEC_b3_step2 §1.11) -- no overlay is in play'),
    '5718fbe8c08b0e73': 'the UNPATCHED overlay of stage B/C',
}

# ROM reads these from the environment and BAT passes them through unset
# (BAT:869-871). Set, any one changes the map, so the preflight refuses them
# rather than let a stray export build a map under BAT's settings' name:
# ROM:38, ROM:42, ROM:142-152, ROM:160, ROM:177, ROM:506, ROM:522, ROM:535, and
# DUR_<K>/START_<K> at ROM:654-657. ROM treats an empty value as unset.
ROM_KNOBS = ('RATE', 'SETTLE', 'MIN_TRAVEL_DISTANCE', 'MIN_TRAVEL_HEADING',
             'MIN_TIME_INTERVAL', 'PLAY_DELAY', 'SCAN_QUEUE_SIZE',
             'RELAY_HEADROOM', 'BAG_RANGE_MAX', 'RELAY_RANGE_THRESHOLD',
             'MAX_LASER_RANGE')

# Any of these in this script's own argv stops ROM at its preflight, which
# greps every command line (ROM:475; BAT:93-101).
ARGV_FORBIDDEN = re.compile(r'slam_toolbox|free_space_relay|ros2 bag play')

MAX_BUILDS = 3            # X2: a cut failing three times stops the run
LEFTOVER_TRIES = 5        # BAT:910
LEFTOVER_PAUSE_S = 2.0    # BAT:913
TERM_GRACE_S = 30.0       # A2: SIGTERM, then SIGKILL 30 s later (S2 §1.7)
KILL_WAIT_S = 5.0         # how long a SIGKILLed leftover gets to disappear
POLL_S = 0.5
# ROM's TERM trap stops its children with ROM's own grace (ROM:341-343), so a
# child stopped by this script gets that long and more before a SIGKILL.
CHILD_STOP_S = 150.0

EXIT_OK = 0
EXIT_FATAL = 1
EXIT_USAGE = 2
EXIT_THREE_FAILURES = 3
EXIT_LEFTOVER_SURVIVED = 4
EXIT_SIGINT = 130         # BAT:377
EXIT_SIGTERM = 143        # BAT:378

RULE = '═' * 96


class Fatal(Exception):
    """Stops the run with exit 1: BAT's die() and fail() (BAT:215, BAT:368-375)."""


class ChatRuling(Exception):
    """Stops the run with its own exit code, for a chat ruling (X2, A2)."""

    def __init__(self, code: int, status: str, message: str):
        super().__init__(message)
        self.code = code
        self.status = status


class Terminated(BaseException):
    """SIGTERM, raised in the main thread (BAT:378)."""


def utc_now() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime(
        '%Y-%m-%dT%H:%M:%SZ')


# ── names ───────────────────────────────────────────────────────────────────

def run_name(prefix: str, k: int) -> str:
    return f'{prefix}_k{k}'                                       # BAT:647


def cut_names(prefix: str, k: int, cut: int, folder: str,
              mapdir: str = MAPDIR, slamlogs: str = SLAMLOGS) -> dict:
    """Every name one cut uses, as BAT builds them (BAT:656-674)."""
    j = os.path.join
    run = run_name(prefix, k)
    bagrun = f'{run}_cut{cut}_gated'   # BAT:656, BAT:660 (TRAVEL_GATE), BAT:666
    cutrun = f'{bagrun}_extfix'        # BAT:667: a binary variant names the binary
    stem = f'{cutrun}_robot{k}'        # BAT:668
    return {
        'run': run, 'bagrun': bagrun, 'cutrun': cutrun, 'map_stem': stem,
        'slamin': j(folder, f'{bagrun}_slamin'),                       # BAT:669
        'pgm': j(mapdir, f'{stem}.pgm'),                               # BAT:668, BAT:876
        'yaml': j(mapdir, f'{stem}.yaml'),
        'slam_log': j(slamlogs, f'offline_slam_{cutrun}_robot_{k}.log'),     # BAT:670; ROM:550
        'params': j(slamlogs, f'offline_mapping_{cutrun}_robot_{k}.yaml'),   # BAT:313; ROM:549
        'map_to_odom': j(slamlogs, f'map_to_odom_{cutrun}_robot_{k}.txt'),   # ROM:718
        'check_log': j(folder, f'{bagrun}_check.log'),                 # BAT:671
        'strip_log': j(folder, f'{bagrun}_strip.log'),                 # BAT:672
        'offline_log': j(folder, f'{cutrun}_offline.log'),             # BAT:673
        'ref_check_log': j(folder, f'{run}_check_ref{REF_MIN_SIM}.log'),  # BAT:788
    }


def attempt_logs(names: dict, attempt: int, folder: str) -> tuple[str, str]:
    """Where a failed build's offline and slam logs are copied (not BAT's)."""
    j = os.path.join
    return (j(folder, f"{names['cutrun']}_offline_attempt{attempt}.log"),
            j(folder, f"{names['cutrun']}_slam_attempt{attempt}.log"))


def summary_path(prefix: str, k: int, folder: str) -> str:
    return os.path.join(folder, f'{run_name(prefix, k)}_build_offline.json')


# ── CRB's output, read as BAT reads it ──────────────────────────────────────

def check_verdicts(text: str) -> dict:
    """C1-C4: the last line '  Cn  <verdict>' for each (BAT:761-762)."""
    lines = text.splitlines()
    out = {}
    for c in ('C1', 'C2', 'C3', 'C4'):
        head = f'  {c}  '
        found = [ln[len(head):] for ln in lines if ln.startswith(head)]
        out[c] = found[-1] if found else None
    return out


_NUM = re.compile(r'[0-9]+\.[0-9]+')


def parse_segment(text: str) -> tuple[str, str]:
    """(--start, --duration) as CRB printed them, never recomputed (BAT:769-775).

    Kept as strings: the strip gets CRB's own digits, and the --start check
    compares them as BAT does. ValueError if absent or malformed.
    """
    seg = next((ln for ln in text.splitlines()
                if ln.startswith('    --start ')), None)        # BAT:770, grep -m1
    if seg is None:
        raise ValueError('C4 passed but printed no --start/--duration line')  # BAT:771
    m_start = re.match(r'.*--start +([0-9.]+)', seg)            # BAT:772
    m_dur = re.match(r'.*--duration +([0-9.]+)', seg)           # BAT:773
    start = m_start.group(1) if m_start else ''
    dur = m_dur.group(1) if m_dur else ''
    if not (_NUM.fullmatch(start) and _NUM.fullmatch(dur)):     # BAT:774
        raise ValueError(f"could not read --start/--duration out of '{seg}'")  # BAT:775
    return start, dur


_REF_LINE = re.compile(r'^  first nonzero command at .* \(strip convention')


def parse_ref_start(text: str) -> str | None:
    """The run's offset at --min-sim 1200 (BAT:794-798).

    C4's line, which carries '(strip convention'. C3's line, 'first nonzero
    command at bag t=...', does not, and is skipped.
    """
    line = next((ln for ln in text.splitlines() if _REF_LINE.search(ln)), None)
    if line is None:
        return None
    m = re.match(r'.*command at +([0-9.]+) s', line)
    return m.group(1) if m else None


def start_matches(cut_start: str, ref_start: str) -> bool:
    """A1: compared as strings, as BAT compares them (BAT:804)."""
    return cut_start == ref_start


# ── the binary ──────────────────────────────────────────────────────────────

def sha256_16(path: str) -> str:
    """The first 16 hex digits of a file's sha256 (BAT:585, `cut -c1-16`)."""
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()[:16]


def find_overlay_lib(overlay: str) -> str | None:
    """libtoolbox_common.so in an isolated or merged install (BAT:576-581)."""
    for cand in (os.path.join(overlay, 'slam_toolbox', 'lib', 'libtoolbox_common.so'),
                 os.path.join(overlay, 'lib', 'libtoolbox_common.so')):
        if os.path.isfile(cand):
            return cand
    return None


def describe_sha(sha: str) -> str:
    return KNOWN_LIB_SHAS.get(sha, 'a build this script has never seen')  # BAT:587-591


def check_overlay(environ: dict, expected: str = EXTFIX_LIB_SHA) -> tuple[str, str, str]:
    """BAT's --extfix preflight (BAT:569-597): (overlay, library, sha) or Fatal."""
    overlay = environ.get('SLAM_TOOLBOX_OVERLAY', '')
    if not overlay:                                             # BAT:570-573
        raise Fatal('this needs SLAM_TOOLBOX_OVERLAY set in the environment, '
                    "pointing at the PATCHED overlay's install/ directory. It is "
                    'not a flag: on a command line it would trip '
                    'run_offline_maps.sh:475.')
    if not os.path.isfile(os.path.join(overlay, 'setup.bash')):  # BAT:574-575
        raise Fatal(f'SLAM_TOOLBOX_OVERLAY={overlay} has no setup.bash')
    lib = find_overlay_lib(overlay)
    if lib is None:                                             # BAT:582-584
        raise Fatal(f'no libtoolbox_common.so under {overlay} (looked in '
                    'slam_toolbox/lib/ and lib/). That overlay has not been built.')
    sha = sha256_16(lib)
    if sha != expected:                                         # BAT:586-597
        raise Fatal(f'{lib}\nis sha256={sha} ({describe_sha(sha)}), but the '
                    f'corpus is built with EXTFIX_LIB_SHA={expected} and nothing '
                    'else. Point SLAM_TOOLBOX_OVERLAY at the patched build.')
    return overlay, lib, sha


_ROM_LIB = re.compile(r'slam_toolbox library: (\S+) sha256=(\S+) '
                      r'libkartoSlamToolbox\.so sha256=(\S+)')


def rom_libraries(text: str) -> list[tuple[str, str, str]]:
    """Every library line ROM printed: once per run (ROM:470) and once beside
    each map (ROM:556). Each is (path, sha256 prefix, karto sha256 prefix)."""
    return [m.groups() for m in map(_ROM_LIB.search, text.splitlines()) if m]


def judge_rom_library(entries: list, expected: str = EXTFIX_LIB_SHA) -> tuple[bool, str]:
    """X7: after each build, the library ROM printed must be the overlay's."""
    if not entries:
        return False, ("run_offline_maps.sh printed no 'slam_toolbox library:' "
                       'line (ROM:470, ROM:556), so the binary behind this map '
                       'is unknown')
    shas = sorted({sha for _path, sha, _karto in entries})
    if shas != [expected]:
        bad = ', '.join(f'{s} ({describe_sha(s)})' for s in shas if s != expected)
        return False, (f'run_offline_maps.sh loaded libtoolbox_common.so '
                       f'sha256={bad}, not EXTFIX_LIB_SHA={expected}')
    if len(set(entries)) != 1:
        return False, ('run_offline_maps.sh printed library lines that '
                       f'disagree: {sorted(set(entries))}')
    path, sha, karto = entries[0]
    return True, (f'{path} sha256={sha} == EXTFIX_LIB_SHA '
                  f'(libkartoSlamToolbox.so sha256={karto})')


# ── the per-cut gates (BAT:890-921) and killed processes (X2) ───────────────

def drop_lines(slam_log_text: str) -> list[str]:
    """Lines with a dropped scan (BAT:422, `grep -ac`)."""
    return [ln for ln in slam_log_text.splitlines() if DROP_MARK in ln]


_DROP_AT = re.compile(r'.* at time ([0-9]+\.[0-9]+) for reason ')   # BAT:445


def judge_drops(lines: list[str], first_scan: str | None,
                first_scan_err: str = '') -> tuple[bool, str]:
    """The drop gate (BAT:419-478): at most one drop, and only at the segment's
    first scan. `first_scan` is what bag_scan_facts.py --first-stamp printed;
    it is read only when there is a drop to place (BAT:430-431)."""
    n = len(lines)
    if n == 0:
        return True, 'no scan was dropped'                      # BAT:425-428
    if first_scan is None or not re.fullmatch(r'[0-9]+(\.[0-9]+)?', first_scan):
        return False, (f"{n} drop(s), and the segment's first scan stamp could "
                       'not be read out of the stripped bag to place them: '
                       f'{first_scan_err.strip() or repr(first_scan)}')  # BAT:435-440
    times = [m.group(1) for m in map(_DROP_AT.match, lines) if m]
    if len(times) != n:                                         # BAT:446-450
        return False, (f"{n} drop line(s) but only {len(times)} carried a "
                       "readable 'at time' -- the log format is not what this "
                       'gate reads')
    first = float(first_scan)
    stray = [t for t in times if not abs(float(t) - first) < DROP_TOL_S]  # BAT:452-456
    if not stray and n == 1:                                    # BAT:458-461
        return True, (f"1 drop, at the segment's first scan ({first_scan} s) "
                      '-- structural, allowed')
    if not stray:                                               # BAT:463-468
        return False, (f"{n} drops all at the segment's first scan "
                       f'({first_scan} s), which tf2 does not do -- at most one '
                       'drop is allowed and only there')
    return False, (f'{n} drop(s), {len(stray)} of them NOT at the segment\'s '  # BAT:470-477
                   f"first scan ({first_scan} s): sim {' '.join(stray)}. A "
                   'dropped scan never reached Karto, so it is missing from '
                   'this map')


_KILLED = re.compile(r'^\s*SIGKILL (\d+): (.*)$')      # ROM:313


def kill_kind(cmd: str) -> str:
    """What ROM SIGKILLed, from the first 70 characters ROM prints (ROM:313).

    The relay's name is cut off there, so 'nsk_swarm' marks it: it is the
    only nsk_swarm process ROM starts (ROM:666).
    """
    if 'nsk_swarm' in cmd or 'free_space_rela' in cmd:
        return 'free_space_relay'
    if 'slam_toolbox' in cmd or 'ros2 launch' in cmd:
        return 'slam_toolbox'
    if 'bag play' in cmd:
        return 'ros2 bag play'
    return 'other'


def killed_processes(rom_text: str) -> list[dict]:
    """Every process ROM SIGKILLed after its grace (ROM:312-315). Any one fails
    the build (X2; S2 §1.9, D19)."""
    out = []
    for ln in rom_text.splitlines():
        m = _KILLED.match(ln)
        if m:
            out.append({'pid': int(m.group(1)), 'cmd': m.group(2),
                        'kind': kill_kind(m.group(2))})
    return out


def parse_pgrep(out: str) -> list[tuple[int, str]]:
    """`pgrep -af` output as (pid, command line) pairs."""
    procs = []
    for ln in out.splitlines():
        pid, _, cmd = ln.strip().partition(' ')
        if pid.isdigit():
            procs.append((int(pid), cmd))
    return procs


def _last_value(text: str, key: str, pattern: str) -> str:
    vals = [m.group(1) for m in
            (re.match(rf'^ *{key}: *({pattern})', ln) for ln in text.splitlines()) if m]
    return vals[-1] if vals else ''


def map_variant(params_text: str | None) -> str:
    """The settings a params file records: det, det/q1, base or ? (BAT:312-337)."""
    if params_text is None:
        return '?'                                              # BAT:314
    d = _last_value(params_text, 'minimum_travel_distance', r'[0-9.]+')
    h = _last_value(params_text, 'minimum_travel_heading', r'[0-9.]+')
    t = _last_value(params_text, 'minimum_time_interval', r'[0-9.]+')
    q = _last_value(params_text, 'scan_queue_size', r'[0-9]+')
    if not (d and h and t):                                     # BAT:321
        return '?'
    try:
        zeroed = float(d) == 0 and float(h) == 0 and float(t) == 0
    except ValueError:
        zeroed = False
    if not zeroed:                                              # BAT:322-326
        return 'base'
    return 'det' if q else 'det/q1'                             # BAT:332-336


def pgm_counts(path: str) -> tuple[int, int, int]:
    """(occupied, free, unknown) cells of a trinary PGM: 0, 254, 205 (BAT:487-510)."""
    with open(path, 'rb') as f:
        data = f.read()
    if data[:2] != b'P5':
        raise ValueError(f'{path}: not a binary PGM')
    i, fields = 2, []
    while len(fields) < 3:
        while i < len(data) and data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while i < len(data) and data[i:i + 1] != b'\n':
                i += 1
            continue
        j = i
        while j < len(data) and not data[j:j + 1].isspace():
            j += 1
        fields.append(data[i:j])
        i = j
    i += 1
    w, h = int(fields[0]), int(fields[1])
    px = data[i:i + w * h]
    return px.count(0), px.count(254), px.count(205)


def read_text(path: str) -> str | None:
    try:
        with open(path, 'rb') as f:
            return f.read().decode('utf-8', errors='replace')
    except OSError:
        return None


def nonempty(path: str) -> bool:
    return os.path.isfile(path) and os.path.getsize(path) > 0   # BAT:876, `-s`


def write_json(path: str, obj) -> None:
    tmp = f'{path}.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(obj, f, indent=2)
        f.write('\n')
    os.replace(tmp, path)


# ── arguments ───────────────────────────────────────────────────────────────

_PREFIX = re.compile(r'[A-Za-z0-9]+(_[A-Za-z0-9]+)*')


def argument_problems(robot: int, prefix: str, folder: str, argv: list[str],
                      repo: str = REPO_ROOT) -> list[str]:
    """What is wrong with the command line, or nothing."""
    problems = []
    if not 0 <= robot <= 4:                                     # BAT:265-267
        problems.append(f"--robot: '{robot}' is not a robot id 0..4")
    if not _PREFIX.fullmatch(prefix):
        problems.append(f"--prefix: '{prefix}' must be letters and digits in "
                        "groups joined by single '_'")
    logs = os.path.join(os.path.realpath(repo), LOGS_ROOT)
    real = os.path.realpath(folder)
    if not real.startswith(logs + os.sep):
        problems.append(f'--folder: {folder} is not inside {LOGS_ROOT}/, which '
                        'git ignores (.gitignore:8); bags and logs go there, as '
                        "BAT's do (BAT:176)")
    for a in argv:
        if ARGV_FORBIDDEN.search(a):                            # BAT:93-101; ROM:475
            problems.append(f"'{a}' names slam_toolbox, free_space_relay or a bag "
                            "play: in this script's command line it would stop "
                            'run_offline_maps.sh at its preflight (ROM:475)')
    return problems


def repo_relative(path: str, repo: str = REPO_ROOT) -> str:
    """A path inside the repo as BAT writes them, relative to the repo root."""
    a = os.path.abspath(path)
    root = os.path.realpath(repo)
    real = os.path.realpath(a)
    if real == root or real.startswith(root + os.sep):
        return os.path.relpath(real, root)
    return a


# ── output and processes ────────────────────────────────────────────────────

class Out:
    """Everything printed goes to stdout and the batch log (BAT:279-288)."""

    def __init__(self, stream=None, log_path: str | None = None):
        self.stream = stream if stream is not None else sys.stdout
        self.log = open(log_path, 'a', encoding='utf-8') if log_path else None

    def write(self, text: str) -> None:
        self.stream.write(text)
        self.stream.flush()
        if self.log:
            self.log.write(text)
            self.log.flush()

    def say(self, text: str = '') -> None:
        self.write(text + '\n')

    def close(self) -> None:
        if self.log:
            self.log.close()
            self.log = None


def _proc_stat(pid: int) -> tuple[str, str] | None:
    """(state, start time) from /proc/<pid>/stat, or None if it is gone."""
    try:
        with open(f'/proc/{pid}/stat', 'rb') as f:
            data = f.read().decode('ascii', errors='replace')
    except OSError:
        return None
    rest = data[data.rfind(')') + 2:].split()
    if len(rest) < 20:
        return None
    return rest[0], rest[19]


class Proc:
    """Every process, signal and pause this script makes, in one place."""

    def __init__(self, out: Out):
        self.out = out

    def which(self, name: str) -> str | None:
        return shutil.which(name)

    def capture(self, argv: list[str], env: dict | None = None) -> tuple[int, str, str]:
        try:
            p = subprocess.run(argv, env=env, capture_output=True, text=True,
                               errors='replace')
        except FileNotFoundError as e:
            return 127, '', str(e)
        return p.returncode, p.stdout, p.stderr

    def run(self, argv: list[str], log_path: str, env: dict | None = None,
            shown: str | None = None) -> tuple[int, str]:
        """One step, to its own log and to the batch log (BAT:384-391).

        Each step runs in its own session (S2 §1.7), so a signal meant for this
        script reaches the step once, from here, and ROM's trap stops its own
        children (ROM:341-343).
        """
        self.out.say()
        self.out.say(f'  + {shown or shlex.join(argv)}')        # BAT:387
        self.out.say(f'    log: {log_path}')                    # BAT:388
        chunks = []
        with open(log_path, 'wb') as log:
            p = subprocess.Popen(argv, env=env, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, start_new_session=True)
            try:
                for raw in iter(p.stdout.readline, b''):
                    log.write(raw)
                    log.flush()
                    text = raw.decode('utf-8', errors='replace')
                    self.out.write(text)
                    chunks.append(text)
                rc = p.wait()
            except BaseException:
                self._stop(p)
                raise
            finally:
                p.stdout.close()
        return rc, ''.join(chunks)

    def _stop(self, p: subprocess.Popen) -> None:
        if p.poll() is not None:
            return
        try:
            p.send_signal(signal.SIGTERM)
            p.wait(timeout=CHILD_STOP_S)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            p.wait()
        except ProcessLookupError:
            pass

    def pgrep(self) -> list[tuple[int, str]]:
        """free_space_relay and slam_toolbox processes alive now (BAT:623, BAT:911)."""
        _rc, out, _err = self.capture(['pgrep', '-af', LEFTOVER_RE])
        return parse_pgrep(out)

    def identity(self, pid: int) -> str | None:
        st = _proc_stat(pid)
        return st[1] if st else None

    def alive(self, pid: int, ident: str | None) -> bool:
        """Running, not a zombie, and still the process first seen: PID numbers
        are recycled (ROM:219-225, ROM:254-265)."""
        st = _proc_stat(pid)
        return (ident is not None and st is not None
                and st[0] not in ('Z', 'X') and st[1] == ident)

    def signal(self, pid: int, sig: int) -> None:
        try:
            os.kill(pid, sig)
        except (ProcessLookupError, PermissionError):
            pass

    def sleep(self, seconds: float) -> None:
        time.sleep(seconds)


# ── the driver ──────────────────────────────────────────────────────────────

class Builder:
    """One run's four extfix maps."""

    def __init__(self, bag: str, robot: int, prefix: str, folder: str, proc, out: Out,
                 environ: dict | None = None, mapdir: str = MAPDIR,
                 slamlogs: str = SLAMLOGS, expected_lib_sha: str = EXTFIX_LIB_SHA,
                 batch_log: str | None = None, room=None):
        # room: bag_overlap.load_room()'s Room for a generated room, its paths
        # as CRB is to be given them; None, the knowledge world (ruling 1.8).
        self.room = room
        self.bag = bag
        self.k = robot
        self.prefix = prefix
        self.folder = folder
        self.proc = proc
        self.out = out
        self.environ = dict(os.environ if environ is None else environ)
        self.mapdir = mapdir
        self.slamlogs = slamlogs
        self.expected_lib_sha = expected_lib_sha
        self.batch_log = batch_log
        self.run = run_name(prefix, robot)
        self.summary_file = summary_path(prefix, robot, folder)
        self.names = {c: cut_names(prefix, robot, c, folder, mapdir, slamlogs)
                      for c in CUTS}
        self.head = '?'
        self.overlay = self.lib = self.lib_sha = None
        self.ref_start = self.ref_src = None
        self.summary = None

    # ── preflight (BAT:512-628) ──

    def preflight(self) -> None:
        say = self.out.say
        say(RULE)
        say('  offline extfix builds of one run -- SPEC_b3_step2 §1.9')
        say(RULE)
        say(f'  started        {utc_now()} (UTC)')               # BAT:517
        say(f'  bag            {self.bag}')
        say(f'  robot          {self.k}')
        say(f'  run            {self.run}  (prefix {self.prefix})')
        say(f'  folder         {self.folder}')
        say(f"  cuts           {' '.join(map(str, CUTS))} s of sim")
        if self.room is None:
            say(f'  spawn-rev      {SPAWN_REV} (fixed, BAT:118)')
        else:
            say(f'  world          {self.room.world} (sha256 '
                f'{self.room.world_sha256[:16]})')
            say(f'  spawns         {self.room.source()}; CRB gets --world-path '
                'in place of --spawn-rev (S2 v1.1 ruling 1.8)')
        say(f'  determinism    DETERMINISTIC={DET_MODE} (fixed, BAT:133)')
        say('  travel gate    on (BAT:170, as B2\'s extfix maps were built)')
        say(f'  replay         SCAN_MATCHING={SCAN_MATCHING} '
            f'FREE_SPACE_RELAY={FREE_SPACE_RELAY} (BAT:870)')
        say(f'  builds         at most {MAX_BUILDS} per cut, from one stripped bag (X2)')
        if self.batch_log:
            say(f'  batch log      {self.batch_log}')              # BAT:526
        self.head = self.repo_head()
        say(f'  repo           {REPO_ROOT} @ {self.head}')        # BAT:527

        for f in (CHECK, STRIP, OFFLINE, SCAN_FACTS):            # BAT:532-534
            if not os.path.isfile(os.path.join(REPO_ROOT, f)):
                raise Fatal(f'missing script: {f}')
        for tool in ('ros2', 'pgrep', 'bash', 'python3'):         # BAT:537-538
            if not self.proc.which(tool):
                raise Fatal(f'{tool} is not on PATH.' + (
                    ' Run: source /opt/ros/jazzy/setup.bash && source '
                    f'{REPO_ROOT}/install/setup.bash' if tool == 'ros2' else ''))
        rc, _out, _err = self.proc.capture(['python3', '-c', 'import rosbag2_py'])
        if rc != 0:                                               # BAT:544-545
            raise Fatal('python3 cannot import rosbag2_py -- source '
                        '/opt/ros/jazzy/setup.bash first')
        rc, out, _err = self.proc.capture(['ros2', 'pkg', 'executables', 'nsk_swarm'])
        if rc != 0 or 'free_space_relay' not in out:              # BAT:553-555
            raise Fatal('free_space_relay is not in the sourced nsk_swarm. Build '
                        'from the repo root (colcon build --packages-select '
                        'nsk_swarm) and source install/setup.bash.')
        _rc, out, _err = self.proc.capture(['ros2', 'pkg', 'prefix', 'nsk_swarm'])
        say(f"  nsk_swarm      {out.strip() or '?'}")             # BAT:556

        if not os.path.isdir(self.bag):                           # BAT:559
            raise Fatal(f'raw bag not found: {self.bag}')
        if not os.path.isfile(os.path.join(self.bag, 'metadata.yaml')):  # BAT:560-561
            raise Fatal(f'{self.bag} is not a rosbag2 directory (no metadata.yaml)')
        say('  raw bag        present (metadata.yaml)')               # BAT:563

        # The overlay hash, once, before the first build (X7; BAT:569-601).
        self.overlay, self.lib, self.lib_sha = check_overlay(
            self.environ, self.expected_lib_sha)
        say(f'  extfix         {self.overlay}')                  # BAT:599-602
        say(f'                 {self.lib}')
        say(f'                 sha256={self.lib_sha} == EXTFIX_LIB_SHA, so this '
            'is the patched build')

        knobs = [v for v in ROM_KNOBS + (f'DUR_{self.k}', f'START_{self.k}')
                 if self.environ.get(v)]
        if knobs:
            raise Fatal(f"{', '.join(f'{v}={self.environ[v]}' for v in knobs)} "
                        'set in the environment: run_offline_maps.sh would read '
                        "it and build a map that is not BAT's settings' map "
                        '(BAT:869-871). Unset it.')

        existing = self.existing_outputs()
        if existing:
            raise Fatal('these exist already, and this script overwrites '
                        'nothing:\n' + '\n'.join(f'    {p}' for p in existing)
                        + '\nUse a new prefix, or move them aside.')

        left = self.proc.pgrep()                                  # BAT:623-628
        if left:
            for pid, cmd in left:
                say(f'    {pid} {cmd}')
            raise Fatal('free_space_relay or slam_toolbox is already running. '
                        'These would contaminate /map, and this script must not '
                        'kill processes it did not start.')

    def repo_head(self) -> str:
        rc, out, _err = self.proc.capture(['git', '-C', REPO_ROOT, 'rev-parse',
                                           '--short', 'HEAD'])
        if rc != 0:
            return '?'
        rc_diff, _o, _e = self.proc.capture(['git', '-C', REPO_ROOT, 'diff', '--quiet'])
        return out.strip() + ('' if rc_diff == 0 else ' (dirty)')

    def existing_outputs(self) -> list[str]:
        paths = [self.summary_file, self.names[CUTS[0]]['ref_check_log']]
        for c in CUTS:
            n = self.names[c]
            paths += [n[key] for key in ('slamin', 'pgm', 'yaml', 'slam_log',
                                         'params', 'map_to_odom', 'check_log',
                                         'strip_log', 'offline_log')]
            paths += sorted(glob.glob(os.path.join(
                glob.escape(self.folder), f"{glob.escape(n['cutrun'])}_*_attempt*.log")))
        seen = []
        for p in paths:
            if os.path.lexists(p) and p not in seen:
                seen.append(p)
        return seen

    # ── the dry run (BAT:632-687, BAT:950-959) ──

    def plan(self) -> None:
        say = self.out.say
        fmt = '  %-6s %-52s %-56s %s'
        say()
        say(fmt % ('cut', 'stripped bag (to be written)', 'map (to be written)',
                   'binary'))
        for c in CUTS:
            n = self.names[c]
            say(fmt % (f'{c}s', n['slamin'], n['pgm'], self.lib_sha))
        say()
        say(f'  {len(CUTS)} planned build(s); nothing was checked, stripped or '
            'replayed, and nothing was written but the batch log.')

    # ── the summary ──

    def begin(self) -> None:
        self.summary = {
            'tool': 'experiments/corpus/build_offline.py',
            'spec': 'docs/specs/SPEC_b3_step2.md section 1.9',
            'started_utc': utc_now(), 'finished_utc': None,
            'repo_head': self.head,
            'bag': self.bag, 'robot': self.k, 'prefix': self.prefix,
            'folder': self.folder, 'run': self.run, 'batch_log': self.batch_log,
            'settings': {
                'cuts': list(CUTS),
                'spawn_rev': SPAWN_REV if self.room is None else None,
                'deterministic': DET_MODE, 'travel_gate': TRAVEL_GATE,
                'scan_matching': SCAN_MATCHING, 'free_space_relay': FREE_SPACE_RELAY,
                'ref_min_sim': REF_MIN_SIM, 'max_builds_per_cut': MAX_BUILDS,
            },
            'overlay': {'path': self.overlay, 'lib': self.lib,
                        'sha256_16': self.lib_sha, 'expected': self.expected_lib_sha},
            'reference_start': None, 'reference_source': None,
            'status': 'running', 'exit_code': None, 'message': None,
            'cuts': [],
        }
        if self.room is not None:
            # After 'settings', and only in a room: without one the summary
            # keeps its keys (ruling 1.8).
            items = list(self.summary.items())
            at = [key for key, _ in items].index('settings') + 1
            self.summary = dict(items[:at] + [('room', self.room_record())]
                                + items[at:])
        self.write_summary()

    def room_record(self) -> dict:
        """Both files of the room's pair, by path and sha256 (ruling 1.8)."""
        return {'world': str(self.room.world),
                'world_sha256': self.room.world_sha256,
                'truth': str(self.room.truth),
                'truth_sha256': self.room.truth_sha256}

    def crb_world_args(self) -> list[str]:
        """What tells CRB the run's world: BAT's spawn rev, or the room's
        world file in its place (ruling 1.8)."""
        if self.room is None:
            return ['--spawn-rev', SPAWN_REV]
        return ['--world-path', str(self.room.world)]

    def write_summary(self) -> None:
        if self.summary is not None:
            write_json(self.summary_file, self.summary)

    def finish(self, status: str, code: int, message: str) -> int:
        if self.summary is not None:
            self.summary.update(status=status, exit_code=code, message=message,
                                finished_utc=utc_now())
            self.write_summary()
            self.print_table()
            self.out.say(f'  summary: {self.summary_file}')
        self.out.say(f'  exit {code}: {message}')
        return code

    def print_table(self) -> None:
        """BAT's closing table (BAT:339-364), one row per cut."""
        say = self.out.say
        fmt = '  %5s  %-8s %6s  %8s %10s  %8s %8s %8s  %5s %9s  %s'
        say()
        say(RULE)
        say(fmt % ('cut', 'status', 'builds', '--start', '--duration', 'occupied',
                   'free', 'unknown', 'drops', 'leftovers', 'library'))
        for e in self.summary['cuts']:
            g = e.get('gates') or {}
            grid = e.get('grid') or {}
            lib = (e.get('library') or {}).get('sha256_16', '-')
            say(fmt % (e['cut'], e['status'], len(e['attempts']), e['start'] or '-',
                       e['duration'] or '-', grid.get('occupied', '-'),
                       grid.get('free', '-'), grid.get('unknown', '-'),
                       g.get('drops', '-'), g.get('leftovers', '-'), lib))
        say(RULE)

    # ── the builds ──

    def build_all(self) -> None:
        for cut in CUTS:
            self.build_cut(cut)

    def _stop_run(self, entry: dict, message: str):
        entry['status'] = 'stopped'
        entry['reason'] = message
        self.write_summary()
        raise Fatal(message)

    def build_cut(self, cut: int) -> None:
        say = self.out.say
        n = self.names[cut]
        entry = {
            'cut': cut, 'bagrun': n['bagrun'], 'cutrun': n['cutrun'],
            'status': 'running', 'reason': None,
            'start': None, 'duration': None,
            'check': {'log': n['check_log'], 'exit': None, 'verdicts': None},
            'strip': {'log': n['strip_log'], 'exit': None},
            'stripped_bag': n['slamin'],
            'map': {'pgm': n['pgm'], 'yaml': n['yaml']},
            'offline_log': n['offline_log'], 'slam_log': n['slam_log'],
            'params': n['params'], 'map_to_odom': n['map_to_odom'],
            'library': None, 'gates': None, 'grid': None,
            'attempts': [], 'leftovers_stopped': [], 'wall_s': None,
        }
        self.summary['cuts'].append(entry)
        self.write_summary()
        t0 = time.monotonic()

        say()                                                     # BAT:691-694
        say(RULE)
        say(f"  robot_{self.k}   cut {cut}s   ->  {n['map_stem']}")
        say(RULE)

        # ── [1/4] C1-C4 at this cut, on the RAW bag (BAT:753-767) ──
        say()
        say(f'  [1/4] check_run_bag.py --min-sim {cut}')
        rc, text = self.proc.run(
            ['python3', CHECK, '--bag', self.bag, '--robot', str(self.k),
             *self.crb_world_args(), '--min-sim', str(cut)], n['check_log'])
        verdicts = check_verdicts(text)
        entry['check'].update(exit=rc, verdicts=verdicts)
        for c in ('C1', 'C2', 'C3', 'C4'):                        # BAT:761-765
            v = verdicts[c]
            if v != 'PASS':
                self._stop_run(entry, f"{n['bagrun']}: {c} is {v or '<missing>'}, "
                                      f"not PASS ({n['check_log']})")
        if rc != 0:                                               # BAT:766
            self._stop_run(entry, f"{n['bagrun']}: check_run_bag.py exited {rc} "
                                  f"({n['check_log']})")
        say('    ' + ' '.join(f'{c}={verdicts[c]}' for c in verdicts))  # BAT:767
        try:
            start, dur = parse_segment(text)                      # BAT:769-775
        except ValueError as e:
            self._stop_run(entry, f"{n['bagrun']}: {e}")
        entry.update(start=start, duration=dur)
        say(f'    --start {start} --duration {dur}')              # BAT:776

        # ── [2/4] --start must not move between cuts (A1; BAT:778-806) ──
        say()
        say(f"  [2/4] consistency: --start must equal this run's offset at "
            f'--min-sim {REF_MIN_SIM}')
        if self.ref_start is None:
            self.resolve_reference(cut, start, n, entry)
        if not start_matches(start, self.ref_start):              # BAT:804-805
            self._stop_run(entry, f"{n['bagrun']}: --start {start} but --min-sim "
                                  f'{REF_MIN_SIM} gives {self.ref_start}. --start is '
                                  'the offset of the first nonzero command and must '
                                  'not move between cuts; something is wrong with '
                                  f'the bag, not with the cut. Reference: {self.ref_src}')
        say(f'    {start} == {self.ref_start}  ok  (reference: {self.ref_src})')  # BAT:806

        # ── [3/4] strip, once per cut (BAT:835-861) ──
        say()
        say('  [3/4] strip the RAW bag, with the travel gate')
        strip_start = time.monotonic()
        rc, _text = self.proc.run(
            ['python3', STRIP, self.bag, n['slamin'], '--start', start,
             '--duration', dur, '--travel-gate', str(self.k)],   # BAT:855-858
            n['strip_log'])
        entry['strip']['wall_s'] = round(time.monotonic() - strip_start, 3)
        entry['strip']['exit'] = rc
        self.write_summary()
        if rc != 0:                                               # BAT:859
            self._stop_run(entry, f"{n['bagrun']}: strip_bag_for_offline_slam.py "
                                  f"failed ({n['strip_log']})")
        if not os.path.isfile(os.path.join(n['slamin'], 'metadata.yaml')):  # BAT:860
            self._stop_run(entry, f"{n['bagrun']}: {n['slamin']} is not a bag "
                                  'after the strip')

        # ── [4/4] the map, built at most MAX_BUILDS times from that bag (X2) ──
        for attempt in range(1, MAX_BUILDS + 1):
            if attempt > 1:
                self.stop_leftovers(entry, attempt)               # A2
            rec = self.build_once(n, entry, attempt)
            if rec['ok']:
                break
        else:
            entry['status'] = 'failed'
            entry['wall_s'] = round(time.monotonic() - t0, 1)
            why = '; '.join(f"build {r['attempt']}: {', '.join(r['reasons'])}"
                            for r in entry['attempts'])
            entry['reason'] = why
            self.write_summary()
            raise ChatRuling(
                EXIT_THREE_FAILURES, 'three_failures',
                f"{n['cutrun']} failed {MAX_BUILDS} builds from the same stripped "
                f"bag {n['slamin']} ({why}). The run stops here for a chat ruling "
                '(SPEC_b3_step2 §1.9, X2); the stripped bag and every build\'s '
                'logs are kept.')

        entry.update(status='built', library=rec['library'], gates=rec['gates'],
                     grid=rec['grid'], wall_s=round(time.monotonic() - t0, 1))
        self.write_summary()
        secs = int(entry['wall_s'])
        say(f'  done in {secs // 60} min {secs % 60} s')           # BAT:945-946

    def resolve_reference(self, cut: int, start: str, n: dict, entry: dict) -> None:
        """The run's --start at --min-sim 1200, once per run (BAT:781-803)."""
        say = self.out.say
        if cut == REF_MIN_SIM:                                    # BAT:782-786
            self.ref_start = start
            self.ref_src = f"the same invocation ({n['check_log']})"
        else:
            log = n['ref_check_log']                              # BAT:788-793
            _rc, text = self.proc.run(
                ['python3', CHECK, '--bag', self.bag, '--robot', str(self.k),
                 *self.crb_world_args(), '--min-sim', str(REF_MIN_SIM)], log)
            ref = parse_ref_start(text)                           # BAT:794-798
            if ref is None:
                self._stop_run(entry, f'{self.run}: --min-sim {REF_MIN_SIM} printed '
                                      'no strip-convention offset, so the cut\'s '
                                      f'--start cannot be corroborated ({log})')
            c4 = check_verdicts(text)['C4']                       # BAT:800-801
            self.ref_start, self.ref_src = ref, log
            say(f'    at --min-sim {REF_MIN_SIM}: offset {ref}, C4 '
                f"{c4 or '<missing>'} (reported, not gated)")
        self.summary['reference_start'] = self.ref_start
        self.summary['reference_source'] = self.ref_src

    def rom_env(self, n: dict) -> dict:
        """BAT's replay environment (BAT:869-871), the overlay in it (BAT:598)."""
        env = dict(self.environ)
        env.update(SLAM_TOOLBOX_OVERLAY=self.overlay, BAG=n['slamin'],
                   RUN=n['cutrun'], SCAN_MATCHING=SCAN_MATCHING,
                   FREE_SPACE_RELAY=FREE_SPACE_RELAY, DETERMINISTIC=DET_MODE)
        return env

    def build_once(self, n: dict, entry: dict, attempt: int) -> dict:
        say = self.out.say
        rec = {'attempt': attempt, 'ok': False, 'reasons': [], 'rom_exit': None,
               'library': None, 'killed': [], 'variant': None, 'grid': None,
               'gates': None, 'preserved_logs': [], 'wall_s': None}
        entry['attempts'].append(rec)
        t0 = time.monotonic()
        reasons = rec['reasons']

        say()
        say(f'  [4/4] the extfix map, build {attempt} of at most {MAX_BUILDS}')
        # The overlay travels in the environment; `env` in the shown command is
        # the record of it, as in BAT's log (BAT:863-868).
        shown = (f"env SLAM_TOOLBOX_OVERLAY={self.overlay} BAG={n['slamin']} "
                 f"RUN={n['cutrun']} SCAN_MATCHING={SCAN_MATCHING} "
                 f'FREE_SPACE_RELAY={FREE_SPACE_RELAY} DETERMINISTIC={DET_MODE} '
                 f'bash {OFFLINE} {self.k}')
        rc, text = self.proc.run(['bash', OFFLINE, str(self.k)], n['offline_log'],
                                 env=self.rom_env(n), shown=shown)   # BAT:869-872
        rec['rom_exit'] = rc

        # The library ROM loaded must be the overlay's (X7; ROM:452-470, ROM:556).
        # A wrong binary is not redone: a redo would load the same one.
        libs = rom_libraries(text)
        if libs:
            path, sha, karto = libs[-1]
            rec['library'] = {'path': path, 'sha256_16': sha, 'karto_sha256_16': karto}
        lib_ok, lib_why = judge_rom_library(libs, self.expected_lib_sha)
        if (libs and not lib_ok) or (rc == 0 and not libs):
            reasons.append(lib_why)
            rec['wall_s'] = round(time.monotonic() - t0, 1)
            self._stop_run(entry, f"{n['cutrun']}: {lib_why} ({n['offline_log']})")
        if lib_ok:
            say(f'    library: {lib_why}')

        # A process ROM had to SIGKILL fails the build (X2; S2 §1.9, D19).
        rec['killed'] = killed_processes(text)
        if rec['killed']:
            reasons.append('run_offline_maps.sh SIGKILLed ' + ', '.join(
                f"{k['kind']} (pid {k['pid']})" for k in rec['killed']))

        if rc != 0:                                               # BAT:869-872
            reasons.append(f'run_offline_maps.sh exited {rc}' if rc > 0 else
                           f'run_offline_maps.sh was killed by signal {-rc}')
        else:
            rec['variant'] = map_variant(read_text(n['params']))  # BAT:873-875
            if rec['variant'] != 'det':
                reasons.append(f"params file reads '{rec['variant']}'")
                self._stop_run(entry, f"{n['cutrun']}: built with DETERMINISTIC="
                                      f"{DET_MODE} but its params file reads "
                                      f"'{rec['variant']}', not 'det'")
            if not (nonempty(n['pgm']) and nonempty(n['yaml'])):  # BAT:876-877
                reasons.append(f"run_offline_maps.sh exited 0 but {n['pgm']}/.yaml "
                               'is missing or empty')
            else:
                try:                                              # BAT:879-882
                    occ, free, unk = pgm_counts(n['pgm'])
                    rec['grid'] = {'occupied': occ, 'free': free, 'unknown': unk}
                    say(f'    new grid: {occ} occupied, {free} free, {unk} unknown')
                except (OSError, ValueError) as e:
                    reasons.append(f"cannot read the new {n['pgm']}: {e}")
            rec['gates'] = self.gates(n, reasons)

        rec['ok'] = not reasons
        rec['wall_s'] = round(time.monotonic() - t0, 1)
        if not rec['ok']:
            rec['preserved_logs'] = self.preserve(n, attempt)
            say(f"    FAILED BUILD {attempt} of {n['cutrun']}: " + '; '.join(reasons))
        self.write_summary()
        return rec

    def gates(self, n: dict, reasons: list) -> dict:
        """BAT's two per-cut gates (BAT:890-921). A failure is added to `reasons`."""
        say = self.out.say
        g = {'drops': None, 'drop_gate': None, 'drop_reason': None,
             'leftovers': None, 'leftover_gate': None, 'leftover_list': []}
        say()
        say('    gates: dropped scans, and leftovers')            # BAT:894
        slam_text = read_text(n['slam_log'])
        if slam_text is None:                                     # BAT:895
            g['drop_gate'] = 'FAIL'
            g['drop_reason'] = f"no offline slam log at {n['slam_log']}"
            reasons.append(g['drop_reason'])
        else:
            lines = drop_lines(slam_text)                         # BAT:896-897
            g['drops'] = len(lines)
            say(f"    dropped scans: {len(lines)}  ({n['slam_log']})")  # BAT:898
            for ln in lines:                                      # BAT:899-901
                say(f'      {ln}')
            first, err = None, ''
            if lines:                                             # BAT:430-434
                _rc, out, err = self.proc.capture(
                    ['python3', SCAN_FACTS, n['slamin'], str(self.k), '--first-stamp'])
                first = out.rstrip('\n')
            ok, why = judge_drops(lines, first, err)              # BAT:902-904
            g['drop_gate'] = 'pass' if ok else 'FAIL'
            g['drop_reason'] = why
            say(f'    gate: {why}')
            if not ok:
                reasons.append(why)

        # Retried: a stopped process can still be on its way out (BAT:906-914).
        left = []
        for _ in range(LEFTOVER_TRIES):
            left = self.proc.pgrep()
            if not left:
                break
            self.proc.sleep(LEFTOVER_PAUSE_S)
        g['leftovers'] = len(left)
        g['leftover_list'] = [{'pid': p, 'cmd': c} for p, c in left]
        if left:                                                  # BAT:915-919
            for pid, cmd in left:
                say(f'      {pid} {cmd}')
            g['leftover_gate'] = 'FAIL'
            reasons.append(f'{len(left)} free_space_relay/slam_toolbox process(es) '
                           'left behind')
        else:
            g['leftover_gate'] = 'pass'
            say('    leftovers: none (free_space_relay, slam_toolbox)')  # BAT:921
        return g

    def _live(self, procs: list, ident: dict) -> list:
        return [(p, c) for p, c in procs if self.proc.alive(p, ident.get(p))]

    def stop_leftovers(self, entry: dict, attempt: int) -> None:
        """A2: before a redo, stop any leftover relay or slam_toolbox as teardown
        does -- SIGTERM, then SIGKILL 30 s later (S2 §1.7) -- and log it. One
        that survives SIGKILL stops the run for a chat ruling."""
        say = self.out.say
        say()
        say(f'  before build {attempt}: leftover free_space_relay or slam_toolbox (A2)')
        left = self.proc.pgrep()
        if not left:
            say('    none')
            return
        ident = {p: self.proc.identity(p) for p, _c in left}
        rec = {'before_build': attempt,
               'found': [{'pid': p, 'cmd': c} for p, c in left],
               'sigterm': [], 'sigkill': [], 'survivors': []}
        entry['leftovers_stopped'].append(rec)
        for pid, cmd in self._live(left, ident):
            say(f'    SIGTERM {pid}: {cmd[:70]}')
            self.proc.signal(pid, signal.SIGTERM)
            rec['sigterm'].append(pid)
        waited = 0.0
        while waited < TERM_GRACE_S and self._live(left, ident):
            self.proc.sleep(POLL_S)
            waited += POLL_S
        live = self._live(left, ident)
        for pid, cmd in live:
            say(f'    SIGKILL {pid}: {cmd[:70]}')
            self.proc.signal(pid, signal.SIGKILL)
            rec['sigkill'].append(pid)
        waited = 0.0
        while waited < KILL_WAIT_S and self._live(live, ident):
            self.proc.sleep(POLL_S)
            waited += POLL_S
        survivors = self._live(live, ident)
        still = self.proc.pgrep()
        if survivors or still:
            rec['survivors'] = [{'pid': p, 'cmd': c} for p, c in survivors or still]
            message = ('leftover process(es) still running after SIGKILL: '
                       + ', '.join(f'{p} {c[:70]}' for p, c in survivors or still)
                       + '. run_offline_maps.sh refuses to start while one lives '
                       '(ROM:475-479). The run stops here for a chat ruling '
                       '(SPEC_b3_step2 §1.9, A2).')
            entry.update(status='stopped', reason=message)
            self.write_summary()
            raise ChatRuling(EXIT_LEFTOVER_SURVIVED, 'leftover_survived', message)
        say('    stopped')
        self.write_summary()

    def preserve(self, n: dict, attempt: int) -> list[str]:
        """Copy a failed build's two logs aside, before the next build
        overwrites them."""
        kept = []
        for src, dst in zip((n['offline_log'], n['slam_log']),
                            attempt_logs(n, attempt, self.folder)):
            if os.path.isfile(src):
                shutil.copy2(src, dst)
                kept.append(dst)
        return kept


def execute(builder: Builder, dry_run: bool = False) -> int:
    """Preflight, then every cut, and the exit code (module docstring)."""
    out = builder.out
    try:
        builder.preflight()
        if dry_run:
            builder.plan()
            return EXIT_OK
        builder.begin()
        builder.build_all()
    except Fatal as e:
        out.say(f'\nFAILED: {e}')                                  # BAT:369, BAT:373
        return builder.finish('stopped', EXIT_FATAL, str(e))
    except ChatRuling as e:
        out.say(f'\nSTOPPED FOR A CHAT RULING: {e}')
        return builder.finish(e.status, e.code, str(e))
    except KeyboardInterrupt:
        out.say('\ninterrupted (SIGINT)')                          # BAT:377
        return builder.finish('interrupted', EXIT_SIGINT, 'interrupted (SIGINT)')
    except Terminated:
        out.say('\nterminated (SIGTERM)')                          # BAT:378
        return builder.finish('terminated', EXIT_SIGTERM, 'terminated (SIGTERM)')
    return builder.finish('ok', EXIT_OK, f'all {len(CUTS)} cuts built')


def _on_sigterm(_signum, _frame):
    raise Terminated()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__.splitlines()[0],
        epilog='See the module docstring for names, redos and exit codes.')
    ap.add_argument('--bag', required=True, help="the run's RAW bag directory")
    ap.add_argument('--robot', type=int, required=True, help='the explorer K, 0..4')
    ap.add_argument('--prefix', required=True,
                    help="the run's prefix: the run is <prefix>_k<K>")
    ap.add_argument('--folder', required=True,
                    help='where bags and logs go, inside experiments/logs/')
    ap.add_argument('--dry-run', action='store_true',
                    help='preflight and plan only; nothing is built')
    add_world_argument(ap)
    args = ap.parse_args(argv)
    full_argv = sys.argv if argv is None else [sys.argv[0]] + list(argv)
    problems = argument_problems(args.robot, args.prefix, args.folder, full_argv)
    if problems:
        ap.error('; '.join(problems))                              # exit 2

    # The room's pair, loaded before anything runs or is written, or refused
    # at exit 2; None for the knowledge world (rulings 1.8, 1.11).
    room = room_from_args(args, {}, inputs=(args.bag, args.prefix, args.folder))

    # Paths resolved against the caller's directory, then written repo-relative
    # with the repo root as the working directory, as BAT runs (BAT:109-113).
    bag = repo_relative(args.bag)
    folder = repo_relative(args.folder)
    if room is not None:
        room = room._replace(world=Path(repo_relative(str(room.world))),
                             truth=Path(repo_relative(str(room.truth))))
    os.chdir(REPO_ROOT)
    os.makedirs(folder, exist_ok=True)                             # BAT:280
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    batch_log = os.path.join(folder, f'batch_{stamp}.log')         # BAT:281
    out = Out(sys.stdout, batch_log)
    signal.signal(signal.SIGTERM, _on_sigterm)
    try:
        builder = Builder(bag, args.robot, args.prefix, folder, Proc(out), out,
                          batch_log=batch_log, room=room)
        return execute(builder, args.dry_run)
    finally:
        out.close()


if __name__ == '__main__':
    sys.exit(main())
