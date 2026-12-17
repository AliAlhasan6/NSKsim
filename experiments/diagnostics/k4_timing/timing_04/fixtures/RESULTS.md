# Timing 04 · offline acquisition fixtures

**Blocked for a future preflight.** Both suites passed on main from `0936a4ed2519b8cdf752a607601c75d0a882f092`. Pause 2 remains at trial room 74 K4 attempt 2. Work should review the proposed wait and reserves, require fresh SSD headroom and decide how to measure concurrent allocation before authorizing any integration. No run or retry is authorized.

## Recorder start

Wall seconds from recorder dispatch at epoch 1797539209.425, from E/`live.log`, `record.log`, `sim.log` and `native/launch.log` (paths below).

| Offset | Observation |
|---|---|
| −12.129 to −0.005 | Simulator dispatched, R3 and five spawns confirmed, writer checks passed |
| 0 to +26.139 | All five checks missed `/kg_share` and `/nsk/convergence`. Four 3 s sleeps bound untimed check i to [3(i−1), 26.139−3(5−i)] s. |
| +26.139 | Recorder exit 1 detected, zero subscriptions, teardown began |
| +32.676 / +32.764 | Monitor still waiting for similarity query / K4 for compress |
| +33.582 | Engine Ready after creating compress, merge and similarity query services |
| +33.821 to +33.910 / +33.932 | K4 then four other robots logged Started / monitor logged Node started |

Robots create cmd_vel and /kg_share after all three services. The monitor creates /nsk/convergence after similarity query and duplicate checks. Both startup messages follow publisher creation. First graph visibility and the engine delay's cause remain unknown. See `ros2_ws/src/nsk_swarm/` under `nsk_engine/engine_server.py:122`, `nsk_swarm/robot_node.py:307` and `nsk_swarm/convergence_monitor.py:178`.

After existing gates, start on the first poll with positive publisher counts for all 25 required topics together. Names alone can include subscribers. Fixture polls cached counts at 1 s intervals for up to 60 s, allowing margin over the observed 34 s. Injecting K4's marker and monitor + 2 s released at +36 s. Either missing publisher timed out before recorder or explorer. A real cache and its latency remain untested.

With stub discovery, `experiments/slam/record_run.sh` preflight passed in one complete or two partial snapshots and requested 28 topics. Five misses reproduced E/`record.log` exactly. P/`live_gate.py` accepted exactly 26 synthetic subscriptions including K4 cmd_vel and rejected omission or substitution. Only map and map_metadata may follow. Keep the 120 s subscription wait, live recorder and correct open MCAP checks, goal within 300 wall s of explorer, stop at goal + 1230/0.90 wall s and 5 s launch grace. The inclusive 1,200 sim s window still starts at the last clock at or before first nonzero K4 command. Synthetic clock check passed.

## Recorder-first teardown

Real stand-ins used owner and role tracking in `experiments/corpus/run_runtime.py`, with anonymous memory files for bag and markers. Only exit 1 with the exact preflight abort and no bag or metadata marker bypassed the 120 s flush wait. Unknown or opened state retains the requirement.

* Pre-bag teardown took 0.516 s. Owned orphan received TERM, then simulator INT. Supervisor collected recorder exit 1 and simulator exit 0. Helper wait returned ECHILD. Only the fixture reaper collected 17. Historical PID 13622 remains unknown. E/`children.csv` records 21 native simulator waits.
* Opened stand-in flushed in orderly recorder → explorer → simulator INT shutdown (1.021 s). Both delayed stop text and metadata were required. Omitting either failed even with all leaders exiting 0. Exit 1 after opening stayed primary with missing flush recorded separately. No survivors or KILL in any case.

## SSD decision in bytes

E/`monitor.md`, `acquisition.json`, `live.log` and `check.log` show a 1,237,622,784 decrease before the locked projection. Free space fell 966,225,920 from lock (11,671,805,952) to teardown (10,705,580,032), then 1,217,040,384 to the trough (9,488,539,648). It recovered 1,636,741,120 by supervisor exit.

No bag. Evidence alone occupied 28,082,176 eight seconds before trough. Later audit evidence plus traces totaled 42,635,264. Crediting that entire later total against the locked-to-trough drop leaves **2,140,631,040 unmatched** (proxy only). At audit, 11,120,062,464 free leaves 509,108,224 unmatched against lock. Samples are asynchronous. Helper write_bytes 0 and aggregate child output counters cannot attribute transient allocations.

* P/`disk.py` used 912,519,168 allocated for 03 including a 785,616,896 bag, 83,725,554 full export and 216,812,786 temporary, plus 286,942,492 growth. Adding the full 04 drop of 2,183,266,304 to that 1,500,000,000 gives a **3,683,266,304 launch budget**. **Require 13,683,266,304** including the 10 billion floor.
* Within that budget **reserve 1,931,423,488** for teardown, its observed drop plus the non-bag allowance of 714,383,104. **Stop active work at or below 11,931,423,488** and continue monitoring through orderly teardown. Export overlaps 03 traces, scratch and reports may duplicate outputs, and 04 includes diagnostic writes. One failed run cannot bound polling gaps, background demand or pending MCAP flush.
* Injected all eight samples and threshold edges. Old launch minimum 11.5 billion passed. Entry exceeded the old 10.3 billion guard, disabled during teardown. Proposed rule refused lock and pre-sim (11,671,728,128). Even the active guard trips at pre-sim. Waiting until entry leaves a 511,460,352 shortfall. Earlier shutdown effects remain unknown.

## Reproduce from root

O contains `check.log`, `supervision.log` and hashes of both scripts and outputs. The following prints fresh results without replacing those files.

```bash
set -eo pipefail
L=experiments/logs/b3test
E=$L/b3test_room74_k4_timing_04_evidence
P=$L/room74_k4_preflight_2f6b908
O=$L/room74_k4_offline_0936a4e
F=experiments/diagnostics/k4_timing/timing_04/fixtures
git status -sb
git rev-parse HEAD
test "$(wc -l < "$E/SHA256SUMS")" = 76
echo "4ef871928eb40c1a240f97e9845ae09828d338c4144dfe71fa903fc7be34e1d4  $E/SHA256SUMS" | sha256sum -c -
sha256sum --strict -c --quiet "$E/SHA256SUMS" "$P/SHA256SUMS" "$P/inputs.sha256" "$O/SHA256SUMS"
grep 'full.json$' "$L/room74_k4_export_d92645b/SHA256SUMS" | sha256sum --strict -c -
venv/bin/python -B "$L/room74_k4_r10_2566c29/reconstruction/planner.py" | cmp - "$E/planner-after.txt"
venv/bin/python -B "$F/check.py"
venv/bin/python -B "$F/supervision.py"
df -B1 .
```
