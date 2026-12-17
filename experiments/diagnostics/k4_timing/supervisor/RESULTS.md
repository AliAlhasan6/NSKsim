# Room 74 K4 diagnostic supervisor

**Offline integration passed. Live eligibility remains blocked.** Based on main
`06868234ba3878e951e6bbc99db91acf1f161060`. The read-only trial planner still
matches Pause 2, room 74 K4 attempt 2. The SSD was 2,580,542,208 bytes short at
the [audit](../../../logs/b3test/room74_k4_integration_0686823/audit.log).
Work should review this integration before any new preflight. There is no
authorization or fresh sealed plan for an acquisition.

## Supervisor boundary

[supervise.py](supervise.py) owns the diagnostic launch, waits, recorder gate,
teardown and final owner checks. It calls the unchanged `Attempt.launch` and
`Runtime.stop`. The sealed timing 04 `once.py` remains historical. A future
one-shot host wrapper would call `supervise(rt, locks, plan, spawn, writers, scratch)`
in place of its local Diagnostic class and launch/teardown block.

* The wrapper must use a preflighted `DiagnosticRuntime` with the same sourced
  Jazzy discovery environment in supervisor and roles. It supplies both retained
  host locks, K4 spawn, a fresh checked diagnostic plan and private scratch
  path. Keep the revision, sealed argv/environment, planner, host, fresh path,
  prefix, signal handling, one-use and native postchecks from timing 04.
  `writers.identify()` supplies the plan-bound PID, mappings, bindings and pipe
  audit and returns role PIDs. `writers.continuity()` rechecks identity and
  parentage during waits. These live inputs and postchecks still need a separate
  preflight. The tests substitute the writer audit and dispatch, use private
  lock files and never execute a role command. Their command records show
  intended arguments. Their MCAP markers contain only 18 stand-in bytes.
* After R3, five spawns and writer checks, one Jazzy context observes all 25
  required topics for up to 60 monotonic seconds, with a one-second sleep
  between unsuccessful polls. Each poll counts publisher endpoint IDs present
  on **both** sides of one common observation point. Jazzy supplies per-topic
  cached information. This brackets the observation without claiming an
  atomic network snapshot. No counts survive from an earlier poll.
* The recorder retains its own five advertisement checks and 28 requests.
  The explorer still needs the 120 s subscription gate, exact 26 including
  K4 cmd_vel, preflight and start text, a live recorder and open MCAP in
  the correct bag. Only map and map_metadata may follow. Keep first goal
  within 300 wall seconds, stop at goal + 1230/0.90 wall seconds, 5 s launch
  grace and the inclusive 1,200 sim seconds from the last clock at or before
  the first nonzero K4 command. No live window was measured.

## Offline evidence

All paths below are under
[room74_k4_integration_0686823](../../../logs/b3test/room74_k4_integration_0686823/).
See `graph.log`, `supervisor.log`, `audit.log`, and each case's
`evidence/acquisition.json` and `evidence/space.jsonl`. `check.log` matches the
sealed fixture output byte for byte. `supervision.log` is the original process
suite rerun. `inputs.sha256` pins the inputs and `SHA256SUMS` covers the new
files and supervisor sources.

| Localhost ROS case | Polls | Poll ms min / median / max | Recorder stage wall s | Result |
|---|---:|---:|---:|---|
| Delayed, domain 81 | 7 | 0.586 / 2.381 / 2.608 | 6.059 | All 25, then recorder and explorer stand-ins |
| Missing /kg_share, domain 82 | 60 | 0.717 / 2.253 / 2.982 | 60.006 | Timeout before recorder |
| Subscriber alone on /nsk/convergence, domain 83 | 60 | 0.720 / 2.304 / 2.841 | 60.006 | Timeout before recorder |

The delayed pair was seen separately in both orders before both were present.
The successful poll started 601 ms after the final publisher creation returned.
This includes the polling interval. The synthetic String endpoints measure
discovery only. Live discovery latency and engine startup remain unknown.

Of 16 other entry-point cases, only exit 1 with the complete timing 04 abort
log digest and absent bag path skipped flush. That case took 0.623 s overall.
One extra log line or even an empty bag directory retained the 120 s wait
with a surviving helper (accelerated clock). The recorder error stayed
primary, including exit after opening. Delayed stop text **and** metadata
passed. Missing either failed despite clean leader exits. Replacing cmd_vel
with a map subscription blocked the explorer. The schedule used a virtual clock.

The supervisor collected direct leader statuses. For orphan helpers it got
ECHILD, signalled TERM and observed disappearance. Only the test parent
collected 17. Historical PID 13622 still has unknown exit status. Normal
INT order was recorder, explorer, simulator. No KILL or surviving owned
process in any case.

## Storage

Both locked and final pre-dispatch checks admitted 13,683,266,304 bytes and
refused one byte less. Active work continued at 11,931,423,489 and stopped at
11,931,423,488, including with all roles present. Each injected reading checked
both locks were exclusive. The three historical launch readings each refused
independently. To exercise shutdown past that refusal, `history` admitted
stand-ins with synthetic headroom and applied the pre-simulator reading as
an active sample. It stopped and retained all five teardown readings through
recovery to 11,125,280,768, including the 9,488,539,648 trough. The floor
breach remained secondary. This cannot predict a different shutdown's trough.

[storage.py](storage.py) records paired samples at both launch checks, active
polls, role transitions and through teardown including runtime wait loops
(250 ms sleep) and the final check. Each JSON line brackets the walk and
free-byte query with monotonic nanoseconds and records epoch nanoseconds
at entry. The walk counts allocated blocks × 512 once per inode on the SSD,
without following symlinks, for evidence (including role logs and service),
bag, trace, sibling report and scratch. Use the same monitor for subsequent
wrapper output checks. Free bytes come from the evidence filesystem.
The signed **unattributed** residual is free-space loss since lock less growth
in those allocations. Walks and reads are sequential, and synchronous audits
and scheduling can leave gaps. No process attribution follows from a residual.
Fixture free bytes are injected. Timing 04 lacks paired samples. Its 2,140,631,040
byte unmatched estimate used later allocations as a proxy and remains
unattributed. See the [original derivation](../timing_04/fixtures/RESULTS.md).

## Reproduce from the repository root

Use the local Jazzy environment with localhost DDS sockets. The tests use
fresh output paths. The original evidence is read only.

```bash
set -eo pipefail
L=experiments/logs/b3test
E=$L/b3test_room74_k4_timing_04_evidence
P=$L/room74_k4_preflight_2f6b908
O=$L/room74_k4_offline_0936a4e
F=experiments/diagnostics/k4_timing/timing_04/fixtures
PL=$L/room74_k4_r10_2566c29/reconstruction/planner.py
D=${F%/fixtures}
I=experiments/diagnostics/k4_timing/supervisor
X=$L/room74_k4_integration_0686823
git status -sb
git rev-parse HEAD
sha256sum --strict -c --quiet "$X/SHA256SUMS" "$X/inputs.sha256"
test "$(wc -l < "$E/SHA256SUMS")" = 76
echo "4ef871928eb40c1a240f97e9845ae09828d338c4144dfe71fa903fc7be34e1d4  $E/SHA256SUMS" | sha256sum -c -
sha256sum --strict -c --quiet "$E/SHA256SUMS" "$P/SHA256SUMS" "$P/inputs.sha256" "$O/SHA256SUMS"
grep 'full.json$' "$L/room74_k4_export_d92645b/SHA256SUMS" | sha256sum --strict -c -
venv/bin/python -B "$PL" | cmp - "$E/planner-after.txt"
A=$X/audit.sh
X=$(mktemp -d "$L/room74_k4_integration.XXXXXXXX")
venv/bin/python -B "$F/check.py" | tee "$X/check.log" | cmp - "$O/check.log"
venv/bin/python -B "$F/supervision.py" | tee "$X/supervision.log"
venv/bin/python -B "$I/test_supervisor.py" "$X" | tee "$X/supervisor.log"
venv/bin/python -B "$I/test_graph.py" "$X" 2>&1 | tee "$X/graph.log"
bash "$A" "$X" | tee "$X/audit.log"
sha256sum "$PL" "$E/SHA256SUMS" "$P/SHA256SUMS" "$P/inputs.sha256" "$O/SHA256SUMS" "$F/RESULTS.md" "$L/room74_k4_export_d92645b/full.json" experiments/corpus/{run_one,run_runtime}.py experiments/slam/record_run.sh > "$X/inputs.sha256"
venv/bin/python -B "$PL" | tee "$X/planner.txt" | cmp - "$E/planner-after.txt"
find "$I" "$X" -type f ! -name SHA256SUMS ! -name '*.pyc' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > "$X/SHA256SUMS"
sha256sum --strict -c --quiet "$X/SHA256SUMS" "$X/inputs.sha256"
wc -l "$X/SHA256SUMS"
sha256sum "$X/SHA256SUMS"
df -B1 .
```
