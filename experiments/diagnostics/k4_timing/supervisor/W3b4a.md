# W3b.4a · Comparative monitoring calibration

**Offline engineering only. Stop for independent ChatGPT Work review.**
Parent on main is `3738f8e3501b7fc30fccba3bb69c1c42c0876708`. B2 remains frozen.
B3 step 2 stays at 4/15. Room 74 K4 failed health twice and the planner
remains paused after attempt 2. Timing 04 contributed zero registered
exposure. No admission, acquisition, retry, W3c or W4 interface.

## Design

[Runner](comparison.py) uses the W3b.1 order with **new condition meanings**.

| Condition | Observer | Raw persistence | Fixed allocation walk |
|---|---|---|---|
| A | Full frozen W3a at 1 Hz | No | No |
| B | Candidate multirate | No | No |
| C | Full frozen W3a at 1 Hz | Yes | Yes |
| D | Candidate multirate | Yes | Yes |

Four repetitions in order `ABDC BCAD CDBA DACB`. Each window uses the
half-open interval from its own monotonic origin to origin + 30 s. Slots
0–29 have absolute deadlines one second apart. Each condition gets 120
scheduled seconds, 480 overall. Entry and fixture creation precede separate
one-slot A and B warm-ups. Each warm-up and registered window has new
processes, generation, baselines, caches and event state. Transitions,
startup, registration including drain, shutdown, analysis and finalization
have separate measurements. Preserve delays beyond target, interrupted
windows, cancelled slots, missed opportunities and all completed windows.
There is no replacement window or idle control.

**Historical context only.** [W3b.1](W3b1.md) used A as idle, B as full
collection, C as full plus persistence, D as full plus persistence and walk.
Host01 B and D measured 5.381% and 6.215% of one core, respectively, and
P95 outer latencies of 67,037,240 and 69,771,743 ns. Different transport,
window accounting and observer activity limit direct comparison.

## Collection and inference

[Collector and adapter](comparison_adapter.py) leave the frozen code intact.
A/C use one serial HostObserver per window with its original component
ordering, interpretation and baseline. No ownership assertions in any arm.
B/D directly call the five frequent LinuxSources readers for visibility,
filesystem, devices, locks and database. Only an expensive job enumerates
processes or queries units. Lock-holder birth checks do not enumerate PIDs.
The allocation guard reads available bytes independently. No helper scan.

[W3b.3a](W3b3.md) Model.tick still decides requests, omissions, misses,
periodic priority and event coalescing. A reserved job has an unreachable
completion time and no usable evidence. A validated receipt replaces it
with a Sample, then Model.view publishes through the same baseline, trigger,
visibility and maintenance code. An in-flight placeholder carries inventory
invalidation through loss and recovery of scope. A missed tier invalidates
its outstanding reply. A namespace break can invalidate births independently
of units. Denied PID 1 remains explicit. A positive contradiction or loss
of observer agreement stops the harness even though the adapter supports
the model's recovery for offline comparison.

* The expensive grid starts at 0, 10 and 20 s. Events request a subsequent
  idle tick at least 5 s after the last **actual worker start**. A periodic
  job can start one second after a refresh. Busy deadlines break continuity.
  No catch-up, resubmission or event dispatch between ticks.
* At dispatch the adapter cannot know the start or completion. While busy,
  the tier cannot refresh. At receipt it substitutes the actual start for
  cooldown and aging. Publication uses receipt after decoding. Collection
  end remains a separate measurement. Late delivery can cost a slot even
  if collection ended on time. IPC readiness order governs publication,
  frequent first when both sockets are ready in the same poll. Sequence
  numbers disambiguate equal timestamps. No access to pending values.
* Freshness is inclusive through 2 s frequent and 12 s expensive from
  start. Stale or missing components leave inference. Original timestamps,
  errors, ages and cached state remain inspectable. Epoch time drives timer
  expiry only. The model retains independent deltas, marker changes,
  coalescing, UNKNOWN gaps and positive precedence. No duration is a TF age.
* The host CLI binds providers, clock, output and process creation internally.
  Synthetic execution always writes under a private fixture parent with
  basename `synthetic` outside repository logs. No replay reader feeds the
  host path. Job tokens, record provenance, reference, component sets and
  timestamps are checked. The verifier alone reconstructs persisted data.
  Trust assumes intact code, interpreter, caller and stationary private
  paths. A JSON label or checksum cannot authenticate a malicious producer.

**Helper limitation.** No separately reviewed unit, executable, interpreter,
script, exact invocation or membership binding is available. The expensive
worker records `unavailable_no_binding`, with zero extra helper I/O. Only
this annotation and existing policy evaluation add cost, charged to the
worker and main process. No additional argv, environment or personal fields
are collected. A resident or ambiguous marker cannot earn RESIDENT_IDLE.
Positive activity wins even with gaps. Any future proof requires separate
review and two matching expensive observations under the accepted contract.
Report self namespace, PID 1 link including denial, NSpid and mount gaps,
systemd and journald markers, identities, readable counters, maintenance
coverage and between-poll uncertainty separately. Observed silence cannot
prove inactivity, coverage of hidden processes or a specific transaction.

## Processes and clocks

[Transport](comparison_workers.py) assumes a standalone single-threaded
Linux launcher. Each tier has one forked session leader, a private packet
socket, one anonymous 2 MiB response buffer and a 512 MiB worker address
space ceiling subject to inherited limits. Only one job may be outstanding
per tier. No per-second task queue. The parent polls nonblocking control
messages and waits only until the next deadline, guard or expiry. Replies
have a length and SHA-256 check. The parent holds at most the pending
slots' raw records, current delivery and model baselines plus bounded
summary data. CPU and memory contention and synchronous parent work can
still introduce jitter. Per-window forks also inherit the parent's address
space. Large inventories can exceed a limit and fail the run.

* Startup waits at most 2 s per ready message. W3a's unit query retains its
  3 s timeout and waited-child handling. A query timeout marks the comparison
  incomplete and preserves usable siblings. An outstanding job reaching 5 s
  from dispatch stops collection. Frequent observations continue during the
  wait. Death, EOF, wrong token, corrupt data or late start abort. No restart.
* Shutdown runs in finally even after storage failure. Allow 250 ms for
  the stop snapshot and 100 ms for normal exit within a 1 s reap loop per
  worker. Kill the worker group on failure. The standalone parent is a
  subreaper. Use wait4 on the leader and adopted group children. Record
  forced exits, unaccounted CPU and unreaped processes as failure.
  Parent death signals kill workers. This relies on the fixed query staying
  in the group. Uninterruptible kernel operations, catastrophic parent loss
  and descendants that escape the group cannot be guaranteed recoverable.
* SIGINT and SIGTERM latch interruption. End ordinary work at 870 s to
  leave time for teardown and sealing. The 900 s standalone alarm is a
  last resort. A hard exit can leave partial files without a receipt.
  Keep them. Never reuse that path. Monotonic regression invalidates timing.

All costs and timestamps are ns unless named otherwise. Scheduled to wake
is wake lag, consecutive wakes give scheduler gaps. Dispatch to worker start
is dispatch delay. Scheduled to start is jitter. Begin through end brackets
collection after start notification. The next intervals measure worker JSON
encoding, buffer copy and hash, control send through parent packet receipt,
and payload verification and decoding. IPC includes wake and queue delay.
Scheduled through decoded receipt is end-to-end. Intervals use successive
starts, gaps previous collection end to start. Worker collection intervals
can overlap. Do not sum their wall times. Parent bundle encoding and
exclusive write brackets have separate elapsed and CPU values.

**CPU.** The standalone parent and each worker sample getrusage user plus
system time converted to ns. A ready snapshot and a stop snapshot after
drain separate worker self and already-waited query deltas. This includes
ready/stop handoff overhead at the edges. Startup CPU precedes ready,
shutdown CPU is the inclusive wait4 total less the stopped cumulative
counters. Worker CPU outside the bracket is excluded from registered CPU.
The parent records its own startup, registered and shutdown deltas. Registered
total adds parent self and each worker's self and waited-query deltas once.
Parent serialization, IPC, analysis within the tick and writes are included
where performed. Subcosts must never be added again. Whole-run CPU instead
uses parent self plus its waited children **after reaping**, covering startup,
teardown, warm-up, transitions, analysis and sealing. Missing worker snapshots
leave the registered charge unavailable. Retain inclusive waits for review.
An unreaped process invalidates whole-run CPU. No accounting for service
manager work in another process. Percent of one core is 100 × CPU ns divided
by actual elapsed ns including drain. Pool by summing numerators and
denominators separately.

## Storage and evidence

[Output](comparison_output.py) exclusively creates a private directory
and files. Existing parents must be canonical, with no symlink traversal,
destination collision or historical reuse. The fixed fixture has four
subdirectories of 16 × 16 KiB regular files, 1 MiB logical. Only this
fixture enters the worker walk. Launch requires 13,683,266,304 available
bytes. 17,179,869,184 is advisory. Stop at or below 11,931,423,488, including
worker readings. The parent checks independently on a 250 ms target,
at boundaries and before writes. No subtraction from measured free space.
No assumptions about concurrent writers between checks. Preserve safe
final evidence only above the 10,000,000,000 floor plus margin and write.

Cap logical evidence including the seal at 128 MiB. Withhold 4 MiB for
rounding and directories and 24 MiB for finalization, with at most 22 MiB
for summary. Physical metadata allocation depends on the filesystem.
At most 240 bundles of at most 2 MiB each, subject to the tighter aggregate
cap. No padding. Exhaustion stops collection.

* Schema `nsk.k4.comparison.v1`. `summary.json` contains provenance, phases,
  windows and 30 slots per started window, job tokens, decisions, triggers,
  calls, views, evidence ages, costs, publication sequence, worker waits,
  failure reasons and derived analysis. A/B keep reductions only. A slot
  without dispatch can be missed, intentionally unsampled or cancelled.
  Invalidated jobs can have a measured completion but cannot refresh evidence.
* C/D emit one `slot-REP-CONDITION-II.json` when the slot resolves. Each
  contains the stream, generation, schedule and only newly collected records
  keyed by tier. C includes W3a findings. D stores raw components once per
  call and references them by tier and scheduled time in summary views.
  No repeated serialization of cached inventories. Late slots may be written
  out of order. Unresolved slots on abort can lack files.
* Before each bundle, read blocks × 512 for previously emitted private slot
  files and the output directory once, then available bytes. Pair these
  endpoints in **write order** within a window. The fixture walk is from
  the corresponding observation, so retain its separate bracket. Missing or
  reversed walks make the residual unavailable. Earlier minus later free
  bytes less signed fixture and observer allocation growth gives the signed
  residual. Keep final writes unpaired. Report file sizes and allocations
  separately from interval growth. Sequential skew, delayed allocation,
  metadata, deleted files and unrelated activity limit attribution.
* `report.md` presents measured rows and paired CPU differences.
  `receipt.json` covers through the report and audit. SHA256SUMS covers
  all fixture, slot, summary, report and receipt files, excluding itself.
  A fallback `failure.json` and written prefixes can be sealed after
  failure. A seal alone never indicates success. No power-loss guarantee.
  The terminal result supplies whole-run costs through sealing, final
  logical bytes and the detached manifest digest. Retain it independently.
  Final printing and interpreter exit are outside the measurement.

[Analysis](comparison_stats.py) reports B−A and D−C within each repetition.
A partial pair is unavailable. Keep all raw rows and flags. Per-tier n counts
measured values, percentiles use nearest rank, medians average the middle
pair. Empty distributions carry a reason. Job counts refer to scheduled
slots, including deliberate omissions. Evidence age at receipt is from the
actual start. Cached ages, policy states, gaps and indicators use accepted
full or frequent views, so cached evidence can recur. Separate unit indicator
and inventory counts use actual completed reads, including late arrivals.
Identity, marker and I/O counts refer to listed rows at those endpoints.
A missing reading supplies no measured negative. Compare descriptive counts
alongside denominators, coverage and different policy semantics. Window
boundary loss includes the last write. Paired residual totals use only
supported intervals. Pooled condition distributions describe jobs and slots.
Only the four repetition pairs are experimental repeats. No improvement
threshold, statistical generalization, R10 remedy or simulator causality
claim follows.

## Offline verification from the repository root

Synthetic results only. 36 deterministic comparison tests and five bounded
synthetic IPC tests passed. The baseline virtual run spans 482 virtual
seconds including both warm-ups. It verified all 480 slots, 240 bundles,
12 periodic expensive calls per candidate condition, 108 omissions each,
116 paired intervals per persistence condition and four final unpaired
writes each. Model versus adapter fixtures matched decisions, triggers and
full post-publication views for timer expiry, markers, scope recovery,
worker order and adjacent or busy periodic deadlines. Additional tests
cover actual-start cooldown, stale generations, timeouts, corruption,
interruption, caps and shutdown. Sandbox worker startup failed. The five
IPC tests passed outside the sandbox with synthetic providers only.

```bash
set -eo pipefail
d=experiments/diagnostics/k4_timing
s=$d/supervisor
PYTHONPATH=. venv/bin/python -B "$s/test_comparison.py" Equivalence Failure Registered Safeguards
PYTHONPATH=. venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.supervisor.test_comparison.IPC -v
for t in candidate calibration host_observer review_plan writers; do
  PYTHONPATH=. venv/bin/python -B "$s/test_$t.py"
done
venv/bin/python -B "$d/test_verify.py"
```

All existing 239 tests passed (71 + 36 + 42 + 26 + 57 + 7), 280 total.
The ten lists in [W3b.1](W3b1.md#offline-verification-from-the-repository-root)
verified 887 entries. The host01 manifest digest was
`1ef330dc5f0447a367a5fd5983726babe9aa09003985853487ade6c32a6267b0`,
307 entries verified. The [sealed replay](W3b3.md#offline-verification)
reproduced 240 original findings and reductions with 240 derived UNKNOWN
maintenance results. All eight windows selected offsets 0, 5, 10 and 20,
32 starts and 208 omissions. The 116 D pairs retained 9,134,080 bytes of
decline, zero fixture growth, 9,043,968 observer allocation and a signed
90,112-byte remainder. No host comparison or new performance result.

## Proposed W3b.4b host procedure

**UNAPPROVED — DO NOT EXECUTE.** Requires independent Work review and
separate explicit authorization for one fresh ordinary-user comparison
at the reviewed main commit. No approval is implied by these instructions.
Review the worker limits, helper binding gap, timing interpretation, normal
workload and available visibility before deciding. Never change services,
permissions or workload. A collision, reboot, uncertain reference or
failure requires stopping and returning to Work without a retry.

1. Ali obtains both values together on this boot from an independently
   trusted Ubuntu host terminal outside the evaluated environment.
   Never self-certify from the observer's own view.

   ```bash
   cat /proc/sys/kernel/random/boot_id
   stat -Lc '%i' /proc/self/ns/pid
   ```

2. From the repository root in the separately approved execution terminal,
   confirm the exact reviewed main revision and clean tracked tree and index.
   Paste the independent values. The sole destination is
   `experiments/logs/w3b-comparison-host01/`. Preserve stdout, stderr and
   exit status outside the evidence tree.

   ```bash
   git status --short --branch
   git rev-parse HEAD
   read -r -p 'Independent boot UUID > ' boot
   read -r -p 'Independent PID namespace inode > ' ns
   venv/bin/python -B -m experiments.diagnostics.k4_timing.supervisor.comparison_host \
     --boot-id "$boot" --host-pid-ns "$ns"
   result=$?
   printf 'Exit %s\n' "$result"
   ```

3. Only for a newly created result with exit 0 and terminal status
   `complete`, use the detached digest from that terminal result. Reject
   any verification exception. Verification checks the exact file set,
   slot and job bindings, reductions, C interpretation and D publication
   replay. A/B raw values cannot be reconstructed.

   ```bash
   read -r -p 'Retained manifest SHA-256 > ' digest
   venv/bin/python -B - "$digest" <<'PY'
   import sys
   from experiments.diagnostics.k4_timing.supervisor.comparison_output import HOST, verify
   result = verify(HOST, sys.argv[1], "linux")
   print(result["paired_distributions"])
   PY
   ```

4. Retain all evidence including incomplete directories. Report every
   repetition, gap, uncertain interval and naturally observed indicator
   to Work. Work decides whether visibility, overhead, cadence and signal
   preservation suffice. Stop. No follow-on action is authorized.
