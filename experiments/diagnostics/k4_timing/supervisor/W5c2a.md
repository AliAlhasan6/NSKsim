# W5c.2a · Passive bridge qualification pilot

**Offline implementation only. Stop for independent ChatGPT Work review.**
No real observer build, bridge, retained publisher, ROS graph, host survey,
calibration, production preflight, locks, reservation or acquisition ran here.
The pilot cannot allocate an attempt. B2 stays frozen, B3 stays paused at
4/15 and room 105 remains unstarted. Both K4 failures stand (55 and 4 R10
crossings). Acquisition 03's four crossings and 97.54052874853523% minimum
R-to-D fraction leave physical causality unresolved. Timing 04 had zero
registered exposure. There is no R10 verdict from Timing 04 or this pilot.
`authorization=BLOCK`, `launch_eligible=False`, `execution=NOT_STARTED`.

The input checkpoint was main at
`578962ce1df8359bc05f5b6d87ab66a8fb75028b`, parent
`152fe743279388399993563151b502c1320dfa9f`, 16 ahead and 0 behind local
origin/main `8afc72891b6cbc0213f8d90b407bf42723873847`. Clean tracked
tree and index, four original untracked entries. All implementation is new
in [binding_witness](../receiver/bridge/binding_witness/). The existing toy,
supervisor, private build, publisher, specifications and evidence are unchanged.

## Static contract

[bridge_contract.py](../receiver/bridge/binding_witness/bridge_contract.py)
reconstructs the W2 review, including the independent build/link seals,
wrapped archive, sampler flags, launch AST and ordered 26 arguments. The
parent review digest was
`462dc6b1c9789ea773020d8813a43ece7af8b00881f6f0bd19f3274e9c678fe4`.
The digest changes with revision. The pinned 68-input manifest remains
`71e6c70ea81e48be8f7b9b8842962b0d257cb2d46113446835e72a9c648373c9`.
Review only, no attempt. The pilot has a separate operation and manifest.

Q denotes `experiments/logs/b3test/room74_k4_boundary_5778167/proof/build`.
E denotes `experiments/logs/b3test/room74_k4_export_d92645b`.

| Object | SHA-256 | GNU build ID |
|---|---|---|
| Q/passive/lib/ros_gz_bridge/parameter_bridge | `c4fa88352cd6f1c66319d46d3a3105c56adca4f9b9dc700a1c8f39903fd64014` | `2b3e38b85b08b00f4ccd9eda903a3bf3b53099cb` |
| Q/libros_gz_bridge.so | `4a0574423a3ea2c083b73834bfec010da05df9ee08689657108c29f93bd0df2b` | `237feb43bcede7c0f942166f03b51f03abf655b4` |
| /opt/ros/jazzy/opt/gz_transport_vendor/lib/libgz-transport13.so.13.6.0 | `f3ad8fafac64f691799af2d5faa97fe18be54166b8a83645ae0a993eded21112` | `2ac63943f659be6b650cee13fdf61d1f85101cbe` |
| E/publish | `985b535c1d20bd8a6bd0f42d09c786dfda1d46d65b41639f3c1f02c365b26b78` | `3dfa3a8daf0fde29b8f9c7054aa1e75cec4d935e` |

The accepted inventory's readelf checks and W2's separate ELF reader agree.
Transport has 20 distinct direct ZeroMQ imports, all unique JUMP_SLOTs,
none in RELRO, no explicit NOW or direct dynamic lookup relocation.
The executable exports all 20 among 70 ZeroMQ definitions. Require the
canonical Transport file and direct sibling `libgz-transport13.so.13`
link to its basename. Check current search selection, ancestry and
device/inode/size/ctime. Also retain and check the timing probe, gz-msgs
and system libzmq identities. Freeze the observer separately at preparation.

## Six pairs

[bridge_pairs.py](../receiver/bridge/binding_witness/bridge_pairs.py) runs
1A 1B, 2B 2A, 3A 3B, 4B 4A, 5A 5B, 6B 6A. One direct passive bridge
and one direct publisher. Bridge search order is Q, timing overlay, W2
base. Publisher uses the base. Both arms have identical size-sealed
descriptor 3, snapshots, receiver R/D, callback spans, B/P, boundary
and 10 ms sampler. Only B adds the operation's LD_AUDIT to the bridge.
No LD_DEBUG, LD_BIND_NOW, preload, inherited launcher, intervention or
test hold. A has no runtime binding proof.

[bridge_runtime.py](../receiver/bridge/binding_witness/bridge_runtime.py)
sets a new private working directory per arm. Operation-derived partitions,
output paths, domain IDs and UDP discovery port pairs vary. GZ_IP is
127.0.0.1, ROS automatic discovery OFF, Fast DDS, no command sources.
Precheck local ports. Use a dedicated isolated host without other deployments.
Port availability can race. These application settings do not enforce a
kernel network namespace. The source checks connections before and after
traffic. A single publisher, exact wire order and complete joins are
required. A transient reconnect without a visible effect cannot be excluded.

Startup is fork-start to the parent's first sight of the expected exec
path (polling at roughly 10 ms). Readiness includes seeing the full ordered
26 GZ-to-ROS and 10 reverse route messages and capturing the live identity.
These are upper observations, not the exact entry or subscription times.
Both arms require independent readiness and a validated journal copy.
No binding quorum gates traffic. The publisher waits up to 10 s for all
connections, settles 500 ms, then drains 500 ms before exiting.

[Publisher source](../receiver/bridge/export/publish.cc) SHA-256
`b4f28e87bb408bebb85b9f1e4a953b99e4cb79757fa37abd176b52c302d5cbe3`.
Use the sealed executable with `ARM/emissions.csv 120 10500`. Independent
expansion of 120 five-tick blocks gives 600 synthetic 10 ms ticks paced at
10,500 µs. Each robot sends joint states first (600 × 5), odometry on
even ticks (300 × 5), then TF for robots 0–3 on those ticks (300 × 4,
stamps offset by robot index in ns), scan every twentieth tick (30 × 5).
Every fifth tick ends with five poses in order (120 × 5), K4 last.
Total 6,450. Keep two wheel joints, identity orientations, 360 scan rays,
five idle command routes and the original payload construction. No
serializer replacement. Only K4 has publisher E/return timestamps.
No downstream subscriber, delivery claim, simulator, bag or robot.

## Binding evidence

[bridge_observer.c](../receiver/bridge/binding_witness/bridge_observer.c)
uses five glibc audit callbacks, compiled with -fno-plt. Return the original
st_value. No redirection, per-call hooks, memory inspection or attachment.
The real build embeds Q's path, both object stamps and six B tokens derived
from a random 128-bit operation. Check audit ABI, exact /proc/self/exe,
UID, parent, PID, header, token and memfd seals. The synthetic variant has
different magic and an exclusive /toy executable and /caller.so path.
The W5c.1 observer remains toy-only.

Request BINDFROM only on the approved Transport names. Check every
regular loaded object for aliases of either relevant inode. Reject other
Transport-like names, unreadable identities and extra namespaces. Unrelated
objects including the vDSO remain potential BINDTO targets with cookie
zero. Any such provider fails. Only executable and caller get role cookies
1 and 2. Require their opens, preinit, both closes, one activation and one
generation. Unexpected reload or binding outside their joint lifetime fails.

The 144-byte little-endian header holds magic, token, parent and child
PIDs, capacity, generation, reservations, loss, fault, active writers, ABI,
20 activity counters and unknown count. A 256-byte record holds publication
sequence, kind, PID/TID, cookies, definition index, flags, monotonic ns,
file stamp and padded name. Six lifecycle records plus 20 slots times
64 possible racing tasks need 1,286 entries under one race per slot.
Round to 2,048 for repeated observations and failure evidence. This is
a budget, not a loader guarantee. Saturating atomic reservation, release
publication and separate per-name counts before reservation detect overflow,
holes, active writers and missing records. The observer never recycles slots.
The counters cannot detect a loader callback that never reached the observer.

[bridge_journal.py](../receiver/bridge/binding_witness/bridge_journal.py)
checks each binding against the actual executable's dynamic symbol index,
caller, provider, lifetime and flags before coverage reduction. Repeated
matching resolutions are counted. A contradictory duplicate fails.
Check per-thread time without ordering racing threads by reservation time.
Require unchanged committed prefixes before traffic, after publisher exit
and after native reap and write sealing. An inconsistent live copy fails
closed. Require all four of zmq_ctx_new, zmq_poll, zmq_socket and zmq_msg_recv
by the post-workload drain checkpoint and again at termination.
The other 16 are conditional. Record absent names as
unresolved. No artificial calls. A missing mandatory, unknown symbol,
unreconciled activity, terminal gap or contradictory wait invalidates proof.
The first zmq_msg_recv binding must precede or coincide with first D.
B quorum is the latest first observation among the four. Report latency,
relation to publisher release and first K4 E, and later markers after quorum.

## Measurement and custody

[bridge_review.py](../receiver/bridge/binding_witness/bridge_review.py)
reconstructs specs from reviewed inputs and externally supplied revision,
operation and build digest. Verify native wait4 status, decoded exit,
process CPU, PID, parent, birth ticks, exact argv/environment, affinity,
policy, thread lists, maps and signals independently of application logs.
Maps cover only owned fixture children, at readiness, during publisher
lifetime and before SIGINT. Reject duplicate, deleted or substituted relevant
mappings. Match exact file membership, lengths, independent hashes and
canonical reports to the separately held final receipt SHA-256. Preserve
distinct supervision, identity, verification, resource, binding, communication,
callback delivery, instrumentation, timing and teardown findings. A failed
arm stops the series. Incomplete evidence can prevent reconstruction entirely.

[bridge_measure.py](../receiver/bridge/binding_witness/bridge_measure.py)
uses W4c boundary, receiver and binary readers and the existing calibrated
trace reader. Check 6,450 ordered callbacks, 6,330 other receives, all
120 K4 keys through E, R, D, entry, B, P and exit, zero loss, batch brackets,
TIDs, sampler state, counters, coverage and cadence. R may overlap D.
Bounds are max(0, D − R high) and D − R low. Require completed callbacks
before publisher reap, cutoff after SIGINT, at most the sampler pending,
drain, sampler join, ordered final P and B calibration brackets and inotify
export order through final receiver rename. Notifications give observation
times. Process CPU sums wait4 user and system. Reader and sampler thread
totals provide a lower bound. Compare their summed whole microseconds with
the two separately truncated wait fields, allowing one µs carry. This assumes
comparable Linux accounting. No toy loop allowance or overlap bound applies.

Keep per-arm values and linearly interpolated p50/p95/p99/max, first K4
and subsequent 119 separately, callback wall and thread CPU, B/P, cadence,
gaps, runnable wait, scheduled CPU, slices, process wall/CPU, shutdown and
bytes. Later observations may still include lazy resolution. Compare whole
arms within pair by B − A and 100 × (B − A) / A. A zero denominator gives
null. Percentiles of the six paired changes are descriptive. No independence
assumption across messages, equivalence margin, rare-tail inference or
production suitability verdict. No command-anchored registered window.

## Bounds and residual risks

* Per child set hard and soft limits of 4 GiB AS, 60 CPU seconds, 8 MiB
  per file, zero core, 512 descriptors and 1,024 UID tasks. Refuse inadequate
  hard limits. NPROC is UID-wide. Two direct roles, no expected descendants.
  Sample combined tasks up to 64 and inspect thread children at captures.
  No cgroup guarantee. Affinity is inherited and compared, nice 0, SCHED_OTHER.
* 15 s ready, 20 s publisher, 15 s SIGINT shutdown, 60 s arm. On failure
  stop publisher first, TERM surviving children, allow 2 s each, then KILL
  and wait4. Parent-death KILL is requested. Polls, filesystem operations,
  scheduling and blocking reap can overrun. No hard realtime guarantee.
* 128 MiB per arm, 2 GiB total, monitored during operation and checked
  against final inventory. These are sampled limits, without a filesystem
  quota. Three 524,432-byte snapshots, 309,600 bytes of callbacks, roughly
  32 KiB of samples plus CSV, maps, logs and metadata suggest a few MiB per
  arm and tens of MiB overall. First real sizes and AS fit remain untested.
* Compare raw available bytes. Floor 10,000,000,000, active stop at or below
  11,931,423,488, launch minimum 13,683,266,304, preferred 17,179,869,184.
  No quiet-period or competing-writer threshold. Never delay cleanup on low space.
* Trust a stationary private checkout and filesystem, reviewed compiler,
  loader, kernel, clocks and supervising parent. No defense against malicious
  same-UID replacement, in-process forgery, undetected unaudited exec or
  changes between polls. Retain external receipts independently. No crash
  durability guarantee. No production Bash prefix or W1 integration tested.

## Offline verification on the input checkpoint

434 unique tests passed, zero failures, errors or skips. 24 new, 45 W5c.1,
74 W1, 26 W2, 10 W5a, 12 W5b, 56 evidence, 61 wrapper, 47 W4c including
disposable Jazzy MCAP/CDR, 77 admission and 2 historical admission. The
new suite uses separate synthetic builds, actual toy waits and a generated
12-arm evidence tree. It detects wrong executable, alias, caller, provider,
late contradictory duplicate, activation omission, re-exec, SIGKILL, overflow,
loss, torn snapshots, missing terminal or mandatory events, unexpected names,
receipt and wait contradictions, bad timing, joins, footers, maps, storage,
limits, cancellation, timeout and reuse. It accepts unused optionals,
concurrent resolution and verified late bindings. Default CLI exited 2.
No live graph, sandbox IPC or performance batch ran.

[W5c.1 and correction](W5c1.md) provide the exact baseline, integrity and
retained-batch commands. Verified 887 historical entries plus both groups
of 307. Registered SHA256SUMS digests were
`1ef330dc5f0447a367a5fd5983726babe9aa09003985853487ade6c32a6267b0`
and `f441362818d4e31801e1dd559c3aa80839461ff081f6ed2a883981a80d04ce35`.
All 16 windows verified. All four D technical and operation assessments
remain UNKNOWN and ineligible. Both /tmp/w5c1-6zk36i_w and /tmp/w5c1-rw6n1nou
reproduced 58 results and the exact summary each against the original
receipts. All checks used bytecode-disabled Python.

## W5c.2a.1 · Offline evidence correction

The input checkpoint was main at
`c1cef98d3cf750f6525179c3f9f9ac30c4e789be`, 17 ahead and zero behind
the same local origin/main, with the original four untracked entries.
The following observations came from disposable synthetic inputs on
that unchanged revision. No real pilot observer, bridge or publisher ran.

### Reproduction and outcome

I generated all 12 arms in order with the [test fixture](../receiver/bridge/binding_witness/test_bridge.py).
After changing four arms I rebuilt their sequence numbers and activity
counts where needed, assessed every arm, inventoried the files and
computed a fresh canonical receipt SHA-256
`02ee629612e31d873e91f9bc00fb1da4051b0253b7b19fd58e2774f30504eb0b`.
All four finding maps were empty. The parent returned `complete=True`.
The permanent test repeats the mutations and reconstruction with the
new capture fields. The corrected pre-commit tree produced receipt
`88332dfdbb3a978f8e20c35e8d446990d049ba99f54061a06791965d4daf26b0`.
Verification rejected it with `continued after failure`. The other eight
arms remained clean. These digests identify disposable reconstructions,
with no external custody claim. Revision and source changes affect them.

| Case | Parent observation in ns | Corrected finding |
|---|---|---|
| F1, 1B | Copied before over drain at 48,999,999,990. All four bindings first appeared in final at 41,000,001,004 through 41,000,001,007. | Missing drain quorum and retrospective final record |
| F2, 2B | Removed zmq_socket from drain. First resolution at 69,000,000,007 followed SIGINT by 7 and preceded first close by 1. | Missing zmq_socket at drain |
| F3, 3B | For first K4 entry a, changed preceding non-K4 exit to a − 1. D was a − 6 on the same TID. | D overlaps the previous callback by 5 |
| F4, 4B | Added 100,000,000 to first K4 CPU exit and both subsequent CPU endpoints throughout. Reported 100,000,005 CPU in 20 wall, within the 900,000,000 process budget. | Reader CPU exceeds its wall bracket |

For F5 I supplied the correct initial B header with an empty body.
Synthetic readiness, process inspection and storage passed. The parent
reached both mocked dispatches in order, bridge then publish. I stopped
at the second dispatch. The correction reaches only the bridge, keeps
the raw copy and records the error and wait.

### Checkpoints and publisher release

The parent now brackets each live copy with monotonic readings in
`native.json`. The new `before_begin` and `drain_begin` fields are required.
Readiness precedes the first bracket. Publisher reap and the final live
identity capture precede the second. SIGINT follows it. Native reap
bounds the last possible event, even though sealing and copying follow.
Each committed prefix must remain byte-identical. The observer increments
activity, reserves a slot, timestamps it and publishes sequence last.
An event absent from a coherent copy cannot have been timestamped before
that copy began. Equality and publication during the copy remain possible.
We impose no timestamp order between independent binding threads.
A live copy can race a writer and fail closed. The bracket cannot locate
publication within that interval or recover a missed loader callback.

The same decoder runs before publisher release and during reconstruction.
A must equal the untouched initial channel. B needs the right operation,
PID, generation, ABI, activation, both object identities and preinit by
readiness. Every available binding, counter, sequence and unused byte
must reconcile with no fault, active writer or early close. Invalid or
interrupted validation blocks traffic. A clean B prefix with zero
bindings permits natural lazy resolution. The four names must be present
at drain and at termination. A late optional or matching repeat is valid.
A conflicting provider still fails independently of drain coverage.

A drain finding is retained while orderly SIGINT, export and wait proceed.
Failure handling keeps separate errors, attempts reverse-order cleanup,
rechecks direct-child status on cleanup failure and retries termination
and wait without another grace period. If status or KILL cannot be
confirmed, the fallback wait is nonblocking. A failed seal triggers a
best-effort raw copy. Failed cleanup, missing waits or storage errors
invalidate the arm. Kernel waits and filesystem calls have no hard
real-time bound. Durable retention still depends on writable storage.

### Reader chronology and CPU uncertainty

[Receiver](../receiver/bridge/receiver.cc) timestamps D on successful
receive before frame processing. The [private patch](../receiver/bridge/boundary/private.patch)
keeps the [service span](../receiver/bridge/service/service.cc) around
the synchronous callback and B/P taps. On the verified single reader
we require preceding exit ≤ D ≤ entry across the full wire sequence.
The separate I/O thread can still finish its R bracket after D.

Service reads CLOCK_MONOTONIC, CLOCK_THREAD_CPUTIME_ID, then the CPU
clock again and finally monotonic. For any callbacks i ≤ j, CPU from
entry i to exit j fits inside the outer wall interval from entry i to
exit j, subject to clock uncertainty. The gap between wall exit and
the next wall entry excludes both adjacent CPU reads. Using that gap
alone would exclude valid CPU time. A running maximum of
`1000 × wall_in − 999 × cpu_in` checks all such intervals in one pass,
including excursions accumulated over many short callbacks.

The explicit screening model assumes high-resolution Linux clocks and
reserves one nominal ns per reading, two endpoints on each clock.
The Linux 6.8 headers define HIGH_RES_NSEC as 1 in
`include/linux/hrtimer_defs.h` and MAXFREQ as 500,000 ns/s in
`include/linux/timex.h`. We assume up to 500 ppm rate error per clock,
using the latter frequency scale as a conservative allowance on both.
The worst modeled rate ratio 1.0005 / 0.9995 rounds up to 1000 / 999.
The inclusive integer test is
`999 × (CPU_ns − 2) ≤ 1000 × (wall_ns + 2)`.
A 20 ns bracket accepts 24 ns and rejects 25. A 1,020 ns two-callback
bracket accepts 1,025 and rejects 1,026. These are model boundaries.
Nominal resolution and frequency discipline do not bound every scheduler
accounting error, migration effect or clock adjustment. Larger differences
require review. No live clock calibration ran. The wait4 microsecond
conversion, sampler and process budget checks remain separate. Combined
process CPU can exceed elapsed time.

### Verification from the repository root

```bash
set -eo pipefail
export PYTHONDONTWRITEBYTECODE=1
K=experiments/diagnostics/k4_timing
S=$K/supervisor
W=$K/receiver/bridge/binding_witness
venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.receiver.bridge.binding_witness.test_bridge
timeout 90 venv/bin/python -B "$W/test_witness.py"
PYTHONPATH=. venv/bin/python -B "$S/test_writers.py"
PYTHONPATH=. venv/bin/python -B "$S/test_review_plan.py"
for t in w5a w5b evidence wrapper w4c admission admission_history; do
  echo "$t"
  PYTHONPATH=.:/opt/ros/jazzy/lib/python3.12/site-packages LD_LIBRARY_PATH=/opt/ros/jazzy/lib:/opt/ros/jazzy/lib/x86_64-linux-gnu venv/bin/python -B -m unittest "$S/test_$t.py"
done
```

The [W5c.1 verification block](W5c1.md#reproduce-from-the-repository-root)
gives the exact read-only commands starting with `l=experiments/logs/b3test`
through the window count and the revision-specific W2 reconstruction.
The 68-input manifest stays pinned, review-only, with no attempt.
The two W5c.1 temporary directories named above were absent on this
checkout. Neither batch was regenerated.

458 unique passes across the 434-test baseline and 24 additions.
The bridge suite now has 48 cases. All other suite counts are unchanged.
Zero failures, errors or skips. The five unavailable comparison IPC cases
and live ROS graph tests remain excluded. All 887 + 307 + 307 entries
verified, both manifest digests matched the registered values above,
all 16 windows verified and all four historical D assessments remained
UNKNOWN for technical and operation binding, with launch eligibility false.

**Stop for independent ChatGPT Work review.** Technical qualification
of synthetic evidence grants no execution authority. No W5c.2b preparation
or execution occurred. B2 remains frozen, B3 paused at 4/15 and both
K4 failures stand. `authorization=BLOCK`, `launch_eligible=False`,
`execution=NOT_STARTED`.

## Proposed W5c.2b procedure for independent review only

**Do not run under W5c.2a.** Work must review the exact commit, isolation,
local permissions and measurement assumptions and separately authorize the
pilot. Use the existing unprivileged Ubuntu account and project venv from
the repository root. Require the original local SSD on the root filesystem,
readable sysfs block information, clean tracked main, pinned artifacts,
GNU tools, loopback transport/discovery sockets, Fast DDS shared memory,
owned-child procfs metadata, memfd seals, inotify and wait4. No sudo.
The current sandbox has denied local packet sends in W5b. This pilot's
socket compatibility is unknown. Do not bypass sandbox restrictions.

Expected output is `experiments/logs/b3test/w5c2_private_001` with sibling
`w5c2_private_001.build`. Both must initially be absent. Allow approximately
2–4 minutes plus review, up to 12 minutes of arm budgets plus checks and
cleanup. Use one shell. Supply REV from the independently reviewed handoff.
The first two commands after setup are offline controls. Preparation builds
only the dedicated observer and produces an operation ID and build digest.

```bash
set -eo pipefail
M=experiments.diagnostics.k4_timing.receiver.bridge.binding_witness
W=experiments/diagnostics/k4_timing/receiver/bridge/binding_witness
X=experiments/logs/b3test/w5c2_private_001
pilot_python() { env -i PATH=/usr/bin:/bin LC_ALL=C OPENBLAS_NUM_THREADS=1 venv/bin/python -B "$@"; }
read -r -p 'Reviewed full main commit: ' REV
pilot_python "$W/test_witness.py"
pilot_python -m unittest "$M.test_bridge"
pilot_python -m "$M.bridge_pairs" prepare --revision "$REV"
sha256sum "$X.build/manifest.json" "$X.build/bridge_audit.so"
```

Independently inspect the generated header, manifest, executable stamps
and observer ELF. Preserve the operation, hashes and terminal output outside
both trees. The explicit release string is an operator interlock. It does
not authenticate a human approval. Only after Work release use the following.

```bash
read -r -p 'Approved operation ID: ' OP
read -r -p 'Independently retained manifest SHA-256: ' BUILD_SHA
pilot_python -m "$M.bridge_pairs" run --revision "$REV" --operation "$OP" \
  --build-sha256 "$BUILD_SHA" --authorize "WORK-APPROVED-W5C2B-$OP"
```

Keep each printed cumulative inventory digest and final receipt digest.
To stop, send one Ctrl-C to the parent and allow cleanup, waits and receipt
writing. On any failure preserve the entire tree including partial files.
No restart, deletion or reuse. A missing external anchor or interrupted
receipt leaves the result incomplete. Independent read-only verification
uses the same reviewed checkout and original identities. Compare separately
held values, never derive the expected receipt from the directory under test.

```bash
read -r -p 'Independently retained final receipt SHA-256: ' RECEIPT
pilot_python -m "$M.bridge_pairs" verify --revision "$REV" --operation "$OP" \
  --build-sha256 "$BUILD_SHA" --receipt-sha256 "$RECEIPT"
```

Return the raw inventory and reconstructed results to Work for review.
No automatic bridge retry, W6, corpus action or push follows.
