# W4c · Offline end-to-end K4 diagnostic evidence verification

Starting on main at `c2844a54a596265a15e7c199ddd91002704cd76b`, eight ahead of
local origin/main `8afc72891b6cbc0213f8d90b407bf42723873847`, zero behind.
Synthetic verification only. B2 stays frozen and B3 stays paused at 4/15.
Room 74 K0–K3 are complete. K4 attempts 1 and 2 still failed with 55 and
4 crossings above 200 ms. Acquisition 03 observed four across two episodes.
Timing 04 terminated before recording, with zero registered exposure and
no R10 verdict. Room 105 has not started. Causality remains unresolved.

## What qualifies

Use [Fixture](wrapper.py) with a disposable unittest case, once per operation.
The optional `streams` argument accepts `ordinary`, `crossing` or `placeholder`.
Omitting it keeps W4b behavior. The placeholder case inspects an ordinary
W4b lifecycle, including the name-only traces and marker, and fails W4c.
There is no CLI, arbitrary input directory, supplied plan or execution mode.

[W4c](w4c.py) returns its JSON-compatible snapshot in `Result.diagnostic`.
Inspect `checks` for each domain's status and reason, `failures` for the
ordered wrapper failures, and `observations` for the measurements. PASS
requires the named check to finish. FAIL reports a contradiction or failed
check, MISSING an absent input and UNKNOWN a blocked dependency or
indeterminate observation. A missing native wait fails the requirement
and its exit code remains null. Independent findings survive, including
a decoded crossing alongside a bad footer, bad boundary and missing wait.

Only `qualified` combines all requirements, including a complete W4b lifecycle,
verified custody, successful release and full R10 exposure. It concerns
the synthetic evidence. `observations.r10.available` concerns the registered
calculation on decoded inputs alone. A fully observed crossing is valid
evidence. The result grants no authority. The unchanged admission policy is
`nsk.k4.admission.offline.v1a`, authorization BLOCK, launch_eligible false,
execution NOT_STARTED. Storage in bytes remains 10,000,000,000 hard floor,
11,931,423,488 inclusive active stop, 13,683,266,304 launch minimum and
17,179,869,184 advisory target.

## Evidence chain

1. The existing synthetic reservation, spend, locks, admission, supervisor,
   inert handles, W1 observations and W4b checkpoint replay run together.
   Both full cases use W1's fixture roles, PIDs, births and objects. They
   replace the inert route fillers with the 26 routes parsed as data by
   W2's `static_inputs.routes` and add a third thread to the simulated pose
   bridge before identification. `review_plan.verification` supplies the
   contract. No W2 artifact becomes executable.
2. [Producers](w4c_fixture.py) write exclusively through the private lease.
   W1 observes the open receiver partial. Append its payload on that same
   descriptor, sync and isolate the finalized inode under receiver. Write
   six traces, four service files and two scratch files. The scratch pair
   binds RUN, the launch digest and terminal W1 checkpoint digest. The
   surrounding W4b final index binds all stream hashes to the operation.
   The recorder marker only exercises the W4b recorder gate.
3. Check current names, private modes, device, inode, link count, change time,
   exact directory membership, stream receipts and hashes. Check the index
   against the detached W4b digest and the original consumption. Reconstruct
   the process projection from every saved W1 generation. Check identity
   against the retained audit, including direct launch parent, role births,
   current synthetic object stamps and fingerprints. Reparse each recorded
   binding prefix with `writer_proc.bindings` while the synthetic objects
   still exist. Check final PID, Transport path, passive provider, symbols,
   history and file stamp. Changed local hashes cannot repair a conflicting
   observation or replace the independent receipt.
4. Recheck acquisition, role arrays, seed, robot, recorder gate and flush,
   native log, process projection, leader exits, remaining members and
   shutdown. The original `shutdown.audit` plus the exact synthetic log
   grammar require one start and terminal wait per direct child. Preserve
   W4b's diagnostic fallback, never accept it as shutdown proof. Recheck
   custody before leaving the session. Only complete the result after
   both releases. Inspection assumes trusted code, serialized access and
   the in-memory receipt. It cannot certify crash recovery, concurrent
   replacements between observations or subsequent changes after release.

## Streams and registered window

[Stream checks](w4c_streams.py) use `verify.read_writer` and
`Calibration.wall` directly, including the 1,000 ppm allowance. Require
the W2 producer names, W1 PIDs, RUN, event sequence, counts, zero loss,
bounded calibration and wall coverage, no steps or resets and strict stamp
order. Within a single epoch, exact grids and ordered equal stamp sequences
allow a linear E/B/P join without building the large nested index from
`verify.join`. A short fixture compares both joins. Check causality even
at clock-only keys, calibrated P before receive and the six taps at the
peak and crossings. Keep pre-window and tail counts separate. No cause
is assigned to tail observations.

Historical `after.py` imports a fixed live gate and old paths. The export,
service and boundary scripts also assume specific recorded cases, traffic
or witness journals. The adapter uses their passive CSV and 48-byte
little-endian `<5qii` layouts, W2 capacities, exact topic order, thread
membership, footer and boundary accounting. R has bounded batches and a
shared availability bracket per batch. D is a completed read. Its time
may precede R high. Check E ≤ R low ≤ D ≤ callback entry ≤ B ≤ P ≤ exit,
reader CPU and sampler counter order, sampler cadence and registered callback
coverage. Require distinct I/O, reader and sampler identities. Verify cutoff,
drain, join and final shared P then B calibration. Check ending clock E
before cutoff in monotonic ns, and ending clock receive strictly before
both lower cutoff bounds in epoch ns. The synthetic simulator stop advances
virtual time by 10 ms to include this sequence. Both calibrations and all
other final pairs must fit the supervisor's teardown observations.

The fixed producer sends K4-only callbacks on the shared bridge, no other
reads, zero pending at cutoff, one R per batch, an 11 ms sample schedule
and exact matching tails. Check the complete synthetic schedule to detect
interior losses even with updated counters. These choices constrain this
fixture only. Passive evidence alone cannot reconstruct an arbitrary
in-flight admission journal. The historical witness cases separately
exercise nonempty cutoff, shared flushes and interrupted export.

[Window checks](w4c_window.py) read the relevant decoded K4 command, clock,
pose and TF observations in strict receive order. Compare extracted topic
keys and integer log/header/publish triples, including nonzero commands.
Check robot_4/odom to robot_4/base_footprint. The scratch binary stores a
five-byte key followed by three signed 64-bit ns values. It models the
historical extraction columns without loading the sealed extractor.
Use the registered `first_nonzero_cmd`, `sim_window` and `window_from`.
The last clock at or before that command starts the inclusive 1,200 s.
Use native sec + nanosec/1e9 for sim and receive ns divided by 1e9 for wall.
Require both endpoints on the 10,000,000 ns clock grid. The first pose
is lo + (−lo mod 50,000,000), then every 50,000,000 ns through hi.
Pose, TF and all taps must agree by exact ns keys.

Use `tolerance_facts` on `experiments/nav/nav2_robot4.yaml` and the registered
`gate_tolerance`. The standing declaration is collision_monitor at 0.2 s.
`verify.r10` calls `run_health.rig_timeliness` with prehistory. At each
arrival use interpolated sim now minus the previous newest TF stamp.
Compare age in seconds strictly greater than the gate before display
conversion. A test compares equality and both adjacent doubles with
`report_rig_timeliness`. Require the preceding pose stamp, ordered clock
support and one measured arrival per registered pose. Retain partial
sample count, observed crossings and maximum when measurable. Absent
measurement has null crossings. A proven pre-bag abort or empty measured
series has zero samples. Only full exposure can establish zero crossings.

## Reproduced synthetic results

| Profile | Inclusive sim s | Clocks | Poses, TF, joins and R10 samples each | Receive exposure ns | Crossings | Peak ms |
|---|---|---:|---:|---|---:|---:|
| ordinary | 1.01 to 1201.01 | 120001 | 24000 | 10011055000000 to 11211005000000 | 0 | 52.000 |
| crossing | 1 to 1201 | 120001 | 24001 | 10011005000000 to 11211005000000 | 1 | 207.100 |

Both qualified. The delayed 7,000,000,000 ns transform arrived at
10,017,160,100,000 epoch ns with previous newest 6,950,000,000 ns.
The bracketing clocks gave 7.1571 sim s. Four delayed arrivals caught
up in order. Only one crossed. This is a timing construction only.

Each full tree has 43,980,697 logical bytes in 13 scientific streams,
largest 11,187,511. The measurement below observed about 10.7 and 10.5
wall seconds and a process high water mark of 179,960 KiB across both.
Stream writes and hash reads use 256 KiB buffers and a separate 16 MiB
per-stream fixture bound. The original 96 checkpoints and 1 MiB per
ordinary W4b member remain intact. Each clock writer has 136,660 events,
each pose writer 27,332 and each writer 1,368 calibration pairs. There
are 54,664 receiver events, 27,332 callbacks and 124,238 samples. W2
limits remain 262,144 clock, 65,536 pose, 4,096 calibration, 131,080
receiver, 256 batch, 2,000,000 callbacks and 1,000,000 samples. In-memory
trace lists, repeated hashing and synthetic traffic give no production
capacity or overhead guarantee.

The full results are decoded-record checks. Container and serialization
flags on those results remain false. A separate disposable MCAP test used
installed rosbags Writer and Reader and Jazzy CDR for Clock, PoseStamped,
TFMessage and Twist. It verified the original serialized payloads and
receive times, decoded with rclpy, then decoded and reserialized with
rosbags and compared ROS messages. Independently serialized padding bytes
can differ. No ROS node, launch, playback or install was involved.

## W4c verification from repository root

**621 passed, 0 failed, 0 errored, 0 skipped, 5 unavailable**. Count each
test once on the final runs. The 585 suite cases comprise 37 W4c, 61
wrapper, 56 evidence, 61 reservation, 79 admission including history,
57 W1, 26 W2, seven trace, 36 comparison, 71 candidate, 36 calibration,
42 observer and 16 restricted supervisor. The five known comparison IPC
cases remain unavailable in this sandbox. Three live graph tests were
outside scope. The final command below reuses the W4b stand-in harness
verbatim, with process iteration restricted to the synthetic helper.
All three adopted helpers were reaped with exit 17.

```bash
venv/bin/python -B -m unittest -v experiments.diagnostics.k4_timing.supervisor.test_w4c
venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.supervisor.test_wrapper
set -eo pipefail
d=experiments/diagnostics/k4_timing
s=$d/supervisor
PYTHONPATH=. venv/bin/python -B "$s/test_comparison.py" Equivalence Failure Registered Safeguards
for t in candidate calibration host_observer review_plan writers; do
  PYTHONPATH=. venv/bin/python -B "$s/test_$t.py"
done
venv/bin/python -B "$d/test_verify.py"
venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.supervisor.test_admission experiments.diagnostics.k4_timing.supervisor.test_admission_history
venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.supervisor.test_reservation experiments.diagnostics.k4_timing.supervisor.test_evidence
sed -n '217,252p' "$s/W4b.md" | bash -e
```

The additional 36 checks comprise 15 output comparisons and 21 negative
cases. Count one comparison per recorder/storage, receiver, bridge smoke,
bridge full and service invocation, plus five boundary and five export
modes. Both interrupted cases had the expected exit 1 and byte equality.
The unchanged boundary and export negative scripts rejected 10 and 11
cases respectively. Redirect their scratch trees to disposable temporary
directories and inject a synthetic free-space value for their setup guards.
The sealed receiver joined.csv must exist before its read-only comparison.

```bash
set -eo pipefail
d=experiments/diagnostics/k4_timing
b=$d/receiver/bridge
l=experiments/logs/b3test
r=$l/room74_k4_receiver_a6a00b0
g=$l/room74_k4_bridge_b8ce6ef
v=$l/room74_k4_service_d36f0be
q=$l/room74_k4_boundary_5778167/proof
e=$l/room74_k4_export_d92645b
venv/bin/python -B "$d/timing_04/fixtures/check.py" | cmp - "$l/room74_k4_offline_0936a4e/check.log"
test -f "$r/runs/joined.csv"
venv/bin/python -B "$d/receiver/check.py" "$r/runs" | cmp - "$r/check.log"
echo "recorder and receiver matched"
venv/bin/python -B - "$b" "$g" "$v" <<'PY'
import subprocess,sys,tempfile
from pathlib import Path
b,g,v=map(Path,sys.argv[1:])
with tempfile.TemporaryDirectory() as tmp:
    for tool,root,name,log,flags in [(b,g,"smoke","pilot",["--smoke"]),(b,g,"runs","verified",[]),(b/"service",v,".","audit",[])]:
        out=Path(tmp)/log
        data=subprocess.check_output([sys.executable,"-B",tool/"check.py",root/name,out,*flags])
        assert data==(root/(log+".log")).read_bytes(),log
        assert {f.name:f.read_bytes() for f in out.iterdir()}=={f.name:f.read_bytes() for f in (root/log).iterdir()},log
        print(log,"matched")
PY
for mode in during active flight passive; do
  venv/bin/python -B "$b/boundary/check.py" "$q/$mode" | cmp - "$q/$mode.json"
done
for mode in prefix early short full; do
  venv/bin/python -B "$b/export/audit.py" "$e/$mode" | cmp - "$e/$mode.json"
done
for pair in "$b/boundary/check.py $q" "$b/export/audit.py $e"; do
  read -r tool root <<< "$pair"
  set +e
  venv/bin/python -B "$tool" "$root/interrupt" | cmp - "$root/interrupt.json"
  codes=("${PIPESTATUS[@]}")
  set -e
  test "${codes[*]}" = "1 0"
  echo "$tool matched including interrupted rejection"
done
set -eo pipefail
b=experiments/diagnostics/k4_timing/receiver/bridge
l=experiments/logs/b3test
for pair in "$b/boundary/test_check.py $l/room74_k4_boundary_5778167/proof" "$b/export/test_audit.py $l/room74_k4_export_d92645b"; do
  read -r tool root <<< "$pair"
  venv/bin/python -B - "$tool" "$root" <<'PY'
from pathlib import Path
import runpy,sys,tempfile
from unittest.mock import patch
from types import SimpleNamespace
script=sys.argv.pop(1)
sys.path.insert(0,str(Path(script).parent))
new=tempfile.TemporaryDirectory
with patch("tempfile.TemporaryDirectory",lambda dir: new()), patch("shutil.disk_usage",return_value=SimpleNamespace(free=17179869184)):
    runpy.run_path(script,run_name="__main__")
PY
done
```

Synthetic result and resource measurement, followed by historical integrity.
Both registered manifest SHA-256 values matched. The calibration digest was
`1ef330dc5f0447a367a5fd5983726babe9aa09003985853487ade6c32a6267b0`.
The comparison digest was
`f441362818d4e31801e1dd559c3aa80839461ff081f6ed2a883981a80d04ce35`.
All 1,501 entries (887 + 307 + 307) and 16 windows verified read-only.
The admission history tests above verified that all four D assessments
remain UNKNOWN and ineligible.

```bash
s=experiments/diagnostics/k4_timing/supervisor
set -e
PYTHONPATH=.:$s venv/bin/python -B - <<'PY'
import resource, time
from unittest import TestCase
from experiments.diagnostics.k4_timing.supervisor.wrapper import Fixture
for profile in ("ordinary", "crossing"):
    t=TestCase()
    start=time.monotonic()
    try:
        f=Fixture(t)
        r=f.rehearse(streams=profile)
        d=r.diagnostic
        print(profile,r.complete,r.failures,d["qualified"],{k:v for k,v in d["checks"].items() if v!=["PASS"]})
        for key in ("window","r10","cutoff"):
            print(d["observations"].get(key))
        print(sum(d["stream_bytes"].values()),max(d["stream_bytes"].values()),resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,time.monotonic()-start)
    finally:
        t.doCleanups()
PY
set -eo pipefail
l=experiments/logs/b3test
a=$l/b3test_room74_k4_timing_03_evidence
b=$l/b3test_room74_k4_timing_04_evidence
p=$l/room74_k4_preflight_2f6b908
o=$l/room74_k4_offline_0936a4e
i=$l/room74_k4_integration_0686823
sha256sum --strict -c "$a/SHA256SUMS" "$a/inputs.sha256" "$b/SHA256SUMS" \
    "$p/SHA256SUMS" "$p/inputs.sha256" "$o/SHA256SUMS" "$i/SHA256SUMS" "$i/inputs.sha256" \
    "$l/room74_k4_boundary_5778167/SHA256SUMS" "$l/room74_k4_export_d92645b/SHA256SUMS" | awk '/: OK$/{n++;next}{print}END{print n,"verified";exit(n!=887)}'
sha256sum experiments/logs/w3b-{calibration,comparison}-host01/SHA256SUMS
venv/bin/python -B - <<'PY'
from experiments.diagnostics.k4_timing.supervisor import candidate_replay as r, comparison_output as c
from experiments.diagnostics.k4_timing.supervisor.test_admission_history import DIGEST
print(len(r.sealed(r.ROOT, r.DIGEST, 307)[0]), 'calibration')
print(len(r.sealed(c.HOST, DIGEST, 307)[0]), 'comparison')
windows=c.verify(c.HOST,DIGEST,'linux')['windows']
assert len(windows)==16 and sum(w['condition']=='D' for w in windows)==4
print(len(windows), 'verified windows, four D')
PY
```

## W4c.1 · Scientific evidence consistency

On parent `bc35cfb9aa2a727dca412fdbe8e4ee9e77afe10a`, three fresh
crossing rehearsals each completed W4b, passed every check and qualified
with one crossing. Each mutation occurred before hashing and indexing.
The [regressions](test_w4c.py) exercise the same producers under W4b.

| Mutation | W4c.1 failing check |
|---|---|
| At 7 sim s, both pose triples use receive − 10 ms, 6 ms before E and 8 ms before P | `pose_publication` |
| Shared final P spans cutoff + 3 to + 5 ms, while B begins at + 4 ms | `cutoff` |
| Sample index 1000 ends in signed int32 −999 | `samples` |

### Publication time

The [fixture](w4c_fixture.py) sets publication to receive − 1,000 ns.
Interpret this as the synthetic epoch time when the message becomes
available for delivery. E records Gazebo emission, B records bridge
receipt and [P precedes the ROS publish call](../bridge.patch). Relative
to E, B is at +1 ms and P at +2 ms. Clock and pose arrive at +3 and
+4 ms respectively. Pose callback exit is at +2.5 ms, so the synthetic
publication can follow callback exit. The verifier imposes no callback
exit deadline or fixed transport delay on this field.

Keep the integer receive, sim stamp and publication triples alongside
the registered inputs. Match the extracted bytes exactly, including the
NUL-padded pose key. Idle commands remain decoded only. Check each topic
separately after decoding so chronology failures preserve measurable R10.
Require positive publication no later than recorder receive, including
for commands. For every pose and clock key, including clock-only keys,
require publication strictly beyond the upper epoch bound from
`Calibration.wall` for each corresponding monotonic E, B and P event.
An unavailable bound, overlap or equality at that upper bound cannot
prove the ordering. Equality with receive is allowed.

The [TF broadcaster](../../../../ros2_ws/src/nsk_swarm/nsk_swarm/truth_odom_tf.py)
consumes the bridged pose and preserves its sim stamp. Require matching
TF publication after both the pose P upper bound and the synthetic pose
publication. The recorder can receive pose independently of the broadcaster.
There is no direct TF or command tap. The registered R10 interpolation,
previous-newest rule and strict 0.2 s gate are unchanged.

### Shared final calibration and sampler

[Writer destruction](../probe.cc) takes a final monotonic / realtime /
monotonic bracket before serializing each trace. In the shared pose bridge,
reverse array destruction exports P (slot 2) before B (slot 1). Require
join ≤ P start ≤ P end ≤ B start ≤ B end in monotonic ns. Retain both
brackets in the cutoff report. Existing calibration validity, drain,
cutoff proof and virtual teardown checks still apply. Independent processes
have no new relative export order.

[Service sampling](../receiver/bridge/service/service.cc) copies the task
stat state character after the final closing parenthesis and space into
the last signed int32 of each 48-byte record. Compare that integer directly
to the represented Linux 6.8 `include/linux/sched.h` state alphabet
`RSDTtXZPI` without masking or character conversion. The fixture emits
`S`. A valid code establishes field encoding only. Thread identity,
counters, cadence, coverage and shutdown evidence remain separate checks.

### W4c.1 verification

All three mutations now fail scientific qualification in the indicated
domain. A fourth case sets a clock-only publication 1 ns after receive
and fails `clock_publication`. Each retains a complete wrapper, passing
integrity, 24,001 six-tap joins and R10 samples, and one 207.1 ms crossing
with its tap evidence. Invalid sampler state leaves the dependent sequence
check UNKNOWN. The unchanged W4b placeholders still fail qualification.

| Fresh qualified fixture | Registered clocks | Pose joins | R10 samples | Crossings | Maximum age |
|---|---:|---:|---:|---:|---:|
| Ordinary | 120001 | 24000 | 24000 | 0 | 52.0 ms |
| Crossing | 120001 | 24001 | 24001 | 1 | 207.1 ms |

Reran the repository-root checks above. **631 passed, 0 failed, 0 errored,
0 skipped, 5 unavailable**. The 47 W4c cases include all 37 originals,
the disposable MCAP/CDR round trip among them, plus 10 new regressions.
The other 548 suite cases and 36 offline fixture checks passed. The same
five comparison IPC cases remain sandbox-limited. Both manifest digests
above matched, all 1,501 historical entries and 16 comparison windows
verified read-only, and all four D assessments remain UNKNOWN and ineligible.
The 16 MiB stream, 96 checkpoint and 1 MiB ordinary member limits remain
fixture bounds. This work makes no production capacity decision.

## Stop for independent ChatGPT Work review

Review the synthetic evidence chain, limits and failure semantics at the
local W4c.1 commit. No W5 or W6 implementation, live observation, preflight,
acquisition, retry or push follows. Before any future production decision
Work must resolve at least the following prerequisites.

* Validate an authenticated production binding, one-use permission, host
  scope, competing writers, maintenance, installed runtime, storage and
  independent release and receipt custody. Determine real overhead, buffer
  limits, crash and signal handling and safe evidence recovery.
* Validate final loader and native wait evidence with actual process and
  thread inventories, all-topic service traffic, cutoff occupancy, shutdown
  tails, calibration and export order. Agree how incomplete cases and
  durable evidence will be retained and independently verified.
* W5 must establish real recorder `publish_time` provenance, clock domain,
  precision, fallback behavior and relation to the taps. Confirm the
  deployed kernel's task-state contract and production compatibility.
* Establish recorder-produced MCAP, rosbag2 read order, multi-transform
  TF filtering, full extraction and bag-health equivalence on representative
  data. The four-message round trip cannot certify the production recorder,
  middleware or a full registered bag. Any live work requires separate approval.
