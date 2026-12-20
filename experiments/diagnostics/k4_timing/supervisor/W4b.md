# W4b · Offline K4 wrapper integration and teardown

Verified from main at `bb0efaae75b4aca78b7751569ae76c7b0b89f2df`.
Synthetic only. Stop for independent ChatGPT Work review. B2 remains frozen.
B3 remains paused at 4/15. Room 74 K0–K3 are complete. Both K4 failures
stand, with 55 and 4 R10 crossings above 200 ms. Room 105 has not started.
Timing 04 has zero registered exposure. R10 causality remains unresolved.

## Fixture and custody

[Fixture](wrapper.py) extends the reservation test Scenario. A unittest case
owns its private temporary tree. `rehearse()` takes only named fixture faults.
There is no CLI, caller-selected directory, executable adapter or host reader.
The fixed synthetic binding extends the virtual interval to 3,600 seconds to
contain the simulated stop wait. Admission uses fictional inputs and a
68-entry review stand-in. The independent grant must match the fixture's
operation, binding, purpose and current spend status. Every assessment still
uses `nsk.k4.admission.offline.v1a`. The real W2 contract remains review-only
with 68 inputs. Neither its bytes nor a technical PASS can start this fixture.
All results retain authorization BLOCK, launch_eligible false and execution
NOT_STARTED. Phases describe simulated progress only.

1. [Reservation](reservation.py) performs entry assessment, anchors the
   parents, acquires batch then runner and rechecks under both locks.
   The external marker consumes the operation before preparing the three
   empty roots. Bag and report stay absent. W4b refreshes admission under
   both locks before the evidence transition. The private `_recheck` leaves
   release to the wrapper on failure. Public revalidation keeps its prior
   failure-release behavior.
2. [Custody](wrapper_files.py) checks durable consumption, exact regenerated
   marker bytes, the retained descriptor and current name. It writes the
   W4a v1 `launch-spent` reference first. This binds the whole operation and
   the external marker digest. The reference cannot consume another use.
   W4a `evidence.persist` and `verify` remain unchanged. The two custody
   modes are mutually exclusive. W4b audits its own evolving output set
   through the existing lease, without calling the standalone releasing API.
3. Prepare empty private prefix, service, native, receiver and role log
   directories. No installed links or service payloads. Build a separate
   synthetic contract from W1's inert fixture with review_only true.
   W1 reads temporary object files and a disposable fake proc tree. Its
   receiver descriptor and binding observations address the reserved outputs.
4. Pass borrowed objects with only `fileno()` in runner then batch order.
   The supervisor checks samefile and flock. Retain the private duplicates,
   OFD witnesses and non-inheritable descriptors. Recheck both locks, marker
   and exact output membership throughout the transitions and at final
   verification. Each lock must exclude an independent probe. A separate
   bounded Python exec after synthetic dispatch checked both private and
   borrowed numbers were closed and both names contended. It ran with
   close_fds, no pass_fds, a fresh session and a five-second timeout and
   was waited. Synthetic role handles have no OS children.
5. The outer finally performs the terminal ownership audit, then releases
   runner and batch independently, even on interruption. Foreign descriptor
   numbers stay open. Ambiguous identities keep pending_release for the
   existing fixture recovery mechanism. No retry of an ambiguous close.
   The verified digest precedes release. Only Result.complete also checks
   failures and the release outcome. Release leaves the tree intact until
   fixture cleanup.

## Producer rules and actual supervisor boundary

All paths under the reservation use fixed names. Anchored no-follow opens,
exclusive creation, private modes, device, ownership, inode and link checks
apply. Every registered directory must contain exactly its expected names.
Every acknowledged file must match its pinned change time, size bound and
digest on descriptor readback. An unfinished write cannot become an
acknowledged member. Substitution, aliases, premature files and extra members
fail closed. The trust model is a serialized fixture with trusted code and
callbacks. Sequential checks cannot exclude malicious races or same-device
mount changes between observations.

| Producer | Allowed transition |
|---|---|
| Wrapper | Immutable reference, observation checkpoints, process projection, shutdown report, teardown and final index. Scratch stays empty and the sibling report stays absent. |
| Supervisor | Attempt.save supplies acquisition text. The fixture replaces only the atomic text sink with exclusive creation of acquisition.json.tmp and descriptor-relative rename to the absent or previously pinned acquisition.json. Re-pin the new inode. |
| Monitor | The original Monitor.sample computes allocations, raw free, residual and decision. The append sink creates space.jsonl on the first row and checks its exact previous bytes on every append. |
| Role handles | Create each log only at dispatch. Sim creates bindings.12 and the receiver partial. A controlled binding append tests material change. |
| Recorder | Create the bag and synthetic MCAP marker only on recording start. Stop can append stop text and create metadata. An abort normally creates neither bag nor marker. |
| Trace and native | After simulated stop, move the receiver partial to the isolated receiver name and create six name-only trace fixtures. Native launch events are generated independently of the leader poll. No trace contents or bag data are qualified. |

[Runtime](wrapper_runtime.py) subclasses DiagnosticRuntime. It calls
[supervise](supervise.py) with the same plan and runtime as the real W1
`_Audit` seam. The test temporarily changes cwd to the private tree for
the supervisor's relative bag check and scopes the synthetic imports and
patches to this serialized run. Role command arrays are compared as data.
Dispatch creates inert handles. No role command runs. Process membership,
conflicts, recorder open files, endpoint GIDs and time are synthetic.
The publisher observer substitutes the node. The real two sweeps, common
GIDs for 25 topics and 60-second deadline remain in force. R3, five spawns,
the separate 26-subscription and live MCAP checks, goal and stop logic
run unchanged. After the goal the successful clock models long scheduling
gaps of up to 90 seconds, ending at goal + 1230/0.90. This exercises the
wait logic without predicting real poll counts or cost. The capacity case
uses one-second advances. The registered inclusive 1,200-second window and
health criteria stand. W4b makes no window or health determination.

Monitor uses injected available bytes throughout supervision and teardown.
The wrapper independently checks injected values around journal writes.
The hard floor is 10,000,000,000 bytes. Active stop is inclusive at
11,931,423,488. Launch requires 13,683,266,304. The preferred target
17,179,869,184 remains advisory. Allocation walks cover the temporary
outputs. Attribution and signed residuals never adjust the safety reading.
A failed measurement remains visible even when teardown continues.

## Writer evidence and failure semantics

Diagnostic.start identifies after spawns and before publisher discovery.
Diagnostic.cancel calls continuity after the active storage check when
PIDs exist and teardown has not begun. Attempt.wait calls cancel on each
poll and stages also cancel on exit. The wrapper checkpoints identification
and every actual continuity call synchronously, including W1 failures.
Each immutable `observation-NNN.json` holds the entire cumulative W1 report
with `nsk.k4.wrapper.synthetic.v2`, member name and launch digest.
[Translation](writer_evidence.py) shares W4a.1 consistency checks. W4a v1
retains its eight snapshots, eight samples and 1 MiB per file.

The v2 fixture permits 96 checkpoints, each at most 1 MiB. This is a
synthetic exercise bound only. Cumulative snapshots grow linearly per file
and quadratically in total for fixed-size increments. Repeated full audits,
fsyncs and open descriptors add overhead. File and parent sync, exact
readback and hashes precede acknowledgement. The table gives measured
logical bytes in the reserved tree for three controlled runs. Sizes depend
on fixture paths and filesystem metadata.

| Case | Observed | Saved | Writer bytes total | Largest writer | Largest member |
|---|---:|---:|---:|---:|---|
| Successful | 26 | 26 | 251,148 | 10,808 | observation-026.json, 10,808 |
| Publisher timeout | 62 | 62 | 699,284 | 13,948 | acquisition.json, 57,628 |
| Capacity | 97 | 96 | 1,219,548 | 16,843 | space.jsonl, 27,530 |

The capacity case stops acquisition and retains observation 97 in memory.
On a checkpoint failure the wrapper attempts teardown, records the gap
and preserves any safe prefix. An incomplete writer history gets no final
index or digest. A partial member can prevent all further writes.
`recover(marker, acknowledged, members)` validates the trusted receipt's
contiguous writer prefix against the marker, exact bytes, sample counts,
unchanged history and W1 consistency. It never adopts an unacknowledged
tail. Recovery supplies observations only. An interruption between
checkpoints can lose the latest observation and a process crash can lose
the in-memory receipt. Directory retention, independent receipt custody
and power-loss recovery outside these tests remain unresolved. Never
resume a spent operation.

The actual Diagnostic.teardown and Runtime.stop operate on synthetic
members and signals. A finally attempts any missed roles in order and
continues monitoring. Keep the supervisor snapshot separate from fallback
signals, polls, remaining members and conflicts. The first failure and
secondary failures remain ordered, with the reservation's independent
record alongside. A supervisor acquisition error can coexist with W1,
flush, shutdown, storage, persistence, verification and release failures.
The final index binds the preceding files and records known failures.
A verified incomplete record conveys no success.

The process projection carries observed candidates and births with direct
parentage. [shutdown.audit](../shutdown.py) reads the actual saved acquisition,
projection, synthetic native launch log and trace names. Missing or ambiguous
starts, absent or conflicting terminal events and unknown exits cannot pass.
A native wait must match the observed PID and parent and is retained with
its birth ticks. No leader code or disappearance substitutes for a wait.
Recorder normalization preserves started, log, metadata, open MCAP, raw
flush and exemption separately. An exit-1 abort requires the exact pinned
log digest, no observed open MCAP and absent bag. It exempts flush only.
The acquisition still fails. A missing flush verdict stays incomplete.
Final verification replays the journal, compares saved members, recomputes
the shutdown report and checks recorder, monitor and terminal observations.

## Verification from the repository root

**525 passed, 0 failed, 0 errored, 0 skipped, 5 unavailable** on the
final runs. The five known comparison IPC cases remain sandbox-limited
and were excluded. The three live ROS graph cases are outside scope.
W4b passed 38 tests. Existing suites passed 56 evidence, 61 reservation,
79 admission including two history cases, 57 W1, 26 W2, seven trace,
36 comparison, 71 candidate, 36 calibration, 42 host observer and 16
restricted supervisor cases. The combined-failure test initially exposed
integer conflict PID keys differing from saved JSON keys. Canonicalizing
the returned snapshot fixed the mismatch and preserved the native waits.

```bash
venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.supervisor.test_wrapper
set -e
d=experiments/diagnostics/k4_timing
s=$d/supervisor
PYTHONPATH=. venv/bin/python -B "$s/test_comparison.py" Equivalence Failure Registered Safeguards
for t in candidate calibration host_observer review_plan writers; do
  PYTHONPATH=. venv/bin/python -B "$s/test_$t.py"
done
venv/bin/python -B "$d/test_verify.py"
venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.supervisor.test_admission experiments.diagnostics.k4_timing.supervisor.test_admission_history
venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.supervisor.test_reservation experiments.diagnostics.k4_timing.supervisor.test_evidence
```

The measured runs used these commands.

```bash
PYTHONPATH=.:experiments/diagnostics/k4_timing/supervisor venv/bin/python -B - <<'PY'
from unittest import TestCase
from experiments.diagnostics.k4_timing.supervisor.wrapper import Fixture
for flags in [(), ("publishers",), ("capacity",)]:
    case = TestCase()
    try:
        f = Fixture(case)
        r = f.rehearse(*flags)
        assert r.complete == (not flags), r.failures
        sizes = {p.name:p.stat().st_size for p in f.root.rglob("*") if p.is_file()}
        journal = [v for k,v in sizes.items() if k.startswith("observation-")]
        print(flags, len(r.writer["samples"]), len(journal), sum(journal), max(journal),
              max(sizes,key=sizes.get), max(sizes.values()))
    finally:
        case.doCleanups()
PY
```

The unchanged stand-in suite used the W4a restricted iterator. Its three
adopted helpers were reaped with exit 17. No host-wide iterator ran.

```bash
PYTHONPATH=.:experiments/diagnostics/k4_timing/supervisor venv/bin/python -B - <<'PY'
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
from unittest.mock import patch
import test_supervisor as t
child = """
import sys, psutil
from pathlib import Path
import test_supervisor as t
from unittest.mock import patch
def instance(*args):
    global rt
    rt = standins(*args)
    return rt
def peers(attrs):
    # Direct leaders are already checked by Runtime.members and Popen.
    if rt.helper and attrs == ['uids']:
        try:
            yield helper(attrs)
        except psutil.NoSuchProcess:
            return
def helper(attrs):
    p = psutil.Process(rt.helper)
    p.info = p.as_dict(attrs=attrs)
    return p
standins = t.Standins
with patch.object(t, 'Standins', instance), patch.object(psutil, 'process_iter', peers):
    t.exercise(Path(sys.argv[1]), sys.argv[2])
"""
run = subprocess.check_output
def restricted(argv, **kwargs):
    return run([*argv[:2], '-c', child, *argv[-2:]], **kwargs)
with TemporaryDirectory(dir='.') as tmp, patch.object(subprocess, 'check_output', restricted):
    t.suite(Path(tmp))
PY
```

Read-only verification matched 887 older entries plus 307 calibration and
307 comparison entries, 1,501 total. Both registered manifest digests matched.
The calibration digest was
`1ef330dc5f0447a367a5fd5983726babe9aa09003985853487ade6c32a6267b0`.
The comparison digest was
`f441362818d4e31801e1dd559c3aa80839461ff081f6ed2a883981a80d04ce35`.
The verifier checked all 16 comparison windows. All four historical D
windows remain technically UNKNOWN and ineligible.

```bash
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
print(len(c.verify(c.HOST,DIGEST,'linux')['windows']), 'verified windows')
PY
```

## Handoff

Independent Work review comes next. W4c would still need final binding
and receiver checks, real trace and service footers, counts, thread
agreement, calibration, cutoff, drain, joins, MCAP, TF and exact registered
window verification. No W4c work has started. Production capacity, overhead,
signal and crash containment, host visibility, maintenance and writer
assessment, live authentication and authorization all remain open.
No live operation, retry or push follows from this fixture.

## W4b.1 · Journal integrity, interrupted stops and independent findings

All three counterexamples reproduced on main at
`9e704805df68a8d4ddd4a662e77d2c674035f9e0` before editing. The following
corrections apply only to the serialized synthetic fixture.

### F1 · Exact journal membership

On the parent, directly creating observation 096 with invalid bytes after
the first checkpoint gave 26 samples, no failures and complete true. The
final index included the file while the receipt omitted it.

The journal now checks for exactly one new W1 sample, applies W4a.1
translation and permits a single creation for those exact bytes and the
next name. Generic writer creation cannot use that permission later.
Before writing the index and again from its saved bytes, check the W1
count and terminal snapshot, physical journal names under the evidence
descriptor, custody hashes, acknowledged receipts and index entries.
All must describe exactly 001 through the observed count, with matching
digests. Replay every generation against the external spend, launch
reference, canonical envelope, sample sequence and prior observations.

The original injection now fails at creation. A separate fault bypasses
creation and the first index check to exercise independent rejection of
a pinned, indexed tail during verification. A rewritten intermediate sample
also fails with matching receipts. Prefix recovery still accepts only
independently acknowledged consecutive observations. An unfinished tail
can remain on disk. Capacity still stops at observation 97 with 96 saved.
The 96-checkpoint and 1 MiB bounds remain synthetic only.

### F2 · Interrupted stop recovery

On the parent, interruption before the first recorder signal left PID 20
present with unknown exit. All three roles were listed as attempted but
only explorer and simulator received a signal.

The original supervisor snapshot stays separate. The first-attempt order
remains in `stops`. The `after_stop` record retains all attempts, stop errors,
completed stops, signals logged by the runtime, signals received by each
handle, fallback outcomes, observed exits, remaining members and unresolved
roles. An earlier flush error cannot hide a later stop interruption.

Give each unfinished role at most one fallback attempt in shutdown order.
Require the original synthetic object, runtime, role and PID, a live poll
and no delivered signal. Recheck recorder stop text and metadata when
stopping a live recorder. Keep the supervisor's exact pre-bag exception
and any missing flush verdict unchanged. Continue monitoring and attempt
other roles independently under the retained locks. A confirmed exit,
delivered signal or substituted handle prevents another signal. Unknown
termination or remaining members leave an explicit unresolved failure.
A successful fallback never erases the interruption.

Each one-time pre-signal interruption recovered all three leaders with
one delivered SIGINT each. The persistent recorder fault stopped after
two attempts with PID 20 still unresolved. Tests also cover interruption
after delivery and during flush, substitution, storage monitoring,
earlier flush failure and simultaneous terminal save failure.

### F3 · Diagnostic waits after terminal save failure

On the parent, combining the failed terminal save with either a missing
pose wait or child exit 3 left both shutdown and teardown empty despite
the retained native log. The wrapper now records the save error and
acquisition disagreement independently. It leaves acquisition.json as
saved and never gives the full shutdown verifier an inconsistent record.

When the saved acquisition and process projection agree with the verified
inputs, the unchanged shutdown verifier remains authoritative. If the
verifier cannot run, a separate diagnostic parser can read the pinned
synthetic launch log using the validated W1 prefix, candidate births,
direct parent and in-memory supervisor leader. It recognizes only the
fixture's exact start and terminal records. Missing, ambiguous and
conflicting events stay unknown. A missing log supplies no waits. The
parser cannot establish a real wait or qualify shutdown.

Both original cases now preserve the pose wait separately, respectively
unknown and 3. The diagnostic report carries `diagnostic_only` and the
verifier status. Teardown retains acquisition agreement, recorder evidence,
the original leader observations and independent final process findings.
No inconsistent acquisition receives a final index or digest. Separate
faults cover missing metadata, earlier acquisition failure and failures
writing the process projection, native log or teardown. Previously
collected observations can survive in memory when persistence fails.
Loss of custody can still prevent further safe reads or writes.

### W4b.1 verification

The [repository-root test and integrity commands above](#verification-from-the-repository-root)
gave **548 passed, 0 failed, 0 errored, 0 skipped, 5 unavailable** on the
final runs. The wrapper suite passed all 38 original cases plus 23 new
ones. The other 487 passes comprised 56 evidence, 61 reservation, 79
admission, 57 W1, 26 W2, seven trace, 36 comparison, 71 candidate, 36
calibration, 42 observer and 16 restricted supervisor cases. Five known
comparison IPC cases remained unavailable in the sandbox. No live graph
tests ran. All 887 older and both sets of 307 historical entries verified
read-only, totaling 1,501. Both registered manifest digests above matched.
All 16 comparison windows verified and all four historical D windows
remain UNKNOWN and ineligible.

The W4b.1 changes confer no authority. Authorization remains BLOCK,
launch_eligible false and execution NOT_STARTED. Production capacity,
host behavior, crash recovery and actual trace, MCAP and window
qualification remain open. Stop for independent ChatGPT Work review.
