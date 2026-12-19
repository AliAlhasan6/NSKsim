# W4a · Offline evidence lifecycle and persistence

Parent on main `6e91024c3bf441bc52f67ba142890d66e8ef094f`. B2 remains
frozen. B3 stays paused at 4/15 with both room 74 K4 failures standing.
R10 causality is unresolved. Stop for independent ChatGPT Work review.

## Ownership contract

[W2](review_plan.py) defines the reviewed roots, commands, role environments
and verification names. Below, E is RUN_evidence, T is traces/RUN, B is
RUN and S is RUN_scratch. Paths inside E are shown without the E prefix.
A PID placeholder requires an observed identity. A missing producer leaves
its outputs absent. Only the rows marked **W4a** can write anything in
this exercise. All W4a writes are synthetic. Other rows describe the
existing consumers and future producer responsibilities.

| Name | Owner and creation point | Updates, verification and failure |
|---|---|---|
| External `.synthetic-operation` | [W3c.2a](W3c2.md) before root preparation | Exclusive authoritative spend. Check exact retained record throughout. No W4a writes. |
| `launch-spent` | **W4a** after durable consumption and revalidation | One immutable reference. Verify against the external bytes. Any collision or uncertainty stops persistence. |
| `writers-01.json` through `writers-08.json` | **W4a** at synthetic W1 observations | Immutable cumulative snapshots in order. Preserve first failure and raw W1 details. Reject rewritten history. |
| `processes.json` | **W4a** after the last supplied W1 observation with candidates or births | Write once. Rebuild independently from W1. Retain partial discovery. No placeholder for missing observations. |
| `teardown.json`, `final.json` | **W4a** after synthetic teardown, then finalization | Immutable observations then a digest index and derived findings. Reject missing or inconsistent members. |
| `prefix/`, `service/`, `native/`, `roslogs/{sim,record,explore}/` | Future wrapper prepares private parents and prefix links before the respective producer. ROS writes its own role logs. | Check reviewed links, isolation and custody. Preserve partial trees. W4a leaves all absent. |
| `acquisition.json` | [Supervisor](supervise.py) via Attempt.save at stage and role boundaries | Supervisor owns atomic updates through teardown and final save. Must start absent. Preserve acquisition_error, teardown_errors, leaders, signals, observed_nonleaders, remaining, conflicts and leader_exit separately. Verify against independent records. |
| `sim.log`, `record.log`, `explore.log` | Runtime opens each exclusively at role dispatch | Child output streams until exit. Supervisor checks readiness, recorder and flush evidence. Preserve truncation and missing logs. |
| `space.jsonl` | [Monitor](storage.py) starting at locked sample | Append through teardown. Check ordered allocations and raw available bytes. Measurement gaps remain failures. |
| `live.log` | Historical start.sh captures wrapper output during execution | Stream progress and errors. Retain gaps and verify collection into E. |
| `children.csv` | Historical children.py after native logs and shutdown report | Export launch starts, signal requests and terminal records once. Cross-check shutdown child codes. Preserve unknown or ambiguous waits. |
| `bindings.{pose_bridge}` | Loader for the shared pose bridge | Grows during execution. [W1](writers.py) checks provider, required symbols, inode and history. Recheck final bindings. |
| `service/{boundary,footer,callbacks.bin,samples.bin}` | Instrumented bridge during service and shutdown | Retain partial files. Verify counts, threads, boundary order, cutoff, drain, joins and final calibration. |
| T/`{pose,clock}-{E,B,P}-{pid}.csv`, T/`receiver-{pose_bridge}.csv` | Probe and receiver writers create partial files under T | Require exclusive partial creation and orderly finalization. Preserve partials. Isolate only finalized receiver into `receiver/` under E. Verify six remaining traces, footers, IDs and thread agreement. |
| B, MCAP files and `metadata.yaml` | Recorder alone creates B at recording start | Require absence until creation, live writer, stop text and metadata. Exact prebag exception remains in supervise. No invented flush. |
| `native/launch.log`, `native/explore-launch.log` | Future wrapper collects uniquely identified ROS launch logs after exit | Preserve originals. Require unambiguous per-child waits. Missing or conflicting waits stay unknown. |
| `shutdown.json`, `trace-only.report.json`, `traces/RUN.report.json` | Shutdown and trace verifiers after teardown, bag-backed report only with bag evidence | Capture once with verifier exits and stderr. Check direct parentage, waits, exact files, joins and R10 availability. Retain failed outputs. |
| `bag_check.log`, `RUN.npz`, `window-audit.json`, S | Bag checker, extractor and final audit after acquisition. Wrapper owns S. | Verify MCAP, TF and inclusive registered window. Resolve extraction staging from S into E. Keep failed checks separate. |

The historical examples are under `experiments/logs/b3test/` in
`b3test_room74_k4_timing_04_evidence/` (once.py, acquisition.json,
processes.json, live-gate.json, shutdown.json) and
`room74_k4_preflight_2f6b908/` (post.sh and after.py). These are read-only
references. Timing 04's empty launch-spent lacks the W4a binding. Its
recorder_flush object and historical process export differ from the
current supervisor and W1 formats.

## Transition and persistence

[evidence.persist](evidence.py) takes an active private synthetic reservation,
a bounded tuple of supplied W1 snapshots, synthetic teardown observations
and a free-byte callback. It accepts no filesystem root, commands or
authorization. The original [admission](W3c1.md) policy remains
`nsk.k4.admission.offline.v1a`. W2 stays review-only with 68 inputs.
The launch reference records synthetic provenance, authorization BLOCK,
launch_eligible false and execution NOT_STARTED.

1. Revalidate under both retained locks. Bag and report must be absent.
   Evidence, trace and scratch must be owned and empty. Check the original
   consumption bytes against a fresh encoding of the retained operation
   and binding, durable state and the verified marker descriptor and name.
   Validate and freeze the offline observations before the first write.
   This allows reporting previously observed failures even on the first
   write error. W4a.1 below defines when a valid prefix can survive a
   later malformed observation.
2. Enter evidence custody once. Only E changes from empty to an exact set
   of individually retained files. Recheck the set, anchored names, inode,
   device, owner, group, link count, mode, change time, size and digest.
   An unacknowledged member fails the audit, including a partial write or
   a future filename appearing early. Trace and scratch stay empty.
   Bag, report and producer paths stay absent. W3c.2a's private flock
   authority, OFD tests, reverse release and pending cleanup remain intact.
3. Write launch-spent first. It contains the canonical marker's complete
   decoded record and SHA-256, including operation, purpose, policy, run,
   revision, review and manifest digests, boot, namespace, generation,
   interval, destinations and filesystem. All later records bind its digest.
   Only the external marker consumes the operation.
4. Use fixed one-component names, descriptor-relative exclusive no-follow
   creation, mode 0600 under 0700, one complete write, file fsync, parent
   fsync and exact readback. Also sync E's parent for the initial reference.
   No overwrite, resume, repair or retry. A later fault leaves the preceding
   verified bytes and any incomplete member in place. The fixture bounds
   are eight cumulative snapshots, at most eight samples per snapshot and
   1 MiB per file, at most 12 files. These are offline format bounds.
5. The final index covers all earlier names and hashes. Revalidate the
   reservation, then [verify](evidence.py) independently from member bytes,
   the trusted external consumption bytes and a detached final digest.
   Require canonical encoding with unique keys, contiguous snapshots,
   exact file set, consistent cross-bindings, regenerated processes and
   recomputed findings. Missing or malformed input can raise. No file
   supplies a trusted digest of itself. Verification has no path argument.
6. Always release the accepted handle. Outcome.issues carries supplied
   writer, acquisition and secondary teardown failures plus derived gaps.
   Outcome.persistence records the failed stage and exception separately.
   Outcome.reservation retains its own primary, secondary, continuity,
   individual release and pending-resource results. Outcome.durable lists
   previously synchronized and read-back members. A detached digest can
   verify an incomplete observation set. Only Outcome.complete also checks
   issues, persistence and release. A final file alone cannot prove success.

A recorded result describes the supplied synthetic observations only.
No physical durability, power-loss behavior, resistance to malicious
same-user races or survival of an in-memory receipt is established.
Verification assumes independent retention of trusted inputs. Only the
fixture teardown removes disposable data.

Use unchanged storage.decision before and after each write with unadjusted
synthetic readings. The launch reference requires 13,683,266,304 bytes,
with 17,179,869,184 advisory. Writer updates stop at or below 11,931,423,488.
Teardown monitoring treats less than 10,000,000,000 as a breach. Invalid
readings refuse persistence. No disk query or allocation credit is used.

## W1 and shutdown boundary

[writer_evidence.py](writer_evidence.py) preserves canonical W1 evidence,
including samples, gaps, role details, candidates, leader and writer births,
binding history and failure details. Tests use W1's actual synthetic audit
over a separate disposable fake proc tree. Require synthetic source, matching
run, ordered samples inside the fixture interval, stable identities and
an unchanged prefix across updates. W1 retains responsibility for the
underlying executable, pipe, object, ownership and thread checks.

The pure projection puts W1 candidates into roles and published leader
and child births into processes with pid, ppid and started_ticks. It never
promotes candidates into observed births. Partial identification can leave
these sets different. With no process observations there is no processes.json.
W1 supplies no native waits. Separate synthetic teardown inputs preserve
leader exits and native role waits bound to PID and birth. A missing row,
null status or nonzero exit prevents a complete result. No code infers
a child exit from disappearance or a leader's return code.

[shutdown.audit](../shutdown.py) still requires acquisition.json with
leaders.sim, leader_exit, signals and trace, processes.json, the native
launch log and exactly six matching trace files. It requires three distinct
direct children, unique launch starts and terminal events. The W4a
projection alone cannot satisfy that contract. W4a does not run shutdown,
substitute an acquisition record or certify supplied waits as native facts.

## Outstanding integration decisions

The file names and bounds above are approved for synthetic fixtures only.
Work retains decisions on production limits, persistence cadence, independent
digest custody and handling of incomplete evidence. W4b would need separate
approval for producer transitions, real W1 sampling and persistence through
faults, verification of native waits and parentage, recorder normalization,
receiver isolation and final shutdown, trace, bag and window checks.
Live admission, signal handling, storage monitoring and authenticated
operation authority remain outside W4a. No next stage is authorized here.

## W4a.1 · Writer consistency and prior failures

On main at `e4577f0d6a95be5684207a6c33585dc568bead2b`, fresh fixtures
reproduced five false completions. Changing the ZeroMQ provider, shrinking
the binding log to zero, changing its inode, sharing simulator pipes with
the pose writer or retaining only its executable path all returned
`complete=True`, empty issues and persistence lists and verified state
`recorded`. A separate continuity failure followed by a mismatched native
birth returned only `unbound native wait`, with no issues or saved members.

### Consistency of supplied observations

Persistence and independent verification both run the pure W1 translation.
The tests also change the saved members in memory, recompute each member
hash and the detached final digest, and require rejection in all five cases.

* Check published executable and mapped families, paths, SHA-256, build IDs,
  device and inode, size and change time. Require common-object agreement,
  distinct bridge variants, consistent argv, environment key and thread
  inventories, and the reported pose receiver descriptor and identity.
* Check both output links and sorted, nonempty launch peer lists. Each
  peer identifies one link. Successful identification needs six distinct
  pipes. W1 can publish the offending role just before reporting a shared
  pipe. Preserve that explicit identification failure as incomplete.
* Compare each binding with the published transport and pose executable.
  Require ordered sample indices, unchanged earlier history, one file
  identity, nondecreasing size, changed stamps, sorted unique symbols
  including W1's required set, no lost symbols and exact agreement with
  the last observation. A failed pose thread check can leave a binding
  before W1 publishes the pose role. Only check relationships for which
  W1 supplied the observations. Discovery alone supplies no child births.

These are internal checks on synthetic reports. They cannot establish
which files, processes, pipe endpoints, bindings or waits existed on a
host. No supplied object path is opened or resolved.

### Valid prefixes and failure reporting

The retained reservation, verified external consumption, bounded tuple,
synthetic source, run and operation binding remain mandatory. Check the
source of every generation, even after an invalid one. A foreign or
unbound request, or an invalid first generation, starts no writes.
An already validated W1 failure remains visible in memory if the teardown
cannot establish its operation binding. Unrecognized top-level fields
also fail the source checks before persistence.

With those checks satisfied, a malformed later generation or teardown
leaves only `launch-spent` and the contiguous validated writer prefix,
subject to the same storage, custody, sync and readback checks. Stop at
the first invalid generation. Publish no projection, teardown, final
index or detached digest for this prefix. Verification rejects it and
the external spend still prevents replay. A well-formed record of a
failed observation can instead verify as `incomplete`.

`Outcome.issues` retains validated W1 failures and independently observed
acquisition, teardown and exit failures. `Outcome.persistence` records
the validation stage and any subsequent storage or write fault in order.
The reservation retains independent release faults. With the mismatched
birth, both writer generations survive, `W1 writer identity` remains in
issues and the teardown stage reports `unbound native wait`. There is no
native status inferred from the leader. A fault during prefix persistence
can still leave an unacknowledged file. Only acknowledged hashes appear
in `Outcome.durable`.

### W4a.1 verification

Using the commands below, **487 passed, 0 failed, 0 errored, 0 skipped,
5 unavailable**. The 56 evidence tests include 20 additions. The remaining
cases were 61 reservation, 79 admission, 57 W1, 26 W2, seven trace,
36 comparison, 71 candidate, 36 calibration, 42 observer and 16 restricted
supervisor stand-ins. The five sandbox-limited IPC cases remained unavailable.
The three ROS graph cases are outside scope. All 1,501 historical entries
and both registered manifest digests matched read-only. The comparison
verifier checked all 16 windows. No live or production behavior was tested.
Stop here for independent ChatGPT Work review.

## Original W4a verification and reusable commands from the repository root

All 467 exercised cases passed with zero failures, errors or skips.
These comprised 36 W4a, 61 reservation, 79 admission including two
historical, 36 comparison, 71 candidate, 36 calibration, 42 observer,
26 W2, 57 W1, seven trace and 16 supervisor stand-in cases. The five
known sandbox-limited comparison IPC cases were unavailable and were
not rerun. The three ROS graph cases are outside the authorized scope.

The W4a cases used real exclusive files and synthetic W1 observations,
exercised both locks, collisions and substitution, checked marker binding
and replay refusal, interrupted file and directory synchronization, and
verified retained earlier generations after later failures. They also
covered independent corruption, partial discovery, unknown waits,
continuity loss, simultaneous failures, pending release and storage edges.

```bash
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

The supervisor suite normally enumerates host processes. This test-only
adapter restricted its process iterator to the synthetic helper reported
by the fixture. The existing suite still starts its Python stand-ins,
checks direct leaders, waits for all three adopted helpers with status 17,
injects storage and runs every assertion. No host conflict inference
follows. No changes were made to the suite or the runtime.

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

Historical verification was read-only. The ten older lists verified
887 entries and each W3b tree verified 307, totaling 1,501. Both
SHA256SUMS digests matched the registered values in [W3c2](W3c2.md).
The comparison verifier checked 16 windows and admission retained UNKNOWN
and launch ineligibility for all four final D windows.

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
