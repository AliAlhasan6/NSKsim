# W3a · Room 74 K4 host observations

Implementation and synthetic offline verification on `main`, parent
`ba776b14c12707bf657870f3c3816adccb05b195`. **Observation only.** No host
eligibility result, admission policy, reservation, dispatch or authorization.
B2 stays frozen. B3 stays paused at 4/15, room 74 K4 attempt 2. Both K4
failures stand. Timing 04 contributed zero registered exposure.

## Scope and trust boundary

The historical [gate](../../../logs/b3test/room74_k4_preflight_2f6b908/host.py)
checked conflicts and process count alongside locks, package versions and holds,
overlay, paths and free bytes. A count cannot distinguish an isolated procfs
from a quiet host. The [04 observations](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/monitor.md)
lack paired allocation data at the trough. Package activity remains a possible
explanation for storage pressure. W3a cannot establish historical causality.

From the repository root use the Python package
`experiments.diagnostics.k4_timing.supervisor.host_observer`.
[HostObserver](host_observer.py) has two construction paths.

* `HostObserver(directory, outputs, host_pid_ns=...)` binds [LinuxSources](host_sources.py)
  internally. Supply a trusted existing diagnostic directory, the same labelled
  Path mapping as [supervise.py](supervise.py) and an independently established
  host PID namespace inode for this boot. Omitting that reference leaves
  namespace confidence unresolved. Never learn it solely from the view under test.
* `HostObserver.synthetic(source, host_pid_ns=...)` accepts a fixture implementing
  the reader methods, `mono()` and `wall()`. Every such result is synthetic.
  Only this path was sampled here. The Linux constructor has no provider,
  history or evidence import parameter. It rejects substituted provider types.
  A stream keeps a private copy of one baseline and rejects mixed provenance.
  Returned dictionaries and source strings are editable evidence. They supply
  no credentials. Trust requires intact code, interpreter and caller.

Call `sample(verified_owned=(), verified_external=(), walk=False)` serially.
The caller supplies fresh, independently verified (PID, start ticks) pairs.
Conflicting assertions raise. With no proof ownership stays UNKNOWN.
There is no polling loop. Each call returns one JSON-compatible record with
`source`, `observation_only`, the namespace reference, `raw` readings, `costs`
and interpreted `findings`. Stream one record per line to a caller-managed,
size-limited sink. Budget for O(visible PIDs + relevant locks) per record,
encode PID keys as decimal strings in JSON and track dropped samples explicitly.
No sink, buffering queue or output creation is built in.

Times are nanoseconds. `epoch_ns` correlates entry to wall time. Monotonic
`start_ns`, `end_ns`, `duration_ns`, previous end to start `gap_ns` and
end-to-end `interval_ns` cover the poll and each source group. The first
gap and interval are null. The poll includes interpretation and baseline
copying. The caller must time serialization, storage and scheduling separately.
Clock regression across polls or source brackets invalidates findings and
breaks the baseline. No age cutoff is assumed. The future caller must
assess freshness at the point of use. Wall time can jump.

## Reading the evidence

CLEAR means the specific negative comparison had sufficient evidence.
ACTIVE reports a positive signal for that comparison. UNKNOWN means the
comparison could not be made. A positive signal retains concurrent gaps.
Errors carry a bounded reason or exception class. Never treat missing data,
a partial scan or the absence of a rate as zero. There is no global CLEAR.

* **Visibility.** Compare observer and PID 1 namespace links with the independent
  reference, self NSpid depth, proc mount type, root and hidepid/subset limits.
  ACTIVE here indicates a restriction. Require systemd at PID 1 and a visible
  journald marker for this host profile. Record listed, identified, marker
  and readable-counter counts separately. Missing mandatory data or a missing
  process identity weakens coverage. An isolated denied I/O counter leaves
  the namespace assessment intact and `complete` false. W1's
  [birth check](writer_proc.py) brackets each process read. Disappearance,
  unstable identity, permission denial and unsupported capabilities remain
  distinguishable. Namespace links and other users' I/O can be inaccessible
  even on the real host. Counts, comm labels and namespace agreement alone
  cannot prove the absence of hidden processes or bind mounts.
* **Maintenance.** `current` covers observed indicators. Allowlisted comm labels
  include apt, apt-get, dpkg and truncated unattended-upgrade names. Other
  names collapse to `other`. Four lock-file identities are checked around
  a read of proc locks. Match device and inode, ignore queued requests and
  retain holder modes and PIDs. A file alone supplies no activity signal.
  A held lock with an anonymous or unverified PID stays active with UNKNOWN
  correlation. Compare the inventory birth with a second lookup after the
  lock read. Correlation is subject to races and PID namespace filtering.
  No lock is opened or acquired.
* One read-only systemctl show query covers apt-daily, apt-daily-upgrade,
  unattended-upgrades and both apt timers. A three-second subprocess timeout
  limits a stalled query. It sets no experimental cadence. A waiting timer
  with a future UTC elapse appears under `scheduled`. A stale or missing
  schedule, missing unit, failed query or unrecognized state leaves a gap.
  Service activity, a resident unattended shutdown helper, a read-only apt
  command or a spoofed comm can produce indicators without a transaction.
  Inspect signals individually. `transitions` compares markers, unit properties,
  locks and metadata of dpkg status, updates and APT lists. With no baseline
  it is UNKNOWN. A change can survive an otherwise idle poll. Metadata alone
  cannot identify the package, actor or transaction. Short transactions,
  alternate tools, renamed processes and changes between reads may escape.
* **Process I/O.** Compare write_bytes only across matching identities with
  readable, ordered endpoints. Report per-PID intervals and gaps. An increase
  is ACTIVE regardless of size. Ownership must agree at both endpoints.
  A reset, PID reuse, appearance, exit or missing read supplies no delta.
  A process can start and exit between polls. Overall attribution stays
  UNKNOWN even with stable visible counters. Writes can be buffered, cancelled,
  charged to another task or target a different filesystem.
* **Filesystem.** Bracket the available-byte query with directory device,
  inode and filesystem ID. Use the same shutil.disk_usage free value as
  DiagnosticRuntime. Only `walk=True` invokes [storage.allocations](storage.py)
  before reading free space. It counts allocated blocks × 512 once per
  same-device inode. Supply only trusted, reviewed output roots. Two adjacent
  paired samples give signed free-byte loss less summed allocation growth.
  ACTIVE means positive unattributed decline. The result is interval-local.
  The accepted Monitor keeps its locked baseline. Missing walks, errors and
  identity changes prevent residual inference. Sequential reads, open deleted
  files and concurrent changes can distort the residual.
* **Block I/O.** Resolve the filesystem device through sysfs. Observe a
  partition and its parent disk separately when present. Compare device
  numbers, sysfs inode and disk sequence before using sector deltas × 512.
  Missing stats or sequence, replacement and reset yield UNKNOWN for the
  affected comparison. These are block-layer write counters. Stacked or
  virtual devices may hide the backing hardware. Disk totals may include
  other partitions. Never sum overlapping layers, equate them to physical
  flash writes or process counters, or assign a residual to a writer.

The accepted monitor remains authoritative. Its hard floor is 10,000,000,000
bytes. Active stop is inclusive at 11,931,423,488. Locked and prelaunch
minimum is 13,683,266,304. The preferred 17,179,869,184 remains advisory.
Teardown monitoring continues under the existing rules. No registered
parameter, existing supervisor, W1 or W2 file changed.

## Further work for ChatGPT Work

**W3b proposal, separate approval required.** Define a bounded, unprivileged
host-only calibration with a predeclared wall-time and evidence-size budget.
Independently establish namespace provenance, actual PID 1 and service
visibility, procfs permissions, lock-table scope, timer formats and diagnostic
SSD topology. Verify which counters and disk sequence files are accessible.
Compare repeated matched idle intervals with observation off, collection
only and collection plus bounded persistence. Vary cadence and optional
walks separately within the budget. Record latency distributions and maxima,
gaps, CPU time including systemctl children, observer writes, coverage by
failure type, output size and free-space changes. Track sampling skew,
cache effects and missed windows. Observe natural maintenance only.
No forced updates, service changes or diagnostic run. Use synthetic replay
for rare races. Work must decide sufficient coverage, freshness, handling
of ambiguous helpers, overhead budget and interference rules from evidence.

**W3c interfaces.** Require trusted same-session Linux observations and fresh
runtime ownership inputs from verified role handles, [W1](W1.md) births and
independently checked membership. Absence from Runtime.members cannot prove
external ownership. Retain the existing storage guard and reuse its paired
measurements where possible to avoid duplicate walks. Plan sampling across
preparation, active work and teardown without delaying stop signals. Provide
a bounded evidence sink, continuity and failure handling, independent host
and package rechecks and separate approval, plan and reservation checks.
[W2](W2.md) still binds 68 inputs. Its manifest excludes W3a. Any future
wrapper must bind its own code and policy. Revision changes alter the
review digest. No review digest permits acquisition.

## Offline verification from repository root

42 W3a synthetic cases, 26 W2, 57 W1 and seven trace tests passed. The
recorder and storage fixture matched its sealed log. Four boundary reports,
the expected interrupted rejection and full export audit matched byte for
byte. Ten historical lists verified 887 entries before and after the work.
The starting review digest was
`f0590410df96bcc0a832f1a99bb44a57e0c91907db88cae004bd8849f33f84ba`.
The manifest digest was
`1d8064da397fa6fa82b7f52428945f8e6f4dbb410a327ecd14c7ce04e11f52eb`.
The commands below print the revision-dependent review digest for the
checked-out main revision. All host observations in the tests use temporary
fixtures, fake time and controlled counters. No live scan, service query,
calibration, planner, discovery, process integration or acquisition ran.

```bash
set -eo pipefail
d=experiments/diagnostics/k4_timing
s=$d/supervisor
l=experiments/logs/b3test
a=$l/b3test_room74_k4_timing_03_evidence
b=$l/b3test_room74_k4_timing_04_evidence
p=$l/room74_k4_preflight_2f6b908
o=$l/room74_k4_offline_0936a4e
i=$l/room74_k4_integration_0686823
q=$l/room74_k4_boundary_5778167/proof
e=$l/room74_k4_export_d92645b
check_history() {
  sha256sum --strict -c "$a/SHA256SUMS" "$a/inputs.sha256" "$b/SHA256SUMS" \
    "$p/SHA256SUMS" "$p/inputs.sha256" "$o/SHA256SUMS" "$i/SHA256SUMS" "$i/inputs.sha256" \
    "$l/room74_k4_boundary_5778167/SHA256SUMS" "$e/SHA256SUMS"
}
verify_history() {
  check_history | awk '/: OK$/{n++;next}{print}END{print n,"verified";exit(n!=887)}'
}
verify_history
PYTHONPATH=. venv/bin/python -B "$s/test_host_observer.py" -f
PYTHONPATH=. venv/bin/python -B "$s/test_review_plan.py"
PYTHONPATH=. venv/bin/python -B "$s/test_writers.py"
venv/bin/python -B "$d/test_verify.py"
venv/bin/python -B "$d/timing_04/fixtures/check.py" | cmp - "$o/check.log"
for name in during active flight passive; do
  venv/bin/python -B "$d/receiver/bridge/boundary/check.py" "$q/$name" | cmp - "$q/$name.json"
done
set +e
venv/bin/python -B "$d/receiver/bridge/boundary/check.py" "$q/interrupt" | cmp - "$q/interrupt.json"
codes=("${PIPESTATUS[@]}")
set -e
test "${codes[*]}" = "1 0"
venv/bin/python -B "$d/receiver/bridge/export/audit.py" "$e/full" | cmp - "$e/full.json"
PYTHONPATH=. venv/bin/python -B - "$(git rev-parse HEAD)" <<'PY'
import sys
from experiments.diagnostics.k4_timing.supervisor import review_plan as w
name = "b3test_room74_k4_timing_review"
raw, digest = w.build(name, sys.argv[1])
w.verify(raw, digest, name, sys.argv[1])
print(w.decode(raw)['plan']['manifest_sha256'])
print(sys.argv[1], len(w.decode(raw)["manifest"]), digest)
PY
verify_history
```
