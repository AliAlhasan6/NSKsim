# W5b · Runtime compatibility and admission readiness

**Stop for independent ChatGPT Work review.** On main at parent
`c320d0545d635c0c2ff3113b046d3263788318b0`, the sandbox denies the worker's
first packet send. Separately, W1 can miss a contradictory Transport binding.
The historical data support neither a new runtime qualification nor host
admission. No accepted implementation was changed.

B2 stays frozen. B3 stays paused at 4/15 with room 74 K0–K3 complete,
both K4 failures standing (55 and 4 crossings), and room 105 unstarted.
Acquisition 03 has four R10 crossings in two episodes. Timing 04 stopped
before recording with zero registered exposure and no R10 verdict.
`authorization=BLOCK`, `launch_eligible=False`, `execution=NOT_STARTED`.

## Worker failure isolated

[Diagnostic](w5b_ipc.py) uses the unchanged [Pool and Worker](comparison_workers.py)
and [synthetic Source](test_comparison.py). A separate disposable caller
per case confines the subreaper flag and Python call/exception tracing.
No production reader, substitute transport or relaxed safeguard is involved.
The trace prints stage and exception locally even when the error packet fails.

| Stage | Sandbox finding |
|---|---|
| Startup | 2 MiB anonymous mapping, Unix SOCK_SEQPACKET pair and fork succeeded. The worker closed the parent end, reset ALRM, called setsid and registered PR_SET_PDEATHSIG with SIGKILL. |
| Continuity and resources | The parent PID check passed. The child reached serve after applying RLIMIT_AS. A separate minimal child observed the soft/hard pair change from (−1, −1) to (536870912, −1) and reproduced the same send error. |
| Readiness | Synthetic Collector construction and CPU snapshot succeeded. At serve line 52, send line 39 raised `PermissionError: [Errno 1] Operation not permitted` from `channel.send(packet)` on ready. |
| Error propagation | The handler at line 108 tried to send failed on the same socket. It also got EPERM at line 39. The finally path exited 2. Parent control received EOF at line 46 and raised `Stop: worker_exit` before the two-second timeout. |
| Shutdown | All four traced workers had ready/stopped CPU None, forced=True, reaped=True and one wait4 exit 2 each. Forced records the cleanup branch after failed startup. The waits show normal exit code 2. |
| Subreaper | PR_SET_CHILD_SUBREAPER succeeded in the fourth caller. Its frequent worker failed at the same send. No stalled operation ran and no query descendant was created. |

Frequent, expensive, full and frequent under the subreaper each gave the
same result. The parent reaped all four callers with exit 1. No dispatch,
collection, digest round trip, ordinary stop acknowledgement or descendant
adoption was demonstrated here. The virtual comparisons exercise logic
only. [W3b.4a](W3b4a.md) records five successful ordinary-user IPC tests.
The sealed W3b.4b history separately shows 27 reaped workers with exit 0.

**Classification.** Permission denial on this sandbox's existing packet
send is confirmed. No failing fork, memory limit, interpreter import or
worker protocol defect explains this startup failure. The specific enforcing
rule and behavior in a future target context remain unverified. Failure
reporting depends on the failed channel, which explains the generic EOF.
Keep the isolation contract intact. Do not retry elsewhere as part of W5b.

The five original IPC outcomes were as follows.

* `test_crash_and_eof`, `test_frozen_round_trip_and_walk`, `test_round_trip`
  and `test_transport_detects_corrupt_payload` errored at pool open with
  `Stop: worker_exit`. The intended crash, walk, round trip and corruption
  checks were unreachable.
* `test_stalled_query_with_descendant` failed at line 680 with
  `AssertionError: 256 != 0`. The fixture catches BaseException and exits
  1, producing raw wait status 256. The subreaper trace localizes the
  equivalent startup failure before dispatch.

## Runtime evidence and limits

Paths A, B, P, Q and T below share `experiments/logs/b3test/` and mean
`b3test_room74_k4_timing_03_evidence`,
`b3test_room74_k4_timing_04_evidence`, `room74_k4_preflight_2f6b908`,
`room74_k4_boundary_5778167` and `room74_k4_timing_b2d77ba/build`.
[Tests](test_w5b.py) use W2's pinned input lists and read named historical
files only. No installed file or running process was sampled for this matrix.

Work reports a qualified static post-upgrade pass, 523 matched registered
versions and a changed Python shared library. I found no separate post-upgrade
old/new Python fingerprint report in the checkout. The following reconstruction
separates that supplied result from the dated, independently checkable records.
The older upgrade in `docs/specs/SPEC_b3_step2.md` §1.11 is a different
comparison.

* `P/host-before.log`, `B/live.log` and the sealed
  `experiments/logs/b3/package_versions.tsv` agree on
  `83dd75568f4093b441cc41d9531556b45d7ba0fc7fe58958b8fbe8ef507e6a95`.
  All 523 distinct names match B/holds.txt after amd64 normalization.
  No libpython package is in that list. Separate P evidence includes
  libzmq5 and libzmq3-dev 4.3.5-1build2 and ros-gz-bridge 1.0.25.
* `P/loader.json` holds exact paths, SHA-256 and GNU build IDs.
  `Q/proof/build/diagnostic.json` independently agrees on the passive
  executable and bridge. W5b matched all 12 recorded object entries in
  `B/live-gate.json` to P and checked the three saved maps for the
  corresponding paths, device and inode, including common objects using
  the shared role's identities. These are historical selections.
* `B/sim.maps.txt` lines 1215–1219 contain five segments of one
  `libpython3.12.so.1.0` (103:02, inode 6685193). Neither saved bridge map
  contains this family. B's gate did not fingerprint this DSO. A map
  pathname or old inode cannot establish old bytes, current ABI or actual
  symbol resolution. The simulator executable is Ruby, distinct from this
  mapped dependency and from the Python supervisor.

| Expected family and GNU build ID | Static coverage | Evidence still needed |
|---|---|---|
| Ruby 3.2 `f2fe6a48de305d95556cd3adf8bd223e822bbefb` | W2 pins interpreter and gz script, checks env-ruby shebang, link and B executable path. Ruby hash is a W2 pin. | Actual PATH resolution and executable mapping under W1, plus separate libpython evidence |
| T core 8.15.0 `cab38b1aa43b84962cceda1656a2e6b1ecdbc1b4`, PosePublisher `5dc2e6b9d3f9e2f40707cd5e5a316c51dd495db6` | W2 checks T/diagnostic.json, selected ELFs and plugin alias | Actual SystemLoader choice, no co-installed shadow or second family |
| Q passive parameter_bridge `2b3e38b85b08b00f4ccd9eda903a3bf3b53099cb`, bridge `237feb43bcede7c0f942166f03b51f03abf655b4` | W2 checks passive link log, receiver, wrapped archive, service and four factories, 10 ms source, no witness/pilot/control flags | W1 shared role, exact 26 routes, selected pair and binding continuity. A's older provider is not this build. |
| Jazzy clock parameter_bridge `15672d7711b5777c6a23702b4d1fd706310b1fbf`, T bridge `8c05845a76fac07e55fb7c820176165d85fa24bb` | W2 route, remap, parameter prefix and separate selection | Actual generated parameter path, role isolation and mappings |
| Common probe `bc809d3be8ecd6a87c939133cb6556eaf2daddbd`, Transport 13.6.0 `2ac63943f659be6b650cee13fdf61d1f85101cbe`, Msgs 10.4.0 `3c7685d73020694285b4c6c959aa72b1045cc0d7`, libzmq.so.5.2.5 `5bd692c87d80f4fe1abf235b7f0e188662506417` | W2 checks static search and exact ELF identities. W1 requires all four in each role. | Actual maps and providers. A mapped dynamic ZeroMQ library alone cannot show where Transport calls bind. |
| Changed Python DSO and consumers | Outside W1 family set and W2 selected objects | Obtain trusted before/after package and build identities where available. Pin candidate path, digest, build ID, SONAME, ABI, needed symbols/versions and consuming extensions. Resolve under intended environment, check imports/initialization and actual target maps, duplicate or deleted objects and loader errors. Missing historical identity limits equivalence claims. |

[W2](static_inputs.py) checks first named matches and sibling SONAME links,
including multiarch fallback. [Review plan](review_plan.py) checks inherited
controls and installed launch copies, the private prefix's Jazzy vendor
share and T overlay plugin directory before vendor fallback. Start with
Jazzy then repository-root install, never `ros2_ws/install`. Compare the
full sourced LD base from A/loader-env.json after removing its T overlay.
Prepend T overlay for simulation and Q proof build before that for the
shared child only. Keep the dedicated clock separate. Verify prefix filter,
SERVICE_DIR, loader logging and absence of injection, controls, preload
or audit overrides. Verify the separate extfix install root and
`slam_toolbox/lib/libtoolbox_common.so` against P/host-before.log digest
`f7171cb029990f756b37792a06f51e6f9b03d39baf659750bde9598fa025acb7`.
Environment checks alone cannot prove loader cache, hardware variants,
actual overlay use or effective domain, middleware and discovery agreement.

[W1](writers.py) requires runtime ownership, direct parent, token, births,
argv, environment, launch pipe peers, receiver descriptor, thread and
file continuity. It compares unique mapped family paths, device and inode,
fingerprints at identification and file stamps thereafter. It cannot
establish unseen DSOs, events between checks, native waits or final custody.
No evidence here supports a rebuild or rollback.

## Mixed loader records

[W1 parser](writer_proc.py) in lines 79–98 first requires both marker strings,
then considers only the source after the **first** binding marker. Only a
selected line reaches fullmatch, PID, strictly resolved source and provider
checks. The final set must include zmq_ctx_new, zmq_poll, zmq_socket and
zmq_msg_recv. File-level checks separately retain inode, size, ctime,
stable reads and previous symbols. These cannot recover a skipped reference.

A/bindings.28172 line 58130 contains a libc read binding followed by
Transport zmq_getsockopt and a trailing GLIBC_2.2.5 suffix. The exact bytes
were skipped behind a synthetic complete required set. For the full-file
W1 replay only the source filename was relocated to a temporary regular
file to avoid resolving installed objects. **14** symbols survived.
[W5a](w5a.py) found **15** distinct references on original bytes, all 13
gate references plus zmq_msg_init_data and zmq_msg_send. The only irregular
reference was line 58130. Its visible PID and provider agree. No historical
provider contradiction is established.

| Fixture | W1 result |
|---|---|
| Complete required records, repeated identical symbol | Accepted, deduplicated |
| Missing required symbol, even if its sole occurrence is hidden | Rejected |
| Visible wrong PID, alternate resolved Transport file or conflicting provider on duplicate | Rejected |
| Two bindings with relevant source first, or noise before a relevant first binding | Rejected by whole-line grammar |
| Unrelated binding then wrong PID or provider for an already present symbol | **Accepted silently**. W5a detects both contradictions. |
| Final relevant record cut before closing quote | Rejected if the zmq_ marker is present. W5a can omit the fragment. |
| Cut before zmq_ or complete syntax without final newline | Skipped or accepted respectively with required set already present |

**Defect E.** A hidden contradictory binding can evade W1. W5a searches
for recognizable fragments and flags irregular lines. It provides no
complete framing or independent resolved-source proof and cannot replace
W1. For separate review, I recommend identifying *every*
potential Transport record before discarding unrelated text. Reject mixed,
malformed or ambiguous relevant lines and incomplete terminal records.
An unfinished live suffix must withhold qualification until conclusively
framed. Retain raw bytes, file continuity, required set and every per-record
identity check, including duplicates. If mixed output must be supported,
require unambiguous producer framing before accepting it. W2 pins
writer_proc.py, so any future correction also needs a reviewed pin and
artifact refresh. No parser or policy change in W5b.

## Recorder contract for review

Use [W5a](W5a.md) as the measurement record. No bag was reopened for
extraction. The archive had 59,046 physical log-time reversals across
681,551 relevant messages and 10,292 after K4 filtering. Stable receive sorting of physical
records reproduced native traversal. All 476,430 NPZ triples
matched. There were no receive ties. Preserve physical offsets and
per-message transform indices alongside integer log, publish and sim ns.
Use validated receive order for registered health. For ties retain physical
order and compare native reader behavior explicitly. Withhold affected
order-dependent conclusions if ordering cannot be validated. Never invent
a simulation stamp for Twist or sort TF arrivals by header time.

| Question | Minimum additional evidence |
|---|---|
| Origin, clock, resolution and fallback | Bind recorder, rosbag2 transport/storage-mcap and actual RMW/DDS builds and options to the exact implementation assigning send/receive timestamps. Trace source timestamp, receive timestamp and serialized MCAP fields on the same uniquely identified messages. Check epoch versus monotonic or sim domains, effective resolution, rounding and missing/zero source paths with an existing witness or controlled fixture. Retain UNKNOWN for unobserved branches. |
| Relationship to E/B/P | P in `bridge.patch` precedes ROS publish. Compare exact simulation keys under valid `verify.Calibration.wall` brackets, with epoch comparability established separately. Strictly after upper bound proves numeric order, before lower contradicts it, overlap including endpoints remains unresolved. Separate missing, ambiguous and unbounded keys. No direct TF or Twist tap. |
| Real TF multiplicity | The 03 bag has 135,818 empty and 367,747 singleton TF messages. Obtain a genuine recorder-produced multi-element example with mixed frames and verify all elements and original order against two readers. Include repeated K4 keys and equal receive times. A synthetic decoder test alone cannot validate recording. |
| Full run versus exposure | Preserve 29 early poses without TF, all tail losses, the two incomplete shutdown joins and pose-P footer loss. Require explicit cutoff, pending work, drain, joins, shared final P then B brackets, loss counts, service callbacks/sampler, native waits and recorder flush before asserting full-run completeness. |

All selected publications were positive and before receipt. Among the
120,001 registered clocks and 24,000 poses, only 1,309 and 1,194 respectively
were provably after all three calibrated taps under the comparison model.
At each crossing both P bounds overlap the corresponding field. No numeric
contradiction was found. W4c.1's synthetic publication rule remains unchanged
and has no automatic production applicability.

Preserve independently measurable R10 using `docs/specs/SPEC_b3.md` §4,
`docs/specs/SPEC_b3_step2.md` §1.3 and registered health. The first active command
anchors the last clock at or before it. The inclusive 37.76–1237.76 s
window retains pre-window newest TF, interpolates clock at arrival and
applies strict age > 0.2 s. The 24,000 arrivals include four crossings
and 24,000 unique six-tap plus R/D joins. The 97.54052874853523% minimum
R→D share of pose E→B does not explain the physical mechanism or apportion
R10 age.

## Exact historical admission gaps

[Admission](admission.py) and [host interpretation](admission_host.py)
were replayed with the final D publications from the sealed
`experiments/logs/w3b-comparison-host01/` bundles. Same historical inputs
as [test_admission_history](test_admission_history.py), including absent
review, snapshot boot, entry boot and independent operation. All four have
technical and operation binding UNKNOWN, no BLOCK rows, 30 mandatory PASS,
62 common mandatory UNKNOWN and the following additional mandatory
`writer.counter.<pid>.<scheduled_ns>` UNKNOWN rows. The new test prints
every full key and each common name. No identity below is a current PID claim.

| Window | Total mandatory UNKNOWN | Additional counters | Final readable / listed | Available bytes | Daily / upgrade timer lead, s rounded |
|---|---:|---:|---:|---:|---:|
| 1-D | 73 | 11 | 128 / 305 | 24137633792 | 3714 / 25285 |
| 2-D | 68 | 6 | 128 / 305 | 24132608000 | 3564 / 25135 |
| 3-D | 71 | 9 | 125 / 301 | 24129941504 | 3504 / 25075 |
| 4-D | 72 | 10 | 125 / 298 | 24129527808 | 3414 / 24985 |

Classes give the primary dependency. A means resolved for the historical
comparison only, B needs current independent observation, C needs a Work
decision, D needs controlled runtime evidence and E denotes a demonstrated
implementation defect. A policy decision alone supplies no observations.
Braces expand each named alternative. Roots means bag, trace, report,
evidence and scratch.

| Class | Exact mandatory rows | Finding or required action |
|---|---|---|
| A | `policy`, `window.binding`, `snapshot.binding`, `interval`, `continuity`, `wall_clock`, `pending` | Historical binding consistency, ordered epochs and no pending work. Replay assumes epoch reliability. Recheck uncertainty, regressions and observation lifetime at decision time. |
| A | `host.{boot_reference,namespace_reference,contradiction,observer_ns,nspid,mount,pid1,journal,identities,markers}` | Reference and visible scope checks passed. PID 1 systemd marker is distinct from its namespace link. |
| A | `fresh.{visibility,filesystem,locks,database,inventory,units}`, `apt-daily.timer`, `apt-daily-upgrade.timer` | Components usable at final publication, both deadlines future. No guarantee about between-poll events or future elapse. |
| A | `storage.{identity,locked,prelaunch,active,teardown}` | Historical phase comparisons passed on available bytes. No locks were held by this replay. |
| B | `revision.format`, `diagnostic`, `review_sha256`, `manifest_sha256`, `destinations.distinct` | Independent revision, fresh non-corpus name, roots, expected digests and valid bound interval. |
| B | `review.{reconstruction,digest,canonical,schema,review_only,scope,branch,revision,run,manifest_sha256,no_attempt}`, `review.<root>` for all five roots, `manifest.{inputs,digest,packages}` | Independently retain W2 bytes outside destinations and reconstruct for the exact revision. Compare canonical 68-input manifest, package pin and all cross-bindings. Keep review_only true. |
| B | `repository.{branch,revision}`, `tracked_clean`, `index_clean`, `inputs_match_head`, `install_matches`, `packages.{installed,inventory,holds}` | Reconfirm main, exact HEAD and file equality, installed copies, fresh 523-version digest and holds under the reviewed binding. |
| B | `overlay.{root,library,digest}`, `environment.ld`, `jazzy_root_install`, `controls_clean`, `discovery_matches` | Compare complete sourced search paths and supervisor/role settings with a Work-approved discovery baseline. Verify effective runtime selection separately. |
| B | `runtime_unused`, `conflicts_absent`, `batch_free`, `runner_free`, `parents_safe`, `marker_unused`, `absent.<root>` for all five roots | Independent conflict scope, unused runtime and marker, safe local parents, absence including dangling links. Actual lock exclusion and retained ownership require separately authorized reservation. |
| B | `host.{entry_boot,observed_boot,same_boot,init_ns}` | Trusted current boot and namespace, entry and decision agreement. All final PID 1 links were denied. Denial remains UNKNOWN. Any alternative negative-scope proof needs Work approval. |
| C | `maintenance`, `maintenance.coverage` | All four report init_ns, unverified_resident and ambiguous_marker:unattended-upgr. Approve helper identity and acceptable host scope, then obtain independent observations. |
| C | `apt-daily.timer.horizon`, `apt-daily-upgrade.timer.horizon` | No overhead bound. Approve defensible bounds and an overlap policy before comparing fresh deadlines. |
| C | `writers.review`, all 36 `writer.counter.*` rows above | Define relevance and sufficient partial-visibility proof. Independently classify each active delta by PID and birth over the interval. |
| B | `storage.allocations` | All four have incomplete_walk. Obtain complete aligned owned allocation endpoints on the intended filesystem. |
| D | `runtime_compatible` | Requires loaded comparisons above. Static and historical passes cannot fill this row. |
| E | No D assessment row is proven erroneous | W1's skipped mixed record is a separate defect in the later writer evidence path. Fix and independently review before relying on that path. |

Supplementary rows are distinct. `fresh.devices`, `writers.process` and
`storage.{available,partition,disk}` passed. `host.{counter_coverage,counter_reads,between_polls}`
remain UNKNOWN. Across all D expensive inventories 2,152 of 5,138 counters
were readable. A visible process set does not establish host-wide absence.
A relevant external writer blocks. Unclassified activity stays UNKNOWN.
There is no approved arbitrary quiet period or competing-writer byte cutoff.

* [Candidate policy](candidate_policy.py) needs two compatible expensive
  observations of the same active/running MainPID, activation and bracketed
  birth, PID 1 parent, allowlisted marker, unit membership, trusted effective
  unit including overrides, pinned executable/interpreter and script, exact
  shutdown-wait invocation and sanitized proof. Denial leaves uncertainty.
  Exempt only the verified helper. Preserve apt service activity, held locks
  even with unknown owner, and database changes as independent positives.
  No package transaction can be inferred from the resident alone.
* Timer clearance requires reliable epoch and strictly more remaining time
  than 2,352,666,666,667 ns nominal waits plus independently bounded
  overhead. The 385 s teardown waits are already included. Bound preparation,
  launch checks, polling overshoot, clock uncertainty, stalled I/O, additional
  teardown and finalization separately. A deadline alone supplies no bound.
* Require complete diagnostic, observer and other-owned walks with stable
  generations, deduplicated inode allocations and aligned free-space samples.
  Keep signed residuals separate from process and device counters. The
  historical 116 paired D fixture intervals do not supply diagnostic walks.
  Timing 04's 2,140,631,040 B unmatched decline remains unattributed.
  Preserve 10,000,000,000 B floor, inclusive active stop 11,931,423,488 B,
  launch minimum 13,683,266,304 B and advisory 17,179,869,184 B.

## Minimum W5c proposal for Work

No stage below is authorized or implemented. Stop at the first missing
prerequisite for a dependent conclusion. Preserve negative results and
partial evidence. No new calibration or full historical replay is needed.

1. **Before runtime.** Work should decide the strict mixed-record correction
   and review it as a bounded offline change. Approve the Python and
   discovery baselines, trusted reviewer, policy and collector dependency
   pins, authority, evidence lifetime and independent receipt custody.
   Resolve the meaning of denied PID 1 and partial I/O, resident proof,
   timer/overhead bounds, writer relevance and residual evidence. Where
   proof remains inaccessible retain UNKNOWN. Do not spend a run to answer
   a policy question.
2. **Separately authorized read-only observation.** Obtain a current,
   independent boot/namespace and scoped maintenance, timer, clock,
   ownership and storage assessment. Verify revision, retained and rebuilt
   W2 review, package/install and sourced environment against that binding.
   Use bounded compatible endpoints and the existing freshness limits.
   No ROS graph, lock acquisition or production output roots. Retaining
   observations needs an agreed independent evidence location. Stop on
   conflicting identity, coverage gap, unreliable time, relevant activity,
   missed deadline or insufficient space.
3. **Isolated non-simulation qualification, separate permission and fresh
   private evidence.** Only if the target worker context lacks equivalent
   evidence, require the five unchanged synthetic IPC cases in that
   specifically approved context. Preserve the existing packet, resource,
   isolation, timeout and wait contract. No sandbox workaround. Check
   candidate Python and required native consumers with a short isolated
   load/import and resolution witness using the reviewed environment.
   Retain build identities, maps of owned helpers only, resolution errors
   and waits. A loader-only check cannot establish a simulator's loading.
   Bound duration, child count, memory and log bytes in advance. Stop on
   denial, unexpected provider, shadowing, error, timeout or unreaped child.
4. **Only for remaining runtime questions, separately authorize each
   ROS/Gazebo-dependent witness.** Prefer existing matching evidence.
   If absent, use one isolated passive prefix and clock check with bounded
   synthetic traffic for actual routes, loader bindings, service/receiver
   coverage and shutdown. A minimal Gazebo plugin witness can check
   discovery and Python only if it exercises the actual consumer. Require
   target-role evidence later for any unexercised loading path. For recorder
   gaps prefer an existing traceable bag, otherwise propose a short isolated
   recorder fixture with known timestamp inputs and mixed TF. Keep graph and
   partition isolated, fresh evidence roots, bounded traffic and storage,
   native waits, final digests and independent receipts. Stop at ambiguity,
   conflicting mappings, invalid coverage, lost records, drain failure or
   a resource boundary. Retain computable R10 independently. No room run
   or corpus retry is needed for these isolated questions.
5. **Production-only boundary.** No production locks for detached offline
   checks. Any actual production reservation, contention-sensitive publisher
   or writer identification on the rig, or diagnostic dispatch needs a
   separate decision and one-use authority. Require batch then runner
   exclusive locks, retained descriptors, under-lock revalidation, five
   fresh destinations, durable consumption, guarded producer creation,
   continuous checks, shutdown monitoring and reverse release. The
   [reservation](reservation.py) and [wrapper](wrapper.py) are synthetic.
   Neither a W2 review artifact nor a historical approval provides a
   production adapter. Full execution remains outside this proposal.

## Reproduction and counts

From the repository root with the existing venv, verify the historical
lists and replay the four D assessments read-only.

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
windows=c.verify(c.HOST,DIGEST,'linux')['windows']
assert len(windows)==16 and sum(w['condition']=='D' for w in windows)==4
print(len(windows), 'verified windows, four D')
PY
venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.supervisor.test_admission_history
```

Offline regressions use synthetic providers and sealed files.

```bash
set -e
s=experiments/diagnostics/k4_timing/supervisor
PYTHONPATH=. venv/bin/python -B "$s/test_comparison.py" Equivalence Failure Registered Safeguards
PYTHONPATH=. venv/bin/python -B "$s/test_writers.py"
venv/bin/python -B -m unittest "$s/test_admission.py" "$s/test_candidate.py" "$s/test_w5a.py"
venv/bin/python -B -m unittest "$s/test_w5b.py"
```

Run these two diagnostics **only inside the authorized sandbox**, separately.
Each returned status 1 here. Preserve the exceptions and wait records.

```bash
PYTHONPATH=. venv/bin/python -B experiments/diagnostics/k4_timing/supervisor/test_comparison.py -v IPC
venv/bin/python -B -m experiments.diagnostics.k4_timing.supervisor.w5b_ipc
```

* **265 passed** across W5b 12, W5a 10, W1 57, candidate 71,
  admission 77, admission history 2 and deterministic comparison 36.
* **IPC 0 passed, 1 failed, 4 errored**. Overall 270 distinct unittest
  cases, 0 skipped and 0 unattempted. Five intended IPC behaviors were
  unavailable under the sandbox and are already counted in the five unsuccessful cases.
  No other cases were unavailable. Four diagnostic traces are outside those totals.
* **1,501/1,501** historical entries matched (887 + 307 + 307).
  Calibration SHA-256 `1ef330dc5f0447a367a5fd5983726babe9aa09003985853487ade6c32a6267b0`
  and comparison SHA-256 `f441362818d4e31801e1dd559c3aa80839461ff081f6ed2a883981a80d04ce35`
  matched. All 16 windows verified. All four D assessments remain UNKNOWN
  and ineligible.

Stop after W5b for independent Work review. No W5c or W6 execution.
