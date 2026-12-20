# W5a · Acquisition 03 recorder and timing evidence

On main, starting at `360a17c40448e8dabf3f33e17f6f2e257fb41495`, the sealed
MCAP independently reproduces **4 crossings in 24,000 arrivals**, across two
episodes. At each crossing at least **97.54%** of the pose E→B interval
elapsed between complete-message availability and read completion. The
physical cause remains unresolved. At all four stamps the clock and pose
publication times overlap their respective calibrated P intervals.

This is a non-corpus diagnostic. B2 stays frozen and B3 paused at 4/15.
Room 74 K0–K3 stand, as do the K4 failures with 55 and 4 crossings.
Timing 04 has zero exposure and no R10 verdict. Room 105 has not started.
`authorization=BLOCK`, `launch_eligible=False`, `execution=NOT_STARTED`.

## Identity and method

All historical paths below use `L=experiments/logs/b3test`,
`N=b3test_room74_k4_timing_03`, `A=$L/${N}_evidence` and `T=$L/traces/$N`.
The saved `$A/RESULTS.md`, `acquisition.json`, `processes.json` and
`record.log` describe one launch from
`7965251052cf4c0b99f165e8c9646e10f59ee309`, room 74, seed 0, five robots,
K4 exploring with truth odometry. The launch permission was spent.
The audit checks both pinned manifests before measurement access. These
are checkout integrity checks, without independent custody authentication.

| Path | SHA-256 |
|---|---|
| `$A/SHA256SUMS` (124) | `c31d52009f3c426292e794d8a7da55c299e5a2a337d4e98ae216cb9210acc67d` |
| `$A/inputs.sha256` (32) | `9f2de6656d75588c9499b91ebb6df8af091b8b5140b527154cf64f19010a15ec` |
| `$L/$N/${N}_0.mcap` | `b34a96d662831664a02e50e0cc13d705039eec1368eb56abe594ea7fa69ec307` |
| `$L/$N/metadata.yaml` | `4ce7b4e4e5dddd0f86853a65e10c76d9a8a814502a737df590378d206567699b` |
| `$A/$N.npz` | `c1b2fa9169bfa85860dc0ffd03fd043535fe98df52d1cb450cba977830dc6c2d` |
| `$T.report.json` | `81858b7e2bdebf54274df1199b13e5511fb0a48f71dfb50bdf5f1cbae9c06e5d` |

One 785,580,296-byte ROS 2 MCAP, header library `libmcap 1.3.1`, Jazzy
metadata v9, 904 uncompressed chunks, 11 ros2msg schemas, 28 CDR topics,
1,844,751 messages. Log times span 1797370383706947191–1797371773996845794
ns (duration 1390289898603 ns). All channel counts agree between physical
records, summary and YAML. The command prints all definitions by topic,
type, encoding and count. The four selected channels are below.

[Recorder audit](w5a_recorder.py) uses rosbags 0.11.3 for the MCAP summary
and Jazzy type store. It reads uncompressed chunks in file-offset order,
checks lengths and counts every message. It skips unrelated bodies and
decodes selected little-endian CDR in full, including every TF element.
The largest chunk is 1,364,411 bytes. The fixed audit limits chunks to
under 2 MiB, retains timestamp rows and selected payload hashes in memory,
and produces stdout only. There is no output directory or playback.
The historical scripts including `extract.py`, `analyze.py`, `audit.py`,
`receiver_audit.py` and `crosscheck.py` were read as data only. The saved
extractor also used rosbags indexing but used byte offsets for most CDR.

### Traversal and exact triples

| Topic | Type | Messages | NPZ rows |
|---|---|---:|---:|
| /clock | rosgraph_msgs/msg/Clock | 135598 | 135598 |
| /model/robot_4/pose | geometry_msgs/msg/PoseStamped | 27159 | 27159 |
| /tf | tf2_msgs/msg/TFMessage | 503565 | 27130 tf4, 67898 each tf0–tf3 |
| /robot_4/cmd_vel | geometry_msgs/msg/Twist | 15229 | 14951 |

* Across 681,551 selected messages, physical order has 59,046 adjacent
  log-time reversals and zero ties. All /tf alone has 6,538 reversals.
  With only the exact `robot_4/odom` → `robot_4/base_footprint` pair from
  /tf, 205,116 messages remain across the four topics. There are 10,292
  reversals and 20,834 positions change under stable receive sorting.
  Within each extracted series and all commands there are zero reversals
  or ties. Stable sorting preserves tie order in tests. No empirical
  tie-breaking rule can be inferred for this reader.
* The independent `rosbag2_py.SequentialReader` default filtered traversal
  matches the stable order on **681,551/681,551** topic, integer log time
  and SHA-256 payload comparisons. Its `read_next` triple lacks publication
  time. The raw MCAP Message header supplies both integer times.
* TF has 135,818 empty and 367,747 single-transform messages. Multiple
  transforms were tested synthetically only. The 29 unmatched pose stamps
  run from 18.550 through 19.950 sim s before TF begins at 20.000.
  Every K4 TF has a pose. Both end at 1376.450. Clock spans 20.500–1376.470.
* All **476,430** integer (log, simulation, publication) ns triples across
  all eight stable NPZ arrays agree. Each has zero mismatches, missing,
  extra, duplicate or reordered rows. Twist has no header. The NPZ uses
  zero in that slot and excludes 278 idle commands. All commands enter
  the raw threshold and publication checks.

## Publication time

The sealed `experiments/logs/b3/package_versions.tsv` lists Jazzy rosbag2,
transport, storage-mcap and mcap-vendor 0.26.11 and rmw-fastrtps-cpp 8.4.5.
The sealed `experiments/slam/record_run.sh` invokes ordinary ros2 bag record.
Neither the inventory nor the MCAP header identifies the actual per-message
middleware clock, source of the timestamp, its precision, or whether a
fallback occurred. The archive lacks a source-to-storage timestamp trace.
The following differences use recorded numbers only.

Every row below has **zero** zero publications, equal publication/log times,
publications after log, and repeated publication times. Delays are log
minus publication in ns, using sorted index floor((n−1)q). Reversals
compare adjacent publications in stable log order. All /tf has 2,543
publication reversals in physical order.

| Series | n | Min | p50 | p90 | p99 | Max | Reversals |
|---|---:|---:|---:|---:|---:|---:|---:|
| Clock | 135598 | 17020 | 659654 | 2717289 | 6860268 | 333264662 | 0 |
| Pose | 27159 | 12192 | 532151 | 2530230 | 6400341 | 331114841 | 0 |
| All /tf | 503565 | 9085 | 597460 | 2568581 | 6478786 | 1422357079 | 8723 |
| K4 TF | 27130 | 49706 | 858570 | 3454908 | 8496503 | 1065898820 | 0 |
| All Twist | 15229 | 28106 | 607688 | 2804339 | 6996817 | 20916898 | 0 |
| Active Twist | 14951 | 28106 | 611053 | 2811305 | 7047666 | 20916898 | 0 |

[Correspondence](w5a.py) matches exact integer sim keys in a single epoch.
Assuming comparable epoch ns, a field strictly above the
`verify.Calibration.wall` upper bound proves numeric order under its
1,000 ppm model. Below the lower bound contradicts that order. Inside or
on either endpoint is inconclusive. The table gives **after / overlap**.
All comparisons have zero contradictions, unavailable bounds or missing
source keys in the recorder-to-tap direction. TF uses the upstream pose
taps because `ros2_ws/src/nsk_swarm/nsk_swarm/truth_odom_tf.py` preserves
the pose header. Neither TF nor Twist has direct taps. All 15,229 Twist
messages lack a simulation key. Unrelated transforms have no K4 mapping.

| Series | Pub vs E | Pub vs B | Pub vs P | Pub after all three | Log vs P |
|---|---:|---:|---:|---:|---:|
| Clock full | 123032 / 12566 | 1982 / 133616 | 1658 / 133940 | 1451 | 108937 / 26661 |
| Clock registered | 109641 / 10360 | 1762 / 118239 | 1468 / 118533 | 1309 | 96636 / 23365 |
| Pose full | 26511 / 648 | 1410 / 25749 | 1371 / 25788 | 1348 | 19084 / 8075 |
| Pose registered | 23454 / 546 | 1247 / 22753 | 1210 / 22790 | 1194 | 17013 / 6987 |
| TF4 full | 27130 / 0 | 26833 / 297 | 26826 / 304 | 26826 | 27121 / 9 |
| TF4 registered | 24000 / 0 | 23753 / 247 | 23747 / 253 | 23747 | 23995 / 5 |

Every TF4 publication exceeds its matching pose publication. At all four
crossings clock and pose publication exceed E and overlap B and P. TF4
publication exceeds all pose bounds. Below, all deltas are ns. The command
is nearest by log time only, with signed offset from TF log and its own lag.

| Sim s | Clock / pose / TF lag | Clock pub − P | Pose pub − P | TF pub − pose pub | Cmd offset / lag |
|---|---|---|---|---:|---|
| 427.800 | 1700304 / 1270858 / 4343718 | [−8969,16543] | [−193681,201208] | 12858089 | −59234578 / 2871095 |
| 427.850 | 585244 / 2331609 / 3030503 | [−50023,56471] | [−107157,114562] | 11920272 | 38467489 / 88055 |
| 427.900 | 4896390 / 2512833 / 657036 | [−100515,108351] | [−80983,81602] | 16611942 | 6585539 / 88055 |
| 430.200 | 1818238 / 785687 / 4759329 | [−309725,316571] | [−509145,510092] | 5968774 | 15069355 / 8178927 |

## Registered window and R10

Following `docs/specs/SPEC_b3.md` §4 and `SPEC_b3_step2.md` §1.3,
the goal-based stop schedule is distinct from the analysis anchor.
[W4c window](w4c_window.py) calls the registered health functions. The
first command with |linear x| or |angular z| strictly above 0.001 is
(0, −0.16) at log 1797370407341641278 ns. The latest clock at or before
it is 37.760 s at 1797370407332276399 ns. First clock reaching 1237.760 s
is at 1797371634674570206 ns. Inclusive duration is 1200 sim s.

| Stream | Before | Registered | After | Step |
|---|---:|---:|---:|---:|
| Clock | 1726 | 120001 | 13871 | 10 ms |
| Pose | 385 | 24000 | 2774 | 50 ms |
| K4 TF | 356 | 24000 | 2774 | 50 ms |

Every registered grid key occurs once in order. The first TF at 37.800
uses the previous newest at 37.750 from outside the window. For each
incoming TF stamp in the window, `verify.r10` calls
`experiments/analysis/run_health.py`'s `rig_timeliness` with the full
series. Linear interpolation of clock values at TF receipt precedes
subtraction of the previous maximum stamp and update of that maximum.
The gate from `experiments/nav/nav2_robot4.yaml` line 358 is strictly
age > 0.2 s, in the registered floating-point arithmetic. The first
crossing depends on interpolation. Its left bracket alone gives 200 ms.

| Episode | Incoming ns | Previous newest ns | Clock bracket sim s | Age sim ms |
|---|---:|---:|---|---:|
| 1 | 427800000000 | 427750000000 | 427.95–427.96 | 202.04867106446045 |
| 1 | 427850000000 | 427800000000 | 428.03–428.04 | 232.0509913770934 |
| 1 | 427900000000 | 427850000000 | 428.06–428.07 | 217.67839026034608 |
| 2 | 430200000000 | 430150000000 | 430.36–430.37 | 214.60496248295158 |

All 24,000 arrival records match the independent rosbag2/rclpy read via
`verify.read_bag` and the corresponding fields in `$A/arrivals.csv`.
All four crossings and adjacent clocks match `$T.report.json`. The two
read paths share the registered math. The results match Work's independent
NPZ reference. C1–C4 PASS is historical evidence from `$A/bag_check.log`.
W5a did not repeat unrelated health checks.

## Trace and receiver evidence

`verify.read_writer` checks identity, sequence, monotonic ordering and
footers. The exact-key join rejects duplicates and stamp reversals.
Every writer has zero calibration loss, detected steps and unbounded
saved events. Within the registered window, no missing, duplicated,
ambiguous or reversed joins occur, including the clock-only keys.

| Writer | PID | Saved / attempted | Before / registered / after | Calibration pairs |
|---|---:|---:|---:|---:|
| Clock E | 27989 | 139145 / 139145 | 3775 / 120001 / 15369 | 1420 |
| Clock B | 27991 | 139141 / 139141 | 3775 / 120001 / 15365 | 1421 |
| Clock P | 27991 | 139141 / 139141 | 3775 / 120001 / 15365 | 1421 |
| Pose E | 27989 | 27829 / 27829 | 755 / 24000 / 3074 | 1394 |
| Pose B | 28172 | 27828 / 27828 | 755 / 24000 / 3073 | 1390 |
| Pose P | 28172 | 27827 / 27828 | 755 / 24000 / 3072 | 1390 |

The passive `$A/receiver/receiver-28172.csv` has 27,829 R and 27,829 D,
one K4 member per flush, 55,658 attempts, zero loss, and 1,467,967 other
messages counted. R is the complete-message flush bracket on I/O TID
28210, D the completed read on TID 28211. Both match `receiver-gate.json`.
E precedes Gazebo publish, B marks typed callback entry, and P precedes
the ROS publish call per `bridge.patch`. No TID is recorded at B or P.
For this single-member case, cap R high at D. The 97 registered overlaps
give zero lower R→D bounds. None occurs at a crossing.

For 27,827 complete joins, all compared times, bounds, separations and
durations agree with `receiver-all.csv`. Registered ages, overlaps and
episodes agree with the historical receiver audit. Measurements below
use host monotonic ns, independent of epoch calibration.

| Sim s | E→R bounds | R→D bounds | D→B | B→P | E→B | Lower R→D / E→B |
|---|---|---|---:|---:|---:|---:|
| 427.800 | 757323–757470 | 131898498–131898645 | 13668 | 6213 | 132669636 | 99.41875% |
| 427.850 | 4205772–4205944 | 167283863–167284035 | 12096 | 5718 | 171501903 | 97.54053% |
| 427.900 | 900781–900851 | 150696078–150696148 | 3925 | 1044 | 151600854 | 99.40319% |
| 430.200 | 2639820–2639938 | 164404569–164404687 | 3572 | 1261 | 167048079 | 98.41752% |

The minimum is 167283863 / 171501903 = 0.9754052874853523.
This fraction describes pose E→B only. It does not apportion R10 age or
distinguish scheduling, other traffic, locks, activation or read work.

### Limits at shutdown and in loader evidence

* The original `pose-P: incomplete samples or calibration` finding stands.
  Pose P is absent at 1391400000000 ns. At 1391450000000 ns R/D exist
  but pose B/P and clock B/P are absent. Clock B/P also lack 1391.420,
  1391.430 and 1391.440 s. Final pose P calibration spans
  [3725985813667,3725985813748] monotonic ns, before B's final
  [3726079652886,3726079652951]. The next B event was 16,328,819 ns
  after the P bracket ended. `probe.cc` calibrates during destruction.
  The events cannot establish a destructor race or prove a drain.
* `shutdown.audit` reproduces `shutdown.json` from the saved launch log,
  process snapshot, acquisition and filenames. Launch 27962 and its
  three writer children exited 0. Six traces and the receiver finalized.
  Recorder leader 28473 exited −15 after cache flush and recording stop
  messages. There is no separate wait for 28486. Explorer leader 28818
  exited 0 but child 28874 exited −9 per `children.csv`.
* The 26 bridge routes match the snapshot. All 13 gate Transport references
  appear in `bindings.28172` with the recorded PID and provider. The
  final log also contains `zmq_msg_init_data` and `zmq_msg_send`.
  Line **58130** joins a libc `read` binding to the Transport
  `zmq_getsockopt` binding followed by a version suffix. The historical
  substring search can see it. It cannot satisfy W4c's whole-line grammar.
  W1's first-source filter can also skip this mixed line. No new loader
  resolution or claims of complete binding history are made here.

## Historical compatibility with W4c.1

Each classification applies to the specific claim in its row. A contradiction
identifies a difference from the fixture, without changing historical verdicts.

| Claim | Classification | Evidence |
|---|---|---|
| Raw MCAP serialization for these channels | VERIFIED | CDR decode, channel statistics and second-reader payload hashes agree |
| Relevant integer timestamps | VERIFIED | All archived triples match |
| Positive publication at or before receive | VERIFIED | All four channels satisfy the numeric condition |
| Real publication provenance and strict post-tap order | UNKNOWN | No direct source-clock evidence, many calibration overlaps |
| Physical messages strictly increasing in receive time | CONTRADICTION | 10,292 reversals even after K4 filtering |
| Clock and K4 transform ordering in reader traversal | VERIFIED | No ties or inversions, exact registered grids |
| Full trace, pose and TF sequences identical throughout | CONTRADICTION | Different start and end coverage, 29 early unmatched poses and one P loss |
| Registered window | VERIFIED | Same anchor, endpoint and inclusive counts |
| R10 | VERIFIED | All previous-newest keys, interpolation results and strict verdicts agree |
| Trace and passive receiver formats | VERIFIED | Six writer CSVs and R/D CSV parse with historical footers |
| Receiver thread and saved provider correspondence | VERIFIED | TIDs, argv and gate references match archived observations |
| Whole-line binding format | CONTRADICTION | Mixed loader output on line 58130 and unrelated loader records |
| Continuous thread identity and final binding custody | UNKNOWN | No W1 birth and binding history or independent final receipt |
| Service callbacks and sampler | NOT APPLICABLE TO HISTORICAL FORMAT | No service footer, callback spans, task-state records or sampler |
| Cutoff, drain and join | UNKNOWN | No boundary record, pending count or join time |
| Native writer waits | VERIFIED | Three matching direct-child terminal statuses |
| All leaders exit zero | CONTRADICTION | Recorded −15 for recorder leader |
| W4b lifecycle provenance | NOT APPLICABLE TO HISTORICAL FORMAT | Historical launch marker lacks newer operation, checkpoints, receipts, space journal and teardown index |
| Fixture capacity and format restrictions | NOT APPLICABLE TO HISTORICAL FORMAT | No scratch pair, virtual epoch offset, 16 MiB stream, 1 MiB member or 96 checkpoint contract |

### Decisions for ChatGPT Work

1. Decide how to verify recorder and middleware timestamp origin, clock
   domain, resolution and fallback. Keep overlap distinct from contradiction
   and preserve R10 independently of publication proof.
2. Specify reader traversal and tie handling, with stable exact-key joins
   and separate pre-window and tail accounting. Require representative
   evidence for tied logs, multi-transform payloads and other storage
   configurations before generalizing.
3. Review a bounded binding capture or parser test for mixed records and
   partial lines. Preserve ambiguous evidence and strict provider checks.
   Review the real prologue and shutdown tails separately from the fixture
   timeline and require independently observable drain and waits.
4. Production compatibility still needs callback and sampler coverage,
   kernel state semantics, buffer and storage limits, overhead, recovery,
   final custody and authenticated admission. No production eligibility
   follows. Stop here for independent review. No W5b, W5c or W6 work.

## Reproduction from repository root

Use the existing Jazzy-enabled venv. Run this integrity block before and
after the audit. It checks 887 registered entries plus two sets of 307.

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

Between those checks run the following offline commands.

```bash
set -e
d=experiments/diagnostics/k4_timing
venv/bin/python -B -m experiments.diagnostics.k4_timing.supervisor.w5a
venv/bin/python -B -m unittest "$d/supervisor/test_w5a.py"
venv/bin/python -B -m unittest experiments.diagnostics.k4_timing.supervisor.test_w4c
venv/bin/python -B "$d/test_verify.py"
```

Final distinct regressions across the requested suites total **66 passed,
0 failed, 0 errored, 0 skipped, 0 unavailable** (10 W5a, 47 W4c, 7 trace,
2 admission history). The full offline audit passed separately. Both
integrity passes verified 1,501 entries, all 16 windows and four final D
assessments UNKNOWN and ineligible. Calibration and comparison manifest
SHA-256 values respectively matched
`1ef330dc5f0447a367a5fd5983726babe9aa09003985853487ade6c32a6267b0`
and `f441362818d4e31801e1dd559c3aa80839461ff081f6ed2a883981a80d04ce35`.
