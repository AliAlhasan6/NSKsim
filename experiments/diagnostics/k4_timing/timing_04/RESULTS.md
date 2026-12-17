# Room 74 K4 timing 04 · Work review

**Incomplete acquisition. The one authorized launch was used.** The recorder exited 1 before opening MCAP. Its five advertisement checks failed on `/kg_share` and `/nsk/convergence`. There were zero subscriptions. The explorer stayed gated. No first goal, nonzero K4 command or registered window exists.

**R10 is indeterminate.** Recorded exposure is zero. There is no eligible denominator, crossing count, maximum age, episode classification or whole-window RTF. A zero-crossing result cannot be inferred. No bag, metadata, 28-topic check, bag report, combined trace report or MCAP joins exist. Neither the 300 s goal deadline nor the goal + 1230/0.90 s stop applied. Cutoff relative to the 1,200 s window cannot be tested.

## What failed

The recorder began at epoch 1797539209.425. The supervisor detected its exit and entered teardown at 1797539235.564. The engine reported ready at 1797539243.007, **7.443 s after teardown began**. The convergence node started at 1797539243.357. Robot nodes were waiting for `/nsk/compress` and the monitor for `/nsk/similarity_query` after the last advertisement check. Both nodes wait for engine services before creating these publishers, as shown in `ros2_ws/src/nsk_swarm/nsk_swarm/robot_node.py` lines 307–322 and `convergence_monitor.py` lines 178–185. This supports a startup timing explanation. The cause of the engine delay and the exact first advertisement times remain unknown.

The recorder leader was PID 13612. No recorder stop text or metadata appeared. The supervisor followed the recorder-first shutdown path and waited for flush or disappearance of owned processes. The remaining recorder-owned ROS discovery daemon, PID 13622, received SIGTERM after the bounded wait. Its separate exit status is unknown. No explorer or explorer launch log exists. The supervisor then sent SIGINT to simulator launch 12917, which exited 0. No SIGKILL or simulator escalation occurred. Teardown took 123.534 s and failed the flush requirement. No owned processes, live conflicts or runners remained.

All 21 simulator children have exactly one native wait each, all exit 0. The five create actions 13115–13119 had completed before shutdown. The other 16 received SIGINT. They were Gazebo 13002, engine 13003, clock bridge 13004, shared bridge 13246, robot state publishers 13342–13346, truth transform 13347, robot nodes 13438–13442 and convergence monitor 13460. See [each wait and signal](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/children.csv) and [writer audit](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/shutdown.json).

The sealed post script exited 1. Its child parser expected the absent explorer log. A separate simulator-only copy read the actual launch log and generated children.csv. The sealed window audit reports “acquisition drift” because the dispatched role set lacks the explorer. Both dispatched argv arrays and overrides match the sealed plan. The original reports and failure are retained in [post.log](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/post.log), [window-audit.json](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/window-audit.json) and [acquisition.json](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/acquisition.json).

## Live checks and storage

Acquisition revision was `main` at `2f6b908f4c0ef4de096a2b7e91ac3655ea43ab55`. The index and tracked files were clean, with the four known untracked entries. The standalone loader matched. Under both locks, HEAD, installed sources, room and truth, 523 holds and package versions, extfix, no inherited test controls, conflicts, fresh paths, disk and Pause 2 passed. The private prefix used Jazzy share and the timing overlay for plugins. The launch marker was reserved once. Five spawns and K4 R3 passed with anchor (+0.5300, −0.7300, 0°) and first transform (−0.0015, 0, 0°). Seed 0 draws are in acquisition.json.

The three writer PIDs were distinct direct children with stable identities and both output pipes to launch. Role environments, executable and route argv, mappings, paths, devices, inodes, hashes and build IDs passed. All 13 observed Transport ZeroMQ symbols bound to the reviewed shared executable, including ctx_new, poll, socket and msg_recv. [Process snapshot](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/processes.json) · [Gate and thread inventory](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/live-gate.json) · [Raw bindings](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/bindings.13246). Each role also has raw maps and an objects JSON.

**The SSD floor was breached during teardown.** The locked 11,671,805,952 free bytes projected 10,171,805,952 after budgeting 1,500,000,000. Teardown began with 10,705,580,032 free. The minimum was **9,488,539,648**, or 511,460,352 below the floor, then 11,125,280,768 at supervisor exit. The evidence and trace directories together occupied about 43 MB at audit. The larger filesystem change is unattributed. [Monitor readings](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/monitor.md) · [Verification and disk snapshot](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/check.log). All outputs stayed on Ubuntu SSD.

## What survived

The six trace files and isolated receiver finalized without partials. All three writers exited 0. There were no reported losses, overflows, resets or calibration steps. All 2,996 K4 stamps from 0.050 through 149.800 sim s at 50 ms intervals joined the six taps and R/D/C in order, including callback containment of B/P. For 44 flush brackets D preceded R high, giving a zero lower bound. Clock E has 14,984 consecutive 10 ms stamps and B/P each have 14,983. The final emission at 149.840 sim s occurred at monotonic 711421197361 ns, after shared cutoff, with no clock B/P. Its cause is **indeterminate**. There is no missing pose stamp on the observed grid.

Shared PID 13246 had zero pending scopes at cutoff. Monotonic ns were cutoff 711401938930, drained 711401938979, sampler joined 711408156851, first final calibration 711408341769 (P), then 711411854850 (B). The verified build joins before dumping. Admitted and finished counts match for R 2,996, D 2,996, O 158,040, callbacks 161,036 and samples 14,745. Receiver footer 5,992 records and service footers, binary sizes, reader and callback timing passed. [Boundary](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/service/boundary) · [Footer](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/service/footer) · [Trace verification](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/trace-only.report.json).

Sampler 13340 targeted the callback and read thread 13335 throughout. I/O was 13334. Its samples covered all observed K4 callbacks. The sampler used 436.758 CPU ms. The 14,744 start gaps in ms had min 10.029, median 10.094, p90 11.498, p95 12.426, p99 15.201, p99.9 22.843 and max 41.063. Of these, 172 reached 15 ms, 32 reached 20 ms and one reached 30 ms. The longest gap at monotonic 596860016588 ns had runnable endpoints, 2.864 ms CPU and 28.790 ms wait counter increments. The intervening states and cause of the gap are unknown. Across the trace there were 10,919 S, 3,825 R and one D snapshots. [Full cadence](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/cadence.csv) · [All joins](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/trace-joins.csv).

## Trace-only service delays

These comparisons describe parked traffic. Of 2,996 reads, 629 preceded teardown and 2,367 occurred while teardown was in progress. For each phase the table shows the largest three R→D upper bounds and nearest controls on either side at or below the pooled median 0.851666 ms. These are exploratory controls. None of these rows has an R10 age. Stamps are sim seconds, all durations are host ms.

| Phase and stamp | Availability → read bounds | Samples and states | First to last span | Reader CPU / runnable wait Δ | Unsampled front / back | Max gap |
|---|---:|---|---:|---:|---:|---:|
| Startup control 2.50 | 0.188560–0.195680 | 0 | — | — | — | — |
| 2.65 | 152.786844–152.786904 | 15 · 14S 1R | 144.149–144.179 | 0 / 0 | 2.600 / 6.008 | 12.781 |
| 2.70 | 169.749930–169.750088 | 16 · 8S 7R 1S | 154.613–154.644 | 3.034 / 61.293 | 6.070 / 9.036 | 12.781 |
| 2.75 | 148.986247–148.986783 | 14 · 3S 7R 1S 3R | 134.579–134.608 | 4.603 / 80.154 | 7.597 / 6.781 | 12.781 |
| Startup control 3.05 | 0.656660–0.663916 | 0 | — | — | — | — |
| Teardown control 55.70 | 0.609380–0.609542 | 0 | — | — | — | — |
| 56.20 | 137.053316–137.053747 | 13 · all R | 128.418–128.479 | 5.318 / 123.264 | 5.629 / 2.946 | 12.540 |
| 56.25 | 128.735677–128.735823 | 12 · all R | 122.003–122.031 | 4.192 / 106.095 | 0.105 / 6.600 | 15.094 |
| 56.30 | 121.811810–121.811981 | 10 · all R | 111.024–111.049 | 6.211 / 124.771 | 8.620 / 2.142 | 21.048 |
| Teardown control 56.50 | 0.062480–0.062569 | 0 | — | — | — | — |

Bounds use max(0, D − R high) through D − R low. Only samples wholly inside the conservative interval contribute. S is interruptible sleep and R is running or runnable. Unsampled edges run from R high to first sample start and from last sample end to D. Controls have no interior samples, so their entire spans are unresolved. Counter increments can include earlier accrual or omit unfinished waits. At 56.30 the first 10.079 ms step alone reports 28.753 ms of wait. The totals cannot partition wall time or establish exact time asleep.

**Startup.** The earlier 2.60 s `/model/robot_4/pose` callback remained open for 181.998 ms with only 0.279 ms thread CPU, almost entirely after P. It overlapped the three delay intervals by 151.582, 94.405 and 45.515 ms. The 2.65 s samples support substantial sleep. The next two intervals also show runnable wait. Other long open callbacks included `/robot_2/odom` (26.226 wall, 0.084 CPU), `/robot_3/joint_states` (16.353, 0.071) and `/robot_1/joint_states` (12.508, 0.039). The two controls overlap zero and five callbacks respectively, totaling 0 and 0.161 ms wall overlap. The particular sleep or blocking mechanism is unknown.

**Teardown.** The three intervals overlap 99, 97 and 138 callbacks. The `/robot_1/odom` callback at 56.17 s lasted 30.121 ms with 0.121 CPU ms. Other examples include `/tf` (16.173, 0.007) and K4 pose (12.892, 0.043). Control overlaps totaled 0.339 and 0.027 ms. Runnable observations and wait increases support scheduling contention during this period. Open callback duration substantially exceeds CPU time. The competing tasks and precise division of delays remain unknown.

[Per-arrival callback topics, full wall and CPU durations, clipped overlaps and raw samples](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/partial.json) include pose, odometry, scans, joint states and TF. [Offline paired measurements](../../../logs/b3test/room74_k4_service_d36f0be/RESULTS.md) found 12.08% additional whole-bridge CPU with instrumentation. This could amplify contention. The offline percentage supplies no live correction or estimate of uninstrumented R10.

## Reproduction and handoff

The evidence root is `experiments/logs/b3test/b3test_room74_k4_timing_04_evidence`. The six traces are in `experiments/logs/b3test/traces/b3test_room74_k4_timing_04`. See [exact commands](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/commands.md), [supervisor](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/once.py), [live log](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/live.log), [recorder failure](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/record.log), [simulator](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/sim.log), [native launch](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/native/launch.log), [supplemental analysis](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/partial_audit.py) and [evidence seal](../../../logs/b3test/b3test_room74_k4_timing_04_evidence/SHA256SUMS). The sealed preflight is `experiments/logs/b3test/room74_k4_preflight_2f6b908`.

| Verified input | SHA-256 |
|---|---|
| SHA256SUMS · all 64 entries passed, plus 50 input entries | `7ba3ba550c2c2650d53de39d3592dbc4a0663dec1108ffca1225c84c7aee42c8` |
| corrected-04.json | `9c3fa856bc1c4e42930910cc0b2266251dedccbf9c2f3abc3bdf8dee16bb4a5f` |
| roles.json | `747adb928991f3f6c849b5548729f290a2e6f5c5afe93f72b6a54452d9e5af8c` |

The planner matched byte for byte before and after, Pause 2 for room 74 K4 attempt 2. No retry, corpus dispatch, playback, production change or push. Keep ChatGPT Work for the decision. Use a fresh VS Code Codex chat only for a separately authorized task because this acquisition is closed. Work’s next action is to review the failed advertisement gate, daemon shutdown wait and SSD floor breach. No further launch is authorized.
