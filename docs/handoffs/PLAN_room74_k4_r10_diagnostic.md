# Room 74 K4 diagnostic plan

**Decision for Work.** One separately named, non-corpus observation could locate where the K4 pose falls behind the same-stamp clock. At checkpoint `2566c29`, attempts 1 and 2 failed R10 with 55 and four crossings. At attempt 2’s four crossings, the MCAP clock-to-pose publication differences were 150–183 wall ms. The pose-to-TF differences were 2.5–15.4 ms and TF publication-to-receive differences were 0.13–7.19 ms. The trial planner pauses at attempt 2. A future acquisition needs a separate Work decision.

Evidence and reproduction commands are in `experiments/logs/b3test/room74_k4_r10_2566c29/README.md`.

## What to measure

The recorded command ran room 74 headless, with `nav_robots:=[4]`, `truth_odom_robots:=[4]` and engine `seed:=0`. The generated burger SDF adds a 20 Hz model-only PosePublisher that sends individual `gz.msgs.Pose` messages on `/model/robot_4/pose`. The shared robot bridge converts these to `geometry_msgs/msg/PoseStamped`. K4’s truth odometry node copies that stamp into the ROS TF edge `robot_4/odom → robot_4/base_footprint`. A separate bridge process converts Gazebo’s root `/clock` to `rosgraph_msgs/msg/Clock`. Both server logs identify Gazebo Sim 8.15.0. The package inventory identifies ros_gz_bridge 1.0.25. [Launch](/home/lawlite/Desktop/NSKsim/ros2_ws/src/nsk_swarm/launch/swarm_sim.launch.py:231) · [K4 bridge log](/home/lawlite/Desktop/NSKsim/experiments/logs/b3/b3_room_74_a2_k4_sim.log:80) · [TF callback](/home/lawlite/Desktop/NSKsim/ros2_ws/src/nsk_swarm/nsk_swarm/truth_odom_tf.py:179)

| Boundary | K4 pose | Matched clock |
|---|---|---|
| Gazebo emission, E | In the single-pose branch of `PosePublisherPrivate::PublishPoses` reached from `PosePublisher::PostUpdate`, immediately before Gazebo Transport `Publisher::Publish` | In `SimulationRunner::PublishStats`, immediately before publishing the Clock message on the root clock publisher. Filter by topic and type to exclude world statistics and the world-scoped clock. |
| Bridge receipt, B | First instruction under our control in the `Factory<PoseStamped, gz::msgs::Pose>::create_gz_subscriber` callback for K4 | Corresponding Clock factory callback in `clock_bridge`. Both taps precede conversion. This boundary includes transport and dispatch time up to callback entry. |
| ROS publication, P | Immediately before the converted message enters the ROS publish call, with the same topic and stamp | Same tap in the clock bridge. The installed callbacks call the converter and then the ROS publish path. |

Instrument E and B in their owning processes. An extra Gazebo subscriber measures its own delivery. Instrument P or correlate the existing rclcpp publish tracepoint unambiguously to the callback and stamp. The retained MCAP already provides ROS-side publication and recorder receive timestamps for pose, TF and clock. It lacks E, B and consumer callback times. The inspected library build IDs, symbols and call sites are in the bundle’s `inspection/probe_sites.txt`. Verify loaded object paths and build IDs in any future diagnostic, since the host also has Gazebo 8.16.0 installed.

Use one host-wide `CLOCK_MONOTONIC` in integer ns at all six taps. Store stream, stage, per-stream sequence and sim ns. Join on pose header stamp and Gazebo `Clock.sim` (ROS `Clock.clock`) within the same run and clock epoch. Flag missing, repeated or reversed keys. Take bracketed monotonic–realtime calibration pairs at start, periodically and at end to relate these events to MCAP epoch ns. Bound mapping uncertainty by the brackets and offset drift, and split at clock steps. Compute stage durations in monotonic time. Use exact stamp matches for attribution and registered clock interpolation for R10.

## One diagnostic acquisition

Use the original room, workload, recorder topics, QoS and 1,200-sim-second mapped window. Give the run its own diagnostic directory outside the batch. Keep the six taps on only the two named streams. Record fixed-size events into preallocated per-writer memory with sequence and overflow counters. Size it for the **whole run** including prologue and teardown, using the retained counts of up to 134,265 clock and 26,853 pose samples per stream, plus headroom. Defer disk output from the callbacks. This preserves the seconds before the first crossing without adding a live TF subscriber.

After orderly shutdown, run the archived R10 reconstruction on the diagnostic MCAP in scratch. For every in-window crossing retain at least five wall seconds before and two after the incoming TF receive, including the preceding newest TF, both bracketing clocks and matched E/B/P rows. Also extract nearby ordinary arrivals. Report gaps, overflows, failed joins and calibration error alongside timings.

Measure probe cost first in an offline enabled/disabled microbenchmark at the observed message rates. Record median, p99 and max per-event cost and any lost events. In the single acquisition compare real-time factor, clock/TF inter-arrival distributions, R10 median/p99/max and counts with the two retained untraced K4 runs. Report CPU cost and buffer loss. A non-paired live comparison can flag perturbation but cannot independently estimate its causal size.

## Reading the result

Compare pose minus clock at each same-stamp boundary against nearby normal samples. An excess already at E locates the separation at the Gazebo publish calls. Growth from E to B locates it in transport or callback dispatch. Growth from B to P locates it inside bridge processing or scheduling. Examine both streams’ stage durations to identify which changed. Several stages can contribute. If separation appears only after P, use the MCAP pose, TF and receive times to distinguish the broadcaster interval from recorder delivery. Consumer TF insertion, lookup time and callback-local ROS time require separate instrumentation inside `collision_monitor`.

If no crossing recurs, report observed exposure, maximum age, stage distributions and trace completeness. That result characterizes one diagnostic run. The cause of the historical crossings remains open. All diagnostic comparisons use the existing 200 ms rule and preserve both production verdicts.

**Recommended implementation task for VS Code Codex.** Prepare an opt-in, diagnostic-only overlay for the identified Gazebo and bridge builds, with the six buffered taps and an offline stamp-join verifier. Build it in isolation. Test normal timing, injected per-stage delay, missing keys, overflow and clock steps using synthetic events. Return the patch, overhead measurements and verification results to Work before any acquisition.
