# K4 receiver feasibility fixture

This Linux x86-64 diagnostic runs two Gazebo Transport processes on loopback with a private partition. It does not start a simulator, ROS graph or bridge. Run from the repository root under the ordinary host account with local sockets available. Use a fresh path on the Ubuntu SSD.

```bash
set -eo pipefail
C=experiments/diagnostics/k4_timing/receiver
L=experiments/logs/b3test
test "$(df --output=avail -B1 "$L" | tail -1)" -gt 10010000000
W=$(mktemp -d "$L/room74_k4_receiver.XXXXXXXX")
bash "$C/build.sh" "$W/build"
source /opt/ros/jazzy/setup.bash
python3 -B "$C/run.py" "$W/build" "$W/runs"
python3 -B "$C/check.py" "$W/runs" | tee "$W/check.log"
```

The stock publisher uses gz-transport13 13.6.0 and libzmq5. The stock subscriber checks the same path. The matched base and probe subscribers supply ZeroMQ functions from Ubuntu's non-PIC 4.3.5-1build2 archive through executable symbol resolution. The vendor transport library still maps libzmq.so.5. Only probe wraps pipe writes and flushes and replaces the public read entry by renaming the original in a private archive copy. Do not install these binaries or preload them into another process.

## Measurements

Each case has 64 periods of 50 ms, 45 competing callbacks per period, and five extra poses in one burst. Six warmup transmissions use stamp zero. The test uses a single connected publisher with no reconnects. Only the two fixture topics are supported. Both use gz.msgs.Pose, with deliberately overlapping stamps across topics. Match the pose topic, unique stamp and run before comparing times.

- E precedes Publish. R brackets a ZeroMQ I/O thread's inbound pipe flush after complete multipart writes. One bracket may cover several poses. D follows the last successful zmq_msg_recv before returning to Gazebo Transport. B starts the typed subscriber callback. R and D independently read the payload stamp. All use CLOCK_MONOTONIC ns. Overlapping brackets limit interval resolution.
- S and W denote sleep and CPU work inside a competing callback on the reception thread. The injection case adds A before flush, H after the last read and Q for runnable contention. Q temporarily restricts only the fixture reception thread and its short-lived rival to one CPU, then restores the original mask. The last field records thread CPU microseconds for controls and a flush sequence for R.
- The injection case requests targeted perf access and records the result even when denied. Periodic /proc snapshots provide cumulative counters and sampled state. They cannot reconstruct exact scheduling transitions. CPU and runqueue deltas can include accounting updates across a sampling boundary.
- Six pairs alternate disabled and enabled order. Their process CPU intervals start at the first timed pose callback and end at a sentinel on the competing topic. They include other subscriber threads. No scheduler polling runs during those pairs. The audit rejects missing, ambiguous or reordered pose keys. It checks competing traffic by total callback count.

The original evidence is under experiments/logs/b3test/room74_k4_receiver_a6a00b0. To check a sealed run, use check.py on its runs directory. An existing joined.csv is compared byte for byte.
