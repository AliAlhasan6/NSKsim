# Synthetic test of the K4 diagnostic parameter bridge

Run from the NSKsim root on the original Ubuntu host with local sockets available. This test needs the retained Ninja tree, diagnostic overlay, private ZeroMQ archive and acquisition 02 argument record. Keep the output on the Ubuntu SSD. The following creates a fresh directory and runs only isolated bridge and publisher processes.

```bash
set -eo pipefail
J=experiments/diagnostics/k4_timing/receiver/bridge
L=experiments/logs/b3test
W=$L/room74_k4_receiver_a6a00b0
test "$(df --output=avail -B1 "$L" | tail -1)" -gt 10500000000
echo "3f093b1c1fc90b6fa1ad5de5eeaf14c9e1e061016669c6eac72c96b3df69b406  $W/SHA256SUMS" | sha256sum -c -
sha256sum --strict -c --quiet "$W/SHA256SUMS"
sha256sum --strict -c --quiet "$L/b3test_room74_k4_timing_02_evidence/SHA256SUMS"
X=$(mktemp -d "$L/room74_k4_bridge_check.XXXXXXXX")
python3 -B "$J/build.py" "$X/build" > "$X/build.log" 2>&1
(
  source /opt/ros/jazzy/setup.bash
  python3 -B "$J/run.py" "$X/build" "$X/smoke" --smoke
  python3 -B "$J/run.py" "$X/build" "$X/runs"
)
venv/bin/python -B "$J/check.py" "$X/smoke" "$X/pilot" --smoke | tee "$X/pilot.log"
venv/bin/python -B "$J/check.py" "$X/runs" "$X/verified" | tee "$X/verified.log"
```

For a read-only check of the original evidence, set X to experiments/logs/b3test/room74_k4_bridge_b8ce6ef and use a **new** output directory for check.py. Build, run and analysis destinations must each be absent. Keep the build alongside the runs. Use ordinary Python with assertions enabled.

## Scope of the test

- The stock control runs Jazzy's installed executable. Both private non-PIE executables use the original 1.0.25 parameter_bridge.cpp with the retained target's compiler flags. All three load the same diagnostic bridge factories and B/P writer. Only the probe executable contains receiver taps. The synthetic publisher uses the stock shared libraries. Nothing is installed.
- Both private links supply ZeroMQ from Ubuntu's non-PIC development archive. Probe uses the previous fixture's copy with the real receive symbol renamed, plus two linker wraps. Check the Transport symbol bindings in stock, archive and inject. Mappings alone cannot distinguish the providers. Loader debugging and artificial holds are off during the six alternating measurement pairs.
- The launch action uses exec_pose.sh to preserve the directly supervised PID and pipes. The launch leader waits for its only child and reports status and cumulative child CPU. Early stop interrupts after checking live identity with no publisher. A clean stop must finalize the B/P writers and any receiver CSV, including empty traces.
- One private partition, one connected Gazebo publisher process, no reconnects, one stamp epoch. All five pose streams share ticks and simulation stamps. A wrong-topic Pose also carries the robot_4 name and a decoy stamp. Competing messages are counted in aggregate. The exact K4 topic, four-frame protocol, Pose type and unique header stamp are required. The fixture rejects unsupported framing and limits a flush to 256 K4 samples. Real batching depends on timing. The injection audit requires a shared flush and three K4 flush brackets inside the service hold.
- All times use CLOCK_MONOTONIC ns. E precedes Publish. R brackets pipe_t::flush for complete inbound writes on the I/O thread. D follows the last successful zmq_msg_recv on the reception thread. The existing factory records B on callback entry and P before ROS publish. R can overlap D. Retain the raw bracket and cap possible visibility at D. A holds the I/O thread before R. S holds the reception thread after the preceding robot 0 read. Neither control is enabled by default.
- In receiver CSVs the final F row stores attempted events, overflow count, other messages, PID and a reserved zero. Partial files, loss, inconsistent batches, duplicate keys, missing matches and order violations invalidate the test. The additional CSV is specific to this offline audit. It has no production or live acquisition integration.
