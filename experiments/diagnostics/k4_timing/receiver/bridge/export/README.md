# Passive K4 bridge export fixture

Run from the NSKsim root on the original Ubuntu SSD with ROS Jazzy and local sockets. This is a synthetic publisher and one shared diagnostic bridge in a private partition. It never starts the simulator or reads a bag. Only the publisher is compiled. Keep the retained service and bridge builds in place. Use assertions and a new destination.

## Reproduce

```bash
set -eo pipefail
L=experiments/logs/b3test
I=experiments/diagnostics/k4_timing/receiver/bridge/export
Y=$L/room74_k4_service_d36f0be
W=$L/room74_k4_bridge_b8ce6ef
A=$L/b3test_room74_k4_timing_03_evidence
test "$(df --output=avail -B1 "$L" | tail -1)" -gt 11000000000
echo "33249f652caf9b6802bad85680aa5a20ac6cfb6205680e160b9577290e5c5fbf  $Y/SHA256SUMS" | sha256sum -c -
for f in "$Y/SHA256SUMS" "$Y/source.sha256" "$W/SHA256SUMS" "$A/SHA256SUMS"
do
    sha256sum --strict -c --quiet "$f"
done
X=$(mktemp -d "$L/room74_k4_export.XXXXXXXX")
python3 -B "$I/capacity.py" > "$X/whole03.json"
bash "$I/build.sh" "$X" > "$X/build.log" 2>&1
(
    source /opt/ros/jazzy/setup.bash
    for mode in short early full interrupt prefix
    do
        python3 -B "$I/run.py" "$X" "$mode" 2>&1 | tee "$X/$mode.log"
    done
)
for mode in short early full prefix
do
    venv/bin/python -B "$I/audit.py" "$X/$mode" > "$X/$mode.json"
done
rc=0
venv/bin/python -B "$I/audit.py" "$X/interrupt" > "$X/interrupt.json" || rc=$?
test "$rc" = 1
venv/bin/python -B "$I/test_audit.py" "$X" | tee "$X/negative.log"
python3 -B "$I/capacity.py" "$X/full.json" > "$X/capacity.json"
python3 -B "$I/invocation.py" "$X" > "$X/proposed-04.json"
sha256sum "$I"/*.* > "$X/source.sha256"
find "$X" -type f ! -name SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > "$X/SHA256SUMS"
sha256sum --strict -c --quiet "$X/SHA256SUMS"
```

The example serializes the runs. Allow about 29 minutes. Each case checks for 1 GB above the 10 GB floor before creation. During publication it checks every five seconds for at least 500 MB above the floor. Use an ordinary host account. Discovery is private to the fixture with Gazebo loopback, a unique partition, separate ports and ROS discovery off.

## What to inspect

- `spec.json` records the exact launch and publisher arguments. `runtime.json` records the executable, mapped objects, build IDs, hashes, process and pipe ownership, effective settings and thread list. `bridge.maps` and `bindings.PID` retain evidence for the private ZeroMQ provider. The passive library has a compiled 10 ms sampler. The executable contains optional receiver holds, enabled by **presence** of K4_TEST_INJECT. The fixture removes it and SERVICE_CONTROL and rejects either at runtime.
- Short and full use the existing launch action. Early stops after verifying live identity before any publisher. Prefix also exercises the proposed CLI filter and exec chain on a bare ExecuteProcess action, with a small nonempty stream. The JSON rendered by invocation.py is for review only. The offline fixture has its own discovery, logging and trace paths.
- A block contains five synthetic 10 ms header ticks. Five joint streams run every tick, five odometry and four TF messages every other tick, five scans every twentieth tick and five poses every block. TF headers use 0–3 ns offsets. K4 ends each block. One ordered source uses fixed payloads with two joints and 360 scan rays. The five cmd_vel routes stay idle. There are no ROS consumers. This tests trace volume and drain under synthetic ordering. It cannot establish simulator workload, DDS delivery or live shutdown ordering.
- Full offers 27,829 blocks with a 10.5 ms wall tick, long enough to sample across the whole acquisition 03 duration including startup and teardown. Interrupt offers the same messages at a 1.5 ms wall tick to reach a large export sooner. All sampler sleeps, file operations and launch deadlines use real time. The publisher waits 500 ms after its last block, exits, then the fixture sends SIGINT to the leader. Interrupt additionally sends SIGSTOP to its own verified bridge on callbacks.bin creation and lets normal launch escalation proceed. The exact byte cutoff is timing dependent.
- `exit.json` is the child's wait result. `shutdown.json` includes leader status, source status, observed task lists and inotify events in monotonic ns. Masks 256, 2, 8 and 128 mean create, modify, close after write and moved to final name. Only the first modification per name is retained. Reads of a group can share a timestamp. Task lists are taken immediately after notification. No fsync or crash durability is inferred.
- The audit checks all callback topics and stamps in wire order, service footer counts, sample TIDs and counters, both receiver stages, pose B/P, and exact K4 joins from emission to callback exit. R brackets availability and may overlap D. The last callback leave and sample hi timestamp precede their respective store completions. A joined sampler precedes service dumps. The transport thread can still exist. Orderly drain is established for the known source by counts, keys, times and final marker. A live run would need its own drain check and independent audit.
- `export_upper_ms` spans the first final calibration (pose P) through observed receiver rename. `service_upper_ms` starts with B's final calibration and ends at observed footer rename. `service_observed_ms` is the notification interval for callbacks.bin creation through footer rename. It can round to zero for coalesced events. `launch_stop_ms` includes the SIGINT path through observed leader exit. Keep the five-second launch grace before SIGTERM and five further seconds before SIGKILL. The fixture retains the outer 60/30/5-second cleanup bounds.
