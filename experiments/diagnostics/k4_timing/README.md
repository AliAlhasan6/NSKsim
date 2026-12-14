# Room 74 K4 timing diagnostic

This opt-in overlay instruments the three source boundaries for the K4 pose and root clock on the headless five-robot rig. The production evidence checkpoint is `2566c29` and the implementation starts at `b2d77ba`. Build products and benchmark data for this review are in `experiments/logs/b3test/room74_k4_timing_b2d77ba/`. Run commands below from the repository root in a Jazzy environment.

## Build and test offline

The two archive hashes in `build.sh` pin the tagged source releases. The script checks the installed libraries against the earlier inspection, patches extracted sources, builds just the core, pose plugin, bridge and probe into a **fresh** output directory, then fingerprints the four diagnostic objects. Keep the whole directory for review. The build load test opens absolute manifest paths with ctypes and checks Python’s memory maps. Run the separate discovery check below to test Gazebo’s choice of library. Compile time and disk usage include the Gazebo core and the bridge’s generated message factories.

```bash
source /opt/ros/jazzy/setup.bash
D=experiments/diagnostics/k4_timing
E=experiments/logs/b3test/room74_k4_timing_b2d77ba
# Archive paths used in this build. For a fresh build choose a new E.
mkdir -p "$E" /tmp/k4-timing-src
curl -fsSL https://codeload.github.com/gazebosim/gz-sim/tar.gz/refs/tags/gz-sim8_8.15.0 -o /tmp/k4-timing-src/sim.tgz
curl -fsSL https://codeload.github.com/gazebosim/ros_gz/tar.gz/refs/tags/1.0.25 -o /tmp/k4-timing-src/bridge.tgz
bash "$D/build.sh" "$(realpath "$E")/build" /tmp/k4-timing-src/sim.tgz /tmp/k4-timing-src/bridge.tgz > "$E/build.log" 2>&1
python3 -B "$D/sites.py" "$E/build/diagnostic.json" > "$E/built-sites.txt"
cmake -S "$D" -B "$E/harness" -G Ninja -DCMAKE_BUILD_TYPE=Release "-DK4_PROBE_LIBRARY=$(realpath "$E/build/overlay/libk4_timing.so")"
cmake --build "$E/harness"
mkdir "$E/bench" "$E/overflow"
/usr/bin/time -v -o "$E/harness-resource.txt" "$E/harness/k4_harness" bench "$(realpath "$E/bench")" > "$E/cost.csv"
"$E/harness/k4_harness" overflow "$(realpath "$E/overflow")"
venv/bin/python -B "$D/test_verify.py"
venv/bin/python -B "$D/check_evidence.py" objects --evidence "$E" > "$E/object-checks.json"
venv/bin/python -B "$D/check_evidence.py" benchmark --evidence "$E" > "$E/benchmark.json"
venv/bin/python -B "$D/check_evidence.py" bags > "$E/retained-bags.json"
```

The native harness constructs Gazebo and ROS messages and calls the same compiled writer and bridge tap templates used at the six patched sites. It exercises topic selection, buffering, calibration and orderly export. One clock event every 10 wall ms and one pose every 50 ms drive three taps per event. Each enabled call is paired with the same disabled call, with alternating order. The raw samples include monotonic read and scheduling cost. `benchmark.json` reports medians, nearest-lower p99 and maxima for each tap and for all pairs. The synthetic timing fixtures test attribution and missing data independently of this cost measurement.

## Trace and interpretation

| Stage | Pose | Clock |
|---|---|---|
| E | Gazebo single-pose branch, K4 dynamic publisher only | Gazebo root clock publisher only |
| B | Typed K4 bridge callback, before conversion | Dedicated clock callback, before conversion |
| P | Converted PoseStamped, just before ROS publish | Converted Clock, just before ROS publish |

B and P each require an exact type pair and matching Gazebo and ROS topics. Source stamps come from the pose header or the clock’s sim field. P reads the outgoing ROS stamp. Compile-time patches add these taps only to the diagnostic builds. The diagnostic runtime binds writers only with `K4_TRACE_DIR` set. Use a fresh directory with a unique run name.

Each writer preallocates 65,536 pose or 262,144 clock slots, plus 4,096 calibration slots. An event contains two 64-bit integers. Its array index is the writer sequence. Independent writer locks serialize concurrent appends. Each writer samples monotonic/realtime/monotonic at setup, at the next event after each second and at shutdown. Only orderly shutdown writes the CSV payload and renames the reserved `.partial` file. Even an idle writer exports a header, calibration and zero-count footer on normal exit. An empty partial records file reservation only. A forcibly terminated writer can lose buffered events. The verifier reports missing, multiple and partial writers, sequence errors, capacity loss and calibration loss.

Header fields give run, stream, stage and PID. Each event gives sequence, exact sim ns and host monotonic ns. The verifier sorts by sequence, uses clock-emission regressions to count simulation epochs and checks each writer for corresponding regressions. A writer whose epoch history disagrees is withheld. Within an epoch duplicate stamp keys are ambiguous. Clock-only stamps are normal between pose stamps. A crossing with no matching pose observation has a null trace. The per-stamp report gives pose minus clock at E/B/P, each stream’s B−E and P−B, and flags causality violations.

Wall bounds use adjacent calibration brackets and an explicit slew allowance of 1,000 ppm. Incompatible offset intervals indicate a host realtime step. Events inside an unresolved step interval or outside calibration coverage have null wall bounds. A realtime step leaves monotonic durations and simulation epochs intact. Timing discontinuities smaller than the calibration uncertainty cannot be resolved.

With `--bag`, the verifier calls the registered window, tolerance and `rig_timeliness` functions. It reports incoming and previous-newest stamps, age, adjacent clock samples, arrivals from five wall seconds before through two after, the nearest preceding and following below-gate arrivals within the in-window age p90 and paired timing differences when available. Coverage and uncertain trace membership are visible in the wall bounds. Ordered clock data are a prerequisite for the registered computation. A zero-crossing result reports exposure and maximum observed age. Tracing does not measure callback timing inside collision_monitor.

## Offline plugin discovery

On Jazzy 8.15.0, SystemLoader searches the home and install plugin directories before the paths from `GZ_SIM_SYSTEM_PLUGIN_PATH` in this configuration. Setting the install prefix to the vendor root selected its PosePublisher even with the overlay first in both environment path lists. Use a fresh private headless prefix with the overlay as its plugin directory, the vendor share tree for resources and the vendor plugins as fallback.

Run this in a fresh simulator shell. Set `CHECK` to a new absolute directory on the Ubuntu SSD. The helper instantiates the generated burger model’s PosePublisher by filename and class alias without starting a server. It checks the resulting mappings against the existing manifest.

```bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source install/setup.bash
D=experiments/diagnostics/k4_timing
B=$(realpath experiments/logs/b3test/room74_k4_timing_b2d77ba/build)
V=/opt/ros/jazzy/opt/gz_sim_vendor
mkdir "${CHECK:?choose a fresh absolute diagnostic path}"
cmake -S "$D" -B "$CHECK/harness" -G Ninja -DCMAKE_BUILD_TYPE=Release "-DK4_PROBE_LIBRARY=$B/overlay/libk4_timing.so"
cmake --build "$CHECK/harness" --target k4_discovery
bash "$D/prepare_prefix.sh" "$B" "$CHECK/prefix"
export GZ_SIM_INSTALL_PREFIX="$CHECK/prefix"
export LD_LIBRARY_PATH="$B/overlay:$LD_LIBRARY_PATH"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$B/overlay:$V/lib/gz-sim-8/plugins${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
timeout 30s python3 -B "$D/test_discovery.py" "$CHECK/harness/k4_discovery" "$B/diagnostic.json"
```

As a negative control, prefix the last command with `GZ_SIM_INSTALL_PREFIX="$V"`. Expect the sim maps check to reject the vendor plugin. Keep the successful check’s environment for the simulator process tree only.

## Proposed invocation for Work review

Stop for review before any further acquisition. For a separately authorized **non-corpus** run, use a fresh `b3test_` name and the checked environment above. Preserve the failed run and its traces.

```bash
export K4_TRACE_DIR="$(realpath experiments/logs/b3test)/traces/${RUN:?set a fresh run name}"
mkdir "$K4_TRACE_DIR"
ros2 launch nsk_swarm swarm_sim.launch.py headless:=true 'nav_robots:=[4]' 'truth_odom_robots:=[4]' seed:=0 world_path:="$(realpath worlds/gen/room_74.sdf)" world_name:=room_74 \
  --noninteractive --launch-prefix "/bin/bash $(realpath "$D/exec_pose.sh") /opt/ros/jazzy" --launch-prefix-filter '^ros2$'
```

For the diagnostic Attempt, append the same three options to the simulator argv only. Keep the runner's separate launch session and PID-directed shutdown. The prefix matches the delayed `ros2 run ros_gz_bridge parameter_bridge` action. It checks the command and K4 topic, then replaces itself with the Jazzy binary, retaining the PID, topic arguments and stdout/stderr pipes. Launch now owns both bridge children and reads their pipes. The pose action can still be labelled `bash-N`. The process snapshot must show the actual bridge executable and the launch leader as parent for both bridges and the server.

After model spawn and before starting the recorder, require all three live checks to pass. Use the actual Gazebo server PID and the two underlying parameter_bridge PIDs, in their PID namespace. Save the output of each check. The verifier compares path, device/inode, SHA-256 and ELF build ID and rejects an additional mapped version of the same library. The system’s co-installed 8.16.0 core or plugin fails this check.

```bash
python3 -B "$D/objects.py" maps --manifest "$B/diagnostic.json" --role sim --pid "$SIM_PID"
python3 -B "$D/objects.py" maps --manifest "$B/diagnostic.json" --role bridge --pid "$POSE_BRIDGE_PID"
python3 -B "$D/objects.py" maps --manifest "$B/diagnostic.json" --role bridge --pid "$CLOCK_BRIDGE_PID"
```

Use the ordinary recorder in another shell with the same run name, `EXPLORER=4 RUN="$RUN" bash experiments/slam/record_run.sh`. Once subscribed, use `ros2 launch nsk_swarm explore.launch.py robot_id:=4 scan_matching:=false free_space_relay:=true`. Match the registered stop schedule and orderly teardown in `experiments/corpus/run_one.py`, retaining both logs, the bag and the separate trace directory. Review RTF and interarrival distributions against both untraced K4 runs. For offline analysis use:

```bash
venv/bin/python -B "$D/verify.py" "$K4_TRACE_DIR" --bag "experiments/logs/b3test/$RUN" > "$K4_TRACE_DIR.report.json"
```

## Shutdown evidence

Save the PID snapshot before the maps checks, including on a failed gate. Always run the existing teardown in `finally`. Preserve the original failure separately from shutdown results. Keep `sim.log`, the simulator launch session's own `native/launch.log`, `processes.json` (processes and role PID lists), `acquisition.json` (leaders, leader_exit, signals and absolute trace path), and all trace files. After the launch leader exits, audit these in the fresh evidence directory `A`, including for an early stop without a bag.

```bash
shutdown_rc=0
python3 -B "$D/shutdown.py" "$A" > "$A/shutdown.json" || shutdown_rc=$?
venv/bin/python -B "$D/verify.py" "$K4_TRACE_DIR" > "$A/trace-only.report.json"
test "$shutdown_rc" -eq 0
```

Check both reports. The audit requires one matching start and exit per direct child, successful statuses and six expected filenames. It reports launch signal requests separately from exit codes. A missing child status stays unknown. The trace verifier checks contents, partials and coverage. A clean shutdown cannot clear an acquisition failure or establish event coverage.
