# K4 isolation comparison

This offline extension reuses the [bridge fixture](../README.md) probe binary, overlay and receiver format. It needs the local retained build, run 03 evidence, Jazzy Python bindings, project venv and loopback sockets. Use the repository root, an empty new destination on the Ubuntu SSD and normal Python with assertions enabled. Keep the 10 GB floor plus a 500 MB working budget. No build, simulator, bag player or corpus runner is involved.

Preflight accepts the pinned baseline and its immediate successor if only this diagnostic directory changed. For a read-only analysis repeat use the last analysis command with the original quiet/ directory and a fresh destination. The recorded experiment is under `experiments/logs/b3test/room74_k4_isolation_7965251/`.

```bash
set -eo pipefail
I=experiments/diagnostics/k4_timing/receiver/bridge/isolation
X=$(mktemp -d experiments/logs/b3test/room74_k4_isolation.XXXXXXXX)
bash "$I/preflight.sh" "$X" | tee "$X/preflight.log"
mkdir "$X/load"
venv/bin/python -B "$I/select_load.py" "$X/load" | tee "$X/load/selection.log"
(
  source /opt/ros/jazzy/setup.bash
  python3 -B "$I/run_pairs.py" "$X/load" "$X/pilot" pilot
)
venv/bin/python -B "$I/analyze.py" "$X/pilot" "$X/pilot-check" --pilot
(
  source /opt/ros/jazzy/setup.bash
  python3 -B "$I/run_pairs.py" "$X/load" "$X/runs" measure
)
venv/bin/python -B "$I/analyze.py" "$X/runs" "$X/verified"
```

## Interpretation

- Divide the run 03 registered stamp interval into 150 half-open eight-second windows. Count non-K4 events in the busiest rolling 50 wall ms within each using ROS publication times. Choose the closest peak to the median, breaking ties by proximity to median window duration, then the largest peak. The separate clock-based proxy in windows.csv tests how much clustering is supported by stamp cadence alone.
- Use only timing and topic structure from the recording. Keep K4 on its recorded E offsets mapped through local calibration. Feed the other topics' downstream publication offsets to the synthetic source. This tests a clustering pattern. Those offsets already reflect original service, so they cannot identify simulator source timing or establish the cause of an episode.
- Stream numbers index the run 03 pose bridge argv excluding the executable, starting at zero. Streams 25–28 denote four odom TF sources on argument 25. Add 0–3 ns to the TF stamps only to distinguish them after conversion. Five command endpoints stay configured and idle. In particular there is no ROS command source. Do not equate all recorded TF traffic with bridge input.
- One local Gazebo publisher pre-serializes fixed synthetic messages and measures E just before publish_raw. An independent ROS subscriber timestamps raw callback entry. The graph is checked before and after each arm. The original fixture's direct binary runs under a Python parent with one private partition and localhost ROS discovery for the observer. Each arm gets a distinct domain. No artificial holds or loader debugging. Check the original binding evidence as well as current process maps, since loaded DSOs alone do not prove symbol resolution.
- Each arm writes the actual arguments, PID, parent, live object identities, maps, graph, scheduling settings, CPU, payload digest, send and receive logs and traces. CPU_ms sums wait4 user and system time from startup through exit for all bridges. active_CPU_ms uses process ticks from release through publisher drain and exit. It excludes observer and source CPU. The 100 Hz tick resolution is coarse.
- Analysis requires complete unique ordered joins on topic and stamp. R spans the flush. Cap visibility at D for overlapping brackets. All quantiles use linear interpolation. The RD_lo and RD_hi columns bound service. Count strictly above 100 wall ms independently at each bound. In pairs.csv deltas are B minus A. The lower and upper delta columns use opposite endpoints. The other_E_to_source columns bound E to DDS source time via the host writer's realtime calibration. E_to_observer includes ROS transport, queueing and Python dispatch. All latency summaries use wall ms. No simulation-time gate is evaluated.
