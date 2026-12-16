# Shared bridge service controls

Offline synthetic test on the original Ubuntu host. This extends the [receiver bridge fixture](../README.md) with one private shared-library variant per measurement setting. Reuse its exact parameter_bridge executable, existing R/D and B/P taps and publisher. The retained Ninja commands are read only. The first link must reproduce the original diagnostic library byte for byte. Only the four factory translation units used by the 26 arguments are recompiled against a private copy of factory.hpp. No installation or launch changes.

## Reproduce from the repository root

Use normal Python with assertions and local sockets. Use a fresh path on the Ubuntu SSD. Reserve 1 GB above the 10 GB floor before compiling. The full sequence includes a 2 ms pilot, a 10 ms control series, then six alternating matched passive pairs with no injected stalls. Run the pairs without concurrent analysis work.

```bash
set -eo pipefail
L=experiments/logs/b3test
S=experiments/diagnostics/k4_timing/receiver/bridge/service
X=$L/room74_k4_isolation_7965251
W=$L/room74_k4_bridge_b8ce6ef
test "$(df --output=avail -B1 "$L" | tail -1)" -gt 11000000000
echo "b01b235ce1560d818e49a576462ad98fe6ddb90f657dcab52737ec39bcb95318  $X/SHA256SUMS" | sha256sum -c -
sha256sum --strict -c --quiet "$X/SHA256SUMS"
sha256sum --strict -c --quiet "$W/SHA256SUMS"
sha256sum --strict -c --quiet "$W/source.sha256"
(cd "$L/room74_k4_timing_b2d77ba" && sha256sum --strict -c --quiet SHA256SUMS)
Y=$(mktemp -d "$L/room74_k4_service.XXXXXXXX")
python3 -B "$S/build.py" "$Y/build" factories > "$Y/factories.log" 2>&1
python3 -B "$S/build.py" "$Y/build" link-pilot > "$Y/link.log" 2>&1
mkdir "$Y/sparse"
cp "$Y"/build/*.o "$Y/sparse/"
python3 -B "$S/build.py" "$Y/sparse" link > "$Y/sparse.log" 2>&1
(
  source /opt/ros/jazzy/setup.bash
  python3 -B "$S/run.py" "$Y/build" "$Y/controls" controls 2>&1 | tee "$Y/controls.log"
  python3 -B "$S/run.py" "$Y/sparse" "$Y/tests" controls 2>&1 | tee "$Y/tests.log"
  python3 -B "$S/run.py" "$Y/sparse" "$Y/pairs" measure 2>&1 | tee "$Y/pairs.log"
)
venv/bin/python -B "$S/check.py" "$Y" "$Y/audit" | tee "$Y/audit.log"
```

For read-only analysis use the last command with Y set to experiments/logs/b3test/room74_k4_service_d36f0be and a fresh output directory outside Y. Check the original manifest from the repository root.

## Boundaries and limits

A callback scope brackets the typed Gazebo subscription body, including conversion and ROS publication. Dispatch, decoding before the body, return overhead and gaps between callbacks are outside it. Thread CPU spans are nested just inside monotonic wall spans. The extra sampling thread targets the first callback TID and the verifier requires every callback to match the K4 final-read TID. If the TIDs differ the evidence is invalid. No scheduler tracepoints or host changes. The worker samples only the target's schedstat and stat state. It starts after the first callback and may stop when the task disappears. Consecutive cumulative values can reflect delayed accounting. Never infer exact switch times or add overlapping per-pose durations.

Controls use the robot 0 Pose at stamp 3 s. Work spins for 150 wall ms. Runnable uses a 148 ms deadline and five temporary rivals on one CPU, restoring the reader's original affinity. Sleep requests 150 ms in the same callback. Outside uses the original receiver's 165 ms post-read control before dispatch, plus its separate 35 ms pre-flush control at 2 s. The passive library omits the new controls at compile time. The executable's original controls are disabled except for outside. Off uses the prior diagnostic library, retaining all original taps.

The native little-endian records are 48 bytes each. callbacks.bin uses five 64-bit fields for header stamp, monotonic entry and exit, and thread CPU at entry and exit, followed by two 32-bit integers for TID and topic index. samples.bin uses monotonic bounds, cumulative CPU, runnable wait and slice count, then TID and ASCII state. The footer records the topic index in registration order, attempted and completed spans, overflow, worker CPU and any injection. The 2,000,000 span and 1,000,000 sample arrays consume up to 144 MB of address space before output. Shutdown writes used records only. Require a completed footer, matched counts, single supported publisher connection, no reconnects and ordered joins. These controls cover fixture shutdown with a drain interval. They do not qualify concurrent export during a live shutdown.
