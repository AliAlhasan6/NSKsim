# Shared bridge shutdown fixture

Offline only. Run at the repository root with the verified Ubuntu builds, ROS Jazzy and local sockets. No simulator or bag. The patches apply to fresh copies to keep the retained source manifests reproducible. The factory input is the verified service build's generated header. Only the four factory units for these 26 arguments are rebuilt. The private library needs the gate exported by the matching private executable. Never mix with the old pair. The supervisor patch retains the prefix, both pipes, PID checks, ROS launch action and deadlines.

## Reproduce

```bash
set -eo pipefail
L=experiments/logs/b3test
J=experiments/diagnostics/k4_timing/receiver/bridge
F=$J/boundary
E=$L/room74_k4_export_d92645b
test "$(df --output=avail -B1 "$L" | tail -1)" -gt 11000000000
echo "4e46c386d1bf41c2d30350d63d0dcc4342887ae7debeec4efd9bae50d9f6f49d  $E/SHA256SUMS" | sha256sum -c -
for f in "$E/SHA256SUMS" "$E/source.sha256" "$L/room74_k4_bridge_b8ce6ef/SHA256SUMS" \
         "$L/room74_k4_service_d36f0be"/{SHA256SUMS,source.sha256}
do
    sha256sum --strict -c --quiet "$f"
done
(cd "$L/room74_k4_timing_b2d77ba" && sha256sum --strict -c --quiet SHA256SUMS)
venv/bin/python -B "$J/export/audit.py" "$E/full" | cmp - "$E/full.json"
Q=$(mktemp -d "$L/room74_k4_boundary.XXXXXXXX")
python3 -B "$F/build.py" "$Q" compile > "$Q/compile.log" 2>&1
python3 -B "$F/build.py" "$Q" link > "$Q/link.log" 2>&1
patch --fuzz=0 -o "$Q/run.py" "$J/export/run.py" "$F/run.patch"
(
    source /opt/ros/jazzy/setup.bash
    for mode in during active flight passive interrupt
    do
        python3 -B "$Q/run.py" "$Q" "$mode" 2>&1 | tee "$Q/$mode.log"
    done
)
for mode in during active flight passive
do
    venv/bin/python -B "$F/check.py" "$Q/$mode" > "$Q/$mode.json"
done
rc=0
venv/bin/python -B "$F/check.py" "$Q/interrupt" > "$Q/interrupt.json" || rc=$?
test "$rc" = 1
venv/bin/python -B "$F/test_check.py" "$Q" | tee "$Q/negative.log"
```

## Interpretation

* The spinner returning closes admission under the same mutex used by each writer. The host CLOCK_MONOTONIC cutoff belongs to that critical section. Drained means the last scope has released the mutex after its stores. Joined includes the sampler thread's exit. Pending counts scopes, not keys. No wait holds the mutex against returning writers. A stuck writer leaves incomplete evidence under the unchanged launch escalation.
* The ZeroMQ I/O thread admits R at flush, including all keys in its batch. Frame assembly is thread-local with immutable topic configuration kept for process lifetime. The reader admits D after final receive and parsing, O for other completed messages, and C separately before the callback span. D's recorded time can precede admission. C covers entry, B, P, ROS publication and exit. Rejection bypasses tracing while forwarding still runs. S covers each sampler read and row store. Gate storage remains valid during static destruction. The original exporter adds final calibrations only after drain and join.
* Each publisher writes stamp, monotonic send and return times independently. Only the first 64 unique K4 stamps belong to the registered window. Every one must join through R, D, C, B, P and exit. Any stage may omit only an ordered suffix outside that window. Passive has no per-attempt witness, so a missing suffix alone cannot establish why a stage is absent. Never infer live losses or exclusions from this artificial ordering.
* The witness executable adds a separate flushed journal and synchronization points. The library, receiver, main, probe and sampler are shared with passive. Journal columns are monotonic ns, TID, action, stage and key or occupancy. + admits, - completes after stores, x rejects, K closes, H and U hold and release after B, F marks callback file closure, Z confirms the final rejected callback. The publisher sends 9999999999 only after join. During waits for the supervisor to hash closed files before that send. Interrupt stops itself after closing callbacks.bin and leaves normal launch escalation in force. Timing and the tail length vary. Do not compare instrumented latencies with passive.
* For live review require an independently registered window and a cutoff after its end. Check child status, all footers, capacities, admitted versus finished counts and per-stage joins. Keep any unresolved window gaps incomplete. A passive boundary proves writer completion only, without guaranteeing that emitted traffic reached the destination.
