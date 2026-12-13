#!/usr/bin/env bash
# Inputs are upstream release tarballs. Outputs are isolated under a fresh directory.
set -euo pipefail
diag=$(realpath "$(dirname "$0")")
work=$(realpath -m "$1")
sim_archive=$(realpath "$2")
bridge_archive=$(realpath "$3")
mkdir "$work"
mkdir "$work/overlay"
cd "$work"
python3 "$diag/objects.py" baseline > baseline.json
printf '%s  %s\n' 0547622b545948abb039b99c0277c5d51b6021bf3ddaa9e1a66f0b9c203eb8de "$sim_archive" \
  ac54d7588b49f052acf12e3b64022c0b1e6b5abc76316a0292bee553ed3b4345 "$bridge_archive" | sha256sum --strict -c -
tar xf "$sim_archive"
tar xf "$bridge_archive"
sim="$work/gz-sim-gz-sim8_8.15.0"
bridge="$work/ros_gz-1.0.25/ros_gz_bridge"
patch --batch -d "$sim" -p1 < "$diag/gazebo.patch"
patch --batch -d "$bridge" -p1 < "$diag/bridge.patch"
cp "$diag/k4_probe.hh" "$sim/src/"
cp "$diag/k4_probe.hh" "$sim/src/systems/pose_publisher/"
cp "$diag/k4_probe.hh" "$diag/k4_bridge.hh" "$bridge/src/"
probe="$work/overlay/libk4_timing.so"
g++ -std=c++17 -O2 -Wall -Wextra -Werror -fPIC -shared -pthread -Wl,-soname,libk4_timing.so "$diag/probe.cc" -o "$probe"
opts=(-G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF "-DK4_PROBE_LIBRARY=$probe" "-DCMAKE_INSTALL_PREFIX=$work/prefix")
cmake -S "$sim" -B sim-build -DCMAKE_POLICY_DEFAULT_CMP0079=NEW "${opts[@]}"
cmake --build sim-build -j "${K4_BUILD_JOBS:-3}" --target gz-sim8-pose-publisher-system
cmake -S "$bridge" -B bridge-build "${opts[@]}" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build bridge-build -j "${K4_BUILD_JOBS:-3}" --target ros_gz_bridge
cp sim-build/lib/libgz-sim8{,-pose-publisher-system}.so.8.15.0 bridge-build/libros_gz_bridge.so overlay/
ln -s libgz-sim8.so.8.15.0 overlay/libgz-sim8.so.8
ln -s libgz-sim8-pose-publisher-system.so.8.15.0 overlay/libgz-sim-pose-publisher-system.so
python3 "$diag/objects.py" diagnostic --overlay "$work/overlay" > diagnostic.json
LD_LIBRARY_PATH="$work/overlay:${LD_LIBRARY_PATH:-}" python3 "$diag/objects.py" load-test --manifest diagnostic.json > mapped-offline.json
