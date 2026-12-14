#!/usr/bin/env bash
# A private headless install prefix. Leave both the build and Jazzy untouched.
set -euo pipefail
overlay=$(realpath -e "$1/overlay")
prefix=$2
vendor=/opt/ros/jazzy/opt/gz_sim_vendor
test -f "$overlay/libgz-sim-pose-publisher-system.so"
mkdir "$prefix"
mkdir -p "$prefix/lib/gz-sim-8"
ln -s "$vendor/share" "$prefix/share"
ln -s "$overlay" "$prefix/lib/gz-sim-8/plugins"
