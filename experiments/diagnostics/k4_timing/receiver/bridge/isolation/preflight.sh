set -eo pipefail
X=$1
L=experiments/logs/b3test
A=$L/b3test_room74_k4_timing_03_evidence
W=$L/room74_k4_bridge_b8ce6ef
git branch --show-current
git rev-parse HEAD
git status --short
git diff --exit-code
git diff --cached --exit-code
test "$(git branch --show-current)" = main
base=7965251052cf4c0b99f165e8c9646e10f59ee309
if [ "$(git rev-parse HEAD)" != "$base" ]; then
  # Permit the one diagnostic-only extension on top of the original baseline.
  test "$(git rev-parse HEAD^)" = "$base"
  git diff --exit-code "$base" HEAD -- . ':(exclude)experiments/diagnostics/k4_timing/receiver/bridge/isolation'
fi
df -B1 "$X"
# 6 pairs x 2 arms x 2 workloads + pilots, <10 MB/arm, 200 MB cushion.
test "$(df --output=avail -B1 "$X" | tail -1)" -gt 10500000000
echo "c31d52009f3c426292e794d8a7da55c299e5a2a337d4e98ae216cb9210acc67d  $A/SHA256SUMS" | sha256sum -c -
test "$(wc -l < "$A/SHA256SUMS")" = 124
for file in "$A/SHA256SUMS" "$W/SHA256SUMS" "$W/source.sha256"; do
  sha256sum --strict -c --quiet "$file"
  sha256sum "$file"
  wc -l "$file"
done
venv/bin/python -B "$L/room74_k4_r10_2566c29/reconstruction/planner.py" | tee "$X/planner-before.txt"
cmp "$A/planner-after.txt" "$X/planner-before.txt"
echo PASS
