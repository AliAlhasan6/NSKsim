set -eo pipefail
test "$(df --output=avail -B1 "$1" | tail -1)" -gt 11000000000
test ! -e "$1/publish"
export TMPDIR="$PWD/$1"
export PKG_CONFIG_PATH=$(printf '%s:' /opt/ros/jazzy/opt/*/lib/pkgconfig)
test "$(pkg-config --modversion gz-transport13)" = 13.6.0
set -x
g++ -O2 -Wall -Wextra -pthread "$(dirname "$0")/publish.cc" $(pkg-config --cflags --libs gz-transport13) -o "$1/publish"
sha256sum "$1/publish"
