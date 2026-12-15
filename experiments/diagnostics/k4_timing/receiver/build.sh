#!/bin/bash
# Linux x86-64, Jazzy transport and the Ubuntu Noble libzmq3-dev archive.
set -eo pipefail
out=${1:?new build directory}
src=$(dirname "$0")
archive=/usr/lib/x86_64-linux-gnu/libzmq.a
mkdir "$out"
export TMPDIR=$(realpath "$out")
export PKG_CONFIG_PATH=$(echo /opt/ros/jazzy/opt/*/lib/pkgconfig | tr ' ' ':')
test "$(pkg-config --modversion gz-transport13)" = 13.6.0
test "$(dpkg-query -W -f='${Version}' libzmq3-dev)" = 4.3.5-1build2
sha256sum "$archive"
# Keep the vendor DSO unchanged. The executable supplies the archive's public
# ZeroMQ functions to that DSO. Only the test executable wraps internal calls.
read -ra flags <<< "$(pkg-config --cflags --libs gz-transport13)"
libs=(-no-pie '-Wl,--export-dynamic-symbol=zmq_*' -Wl,--whole-archive)
tail=(-Wl,--no-whole-archive -lgssapi_krb5 -lsodium -lpgm -lnorm -lbsd)
g++ -O2 -Wall -Wextra -pthread -c "$src/fixture.cc" "${flags[@]}" -o "$out/main.o"
link=(g++ -pthread "$out/main.o" "${flags[@]}")
"${link[@]}" -o "$out/stock"
"${link[@]}" "${libs[@]}" "$archive" "${tail[@]}" -o "$out/base"
objcopy --redefine-sym zmq_msg_recv=fixture_real_recv "$archive" "$out/test.a"
g++ -O2 -Wall -Wextra -pthread -c "$src/taps.cc" "${flags[@]}" -o "$out/taps.o"
"${link[@]}" "$out/taps.o" "${libs[@]}" "$out/test.a" "${tail[@]}" \
  -Wl,--wrap=_ZN3zmq6pipe_t5writeEPKNS_5msg_tE,--wrap=_ZN3zmq6pipe_t5flushEv -o "$out/probe"
