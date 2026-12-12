#!/usr/bin/env bash
# Builds the closed-loop node simulator without ROS (needs g++ and OpenCV 4).
#   bash test/node_sim/build.sh [landing_node.cpp to test] && /tmp/node_sim --fuzz 100
set -euo pipefail
PKG="$(cd "$(dirname "$0")/../.." && pwd)"
NODE="${1:-$PKG/src/landing_node.cpp}"
OUT="${OUT:-/tmp/node_sim}"
WORK="$(mktemp -d)"
cp "$PKG/test/node_sim/node_sim.cpp" "$WORK/node_sim.cpp"
mkdir -p "$WORK/src"
cp "$NODE" "$WORK/src/landing_node.cpp"
sed -i.bak 's#"../../src/landing_node.cpp"#"src/landing_node.cpp"#' "$WORK/node_sim.cpp"
g++ -std=c++17 -O2 -Wall -Wno-subobject-linkage \
    -I"$PKG/test/node_sim/fake_ros" -I"$PKG/include" $(pkg-config --cflags opencv4) \
    -DSAFE_LANDING_TEST_DATA="\"$PKG/test/data\"" -DSAFE_LANDING_CONFIG="\"$PKG/config\"" \
    -I"$WORK" "$WORK/node_sim.cpp" \
    "$PKG/src/feel.cpp" "$PKG/src/geometry.cpp" "$PKG/src/link_failsafe.cpp" \
    "$PKG/src/look.cpp" "$PKG/src/look_bare.cpp" "$PKG/src/motion.cpp" \
    $(pkg-config --libs opencv4) -o "$OUT"
rm -rf "$WORK"
echo "built $OUT"
