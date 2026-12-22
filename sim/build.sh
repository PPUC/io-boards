#!/usr/bin/env bash
# Builds the board simulator into sim/bin/ (docs/SIMULATOR.md):
#   ppuc-io-sim                       the bus and state API
#   ppuc-io-sim-board-<board type>    one per board type, started per board
#
# Usage: sim/build.sh [output dir]
set -euo pipefail
cd "$(dirname "$0")/.."
out="${1:-sim/bin}"
mkdir -p "$out"
types="IO_16_8_1 IO_16x8_matrix Out_8x10 Opto_16"
envs="-e sim"
for t in $types; do envs="$envs -e sim_$t"; done
# shellcheck disable=SC2086
pio run $envs
build="${PLATFORMIO_BUILD_DIR:-.pio/build}"
# PlatformIO names a native program program.exe on Windows (MSYS2), and the
# simulator looks for its boards with .exe there.
exe=""
if [ -f "$build/sim/program.exe" ]; then exe=".exe"; fi
cp "$build/sim/program$exe" "$out/ppuc-io-sim$exe"
for t in $types; do
  cp "$build/sim_$t/program$exe" "$out/ppuc-io-sim-board-$t$exe"
done
echo "Simulator in $out"
