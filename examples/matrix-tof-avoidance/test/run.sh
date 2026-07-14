#!/usr/bin/env bash
# run.sh: build and run the matrix-tof-avoidance host-side test suite.
#
# Plain host gcc, no Ruby/Ceedling/Unity toolchain required — see
# test/README.md for why. Run from anywhere; paths are resolved relative to
# this script's own location.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FW_ROOT="$(cd "$HERE/../../.." && pwd)"
BUILD_DIR="$HERE/build"

mkdir -p "$BUILD_DIR"

gcc \
  -std=c11 -Wall -Wextra -Wno-unused-parameter \
  -O0 -g \
  -DUNIT_TEST_MODE \
  -I "$HERE/stubs" \
  -I "$FW_ROOT/src/deck/drivers/interface" \
  -o "$BUILD_DIR/test_tof_process" \
  "$HERE/test_tof_process.c" \
  -lm

"$BUILD_DIR/test_tof_process"
