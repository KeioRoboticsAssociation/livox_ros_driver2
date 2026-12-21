#!/usr/bin/env bash
# Builds the time sync harness against this package's sources and runs every
# scenario (T1-T8) at -O2, at -O3 with UBSan + ASan, and with TSan.
# No ROS install and no lidar are needed: only g++ and the Livox-SDK2 headers.
#
# Usage: test/time_sync_harness/run.sh [Livox-SDK2 include dir] [scenario...]
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
pkg=$(cd "$here/../.." && pwd)

sdk_inc=${1:-}
if [ -z "$sdk_inc" ] || [ ! -f "$sdk_inc/livox_lidar_def.h" ]; then
  for c in "$pkg/../Livox-SDK2/include" "$pkg/../livox_sdk2/include" /usr/local/include; do
    if [ -f "$c/livox_lidar_def.h" ]; then sdk_inc=$c; break; fi
  done
else
  shift
fi
if [ ! -f "$sdk_inc/livox_lidar_def.h" ]; then
  echo "Livox-SDK2 include directory not found; pass it as the first argument." >&2
  exit 2
fi
[ "${1:-}" = "$sdk_inc" ] && shift
scenarios=("$@")
[ ${#scenarios[@]} -eq 0 ] && scenarios=(T1 T2 T3 T4 T5 T6 T7 T8)

out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
srcs=("$here/time_sync_harness.cpp" "$pkg/src/comm/pub_handler.cpp"
      "$pkg/src/comm/time_sync_monitor.cpp" "$pkg/src/comm/comm.cpp")

fail=0
for flags in "-O2 -fno-strict-aliasing" \
             "-O3 -fsanitize=undefined,address -fno-sanitize-recover=all -fno-omit-frame-pointer" \
             "-O1 -g -fsanitize=thread"; do
  echo "=== g++ $flags"
  # shellcheck disable=SC2086
  g++ -std=c++14 $flags -Wall -Wextra -Wno-unused-parameter -I"$pkg/src" -I"$pkg/src/comm" \
      -I"$sdk_inc" "${srcs[@]}" -o "$out/harness" -ldl -pthread
  for t in "${scenarios[@]}"; do
    if ! TSAN_OPTIONS="halt_on_error=1" "$out/harness" "$t"; then fail=1; fi
  done
done

if [ $fail -ne 0 ]; then
  echo "SOME SCENARIOS FAILED"
  exit 1
fi
echo "ALL SCENARIOS PASSED"
