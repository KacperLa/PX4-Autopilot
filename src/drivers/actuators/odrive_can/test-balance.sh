#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
bash test-telemetry.sh
bash test-can-handle.sh
bash test-recovery.sh
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
g++ -std=c++17 -Wall -Wextra -Werror DrivePhaseTest.cpp -o "$work/phase"
"$work/phase"
rustc --edition 2024 --test -D warnings balance.rs -o "$work/tests"
"$work/tests"
rustc --edition 2024 --crate-type lib --emit obj -C panic=abort -O balance.rs -o "$work/controller.o"
bash test-wheel-bench.sh "$work/controller.o"
args=()
if [[ -n ${GTEST_ROOT:-} ]]; then
    args+=("-I$GTEST_ROOT/include" "-L$GTEST_ROOT/lib/$(g++ -dumpmachine)")
fi
g++ -std=c++17 -Wall -Wextra -Werror "${args[@]}" BalanceTest.cpp CANSimpleTest.cpp \
    "$work/controller.o" -lgtest_main -lgtest -pthread -o "$work/bridge"
"$work/bridge"
g++ -std=c++17 -Wall -Wextra -Werror CaptureTest.cpp "$work/controller.o" -o "$work/capture"
"$work/capture"
