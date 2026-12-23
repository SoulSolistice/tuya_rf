#!/usr/bin/env bash
# Shows what tuya_rf does without a radio at hand: the old and the new receiver in
# the same noise, then the log of the component on a stand-in for the CMT2300A. Run
# from the repo root. On Windows without g++ it runs in WSL.
set -euo pipefail
if ! command -v g++ >/dev/null && command -v wsl >/dev/null; then
  exec wsl -- bash tests/demo.sh
fi
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
flags=(-std=c++17 -O2 -pthread -I components/tuya_rf -I tests/stubs -I tests/bench)
g++ "${flags[@]}" tests/bench/receiver_bench.cpp -o "$out/bench" &
g++ "${flags[@]}" tests/test_component.cpp -o "$out/component" &
wait
"$out/bench" --demo
echo
"$out/component" --demo
