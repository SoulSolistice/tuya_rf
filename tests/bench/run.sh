#!/usr/bin/env bash
# Builds and runs the receiver bench (receiver_bench.cpp says what it does).
# Run from the repo root; arguments go to the bench.
# On Windows without g++ it runs in WSL.
set -euo pipefail
if ! command -v g++ >/dev/null && command -v wsl >/dev/null; then
  exec wsl -- bash tests/bench/run.sh "$@"
fi
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
g++ -std=c++17 -O2 -pthread -Wall -Wextra -Werror -I components/tuya_rf -I tests/bench \
  tests/bench/receiver_bench.cpp -o "$out/bench"
"$out/bench" "$@"
