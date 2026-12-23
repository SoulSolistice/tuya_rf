#!/usr/bin/env bash
# Host tests of tuya_rf: its framework-free parts, and the component itself on
# stand-ins for ESPHome (tests/stubs). Run from the repo root.
#
#   tests/run_tests.sh                  every tests/test_*.cpp, each built on its own
#   tests/run_tests.sh receive signal   only these
#
# A new test needs no edit here. On Windows without g++ it runs in WSL.
set -euo pipefail
if ! command -v g++ >/dev/null && command -v wsl >/dev/null; then
  exec wsl -- bash tests/run_tests.sh "$@"
fi
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
if [ $# -eq 0 ]; then
  sources=(tests/test_*.cpp)
else
  sources=("${@/#/tests/test_}")
  sources=("${sources[@]/%/.cpp}")
fi
for src in "${sources[@]}"; do
  bin="$out/$(basename "$src" .cpp)"
  g++ -std=c++17 -O1 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
    -I components/tuya_rf -I tests/stubs -I tests/bench "$src" -o "$bin"
  "$bin"
done
