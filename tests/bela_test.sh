#!/usr/bin/env bash
# Bela Gem port: CC round trip, MIDI in logic, the front panel (pages, buttons, screen, settings), bit-exact audio vs the Dwarf plugin, and a compile
# check of render.cpp against stub Bela headers (x86, plus aarch64 for the Gem's Cortex-A53 if a
# cross compiler is installed). Needs: g++ and the ALSA headers (libasound2-dev).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); root=$(dirname "$here"); bela="$root/bela/RicocheT3K"
work=$(mktemp -d); trap 'rm -rf "$work"' EXIT
flags="-O3 -ffast-math -fno-finite-math-only -std=c++11 -Wall -Wno-unused-function -Wno-unused-const-variable"
g++ $flags -I "$bela" "$here/bela_test.cpp" -o "$work/bela_test"
g++ $flags -Wextra -I "$bela" "$here/bela_panel_test.cpp" -o "$work/bela_panel_test"
shots="${BELA_SHOTS:-$work/shots}"; mkdir -p "$shots"
"$work/bela_panel_test" "$shots"
"$work/bela_test"
g++ $flags -Wextra -I "$bela" "$here/bela_panel_test.cpp" -o "$work/bela_panel_test"
shots="${BELA_SHOTS:-$work/shots}"; mkdir -p "$shots"
"$work/bela_panel_test" "$shots"
g++ $flags -c -I "$here/bela_stub" -I "$bela" "$bela/render.cpp" -o "$work/render.o"
if command -v aarch64-linux-gnu-g++ >/dev/null; then
  aarch64-linux-gnu-g++ $flags -march=armv8-a -c -I "$here/bela_stub" -I "$bela" "$bela/render.cpp" -o "$work/render-arm.o"
  echo "render.cpp compiles (x86 + aarch64)"
else
  echo "render.cpp compiles (x86)"
fi
