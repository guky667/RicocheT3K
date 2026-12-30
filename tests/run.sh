#!/usr/bin/env bash
# Bela Gem port checks:
#   1. the engine and control table are untouched copies of the Dwarf plugin's (tools/sync_engine.py)
#   2. the front panel: pages, buttons, screen, settings (panel_test.cpp)
#   3. CC round trip, MIDI logic and bit-exact audio against the plugin (port_test.cpp)
#   4. render.cpp compiles against stub Bela headers (x86, plus aarch64 if a cross compiler is installed)
# Set BELA_SHOTS to a folder to keep the panel screens as PGM images.
# Needs: g++, python3, the ALSA and LV2 headers (libasound2-dev lv2-dev), and the main branch fetched.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); root=$(dirname "$here"); gem="$root/RicocheT3K"
work=$(mktemp -d); trap 'rm -rf "$work"' EXIT
flags="-O3 -ffast-math -fno-finite-math-only -std=c++11 -Wall -Wno-unused-function -Wno-unused-const-variable"
python3 "$root/tools/sync_engine.py" --check
python3 "$root/tools/sync_engine.py" --plugin "$work/plugin_engine.cpp"
g++ $flags -Wextra -I "$gem" "$here/panel_test.cpp" -o "$work/panel_test" & a=$!
g++ $flags -I "$gem" -I "$work" "$here/port_test.cpp" -o "$work/port_test" & b=$!
g++ $flags -c -I "$here/bela_stub" -I "$gem" "$gem/render.cpp" -o "$work/render.o" & c=$!
wait $a; wait $b; wait $c
shots="${BELA_SHOTS:-$work/shots}"; mkdir -p "$shots"
"$work/panel_test" "$shots"
"$work/port_test"
if command -v aarch64-linux-gnu-g++ >/dev/null; then
  aarch64-linux-gnu-g++ $flags -march=armv8-a -c -I "$here/bela_stub" -I "$gem" "$gem/render.cpp" -o "$work/render-arm.o"
  echo "render.cpp compiles (x86 + aarch64)"
else
  echo "render.cpp compiles (x86)"
fi
