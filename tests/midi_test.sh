#!/usr/bin/env bash
# Checks MIDI out (CC map, 14-bit, rate limit, dump), the resync request and Remote mode.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); root=$(dirname "$here")
work=$(mktemp -d); trap 'rm -rf "$work"' EXIT
awk '/^define RICOCHET3K_CPP/{f=1;next} f&&/^endef/{f=0} f' "$root/ricochet3k.mk" > "$work/p.cpp"
g++ -O2 -std=c++17 -DSRC="\"$work/p.cpp\"" "$here/midi_test.cpp" -o "$work/midi_test"
"$work/midi_test"
