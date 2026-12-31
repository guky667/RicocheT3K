#!/usr/bin/env bash
# Null test: checks that ricochet3k.mk in the working tree makes the same splices as a reference version.
# Usage: tests/run.sh [REF] [--arm] [--stereo] [--new]
#   REF       git ref of the reference recipe (default: origin/main, or main if there is no remote)
#   --arm     also cross-compile for aarch64 with the MOD builder's flags and run under qemu (slower)
#   --stereo  no REF: compares the working tree's mono output with its stereo L+R (same splices,
#             same sound), and checks that Mix 0 leaves the right output silent and Mix 100 the left
#   --new     run the new engine (4.7+) instead of the classic one; REF must have it too
# Needs: g++, python3 + numpy, the LV2 headers; for --arm, aarch64-linux-gnu-g++ and qemu-aarch64.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd); root=$(dirname "$here")
ref=origin/main; git -C "$root" rev-parse -q --verify origin/main >/dev/null || ref=main; arm=0; stereo=0; classic=1
for a in "$@"; do case $a in --arm) arm=1 ;; --stereo) stereo=1 ;; --new) classic=0 ;; *) ref=$a ;; esac; done
work=$(mktemp -d); trap 'rm -rf "$work"' EXIT

# Pull the C++ out of a recipe and log each splice (position, jump) where the voice commits to it.
extract() {
  awk '/^define RICOCHET3K_CPP/{f=1;next} f&&/^endef/{f=0} f' \
    | sed 's/^\( *\)\(v->sc\.jump = .*\)$/\1\2 R3K_LOG(v->sc.now0, v->sc.bestD);/; s/^\( *if (H\.plan(now, picked, hs)) {\)/\1 R3K_LOG(now, int(H.cut ? H.rC : H.rB));/'
}
extract < "$root/ricochet3k.mk" > "$work/new.cpp"
if [ $stereo = 1 ]; then cp "$work/new.cpp" "$work/ref.cpp"; else git -C "$root" show "$ref:ricochet3k.mk" | extract > "$work/ref.cpp"; fi
for f in ref new; do
  n=$(grep -c R3K_LOG "$work/$f.cpp" || true)
  [ "$n" -ge 1 ] || { echo "no splice hook found in $f recipe" >&2; exit 1; }
done

flags="-O3 -ffast-math -fno-finite-math-only -std=c++17"
armflags="-O3 -mcpu=cortex-a35 -ffast-math -fno-finite-math-only -ftree-vectorize -funroll-loops -std=c++17 -static"
targets="x86"; [ $arm = 1 ] && targets="x86 arm"
for t in $targets; do for bs in 64 128 256; do for f in ref new; do
  # Buffer is a whole-ms port since 4.4, an index before; the driver converts for old recipes.
  ms=0; grep -q kWinMinMs "$work/$f.cpp" && ms=1
  st=0; [ $stereo = 1 ] && [ $f = new ] && st=1
  if [ $t = x86 ]; then g++ $flags -DBS=$bs -DBUF_MS=$ms -DCLASSIC=$classic -DSTEREO=$st -DSRC="\"$work/$f.cpp\"" "$here/driver.cpp" -o "$work/$t-$f-$bs" &
  else aarch64-linux-gnu-g++ $armflags -DBS=$bs -DBUF_MS=$ms -DCLASSIC=$classic -DSTEREO=$st -DSRC="\"$work/$f.cpp\"" "$here/driver.cpp" -o "$work/$t-$f-$bs" & fi
done; done; done; wait

: > "$work/jobs"
for t in $targets; do run=""; [ $t = arm ] && run="qemu-aarch64 "
  for bs in 64 128 256; do i=0
    grep -v '^#' "$here/cases.txt" | while read -r c; do i=$((i+1))
      for f in ref new; do echo "$run$work/$t-$f-$bs $c $work/$t-$bs-$i-$f.raw $work/$t-$bs-$i-$f.log" >> "$work/jobs"; done
    done
  done
done
xargs -P "$(nproc)" -I{} sh -c '{}' < "$work/jobs"
python3 "$here/compare.py" "$work" "$here/cases.txt" $targets
if [ $stereo = 1 ]; then python3 "$here/compare.py" --channels "$work" "$here/cases.txt" $targets; fi
