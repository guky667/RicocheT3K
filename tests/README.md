# Tests

Three checks, all run by GitHub Actions on every pull request (see `.github/workflows/tests.yml`).

## Recipe check

```
python3 tests/check_recipe.py
```

Parses every TTL in `ricochet3k.mk` and checks that:
- the plugin URI is still `urn:guky667:ricochet3k`
- port indexes are in order and defaults sit inside their ranges
- every preset value fits its port
- the embedded manual decodes to a PDF
- the C++ has no stray `$` for make to eat

Needs `rdflib`.

## MIDI test

```
tests/midi_test.sh
```

Builds the engine from `ricochet3k.mk` and checks the MIDI side: the full dump on load, the CC map and 14-bit values, that nothing is sent while nothing changes, the 10 ms rate limit, footswitches being sent at once, the CC 26 resync request, and that Remote passes audio straight through and shifting resumes cleanly afterwards.

## Null test

```
tests/run.sh [REF] [--arm] [--stereo] [--new]
```

Builds the engine from `ricochet3k.mk` in the working tree and from the recipe at `REF` (default `origin/main`). Both builds run every case in `cases.txt` at 64, 128 and 256-frame blocks and log every splice. A case passes when both builds make the same splices and the outputs match to below -100 dB. `--arm` repeats this for aarch64, using the MOD builder's flags under qemu. `--stereo` (no REF) instead compares the mono output with the stereo L + R of the same recipe, and checks that Mix 0 leaves Out R silent and Mix 100 leaves Out L silent. The Classic engine is tested by default; `--new` tests the new one instead (REF must be 4.7 or later).

- **When it should pass:** performance work, refactors and anything else meant to leave the sound alone.
- **When a failure is expected:** a change that is meant to change the sound. The list of differing cases then shows which modes the change touched. Check that it matches what you meant to change.

`cases.txt` has one case per line: `sr p1 mix p2 rise curve fall step glide tone buffer pattern signal`, using the plugin's port values, with Buffer in ms. For a recipe older than 4.4 (Buffer was a list position) the driver converts the ms, so keep Buffer on the old 20–48 ms, 4 ms grid.
- **Patterns:**
  - 0 static
  - 1 footswitch taps
  - 2 pitch staircase from -24 to +24
  - 3 Buffer steps from 20 to 48 ms
  - 4 Mix sweep
  - 5 mode flips with Up taps
  - 6 P1/P2/Mix jumps
- **Signals:**
  - 0 plucks with a noise floor
  - 1 the same with chords
  - 2 plucks only
  - 3 a steady two-sine tone

Needs g++, python3 with numpy and the LV2 headers. `--arm` also needs `aarch64-linux-gnu-g++` and `qemu-aarch64`. A run takes about 10 s on x86 and about 1.5 min with `--arm`.
