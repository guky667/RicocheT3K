# Tests

Four checks, all run by GitHub Actions on every pull request (see `.github/workflows/tests.yml`).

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

## Bela port check

```
tests/bela_test.sh
```

Checks the Bela Gem port in `bela/RicocheT3K/` against the Dwarf plugin:
- **CC round trip:** every knob value the Dwarf can send (every grid step of every control), encoded by the plugin's MIDI out and decoded by the Gem, gives the same engine parameters
- **MIDI logic:** 14-bit MSB/LSB pairing, channel 1 only, CC 26 resync, and the Gem's one outgoing message (the resync request)
- **Front panel** (`bela_panel_test.cpp`): page and control navigation, value steps in STEP and FLOAT, hold-to-repeat, the one-way Source lock, Bypass, RESYNC, dimming, the settings file round trip, and that no value is too wide for its column. It also writes the screens as PGM images (to `$BELA_SHOTS` if set)
- **Audio:** the plugin and the Gem path run side by side at 16-frame blocks through 31 knob and footswitch moves (both modes, glides, Tone, Buffer); the output must be bit-identical
- **Compile:** `render.cpp` against stub Bela headers (`bela_stub/`, same signatures as Bela's, no implementation), for x86 and aarch64

Needs g++ and the ALSA headers (`libasound2-dev`); `g++-aarch64-linux-gnu` for the ARM compile.

## Null test

```
tests/run.sh [REF] [--arm]
```

Builds the engine from `ricochet3k.mk` in the working tree and from the recipe at `REF` (default `origin/main`). Both builds run every case in `cases.txt` at 64, 128 and 256-frame blocks and log every splice. A case passes when both builds make the same splices and the outputs match to below -100 dB. `--arm` repeats this for aarch64, using the MOD builder's flags under qemu. `--stereo` (no REF) instead compares the mono output with the stereo L + R of the same recipe, and checks that Mix 0 leaves Out R silent and Mix 100 leaves Out L silent.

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
