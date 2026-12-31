# Tests

```
git fetch origin main
tests/run.sh
```

- **Copied files:** `R3kEngine.h` and the control tables match the Dwarf plugin at the commit of `main` named in `R3kEngine.h`'s first line
- **Front panel** (`panel_test.cpp`): page and control navigation, value steps in STEP and FLOAT, hold-to-repeat, the one-way Source lock, Bypass, RESYNC, dimming, the settings file round trip, and that no value is too wide for its column. It also writes the screens as PGM images (to `$BELA_SHOTS` if set)
- **CC round trip** (`port_test.cpp`): every knob value the Dwarf can send, encoded by the plugin's MIDI out and decoded by the Gem, gives the same engine parameters
- **MIDI logic:** 14-bit MSB/LSB pairing, channel 1 only, CC 26 resync, and the Gem's one outgoing message (the resync request)
- **Audio:** the plugin and the Gem path run side by side at 16-frame blocks through 31 knob and footswitch moves, with the new engine, the classic one, and switching between them; the output must be bit-identical
- **Compile:** `render.cpp` against stub Bela headers (`bela_stub/`, same signatures as Bela's, no implementation), for x86 and aarch64

Needs g++, python3, the ALSA and LV2 headers (`libasound2-dev`, `lv2-dev`), and `g++-aarch64-linux-gnu` for the ARM compile.
