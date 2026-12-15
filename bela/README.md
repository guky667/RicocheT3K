# RicocheT3K on the Bela Gem Stereo

The RicocheT3K pitch shifter as a Bela project. It runs the same engine as the MOD Dwarf plugin (the same code, generated from `src/engine.cpp`) and takes every control from the plugin's MIDI out. The Dwarf becomes the remote and display, and the Gem does the shifting:

```
guitar ─▶ (buffer/boost) ─▶ Gem input 1 ─▶ RicocheT3K ─▶ Gem outputs 1+2 ─▶ amp
                                              ▲
Dwarf: RicocheT3K plugin in REMOTE ── MIDI ───┘
```

## Files

| File | What it is |
| --- | --- |
| `RicocheT3K/render.cpp` | Bela glue only: audio in/out, MIDI ports, hot-plug scan |
| `RicocheT3K/R3kControls.h` | The 12 controls (ranges, defaults) and how they turn into engine parameters. No Bela, no MIDI |
| `RicocheT3K/R3kMidiMap.h` | The CC map shared with the Dwarf plugin, 14-bit pairing, MIDI out. No Bela |
| `RicocheT3K/R3kEngine.h` | The DSP. **Generated** by `python3 tools/build.py` from `src/engine.cpp`: never edit it here |

The `RicocheT3K/` folder is the whole Bela project: copy it as is.

## Install

1. Copy the project to the Gem, either by dragging the four files into a new project called `RicocheT3K` in the Bela IDE, or:
   `scp -r bela/RicocheT3K root@bela.local:Bela/projects/` (or `192.168.7.2` over USB).
2. In the IDE's project settings, set **Block size** to 16 and set the input gain for your buffered guitar signal. Optional: add `CPPFLAGS=-fno-finite-math-only` to the make parameters, so the build uses the same maths flags as MOD's builder.
3. Run it. The console prints the sample rate, the block size and every MIDI port it opens.
4. To start it at power-on, turn on **Run project on boot** in the IDE, or run `make -C ~/Bela PROJECT=RicocheT3K startup` on the Gem.

Command line instead of the IDE: `make -C ~/Bela PROJECT=RicocheT3K CL="-p 16" CPPFLAGS=-fno-finite-math-only run`.

## Connecting the Dwarf

The Gem opens **every** MIDI port it finds, at start-up and then once a second, so either USB direction works:

- **Gem USB-C → Dwarf USB-A (recommended).** The Gem shows up on the Dwarf as a class-compliant USB MIDI device, which the Dwarf's host port supports officially. The Dwarf also powers the Gem this way (500 mA max). If the Gem browns out or reboots, power it separately.
- **Dwarf USB-B → Gem USB-A.** This needs the Dwarf's USB MIDI gadget mode, which MOD says works but doesn't support officially.

On the Dwarf pedalboard:
1. Turn on **REMOTE** on RicocheT3K, so the Dwarf only sends values and passes its audio through untouched.
2. Connect the plugin's **MIDI Out** to the Gem's MIDI output port, and the Gem's MIDI input port to the plugin's **MIDI In**. The second link lets the Gem ask for a full resync.

Whenever a MIDI device appears (at boot, or when you replug the cable), the Gem sends CC 26 and the plugin answers with every value. So the Gem always matches what the Dwarf shows, whichever one boots first. Until then the Gem uses the plugin's defaults (0 st, Mix 0, so the signal passes dry).

## MIDI map (channel 1)

| CC | Control | Range | |
| --- | --- | --- | --- |
| 14 (+46) | Pitch 1 | −24 … +24 st | 14-bit |
| 15 | Mix | 0 … 100 % | |
| 16 (+48) | Pitch 2 | −24 … +24 st | 14-bit |
| 17 (+49) | Rise | 0 … 1000 ms | 14-bit |
| 18 | Curve | −100 … +100 % | |
| 19 (+51) | Fall | 0 … 1000 ms | 14-bit |
| 20 | STEP | off / on | |
| 21 | GLIDE mode | ACTIVE / GLIDE | |
| 22 (+54) | Tone | 1000 … 20000 Hz | 14-bit |
| 23 | Buffer | 20 … 60 ms (0 … 10) | |
| 24 / 25 | Glide Up / Down | momentary | |
| 26 | Resync request | any value | |

Values are scaled over each control's full range, MSB first and then the LSB on CC+32. The Gem snaps each value to the Dwarf's knob steps (0.1 st, 1 %, 5 % Curve, 100 Hz Tone), so every knob position lands on the same engine setting as on the Dwarf. `tests/bela_test.sh` checks every step of every control, and runs the plugin and the Gem side by side to check that the audio comes out bit-identical.

## The standalone pedal (screen + gamepad)

The control layer is already split for this. A panel (the 128x64 OLED and the seesaw gamepad, both on I2C) would be one more file that:
- reads buttons in an auxiliary task and calls `gControls.set(id, value, Controls::Source::Local)`. Those changes go out over MIDI too, encoded like the plugin, so a Dwarf can still follow along, and MIDI-in changes are never echoed back
- redraws the OLED when `gControls.version()` changes

I2C must stay off the audio thread, so it belongs in an auxiliary task. Controls would then need a small lock-free handoff to the audio thread: today only the audio thread touches them.

## Not checked on hardware yet

The engine, CC maths and MIDI logic are tested on a PC (see above), and `render.cpp` compiles against stub Bela headers. These parts haven't run on a Gem yet:
- opening MIDI ports at runtime from the auxiliary task, for a Dwarf that appears after the Gem has started
- the CPU load at 16-frame blocks. The engine's heaviest moment is the splice search on a pick attack, which happens within a single block
- the Gem's input gain and levels with your buffer pedal in front
