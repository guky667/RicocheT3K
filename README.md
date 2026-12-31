# RicocheT3K for the Bela Gem Stereo

### ▶ [Try the screen and gamepad in your browser](https://guky667.github.io/RicocheT3K/gem/)

![The panel's screens, drawn by the real code](docs/panel-screens.png)

A low-latency pitch shifter for guitar as a standalone Bela project: two pitches from −24 to +24 semitones, blended by Mix. It runs the same two engines as the [MOD Dwarf plugin](https://github.com/guky667/RicocheT3K) (since its version 4.7: a new one, on by default, and the classic one) and takes its controls either from its own screen and gamepad or from the Dwarf plugin's MIDI out. Mono in, mono out: both pitches, already mixed, come out of output 1 (Left); output 2 stays silent.

```
guitar ─▶ (buffer/boost) ─▶ Gem input 1 ─▶ RicocheT3K ─▶ Gem output 1 (L) ─▶ amp
                                              ▲
Dwarf: RicocheT3K plugin in REMOTE ── MIDI ───┤
                                              │
front panel: 128x64 OLED + I2C gamepad ── I2C ┘   (optional; one source at a time)
```

## Files

| File | What it is |
| --- | --- |
| `RicocheT3K/render.cpp` | Bela glue only: audio in/out, MIDI ports, hot-plug scan, the panel thread |
| `RicocheT3K/R3kControls.h` | The 13 controls (ranges, defaults) and how they turn into engine parameters. No Bela, no MIDI |
| `RicocheT3K/R3kMidiMap.h` | The CC map shared with the Dwarf plugin, 14-bit pairing, the resync request. No Bela |
| `RicocheT3K/R3kPanel.h` | The front panel: pages, button handling and screen drawing. No Bela, no I2C |
| `RicocheT3K/R3kGfx.h` | 128x64 framebuffer (SSD1306 layout) and the 5x7 pixel font |
| `RicocheT3K/R3kI2c.h` | OLED and gamepad drivers over Linux i2c-dev, plus the bus scan |
| `RicocheT3K/R3kSettings.h` | The panel settings file (plain text, one `key value` per line) |
| `RicocheT3K/R3kEngine.h` | The DSP, **copied** from the Dwarf plugin on `main`: never edit it here |
| [`tools/sync_engine.py`](tools/sync_engine.py) | Brings the engine and the control ranges over from `main` |
| [`tests/`](tests/README.md) | Checks that run on every pull request |

The `RicocheT3K/` folder is the whole Bela project: copy it as is. How the engine works is explained in [INTERNALS.md](https://github.com/guky667/RicocheT3K/blob/main/docs/INTERNALS.md) on `main`.

## Install

1. Copy the project to the Gem, either by dragging the files into a new project called `RicocheT3K` in the Bela IDE, or:
   `scp -r RicocheT3K root@bela.local:Bela/projects/` (or `192.168.7.2` over USB).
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
| 23 | Buffer | 12 … 48 ms | |
| 24 / 25 | Glide Up / Down | momentary | |
| 26 | Resync request | any value | |
| 27 | Classic engine | off / on | |

Values are scaled over each control's full range, MSB first and then the LSB on CC+32. The Gem snaps each value to the Dwarf's knob steps (0.1 st, 1 %, 5 % Curve, 100 Hz Tone), so every knob position lands on the same engine setting as on the Dwarf. `tests/run.sh` checks every step of every control, and runs the plugin and the Gem side by side to check that the audio comes out bit-identical.

## Front panel (screen + gamepad)

Optional. Without a gamepad the Gem follows the Dwarf, whatever Source says.

**Hardware:** an SSD1306 128x64 OLED (Adafruit 1.3", I2C address 0x3D or 0x3C) and the Adafruit Mini I2C Gamepad (seesaw, 0x50), both on the Gem's I2C bus (3.3 V, SDA, SCL, GND; Qwiic/STEMMA QT cables chain them). Both are found on their own: the Gem looks on every `/dev/i2c-*` bus at start-up and again every 2 s, so either can be plugged in later. Addresses the system already uses (in the device tree, such as the board EEPROM at 0x50 on i2c-0) are skipped. The OLED is probed with one 0x00 byte; the gamepad with the seesaw's HW_ID handshake, and only accepted if a seesaw chip ID comes back. To pin one bus, set `kPanelBus` in `R3kI2c.h`. The console prints what the scan sees, for example `I2C scan: i2c-0:50(system) i2c-1:3d+OLED+PAD` (`(system)` = an address the board itself uses, skipped), and `panel found` once it opens the screen or pad. On the Gem Stereo this was built on, the panel is on i2c-1. 400 kHz I2C is recommended (a full screen takes about 25 ms at 400 kHz, 100 ms at 100 kHz; the screen is only sent when it changes).

**Buttons:**

| Button | Does |
| --- | --- |
| Start / Select | previous / next page |
| Y / A | previous / next control on the page |
| X / B | value up / down; hold to repeat (faster after 1.2 s, 5x bigger steps after 2 s for Pitch in FLOAT, Mix and Tone) |

**Pages:**

| Page | Left | Middle | Right | Bottom strip |
| --- | --- | --- | --- | --- |
| SHIFT | Pitch 1 | Mix | Pitch 2 | Mix position P1 ↔ P2 |
| TONE | Tone (kHz) | Step (1 st = STEP, 0.1 = FLOAT) | | Tone on a log scale |
| ENGINE | Engine: NEW or OLD (classic) | Buffer (ms), OLD only | | what the engine needs |
| GEM | Source: MIDI (Dwarf) or PAD | Bypass | MIDI link: X or B sends RESYNC | who has control |

Steps match the Dwarf's knobs: 1 st (STEP) or 0.1 st (FLOAT), 1 % Mix, 100 Hz Tone, Buffer 12 to 48 ms in 1 ms steps.

**Two engines.** NEW is the default: it follows the note more closely, plays chords cleaner and has no Buffer to set. OLD is the engine from before, unchanged. You can switch while playing. A settings file or a Dwarf plugin from before 4.7 doesn't know the switch, so the Gem then uses NEW.

**One source at a time.** With Source = MIDI the Dwarf is in control and the gamepad only browses pages, toggles Bypass and changes Source (a value button shows "DWARF HAS CONTROL"); a Dwarf change on another page shows briefly at the bottom. With Source = PAD the gamepad is in control and MIDI in is ignored. Switching back to MIDI sends CC 26, so the Dwarf sends every value and the Gem follows it again. The Gem never sends values to the Dwarf.

**Bypass** fades the shifter out and then passes the guitar straight through, with no processing (like the plugin's Remote switch). It always starts off.

**Header:** page name and page dots, then `BYP` (inverted) when bypassed, `PAD` or an inverted `DW` for the source, `STP`/`FLT` for the step mode. The screen dims after 30 s without a change and goes dark after 10 minutes; any button or Dwarf change wakes it.

**Settings** (Source and the panel's values) are saved to `/root/RicocheT3K-panel.txt` 2 s after the last change and loaded at start. With no file the Gem starts on PAD (the gamepad in control); while no gamepad is found it follows MIDI anyway. Delete the file to go back to the defaults.

**Threads:** I2C runs in its own thread and never touches the audio thread. The two share only a few atomics: the panel writes values, Source, Bypass and a resync flag; the audio thread publishes the Dwarf's values for the screen.

## Tested on hardware

- **Block size:** it runs well at 48 kHz with 16-frame blocks, with no latency you can feel. At 8 frames it drops single blocks when you pick hard with two voices, because the splice search for a pick attack happens within one block. Stay at 16. That was measured with the old engine. The new one spreads its search evenly (on a PC its heaviest 8-frame block needs between a fifth and a ninth of the old one's search work), so 8 frames may work with it, but nobody has tried it on a Gem yet.
- **Dwarf over MIDI:** the two find each other whichever one boots first.
- **Front panel:** the OLED and the gamepad are both found and feel instant.
- **Not on the Gem's own panel yet:** glides. The engine and the MIDI map have them, so the Dwarf's footswitches can send them; that path is checked on a PC only.

## Other devices

- [MOD Dwarf](https://github.com/guky667/RicocheT3K): the original plugin, on the `main` branch
- [Valeton GP-50](https://github.com/guky667/RicocheT3K/tree/GP-50): notes, manual and demo of a private build

## Credits

Made by **guky667**, with **Gemini** and **Claude**.

- **Pitch-shifter engine:** a direct port of the pitch shifter in the [TONE3000 plugin](https://github.com/tone-3000/tone3000-plugin) (MIT, © 2026 TONE3000), optimised by Claude. That is the classic engine; the new one keeps its pick detector and its match-based crossfade.
- **Glide:** inspired by the DigiTech Ricochet. Ricochet + TONE3000 = **RicocheT3K**.
- **Dual shifter:** the two pitches blended by Mix were inspired by the Valeton GP-50's shifter.

RicocheT3K is an independent project, not affiliated with or endorsed by Bela, Adafruit, MOD Audio, TONE3000, DigiTech or Valeton. TONE3000, DigiTech, Ricochet, Valeton and GP-50 are trademarks of their respective owners.

## License

MIT. See [`LICENSE`](LICENSE).
