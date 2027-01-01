# RicocheT3K for the Valeton GP-50

Unofficial firmware that turns a Valeton GP-50 into one thing only: a **RicocheT3K** pitch shifter. Two voices, -24 to +24 semitones, and a glide under your foot.

### ▶ [Try it in your browser](https://guky667.github.io/RicocheT3K/gp50/)

Turn the knobs, press the buttons and hold the footswitch on an interactive drawing of the pedal.

![The pages on the pedal's screen](docs/screens.png)

> [!WARNING]
> **Flash at your own risk.** This is a hobby project, not a Valeton product. It isn't made, endorsed or supported by Valeton. It replaces your pedal's whole firmware, it may affect your warranty, and nobody here can promise it won't cause problems. Read the [disclaimer](#disclaimer) first.
>
> **Private build (R1.1.0i).** Tested on one pedal. For the GP-50 only: never load it on a GP-5 or any other pedal.

## What you lose

The GP-50 becomes a pitch shifter and nothing else. Amps, cabs, all other effects, presets, menus, tuner, noise gate, looper, drums and USB audio are gone until you flash Valeton's firmware again.

## Install

**There is nothing to install here, and no download is planned.** The finished file is mostly Valeton's own firmware, and sharing a changed copy needs their written permission, which we don't have. This branch holds only the manual and [notes on our own part of the work](KNOWLEDGE.md), as a record of a private hobby build.

The build that was tested is R1.1.0i: Valeton's official GP-50 **V1.1.0** firmware with RicocheT3K added and the pedal's screen and buttons reprogrammed for it.

The output level is the volume of the preset that was active when you flashed, and it can't be changed on the pedal. Pick a preset with a sensible volume first.

## Manual

### Footswitches

| | |
|---|---|
| **Left** | Bypass. The LED is green when the shifter is on. |
| **Right** | Hold to glide from Pitch 1 to Pitch 2, release to glide back. The LED is violet when it's armed (GLIDE mode). In ACTIVE mode, hold it to see the [battery](#battery). |

### Knobs and buttons

| | |
|---|---|
| **PARA**, turn | Moves the pitches you hear together, keeping the distance between them. A silent pitch stays where it is |
| **PARA**, click | STEP (whole semitones) or FLOAT (0.1 semitone steps) |
| **SAVE** | SHIFT page, the main one |
| **EXIT/BT** | GLIDE page, with the curve |
| **GLOBAL** | TONE page |
| **DRUM** | Switches between GLIDE and ACTIVE mode |

The three small knobs follow the page:

| Page | Knob 1 | Knob 2 | Knob 3 |
|---|---|---|---|
| **SHIFT** | Pitch 1 | Mix | Pitch 2 |
| **GLIDE** | Rise | Curve | Fall |
| **TONE** | Tone | Gain | Quiet |

Turn a knob fast to make bigger jumps.

### The screen

- The big numbers are the pitches: green is Pitch 1, violet is Pitch 2. When only one is heard, only that one shows. Turn the silent one and it appears faded for a moment.
- The sign between them tells you the mode: `&` is both at once (ACTIVE), `/` is a glide up, `\` a glide down and `=` a glide between two equal pitches.
- The animals follow the pitch, from a whale far below to a bee far above, with a cat at 0. The ones you can't hear are asleep. In bypass everything is grey and asleep.

### Battery

In ACTIVE mode, hold the right footswitch to see the battery.

![The battery screen: about 75%, charging and full](docs/battery.png)

- **On battery** it shows LOW, ~25%, ~50%, ~75% or ~100%. The pedal only knows these five levels, and they come from the battery's voltage, so take them as a rough guide. The level only steps down while you play.
- **Plugged in** it says CHARGING or FULL.

### The two modes

**ACTIVE** plays both pitches at once. Mix blends them: 0% is only Pitch 1, 100% is only Pitch 2. When both pitches are the same, only one voice plays, whatever the Mix. The right footswitch shows the battery here.

**GLIDE** plays Pitch 1 and bends to Pitch 2 while you hold the right footswitch.

- Both pitches are measured from your guitar's real tuning. With Pitch 1 at -4 and Pitch 2 at +12, the glide lands an octave above what you play.
- Pitch 2 sets the direction: +12 climbs, -12 dives, 0 glides back to the original pitch.
- Mix sets how much of the bend you hear at the end: 100% is a full glide, 50% keeps Pitch 1 ringing under it, 0% turns the glide off.

Each mode remembers its own Mix.

### Controls

| Control | Range | Default | What it does |
|---|---|---|---|
| Pitch 1, Pitch 2 | -24 to +24 st | -4, +12 | The two pitches |
| Mix | 0 to 100% | 100% in GLIDE, 0% in ACTIVE | See above |
| Tone | 1 to 20 kHz | 4 kHz | Above this frequency you hear your original pick attack, which keeps it crisp. At 20 kHz it reads OFF and everything is shifted |
| Gain | -12 to +12 dB | 0 dB | Input level, before the shifter. It works in bypass too |
| Quiet | ON, OFF | OFF | Turn right for ON. The animals stop moving, the screen is only redrawn when you change something, and background checks stop. It's there in case you ever hear the screen in your sound. We don't know yet if it makes a difference |
| Rise, Fall | 0 ms to 1 s | 150 ms | Time to glide there and back |
| Curve | -100 to +100 | 0 | 0 is a straight line, plus starts fast and lands softly, minus starts slowly and ends fast |

The GLIDE page draws the curve as you change it, upside down when the glide goes down and grey when no glide is ready. In STEP it's a staircase, because the glide moves in whole semitones.

### Good to know

- At 0 st your signal passes through unshifted.
- There is no Buffer knob any more. The shifter finds the shortest jump that fits the note you play, so there is nothing to set.
- In bypass the shifter stops completely. When you switch it on, you hear your dry guitar for about 26 ms while it fills up.
- Every pair of pitches we tried stays within what the pedal can process. Full chords sound best between -6 and +6. Big upward shifts are meant for single notes.
- The low-battery icon appears when the pedal runs on its battery and it's nearly empty. With Quiet on, it only updates after you change something.
- Settings save themselves shortly after a change. The pedal always wakes up with the shifter on.
- **Off:** hold SAVE + EXIT + GLOBAL for a few seconds. **On:** hold SAVE + GLOBAL.

### Settings to start with

| | Mode | Pitch 1 | Mix | Pitch 2 |
|---|---|---|---|---|
| Drop your tuning four semitones | ACTIVE | -4 | 0% | any |
| Octave below and octave above | ACTIVE | -12 | 50% | +12 |
| Tritones either side | ACTIVE | -6 | 50% | +6 |
| Whammy up an octave | GLIDE | 0 | 100% | +12 |
| Dive bomb | GLIDE | 0 | 100% | -12 |

## Going back, and recovery

To go back, flash the official V1.1.0 file in Valeton Suite, then restore your presets.

If the pedal freezes, hold SAVE + EXIT + GLOBAL to switch it off, then SAVE + GLOBAL to switch it on.

If it won't start at all, these are the [recovery steps from the Peppercorn project](https://sfranjou.com/gp50/#recovery). We haven't needed them ourselves:

1. With the pedal off, hold **both footswitches** and press and hold the **PARA** knob.
2. Connect the 9 V supply while holding all three. Let go when "Firmware Update/Restore" appears.
3. Connect USB and install the official GP-50 V1.1.0 file with Valeton Suite.

## Other devices

- [MOD Dwarf](https://github.com/guky667/RicocheT3K): the original plugin, on the `main` branch
- [Bela Gem Stereo](https://github.com/guky667/RicocheT3K/tree/Bela-Gem-Stereo): a standalone project with its own screen and gamepad

## Disclaimer

This firmware is provided "as is", without warranty of any kind. You install it at your own risk. The authors aren't responsible for a pedal that stops working, lost presets, a void warranty, damaged gear or hearing, or anything else that follows from using it. Start with the volume low.

This project isn't affiliated with, endorsed by or supported by Valeton. "Valeton" and "GP-50" are trademarks of their owner, used here only to say which pedal this is for. Please don't ask Valeton for help with it: flash their firmware back first. No Valeton firmware is included in this repository.

It isn't affiliated with or endorsed by TONE3000, MOD Audio, DigiTech or Peppercorn either.

## Credits and licence

Made by guky667 and Claude. The shifter comes from [RicocheT3K](https://github.com/guky667/RicocheT3K) for the MOD Dwarf by guky667, Gemini & Claude, whose engine is ported from the [TONE3000 plugin](https://github.com/tone-3000/tone3000-plugin). This build's engine was rewritten from the ground up and still uses that plugin's pick detector settings, match-based fades and Tone split (MIT, © 2026 TONE3000). None of this would exist without the [Peppercorn](https://github.com/sfranjou/peppercorn) SDK and research by Sebastian Franjou.

These notes are MIT, like the rest of this repository ([LICENSE](LICENSE)). The pixel font on the screen is Silkscreen by Jason Kottke (SIL Open Font License 1.1). No Valeton firmware, firmware file or installer is included.
