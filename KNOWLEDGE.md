# RicocheT3K on the Valeton GP-50: what we learned

These are engineering notes from turning a Valeton GP-50 into a RicocheT3K-only pedal (December 2026,
guky667 and Claude). They cover our own side of the work: porting the shifter, the design of the
controls, testing and latency. The build itself is private.

No firmware, installer, firmware source or Valeton code is included, and details of how Valeton's
firmware works inside are left out on purpose. [Why](#what-isnt-here-and-why) is at the end.

Hobby research, not affiliated with or endorsed by Valeton. "Valeton" and "GP-50" are trademarks of
their owner. Modifying your pedal's firmware is at your own risk.

## Where it ended up

| Build | What it was | Outcome |
| --- | --- | --- |
| R1.1.0a (test1) | Official V1.1.0 + RicocheT3K as one extra effect in the DLY block, -24..+12 st, one voice, Dry level | Worked first time, "sounds perfect". The buzz heard on the Dwarf rig was gone |
| R1.1.0b (test2) | Effect moved to the PRE block, -12..+12, two entries: full splice search and a lighter "Lite" search | Stress-tested, "10/10". A rare xrun tick on clean tones only, inaudible on high gain |
| R1.1.0c (solo1) | Pedal does only RicocheT3K: one voice + Dry, own screen and buttons, everything else stripped | No xrun tick. Kept as a fallback |
| R1.1.0d (solo2) | Two voices + Mix + Glide, as close to the Dwarf plugin as the pedal allows; no Dry control | Owner: "absolutely glorious", every mode works |
| R1.1.0f (solo4) | -24..+24 st, Tone up to 20 kHz (off), Gain, a new screen with animals and a power-on animation | Loved, but +24 warbled at the default Buffer |
| R1.1.0g (solo5) | Search work spread over more blocks; the shifter stops completely in bypass | +24 "pristine". Kept as the fallback |
| R1.1.0h (solo6) | A new engine, no Buffer, and a Quiet switch | "Titanic success", crisper and snappier, most of all on low shifts. Kept as the fallback |
| **R1.1.0i (solo7)** | One voice for equal pitches, a battery screen, SHIFT and TONE buttons swapped | On the owner's pedal now: "all's good" |

The manual for R1.1.0i is in [README.md](README.md), and its screen can be [tried in a browser](https://guky667.github.io/RicocheT3K/gp50/).

## The platform

- **Audio:** fixed at **44.1 kHz, 64-frame blocks**.
- **Processor:** a Cortex-M4F with an FPU runs the audio.
- The open **[Peppercorn SDK](https://github.com/sfranjou/peppercorn)** (MIT) by Sebastian Franjou is
  the public documentation for custom effects on the GP-50. None of this would exist without it. It
  works with V1.1.0 only, and a Valeton update would most likely remove added effects.
- **Never flash a GP-5 image on a GP-50.**

## The new engine (R1.1.0h and R1.1.0i)

The shifter was rebuilt from first principles, one step at a time, first as a test plugin on the MOD
Dwarf and then on the pedal. The basic idea is unchanged: read the last few milliseconds at another
speed, and jump by whole cycles of the sound to stay close to now. What changed is when and how far
it jumps.

- **The shortest jump that works.** The old engine let the delay grow to the Buffer setting and then
  looked for the best jump. This one jumps by a single cycle as soon as one fits. When the shift goes
  up, it jumps just before it runs out of sound. The delay follows the note, so Buffer has nothing
  left to do. A 40 ms limit catches sounds with no clear cycle.
- **A fixed amount of search work.** Finding a jump means comparing 12 ms of sound with itself at
  many distances. Both voices share one budget per sample, and a search starts up to 10 ms before its
  result is needed. The work can't pile up in one block.
- **Picks go first.** A new pick makes both voices jump to within 4 ms of the freshest usable sound,
  with a 2 ms fade.
- **Fades by situation.** 2 ms for 60 ms after a pick, then 30 to 60 ms while the note rings. The
  level is corrected for how alike the two spots are.
- **What it costs.** Low notes sit a little further behind while they ring, though not at the pick.
  Notes at +12 and above can settle about 1 ms later than before, and some held chords at small
  shifts ripple slightly more. Big upward shifts of full chords stay the weak spot.

Load on the pedal, in thousands of cycles per block (emulated, average / peak on a steady low A). The
sound starts to warble above about 146:

| Pitches | R1.1.0g, Buffer 23 | R1.1.0h |
| --- | --- | --- |
| -4 | 43 / 71 | 51 / 86 |
| +24 | 100 / 117 | 54 / 72 |
| -4 and +24 | 121 / 153 | 82 / 112 |

The worst of the 15 pairs we tried peaked at 125 (-12 and +12 on a low E). Giving the same engine
unlimited search time made practically no difference in simulation. The one visible exception was
-12 and +12 on low strings, where a few jumps around the pick are less exact.

**How a jump is chosen.** Each distance gets a score from 0 to 1 for how alike the two stretches of
sound are. A rough pass finds the peaks, and any peak above 0.75 is checked precisely, up to four per
search. The first to reach 0.90 wins. If none does before the jump is due, the best one is used with a
longer fade. In simulation, single notes pass on the first check about 94% of the time and chords 60
to 75%. Limits from 0.85 to 0.97, more checks and unlimited search time barely changed the average
match.

**Equal pitches (R1.1.0i).** Two voices at the same pitch don't jump at the same moments, so they can
sit a millisecond or so apart, and at a middle Mix that is a faint comb filter. In ACTIVE mode with Mix
below 100%, equal pitches now play one voice. All other settings we compared were bit-identical to
R1.1.0h.

**Quiet** stops everything optional: animations, regular checks, and any redraw nobody asked for.
Whether that lowers audible noise is unknown.

## Porting the first engine (R1.1.0a to R1.1.0g)

- The shifter was the RicocheT3K engine (`src/engine.cpp` on `main`) rewritten in C for the M4F at
  44.1 kHz. It kept the same constants in time units: 2 ms guard, 25 ms correlation window, a
  12 kHz-style coarse pass (decimate by 4), top 3 refined, 30-120 ms crossfades by match quality,
  the 4 ms / 2 ms onset splice and the 40 ms refractory period. A desktop harness compared it with
  the Dwarf engine.
- **Size:** about 10.5 KB of code and 37 KB of buffers.
- **Performance on the M4F:**
  - Keep scalar state fields first in the state struct. Cheaper addressing saved about 2k
    instructions per block.
  - Worst case, emulated: one voice about 66-92k cycles per block; two voices or glide about
    118-142k within -12..+12 st. We first put the limit at about 279k. That was wrong: playing tests
    in R1.1.0f showed warble from about 146k by the same count. An open A at +24 was clean at Buffer
    19 and warbled at 20.
  - The full search peaked around 80k instructions per block in the first two builds. The Lite
    search (fewer coarse candidates) peaked around 66k.
- **Idle:** shifting is bypassed at 0 st, and an unused voice sleeps at Mix 0% or 100%, as on the
  Dwarf.
- **Outputs:** the same mono signal on L and R. A P1-left / P2-right split was offered but not
  wanted.

## The one-pedal version: controls and design

The final build does one thing only: the shifter, with our own screen pages in the Silkscreen pixel
font. Amps, cabs, other effects, gate, looper, drums and USB audio are gone. Bypass is a 64-sample
crossfade, and settings save themselves shortly after a change.

- **Layout decided with the owner** (green #97ff38 and violet #7d6bff):
  - Left footswitch = bypass (green LED).
  - Right footswitch = hold to glide (violet LED when armed). The LED's red + blue mix shows as
    lavender, which was accepted.
  - PARA turn = moves the pitches you hear together; PARA click = STEP / FLOAT.
  - SAVE / EXIT / GLOBAL = SHIFT / GLIDE / TONE pages; DRUM = GLIDE / ACTIVE.
  - In ACTIVE mode the glide footswitch has nothing to do, so holding it shows the battery.
  - Each mode remembers its own Mix (GLIDE starts at 100%, ACTIVE at 0%).
  - With only one glide footswitch, the glide goes to Pitch 2 *with its sign* (+12 climbs, -12
    dives).
  - Only the pitches you hear are shown, always at the same size. `&` between them means both at
    once; `/` and `\` mean a glide up or down.
  - The big animals are low pitches and the small ones high; they sleep when their pitch is silent.
- **Testing before flashing:** the shifter's sound, its load and the page logic were all checked in
  emulation first. Nothing was flashed until it passed.

## Latency (measured by the owner, December 2026)

Measured with the first engine. The new engine hasn't been measured on the pedal yet.

Guitar → GP-50 → Dimehead (one NAM capture + IR), three takes:

| | GP-50 rig | Earlier Dwarf rig |
| --- | --- | --- |
| Unshifted (0 st) | ~5.7 ms (GP-50 alone ~4.3 ms) | ~7.9 ms |
| Shifted pick attack | ~7.7 ms | ~10 ms |
| Shifted note body | ~15 ms | ~17 ms |

The pick attack is what players feel, and the onset splice keeps it close to the dry path. To
measure on high gain, run the DI through the engine plus a tanh, then use whitened correlation per
pick. Reading onsets directly fails on distorted signals.

## Recovery (from the Peppercorn documentation; we never needed it)

With the pedal off, hold both footswitches and press and hold PARA. Connect the 9 V supply while
holding all three, and let go when "Firmware Update/Restore" appears. Then install the official
V1.1.0 file with Valeton Suite.

## What isn't here, and why

We looked into software copyright before deciding what to share (30 December 2026). This is our own
careful reading, not legal advice.

- **The finished firmware:** nearly all of it is Valeton's own code and data. Sharing a changed copy
  needs their written permission, and we don't have it. Being free, credited or unencrypted doesn't
  change that.
- **An installer or patch, and the source of the screen and audio routine:** no Valeton code in them,
  but they're a grey area, so they stay private too.
- **How Valeton's firmware works inside** (memory layout, file structure, button handling): EU law
  allows taking a program apart to make your own work with it, but limits passing on what you learn
  that way ([Directive 2009/24/EC, Article 6](https://www.legislation.gov.uk/eudr/2009/24/article/6)).

What is here is ours: the manual, the design, the notes on our own shifter and the measurements.
Please don't ask for the firmware file.
