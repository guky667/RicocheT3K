# CLAUDE.md: working on RicocheT3K

RicocheT3K is a low-latency pitch shifter for MOD devices (built and tested on the MOD Dwarf):
two pitches blended by Mix, STEP/FLOAT tuning, momentary glide footswitches with a shapeable
curve, MIDI CC out and a Remote mode. It ships as **one build recipe, `ricochet3k.mk`**, which
people upload to MOD's online builder (builder.mod.audio). The same engine also runs on a Bela
Gem Stereo (`bela/`).

It is a hobby project by guky667, built with Gemini and Claude. This file holds what earlier
sessions learned the hard way. Read it before changing anything, then read
`docs/INTERNALS.md` for how the engine works.

## The rules that matter most

1. **Never change the plugin URI `urn:guky667:ricochet3k`.** The plugin is published: a new
   URI means a different plugin, and every saved pedalboard loses it.
2. **Never edit generated files by hand.** These are `ricochet3k.mk`,
   `bela/RicocheT3K/R3kEngine.h`, and the control-table regions listed under "Generated
   files" below. Edit `src/`, then run `python3 tools/build.py`. CI fails if anything is out
   of sync.
3. **Performance work must not change the sound.** Speed-ups, refactors and cleanups must
   pass the null test bit for bit (`tests/run.sh`). A change that is meant to change the
   sound must say so in the PR, along with which test cases differ and why.
4. **Ports are append-only.** Add new ports at the end of the port list (the next free
   index). Never renumber an existing port or change what it means: saved pedalboards and
   snapshots store values by port. Changing what a port means is a breaking change that
   needs the owner's explicit yes.
5. **Keep the credits.** The engine is a port of the TONE3000 plugin's pitch shifter (MIT,
   © 2026 TONE3000). That notice must stay in the recipe header, `LICENSE`, the README
   Credits and the manual's About page. The glide is inspired by the DigiTech Ricochet and
   the dual shifter by the Valeton GP-50's shifter. Keep the "not affiliated / trademarks"
   lines that go with them.
6. **Ship through a pull request** on a branch. The owner merges after testing on real
   hardware.

## Repository map

| Path | What it is |
| --- | --- |
| `src/engine.cpp` | The whole DSP plus the LV2 glue (no DPF classes; DPF is only fetched for its LV2 headers) |
| `src/controls.py` | **The control table**: range, default, step, CC and manual text of ports 2-13 |
| `src/lv2/*.ttl` | Plugin, presets, manifest and modgui TTL |
| `src/modgui/` | Pedal face: HTML, CSS, JS, SVG knob sprite, footswitch PNG, screenshot, thumbnail |
| `src/manual/manual.tmpl.html` | Manual template, printed to `docs/RicocheT3K-manual.pdf` |
| `src/recipe.mk.in` | Recipe skeleton: DPF pin, compile and install commands, `@@BLOCK@@` markers |
| `tools/` | `build.py`, `controls_gen.py`, `manual.py`, `render_face.py`, `knob_svg.py` (see `tools/README.md`) |
| `tests/` | Null test, recipe check, MIDI test, Bela checks (see `tests/README.md`) |
| `bela/RicocheT3K/` | Bela Gem project; `R3kEngine.h` is generated from `src/engine.cpp` |
| `docs/INTERNALS.md` | Signal flow, splice search, Mix, glide, CPU: read it before touching the engine |
| `index.html` | Interactive glide curve guide, served by GitHub Pages from the repo root (keep it there) |
| `gp50/index.html` | Interactive drawing of the GP-50 build, served by GitHub Pages at `/gp50/`. The `GP-50` branch has the same file: change both |

## Everyday workflow

```
# edit src/ ...
python3 tools/render_face.py --update   # only if the face changed (re-renders screenshot, thumbnail, README image)
python3 tools/manual.py                 # only if manual, presets, control table or version changed
python3 tools/build.py                  # always: refreshes generated files, writes ricochet3k.mk
python3 tools/build.py --check          # what CI runs
python3 tests/check_recipe.py
tests/run.sh origin/main                # null test: add --arm for aarch64 under qemu, --stereo for the L+R check
tests/midi_test.sh
tests/bela_test.sh                      # needs libasound2-dev; g++-aarch64-linux-gnu for the ARM compile
```

Needs Python 3 with `rdflib` and `Pillow`, Chrome or Chromium (set `CHROME`), g++, `lv2-dev`,
and for `--arm`: `g++-aarch64-linux-gnu` and `qemu-user`. CI (`.github/workflows/tests.yml`)
runs all of it on every PR and uploads a `preview` artifact with the rendered face and manual.

### Generated files

- `src/controls.py` → the control port blocks in `src/lv2/ricochet3k.ttl`, `kCc` in
  `src/engine.cpp`, `enum Ctl` + `kCtlInfo` in `bela/RicocheT3K/R3kControls.h`, `kCcInfo` in
  `R3kMidiMap.h`, and the manual's Range column (`@@RANGE_<SYM>@@`) and CC table
  (`@@CC_TABLE@@`). To change a range, default, step or CC, edit the table only.
- `src/engine.cpp` (everything from `namespace {` up to `// MIDI out:`) → `bela/RicocheT3K/R3kEngine.h`.
- `src/**` + `docs/RicocheT3K-manual.pdf` → `ricochet3k.mk`.

## Versioning and releases

- The version lives in `src/lv2/ricochet3k.ttl` as `lv2:minorVersion 4 ; lv2:microVersion N`
  and reads as **4.N**. The manual reads it from there.
- Versions are **release numbers, not build numbers**. Bump the micro once per release, and
  keep the same number through all test builds of that release. The minor jumped from 2 to 4
  because LV2 treats odd minor versions as development releases. Don't use an odd minor.
- A README-only change (for example a new build link) is not a release: no version bump.
- Each release adds a short entry at the top of the README changelog, written for players:
  what changed, what it means at the pedal, and a "Sound check" line with the null-test
  result.
- The README's first line links the latest build URL from builder.mod.audio. The owner
  cooks the recipe and sends the link; it goes in the top line and the Install section.
- The browser caches the plugin's manual by version. To see a changed manual under the same
  version, use a private window or clear the cache.

## MOD builder and recipe gotchas

- The recipe is a Makefile. **A single `$` in any embedded text block is eaten by make.**
  `build.py` refuses one; write `$$` if you really need a dollar sign.
- Binary blocks are base64 with 76-character lines. `build.py` handles that.
- DPF is pinned at `61d38eb6...` in `src/recipe.mk.in`. Don't move the pin.
- The Dwarf's builder uses Linaro **GCC 7.5** for aarch64 (Cortex-A35), and its target flags
  include `-ffast-math -fno-finite-math-only -ftree-vectorize -funroll-loops` on top of the
  recipe's `-O3 -std=c++14`. Code must compile as C++14 under GCC 7.5 and stay correct under
  fast-math. The Bela build uses C++11, so the engine part of `engine.cpp` must stay C++11-clean.
- `-ffast-math` is what vectorises the hot `dotXY` loop (NEON `fmla`). With plain `-O3` it
  doesn't vectorise. Check performance claims with the builder's flags (`tests/run.sh --arm`
  uses them).
- The Dwarf runs at a fixed 48 kHz, with block sizes 64, 128 or 256. The output must be (and
  is) identical at every block size. The engine works internally in 16-sample sub-blocks and
  is correct down to 1-sample blocks; the Gem runs it at 16.

## Engine notes (read docs/INTERNALS.md first)

- It is a delay-line (TD-PSOLA-style) shifter. Each voice reads a shared 48 kHz ring at the
  pitch ratio and splices when the delay nears its limits (2 ms to Buffer).
- **Splice search:** a reference window (up to 25 ms) is compared by NCC against candidates.
  A coarse pass runs on a 12 kHz copy (box-averaged by 4), the top 3 are refined at 48 kHz, and
  the score is `-(1 - ncc) / jump`. The work is spread over a 4-16 ms lead with a credit
  scheme, and window energy is a sliding sum (resynced every 64 steps). This is about 90% of
  the CPU.
- **Onset detector:** a 600 Hz high-pass energy compared with the last 50 ms. It triggers an
  urgent 4 ms search and a 2 ms fade, so pick attacks stay sharp. 40 ms refractory.
- **Tone** is a crossover: below it the signal is shifted, above it the dry signal passes
  straight through. At 19950 Hz and up, everything is shifted.
- **Outputs:** Out L (port 1) = (1 − Mix) × Pitch 1 voice, Out R (port 17) = Mix × Pitch 2
  voice. L + R equals the old mono output. If `out_r` is unconnected, the plugin falls back
  to the mono path (the null test uses this).
- **Glide mode:** voice 0 holds Pitch 1; voice 1 glides from Pitch 1 to +|Pitch 2| (Up) or
  −|Pitch 2| (Down), measured from the original pitch. Mix sets how much of the glide you
  hear (0% mutes it).
- **Idle:** a voice at 0 st, or faded out by Mix, isn't processed. Remote mode fades out,
  skips all DSP and passes dry.
- **Real-time rules in `run()`:** no allocation, no locks, no I/O, no unbounded loops.
  Coefficients (Tone filter, pitch ratio) are recomputed only when their control changes.
- **Readouts:** ports 18 `splice_rate` and 19 `match` are counters for the face. They must
  never feed back into the DSP.

## Pedal face (modgui) gotchas

- **Size:** the face is 320×575. Headless Chrome renders text about 15 px shorter than the
  MOD web UI in a real browser, so leave about 25 px of headroom at the bottom or labels get
  cut off. When you change the height, keep the HTML/SVG viewBox, the outline rect, the CSS
  heights and `W, H` in `render_face.py` in step.
- **Colours:** Shift group #ff6666 and Glide group #ffff66 (they match the Dwarf's pages).
  Elsewhere the owner's signature violet #7d6bff and green #97ff38 (name, outline, dividers,
  curve graph: rise green, fall violet; REMOTE badge when on).
- **Knob:** a film strip of 65 frames. mod-ui takes the frame count from the image's
  width/height. The knob is an SVG generated by `tools/knob_svg.py`; edit the generator, not
  the SVG.
- **MIDI jacks** only show if the HTML has the `{{#effect.ports.midi.input}}` /
  `{{#effect.ports.midi.output}}` blocks.
- **Output readouts** reach the JS `change` event only through `modgui:monitoredOutputs` in
  `modgui.ttl`.
- `event.icon` is mod-ui's wrapper div, not the pedal itself.
- **Performance Mode** draws its own copy of the face (`.mod-pedal-performance[mod-instance]`)
  and only wires the standard `mod-role` controls on it. JS events still carry the board
  face. The script therefore updates and binds every copy (`faces()` / `qa()`, plus a 500 ms
  watcher for copies that appear later). Anything new the script draws or listens to must go
  through `qa()`.
- **Glide footswitches** are JS-driven momentary buttons (`r-mom`), not mod-ui switches. mod-ui
  switches latch.

## Bela Gem port

- `bela/RicocheT3K/` is the complete Bela project. Its engine is generated; its controls and
  CC map are generated from `src/controls.py`. Output is mono on Left only (both pitches
  mixed); there's no glide on the Gem yet.
- Control comes from the front panel (128×64 SSD1306 OLED + Adafruit seesaw gamepad over I2C)
  or from the Dwarf plugin's MIDI out, one source at a time. The Gem never talks back to the
  Dwarf, except to send the CC 26 resync request.
- The panel runs on its own `std::thread` and shares atomics with the audio thread: slow I2C
  work never runs in `render()`.
- The I2C probe uses one written byte, because the AM62's i2c-omap doesn't support SMBus
  quick-write. The gamepad is found by its seesaw HW_ID handshake.
- `tests/bela_test.sh` proves the Gem path is bit-exact against the plugin at 16-frame
  blocks. Keep it that way.

## Test gotchas

- In a test driver, time knob moves from the middle of a block (`(b + 0.5) / sr`). Under
  `-ffast-math`, a boundary time like 4.6667 s rounds into the wrong block and fakes a diff.
- `tools/controls_gen.py` runs `src/controls.py` with `exec` on purpose. An import could
  pick up a stale `__pycache__` after a same-second, same-size edit, and that once shipped a
  wrong default.
- Before 4.4, the null test's Buffer values were list positions. The driver converts ms for
  old refs, so keep old-ref cases on the 20-48 ms, 4 ms grid.
- Keep checks proportionate. This is a hobby plugin for niche hardware: add a test when it
  guards something that broke or is easy to break, not for coverage's sake.

## Tried and decided against (don't re-propose without new evidence)

- **Pitch tracker to guide the search ("TRACKED") and automatic Buffer ("AUTO BUF"):** built
  and benchmarked in a LAB build. There were 3.3× fewer coarse checks, but the tracker cost as
  much as it saved, and there was no audible difference. Players set Buffer by ear (23 ms is
  steadiest for +24 st on a low A).
- **Splice modes other than the NCC "smart" search** (blind or raw splices): they warble
  badly.
- **Shorter correlation windows, search caps, skipping the wet path at Mix 0%, a lower coarse
  rate:** each one changes the sound for a small or unmeasurable CPU saving.
- **Float or approximate maths in place of `pow`/`cos`:** those calls run per sub-block or per
  splice, a negligible share of the CPU, and swapping them breaks bit-exactness.
- **Dynamic Pitch step size with STEP:** LV2 steps are static; workarounds were rejected.
- **An "attack" variant** of the onset handling: no audible difference.
- **Waiting for the ring to refill after leaving Remote (upstream's `primeLeft`):** not worth
  it.
- **A built-in separate dry level:** set a pitch to 0 st to hear your own pitch. There's one
  dry copy above Tone, and that's by design.
- **A stereo/split toggle:** the outputs are always split (L = Pitch 1, R = Pitch 2).

## Docs and presets

- The manual is the main user doc (it opens from "See documentation" in MOD). Update it
  whenever a control, preset or behaviour changes, then run `tools/manual.py` and
  `tools/build.py` (the PDF is embedded in the recipe).
- Preset names are the owner's personal references. Don't document or explain what they
  stand for.
- Update `docs/INTERNALS.md` when the engine changes.

## The GP-50 branch

The `GP-50` branch adds `gp50/`: the manual and notes for RicocheT3K as a private, one-pedal build
for the Valeton GP-50. It holds docs about our own work only. **Never commit any of these to this
repository:** a GP-50 firmware file (`.bin`), an installer or patch, the build's screen or audio
source, any Valeton code, or details of how Valeton's firmware works inside (file structure,
memory layout, button codes). The owner decided this on 2026-12-30 after looking into software
copyright; `gp50/KNOWLEDGE.md` on that branch explains why.
