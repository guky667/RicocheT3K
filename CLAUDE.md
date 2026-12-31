# CLAUDE.md: RicocheT3K on the Bela Gem Stereo

This branch holds only the Bela Gem Stereo version of RicocheT3K, a hobby project by guky667, built
with Gemini and Claude. Each device has its own branch, and each branch holds only its own files:
`main` = the MOD Dwarf plugin, `GP-50` = notes on a private Valeton GP-50 build, `website` = the
GitHub Pages site with every interactive demo.

## Rules

1. **Never merge this branch into another device's branch, or the other way round.** Merging `main`
   in would bring the whole plugin back or delete files here.
2. **Never edit `RicocheT3K/R3kEngine.h`, or the tables `kCtlInfo` and `kCcInfo`, by hand.** They are
   copies of the Dwarf plugin's. Change `src/` on `main`, then here: `git fetch origin main` and
   `python3 tools/sync_engine.py`. CI fails on a hand edit, and warns when `main` has moved on.
3. **The sound must stay bit-exact with the plugin** at 16-frame blocks (`tests/run.sh`).
4. **Keep the credits.** The engine is a port of the TONE3000 plugin's pitch shifter (MIT, © 2026
   TONE3000). That notice stays in `R3kEngine.h`, `LICENSE` and the README, along with the DigiTech
   Ricochet and Valeton GP-50 credits and the "not affiliated" lines.
5. **Ship through a pull request** into `Bela-Gem-Stereo`. The owner merges after testing on hardware.

## Notes

- The whole Bela project is `RicocheT3K/`. Bela compiles it as C++11.
- Mono in on input 1, mono out on Left only (both pitches mixed). No glide on the front panel yet.
- Control comes from the front panel (128×64 SSD1306 OLED + Adafruit seesaw gamepad over I2C) or from
  the Dwarf plugin's MIDI out, one source at a time. The Gem never talks back to the Dwarf, except to
  send the CC 26 resync request.
- The panel runs on its own `std::thread` and shares atomics with the audio thread: slow I2C work
  never runs in `render()`.
- The I2C probe uses one written byte, because the AM62's i2c-omap doesn't support SMBus quick-write.
  The gamepad is found by its seesaw HW_ID handshake.
- Two engines since plugin 4.7: control `kClassic` (CC 27), default off = the new engine. Buffer only
  works with the classic one, so the panel locks it otherwise.
- **Stay at 48 kHz / 16 frames.** With the classic engine 8 frames drops blocks on hard picks: its onset
  splice search runs whole in one block. The new engine spreads it, but is untested at 8.
- In a test driver, time knob moves so they can't land on a block boundary: `-ffast-math` rounds a
  boundary time into the wrong block and fakes a diff.
- The demo is `gem/index.html` on the `website` branch. Its screen code mirrors `R3kPanel.h` and
  `R3kGfx.h`: when the panel changes, update it there too.
- Keep checks proportionate: this is a hobby project for niche hardware.
