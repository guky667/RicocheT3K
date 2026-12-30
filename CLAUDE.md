# CLAUDE.md: RicocheT3K on the Valeton GP-50

This branch holds only the manual and notes of RicocheT3K as a private, one-pedal build for the
Valeton GP-50. It's a hobby project by guky667, built with Gemini and Claude. Each device has its own
branch, and each branch holds only its own files: `main` = the MOD Dwarf plugin, `Bela-Gem-Stereo` =
the Bela project, `website` = the GitHub Pages site with every interactive demo.

## Rules

1. **Docs about our own work only. Never commit any of these to this repository:** a GP-50 firmware
   file (`.bin`), an installer or patch, the build's screen or audio source, any Valeton code, or
   details of how Valeton's firmware works inside (file structure, memory layout, button codes). The
   owner decided this on 2026-12-30 after looking into software copyright; `KNOWLEDGE.md` explains why.
2. **Never merge another device's branch into this one, or the other way round.**
3. **Keep the credits and the "not affiliated" lines** in the README (TONE3000, Peppercorn, Silkscreen,
   Valeton).

## Files

- `README.md`: the manual, for the build named near its top.
- `KNOWLEDGE.md`: engineering notes on our side of the work.
- `docs/`: screen pictures, drawn by the demo's own code.
- The interactive demo is `gp50/index.html` on the `website` branch. When the screen or the buttons
  change, update the demo, the pictures and the manual together.
