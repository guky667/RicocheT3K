# Building ricochet3k.mk

The MOD builder takes a single recipe file, `ricochet3k.mk`. It is generated from the sources in `src/`, so edit those and never the .mk directly.

| Source | What it is |
| --- | --- |
| `src/controls.py` | The control table: range, default, step and MIDI CC of every control. Generates the control ports in `src/lv2/ricochet3k.ttl`, `kCc` in `src/engine.cpp`, the Gem's `R3kControls.h` / `R3kMidiMap.h` and the manual's Range column and CC table |
| `src/engine.cpp` | The DSP engine (LV2 C++) |
| `src/lv2/*.ttl` | Plugin, presets, manifest and modgui TTL |
| `src/modgui/` | Pedal face: HTML, CSS, JS, knob sprite (SVG, from `tools/knob_svg.py`), footswitch sprite, screenshot and thumbnail |
| `src/manual/` | Manual template and the face picture used in it |
| `src/recipe.mk.in` | The rest of the recipe: DPF pin, build and install commands |
| `docs/RicocheT3K-manual.pdf` | The built manual, which gets embedded in the recipe |

## Making a change

1. Edit the files in `src/`. To change a control's range, default, step or CC, edit `src/controls.py` (not the TTL, engine or Gem headers).
2. Face changed? Run `python3 tools/render_face.py --update`. This re-renders the face and refreshes `images/face.png`, the modgui screenshot and thumbnail, and the manual's picture. Without `--update` it only writes `build/face.png` for a look. To render other control values, pass `key=value` pairs, e.g. `glide=1 mix=50`.
3. Manual, presets or version changed? Run `python3 tools/manual.py`. The version is read from `src/lv2/ricochet3k.ttl` and the presets table from `src/lv2/presets.ttl`.
4. Run `python3 tools/build.py` to write `ricochet3k.mk`. It first copies `src/controls.py` into the TTL, engine and Gem headers. It also refreshes `bela/RicocheT3K/R3kEngine.h`, the Bela Gem port's copy of the engine, so an engine change reaches both builds.
5. Optional: run `tests/run.sh` and `python3 tests/check_recipe.py` locally. CI runs both anyway.

On every PR, CI also checks that the committed `ricochet3k.mk` and `R3kEngine.h` match `src/`, and that every copy of the control table matches `src/controls.py`. It renders the face and the manual too, and attaches them to the run as a `preview` artifact.

Needs Python 3 with `rdflib` and `Pillow`, plus Google Chrome or Chromium. Set `CHROME` if it isn't on PATH.
