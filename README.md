# RicocheT3K

**Latest build can be installed from https://builder.mod.audio/install/z9eqd138**

A low-latency pitch shifter for MOD devices (mono in, Pitch 1 and Pitch 2 on separate outputs), with two blendable pitches, STEP/FLOAT tuning and momentary glide footswitches. It covers drop tunings, octaves and harmonies, and also whammy bends, dive bombs and risers with a shapeable glide curve.

<p align="center"><img src="images/face.png" alt="RicocheT3K pedal face" width="320"></p>

- **Range:** −24 to +24 semitones, on two pitches
- **Mix:** blend Pitch 1 into Pitch 2, e.g. −6/+6 for a shifted octave, or 0/+12 for an octave over your own pitch
- **Two outputs:** Out L carries Pitch 1 and Out R carries Pitch 2, at their Mix shares. Connect both to one input for the blend, or split them to send each pitch to a different place
- **Two modes:** always-on shifting (ACTIVE), or shifted by Pitch 1 with footswitch glides to ±Pitch 2 (GLIDE), where Mix sets how much of the bend you hear
- **Glide curve:** shape the bend from slow-start to fast-start, with a live curve display on the pedal
- **Tone crossover:** keeps pick attack and string sheen natural by leaving the top end unshifted
- **Two engines:** the new one is tight on low notes, clean on chords and needs no Buffer setting. **Classic** brings back the engine of versions up to 4.6
- **Light on CPU:** native LV2 (time-domain TD-PSOLA shifter). A pitch at 0 st or faded out by Mix costs nothing, and the curve display is drawn in the browser, not on the unit
- **MIDI out:** every control goes out as a CC (14-bit for the fine ones) whenever it changes, and a **Remote** switch turns the pedal into a pure controller for another RicocheT3K
- **Six factory presets** and a PDF manual built in

Version **4.7**. Builds for the MOD Dwarf, Duo and Duo X.

## Other devices

This branch is the home of the MOD Dwarf plugin. Each other device has its own branch:

| Device | Branch | Demo |
| --- | --- | --- |
| Bela Gem Stereo | [`Bela-Gem-Stereo`](https://github.com/guky667/RicocheT3K/tree/Bela-Gem-Stereo): the same engine as a standalone project, with its own screen and gamepad or controlled by the Dwarf over MIDI | [Try it](https://guky667.github.io/RicocheT3K/gem/) |
| Valeton GP-50 | [`GP-50`](https://github.com/guky667/RicocheT3K/tree/GP-50): manual and notes of a private build (no firmware) | [Try it](https://guky667.github.io/RicocheT3K/gp50/) |

## Files

| Path | What it is |
| --- | --- |
| [`ricochet3k.mk`](ricochet3k.mk) | The complete plugin as one build recipe for MOD's online builder: DSP code, TTL files, pedal face, presets and manual |
| [`docs/RicocheT3K-manual.pdf`](docs/RicocheT3K-manual.pdf) | The manual (also opens from "See documentation" in the plugin info) |
| [`docs/INTERNALS.md`](docs/INTERNALS.md) | How the engine works inside: signal flow, splice search, Mix, glide, CPU |
| [`src/`](src/) + [`tools/`](tools/README.md) | The sources the recipe is built from, and the scripts that build it, the manual and the face images. One control table, [`src/controls.py`](src/controls.py), feeds the ports, the MIDI map and the manual's tables |
| [`tests/`](tests/README.md) | Null test, recipe check and MIDI test, run by GitHub Actions on every pull request |
| [`images/`](images) | Pedal face and photos of the suggested Dwarf mapping |

## Install

The quickest way: open the [latest build](https://builder.mod.audio/install/z9eqd138) and install it on your device. To build it yourself:

1. Download [`ricochet3k.mk`](ricochet3k.mk).
2. Open MOD's online builder at [builder.mod.audio](https://builder.mod.audio), upload the file and build it for your unit.
3. Install the build on your device, then add **RicocheT3K** (brand: guky667) to a pedalboard.

After updating to a newer version, remove the plugin from your pedalboard and add it again, so the new face and presets load.

## Controls

| Group | Control | Range | What it does |
| --- | --- | --- | --- |
| **Shift** | Pitch 1 | −24 to +24 st | First pitch. In GLIDE mode, the base pitch you play at and glide from |
| | Mix | 0–100% | Blend from Pitch 1 (0%) to Pitch 2 (100%). Pitch 1's share goes to Out L, Pitch 2's to Out R. No dry level: set a pitch to 0 st to hear your own pitch. In GLIDE mode it sets where the glide lands: 100% full glide, 50% Pitch 1 plus a bending voice, 0% glide muted |
| | Pitch 2 | −24 to +24 st | Second pitch. In GLIDE mode, the glide target measured from your original pitch: Up glides from Pitch 1 to +\|Pitch 2\|, Down to −\|Pitch 2\| |
| **Glide** | Rise | 0–1000 ms | Glide time while a footswitch is held |
| | Curve | −100 to +100% | Glide shape: negative starts slow, positive starts fast |
| | Fall | 0–1000 ms | Glide time back after release |
| | Up / Down | footswitches | Momentary glide up or down (needs GLIDE) |
| **Settings** | Step / Float | toggle | STEP rounds both pitches to whole semitones (glides hop). FLOAT allows 0.1 st steps and smooth slides |
| | Active / Glide | toggle | ACTIVE (top) is always shifted, blended by Mix. GLIDE (bottom) is shifted by Pitch 1 and glides while Up or Down is held |
| | Tone | 1–20 kHz | Crossover: below it is shifted, above it is your original signal. Turn it fully up to shift everything |
| | Classic | toggle (header) | Off: the new engine. On: the engine of versions up to 4.6, unchanged |
| | Buffer | 12–48 ms, 1 ms steps (default 23) | Classic engine only (dimmed otherwise). Shifter window. Shorter is tighter, longer is smoother on low notes |

The curve window's top line shows two readouts: **splices per second** and the average splice **match** (100% = identical waveforms). They help you pick a Buffer for Classic and don't change the sound.

The manual explains each control in detail, along with the glide curve shapes and tips for the Dwarf.

## Suggested Dwarf mapping

Two footswitch pages let you switch between shifting and gliding while standing:

| Page | Knobs | Footswitches |
| --- | --- | --- |
| 1, knob page I | Pitch 1, Mix, Pitch 2 | STEP, GLIDE |
| 1, knob page II | Preset list, Tone, Buffer | STEP, GLIDE |
| 2 | Rise, Curve, Fall | Glide Up, Glide Down |

The left footswitch flips between the pages.

<p>
<img src="images/dwarf-page1-shift.jpg" alt="Dwarf page 1: Pitch 1, Mix, Pitch 2" width="32%">
<img src="images/dwarf-page1-tone-buffer.jpg" alt="Dwarf page 1, knob page II: presets, Tone, Buffer" width="32%">
<img src="images/dwarf-page2-glide.jpg" alt="Dwarf page 2: Rise, Curve, Fall" width="32%">
</p>

## Factory presets

| Preset | Pitch 1 | Mix | Pitch 2 | Notes |
| --- | --- | --- | --- | --- |
| -8 Doom | −8 | 0% | 0 | |
| -4 Monu | −4 | 0% | 0 | |
| -1 Peri | −1 | 0% | 0 | |
| +1 Tess | +1 | 0% | 0 | |
| ~12 Bitter | −6 | 50% | +6 | Shifted octave |
| /24 Strand | 0 | 50% | +24 | GLIDE mode (harmony bend), FLOAT, Curve −25% |

All presets use Rise/Fall 150 ms, Tone 4000 Hz and Buffer 23 ms, and STEP unless noted. Presets don't change the glide footswitches; /24 Strand needs Up and Down assigned to footswitches.

## Interactive glide curve guide

Try it in your browser: **https://guky667.github.io/RicocheT3K/**

Drag Curve, Rise, Fall and Pitch to see how a glide travels between pitches, compare it with a linear glide, and play a test tone that follows the same shape. The page lives on the [`website`](https://github.com/guky667/RicocheT3K/tree/website) branch.

## Changelog

**4.7**
- New shifting engine, on by default. It jumps by one cycle of the note as soon as one fits, so low tunings feel tighter and pick attacks snappier, and power chords come out clean. Full chords are usually cleaner too. It needs no Buffer setting, so Buffer is dimmed.
- **CLASSIC** switch in the header: brings back the engine of 4.6, with Buffer. **Saved pedalboards load with the new engine**, so turn CLASSIC on if you want one to sound as before. You can switch while playing, without clicks.
- CPU: the new engine does a fixed amount of work per sample. With two pitches its busiest block is about half to a third of what Classic needs; with one small shift down it can be higher than Classic's.
- New port at the end (classic) and a new MIDI CC (27) for it, so existing pedalboards keep their other settings. Presets don't touch it.
- Sound check: with CLASSIC on, the audio matches 4.6 bit for bit in all 56 test cases (x86 and ARM). The new engine sounds different on purpose.

**4.6**
- Performance view: the pedal face there now works like the one on the pedalboard. The Glide Up/Down footswitches respond, and the Pitch labels, curve window, Splices/Match readouts and the STEP/GLIDE labels show up. mod-ui gives that view its own copy of the face, and the plugin's script now updates both.
- No changes to the sound.

**4.5**
- New look in guky667's colours: violet and green for the name, outline, dividers, curve window and REMOTE badge (the Shift and Glide page colours stay). New knob, drawn as a vector sprite (SVG) that is lighter than the old PNG.
- Readouts in the curve window: splices per second and the average splice match, refreshed about twice a second. They replace the "GLIDE CURVE" label. Two new output ports at the end (splice_rate, match); existing pedalboards keep working.
- Face is 320x575: the bottom has a little headroom so nothing gets cut off in the browser.
- Credits: the dual shifter was inspired by the Valeton GP-50's shifter (manual, README and recipe header).
- Under the hood: one control table (src/controls.py) now generates the control ports, the MIDI CC map, the Gem's controls and the manual's tables, so they can't drift apart.
- Sound check: the audio matches 4.4 bit for bit in all 56 test cases, mono and stereo. The readouts only count.

**4.4**
- Two outputs: Out L carries Pitch 1 and Out R carries Pitch 2, each at its Mix share, so both together are exactly the old mono sound. Mix works as before. In Glide mode Out L holds Pitch 1 and Out R carries the glide. The new output port goes at the end; existing connections to the old output now carry Pitch 1's share.
- Glide targets are measured from your original pitch, like Pitch 1 and Pitch 2 in Active: Up glides from Pitch 1 to +|Pitch 2|, Down to −|Pitch 2|. With Pitch 2 at 0 both glide back to the original pitch.
- Buffer is a plain number from 12 to 48 ms in 1 ms steps (default 23) instead of a 20–60 ms list. Presets use 23 ms (the steadiest setting for +24 on the low A string). Saved pedalboards store the old list position, so set Buffer again on those. MIDI CC 23 now covers 12–48 ms.
- Sound check: in Active mode the audio matches 4.3 bit for bit in all test cases at the same Buffer. The new stereo test checks that L + R equals the mono output in every case, with identical splices.

**4.3**
- MIDI out: every control is sent as a CC on channel 1 whenever its value changes, whatever changed it (web UI, Dwarf knobs and footswitches, snapshots, MIDI learn). All values go out once when the pedalboard loads. Pitch 1, Pitch 2, Rise, Fall and Tone also send 14-bit fine values (CC + 32). The CC map is in the manual.
- MIDI in: CC 26 asks the plugin to send every control again (for a device that starts up after the Dwarf).
- Remote switch (REMOTE badge in the header): no shifting, the audio passes straight through and the plugin only sends MIDI, so it costs almost no CPU.
- New ports go at the end (remote, MIDI In, MIDI Out), so existing pedalboards and presets keep working. Presets don't touch Remote.
- Sound check: with Remote off, the audio matches 4.2 bit for bit in all 56 test cases. A new MIDI test checks the CC map, the 10 ms rate limit, resync and Remote.

**4.2**
- Mix works in Glide mode again, with the same meaning as in Active: it sets where the glide lands. 100% is the classic glide (one voice), 50% keeps Pitch 1 and bends a second voice out on your curve, and 0% mutes the glide. At rest you only hear Pitch 1 on one voice, so there's no phasing and no extra CPU. On an expression pedal, Mix becomes a whammy depth control.
- /24 Strand (Glide, Mix 50%) is now a harmony bend.
- Face: STEP/FLOAT lights up white. The rocker now reads ACTIVE on top and GLIDE on the bottom, matching the rows. In Glide mode Mix turns yellow like Pitch 2 instead of dimming, and the curve window says when Mix 0% mutes the glide.
- Sound check: Active, and Glide at Mix 100%, match 4.1 splice for splice (x86 and aarch64 with the Dwarf's flags). Glide at Mix 0% is bit-identical to plain Pitch 1.

**4.1** (follows 2.28; 4.0 was a test build. The version skips 3 because LV2 treats odd minor versions as development releases)
- Two pitches: the controls are now Pitch 1, Mix and Pitch 2. Mix blends Pitch 1 into Pitch 2, and there is no separate dry level (set a pitch to 0 st for your own pitch). One copy of your original signal still sits above Tone.
- Glide mode: always shifted by Pitch 1; Up/Down glide from there by ±Pitch 2 (clamped to ±24 st). Mix is ignored in Glide mode.
- STEP applies to both pitches.
- CPU: a pitch at 0 st, or faded out by Mix at 0%/100%, isn't processed. One shifted pitch costs the same as 2.28; two blended pitches cost about 1.5x.
- Sound: with Mix at 0% and Pitch 2 at 0, the output matches 2.28 splice for splice (checked on x86 and on aarch64 with the Dwarf's compiler flags).
- New face: rows Pitch 1/Mix/Pitch 2, Rise/Curve/Fall, then STEP, GLIDE, Tone and Buffer; the footswitches sit under the curve window. In Glide mode the Pitch 2 label turns yellow and Mix dims.
- Buffer defaults to 24 ms. New factory presets replace the old six.
- Port layout changed (new pitch2 port, Mix now blends the two pitches): re-add the plugin to pedalboards, and old saved settings won't carry over.
- Taller face (320x580) so the footswitch labels have room, with the top two rows spread out evenly.
- Manual: rewritten for the new controls, with a new suggested Dwarf mapping (photos of the 4.x pages).

**2.28**
- Credits: the pitch-shifter engine is a port of the TONE3000 plugin's pitch shifter (MIT), and the glide is inspired by the DigiTech Ricochet. The TONE3000 copyright notice is now in the recipe, LICENSE and manual.
- Manual: new "Origins" paragraph. No changes to the sound, face or presets.

**2.27**
- Performance update: the splice search uses about half the CPU on average, and the heaviest blocks are 2 to 3.5x lighter, which helps most at 64-frame buffer sizes.
- The sound is unchanged: the splice points are identical to 2.26.
- Manual: version 2.27, plus a "CPU and latency" note.

**2.26**
- Glide controls (Rise, Curve, Fall) and the Up/Down footswitches dim when the Glide toggle is set to Active. The 2.25 dimming never showed in mod-ui.
- The Up/Down LEDs light only in Glide mode.

**2.24**
- The plugin settings (mapping) panel uses the page colours for its groups: Shift is red, Glide is yellow, Switches are grey.
- Face: STEP/FLOAT labels are red. GLIDE/ACTIVE shows red for Active and yellow for Glide. The Up/Down footswitches and their LEDs are yellow.

**2.23**
- In STEP mode the face shows Pitch as a whole number.
- Control groups are colour-coded to match the Dwarf pages: Shift is red, Glide is yellow, Switches are grey.
- Manual: consistent naming for the toggles, and colour-coded groups.

**2.22**
- Rocker switch art now matches the active setting.

**2.21**
- Taller face so labels never touch the separators. Footswitches are now labelled Up and Down.
- Manual: added a suggested Dwarf mapping section.

**2.20**
- New layout in three groups: Shift (Pitch, Tone, Mix, Buffer), Glide (Rise, Curve, Fall) and Switches (STEP, GLIDE, Up, Down). The same order is used on the face and in the Dwarf's settings.
- STEP/FLOAT and GLIDE/ACTIVE are now rocker switches.

**2.19**
- Plugin ID changed to `urn:guky667:ricochet3k`. MOD treats it as a new plugin, so re-add it to pedalboards. Presets saved on earlier versions don't carry over.
- Credits updated.

**2.18**
- Six factory presets and a built-in PDF manual.

**2.16–2.17**
- Glide curve window on the pedal face.

The Classic engine's sound is unchanged since 2.15. Version 2.27 made it faster without changing its output, 4.x added the second pitch around it, and 4.7 put a new engine next to it.

## Credits

Made by **guky667**, with **Gemini** and **Claude**.

- **Pitch-shifter engine:** a direct port of the pitch shifter in the [TONE3000 plugin](https://github.com/tone-3000/tone3000-plugin) (MIT, © 2026 TONE3000), optimised by Claude. This is the Classic engine; the new engine keeps its pick detector and its match-based crossfade.
- **Glide:** inspired by the DigiTech Ricochet. Ricochet + TONE3000 = **RicocheT3K**.
- **Dual shifter:** the two pitches blended by Mix were inspired by the Valeton GP-50's shifter.

RicocheT3K is an independent project, not affiliated with or endorsed by TONE3000, DigiTech or Valeton. TONE3000, DigiTech, Ricochet, Valeton and GP-50 are trademarks of their respective owners.

Built with the [MOD plugin playbook](https://github.com/Kiwooky/MOD-plugin-playbook) (MIT) and MOD's [plugin cookbook](https://github.com/mod-audio/mod-plugin-cookbook) (MIT, © 2026 MOD Audio Limited). The recipe fetches [DPF](https://github.com/DISTRHO/DPF) (ISC) at build time.

## License

MIT. See [`LICENSE`](LICENSE).
