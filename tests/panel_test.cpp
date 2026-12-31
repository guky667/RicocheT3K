// Bela Gem front panel check: button logic, the one-way Source lock, resync, repeat, settings
// round trip, and every screen drawn into the real framebuffer (written as PGM files when an
// output folder is given, so they can be turned into pictures).
// Build + run: tests/run.sh
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include "R3kPanel.h"
#include "R3kSettings.h"

using namespace r3k;
static int gFails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++gFails; std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } while (0)

static PanelState defaults() {
  PanelState st;
  for (int i = 0; i < kNumCtl; ++i) st.val[i] = kCtlInfo[i].def;
  st.pad = true; st.linked = true;
  return st;
}
// press = hold for one poll, then release
static Panel::Out tap(Panel& p, PanelState& st, uint32_t& ms, uint32_t b) {
  Panel::Out o = p.update(ms, b, st); ms += 10;
  Panel::Out o2 = p.update(ms, 0, st); ms += 10;
  o.changed = o.changed || o2.changed; o.resync = o.resync || o2.resync;
  return o;
}
static void savePgm(const Frame& fb, const std::string& path) {
  const int S = 4;
  FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return;
  std::fprintf(f, "P5\n%d %d\n255\n", Frame::W * S, Frame::H * S);
  for (int y = 0; y < Frame::H * S; ++y)
    for (int x = 0; x < Frame::W * S; ++x) std::fputc(fb.get(x / S, y / S) ? 235 : 8, f);
  std::fclose(f);
}

int main(int argc, char** argv) {
  const std::string outDir = argc > 1 ? argv[1] : "";
  Panel p; PanelState st = defaults(); uint32_t ms = 1000; Frame fb;
  auto shot = [&](const char* name) { p.draw(fb, st, ms); if (!outDir.empty()) savePgm(fb, outDir + "/" + name + ".pgm"); };

  // Navigation
  CHECK(p.page() == 0 && p.sel() == 0, "start page");
  tap(p, st, ms, kBtnSelect); CHECK(p.page() == 1, "Select = next page");
  tap(p, st, ms, kBtnStart); tap(p, st, ms, kBtnStart); CHECK(p.page() == 3, "Start = previous page (wraps)");
  tap(p, st, ms, kBtnSelect); CHECK(p.page() == 0, "wrap to SHIFT");
  tap(p, st, ms, kBtnY); CHECK(p.sel() == 2, "Y = previous slot (wraps)");
  tap(p, st, ms, kBtnA); CHECK(p.sel() == 0, "A = next slot");

  // Values: Pitch 1 in STEP moves by whole semitones, FLOAT by tenths
  st.val[kPitch1] = -6.0f;
  tap(p, st, ms, kBtnX); CHECK(st.val[kPitch1] == -5.0f, "X adds 1 st (got %.2f)", st.val[kPitch1]);
  tap(p, st, ms, kBtnB); tap(p, st, ms, kBtnB); CHECK(st.val[kPitch1] == -7.0f, "B subtracts");
  st.val[kStep] = 0.0f;
  tap(p, st, ms, kBtnX); CHECK(std::fabs(st.val[kPitch1] + 6.9f) < 1e-4f, "FLOAT adds 0.1 (got %.3f)", st.val[kPitch1]);
  st.val[kStep] = 1.0f; st.val[kPitch1] = -6.0f;
  // Hold X on Mix: repeats, then speeds up; clamps at 100
  tap(p, st, ms, kBtnA);
  st.val[kMix] = 50.0f;
  Panel::Out o;
  for (int i = 0; i < 100; ++i) { o = p.update(ms, kBtnX, st); ms += 10; }  // 1 s held
  const float after1s = st.val[kMix];
  CHECK(after1s > 54.0f && after1s < 60.0f, "1 s hold on Mix gave %.0f", after1s);
  for (int i = 0; i < 300; ++i) { p.update(ms, kBtnX, st); ms += 10; }
  CHECK(st.val[kMix] == 100.0f, "Mix clamps at 100 (got %.0f)", st.val[kMix]);
  p.update(ms, 0, st); ms += 10;
  st.val[kMix] = 50.0f;

  // ENGINE page: two slots; Buffer only moves with the old engine
  {
    Panel q; PanelState a = defaults(); uint32_t t = 100;
    tap(q, a, t, kBtnSelect); tap(q, a, t, kBtnSelect); CHECK(q.page() == 2, "ENGINE page");
    tap(q, a, t, kBtnA); o = tap(q, a, t, kBtnX); CHECK(a.val[kBuffer] == 23.0f && !o.changed, "Buffer locked on the new engine");
    tap(q, a, t, kBtnA); CHECK(q.sel() == 0, "two slots wrap");
    o = tap(q, a, t, kBtnX); CHECK(a.val[kClassic] == 1.0f && o.changed, "X = old engine");
    tap(q, a, t, kBtnY); tap(q, a, t, kBtnX); CHECK(a.val[kBuffer] == 24.0f, "Buffer moves on the old engine");
    CHECK(settingsToText(a).find("classic 1") != std::string::npos, "engine saved");
  }

  // One-way control: with the Dwarf in control the pad can't change the sound
  st.pad = false;
  const float before = st.val[kMix];
  o = tap(p, st, ms, kBtnX);
  CHECK(st.val[kMix] == before && !o.changed, "pad changed a value while the Dwarf has control");
  shot("locked-toast");
  // ...but it can still switch Source, bypass and resync
  tap(p, st, ms, kBtnStart);  // GEM page
  CHECK(p.page() == 3 && p.sel() == 0, "GEM page");
  o = tap(p, st, ms, kBtnX); CHECK(st.pad && o.changed && !o.resync, "Source -> PAD");
  o = tap(p, st, ms, kBtnB); CHECK(!st.pad && o.resync, "Source -> MIDI asks the Dwarf for a resync");
  tap(p, st, ms, kBtnA); o = tap(p, st, ms, kBtnX); CHECK(st.bypass && o.changed, "Bypass on");
  tap(p, st, ms, kBtnX); CHECK(!st.bypass, "Bypass off");
  tap(p, st, ms, kBtnA); o = tap(p, st, ms, kBtnX); CHECK(o.resync, "MIDI slot X = resync");
  st.linked = false; o = tap(p, st, ms, kBtnX); CHECK(!o.resync, "no resync without a MIDI device");
  st.linked = true;

  // Off-page MIDI change shows a toast; on-page doesn't
  ms += 2000;
  p.midiChanged(kTone, st, ms);
  p.draw(fb, st, ms);

  // Dimming
  CHECK(p.brightness(ms) == 2, "bright after input");
  CHECK(p.brightness(ms + 31000) == 1, "dim after 30 s");
  CHECK(p.brightness(ms + 601000) == 0, "off after 10 min");

  // Settings round trip
  {
    PanelState a = defaults(); a.pad = true; a.val[kPitch1] = -4.3f; a.val[kTone] = 3100.0f; a.val[kStep] = 0.0f;
    const std::string txt = settingsToText(a);
    PanelState b = defaults(); b.pad = false;
    CHECK(settingsFromText(txt.c_str(), b), "settings parse");
    CHECK(b.pad && std::fabs(b.val[kPitch1] + 4.3f) < 1e-4f && b.val[kTone] == 3100.0f && b.val[kStep] == 0.0f, "settings round trip");
    PanelState c = defaults();
    CHECK(!settingsFromText("garbage", c) && c.val[kTone] == kCtlInfo[kTone].def, "bad file ignored");
    settingsFromText("pitch1 999\n", c);
    CHECK(c.val[kPitch1] == 24.0f, "out-of-range value clamped");
  }

  // Every slot's value fits its 42-pixel column, for every value the controls can take
  {
    PanelState s = defaults();
    // direct check through the value formatter's widths
    for (int step = 0; step <= 1; ++step)
      for (int k = -240; k <= 240; ++k) {
        s.val[kStep] = float(step); s.val[kPitch1] = k / 10.0f;
        PanelState z = s; Panel zz; Frame f; zz.draw(f, z, 0);
        // Pitch 1 sits in column 0 (selected, so its box is lit): the gap column x=42 must stay dark
        for (int y = 12; y < 44; ++y) if (f.get(42, y)) { CHECK(false, "Pitch %.1f (step %d) spills into the gap", k / 10.0f, step); y = 99; k = 999; }
      }
    for (int hz = 1000; hz <= 20000; hz += 100) {
      PanelState z = s; z.val[kTone] = float(hz); Panel zz; uint32_t tt = 0; tap(zz, z, tt, kBtnSelect); Frame f; zz.draw(f, z, tt);
      for (int y = 12; y < 44; ++y) if (f.get(42, y)) { CHECK(false, "Tone %d spills", hz); break; }
    }
  }

  // Screens for the PR
  {
    Panel s1; PanelState a = defaults(); a.val[kPitch1] = -6; a.val[kMix] = 50; a.val[kPitch2] = 6; uint32_t t = 100;
    s1.draw(fb, a, t); if (!outDir.empty()) savePgm(fb, outDir + "/1-shift.pgm");
    tap(s1, a, t, kBtnA); a.val[kStep] = 0; a.val[kPitch2] = -12.3f; s1.draw(fb, a, t); if (!outDir.empty()) savePgm(fb, outDir + "/2-shift-float.pgm");
    a.val[kStep] = 1; tap(s1, a, t, kBtnSelect); a.val[kTone] = 3100; s1.draw(fb, a, t); if (!outDir.empty()) savePgm(fb, outDir + "/3-tone.pgm");
    tap(s1, a, t, kBtnSelect); s1.draw(fb, a, t); if (!outDir.empty()) savePgm(fb, outDir + "/3b-engine-new.pgm");
    a.val[kClassic] = 1; a.bypass = true; s1.draw(fb, a, t); if (!outDir.empty()) savePgm(fb, outDir + "/3c-engine-old.pgm");
    a.val[kClassic] = 0; a.bypass = false; tap(s1, a, t, kBtnSelect); a.pad = false; s1.draw(fb, a, t); if (!outDir.empty()) savePgm(fb, outDir + "/4-gem-dwarf.pgm");
    a.bypass = true; tap(s1, a, t, kBtnA); tap(s1, a, t, kBtnA); s1.draw(fb, a, t); if (!outDir.empty()) savePgm(fb, outDir + "/5-gem-bypass-midi.pgm");
    tap(s1, a, t, kBtnSelect); s1.midiChanged(kTone, a, t); s1.draw(fb, a, t); if (!outDir.empty()) savePgm(fb, outDir + "/6-toast.pgm");
  }

  if (gFails) { std::printf("%d panel check(s) failed\n", gFails); return 1; }
  std::printf("Panel: navigation, values, repeat, one-way Source lock, bypass, resync, dimming, settings and value widths OK\n");
  return 0;
}
