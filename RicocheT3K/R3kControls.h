// RicocheT3K for Bela Gem: the parameter model.
// Knows nothing about Bela, MIDI or a screen: the Dwarf (MIDI) and the gamepad panel both set the
// same 13 values, one of them at a time.
// Copyright (c) 2026 guky667, Gemini & Claude. SPDX-License-Identifier: MIT
#pragma once
#include <cmath>
#include <cstdint>
#include "R3kEngine.h"

namespace r3k {

// Same controls, ranges and defaults as the Dwarf plugin's ports 2..13 and 20 (src/controls.py on main).
enum Ctl { kPitch1, kMix, kPitch2, kRise, kCurve, kFall, kStep, kGlideMode, kTone, kBuffer, kGlideUp, kGlideDown, kClassic, kNumCtl };

struct CtlInfo {
  const char* name;
  float lo, hi, def;
  float grid;   // the Dwarf knob step (rangeSteps), or the finest step worth keeping; 0 = a switch
  bool toggle;  // 0/1 switch (STEP, GLIDE, the two momentary glide buttons)
};
constexpr CtlInfo kCtlInfo[kNumCtl] = {
  {"Pitch 1", -24.0f, 24.0f, 0.0f, 0.1f, false},
  {"Mix", 0.0f, 100.0f, 0.0f, 1.0f, false},
  {"Pitch 2", -24.0f, 24.0f, 0.0f, 0.1f, false},
  {"Rise", 0.0f, 1000.0f, 150.0f, 0.1f, false},
  {"Curve", -100.0f, 100.0f, 0.0f, 5.0f, false},
  {"Fall", 0.0f, 1000.0f, 150.0f, 0.1f, false},
  {"STEP", 0.0f, 1.0f, 1.0f, 0.0f, true},
  {"GLIDE", 0.0f, 1.0f, 0.0f, 0.0f, true},
  {"Tone", 1000.0f, 20000.0f, 4000.0f, 100.0f, false},
  {"Buffer", 12.0f, 48.0f, 23.0f, 1.0f, false},  // ms
  {"Glide Up", 0.0f, 1.0f, 0.0f, 0.0f, true},
  {"Glide Down", 0.0f, 1.0f, 0.0f, 0.0f, true},
  {"Classic", 0.0f, 1.0f, 0.0f, 0.0f, true},
};

class Controls {
 public:
  Controls() { reset(); }
  void reset() {
    for (int i = 0; i < kNumCtl; ++i) val_[i] = kCtlInfo[i].def;
    ++version_;
  }
  float get(int id) const { return val_[id]; }
  void set(int id, float v) {
    if (id < 0 || id >= kNumCtl) return;
    const CtlInfo& c = kCtlInfo[id];
    v = c.toggle ? (v >= 0.5f ? 1.0f : 0.0f) : clampV(v, c.lo, c.hi);
    if (v == val_[id]) return;
    val_[id] = v; ++version_;
  }
  // Bumps on every change, so a screen can redraw only when something moved.
  uint32_t version() const { return version_; }

  // Engine parameters, quantised exactly like the Dwarf plugin's run() so both sound the same.
  PitchShift::Params params(bool bypass = false) const {
    PitchShift::Params p;
    p.st = std::floor(val_[kPitch1] * 10.0f + 0.5f) * 0.1f;
    p.st2 = std::floor(val_[kPitch2] * 10.0f + 0.5f) * 0.1f;
    p.step = val_[kStep] >= 0.5f;
    p.rise = val_[kRise];
    p.fall = val_[kFall];
    p.curve = clampV(std::floor(val_[kCurve] * 0.2f + 0.5f) * 0.05f, -1.0f, 1.0f);
    p.win = int(std::lround(val_[kBuffer]));
    p.tone = (val_[kTone] >= kToneOffHz) ? 0.0f : std::floor(val_[kTone] * 0.01f + 0.5f) * 100.0f;
    p.mix = std::floor(val_[kMix] + 0.5f) * 0.01f;
    p.glideMode = val_[kGlideMode] >= 0.5f;
    const bool u = val_[kGlideUp] >= 0.5f, d = val_[kGlideDown] >= 0.5f;
    p.glide = (u && !d) ? Glide::Up : (d && !u) ? Glide::Down : Glide::None;
    p.classic = val_[kClassic] >= 0.5f;
    p.remote = bypass;  // the engine fades to dry and stops, as in the Dwarf plugin's Remote mode
    return p;
  }

 private:
  float val_[kNumCtl];
  uint32_t version_ = 0;
};

}  // namespace r3k
