// RicocheT3K for Bela Gem: the front panel (128x64 OLED + Mini I2C Gamepad).
// Pure logic and drawing, no I2C: it reads a button mask and a PanelState, changes the state,
// and draws into a Frame. The I2C side and the handoff to the audio thread live in render.cpp.
//
//   Start / Select   previous / next page      SHIFT: Pitch 1, Mix, Pitch 2
//   Y / A            previous / next slot      TONE:  Tone, Step size
//   X / B            + / -, hold to repeat     ENGINE: Engine (NEW / OLD), Buffer (OLD only)
//                                              GEM:   Source, Bypass, MIDI (X = resync)
//
// Control is one-way: Source PAD = the gamepad sets the sound and MIDI in is ignored;
// Source MIDI = the Dwarf sets it and the gamepad only browses, bypasses and switches Source.
// Copyright (c) 2026 guky667, Gemini & Claude. SPDX-License-Identifier: MIT
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "R3kControls.h"
#include "R3kGfx.h"

namespace r3k {

struct PanelState {
  float val[kNumCtl];
  bool pad = false;     // true: the gamepad has control; false: the Dwarf (MIDI in)
  bool bypass = false;
  bool linked = false;  // a MIDI device is connected
};

enum PadButton : uint32_t { kBtnStart = 1, kBtnSelect = 2, kBtnX = 4, kBtnY = 8, kBtnA = 16, kBtnB = 32 };

class Panel {
 public:
  enum Slot { kSlotSource = 100, kSlotBypass, kSlotMidi };
  static constexpr int kPages = 4;
  static constexpr uint32_t kDimMs = 30000, kOffMs = 600000;

  struct Out {
    bool changed = false;        // a value, Source or Bypass changed (save settings)
    bool resync = false;         // send CC 26 to the Dwarf
  };

  static int slot(int page, int i) {
    static const int kSlots[kPages][3] = {
      {kPitch1, kMix, kPitch2}, {kTone, kStep, -1}, {kClassic, kBuffer, -1}, {kSlotSource, kSlotBypass, kSlotMidi}};
    return kSlots[page][i];
  }
  static const char* pageName(int page) { return page == 0 ? "SHIFT" : page == 1 ? "TONE" : page == 2 ? "ENGINE" : "GEM"; }
  static int slots(int page) { return slot(page, 2) < 0 ? 2 : 3; }
  int page() const { return page_; }
  int sel() const { return sel_; }

  // Call every poll (about 100 Hz) with the time in ms and the buttons held now.
  Out update(uint32_t ms, uint32_t held, PanelState& st) {
    Out out;
    const uint32_t down = held & ~prev_;
    prev_ = held;
    if (held) lastInput_ = ms;
    if (down & kBtnStart) { page_ = (page_ + kPages - 1) % kPages; sel_ = 0; }
    if (down & kBtnSelect) { page_ = (page_ + 1) % kPages; sel_ = 0; }
    if (down & kBtnY) sel_ = (sel_ + slots(page_) - 1) % slots(page_);
    if (down & kBtnA) sel_ = (sel_ + 1) % slots(page_);
    const int dir = (down & kBtnX) ? 1 : (down & kBtnB) ? -1 : 0;
    if (dir) {
      repeatDir_ = nudge(dir, 1, st, ms, out) ? dir : 0;
      repeatStart_ = ms; repeatNext_ = ms + 400;
    } else if (repeatDir_ && (held & (repeatDir_ > 0 ? kBtnX : kBtnB))) {
      if (int32_t(ms - repeatNext_) >= 0) {
        const uint32_t heldMs = ms - repeatStart_;
        const int id = slot(page_, sel_);
        const bool fast = heldMs > 2000 && (((id == kPitch1 || id == kPitch2) && st.val[kStep] < 0.5f) || id == kMix || id == kTone);
        nudge(repeatDir_, fast ? 5 : 1, st, ms, out);
        repeatNext_ = ms + (heldMs > 1200 ? 50 : 120);
      }
    } else {
      repeatDir_ = 0;
    }
    return out;
  }

  // The Dwarf changed a control: show it at the bottom when it isn't on the current page.
  void midiChanged(int id, const PanelState& st, uint32_t ms) {
    for (int i = 0; i < 3; ++i) if (slot(page_, i) == id) return;
    Value v = value(id, st);
    char s[96]; std::snprintf(s, sizeof s, "%s %s%s%s%s", label(id), v.big, v.small, v.unit[0] ? " " : "", v.unit);
    toast(s, ms);
  }

  // 2 = full brightness, 1 = dimmed, 0 = off (spares the OLED from burn-in)
  int brightness(uint32_t ms) const {
    const uint32_t idle = ms - lastInput_;
    return idle > kOffMs ? 0 : idle > kDimMs ? 1 : 2;
  }
  void wake(uint32_t ms) { lastInput_ = ms; }

  void draw(Frame& fb, const PanelState& st, uint32_t ms) const {
    fb.clear();
    // header: page name, page dots, then flags from the right
    drawText(fb, 0, 1, pageName(page_), 1);
    const int dx = textWidth(pageName(page_), 1) + 4;
    for (int i = 0; i < kPages; ++i) {
      if (i == page_) fb.fill(dx + i * 5, 3, 3, 3);
      else fb.px(dx + 1 + i * 5, 4, true);
    }
    const char* flags[3] = {st.val[kStep] >= 0.5f ? "STP" : "FLT", st.pad ? "PAD" : "DW", st.bypass ? "BYP" : nullptr};
    int x = 128;
    for (const char* f : flags) {
      if (!f) continue;
      const int w = textWidth(f, 1);
      const bool inv = f[0] == 'D' || f[0] == 'B';  // DW and BYP stand out
      x -= w + (inv ? 2 : 0);
      if (inv) { fb.fill(x - 1, 0, w + 2, 9); drawText(fb, x, 1, f, 1, false); }
      else drawText(fb, x, 1, f, 1);
      x -= 4;
    }
    fb.fill(0, 10, 128, 1);
    // two or three slots
    for (int i = 0; i < slots(page_); ++i) {
      const int x0 = i * 43, cx = x0 + 21, id = slot(page_, i);
      const bool sel = i == sel_;
      if (sel) fb.fill(x0, 12, 42, 32);
      drawTextCentered(fb, cx, 13, label(id), 1, !sel);
      Value v = value(id, st);
      const int wb = textWidth(v.big, 2), ws = v.small[0] ? textWidth(v.small, 1) + 2 : 0;
      const int vx = cx - (wb + ws) / 2;
      drawText(fb, vx, 21, v.big, 2, !sel);
      if (v.small[0]) drawText(fb, vx + wb + 2, 28, v.small, 1, !sel);
      if (v.unit[0]) drawTextCentered(fb, cx, 36, v.unit, 1, !sel);
    }
    fb.fill(0, 45, 128, 1);
    // bottom strip
    if (int32_t(toastUntil_ - ms) > 0) {
      drawTextCentered(fb, 64, 52, toast_, 1);
    } else if (page_ == 0) {
      drawText(fb, 0, 52, "P1", 1);
      drawText(fb, 128 - textWidth("P2", 1), 52, "P2", 1);
      fb.fill(16, 56, 96, 1);
      for (int t = 0; t <= 4; ++t) fb.fill(16 + t * 24, 54, 1, 5);
      const int mx = 16 + int(std::lround(st.val[kMix] / 100.0f * 95.0f));
      fb.fill(mx - 2, 51, 5, 11); fb.fill(mx - 1, 52, 3, 9, false);
    } else if (page_ == 1) {
      // Tone on a log scale 1k..20k: below the bar's end is shifted, above it stays dry
      auto lx = [](float hz) { return 4 + int(std::lround(std::log(hz / 1000.0f) / std::log(20.0f) * 119.0f)); };
      const float hz = st.val[kTone];
      const char* t = hz >= 19950.0f ? "ALL SHIFTED" : "DRY ABOVE";
      drawText(fb, 124 - textWidth(t, 1), 47, t, 1);
      fb.fill(4, 61, 120, 1);
      for (float f : {1000.0f, 2000.0f, 5000.0f, 10000.0f, 20000.0f}) fb.fill(lx(f), 59, 1, 3);
      fb.fill(4, 55, std::max(1, lx(hz) - 4), 4);
    } else if (page_ == 2) {
      drawTextCentered(fb, 64, 52, st.val[kClassic] >= 0.5f ? "BUFFER SETS THE JUMPS" : "NO BUFFER NEEDED", 1);
    } else {
      drawTextCentered(fb, 64, 52, st.pad ? (st.linked ? "MIDI IN IGNORED" : "GAMEPAD IN CONTROL") : "DWARF IN CONTROL", 1);
    }
  }

 private:
  struct Value { char big[24] = ""; char small[24] = ""; char unit[12] = ""; };

  static const char* label(int id) {
    switch (id) {
      case kPitch1: return "PITCH1";
      case kMix: return "MIX";
      case kPitch2: return "PITCH2";
      case kTone: return "TONE";
      case kBuffer: return "BUFFER";
      case kStep: return "STEP";
      case kClassic: return "ENGINE";
      case kSlotSource: return "SOURCE";
      case kSlotBypass: return "BYPASS";
      case kSlotMidi: return "MIDI";
      default: return "";
    }
  }
  // Values are always 2x; FLOAT tenths go small beside them; units on the line below.
  static Value value(int id, const PanelState& st) {
    Value v;
    const bool step = st.val[kStep] >= 0.5f;
    switch (id) {
      case kPitch1: case kPitch2: {
        const float x = st.val[id];
        const long t = std::lround(std::fabs(x) * 10.0f);
        const char* sign = t == 0 ? "" : x > 0 ? "+" : "-";
        if (step) { const long r = std::lround(std::fabs(x)); std::snprintf(v.big, sizeof v.big, "%s%ld", r == 0 ? "" : sign, r); }
        else { std::snprintf(v.big, sizeof v.big, "%s%ld", sign, t / 10); std::snprintf(v.small, sizeof v.small, ".%ld", t % 10); }
        break;
      }
      case kMix: std::snprintf(v.big, sizeof v.big, "%ld", std::lround(st.val[kMix])); break;
      case kTone:
        if (st.val[kTone] >= 19950.0f) std::snprintf(v.big, sizeof v.big, "FULL");
        else { std::snprintf(v.big, sizeof v.big, "%.1f", st.val[kTone] / 1000.0f); std::snprintf(v.unit, sizeof v.unit, "KHZ"); }
        break;
      case kClassic:
        std::snprintf(v.big, sizeof v.big, st.val[kClassic] >= 0.5f ? "OLD" : "NEW");
        if (st.val[kClassic] >= 0.5f) std::snprintf(v.unit, sizeof v.unit, "CLASSIC");
        break;
      case kBuffer:
        if (st.val[kClassic] < 0.5f) { std::snprintf(v.big, sizeof v.big, "-"); break; }  // only the classic engine has one
        std::snprintf(v.big, sizeof v.big, "%ld", std::lround(st.val[kBuffer])); std::snprintf(v.unit, sizeof v.unit, "MS"); break;
      case kStep:
        std::snprintf(v.big, sizeof v.big, step ? "1" : "0");
        if (!step) std::snprintf(v.small, sizeof v.small, ".1");
        std::snprintf(v.unit, sizeof v.unit, "ST");
        break;
      case kSlotSource: std::snprintf(v.big, sizeof v.big, st.pad ? "PAD" : "MIDI"); std::snprintf(v.unit, sizeof v.unit, st.pad ? "GAMEPAD" : "DWARF"); break;
      case kSlotBypass: std::snprintf(v.big, sizeof v.big, st.bypass ? "ON" : "OFF"); break;
      case kSlotMidi: std::snprintf(v.big, sizeof v.big, st.linked ? "YES" : "NO"); std::snprintf(v.unit, sizeof v.unit, "RESYNC"); break;
      default: break;
    }
    return v;
  }
  static float stepOf(int id, const PanelState& st) {
    if (id == kPitch1 || id == kPitch2) return st.val[kStep] >= 0.5f ? 1.0f : 0.1f;
    return id == kTone ? 100.0f : 1.0f;
  }
  void toast(const char* s, uint32_t ms) {
    size_t i = 0;
    for (; s[i] && i + 1 < sizeof toast_; ++i) toast_[i] = s[i];  // longest toasts fit the 128-px strip
    toast_[i] = 0; toastUntil_ = ms + 1300;
  }

  // One press (or repeat) of X (+1) or B (-1). Returns true when holding should repeat.
  bool nudge(int dir, int mult, PanelState& st, uint32_t ms, Out& out) {
    const int id = slot(page_, sel_);
    switch (id) {
      case kSlotSource:
        st.pad = !st.pad; out.changed = true;
        if (!st.pad) out.resync = true;  // take over the Dwarf's current settings
        toast(st.pad ? "GAMEPAD IN CONTROL" : "DWARF IN CONTROL", ms);
        return false;
      case kSlotBypass: st.bypass = !st.bypass; out.changed = true; return false;
      case kSlotMidi:
        if (st.linked) { out.resync = true; toast("RESYNC SENT", ms); } else toast("NO MIDI DEVICE", ms);
        return false;
      default: break;
    }
    if (!st.pad) { toast("DWARF HAS CONTROL", ms); return false; }
    if (id == kBuffer && st.val[kClassic] < 0.5f) { toast("OLD ENGINE ONLY", ms); return false; }
    out.changed = true;
    if (id == kStep || id == kClassic) { st.val[id] = st.val[id] >= 0.5f ? 0.0f : 1.0f; return false; }
    const CtlInfo& c = kCtlInfo[id];
    const float s = stepOf(id, st);
    const float base = (id == kPitch1 || id == kPitch2) && st.val[kStep] >= 0.5f ? std::round(st.val[id]) : st.val[id];
    const float v = std::round((base + float(dir * mult) * s) / s) * s;
    st.val[id] = clampV(v, c.lo, c.hi);
    return true;
  }

  int page_ = 0, sel_ = 0, repeatDir_ = 0;
  uint32_t prev_ = 0, repeatStart_ = 0, repeatNext_ = 0, lastInput_ = 0, toastUntil_ = 0;
  char toast_[32] = "";
};

}  // namespace r3k
