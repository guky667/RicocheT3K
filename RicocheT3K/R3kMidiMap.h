// RicocheT3K for Bela Gem: the MIDI CC map, shared with the Dwarf plugin (src/engine.cpp on main, kCc).
// Pure logic: bytes in, controls out, no Bela or ALSA calls, so it is unit-tested on a PC.
// Copyright (c) 2026 guky667, Gemini & Claude. SPDX-License-Identifier: MIT
#pragma once
#include <cmath>
#include <cstdint>
#include "R3kControls.h"

namespace r3k {

// Channel 1. Values are scaled over the control's full range, like MOD's MIDI learn.
// "fine" controls also carry a 14-bit LSB on CC+32 (MSB first, as the Dwarf sends them).
struct CcInfo { int cc; bool fine, instant; };
constexpr CcInfo kCcInfo[kNumCtl] = {
  {14, true, false},   // Pitch 1      (+46 LSB)
  {15, false, false},  // Mix
  {16, true, false},   // Pitch 2      (+48 LSB)
  {17, true, false},   // Rise         (+49 LSB)
  {18, false, false},  // Curve
  {19, true, false},   // Fall         (+51 LSB)
  {20, false, true},   // STEP
  {21, false, true},   // GLIDE mode
  {22, true, false},   // Tone         (+54 LSB)
  {23, false, true},   // Buffer
  {24, false, true},   // Glide Up     (momentary)
  {25, false, true},   // Glide Down   (momentary)
  {27, false, true},   // Classic
};
constexpr int kMidiChannel = 0;  // channel 1
constexpr int kResyncCc = 26;    // ask the other side to send every value

inline int ccFull(int id) { return kCcInfo[id].fine ? 16383 : 127; }

// Control value -> CC value (0..127, or 0..16383 for fine controls). Same maths as the plugin's ccValue().
inline int ccEncode(int id, float v) {
  const CtlInfo& c = kCtlInfo[id];
  float x = clampV((v - c.lo) / (c.hi - c.lo), 0.0f, 1.0f);
  if (c.toggle) x = v >= 0.5f ? 1.0f : 0.0f;
  return int(std::lround(x * float(ccFull(id))));
}
// CC value -> control value, snapped to the control's grid, so a knob value on the grid (a whole
// percent, a tenth of a semitone or millisecond, ...) arrives exactly as the Dwarf has it.
// tests/bela_test.cpp checks every grid value of every control.
inline float ccDecode(int id, int raw) {
  const CtlInfo& c = kCtlInfo[id];
  float x = float(raw) / float(ccFull(id));
  if (c.toggle) return x >= 0.5f ? 1.0f : 0.0f;
  float v = c.lo + x * (c.hi - c.lo);
  if (c.grid >= 1.0f) {
    v = float(double(std::lround(double(v) / c.grid)) * c.grid);
  } else if (c.grid > 0.0f) {
    const double perUnit = std::round(1.0 / double(c.grid));  // 10 for a 0.1 grid: k / 10 rounds like the literal
    v = float(double(std::lround(double(v) * perUnit)) / perUnit);
  }
  return clampV(v, c.lo, c.hi);
}

// Turns incoming CCs into control changes. A fine control applies its MSB on its own only until
// the sender is seen to use LSBs; after that it waits for the LSB, so a half-received pair never
// reaches the engine as a coarse jump.
class CcReceiver {
 public:
  // Returns true if the message was ours. Sets resync when the other side asks for our values.
  bool onCc(int channel, int cc, int value, Controls& ctl, bool& resync) {
    if (channel != kMidiChannel || value < 0 || value > 127) return false;
    if (cc == kResyncCc) { resync = true; return true; }
    for (int id = 0; id < kNumCtl; ++id) {
      const CcInfo& m = kCcInfo[id];
      if (cc == m.cc) {
        if (!m.fine) { ctl.set(id, ccDecode(id, value)); return true; }
        msb_[id] = uint8_t(value);
        if (!lsbSeen_[id]) ctl.set(id, ccDecode(id, value << 7));
        return true;
      }
      if (m.fine && cc == m.cc + 32) {
        lsbSeen_[id] = true;
        ctl.set(id, ccDecode(id, (msb_[id] << 7) | value));
        return true;
      }
    }
    return false;
  }

 private:
  uint8_t msb_[kNumCtl] = {};
  bool lsbSeen_[kNumCtl] = {};
};

// The Gem never sends control values back (control is one-way: Dwarf OR gamepad). It only asks
// the Dwarf for a full dump. send(status, data1, data2) writes one 3-byte message.
template <typename Send> void sendResyncRequest(Send send) {
  send(uint8_t(0xB0 | kMidiChannel), uint8_t(kResyncCc), uint8_t(127));
}

}  // namespace r3k
