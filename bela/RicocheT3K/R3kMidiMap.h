// RicocheT3K for Bela Gem: the MIDI CC map, shared with the Dwarf plugin (src/engine.cpp, kCc).
// Pure logic: bytes in, controls out (and back), no Bela or ALSA calls, so it is unit-tested on a PC.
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
};
constexpr int kMidiChannel = 0;  // channel 1
constexpr int kResyncCc = 26;    // ask the other side to send every value
constexpr double kCcMinGapSec = 0.010;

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
        if (!m.fine) { ctl.set(id, ccDecode(id, value), Controls::Source::Midi); return true; }
        msb_[id] = uint8_t(value);
        if (!lsbSeen_[id]) ctl.set(id, ccDecode(id, value << 7), Controls::Source::Midi);
        return true;
      }
      if (m.fine && cc == m.cc + 32) {
        lsbSeen_[id] = true;
        ctl.set(id, ccDecode(id, (msb_[id] << 7) | value), Controls::Source::Midi);
        return true;
      }
    }
    return false;
  }

 private:
  uint8_t msb_[kNumCtl] = {};
  bool lsbSeen_[kNumCtl] = {};
};

// Sends the Gem's own control changes (and full dumps) as CCs, rate-limited like the Dwarf plugin:
// at most one message per control every 10 ms while turning, switches and buttons instantly.
// send(status, data1, data2) writes one 3-byte message to every output.
class CcSender {
 public:
  explicit CcSender(double sampleRate = 48000.0) {
    setRate(sampleRate);
    for (int id = 0; id < kNumCtl; ++id) lastAt_[id] = INT64_MIN / 2;
  }
  void setRate(double sr) { minGap_ = int64_t(sr * kCcMinGapSec); if (minGap_ < 1) minGap_ = 1; }
  void requestDump() { dump_ = true; }

  // Call once per audio block with the running sample clock.
  template <typename Send> void poll(Controls& ctl, int64_t clock, Send send) {
    pending_ |= ctl.takeLocalChanges();
    const bool dump = dump_; dump_ = false;
    for (int id = 0; id < kNumCtl; ++id) {
      const uint32_t bit = 1u << id;
      if (!dump && !(pending_ & bit)) continue;
      const CcInfo& m = kCcInfo[id];
      if (!dump && !m.instant && clock - lastAt_[id] < minGap_) continue;  // try again next block
      const int v = ccEncode(id, ctl.get(id));
      const uint8_t status = uint8_t(0xB0 | kMidiChannel);
      if (m.fine) { send(status, uint8_t(m.cc), uint8_t(v >> 7)); send(status, uint8_t(m.cc + 32), uint8_t(v & 127)); }
      else send(status, uint8_t(m.cc), uint8_t(v));
      pending_ &= ~bit; lastAt_[id] = clock;
    }
  }
  template <typename Send> static void sendResyncRequest(Send send) {
    send(uint8_t(0xB0 | kMidiChannel), uint8_t(kResyncCc), uint8_t(127));
  }

 private:
  uint32_t pending_ = 0; bool dump_ = false;
  int64_t minGap_ = 480, lastAt_[kNumCtl];
};

}  // namespace r3k
