// Bela Gem port check: the Gem, fed the Dwarf plugin's MIDI out, must sound exactly like the plugin.
//  1. CC round trip: every grid value of every control, encoded by the plugin (ccValue in src/engine.cpp)
//     and decoded by the Gem (R3kMidiMap.h), gives the same engine parameters as on the Dwarf.
//  2. 14-bit pairing, channel filter, resync request and Gem -> MIDI out encoding.
//  3. Audio: the LV2 plugin at 16-frame blocks vs the Gem path (CCs -> Controls -> R3kEngine.h),
//     with knob moves and glide footswitches along the way: output must be bit-identical.
// Build + run: tests/bela_test.sh
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <random>
#include <vector>
#include "../src/engine.cpp"
#include "R3kControls.h"
#include "R3kMidiMap.h"

static int gFails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { if (gFails++ < 20) { std::printf("FAIL: " __VA_ARGS__); std::printf("\n"); } } } while (0)

// The plugin's own quantisation of a control value (copied from its run(), ports 2..13).
static r3k::PitchShift::Params pluginParams(const float* c) {
  r3k::PitchShift::Params p;
  p.st = std::floor(c[2] * 10.0f + 0.5f) * 0.1f;
  p.st2 = std::floor(c[4] * 10.0f + 0.5f) * 0.1f;
  p.step = c[8] >= 0.5f; p.rise = c[5]; p.fall = c[7];
  p.curve = r3k::clampV(std::floor(c[6] * 0.2f + 0.5f) * 0.05f, -1.0f, 1.0f);
  p.win = int(std::lround(c[11]));
  p.tone = (c[10] >= 19950.0f) ? 0.0f : std::floor(c[10] * 0.01f + 0.5f) * 100.0f;
  p.mix = std::floor(c[3] + 0.5f) * 0.01f;
  p.glideMode = c[9] >= 0.5f;
  bool u = c[12] >= 0.5f, d = c[13] >= 0.5f;
  p.glide = (u && !d) ? r3k::Glide::Up : (d && !u) ? r3k::Glide::Down : r3k::Glide::None;
  return p;
}
static bool same(const r3k::PitchShift::Params& a, const r3k::PitchShift::Params& b) {
  return a.st == b.st && a.st2 == b.st2 && a.rise == b.rise && a.fall == b.fall && a.tone == b.tone && a.mix == b.mix &&
         a.curve == b.curve && a.step == b.step && a.glideMode == b.glideMode && a.glide == b.glide && a.win == b.win;
}

// What the Dwarf plugin sends for one port value: (cc, value) pairs, MSB first.
static void dwarfSend(int port, float v, std::vector<std::pair<int, int>>& out) {
  for (const CcMap& m : kCc) {
    if (m.port != port) continue;
    int x = ccValue(m, v);
    if (m.fine) { out.push_back({m.cc, x >> 7}); out.push_back({m.cc + 32, x & 127}); }
    else out.push_back({m.cc, x});
  }
}
static void deliver(const std::vector<std::pair<int, int>>& msgs, r3k::CcReceiver& rx, r3k::Controls& ctl) {
  bool rs = false;
  for (auto& m : msgs) CHECK(rx.onCc(0, m.first, m.second, ctl, rs), "CC %d not handled", m.first);
}

static void testRoundTrip() {
  // The map itself must match the plugin's.
  for (int id = 0; id < r3k::kNumCtl; ++id) {
    const CcMap& m = kCc[id];
    CHECK(m.port == id + 2 && m.cc == r3k::kCcInfo[id].cc && m.fine == r3k::kCcInfo[id].fine &&
          m.lo == r3k::kCtlInfo[id].lo && m.hi == r3k::kCtlInfo[id].hi, "map differs for control %d", id);
  }
  CHECK(kResyncCc == r3k::kResyncCc, "resync CC differs");
  long n = 0;
  for (int id = 0; id < r3k::kNumCtl; ++id) {
    const r3k::CtlInfo& c = r3k::kCtlInfo[id];
    const float step = c.toggle ? 1.0f : c.grid;
    const long count = long(std::lround((c.hi - c.lo) / step));
    for (long k = 0; k <= count; ++k) {
      // Knob value as the Dwarf holds it: the grid value as a float literal would be.
      const double perUnit = step < 1.0f ? std::round(1.0 / double(step)) : 1.0;
      const float v = step < 1.0f ? float((double(c.lo) * perUnit + double(k)) / perUnit) : float(double(c.lo) + double(k) * step);
      float ports[14];
      for (int j = 0; j < r3k::kNumCtl; ++j) ports[j + 2] = r3k::kCtlInfo[j].def;
      ports[id + 2] = v;
      r3k::Controls ctl; r3k::CcReceiver rx;
      std::vector<std::pair<int, int>> msgs; dwarfSend(id + 2, v, msgs);
      // Twice: the first pair also teaches the receiver that this sender uses LSBs.
      deliver(msgs, rx, ctl); deliver(msgs, rx, ctl);
      CHECK(same(ctl.params(), pluginParams(ports)), "%s = %.4f: Gem param differs (got %.4f)", c.name, v, ctl.get(id));
      if (c.grid > 0.0f) CHECK(ctl.get(id) == v, "%s = %.4f arrives as %.6f", c.name, v, ctl.get(id));
      ++n;
    }
  }
  std::printf("CC round trip: %ld values checked\n", n);
}

static void testReceiverAndSender() {
  r3k::Controls ctl; r3k::CcReceiver rx; bool rs = false;
  // A plain 7-bit controller (MSB only) still moves a fine control.
  rx.onCc(0, 14, 96, ctl, rs);
  CHECK(std::fabs(ctl.get(r3k::kPitch1) - 12.0f) < 0.1f, "MSB-only Pitch 1 = %.3f", ctl.get(r3k::kPitch1));
  // Once LSBs are seen, an MSB alone waits for its LSB (no coarse jump).
  rx.onCc(0, 46, 0, ctl, rs);
  const float before = ctl.get(r3k::kPitch1);
  rx.onCc(0, 14, 10, ctl, rs);
  CHECK(ctl.get(r3k::kPitch1) == before, "MSB applied before its LSB");
  rx.onCc(0, 46, 5, ctl, rs);
  CHECK(ctl.get(r3k::kPitch1) == r3k::ccDecode(r3k::kPitch1, (10 << 7) | 5), "MSB+LSB pair wrong");
  // Other channels are ignored; CC 26 is a resync request.
  CHECK(!rx.onCc(1, 15, 127, ctl, rs) && ctl.get(r3k::kMix) == 0.0f, "channel 2 not ignored");
  CHECK(rx.onCc(0, 26, 127, ctl, rs) && rs, "resync not seen");
  // MIDI in never echoes back out; local (panel) changes do, encoded like the plugin.
  r3k::CcSender tx(48000.0);
  std::vector<std::pair<int, int>> sent;
  auto rec = [&](uint8_t s, uint8_t a, uint8_t b) { CHECK(s == 0xB0, "status %02x", s); sent.push_back({a, b}); };
  tx.poll(ctl, 0, rec);
  CHECK(sent.empty(), "MIDI-in changes were echoed");
  ctl.set(r3k::kTone, 2500.0f, r3k::Controls::Source::Local);
  ctl.set(r3k::kStep, 0.0f, r3k::Controls::Source::Local);
  tx.poll(ctl, 1, rec);
  std::vector<std::pair<int, int>> want; dwarfSend(8, 0.0f, want); dwarfSend(10, 2500.0f, want);
  CHECK(sent == want, "Gem MIDI out differs from the plugin's encoding");
  // Rate limit: a second Tone move within 10 ms waits; a switch goes at once.
  sent.clear();
  ctl.set(r3k::kTone, 2600.0f, r3k::Controls::Source::Local);
  ctl.set(r3k::kStep, 1.0f, r3k::Controls::Source::Local);
  tx.poll(ctl, 100, rec);
  CHECK(sent.size() == 1 && sent[0].first == 20, "rate limit: sent %zu", sent.size());
  sent.clear(); tx.poll(ctl, 1 + 480, rec);
  CHECK(sent.size() == 2 && sent[0].first == 22, "held Tone not sent after 10 ms");
  sent.clear(); tx.requestDump(); tx.poll(ctl, 2000, rec);
  CHECK(sent.size() == 17, "dump sent %zu messages", sent.size());
  sent.clear(); r3k::CcSender::sendResyncRequest(rec);
  CHECK(sent.size() == 1 && sent[0].first == 26, "resync request");
  std::printf("MIDI receiver/sender: done\n");
}

static void testAudio() {
  const double sr = 48000.0; const int bs = 16;
  const int N = int(sr * 14);
  // Plucked notes with a noise floor.
  std::vector<float> x(size_t(N), 0.0f);
  std::mt19937 rng(7); std::normal_distribution<float> nd(0, 1);
  const double freqs[] = {82.4, 110, 146.8, 196, 246.9, 329.6, 164.8, 220, 293.7, 98, 130.8, 440};
  const int nn = 12, len = N / nn;
  for (int k = 0; k < nn; ++k) {
    int per = int(sr / freqs[k]); std::vector<float> d(static_cast<size_t>(per));
    for (auto& s : d) s = nd(rng) * 0.5f;
    for (int i = 0; i < len; ++i) { size_t j = size_t(i % per), j1 = size_t((i + 1) % per);
      float o = d[j]; d[j] = 0.996f * 0.5f * (d[j] + d[j1]); x[size_t(k * len + i)] += o * 0.4f; }
  }
  for (auto& s : x) s += nd(rng) * 1e-4f;

  // Knob moves (port, value) at times in seconds: shifts, mix, glide mode with footswitches, tone, buffer.
  struct Ev { double t; int port; float v; };
  const Ev evs[] = {
    {0.0, 2, -4.0f}, {1.0, 3, 50.0f}, {1.0, 4, 12.0f}, {2.0, 8, 0.0f}, {2.0, 2, -2.7f}, {3.0, 10, 2500.0f},
    {3.5, 11, 4.0f}, {4.0, 9, 1.0f}, {4.0, 2, 0.0f}, {4.0, 4, 7.0f}, {4.0, 3, 100.0f}, {4.5, 12, 1.0f},
    {5.5, 12, 0.0f}, {6.0, 6, -25.0f}, {6.0, 5, 300.0f}, {6.2, 13, 1.0f}, {7.0, 13, 0.0f}, {7.1, 7, 40.0f},
    {7.5, 12, 1.0f}, {7.6, 12, 0.0f}, {7.6, 13, 1.0f}, {8.5, 13, 0.0f}, {9.0, 9, 0.0f}, {9.0, 3, 30.0f},
    {9.0, 2, 5.0f}, {9.0, 4, -12.0f}, {10.0, 10, 20000.0f}, {10.5, 8, 1.0f}, {11.0, 11, 10.0f}, {12.0, 2, 0.0f},
    {12.0, 4, 0.0f},
  };
  const int nEv = int(sizeof evs / sizeof evs[0]);

  // Dwarf: the LV2 plugin.
  float ctl[17] = {}; for (int j = 0; j < r3k::kNumCtl; ++j) ctl[j + 2] = r3k::kCtlInfo[j].def;
  const LV2_Descriptor* D = lv2_descriptor(0);
  LV2_Handle h = D->instantiate(D, sr, "", nullptr);
  float in[bs], out[bs];
  D->connect_port(h, 0, in); D->connect_port(h, 1, out);
  for (int p = 2; p <= 14; ++p) D->connect_port(h, uint32_t(p), &ctl[p]);
  D->activate(h);
  // Gem: CCs from the plugin's encoder -> receiver -> controls -> engine.
  r3k::PitchShift gem; gem.prepare(sr);
  r3k::Controls gctl; r3k::CcReceiver rx;
  // Boot resync: the Dwarf dumps every value.
  { std::vector<std::pair<int, int>> m; for (int p = 2; p <= 13; ++p) dwarfSend(p, ctl[p], m); deliver(m, rx, gctl); }

  std::vector<float> buf(static_cast<size_t>(bs));
  int e = 0; long diff = 0; double maxd = 0, rms = 0;
  for (int b = 0; b + bs <= N; b += bs) {
    while (e < nEv && evs[e].t * sr <= b) {
      ctl[evs[e].port] = evs[e].v;
      std::vector<std::pair<int, int>> m; dwarfSend(evs[e].port, evs[e].v, m); deliver(m, rx, gctl);
      ++e;
    }
    for (int i = 0; i < bs; ++i) { in[i] = x[size_t(b + i)]; buf[size_t(i)] = in[i]; }
    D->run(h, bs);
    gem.setParams(gctl.params());
    gem.process(buf.data(), bs);
    for (int i = 0; i < bs; ++i) {
      double d = std::fabs(double(out[i]) - buf[size_t(i)]);
      if (d != 0.0) ++diff;
      maxd = std::max(maxd, d); rms += double(out[i]) * out[i];
    }
  }
  D->cleanup(h);
  CHECK(e == nEv, "only %d of %d events played", e, nEv);
  CHECK(rms > 1.0, "output is silent");
  CHECK(diff == 0, "Gem output differs from the plugin in %ld samples (max %.3g)", diff, maxd);
  std::printf("Audio, 16-frame blocks, %d knob/footswitch moves: %s\n", nEv, diff == 0 ? "bit-identical" : "DIFFERENT");
}

int main() {
  testRoundTrip();
  testReceiverAndSender();
  testAudio();
  if (gFails) { std::printf("%d check(s) failed\n", gFails); return 1; }
  std::printf("all Bela port checks passed\n");
  return 0;
}
