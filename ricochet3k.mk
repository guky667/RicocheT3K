# Copyright (c) 2026 guky667, Gemini & Claude
# Pitch-shifter engine ported from the TONE3000 plugin (https://github.com/tone-3000/tone3000-plugin):
# Copyright (c) 2026 TONE3000. Used under the MIT License.
# Glide inspired by the DigiTech Ricochet; dual shifter inspired by the Valeton GP-50's shifter.
# Not affiliated with TONE3000, DigiTech or Valeton; all trademarks belong to their owners.
# SPDX-License-Identifier: MIT
# RICOCHET3K -- native mono TD-PSOLA pitch shifter LV2 plugin for MOD Dwarf.

RICOCHET3K_VERSION = 61d38eb638449647fb8395a35c5b8dab7e981ba7
RICOCHET3K_SITE = https://github.com/DISTRHO/DPF.git
RICOCHET3K_SITE_METHOD = git
RICOCHET3K_BUNDLES = ricochet3k.lv2

define RICOCHET3K_CPP
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#if defined(__has_include) && __has_include(<lv2/core/lv2.h>)
#include <lv2/core/lv2.h>
#elif defined(__has_include) && __has_include(<lv2/lv2plug.in/ns/lv2core/lv2.h>)
#include <lv2/lv2plug.in/ns/lv2core/lv2.h>
#else
extern "C" {
typedef void* LV2_Handle;
typedef struct LV2_Feature { const char* URI; void* data; } LV2_Feature;
typedef struct LV2_Descriptor {
  const char* URI;
  LV2_Handle (*instantiate)(const struct LV2_Descriptor*, double, const char*, const LV2_Feature* const*);
  void (*connect_port)(LV2_Handle, uint32_t, void*);
  void (*activate)(LV2_Handle);
  void (*run)(LV2_Handle, uint32_t);
  void (*deactivate)(LV2_Handle);
  void (*cleanup)(LV2_Handle);
  const void* (*extension_data)(const char*);
} LV2_Descriptor;
}
#endif
#ifndef LV2_SYMBOL_EXPORT
#define LV2_SYMBOL_EXPORT __attribute__((visibility("default")))
#endif

// Minimal LV2 atom + URID declarations (stable ABI), so the recipe needs no extra headers.
namespace r3k_lv2 {
struct Atom { uint32_t size, type; };
struct AtomEvent { int64_t frames; Atom body; };
struct AtomSequenceBody { uint32_t unit, pad; };
struct AtomSequence { Atom atom; AtomSequenceBody body; };
typedef uint32_t (*MapFn)(void* handle, const char* uri);
struct UridMap { void* handle; MapFn map; };
constexpr const char* kUridMapUri = "http://lv2plug.in/ns/ext/urid#map";
constexpr const char* kMidiEventUri = "http://lv2plug.in/ns/ext/midi#MidiEvent";
constexpr const char* kSequenceUri = "http://lv2plug.in/ns/ext/atom#Sequence";
inline uint32_t pad8(uint32_t n) { return (n + 7u) & ~7u; }
}  // namespace r3k_lv2

namespace {
constexpr const char* kUri = "urn:guky667:ricochet3k";
constexpr double kPi = 3.14159265358979323846, kLn2Over12 = 0.05776226504666210912;
constexpr double kMinDelayMs = 2.0, kBlendSec = 0.015;
constexpr double kFadeMs = 30.0, kFadeMaxMs = 120.0, kFadeMinMs = 6.0, kOnsetFadeMs = 2.0;
constexpr double kFadeNccHi = 0.95, kFadeNccLo = 0.6, kMaxCorrMs = 25.0, kOnsetSpanMs = 4.0;
constexpr double kRefractoryMs = 40.0, kDetHpfHz = 600.0, kDetSmoothMs = 2.0;
constexpr double kOnsetMin = 7.94, kOnsetMax = 3.98, kCoarseRate = 12000.0;
constexpr double kSearchLeadMs = 4.0, kSearchLeadLongMs = 16.0;
constexpr double kUpshiftShare = 0.5, kSearchKeep = 0.1, kSearchKeepSamples = 20.0;
constexpr float kToneMinHz = 1000.0f, kToneMaxHz = 20000.0f, kToneOffHz = 19950.0f;
constexpr int kMaxSt = 24, kHistCells = 50, kHistSkip = 5, kSubBlock = 16;
// The new engine (struct Head)
constexpr double kNewCapMs = 40.0, kNewCorrMs = 12.0, kNewLeadMs = 10.0, kNewHoldMs = 60.0;
constexpr double kNewFadeMs = 30.0, kNewFadeMaxMs = 60.0, kNewEarlyMs = 2.5;
constexpr float kNewGood = 0.90f, kNewMaybe = 0.75f;
constexpr int kNewMaxFine = 4, kNewWork = 400;  // fine checks per search; multiplies per sample, both voices together
constexpr int kWinMinMs = 12, kWinMaxMs = 48, kDefWin = 23;  // Buffer port, whole ms

template <typename T> inline T clampV(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }
enum class Glide { None = 0, Up = 1, Down = -1 };

struct Smoother {
  float cur = 0, tgt = 0, step = 0; int left = 0, steps = 1;
  void reset(double sr, double sec) { steps = std::max(1, int(std::lround(sr * sec))); cur = tgt; left = 0; }
  void setNow(float v) { cur = tgt = v; left = 0; }
  void set(float v) { if (v == tgt) return; tgt = v; left = steps; step = (tgt - cur) / float(steps); }
  float next() { if (left <= 0) return tgt; cur += step; if (--left == 0) cur = tgt; return cur; }
  bool active() const { return left > 0; }
};

struct LR4 {
  enum class Type { LP, HP, AP };
  struct Bq {
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    float run(float x) {
      float y = b0 * x + z1;
      z1 = b1 * x - a1 * y + z2 + 1e-18f;
      z2 = b2 * x - a2 * y;
      return y;
    }
    void reset() { z1 = z2 = 0; }
  };
  Type type = Type::LP; double sr = 48000; float hz = 1000; Bq s1, s2;
  void prepare(double r, Type t) { sr = r; type = t; reset(); set(hz); }
  void reset() { s1.reset(); s2.reset(); }
  void set(float f) {
    hz = f;
    double w = 2.0 * kPi * f / sr, c = std::cos(w), a = std::sin(w) / std::sqrt(2.0), a0 = 1.0 + a;
    double b0 = type == Type::LP ? (1 - c) * 0.5 : type == Type::HP ? (1 + c) * 0.5 : 1 - a;
    double b1 = type == Type::LP ? (1 - c) : type == Type::HP ? -(1 + c) : -2 * c;
    double b2 = type == Type::AP ? 1 + a : b0;
    s1.b0 = s2.b0 = float(b0 / a0); s1.b1 = s2.b1 = float(b1 / a0); s1.b2 = s2.b2 = float(b2 / a0);
    s1.a1 = s2.a1 = float((-2 * c) / a0); s1.a2 = s2.a2 = float((1 - a) / a0);
  }
  float run(float x) { return type == Type::AP ? s1.run(x) : s2.run(s1.run(x)); }
};

struct Ring {
  std::vector<float> buf; uint32_t mask = 0;
  void init(int m) { int n = 1; while (n < m) n <<= 1; buf.assign(size_t(n), 0); mask = uint32_t(n - 1); }
  void clear() { std::fill(buf.begin(), buf.end(), 0.0f); }
  void write(int64_t i, float x) { buf[uint32_t(i) & mask] = x; }
  float at(int64_t i) const { return buf[uint32_t(i) & mask]; }
};

struct MirroredRing {
  std::vector<float> buf; uint32_t mask = 0; int sz = 0;
  void init(int m) { sz = 1; while (sz < m) sz <<= 1; buf.assign(size_t(sz) * 2, 0); mask = uint32_t(sz - 1); }
  void clear() { std::fill(buf.begin(), buf.end(), 0.0f); }
  void write(int64_t i, float x) { uint32_t k = uint32_t(i) & mask; buf[k] = buf[k + uint32_t(sz)] = x; }
  float at(int64_t i) const { return buf[uint32_t(i) & mask]; }
  float read(double pos) const {
    int64_t i = int64_t(std::floor(pos)); float t = float(pos - double(i));
    float xm1 = at(i - 1), x0 = at(i), x1 = at(i + 1), x2 = at(i + 2);
    float c = 0.5f * (x1 - xm1), v = x0 - x1, w = c + v, a = w + v + 0.5f * (x2 - x0), b = w + a;
    return ((a * t - b) * t + c) * t + x0;
  }
  const float* winEnd(int64_t i, int n) const { return buf.data() + (int(uint32_t(i) & mask) + sz - n); }
};

// Cross-correlation only. The candidate window's energy comes from WinEnergy below,
// which slides along with the search instead of being recomputed for every candidate.
static inline double dotXY(const float* __restrict__ x, const float* __restrict__ y, int len) {
  float xy[8] = {};
  int i = 0;
  for (; i + 8 <= len; i += 8)
    for (int k = 0; k < 8; ++k) xy[k] += x[i + k] * y[i + k];
  for (; i < len; ++i) xy[0] += x[i] * y[i];
  double sxy = 0.0;
  for (int k = 0; k < 8; ++k) sxy += xy[k];
  return sxy;
}

// Energy of the n samples ending before index i, updated in O(1) when the search moves
// one sample (decimated: one coarse step) forward or back, recomputed exactly every
// kResync steps or after any jump. Accumulated in double.
struct WinEnergy {
  static constexpr int kResync = 64;
  int64_t idx = 0; double e = 0.0; int n = 0, steps = 0; bool valid = false;
  void invalidate() { valid = false; }
  double at(const MirroredRing& r, int64_t i, int len) {
    if (valid && len == n && steps < kResync && (i == idx + 1 || i == idx - 1)) {
      double in, out;
      if (i == idx + 1) { in = r.at(idx); out = r.at(idx - len); }
      else              { in = r.at(i - len); out = r.at(i); }
      e += in * in - out * out;
      if (e < 0.0) e = 0.0;
      ++steps;
    } else {
      const float* y = r.winEnd(i, len);
      double s = 0.0;
      for (int k = 0; k < len; ++k) s += double(y[k]) * y[k];
      e = s; n = len; steps = 0; valid = true;
    }
    idx = i;
    return e;
  }
};

struct Search {
  static constexpr int kTop = 3;
  static constexpr int kMaxRefine = kTop * 31;
  bool active = false, ready = false, refining = false;
  int lo = 0, hi = 0, next = 0, lead = 0, nTop = kTop;
  int rateNum = 1, rateDen = 1, accNum = 0, credit = 0, maxCredit = 16;
  int refineD[kMaxRefine] = {};
  int nRefine = 0, nextRefine = 0, bestD = 0;
  double bestS = -1e9, bestN = 0, ratio0 = 1.0;
  double topS[kTop] = {-1e9, -1e9, -1e9};
  int topD[kTop] = {0, 0, 0};
  int64_t now0 = 0, a0 = 0, jump = 0;
};
// One shifted voice: its own read heads, splice search and crossfade. The ring
// buffers, onset detector and Tone crossover are shared by both voices.
struct Voice {
  double ratio = 1, rA = 0, rB = 0, fadeNcc = 1;
  double fadeC = 1, fadeS = 0, fadeDC = 1, fadeDS = 0;
  float fadeNccF = 1.0f; bool normFade = false;
  int fadeLeft = 0;
  float curSt = 0; bool gliding = false, fading = false, act = false;
  int64_t lastOnset = 0;
  int fLo = 0, fHi = 0, leadNow = 1;
  Search sc; std::vector<float> ref, refDec;
  double refXX = 0, refDecXX = 0;
  WinEnergy enFine, enDec;
  bool classic = false;  // the engine this voice plays with
  Smoother vs;  // 0 = this voice outputs the aligned dry, 1 = it outputs its shifted signal
  // splice plan, refreshed once per sub-block
  double r = 1, drift = 0, ld = 0, longTrig = 0;
  int ldI = 0, fd = 0, guard = 0, lLo = 0, lHi = 0, longCap = 1;
};
// The new engine: one read head with its own search. Like the classic one it reads the last few ms at another
// speed, but it jumps by the shortest whole cycle as soon as one fits, so the delay stays short without a Buffer
// setting. The search does a fixed amount of work per sample, shared by both voices, so it never piles up in one
// block. A pick pulls the head straight to the fresh sound with a 2 ms fade; while a note rings the fades are longer.
// The pick detector, the match-based fade and the 2 ms delay come from the classic engine (TONE3000).
struct HeadShared {  // what both heads use
  const MirroredRing *ring = nullptr, *dec = nullptr;  // the sound, and a copy at about 12 kHz for the rough search
  int coarse = 4, side = 4, corr = 576, corrDec = 144, minDel = 96, quick = 96, lead = 480, cap = 1920, span = 192, hold = 2880;
  double fade = 1440, fadeMax = 2880, early = 120, quickC = 1, quickS = 0;
  int budget = 0;                    // search work left for this sample
  int64_t lastPick = -(1 << 30);
  void prepare(double sr, const MirroredRing& r, const MirroredRing& d, int c) {
    ring = &r; dec = c > 1 ? &d : &r; coarse = c; side = std::max(4, c);
    corr = std::max(32, int(sr * kNewCorrMs * 0.001) / 32 * 32); corrDec = corr / c;
    minDel = int(sr * kMinDelayMs * 0.001); quick = std::max(8, int(sr * kOnsetFadeMs * 0.001));
    lead = int(sr * kNewLeadMs * 0.001); cap = int(sr * kNewCapMs * 0.001); span = int(sr * kOnsetSpanMs * 0.001);
    hold = int(sr * kNewHoldMs * 0.001); fade = sr * kNewFadeMs * 0.001; fadeMax = sr * kNewFadeMaxMs * 0.001;
    early = sr * kNewEarlyMs * 0.001; quickC = std::cos(kPi / quick); quickS = std::sin(kPi / quick);
  }
};

struct Head {
  static constexpr int kMaxLags = 2 * 16 + 1;
  double ratio = 1, rate = 0;          // rate = |ratio - 1|: how fast the head drifts
  double rA = 0, rB = 0, rC = 0;       // read positions: playing, fading in, pick jump
  int fade = 0, cut = 0; bool level = false;
  double fadeC = 1, fadeS = 0, fadeDC = 1, fadeDS = 0, cutC = 1, cutS = 0; float fadeR = 1;
  double ready = 0, tryAt = 0;         // a found jump waiting for its moment; the delay where the next early try starts
  float match = 0;
  int minJ = 8; double drift = 0;      // the shortest useful jump: it must gain more than the head drifts while fading
  // the search in progress
  bool on = false, left = false, force = false, pick = false, picking = false;
  int dir = 1, k = 0, maxJ = 0, fine = -1, fines = 0, peakJ = 0, roughJ = 0;
  int64_t from = 0; float xx = 0, fxx = 0, p1 = 0, p2 = 0, low = 1, roughS = -2; double yy = -1, fyy = 0;
  float z[kMaxLags] = {};

  bool busy() const { return fade > 0 || cut > 0; }
  void place(double pos) {  // start over from this read position
    rA = rB = pos; fade = cut = 0; on = picking = false; ready = tryAt = 0;
  }
  void setRatio(double r, const HeadShared& s) {
    if (r == ratio) return;
    const bool turned = (r > 1.0) != (ratio > 1.0) || (r < 1.0) != (ratio < 1.0);
    ratio = r; rate = std::abs(r - 1.0); drift = rate * s.quick; minJ = int(drift) + 8;
    // a jump is whole cycles of the sound, so what was found stays good while the pitch glides
    if (turned) { on = picking = false; ready = tryAt = 0; }
    else if (ready < minJ && !picking) ready = 0;
  }

  // Looks for the shortest whole-cycle jump between minJ and most samples: compares the 12 ms before the head with
  // the 12 ms before (head + jump). way: +1 = towards now. must: settle for the best there is.
  void start(double pos, int way, int most, bool must, HeadShared& s) {
    on = true; left = pick = false; force = must; dir = way; k = 2; maxJ = most;
    fine = -1; fines = 0; roughJ = 0; p1 = p2 = 0; low = 1; roughS = -2; yy = -1;
    if (minJ > s.minDel) { left = true; k = std::max(2, minJ / s.coarse - 2); p1 = p2 = 1; }  // skip what is too short to use
    from = int64_t(std::floor(pos));
    const float* x = s.dec->winEnd(from / s.coarse, s.corrDec);
    xx = float(dotXY(x, x, s.corrDec)); s.budget -= s.corrDec;
  }
  void found(double jump, float how) { on = false; ready = jump; match = how; }
  static double sq(float v) { return double(v) * v; }

  // The fine check: one lag around a rough peak per call.
  void stepFine(HeadShared& s) {
    const MirroredRing& r = *s.ring; const int n = s.corr, lags = 2 * s.side + 1;
    const int64_t e = from + dir * (peakJ - s.side + fine);
    const float *x = r.winEnd(from, n), *y = r.winEnd(e, n);
    if (fine == 0) {
      if (!fines) { fxx = float(dotXY(x, x, n)); s.budget -= n; }
      fyy = dotXY(y, y, n); s.budget -= n;
    } else {
      fyy += dir > 0 ? sq(r.at(e - 1)) - sq(r.at(e - 1 - n)) : sq(r.at(e - n)) - sq(r.at(e));
    }
    z[fine] = float(dotXY(x, y, n)) / std::sqrt(fxx * float(std::max(0.0, fyy)) + 1e-18f); s.budget -= n;
    if (++fine < lags) return;
    fine = -1; ++fines;
    int c = 1;
    for (int i = 2; i < lags - 1; ++i) if (z[i] > z[c]) c = i;
    const float d = z[c - 1] - z[c + 1], bend = z[c - 1] - 2 * z[c] + z[c + 1];  // a parabola gives the fraction of a sample
    const float off = bend < 0 ? clampV(0.5f * d / bend, -0.5f, 0.5f) : 0.0f, top = z[c] - 0.25f * d * off;
    const double jump = double(peakJ - s.side + c) + double(off);
    if (top >= kNewGood) found(jump, top);
    else if (k * s.coarse > maxJ + s.coarse) found(force ? jump : 0.0, top);
  }

  // One small piece of the search.
  void step(HeadShared& s) {
    if (fine >= 0) { stepFine(s); return; }
    if (k * s.coarse > maxJ + s.coarse) {  // looked everywhere
      if (force && roughJ) { peakJ = roughJ; fine = 0; }
      else found(force ? double(maxJ) : 0.0, 0.0f);
      s.budget -= 1;
      return;
    }
    const MirroredRing& r = *s.dec; const int n = s.corrDec;
    const int64_t h = from / s.coarse, e = h + dir * k;
    const float *x = r.winEnd(h, n), *y = r.winEnd(e, n);
    if (yy < 0) { yy = dotXY(y, y, n); s.budget -= n; }
    else yy = std::max(0.0, yy + (dir > 0 ? sq(r.at(e - 1)) - sq(r.at(e - 1 - n)) : sq(r.at(e - n)) - sq(r.at(e))));
    const float m = float(dotXY(x, y, n)) / std::sqrt(xx * float(yy) + 1e-18f); s.budget -= n;
    if (pick) { if (m > roughS) { roughS = m; roughJ = k * s.coarse; } ++k; return; }
    low = std::min(low, m);
    if (m < 0.5f || m > low + 0.05f) left = true;  // a tiny jump always looks alike: first get away from here
    const int at = (k - 1) * s.coarse;             // was the previous spot a peak?
    if (left && p1 >= p2 && p1 > m && at >= minJ && at <= maxJ) {
      if (p1 > roughS) { roughS = p1; roughJ = at; }
      if (p1 >= kNewMaybe && fines < kNewMaxFine) { peakJ = at; fine = 0; }
    }
    p2 = p1; p1 = left ? m : 0.0f; ++k;
  }

  // 2 ms right after a pick, longer while the note rings, longest for a poor match. Never so long that the head
  // drifts back more than half the jump, or (upwards) runs into now.
  int fadeFor(double del, bool down, bool fresh, const HeadShared& s) const {
    if (fresh) return s.quick;
    double n = s.fade + clampV((kFadeNccHi - match) / (kFadeNccHi - kFadeNccLo), 0.0, 1.0) * (s.fadeMax - s.fade);
    n = std::min(n, 0.5 * ready / rate);
    if (!down) n = std::min(n, (del - 6.0) / rate);
    return std::max(s.quick, int(n));
  }

  // Decides whether to search or jump at this sample. Returns true when the head starts a jump.
  bool plan(int64_t now, bool picked, HeadShared& s) {
    if (cut || rate == 0.0) return false;
    const double pos = fade ? rB : rA, del = double(now) - pos;
    const bool down = ratio < 1.0, fresh = now - s.lastPick < s.hold;
    // where it must jump; upwards a little sooner while a note rings: room for the fade and for the next pick
    const double early = (down || fresh || rate > 1.5) ? 0.0 : std::min(s.early, rate * s.fade);
    const double edge = down ? double(s.cap) : s.minDel + drift + 4.0 + early;
    if (picked) {  // the most similar spot within 4 ms of the freshest one, whatever the match
      const int least = down ? s.minDel : int(edge) + s.coarse;
      if (del > least + s.span) {
        start(pos, 1, int(del) - least, true, s);
        pick = picking = true; k = std::max(2, (int(del) - least - s.span) / s.coarse); ready = 0;
      }
    }
    if (ready == 0.0 && !on && fade <= s.lead) {
      const int room = int(del) - s.minDel - 2;
      if (down ? del >= edge - rate * s.lead : del <= edge + rate * s.lead)
        start(pos, down ? 1 : -1, std::max(minJ, down ? room : s.cap - int(edge)), true, s);
      else if (down && del >= tryAt && room > minJ) {
        start(pos, 1, room, false, s); tryAt = room * 1.1 + double(s.coarse + s.minDel + 2);
      }
    }
    while (on && s.budget > 0) step(s);
    if (picking) {
      if (on) return false;
      picking = false;
      const bool go = ready > 0.0;
      if (go) { rC = pos + ready; cut = s.quick; cutC = 1; cutS = 0; }
      ready = tryAt = 0;
      return go;
    }
    if (fade || (down ? ready == 0.0 && del < edge : del > edge)) return false;
    if (ready == 0.0) {  // out of time: the best spot so far, but a search still running may finish first
      if (on && (down ? del < edge + s.lead : del > drift + 6.0)) return false;
      ready = on && roughJ ? roughJ : std::max(minJ, down ? s.cap - s.minDel : s.cap / 2); match = 0;
    }
    rB = down ? rA + ready : rA - ready;
    fade = fadeFor(del, down, fresh, s); level = fade > s.quick; fadeR = clampV(match, 0.0f, 1.0f);
    fadeC = 1; fadeS = 0; fadeDC = std::cos(kPi / fade); fadeDS = std::sin(kPi / fade);
    ready = tryAt = 0; on = false;
    return true;
  }

  static void turn(double& c, double& s, double dc, double ds) { const double n = c * dc - s * ds; s = s * dc + c * ds; c = n; }
  // One sample of the shifted sound.
  float tick(int64_t now, const HeadShared& s) {
    const double newest = double(now) - 2.0; const MirroredRing& r = *s.ring;
    rA = std::min(rA, newest);
    float y = r.read(rA);
    if (fade) {
      float gB = float(0.5 - 0.5 * fadeC), gA = 1.0f - gB;
      if (level) {  // keeps the level when the two differ
        const float inv = 1.0f / std::sqrt(gA * gA + gB * gB + 2.0f * gA * gB * fadeR);
        gA *= inv; gB *= inv;
      }
      turn(fadeC, fadeS, fadeDC, fadeDS);
      rB = std::min(rB, newest);
      y = y * gA + gB * r.read(rB);
      if (--fade == 0) rA = rB;
      else rB += ratio;
    }
    rA += ratio;
    if (cut) {  // the pick jump fades over whatever was playing
      const float g = float(0.5 - 0.5 * cutC);
      turn(cutC, cutS, s.quickC, s.quickS);
      rC = std::min(rC, newest);
      y += g * (r.read(rC) - y); rC += ratio;
      if (--cut == 0) { rA = rC; fade = 0; }
    }
    return y;
  }
};
struct PitchShift {
  struct Params {
    float st = 0, st2 = 0, rise = 150, fall = 150, tone = 0, mix = 0, curve = 0;
    bool step = true, glideMode = false, remote = false, classic = false; Glide glide = Glide::None; int win = kDefWin;
  };

  double sr = 48000;
  Params p; float envSt = 0, gF = 0; int gSign = 1, gDir = 0; double gTau = 0.0;
  bool enabled = false, running = false, toneWasOff = true;
  Smoother wetSm, mixSm, toneSm, panSm;  // panSm: stereo split of the dry signal (follows Mix)
  MirroredRing ring, ringDec; Ring dryRing;
  int64_t written = 0, decWritten = 0;
  float decAcc = 0, invCoarse = 1;
  int decPhase = 0;
  int dMin = 0, dMax = 0, corrLen = 0, corrLenDec = 0;
  int fLen = 0, fMax = 0, fMin = 0;
  int oFade = 0, oSpan = 0, refrac = 0, cellLen = 1, coarse = 1;
  int sLead = 1, sLeadLong = 1;
  Voice vo[2]; Voice* v = &vo[0];
  Head head[2]; HeadShared hs;  // the new engine's side of the two voices
  double hpA = 0, hpZ1 = 0, hpZ2 = 0, smA = 0, eHf = 0, minAcc = 1e9, maxAcc = 0;
  double cachedMin = 1e9, cachedMax = 0;
  int cellPos = 0, cellIdx = 0; bool cachedDirty = true;
  int64_t statSplices = 0; double statNcc = 0.0;  // for the Splices / Match readouts; never affect the sound
  std::array<float, kHistCells> minH{}, maxH{};
  LR4 wetLP, wetLP2, dryHP;  // wetLP2: the right output's own low-pass (stereo)

  int winSamp(int ms) const { return int(sr * ms * 0.001); }
  int minDel() const { return int(sr * kMinDelayMs * 0.001); }

  void prepare(double r) {
    sr = r;
    fLen = std::max(8, int(sr * kFadeMs * 0.001));
    fMax = std::max(fLen, int(sr * kFadeMaxMs * 0.001));
    fMin = std::max(8, int(sr * kFadeMinMs * 0.001));
    oFade = std::max(8, int(sr * kOnsetFadeMs * 0.001));
    oSpan = int(sr * kOnsetSpanMs * 0.001);
    refrac = int(sr * kRefractoryMs * 0.001);
    sLead = std::max(1, int(sr * kSearchLeadMs * 0.001));
    sLeadLong = std::max(sLead, int(sr * kSearchLeadLongMs * 0.001));
    cellLen = std::max(1, int(sr * 0.001));
    coarse = std::min(16, std::max(1, int(std::lround(sr / kCoarseRate))));
    invCoarse = 1.0f / float(coarse);
    hpA = std::exp(-2.0 * kPi * kDetHpfHz / sr);
    smA = std::exp(-1.0 / (sr * kDetSmoothMs * 0.001));

    int maxCorr = int(sr * kMaxCorrMs * 0.001);
    int reach = winSamp(kWinMaxMs) + maxCorr + fMax + 2 * sLead + 3 * (sLeadLong + 4) + 64;
    ring.init(reach);
    ringDec.init(reach / coarse + 8);
    hs.prepare(sr, ring, ringDec, coarse);
    for (Voice& V : vo) {
      V.ref.assign(size_t(maxCorr), 0);
      V.refDec.assign(size_t(maxCorr / coarse + 1), 0);
      V.vs.reset(sr, kBlendSec);
    }
    dryRing.init(minDel() + 8);
    wetLP.prepare(sr, LR4::Type::LP); wetLP2.prepare(sr, LR4::Type::LP); dryHP.prepare(sr, LR4::Type::HP);
    toneSm.reset(sr, kBlendSec); toneWasOff = true; setTone(p.tone);
    wetSm.reset(sr, kBlendSec); mixSm.reset(sr, kBlendSec); mixSm.setNow(mixTarget());
    panSm.reset(sr, kBlendSec); panSm.setNow(mixTarget());
    applyWin(); hardReset();
  }

  void applyWin() {
    dMin = minDel(); dMax = winSamp(p.win);
    corrLen = std::min(dMax, int(sr * kMaxCorrMs * 0.001));
    corrLenDec = corrLen / coarse;
    for (Voice& V : vo) { v = &V; updateFade(); }
    v = &vo[0];
  }

  // Weight of voice 1 in the output (voice 0 gets the rest). In stereo, voice 0 goes left, voice 1 right.
  // Active: voice 0 = Pitch 1, voice 1 = Pitch 2, Mix crossfades them.
  // Glide: voice 0 holds Pitch 1, voice 1 glides from Pitch 1 to +|Pitch 2| (Up) or -|Pitch 2| (Down),
  // both measured from the original pitch. Mix sets where the glide lands: 100% = all gliding voice
  // (classic glide), 50% = both, 0% = glide muted. The gliding voice fades in over the first semitone
  // of travel, so at rest only voice 0 sounds (two shifters on the same pitch would comb-filter).
  float glideGoal() const { return float(gSign) * std::abs(p.step ? std::round(p.st2) : p.st2); }
  float glideSpan() const { return std::abs(glideGoal() - (p.step ? std::round(p.st) : p.st)); }
  float mixTarget() const {
    float m = clampV(p.mix, 0.0f, 1.0f);
    if (!p.glideMode) return m;
    float d = glideSpan();
    if (d <= 1e-3f) return 0.0f;
    float s = std::min(1.0f, gF * d / std::min(1.0f, d));
    return m * s;
  }

  void updateFade() {
    double d = std::abs(1.0 - v->ratio), hi = fMax, lead = sLead; int fl = fMin;
    if (v->ratio > 1.0) {
      hi = std::max<double>(fMin, std::min(hi, double(dMax - dMin) / (6.0 * d)));
      double cost = d * (2.0 * hi + lead + 4.0) + 6.0, bud = dMax * (1.0 - kUpshiftShare);
      if (cost > bud) { double k = bud / cost; hi *= k; lead *= k; fl = 8; }
    }
    v->fHi = std::max(fl, int(hi)); v->fLo = std::min(fLen, v->fHi); v->leadNow = std::max(1, int(lead));
  }

  void setTone(float hz) {
    bool on = hz > 0.0f;
    if (on) {
      float c = clampV(hz, kToneMinHz, kToneMaxHz);
      wetLP.set(c); wetLP2.set(c); dryHP.set(c);
      if (toneWasOff && !toneSm.active() && toneSm.cur <= 0.0f) {
        wetLP.reset(); wetLP2.reset(); dryHP.reset(); dryRing.clear();
      }
      toneWasOff = false;
    } else {
      toneWasOff = true;
    }
    toneSm.set(on ? 1.0f : 0.0f);
  }

  void setParams(const Params& np) {
    int w = clampV(np.win, kWinMinMs, kWinMaxMs);
    if (w != p.win) { p.win = w; applyWin(); for (Voice& V : vo) V.sc = Search{}; }
    p.st = clampV(np.st, -float(kMaxSt), float(kMaxSt));
    p.st2 = clampV(np.st2, -float(kMaxSt), float(kMaxSt));
    p.step = np.step; p.glideMode = np.glideMode; p.glide = np.glide;
    p.rise = std::max(0.0f, np.rise); p.fall = std::max(0.0f, np.fall);
    p.curve = clampV(np.curve, -1.0f, 1.0f);
    if (np.tone != p.tone) { p.tone = np.tone; setTone(p.tone); }
    p.mix = np.mix; p.remote = np.remote; p.classic = np.classic;
    mixSm.set(mixTarget());
  }

  bool isRunning() const { return running; }
  void hardReset() {
    ring.clear(); ringDec.clear(); dryRing.clear(); wetLP.reset(); wetLP2.reset(); dryHP.reset();
    written = 0; decWritten = 0; decAcc = 0; decPhase = 0;
    envSt = 0; gF = 0; gSign = 1; gDir = 0; gTau = 0.0; enabled = running = false;
    wetSm.setNow(0);
    for (Voice& V : vo) {
      V.curSt = 0; V.ratio = 1; V.gliding = V.fading = V.act = false; V.fadeLeft = 0;
      V.rA = V.rB = double(written - dMin); V.sc = Search{}; V.vs.setNow(0);
      V.lastOnset = -(1 << 30);
    }
    for (Head& H : head) H.place(double(written - dMin));
    hs.lastPick = -(1 << 30); hs.budget = 0;
    v = &vo[0];
    hpZ1 = hpZ2 = eHf = 0; minH.fill(1e9f); maxH.fill(0); minAcc = 1e9; maxAcc = 0;
    cellPos = 0; cellIdx = 0; cachedMin = 1e9; cachedMax = 0; cachedDirty = true;
  }

  void wakeReset(bool up) {
    v->rA = v->rB = double(written - (up ? dMax : dMin)); v->fading = false; v->fadeLeft = 0; v->sc = Search{};
    v->lastOnset = written;
    v->classic = p.classic;
    head[v - vo].place(double(written - (up ? hs.cap / 2 : dMin)));
  }

  // Engine switch: the other engine takes over at the same read position between two fades, so nothing clicks and
  // the two never run together.
  void swapEngine(int k) {
    Voice& V = vo[k]; Head& H = head[k];
    if (V.classic == p.classic || (V.classic ? V.fading : H.busy())) return;
    if (V.classic) H.place(V.rA);
    else { V.rA = V.rB = H.rA; V.sc = Search{}; }
    V.classic = p.classic;
  }

  // One sample of one voice with the new engine.
  float tickHead(Head& H, int64_t now, bool picked) {
    if (H.plan(now, picked, hs)) { ++statSplices; statNcc += clampV(double(H.match), 0.0, 1.0); }
    return H.tick(now, hs);
  }

  void applySt(float st) {
    if (st == v->curSt) return;
    v->curSt = st;
    double nr = std::pow(2.0, double(st) / 12.0);
    auto dir = [](double x) { return x > 1 ? 1 : x < 1 ? -1 : 0; };
    if (v->sc.active || v->sc.ready) {
      bool cancel = (dir(nr) != dir(v->ratio)) || (std::abs(nr - v->ratio) > kSearchKeep) ||
                    (std::abs(nr - v->sc.ratio0) * double(v->sc.lead + 4) > kSearchKeepSamples);
      if (cancel) v->sc = Search{};
    }
    v->ratio = nr; updateFade();
  }

  // Glide curve. c in [-1,1]: 0 = linear (constant st/ms); c > 0 = fast start,
  // soft landing; c < 0 = slow start, snappy finish. k = 1..4 is the exponent.
  static constexpr float kGZero = 1e-4f;
  static float curveK(float c) { return 1.0f + 3.0f * std::min(1.0f, std::abs(c)); }
  static float curveFwd(float t, float c) {
    t = clampV(t, 0.0f, 1.0f);
    if (c > 0.0f) return 1.0f - std::pow(1.0f - t, curveK(c));
    if (c < 0.0f) return std::pow(t, curveK(c));
    return t;
  }
  static float curveInv(float f, float c) {
    f = clampV(f, 0.0f, 1.0f);
    if (c > 0.0f) return 1.0f - std::pow(1.0f - f, 1.0f / curveK(c));
    if (c < 0.0f) return std::pow(f, 1.0f / curveK(c));
    return f;
  }
  // Glide fraction target: 1 while a glide button is held, else 0. A direct
  // Up<->Down switch first returns through 0 so the pitch never jumps.
  float glideTarget() const {
    if (p.glide == Glide::None || p.mix <= 0.0f) return 0.0f;  // Mix 0% mutes the glide
    int want = p.glide == Glide::Down ? -1 : 1;
    return (gF > kGZero && gSign != want) ? 0.0f : 1.0f;
  }

  void updateEnv(int n) {
    float a1 = p.step ? std::round(p.st) : p.st;
    float a2 = p.step ? std::round(p.st2) : p.st2;
    if (!p.glideMode) {
      v->gliding = false;
      gF = 0.0f; gSign = a2 < 0.0f ? -1 : 1; gDir = 0;
      envSt = a1;
      applySt(a1);
      return;
    }
    // Glide: from Pitch 1 to +-|Pitch 2| around the original pitch (sign of Pitch 2 ignored).
    if (p.glide != Glide::None && gF <= kGZero) gSign = (p.glide == Glide::Down) ? -1 : 1;
    float span = glideSpan();
    float tgt = glideTarget();
    float tMs = p.glide != Glide::None ? p.rise : p.fall;
    if (gF == tgt) {
      v->gliding = false; gDir = 0;
    } else if (tMs <= 0.0f || span <= 0.0f) {
      v->gliding = false; gF = tgt; gDir = 0;
    } else {
      // Progress is tracked as linear time (gTau, double) so the glide can never stall
      // short of its target; it is only re-derived from the position when direction changes.
      int dir = tgt > gF ? 1 : -1;
      if (dir != gDir) { gDir = dir; gTau = double(dir > 0 ? curveInv(gF, p.curve) : curveInv(1.0f - gF, p.curve)); }
      gTau += double(n) * 1000.0 / (sr * double(tMs));
      if (gTau >= 1.0) { v->gliding = false; gF = tgt; gDir = 0; }
      else { v->gliding = true; float f = curveFwd(float(gTau), p.curve); gF = dir > 0 ? f : 1.0f - f; }
    }
    envSt = clampV(a1 + gF * (glideGoal() - a1), -float(kMaxSt), float(kMaxSt));
  }

  int maxLeadNow() const {
    if (!v->gliding) return sLeadLong;
    float mag = p.glideMode ? glideSpan() : std::abs(p.step ? std::round(p.st2) : p.st2);
    float tMs = p.glide != Glide::None ? p.rise : p.fall;
    if (tMs <= 0.0f || mag <= 0.0f) return v->leadNow;
    double stPerSamp = (double(mag) / (double(tMs) * 0.001)) / sr * double(curveK(p.curve));  // peak speed of the curve
    double dRatioPerSamp = v->ratio * kLn2Over12 * stPerSamp;
    if (dRatioPerSamp <= 1e-12) return sLeadLong;
    int safeLead = int(std::sqrt(kSearchKeepSamples / dRatioPerSamp));
    return clampV(safeLead, v->leadNow, sLeadLong);
  }

  int lowGuard() const { return std::max(dMin, int(std::max(0.0, v->ratio - 1.0) * v->fHi) + 4); }
  int fadeFor(double ncc, double room) const {
    double t = clampV((kFadeNccHi - ncc) / (kFadeNccHi - kFadeNccLo), 0.0, 1.0);
    return std::max(8, int(std::min(v->fLo + t * (v->fHi - v->fLo), room)));
  }

  inline void writeSample(int64_t now, float x) {
    ring.write(now, x);
    if (coarse > 1) {
      decAcc += x;
      if (++decPhase == coarse) {
        ringDec.write(decWritten++, decAcc * invCoarse);
        decAcc = 0.0f;
        decPhase = 0;
      }
    }
  }

  double nccAt(int64_t b) {
    double yy = v->enFine.at(ring, b, corrLen);
    return dotXY(v->ref.data(), ring.winEnd(b, corrLen), corrLen) / (std::sqrt(v->refXX * yy) + 1e-9);
  }
  double nccDecAt(int64_t b) {
    int64_t i = b / coarse;
    double yy = v->enDec.at(ringDec, i, corrLenDec);
    return dotXY(v->refDec.data(), ringDec.winEnd(i, corrLenDec), corrLenDec) / (std::sqrt(v->refDecXX * yy) + 1e-9);
  }
  bool available(int d) const { return v->sc.now0 - d <= written; }

  void beginSearch(int lo, int hi, int lead) {
    v->sc.active = true; v->sc.ready = false; v->sc.refining = false;
    v->enFine.invalidate(); v->enDec.invalidate();
    v->sc.now0 = written - 1; v->sc.a0 = int64_t(std::floor(v->rA));
    v->sc.lo = lo; v->sc.hi = std::max(lo, hi); v->sc.lead = lead; v->sc.ratio0 = v->ratio;
    v->sc.next = v->sc.hi;
    if (coarse > 1) {
      // Largest d <= hi such that (now0 - d) is an exact multiple of coarse
      int64_t r = ((v->sc.now0 - v->sc.hi) % coarse + coarse) % coarse;
      int k = (r == 0) ? 0 : (coarse - int(r));
      v->sc.next = v->sc.hi - k;
    }
    v->sc.bestS = -1e9; v->sc.bestD = v->sc.lo; v->sc.bestN = 0.0;
    for (int k = 0; k < Search::kTop; ++k) { v->sc.topS[k] = -1e9; v->sc.topD[k] = v->sc.lo; }

    const float* x = ring.winEnd(v->sc.a0, corrLen);
    std::copy(x, x + corrLen, v->ref.begin());
    v->refXX = 0.0;
    for (int i = 0; i < corrLen; ++i) v->refXX += double(x[i]) * x[i];
    if (coarse > 1) {
      int off = corrLen - corrLenDec * coarse;
      v->refDecXX = 0.0;
      for (int j = 0; j < corrLenDec; ++j) {
        float acc = 0.0f;
        for (int k = 0; k < coarse; ++k) acc += x[off + j * coarse + k];
        float val = acc * invCoarse;
        v->refDec[size_t(j)] = val;
        v->refDecXX += double(val) * val;
      }
    }

    v->sc.nTop = (lead > 0 && !v->gliding) ? Search::kTop : 1;
    v->sc.nRefine = v->sc.nextRefine = 0;
    int cand = (v->sc.next >= v->sc.lo) ? ((v->sc.next - v->sc.lo) / coarse + 1) : 0;
    int refineUnits = (coarse > 1) ? v->sc.nTop * (2 * coarse - 1) * coarse : 0;
    int totalUnits = std::max(1, cand + refineUnits);
    v->sc.rateNum = totalUnits;
    v->sc.rateDen = lead > 0 ? lead : 1;
    v->sc.accNum = 0;
    v->sc.credit = 0;
    int perSamp = (totalUnits + v->sc.rateDen - 1) / v->sc.rateDen;
    v->sc.maxCredit = std::max(4 * coarse, 4 * perSamp);
  }

  void consider(int d, bool isCoarse) {
    double jump = std::max(1.0, std::abs(double(v->sc.now0 - v->sc.a0) - double(d)));
    double ncc = isCoarse ? nccDecAt(v->sc.now0 - d) : nccAt(v->sc.now0 - d);
    double s = -(1.0 - ncc) / jump;
    if (isCoarse) {
      for (int k = 0; k < Search::kTop; ++k) {
        if (s > v->sc.topS[k]) {
          for (int m = Search::kTop - 1; m > k; --m) { v->sc.topS[m] = v->sc.topS[m - 1]; v->sc.topD[m] = v->sc.topD[m - 1]; }
          v->sc.topS[k] = s; v->sc.topD[k] = d;
          break;
        }
      }
    }
    if (s > v->sc.bestS) { v->sc.bestS = s; v->sc.bestD = d; v->sc.bestN = ncc; }
  }

  void buildRefineList(int maxTops) {
    v->sc.refining = true;
    v->sc.nRefine = v->sc.nextRefine = 0;
    if (coarse <= 1) return;
    int tops = std::min(v->sc.nTop, maxTops);
    bool any = false;
    for (int k = 0; k < tops; ++k) {
      if (v->sc.topS[k] < -1e8) continue;
      any = true;
      int c = v->sc.topD[k];
      bool dup = false;
      for (int m = 0; m < k; ++m) dup = dup || (v->sc.topD[m] == c);
      if (dup) continue;
      for (int d = std::max(v->sc.lo, c - coarse + 1); d <= std::min(v->sc.hi, c + coarse - 1); ++d) {
        bool seen = false;
        for (int m = 0; m < v->sc.nRefine; ++m) seen = seen || (v->sc.refineD[m] == d);
        if (!seen && v->sc.nRefine < Search::kMaxRefine) v->sc.refineD[v->sc.nRefine++] = d;
      }
    }
    if (!any) {
      int mid = (v->sc.lo + v->sc.hi) / 2;
      for (int d = std::max(v->sc.lo, mid - coarse + 1); d <= std::min(v->sc.hi, mid + coarse - 1); ++d)
        if (v->sc.nRefine < Search::kMaxRefine) v->sc.refineD[v->sc.nRefine++] = d;
    }
    v->sc.bestS = -1e9;
  }

  void stepSearchSample() {
    if (v->sc.rateDen == 1) {
      v->sc.credit = v->sc.rateNum + v->sc.maxCredit;
    } else {
      v->sc.accNum += v->sc.rateNum;
      int add = 0;
      while (v->sc.accNum >= v->sc.rateDen) { v->sc.accNum -= v->sc.rateDen; ++add; }
      v->sc.credit = std::min(v->sc.credit + add, v->sc.maxCredit);
    }

    while (!v->sc.refining && v->sc.credit > 0 && v->sc.next >= v->sc.lo) {
      if (!available(v->sc.next)) return;
      consider(v->sc.next, coarse > 1);
      v->sc.next -= coarse;
      --v->sc.credit;
    }
    if (!v->sc.refining && v->sc.next < v->sc.lo) buildRefineList(v->sc.nTop);

    if (v->sc.refining) {
      while (v->sc.credit > 0 && v->sc.nextRefine < v->sc.nRefine) {
        if (!available(v->sc.refineD[v->sc.nextRefine])) return;
        consider(v->sc.refineD[v->sc.nextRefine++], false);
        v->sc.credit -= coarse;
      }
      if (v->sc.nextRefine >= v->sc.nRefine) {
        v->sc.jump = (v->sc.now0 - v->sc.bestD) - v->sc.a0;
        v->sc.active = false; v->sc.ready = true; v->sc.credit = 0;
      }
    }
  }

  void finishSearchBounded() {
    if (!v->sc.active) return;
    if (!v->sc.refining) {
      // Finish remaining coarse candidates with a bounded budget (<= 16 evals)
      if (v->sc.next >= v->sc.lo) {
        int rem = (v->sc.next - v->sc.lo) / coarse + 1;
        int mult = (rem > 16) ? ((rem + 15) / 16) : 1;
        int stride = mult * coarse;
        while (v->sc.next >= v->sc.lo && available(v->sc.next)) {
          consider(v->sc.next, coarse > 1);
          v->sc.next -= stride;
        }
      }
      buildRefineList(1);
    }
    int lim = std::min(v->sc.nRefine, v->sc.nextRefine + 2 * coarse);
    while (v->sc.nextRefine < lim && available(v->sc.refineD[v->sc.nextRefine]))
      consider(v->sc.refineD[v->sc.nextRefine++], false);
    if (v->sc.bestS < -1e8) v->sc.bestD = v->sc.topD[0];
    v->sc.jump = (v->sc.now0 - v->sc.bestD) - v->sc.a0;
    v->sc.active = false; v->sc.ready = true; v->sc.credit = 0;
  }

  void startFade(int64_t jump, int len) {
    v->sc.ready = false;
    double dest = double(written - 1) - (v->rA + double(jump));
    if (dest < 2.0 || dest > double(ring.sz) - 8.0) return;
    ++statSplices; statNcc += clampV(v->sc.bestN, 0.0, 1.0);
    v->rB = v->rA + double(jump); v->fading = true;
    v->fadeLeft = std::max(1, len);
    double step = kPi / double(v->fadeLeft);
    v->fadeC = 1.0; v->fadeS = 0.0;
    v->fadeDC = std::cos(step); v->fadeDS = std::sin(step);
    v->fadeNcc = clampV(v->sc.bestN, 0.0, 1.0); v->fadeNccF = float(v->fadeNcc); v->normFade = (v->fadeNcc < 0.999);
  }

  bool detectOnset(double x) {
    double hp = x - hpZ1 + hpA * hpZ2; hpZ1 = x; hpZ2 = hp;
    eHf = smA * eHf + (1.0 - smA) * hp * hp;
    if (cellPos == cellLen) {
      minH[size_t(cellIdx)] = float(minAcc);
      maxH[size_t(cellIdx)] = float(maxAcc);
      minAcc = 1e9; maxAcc = 0.0;
      if (++cellIdx >= kHistCells) cellIdx = 0;
      cellPos = 0;
      cachedDirty = true;
    }
    minAcc = std::min(minAcc, eHf);
    maxAcc = std::max(maxAcc, eHf);
    ++cellPos;
    if (cachedDirty) {
      cachedDirty = false;
      double rMin = 1e9, rMax = 0.0;
      for (int b = kHistSkip; b < kHistCells; ++b) {
        int c = cellIdx - b;
        if (c < 0) c += kHistCells;
        rMin = std::min(rMin, double(minH[size_t(c)]));
        rMax = std::max(rMax, double(maxH[size_t(c)]));
      }
      cachedMin = rMin; cachedMax = rMax;
    }
    return eHf > 1e-7 && eHf > cachedMin * kOnsetMin && eHf > cachedMax * kOnsetMax;
  }

  // Refresh one voice's splice plan for this sub-block (v = that voice).
  void planVoice() {
    Voice& V = *v;
    if (!V.classic) { head[v - vo].setRatio(V.ratio, hs); return; }
    V.r = V.ratio; V.drift = std::abs(1.0 - V.r); V.ld = V.drift * (V.leadNow + 4);
    V.ldI = int(std::ceil(V.ld)); V.fd = int(std::ceil(V.drift * (V.r > 1 ? V.fHi : fMin)));
    V.guard = lowGuard();
    V.lLo = V.r > 1 ? std::min(V.guard + V.fd + V.ldI + 2, dMax) : dMin;
    V.lHi = V.r < 1 ? std::max(dMin, dMax - V.fd - V.ldI - 2) : dMax;
    V.longCap = maxLeadNow();
    V.longTrig = V.drift * (V.longCap + 4);
  }

  // One sample of one voice (v): splice scheduling, search, crossfade, read. Returns the shifted sample.
  float tickVoice(int64_t now, bool onset, bool& tookOnset) {
    Voice& V = *v;
    const double r = V.r, drift = V.drift;
    double del = double(now) - V.rA;
    if (!V.fading) {
      if (!V.gliding && onset && now - V.lastOnset > refrac && del > V.lLo + oSpan) {
        V.lastOnset = now;
        beginSearch(V.lLo, std::min(V.lLo + oSpan, dMax), 0);
        stepSearchSample();
        startFade(V.sc.jump, oFade);
        tookOnset = true;
      } else if (r < 1.0) {
        if (!V.sc.active && !V.sc.ready && del >= dMax - V.longTrig) {
          int left = int(std::floor((double(dMax) - del) / drift)) - 4;
          int lead = std::max(V.leadNow, std::min(V.longCap, left));
          int shift = int(std::ceil(drift * (lead + 4)));
          int lo = V.lLo - shift;
          beginSearch(lo, std::max(lo, V.lHi - shift), lead);
        }
        if (V.sc.ready && del >= dMax) {
          double dest = del - double(V.sc.jump);
          double roomShort = (double(dMax) - dest - V.ld - 2.0) / drift;
          double roomLong = (double(dMax) - dest - V.longTrig - 2.0) / drift;
          double room = (roomLong >= double(V.fLo)) ? roomLong : roomShort;
          startFade(V.sc.jump, fadeFor(V.sc.bestN, room));
        }
      } else if (r > 1.0) {
        if (!V.sc.active && !V.sc.ready && del <= V.guard + V.longTrig) {
          int left = int(std::floor((del - double(V.guard)) / drift)) - 4;
          int lead = std::max(V.leadNow, std::min(V.longCap, left));
          int shift = int(std::ceil(drift * (lead + 4)));
          beginSearch(V.lLo + shift, V.lHi + shift, lead);
        }
        if (V.sc.active && del <= 6.0 + r) finishSearchBounded();
        if (V.sc.ready && del <= V.guard) startFade(V.sc.jump, fadeFor(V.sc.bestN, V.fHi));
      }
    }
    if (V.sc.active) stepSearchSample();

    float gA = 1.0f, gB = 0.0f;
    if (V.fading) {
      gB = float(0.5 - 0.5 * V.fadeC); gA = 1.0f - gB;
      if (V.normFade) {
        float invNm = 1.0f / std::sqrt(gA * gA + gB * gB + 2.0f * gA * gB * V.fadeNccF);
        gA *= invNm; gB *= invNm;
      }
      double nc = V.fadeC * V.fadeDC - V.fadeS * V.fadeDS;
      V.fadeS = V.fadeS * V.fadeDC + V.fadeC * V.fadeDS;
      V.fadeC = nc;
    }
    if (V.rA > double(now) - 2.0) V.rA = double(now) - 2.0;
    if (V.fading && V.rB > double(now) - 2.0) V.rB = double(now) - 2.0;
    float wet = ring.read(V.rA);
    if (V.fading) wet = wet * gA + gB * ring.read(V.rB);
    if (V.fading && --V.fadeLeft <= 0) { V.rA = V.rB; V.fading = false; }
    V.rA += r; V.rB += r;
    return wet;
  }

  // Wake, keep or retire each voice, and the shared on/off ramp (wetSm).
  void manageVoices(const bool want[2], const bool up[2]) {
    bool any = want[0] || want[1];
    if (!running) {
      if (!any) return;
      running = enabled = true; wetSm.set(1); wetLP.reset(); wetLP2.reset();
      for (int k = 0; k < 2; ++k) {
        Voice& V = vo[k]; V.act = false; V.vs.setNow(0);
        if (want[k]) { v = &V; wakeReset(up[k]); V.act = true; V.vs.setNow(1); }
      }
      v = &vo[0];
      return;
    }
    if (!any) {
      if (enabled) { enabled = false; wetSm.set(0); }  // fade everything out together
      return;
    }
    if (!enabled) { enabled = true; wetSm.set(1); }
    for (int k = 0; k < 2; ++k) {
      Voice& V = vo[k];
      float wNow = k == 0 ? 1.0f - mixSm.cur : mixSm.cur;
      float wTgt = k == 0 ? 1.0f - mixSm.tgt : mixSm.tgt;
      if (want[k]) {
        if (!V.act) {
          v = &V; wakeReset(up[k]); V.act = true;
          if (wNow <= 0.0f) V.vs.setNow(1);  // silent now: the Mix ramp brings it in
          else { V.vs.setNow(0); V.vs.set(1); }  // audible as dry: fade dry -> shifted
        } else {
          V.vs.set(1);
        }
      } else if (V.act) {
        if (wNow <= 0.0f && wTgt <= 0.0f) { V.act = false; V.vs.setNow(0); }
        else V.vs.set(0);
      }
    }
    v = &vo[0];
  }

  // bufR == nullptr: mono, everything mixed into buf. Otherwise stereo: buf = left = voice 0's share
  // (Pitch 1), bufR = right = voice 1's share (Pitch 2 / the glide); left + right = the mono output.
  void subBlock(float* buf, float* bufR, int n) {
    mixSm.set(mixTarget());
    if (!running) mixSm.setNow(mixSm.tgt);
    panSm.set(mixSm.tgt);
    float a1 = p.step ? std::round(p.st) : p.st;
    float a2 = p.step ? std::round(p.st2) : p.st2;
    bool w1on = (mixSm.tgt < 1.0f) || (mixSm.cur < 1.0f);
    bool w2on = (mixSm.tgt > 0.0f) || (mixSm.cur > 0.0f);
    bool want[2], up[2];
    want[0] = w1on && std::abs(a1) > 1e-3f;
    up[0] = a1 > 0.0f;
    if (!p.glideMode) {
      want[1] = w2on && std::abs(a2) > 1e-3f;
      up[1] = a2 > 0.0f;
    } else {
      bool held = glideTarget() > 0.0f && glideSpan() > 1e-3f;
      want[1] = (w2on || held) && (std::abs(a1) > 1e-3f || held || std::abs(envSt) > 1e-3f);
      float goal = p.glide != Glide::None ? float(p.glide == Glide::Down ? -1 : 1) * std::abs(a2) : a1;
      up[1] = goal > 0.0f;
    }
    if (p.remote) want[0] = want[1] = false;  // Remote: fade to dry, then the engine stops
    manageVoices(want, up);

    if (!running) {
      bool hp = (p.tone > 0.0f) || toneSm.active();
      for (int i = 0; i < n; ++i) {
        int64_t now = written++; float dry = buf[i];
        writeSample(now, dry);
        if (hp) dryRing.write(now, dryHP.run(dry));
        detectOnset(dry);
        if (bufR) { float r = panSm.next() * dry; bufR[i] = r; buf[i] = dry - r; }
      }
      return;
    }
    if (!p.glideMode) {
      v = &vo[0]; updateEnv(n); vo[1].gliding = false;
      if (vo[0].act) planVoice();
      v = &vo[1];
      if (vo[1].act) { applySt(a2); planVoice(); }
    } else {
      v = &vo[0]; v->gliding = false; applySt(a1);
      if (vo[0].act) planVoice();
      v = &vo[1]; updateEnv(n);
      if (vo[1].act) { applySt(p.step ? std::round(envSt) : envSt); planVoice(); }
    }
    v = &vo[0];
    const bool toneActive = (toneSm.tgt > 0.0f) || toneSm.active();
    const bool act0 = vo[0].act, act1 = vo[1].act;
    if (act0) swapEngine(0);
    if (act1) swapEngine(1);
    const bool new0 = act0 && !vo[0].classic, new1 = act1 && !vo[1].classic, anyNew = new0 || new1;

    for (int i = 0; i < n; ++i) {
      int64_t now = written++; float dry = buf[i];
      writeSample(now, dry);
      bool onset = detectOnset(dry);
      bool took = false;
      float w0 = 0.0f, w1 = 0.0f;
      if (anyNew) {
        const bool picked = onset && now - hs.lastPick > refrac;
        if (picked) { hs.lastPick = now; took = true; }
        hs.budget = std::min(hs.budget + kNewWork, kNewWork);
        const bool second = now & 1;  // the voices take turns at having first go at the search work
        if (second && new1) w1 = tickHead(head[1], now, picked);
        if (new0) w0 = tickHead(head[0], now, picked);
        if (!second && new1) w1 = tickHead(head[1], now, picked);
      }
      if (act0 && !new0) { v = &vo[0]; w0 = tickVoice(now, onset, took); }
      if (act1 && !new1) { v = &vo[1]; w1 = tickVoice(now, onset, took); }
      v = &vo[0];
      if (took) {
        minH.fill(float(eHf)); maxH.fill(float(eHf));
        minAcc = maxAcc = cachedMin = cachedMax = eHf;
        cachedDirty = false;
      }
      float pf = wetSm.next(), mx = mixSm.next();
      float dryRef = ring.at(now - dMin);
      float o0 = dryRef, o1 = dryRef;
      if (act0) { float s = vo[0].vs.next(); o0 = (s >= 1.0f) ? w0 : dryRef + s * (w0 - dryRef); }
      if (act1) { float s = vo[1].vs.next(); o1 = (s >= 1.0f) ? w1 : dryRef + s * (w1 - dryRef); }
      if (bufR) {
        float wl = (1.0f - mx) * o0, wr = mx * o1;
        if (toneActive) {
          float tm = toneSm.next();
          dryRing.write(now, dryHP.run(dry));
          float hi = dryRing.at(now - dMin);
          wl += tm * ((wetLP.run(wl) + (1.0f - mx) * hi) - wl);
          wr += tm * ((wetLP2.run(wr) + mx * hi) - wr);
        }
        float dr = (1.0f - pf) * panSm.next() * dry;
        buf[i] = (1.0f - pf) * dry - dr + pf * wl;
        bufR[i] = dr + pf * wr;
        continue;
      }
      float wet = (mx <= 0.0f) ? o0 : (mx >= 1.0f) ? o1 : o0 + mx * (o1 - o0);
      if (toneActive) {
        float tm = toneSm.next();
        dryRing.write(now, dryHP.run(dry));
        wet += tm * ((wetLP.run(wet) + dryRing.at(now - dMin)) - wet);
      }
      buf[i] = (1.0f - pf) * dry + pf * wet;
    }
    for (Voice& V : vo)
      if (V.act && enabled && !V.vs.active() && V.vs.cur <= 0.0f) V.act = false;
    if (!enabled && !wetSm.active()) {
      running = false;
      for (Voice& V : vo) { V.act = false; V.vs.setNow(0); }
    }
  }

  // Remote idle (engine skipped): pass the input, split between left and right by Mix like a stopped engine.
  void splitDry(float* bufL, float* bufR, int n) {
    panSm.set(mixTarget());
    for (int i = 0; i < n; ++i) { float r = panSm.next() * bufL[i]; bufR[i] = r; bufL[i] -= r; }
  }

  bool needSubBlock() const {
    if (!p.glideMode) return false;
    return gF != glideTarget();
  }

  void process(float* buf, int n) { process(buf, nullptr, n); }
  void process(float* buf, float* bufR, int n) {
    if (sr <= 0 || !buf || n <= 0) return;
    if (!needSubBlock()) {
      subBlock(buf, bufR, n);
      return;
    }
    for (int off = 0; off < n; off += kSubBlock)
      subBlock(buf + off, bufR ? bufR + off : nullptr, std::min(kSubBlock, n - off));
  }
};

// MIDI out: every control is sent as a CC on channel 1 whenever its value changes, from any source
// (web UI, Dwarf knobs and footswitches, snapshots, MIDI learn). Values are scaled over the port's
// full range like MOD's MIDI learn does; fine-grained controls also send a 14-bit LSB on CC+32.
// MIDI in only listens for the resync request (CC 26), which makes the plugin send every value.
struct CcMap { int port; int cc; float lo, hi; bool fine, instant; };
constexpr int kNumCc = 13, kResyncCc = 26;
constexpr CcMap kCc[kNumCc] = {
  {2, 14, -24.0f, 24.0f, true, false},      // Pitch 1
  {3, 15, 0.0f, 100.0f, false, false},      // Mix
  {4, 16, -24.0f, 24.0f, true, false},      // Pitch 2
  {5, 17, 0.0f, 1000.0f, true, false},      // Rise
  {6, 18, -100.0f, 100.0f, false, false},   // Curve
  {7, 19, 0.0f, 1000.0f, true, false},      // Fall
  {8, 20, 0.0f, 1.0f, false, true},         // STEP
  {9, 21, 0.0f, 1.0f, false, true},         // GLIDE mode
  {10, 22, 1000.0f, 20000.0f, true, false}, // Tone
  {11, 23, 12.0f, 48.0f, false, true},      // Buffer (ms)
  {12, 24, 0.0f, 1.0f, false, true},        // Glide Up (momentary)
  {13, 25, 0.0f, 1.0f, false, true},        // Glide Down (momentary)
  {20, 27, 0.0f, 1.0f, false, true},        // Classic
};
constexpr double kCcMinGapSec = 0.010;  // at most one message per control every 10 ms while turning

struct Inst {
  PitchShift sh; PitchShift::Params p;
  const float* in = nullptr; float* out = nullptr; float* outR = nullptr;  // outR: right (Pitch 2), optional
  const float *pitch = nullptr, *mix = nullptr, *pitch2 = nullptr, *rise = nullptr, *curve = nullptr, *fall = nullptr;
  const float *step = nullptr, *glideMode = nullptr, *tone = nullptr, *buf = nullptr, *up = nullptr, *down = nullptr;
  const float* ctl[21] = {};  // the controls of the table by port, for MIDI out
  const float *remote = nullptr, *classic = nullptr;
  float *rateOut = nullptr, *matchOut = nullptr;  // readouts: splices per second, average match (%)
  int64_t statClock = 0, statLast = 0; double statNccLast = 0.0;
  const r3k_lv2::AtomSequence* midiIn = nullptr;
  r3k_lv2::AtomSequence* midiOut = nullptr;
  uint32_t uMidi = 0, uSeq = 0;
  int lastSent[kNumCc]; int64_t lastSentAt[kNumCc] = {};
  int64_t clock = 0, minGap = 480; bool dump = true, remoteIdle = false;
};

int ccValue(const CcMap& m, float v) {
  const int full = m.fine ? 16383 : 127;
  float x = clampV((v - m.lo) / (m.hi - m.lo), 0.0f, 1.0f);
  if (m.port == 8 || m.port == 9 || m.port == 12 || m.port == 13 || m.port == 20) x = v >= 0.5f ? 1.0f : 0.0f;
  return int(std::lround(x * float(full)));
}

// Writes one 3-byte MIDI event at frame 0; false when the host's buffer is full.
bool putMidi(Inst* s, uint32_t cap, uint8_t b0, uint8_t b1, uint8_t b2) {
  r3k_lv2::AtomSequence* seq = s->midiOut;
  const uint32_t evSize = uint32_t(sizeof(r3k_lv2::AtomEvent)) + 3u;
  const uint32_t used = uint32_t(sizeof(r3k_lv2::Atom)) + seq->atom.size;
  if (used + r3k_lv2::pad8(evSize) > cap) return false;
  auto* ev = reinterpret_cast<r3k_lv2::AtomEvent*>(reinterpret_cast<uint8_t*>(seq) + used);
  ev->frames = 0; ev->body.size = 3; ev->body.type = s->uMidi;
  uint8_t* d = reinterpret_cast<uint8_t*>(ev + 1); d[0] = b0; d[1] = b1; d[2] = b2;
  seq->atom.size += r3k_lv2::pad8(evSize);
  return true;
}

void runMidi(Inst* s) {
  // Resync request on MIDI in: any CC 26 on channel 1.
  if (s->midiIn && s->uMidi) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&s->midiIn->body);
    const uint8_t* end = p + s->midiIn->atom.size;
    p += sizeof(r3k_lv2::AtomSequenceBody);
    while (p + sizeof(r3k_lv2::AtomEvent) <= end) {
      const auto* ev = reinterpret_cast<const r3k_lv2::AtomEvent*>(p);
      const uint8_t* d = reinterpret_cast<const uint8_t*>(ev + 1);
      if (ev->body.type == s->uMidi && ev->body.size >= 3 && d[0] == 0xB0 && d[1] == kResyncCc) s->dump = true;
      p += sizeof(r3k_lv2::AtomEvent) + r3k_lv2::pad8(ev->body.size);
    }
  }
  if (!s->midiOut) return;
  const uint32_t cap = s->midiOut->atom.size;  // the host puts the buffer capacity here
  s->midiOut->atom.type = s->uSeq; s->midiOut->atom.size = sizeof(r3k_lv2::AtomSequenceBody);
  s->midiOut->body.unit = 0; s->midiOut->body.pad = 0;
  if (!s->uMidi || cap < sizeof(r3k_lv2::AtomSequence)) return;
  const bool dump = s->dump; s->dump = false;
  for (int i = 0; i < kNumCc; ++i) {
    const CcMap& m = kCc[i];
    const float* src = s->ctl[m.port];
    if (!src) continue;
    const int v = ccValue(m, *src);
    if (!dump && v == s->lastSent[i]) continue;
    if (!dump && !m.instant && s->clock - s->lastSentAt[i] < s->minGap) continue;  // sent on a later block
    bool ok = m.fine ? putMidi(s, cap, 0xB0, uint8_t(m.cc), uint8_t(v >> 7)) && putMidi(s, cap, 0xB0, uint8_t(m.cc + 32), uint8_t(v & 127))
                     : putMidi(s, cap, 0xB0, uint8_t(m.cc), uint8_t(v));
    if (!ok) { s->dump = s->dump || dump; break; }  // buffer full: try again next block
    s->lastSent[i] = v; s->lastSentAt[i] = s->clock;
  }
}

LV2_Handle instantiate(const LV2_Descriptor*, double sr, const char*, const LV2_Feature* const* features) {
  auto* s = new Inst(); s->sh.prepare(sr);
  for (int i = 0; i < kNumCc; ++i) s->lastSent[i] = -1;
  s->minGap = std::max<int64_t>(1, int64_t(sr * kCcMinGapSec));
  for (int i = 0; features && features[i]; ++i) {
    if (std::strcmp(features[i]->URI, r3k_lv2::kUridMapUri) == 0 && features[i]->data) {
      auto* m = static_cast<const r3k_lv2::UridMap*>(features[i]->data);
      s->uMidi = m->map(m->handle, r3k_lv2::kMidiEventUri);
      s->uSeq = m->map(m->handle, r3k_lv2::kSequenceUri);
    }
  }
  return s;
}
void connectPort(LV2_Handle h, uint32_t port, void* d) {
  auto* s = static_cast<Inst*>(h);
  switch (port) {
    case 0: s->in = static_cast<const float*>(d); break;
    case 1: s->out = static_cast<float*>(d); break;
    case 2: s->pitch = static_cast<const float*>(d); break;
    case 3: s->mix = static_cast<const float*>(d); break;
    case 4: s->pitch2 = static_cast<const float*>(d); break;
    case 5: s->rise = static_cast<const float*>(d); break;
    case 6: s->curve = static_cast<const float*>(d); break;
    case 7: s->fall = static_cast<const float*>(d); break;
    case 8: s->step = static_cast<const float*>(d); break;
    case 9: s->glideMode = static_cast<const float*>(d); break;
    case 10: s->tone = static_cast<const float*>(d); break;
    case 11: s->buf = static_cast<const float*>(d); break;
    case 12: s->up = static_cast<const float*>(d); break;
    case 13: s->down = static_cast<const float*>(d); break;
    case 14: s->remote = static_cast<const float*>(d); break;
    case 15: s->midiIn = static_cast<const r3k_lv2::AtomSequence*>(d); break;
    case 16: s->midiOut = static_cast<r3k_lv2::AtomSequence*>(d); break;
    case 17: s->outR = static_cast<float*>(d); break;
    case 18: s->rateOut = static_cast<float*>(d); break;
    case 19: s->matchOut = static_cast<float*>(d); break;
    case 20: s->classic = static_cast<const float*>(d); break;
    default: break;
  }
  if ((port >= 2 && port <= 13) || port == 20) s->ctl[port] = static_cast<const float*>(d);
}
void activate(LV2_Handle h) {
  auto* s = static_cast<Inst*>(h);
  s->sh.hardReset(); s->dump = true; s->remoteIdle = false;
}
void run(LV2_Handle h, uint32_t n) {
  auto* s = static_cast<Inst*>(h);
  if (!s->in || !s->out || n == 0) return;
  if (s->pitch)     s->p.st = std::floor(*s->pitch * 10.0f + 0.5f) * 0.1f;
  if (s->pitch2)    s->p.st2 = std::floor(*s->pitch2 * 10.0f + 0.5f) * 0.1f;
  if (s->step)      s->p.step = (*s->step >= 0.5f);
  if (s->rise)      s->p.rise = *s->rise;
  if (s->fall)      s->p.fall = *s->fall;
  if (s->curve)     s->p.curve = clampV(std::floor(*s->curve * 0.2f + 0.5f) * 0.05f, -1.0f, 1.0f);
  if (s->buf)       s->p.win = int(std::lround(*s->buf));
  if (s->tone)      s->p.tone = (*s->tone >= kToneOffHz) ? 0.0f : std::floor(*s->tone * 0.01f + 0.5f) * 100.0f;
  if (s->mix)       s->p.mix = std::floor(*s->mix + 0.5f) * 0.01f;
  if (s->glideMode) s->p.glideMode = (*s->glideMode >= 0.5f);
  bool u = s->up && (*s->up >= 0.5f), d = s->down && (*s->down >= 0.5f);
  s->p.glide = (u && !d) ? Glide::Up : (d && !u) ? Glide::Down : Glide::None;
  s->p.remote = s->remote && (*s->remote >= 0.5f);
  s->p.classic = s->classic && (*s->classic >= 0.5f);
  runMidi(s);
  s->clock += n;
  s->sh.setParams(s->p);
  if (s->out != s->in) std::memcpy(s->out, s->in, size_t(n) * sizeof(float));
  // Remote: once the shifter has faded out, skip all processing and pass the input through.
  if (s->p.remote && !s->sh.isRunning()) {
    s->remoteIdle = true;
    if (s->outR) s->sh.splitDry(s->out, s->outR, int(n));
    return;
  }
  if (s->remoteIdle) { s->sh.hardReset(); s->remoteIdle = false; }  // old history is stale
  s->sh.process(s->out, s->outR, int(n));
  // Readouts, refreshed every ~0.5 s: splices per second (both voices) and their average match (NCC, %).
  s->statClock += n;
  if (s->statClock >= int64_t(s->sh.sr * 0.5)) {
    const int64_t k = s->sh.statSplices - s->statLast;
    if (s->rateOut) *s->rateOut = float(double(k) * s->sh.sr / double(s->statClock));
    if (s->matchOut) *s->matchOut = k > 0 ? float(100.0 * (s->sh.statNcc - s->statNccLast) / double(k)) : 0.0f;
    s->statLast = s->sh.statSplices; s->statNccLast = s->sh.statNcc; s->statClock = 0;
  }
}
void deactivate(LV2_Handle) {}
void cleanup(LV2_Handle h) { delete static_cast<Inst*>(h); }
const void* extData(const char*) { return nullptr; }
const LV2_Descriptor kDesc = { kUri, instantiate, connectPort, activate, run, deactivate, cleanup, extData };
}  // namespace

extern "C" {
LV2_SYMBOL_EXPORT const LV2_Descriptor* lv2_descriptor(uint32_t i) { return i == 0 ? &kDesc : nullptr; }
}
endef

define RICOCHET3K_MANIFEST_TTL
@prefix lv2: <http://lv2plug.in/ns/lv2core#> .
@prefix pset: <http://lv2plug.in/ns/ext/presets#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .
<urn:guky667:ricochet3k>
  a lv2:Plugin , lv2:PitchPlugin ;
  lv2:binary <ricochet3k.so> ;
  rdfs:seeAlso <ricochet3k.ttl> , <modgui.ttl> .

<urn:guky667:ricochet3k#preset_doom>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-8 Doom" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_monu>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-4 Monu" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_peri>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-1 Peri" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_tess>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "+1 Tess" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_bitter>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "~12 Bitter" ;
  rdfs:seeAlso <presets.ttl> .
<urn:guky667:ricochet3k#preset_strand>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "/24 Strand" ;
  rdfs:seeAlso <presets.ttl> .
endef

define RICOCHET3K_PRESETS_TTL
@prefix lv2: <http://lv2plug.in/ns/lv2core#> .
@prefix pset: <http://lv2plug.in/ns/ext/presets#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .

<urn:guky667:ricochet3k#preset_doom>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-8 Doom" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -8.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 23.0 ] .

<urn:guky667:ricochet3k#preset_monu>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-4 Monu" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -4.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 23.0 ] .

<urn:guky667:ricochet3k#preset_peri>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-1 Peri" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -1.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 23.0 ] .

<urn:guky667:ricochet3k#preset_tess>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "+1 Tess" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 1.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 23.0 ] .

<urn:guky667:ricochet3k#preset_bitter>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "~12 Bitter" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -6.0 ] , [ lv2:symbol "mix" ; pset:value 50.0 ] , [ lv2:symbol "pitch2" ; pset:value 6.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 23.0 ] .

<urn:guky667:ricochet3k#preset_strand>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "/24 Strand" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 0.0 ] , [ lv2:symbol "mix" ; pset:value 50.0 ] , [ lv2:symbol "pitch2" ; pset:value 24.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value -25.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 0.0 ] , [ lv2:symbol "glide" ; pset:value 1.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 23.0 ] .
endef

define RICOCHET3K_PLUGIN_TTL
@prefix atom: <http://lv2plug.in/ns/ext/atom#> .
@prefix doap: <http://usefulinc.com/ns/doap#> .
@prefix foaf: <http://xmlns.com/foaf/0.1/> .
@prefix lv2: <http://lv2plug.in/ns/lv2core#> .
@prefix midi: <http://lv2plug.in/ns/ext/midi#> .
@prefix mod: <http://moddevices.com/ns/mod#> .
@prefix pg: <http://lv2plug.in/ns/ext/port-groups#> .
@prefix pprops: <http://lv2plug.in/ns/ext/port-props#> .
@prefix rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .
@prefix units: <http://lv2plug.in/ns/extensions/units#> .
@prefix urid: <http://lv2plug.in/ns/ext/urid#> .

<urn:guky667:ricochet3k>
  a lv2:Plugin , lv2:PitchPlugin ;
  doap:name "RicocheT3K" ;
  mod:brand "guky667" ;
  mod:label "RicocheT3K" ;
  doap:license <http://opensource.org/licenses/MIT> ;
  doap:maintainer [ foaf:name "guky667, Gemini & Claude" ; foaf:homepage <https://mod.audio> ] ;
  rdfs:comment "Low-latency mono TD-PSOLA pitch shifter with two blendable pitches, quantized STEP and momentary Glide modes. Sends every control as MIDI CC, and has a Remote mode that turns it into a controller for another RicocheT3K." ;
  lv2:minorVersion 4 ; lv2:microVersion 7 ;
  lv2:optionalFeature lv2:hardRTCapable , urid:map ;
  lv2:port [
    a lv2:InputPort , lv2:AudioPort ; lv2:index 0 ; lv2:symbol "in" ; lv2:name "Audio In"
  ] , [
    a lv2:OutputPort , lv2:AudioPort ; lv2:index 1 ; lv2:symbol "out" ; lv2:name "Out L (Pitch 1)"
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 2 ; lv2:symbol "pitch" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Pitch 1" ;
    lv2:default 0.0 ; lv2:minimum -24.0 ; lv2:maximum 24.0 ;
    pprops:rangeSteps 481 ;
    units:unit [ a units:Unit ; rdfs:label "semitones" ; units:symbol "st" ; units:render "%.1f st" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 3 ; lv2:symbol "mix" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Mix" ;
    rdfs:comment "Blend from Pitch 1 (0%) to Pitch 2 (100%). In Glide mode: how much of the bent voice replaces Pitch 1 (0% mutes the glide, 50% harmony bend, 100% full glide)." ;
    lv2:portProperty lv2:integer ; lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 100 ; units:unit units:pc
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 4 ; lv2:symbol "pitch2" ; pg:group <urn:guky667:ricochet3k#g_shift> ; lv2:name "Pitch 2" ;
    rdfs:comment "Second pitch. In Glide mode, Up/Down glide from Pitch 1 by this many semitones (sign ignored)." ;
    lv2:default 0.0 ; lv2:minimum -24.0 ; lv2:maximum 24.0 ;
    pprops:rangeSteps 481 ;
    units:unit [ a units:Unit ; rdfs:label "semitones" ; units:symbol "st" ; units:render "%.1f st" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 5 ; lv2:symbol "rise" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Rise" ;
    lv2:default 150.0 ; lv2:minimum 0.0 ; lv2:maximum 1000.0 ; units:unit units:ms
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 6 ; lv2:symbol "curve" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Curve" ;
    lv2:default 0.0 ; lv2:minimum -100.0 ; lv2:maximum 100.0 ;
    pprops:rangeSteps 41 ; units:unit units:pc
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 7 ; lv2:symbol "fall" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Fall" ;
    lv2:default 150.0 ; lv2:minimum 0.0 ; lv2:maximum 1000.0 ; units:unit units:ms
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 8 ; lv2:symbol "step" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "STEP" ;
    lv2:portProperty lv2:integer , lv2:toggled ; lv2:default 1 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 9 ; lv2:symbol "glide" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "Glide" ;
    lv2:portProperty lv2:integer , lv2:toggled ; lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 10 ; lv2:symbol "tone" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "Tone" ;
    lv2:default 4000.0 ; lv2:minimum 1000.0 ; lv2:maximum 20000.0 ;
    pprops:rangeSteps 191 ;
    units:unit [ a units:Unit ; rdfs:label "hertz" ; units:symbol "Hz" ; units:render "%.0f Hz" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 11 ; lv2:symbol "buffer" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "Buffer" ;
    lv2:portProperty lv2:integer ; lv2:default 23 ; lv2:minimum 12 ; lv2:maximum 48 ;
    units:unit [ a units:Unit ; rdfs:label "milliseconds" ; units:symbol "ms" ; units:render "%d ms" ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 12 ; lv2:symbol "glide_up" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Glide Up" ;
    lv2:portProperty lv2:integer , lv2:toggled , mod:preferMomentaryOnByDefault ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 13 ; lv2:symbol "glide_down" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Glide Down" ;
    lv2:portProperty lv2:integer , lv2:toggled , mod:preferMomentaryOnByDefault ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 14 ; lv2:symbol "remote" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "Remote" ;
    rdfs:comment "Remote mode: no pitch shifting, the audio passes straight through and the plugin only sends its controls as MIDI CC (to drive another RicocheT3K)." ;
    lv2:portProperty lv2:integer , lv2:toggled ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , atom:AtomPort ; lv2:index 15 ; lv2:symbol "midi_in" ; lv2:name "MIDI In" ;
    rdfs:comment "Listens for the resync request (CC 26 on channel 1), which makes the plugin send every control again." ;
    atom:bufferType atom:Sequence ; atom:supports midi:MidiEvent
  ] , [
    a lv2:OutputPort , atom:AtomPort ; lv2:index 16 ; lv2:symbol "midi_out" ; lv2:name "MIDI Out" ;
    rdfs:comment "Every control as MIDI CC on channel 1, sent whenever a value changes." ;
    atom:bufferType atom:Sequence ; atom:supports midi:MidiEvent
  ] , [
    a lv2:OutputPort , lv2:AudioPort ; lv2:index 17 ; lv2:symbol "out_r" ; lv2:name "Out R (Pitch 2)"
  ] , [
    a lv2:OutputPort , lv2:ControlPort ; lv2:index 18 ; lv2:symbol "splice_rate" ; lv2:name "Splices per second" ;
    rdfs:comment "How often the shifter splices (both voices), averaged over about 0.5 s." ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 500
  ] , [
    a lv2:OutputPort , lv2:ControlPort ; lv2:index 19 ; lv2:symbol "match" ; lv2:name "Splice match" ;
    rdfs:comment "How well the two sides of each splice line up, on average (100% = identical waveforms)." ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 100 ; units:unit units:pc
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 20 ; lv2:symbol "classic" ; pg:group <urn:guky667:ricochet3k#g_settings> ; lv2:name "Classic Engine" ;
    rdfs:comment "Off: the new engine. On: the engine of versions up to 4.6, which uses Buffer." ;
    lv2:portProperty lv2:integer , lv2:toggled ; lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] .

<urn:guky667:ricochet3k#g_shift> a pg:InputGroup ; lv2:index 0 ; lv2:symbol "g_shift" ; lv2:name "Shift" .
<urn:guky667:ricochet3k#g_glide> a pg:InputGroup ; lv2:index 1 ; lv2:symbol "g_glide" ; lv2:name "Glide" .
<urn:guky667:ricochet3k#g_settings> a pg:InputGroup ; lv2:index 2 ; lv2:symbol "g_settings" ; lv2:name "Settings" .
endef

define RICOCHET3K_MODGUI_TTL
@prefix lv2:    <http://lv2plug.in/ns/lv2core#> .
@prefix modgui: <http://moddevices.com/ns/modgui#> .
<urn:guky667:ricochet3k>
  modgui:gui [
    modgui:resourcesDirectory <modgui> ;
    modgui:iconTemplate <modgui/icon-ricochet3k.html> ;
    modgui:stylesheet <modgui/stylesheet-ricochet3k.css> ;
    modgui:javascript <modgui/script-ricochet3k.js> ;
    modgui:screenshot <modgui/screenshot-ricochet3k.png> ;
    modgui:thumbnail <modgui/thumbnail-ricochet3k.png> ;
    modgui:documentation <modgui/manual.pdf> ;
    modgui:brand "guky667" ; modgui:label "RicocheT3K" ;
    modgui:monitoredOutputs [ lv2:symbol "splice_rate" ] , [ lv2:symbol "match" ] ;
    modgui:port [ lv2:index 0 ; lv2:symbol "pitch" ; lv2:name "Pitch 1" ] ,
                [ lv2:index 1 ; lv2:symbol "mix" ; lv2:name "Mix" ] ,
                [ lv2:index 2 ; lv2:symbol "pitch2" ; lv2:name "Pitch 2" ] ,
                [ lv2:index 3 ; lv2:symbol "rise" ; lv2:name "Rise" ] ,
                [ lv2:index 4 ; lv2:symbol "curve" ; lv2:name "Curve" ] ,
                [ lv2:index 5 ; lv2:symbol "fall" ; lv2:name "Fall" ] ,
                [ lv2:index 6 ; lv2:symbol "step" ; lv2:name "STEP" ] ,
                [ lv2:index 7 ; lv2:symbol "glide" ; lv2:name "Glide" ] ,
                [ lv2:index 8 ; lv2:symbol "tone" ; lv2:name "Tone" ] ,
                [ lv2:index 9 ; lv2:symbol "buffer" ; lv2:name "Buffer" ] ,
                [ lv2:index 10 ; lv2:symbol "glide_up" ; lv2:name "Glide Up" ] ,
                [ lv2:index 11 ; lv2:symbol "glide_down" ; lv2:name "Glide Down" ] ,
                [ lv2:index 12 ; lv2:symbol "classic" ; lv2:name "Classic Engine" ] ;
  ] .
endef

define RICOCHET3K_MODGUI_HTML
<div class="mod-pedal r3k{{{cns}}}">
  <svg class="r3k-svg" viewBox="0 0 320 575" width="320" height="575" aria-hidden="true">
    <rect x="8" y="8" width="304" height="559" rx="6" fill="none" stroke="#7d6bff" stroke-opacity=".45"/>
  </svg>
  <div mod-role="drag-handle" class="mod-drag-handle"></div>
  <div class="r3k-ui">
    <div class="r3k-hd"><b>RicocheT3K</b><div class="r3k-rm r3k-cl" mod-role="input-control-port" mod-port-symbol="classic" mod-widget="switch" title="Off: the new engine. On: the classic engine (up to 4.6), which uses Buffer">CLASSIC</div><div class="r3k-rm" mod-role="input-control-port" mod-port-symbol="remote" mod-widget="switch" title="Remote: no shifting here, controls go out as MIDI">REMOTE</div><span>guky667</span></div>
    <div class="r3k-row r3k-r1"><div class="r3k-c r3k-p1"><span>PITCH 1</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch"></div><i r-pv="pitch"></i></div><div class="r3k-c r3k-mx"><span>MIX</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="mix"></div><i mod-role="input-control-value" mod-port-symbol="mix"></i></div><div class="r3k-c r3k-p2"><span>PITCH 2</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch2"></div><i r-pv="pitch2"></i></div></div>
    <div class="r3k-row r3k-r2"><div class="r3k-c"><span>RISE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="rise"></div><i mod-role="input-control-value" mod-port-symbol="rise"></i></div><div class="r3k-c"><span>CURVE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="curve"></div><i mod-role="input-control-value" mod-port-symbol="curve"></i></div><div class="r3k-c"><span>FALL</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="fall"></div><i mod-role="input-control-value" mod-port-symbol="fall"></i></div></div>
    <div class="r3k-row r3k-r3"><div class="r3k-c r3k-sw"><span class="t-on st">STEP</span><div class="r3k-rk" mod-role="input-control-port" mod-port-symbol="step" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-off st">FLOAT</span></div><div class="r3k-c r3k-sw"><span class="t-off gl">ACTIVE</span><div class="r3k-rk r3k-inv" mod-role="input-control-port" mod-port-symbol="glide" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-on gl">GLIDE</span></div><div class="r3k-c"><span>TONE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="tone"></div><i mod-role="input-control-value" mod-port-symbol="tone"></i></div><div class="r3k-c r3k-bf"><span>BUFFER</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="buffer"></div><i mod-role="input-control-value" mod-port-symbol="buffer"></i></div></div>
    <div class="r3k-scr" r-scope="1">
      <div class="r3k-sh"><span class="r3k-stat" title="Splices per second &middot; how well the splices match, on average (100% = identical waveforms)"><b r-out="splice_rate">0/s</b> &middot; <b r-out="match">&ndash;</b></span><i r-scope-txt="1"></i></div>
      <svg viewBox="0 0 276 66" width="276" height="66">
        <line x1="4" y1="6" x2="272" y2="6" stroke="#ffffff" stroke-opacity=".08"/>
        <line x1="4" y1="60" x2="272" y2="60" stroke="#ffffff" stroke-opacity=".14"/>
        <line r-rel="1" x1="0" y1="4" x2="0" y2="62" stroke="#c8ced8" stroke-opacity=".35" stroke-dasharray="2 3"/>
        <polyline r-lin="1" points="" fill="none" stroke="#7b8390" stroke-width="1" stroke-dasharray="3 3"/>
        <polyline r-rise="1" points="" fill="none" stroke="#97ff38" stroke-width="2" stroke-linejoin="round"/>
        <polyline r-fall="1" points="" fill="none" stroke="#7d6bff" stroke-width="2" stroke-linejoin="round"/>
      </svg>
    </div>
    <div class="r3k-row r3k-r4"><div class="r3k-c r3k-f"><div class="r3k-led l-up" r-led="glide_up"></div><div class="r3k-fs" r-mom="glide_up"></div><span>&#9650; UP</span></div><div class="r3k-c r3k-f"><div class="r3k-led l-dn" r-led="glide_down"></div><div class="r3k-fs" r-mom="glide_down"></div><span>&#9660; DOWN</span></div></div>
  </div>
  <div class="mod-pedal-input">{{#effect.ports.audio.input}}<div class="mod-input mod-input-disconnected" title="{{name}}" mod-role="input-audio-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-input-image"></div></div>{{/effect.ports.audio.input}}{{#effect.ports.midi.input}}<div class="mod-input mod-input-disconnected" title="{{name}}" mod-role="input-midi-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-input-image"></div></div>{{/effect.ports.midi.input}}</div>
  <div class="mod-pedal-output">{{#effect.ports.audio.output}}<div class="mod-output mod-output-disconnected" title="{{name}}" mod-role="output-audio-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-output-image"></div></div>{{/effect.ports.audio.output}}{{#effect.ports.midi.output}}<div class="mod-output mod-output-disconnected" title="{{name}}" mod-role="output-midi-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-output-image"></div></div>{{/effect.ports.midi.output}}</div>
</div>
endef

define RICOCHET3K_MODGUI_CSS
.mod-pedal-settings:has([mod-port-symbol="pitch2"]):has([mod-port-symbol="glide_up"]):has([mod-port-symbol="curve"]):has([mod-port-symbol="buffer"]){--group-0-color:#ff6666;--group-1-color:#ffff66;--group-2-color:#b4b9c1}
.mod-pedal.r3k{{{cns}}}{position:relative;width:320px;height:575px;border-radius:10px;background:radial-gradient(circle at 50% 40%,#26282e,#141519);box-shadow:0 8px 22px rgba(0,0,0,.65);user-select:none;-webkit-user-select:none}
.mod-pedal.r3k{{{cns}}} *{box-sizing:border-box}
.mod-pedal.r3k{{{cns}}} .r3k-svg{position:absolute;top:0;left:0;pointer-events:none;z-index:0}
.mod-pedal.r3k{{{cns}}} .mod-drag-handle{position:absolute;top:0;left:0;right:0;bottom:0;z-index:1}
.mod-pedal.r3k{{{cns}}} .mod-pedal-input,.mod-pedal.r3k{{{cns}}} .mod-pedal-output{top:245px}
.mod-pedal.r3k{{{cns}}} .r3k-ui{position:relative;width:320px;height:575px;padding:12px 12px 14px;z-index:2;pointer-events:none;display:flex;flex-direction:column}
.mod-pedal.r3k{{{cns}}} .r3k-hd{display:flex;justify-content:space-between;align-items:baseline;padding:0 4px;margin-bottom:10px}
.mod-pedal.r3k{{{cns}}} .r3k-hd b{font-size:15px;letter-spacing:2px;color:#7d6bff;text-shadow:0 0 8px rgba(125,107,255,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-hd span{font-size:9px;letter-spacing:1.4px;color:rgba(200,206,216,.65);text-transform:uppercase}
.mod-pedal.r3k{{{cns}}} .r3k-hd .r3k-rm{align-self:center;font-size:8px;font-weight:700;letter-spacing:1.2px;line-height:10px;padding:2px 7px;border-radius:9px;border:1px solid rgba(160,170,184,.3);color:rgba(160,170,184,.4);cursor:pointer;pointer-events:auto;transition:color .1s,border-color .1s,box-shadow .1s}
.mod-pedal.r3k{{{cns}}} .r3k-hd .r3k-rm{white-space:nowrap;letter-spacing:.9px;padding:2px 5px}
.mod-pedal.r3k{{{cns}}} .r3k-hd .r3k-rm.on{color:#97ff38;border-color:#97ff38;text-shadow:0 0 6px rgba(151,255,56,.6);box-shadow:0 0 8px rgba(151,255,56,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-row{display:flex;justify-content:space-around;align-items:flex-start}
.mod-pedal.r3k{{{cns}}} .r3k-r1{margin:2px 10px 0;padding:0 0 10px;justify-content:space-evenly;border-bottom:1px solid rgba(125,107,255,.28)}
.mod-pedal.r3k{{{cns}}} .r3k-r2{margin:12px 10px 0;padding:0 0 10px;justify-content:space-evenly;border-bottom:1px solid rgba(125,107,255,.28)}
.mod-pedal.r3k{{{cns}}} .r3k-r3{margin:10px 2px 0;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-r4{margin:12px 50px 0;justify-content:space-between}
.mod-pedal.r3k{{{cns}}} .r3k-r1>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-r4>.r3k-f{transition:opacity .15s;will-change:opacity;backface-visibility:hidden}
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r4>.r3k-f{opacity:.35}
.mod-pedal.r3k{{{cns}}} .r3k-bf{transition:opacity .15s}
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-new .r3k-bf{opacity:.35}
.mod-pedal.r3k{{{cns}}} .r3k-c{width:72px;display:flex;flex-direction:column;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-c span{font-size:9px;font-weight:700;letter-spacing:1px;color:#ff6666;margin-bottom:2px;white-space:nowrap;transition:color .15s}
.mod-pedal.r3k{{{cns}}} .r3k-c i{font-style:normal;font-size:9px;line-height:13px;color:rgba(212,216,224,.75);min-height:13px;white-space:nowrap}
.mod-pedal.r3k{{{cns}}} .r3k-k{width:60px;height:60px;background:url(/resources/ricochet3k-knob.svg{{{ns}}}) no-repeat;background-size:auto 60px;cursor:pointer;pointer-events:auto}
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-on .r3k-r1>.r3k-p2 span,.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-on .r3k-r1>.r3k-mx span{color:#ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-r2 .r3k-c span{color:#ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c span{color:#a9afb9}
.mod-pedal.r3k{{{cns}}} .r3k-sw span{margin:0;line-height:12px;transition:color .1s}
.mod-pedal.r3k{{{cns}}} .r3k-rk{position:relative;width:30px;height:48px;margin:3px 0;border-radius:4px;background:#0c0d10;box-shadow:inset 0 0 0 2px #3a3d44,0 1px 2px rgba(0,0,0,.7);cursor:pointer;pointer-events:auto;overflow:hidden}
.mod-pedal.r3k{{{cns}}} .r3k-rk-top,.mod-pedal.r3k{{{cns}}} .r3k-rk-bot{position:absolute;left:4px;width:22px;height:20px;pointer-events:none;transition:background .1s,box-shadow .1s}
.mod-pedal.r3k{{{cns}}} .r3k-rk-top{top:4px;border-radius:2px 2px 0 0}
.mod-pedal.r3k{{{cns}}} .r3k-rk-bot{bottom:4px;border-radius:0 0 2px 2px}
.mod-pedal.r3k{{{cns}}} .r3k-rk.on .r3k-rk-bot,.mod-pedal.r3k{{{cns}}} .r3k-rk:not(.on) .r3k-rk-top{background:linear-gradient(#1b1d22,#2a2d33);box-shadow:inset 0 2px 3px rgba(0,0,0,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-rk:not(.on) .r3k-rk-bot{background:linear-gradient(#6d727c,#3d4048);box-shadow:inset 0 -2px 0 rgba(0,0,0,.45),inset 0 1px 0 rgba(255,255,255,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-rk.on .r3k-rk-top{background:linear-gradient(#3d4048,#6d727c);box-shadow:inset 0 2px 0 rgba(0,0,0,.45),inset 0 -1px 0 rgba(255,255,255,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw span{color:rgba(160,170,184,.32);text-shadow:none}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-on .t-on.st,.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-off .t-off.st{color:#ffffff;text-shadow:0 0 6px rgba(255,255,255,.55)}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-off .t-off.gl{color:#ff6666;text-shadow:0 0 6px rgba(255,102,102,.65)}
.mod-pedal.r3k{{{cns}}} .r3k-rk.r3k-inv.on .r3k-rk-top,.mod-pedal.r3k{{{cns}}} .r3k-rk.r3k-inv:not(.on) .r3k-rk-bot{background:linear-gradient(#1b1d22,#2a2d33);box-shadow:inset 0 2px 3px rgba(0,0,0,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-rk.r3k-inv.on .r3k-rk-bot{background:linear-gradient(#6d727c,#3d4048);box-shadow:inset 0 -2px 0 rgba(0,0,0,.45),inset 0 1px 0 rgba(255,255,255,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-rk.r3k-inv:not(.on) .r3k-rk-top{background:linear-gradient(#3d4048,#6d727c);box-shadow:inset 0 2px 0 rgba(0,0,0,.45),inset 0 -1px 0 rgba(255,255,255,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-on .t-on.gl{color:#ffff66;text-shadow:0 0 6px rgba(255,255,102,.6)}
.mod-pedal.r3k{{{cns}}} .r3k-scr{position:relative;margin:14px 4px 0;width:288px;height:88px;flex:none;padding:5px 6px 0;border-radius:6px;background:#0b0c0f;border:1px solid rgba(125,107,255,.45);box-shadow:inset 0 1px 6px rgba(0,0,0,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-sh{display:flex;justify-content:space-between;font-size:9px;font-weight:700;letter-spacing:1px;line-height:11px;color:rgba(160,170,184,.6);white-space:nowrap}
.mod-pedal.r3k{{{cns}}} .r3k-sh i{font-style:normal;color:rgba(212,216,224,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-scr svg{display:block;margin-top:3px}
.mod-pedal.r3k{{{cns}}} .r3k-scr.dim svg{opacity:.35}
.mod-pedal.r3k{{{cns}}} .r3k-f span{margin-top:3px;color:#ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-led{width:10px;height:10px;border-radius:50%;margin-bottom:4px;background:#26282e;border:1px solid rgba(200,204,212,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-led.on{background:#ffff66;border-color:#ffffb0;box-shadow:0 0 8px #ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-fs{width:56px;height:56px;background:url(/resources/ricochet3k-fs.png{{{ns}}}) 0 0 no-repeat;background-size:56px 112px;cursor:pointer;pointer-events:auto}
.mod-pedal.r3k{{{cns}}} .r3k-fs:active,.mod-pedal.r3k{{{cns}}} .r3k-fs.on{background-position:0 -56px}
.mod-pedal.r3k{{{cns}}} .r3k-stat b{font-weight:700;color:#97ff38;font-variant-numeric:tabular-nums}
endef

define RICOCHET3K_MODGUI_JS
function (event, funcs) {
  var root = event && event.icon ? (event.icon[0] || event.icon) : null;
  if (!root) return;
  var state = root.__r3k || (root.__r3k = {
    st: { step: 1, glide: 0, glide_up: 0, glide_down: 0, remote: 0, classic: 0 },
    lt: 0,
    held: null,
    bound: false,
    out: {},
    setPort: null
  });
  if (funcs && typeof funcs.set_port_value === 'function') {
    state.setPort = funcs.set_port_value;
  }
  var st = state.st;
  var cv = state.cv || (state.cv = { pitch: 0, pitch2: 0, mix: 0, step: 1, rise: 150, fall: 150, curve: 0, glide: 0 });

  // mod-ui's performance view shows its own copy of the face (.mod-pedal-performance) and
  // only wires the standard controls on it, so everything this script draws or listens to
  // is done on every copy of the face: q() / qa() look in all of them.
  function faces() {
    var list = [root], inst = root.getAttribute && root.getAttribute('mod-instance');
    if (inst) {
      var perf = document.querySelectorAll('.mod-pedal-performance[mod-instance="' + inst + '"]');
      for (var i = 0; i < perf.length; i++) if (perf[i] !== root) list.push(perf[i]);
    }
    return list;
  }
  function qa(sel) {
    var out = [], fs = faces();
    for (var i = 0; i < fs.length; i++) {
      var m = fs[i].querySelectorAll(sel);
      for (var j = 0; j < m.length; j++) out.push(m[j]);
    }
    return out;
  }
  function setClass(el, cls, on) {
    if (!el) return;
    if (el.length !== undefined && !el.classList) { for (var i = 0; i < el.length; i++) setClass(el[i], cls, on); return; }
    if (on) el.classList.add(cls);
    else el.classList.remove(cls);
  }

  function sync() {
    var togStep = qa('[mod-port-symbol="step"]');
    var togGlide = qa('[mod-port-symbol="glide"]');
    setClass(togStep, 'on', !!st.step);
    setClass(togStep, 'off', !st.step);
    setClass(togGlide, 'on', !!st.glide);
    setClass(togGlide, 'off', !st.glide);
    var togRemote = qa('[mod-port-symbol="remote"]');
    setClass(togRemote, 'on', !!st.remote);
    setClass(togRemote, 'off', !st.remote);
    var togClassic = qa('[mod-port-symbol="classic"]');
    setClass(togClassic, 'on', !!st.classic);
    setClass(togClassic, 'off', !st.classic);
    var ui = qa('.r3k-ui');
    setClass(ui, 'r3k-new', !st.classic);  // the new engine doesn't use Buffer: dim it
    setClass(ui, 'r3k-gl-off', !st.glide);
    setClass(ui, 'r3k-gl-on', !!st.glide);
    togStep.concat(togGlide).forEach(function (t) {
      if (!t || !t.parentNode) return;
      setClass(t.parentNode, 'is-on', t.classList.contains('on'));
      setClass(t.parentNode, 'is-off', !t.classList.contains('on'));
    });
    ['glide_up', 'glide_down'].forEach(function (s) {
      var a = !!st[s];
      setClass(qa('[r-mom="' + s + '"]'), 'on', a);
      setClass(qa('[r-led="' + s + '"]'), 'on', a && !!st.glide);
    });
  }

  // Readouts (monitored output ports): splices per second and their average match.
  function applyOut(sym, val) {
    var n = Number(val);
    if (isNaN(n)) return;
    state.out[sym] = n;
    var txt = sym === 'match' ? (n > 0 ? Math.round(n) + '%' : '\u2013') : Math.round(n) + '/s';
    qa('[r-out="' + sym + '"]').forEach(function (el) { el.textContent = txt; });
  }

  function applyPort(sym, val) {
    if (sym === 'splice_rate' || sym === 'match') { applyOut(sym, val); return; }
    if (!st.hasOwnProperty(sym)) return;
    var num = Number(val);
    if (!isNaN(num)) st[sym] = num >= 0.5 ? 1 : 0;
  }

  // Glide-curve window: same shape maths as the DSP (k = 1..4). Redrawn only when
  // a control it depends on changes, at most once per animation frame.
  function applyCv(sym, val) {
    if (!cv.hasOwnProperty(sym)) return false;
    var n = Number(val);
    if (isNaN(n)) return false;
    cv[sym] = n;
    return true;
  }
  function crvK(c) { return 1 + 3 * Math.min(1, Math.abs(c)); }
  function crvF(t, c) {
    if (c > 0) return 1 - Math.pow(1 - t, crvK(c));
    if (c < 0) return Math.pow(t, crvK(c));
    return t;
  }
  function attr(sel, name, v) {
    qa(sel).forEach(function (el) { el.setAttribute(name, v); });
  }
  function fmtSt(x) {
    var s = cv.step >= 0.5 ? String(Math.abs(x)) : Math.abs(x).toFixed(1);
    return (x < 0 ? '\u2212' : x > 0 ? '+' : '') + s;
  }
  function drawScope() {
    state.raf = 0;
    var box = qa('[r-scope]');
    if (!box.length) return;
    var c = Math.max(-1, Math.min(1, Math.round(cv.curve / 5) * 0.05));
    var step = cv.step >= 0.5, mag = Math.abs(Math.round(cv.pitch2 * 10) / 10);
    if (step) mag = Math.round(mag);
    var base = Math.round(cv.pitch * 10) / 10;
    if (step) base = (base < 0 ? -1 : 1) * Math.round(Math.abs(base));
    if (base === 0) base = 0;
    // Glide goes from Pitch 1 to +|Pitch 2| (Up) or -|Pitch 2| (Down), measured from the original pitch.
    var span = Math.max(Math.abs(mag - base), Math.abs(-mag - base));
    var rise = Math.max(0, cv.rise), fall = Math.max(0, cv.fall);
    var X0 = 4, W = 268, TOP = 6, BOT = 60, wh = W * 0.1, wr = 0, wf = 0;
    if (rise + fall > 0) { wr = (W - wh) * rise / (rise + fall); wf = (W - wh) * fall / (rise + fall); }
    else wh = W;
    function yOf(f) {
      if (step && span > 0) f = Math.round(f * span) / span;
      return (BOT - f * (BOT - TOP)).toFixed(1);
    }
    function seg(x, w, up) {
      var pts = [], N = 48, py = null;
      for (var i = 0; i <= N; i++) {
        var f = crvF(i / N, c), px = (x + w * i / N).toFixed(1), yy = yOf(up ? f : 1 - f);
        if (step && py !== null && yy !== py) pts.push(px + ',' + py);
        pts.push(px + ',' + yy);
        py = yy;
      }
      return pts;
    }
    var xr = X0 + wr, xf = xr + wh;
    var risePts = seg(X0, wr, true);
    risePts.push(xf.toFixed(1) + ',' + TOP);
    attr('[r-rise]', 'points', risePts.join(' '));
    attr('[r-fall]', 'points', seg(xf, wf, false).join(' '));
    attr('[r-lin]', 'points', c === 0 ? '' : X0 + ',' + BOT + ' ' + xr.toFixed(1) + ',' + TOP + ' ' + xf.toFixed(1) + ',' + TOP + ' ' + (X0 + W) + ',' + BOT);
    attr('[r-rel]', 'x1', xf.toFixed(1));
    attr('[r-rel]', 'x2', xf.toFixed(1));
    var pc = Math.round(c * 100), txt;
    if (!cv.glide) txt = 'GLIDE SWITCH OFF';
    else if (span <= 0) txt = 'SET PITCH 1 OR 2';
    else if (cv.mix <= 0) txt = 'MIX 0%: GLIDE MUTED';
    else txt = (pc > 0 ? '+' : pc < 0 ? '\u2212' : '') + Math.abs(pc) + '% \u00b7 ' + fmtSt(base) + ' \u2192 \u00b1' + (step ? mag : mag.toFixed(1)) + ' st';
    ['pitch', 'pitch2'].forEach(function (k) {
      var pr = Math.round(cv[k] * 10) / 10;
      if (step) pr = (pr < 0 ? -1 : 1) * Math.round(Math.abs(pr));
      if (pr === 0) pr = 0;
      qa('[r-pv="' + k + '"]').forEach(function (pv) { pv.textContent = fmtSt(pr) + ' st'; });
    });
    qa('[r-scope-txt]').forEach(function (t) { t.textContent = txt; });
    setClass(box, 'dim', !cv.glide || span <= 0 || cv.mix <= 0);
  }
  function queueScope() {
    if (state.raf) return;
    state.raf = window.requestAnimationFrame ? window.requestAnimationFrame(drawScope) : setTimeout(drawScope, 30);
  }

  function setMomentary(sym, val) {
    if (!sym || !st.hasOwnProperty(sym) || st[sym] === val) return;
    st[sym] = val;
    if (val) state.held = sym;
    else if (state.held === sym) state.held = null;
    sync();
    if (state.setPort) state.setPort(sym, val);
  }

  // Footswitch handlers, bound once per element, so a face copy that appears later
  // (the performance view builds its copy when first shown) gets them too.
  function bindMom(el) {
    if (el.__r3kMom) return;
    el.__r3kMom = true;
    var sym = el.getAttribute('r-mom');
    el.addEventListener('touchstart', function (e) {
      e.preventDefault();
      e.stopPropagation();
      state.lt = Date.now();
      setMomentary(sym, 1);
    }, false);
    el.addEventListener('mousedown', function (e) {
      var leftBtn = (typeof e.button === 'number') ? (e.button === 0) : (e.which === 1);
      if (!leftBtn || Date.now() - state.lt < 1000) return;
      e.preventDefault();
      e.stopPropagation();
      setMomentary(sym, 1);
    }, false);
    var onRel = function (e) {
      e.preventDefault();
      e.stopPropagation();
      setMomentary(sym, 0);
    };
    el.addEventListener('mouseup', onRel, false);
    el.addEventListener('touchend', onRel, false);
    el.addEventListener('touchcancel', onRel, false);
    el.addEventListener('click', function (e) {
      e.preventDefault();
      e.stopPropagation();
    }, false);
  }
  function bindAll() {
    var fresh = false;
    qa('[r-mom]').forEach(function (el) { if (!el.__r3kMom) { fresh = true; bindMom(el); } });
    return fresh;
  }
  // Watch (twice a second, while this face is on the page) for a new performance-view copy,
  // and bring it up to date as soon as it shows up.
  function watchCopies() {
    if (state.watch) return;
    state.watch = setInterval(function () {
      if (!document.body.contains(root)) { clearInterval(state.watch); state.watch = 0; return; }
      if (bindAll()) {
        for (var k in state.out) if (state.out.hasOwnProperty(k)) applyOut(k, state.out[k]);
        sync();
        drawScope();
      }
    }, 500);
  }

  if (event.type === 'start') {
    if (event.ports) {
      if (Array.isArray(event.ports)) {
        for (var i = 0; i < event.ports.length; i++) {
          var p = event.ports[i];
          if (p && p.symbol) { applyPort(p.symbol, p.value); applyCv(p.symbol, p.value); }
        }
      } else {
        for (var k in event.ports) {
          if (event.ports.hasOwnProperty(k)) {
            var pv = event.ports[k];
            applyPort(k, (pv && typeof pv === 'object') ? pv.value : pv);
            applyCv(k, (pv && typeof pv === 'object') ? pv.value : pv);
          }
        }
      }
    }
    bindAll();
    if (!state.bound) {
      state.bound = true;
      var onWinRel = function () {
        if (!document.body.contains(root)) return;
        if (state.held) setMomentary(state.held, 0);
      };
      window.addEventListener('mouseup', onWinRel, false);
      window.addEventListener('touchend', onWinRel, false);
      window.addEventListener('touchcancel', onWinRel, false);
      window.addEventListener('blur', onWinRel, false);
    }
    watchCopies();
    sync();
    drawScope();
  } else if (event.type === 'change') {
    applyPort(event.symbol, event.value);
    if (applyCv(event.symbol, event.value)) queueScope();
    sync();
  }
}
endef

define RICOCHET3K_SCREENSHOT_B64
iVBORw0KGgoAAAANSUhEUgAAAUAAAAI/CAMAAAAx0vARAAADAFBMVEWdvodxdoOBbOhbaU+lX4td
X2JLXEBPVFFsTF9NTlRKS1NGR1tFRkc/RUJAQkQ+PlM5PjdLOFw6OU85N1Y4OUU3M143N0Y2M141
Ml01MV82Nz80M040MFs0MFkzL1oxL08zNTszNDctNC4vMDUsLzE5LEYxLVgxLVMwLFYvLUcsLjYs
LTIsK0ArLDAqKzArKC0pKzAoKi4nKS8oKSwnKDEmKC0nJywmJysjKSYlJy4lJy0lJywlJyokJysl
Ji4lJiwkJiwlJiskJislJioiJiknJTIkJS8kJSskJCskJSojJC0jJSsjJCsjJSojJCojIyoiIywi
JSoiJCoiIyolJCkjJCkjJCgjIygiJSgiJCkiJCgiIykiIygiIychJCkhIyohIykhIyggIyghIyYl
IUkhIS8iIighIiggIiggISgkIichIichIScgIicgIScgICciIiYgIiYgISYgICYfIicfISgfIScf
ISYeISYfHyseICcfICYfHyYeICYhISUfISQfICUfICMfHyMeISUeICUeICMeHyUeHyQeHyIdICUd
HyUdHyQcHyQcHyEdHSocHSUdHiQcHSQeHiMdHiMcHiMbHiMcHSMbHSMbHCMeHiIcHiIcHSIbHiIb
HSIaHSIbHCIdHSEbHiEbHSEcHCEbHCEaHSEaHCEaGyEcHR4aHRwbHCAaHCAaHBsbGx8aGyAaGx8a
Gx4aGh4ZHSIZGyAZGx8ZGxoZGiEZGh8YGh8ZGh4YGh4YGhoYGR8ZGR4YGR4ZGR0YGR0YGRwXGhgX
GR4XGR0XGRgTGhwYGCQYGB0XGB0XFx0WFx0YGBwXGBwXFxwWGBwWFxwVFxwXGBoWGBsWFxsWGBcV
FxsVFxYTFxQVFh4WFhsVFhsUFhsWFhoVFhoUFhoVFhgUFRkTEx0TFBcSFBIRExEREhQQEhIKFBYO
DxMNDhIMDRAMDQ8LDBAMDA8LDA8KDA8LDA4KCxALCw4KCw4JCg4LCw0KCw0KCwwKCg0JCg0ICQ0J
CQwHCAoEBQYBAgJVbbGzAADfVUlEQVR42uz9DXhb1Z0vCtuAA/a4uuEd5x1QC9gRT1ssHCSlcsBO
sC1PquMK6UxEnFSWEyRMKgWxNYkA74lV20pGlnyiaWKyhcFS1XhcXQdscICYBug0gUBhuJPe9uRC
23Pm0CF4mk4+mNww4UAhDu//v9b+1pZtPsv7PLNsbX0vrf3bv//n+ir5l+NQ/uXXv3juYEGZlpX9
U/un5iyTU5P4Ly/jfMn/CQr9UaEFk6oyNW/ZLz/5QmgOPvvqr48T5Erw+KtD00WBgzI1NV0UPr5B
FLtxClo+P6E4jY9Txsh/fuzHGjf69ieDEtuELZPgnBIO2ic2PXUAcYRCICyEcvrQf0fsEMBfKl4/
OM3/A3rwd2B6+sD+OVknwkjKxPgEpV7+E1JvbO7bJ4GQtoYAB60jF1rg4SR/08TwwPT+AwQGAt00
hUcG1S8pgL+YflbBPwoi5d8BBG9/MfLhT4tyywvr+MS4cOXHFgjYmKLk577llZ/N53/8cUQ6j60b
nxR5SK79lDYLUWsd2H9AlGbKLbkYT78KAM78+oASPVGE909PoQhPF2OfIML0mo7DfR5aNkku9yeR
3o9f9n5CHk5MTip5WIyFVIIPTO+XSbCCg7+eKTkuez61j5TxfYLyHd8Lf3goWnJ7c0J5iB4eImX4
oeEvU4H2kCI2km8ztL94ye8dzxMASAFY+DIlYfjs8ZLXxGdTz7/+m9/85rd8+Q0pr//m9dfxyJfX
X8cX5i8//7niyc/FB3OXI/S/aMH3fr6g8vrPlW0gP//6Aot4tr/RLseenxIp+FrJSzyA0wde333j
N68tWq7Bw9fw/hooX7uGHr8Ghb7/NWW5Fv/IF+g/HoQ3xMdfjiKeDCnXXvM18XTxeE0BEt+8cffr
BwTUXiqhD56cnn7huiVXf03xya9/XQ4eQY7/la+J6H2Nx0OJoQJP6Z1CnGm56hOc9lWfC4rkvCTc
rtGi0teWLLnuhf3TT1KFWCJY5+evXrLtGC+mx44hkd/8zW9nFNSVs5s+xA9pyAa8AWJ07KcvvPDT
Y3wB2YNajwly/NOfH4NvoUQe+VSFCPWR4oL8c15//Pz1QpGeR4iLSvLrL2xacvXz0weoQSmhbsuB
Y99c8tyxn+x7+OGHd/PlYSz4wk9+8hNBff5kLxz2Prz3YXLHv89//oEHHnhYKrt39/T07NrWI9S2
c6fwCF7v2Uk+/9ADaS5NylB66GMX+JKszPnRB+gNWvhAgV0R7cmcJgXtiRjWTP30uSXf+PnUQeLY
UAYeeH7Xkk3/z08O7NtH4NgFfxTBnyB6BMG9cPfMT36ydy8+PABP9u1FHPcSsHbCH3weMX74IQHB
7yOEu3uwqp0UOR7AXfjogQewYVmh7enc9KFDzy+kHDo4noWv4b/47R+OTR966aWXXn3pVbH84tVf
kAJ3R38hlFcPTal9m7zoGs4Xnkyja4gezYF9xzYt2XUYLAkIcgnxbvb9/IarjyEmcN7btm3btGnb
rl2EhQCUwCnABm8PwKnj/d59PE4UlV09Amkf2E0vAlazCQ7bdsEfll276P02fH4/VrNX8IGy2YMZ
S031wkqt7+BkmscuK37bsLDvBn42lS3wD0VnVkJuUssznEafEDCcmjp29Y3H9hGPueTgfrjb95tv
XPsbpM/uXbsOTaM7uJucMMAoF2kqjLsVBT8EKPGIiy9ue/iF5w6MTz5z8Dm8Irt+8v+8tHsTYjf9
JOL6wLGf7tz5wDAAmCVlbKpWV6VfIIB6nT40PZylNIS/7I8X/m34LvNcTiNIGZ8QWShEWFqxyTTh
4NS+16/9xm/2QZgh6MB9v7mWAPjA7t2bllwJZcnXkSa7b7zkkk2ABqIkQbNLUeinVlOG7eoRX/zG
lXy5rmfT7tVQ6Td2AXI3Xnnl6k3ffuDrVy7ZNLR7GJQOL4n6qub8wUMoxLwgH6L3h547JDyhNyhT
SYPOcpCjYqz89kt4ePF5kGa8oUyLQn0UD89Pp+C7z2U1gpTx8UlZmDxZLDrBmOTAgXHEaxxUH+hA
IOXB6XEKIBJw9SV8uXHbpl2rS0s3EQnc/ZPdFLhtu1A6d9H/V4i877oBP0xoiIVK7wtXCvVcOb7t
G+TBkm2rt30dPrqp52p4dfe2nQ88tJcwKD1RpT8wleVy41kuDU9JyeGBy4+DneFyk/QNjsvn01wm
93xjZcMUB9Bl4Ovpx6v001OI5TCYpNxYbiyTGfthJpPLZdKZqfF0OksyENkxVHa5/KvNulXTWXUc
iCyckLFQ0IXa8fF+itc06MADJSTyJS+AVgOUAMBS4A2cMCJC0ADQVt+1aR+B5+FNN9646eFNwsNd
PaDnAMBNm27YhAwDjXfjDZt2b9q06xtXLoFKkIHbNkGV3ygFmq7eBADesBvwW/LENrAkwyjCmfTB
2iqAL7s/3Di0P5tKUKmOAUDZKU9DNp+eiliTU9lUEp/bxqaGM9whk47LZoj847f3Z9PZOMOkp7Jp
lmGYbDqeHsvGuez4uMM/PZlj2fh9sbEUG2bi+Vz6VYsuO5YTMx1QDWY04LOA7uTY2CTe8nlAbwzg
y4+RdE0+D0f8GB8fUwaiCE+XTIsAPkwsCMjjtbs2/WQJUmXXXQAN4HhjKTIJlNimXUsIlxAr+vCG
Xas3XQevwMOvoXa7UXh/2+5nAdjVoEw3rb7yyhvfgDduXL3pWjgifg9sIgDm9maBRJzONgVkqS6v
KDf8s75yKp1NT5vK9Ae5cX1FRYXj2dqKyvLa38EbOV15eUXDeDrLHayqfTZNgKbfnlhTDh81/sIA
d5VZy+X639WWGV6NVJSX65JpXUV5hW5CV15ZoZ8GmT9UVXtIEOLs1D8fxyfTrwILfzmef+7VfPZX
L+Ve/GV+cuKfpyfzLx0/ODmVnzr+K0Dw+MzM8ecICw/s5QE8AEZkP6ZcBAB3EQCv3rR6E7BnNRHO
1QAgwgf/D6/evQRJhQitRvyuRFptQgAvQYg3wffgEbwBrNtE0LoB7jZt2r3vRmTgphs3fY1gveT+
1cDhnt1gh4GBU6aqiUw67yqvHa+ueq2qYiqTTh/UVVQm8vFyw5ThtmcqdK8aTf9cVfErQ7mTqzIc
BID3m6ryaEeEb+9zlDO/q6z4XXVFKhU/aCqvOFhVVn1cV5Fky6uey5rLfZmpCv2ziTSwLHvQVDU1
SgmYfYnT6yyvZQ/aDFNT6erUIYth8l9qjP9SZ/hl9jk9c+BXVt3AofzBqSrjL6fyuspKnedZ5CLP
QBDgJ3kG5hUAXlJKGAcq6wYCI1Bm9cy1pVcCKvDyf/9HQJBAdeVvt11Z+k0C4JI3UTg3bQN0Vr+6
5JLS3as3rd72TWQxltW7oMLS1asJgJfQKwQUHHoARBjksUZ/MM09aygfyxz8h5eqKvIpbi9b0VpR
ezCnL6+o5iZrKyqqAr+oqvhdVeXz6ecPImx5jy45hhTkDhn00+nslLNcp6/Q/7qmvLKy6qCxotKo
q6j+RUX186/qKyYONpRHp6Yqy3UVxoMgvZM+XWo8hznuzKuG0vLy0sqXfq0re/6Av9R5oqLsbV2p
7ZeWUssJXenUrwxl5WWRg5NwrDqeKi+7vNTwGkrxlMBAMCkl02BYDigZSFX+Jp6Bm3YjYCCy24iA
Xr1pExHv1YSHYC6ICN+Ib31z0zbBdBB1KAL4bSLupTyApQg1ArjzgdzeYYCguvoQB0JbHvtnv+kX
VZX/86WpZwzlunLds8lE3FSuP8QO2ioq/llf8Tt9xfO/uqUhnwEAWV0cTEiW//bwuLMcxP3goeoK
pz1wqLYSwNTpf1dR9S+/01UenLSWh/NTlVUxWzoPxmaiV5cCJubHxjKvllaePNlZPfXrqrJDUwDg
TEVZbWnTr7iZyrLnSo2v/q5M90srd7yq7J9bQtNTx9+tLvtdfooH8JrfjB/AtD8ACBDuVQC45Btw
vldvUwG4SQ7gah5Ago8A4DcIgMQLIp//BjHlhILbtsGHrv72apDqb2yjAAOAQw/tBYtw0KA/wKWH
sxUV1eW6/1lVXq2vna7QuWvKw6HyKkN59aGKytoK3fGqikPO8kp9eTV4MOm8W5ekAD5rAP6mJ5vL
BybL9b+rLgdnL1lbYS0z6qqO15ZXVZUbn5yyIIAVFQa9ITcGlsinGwKjPJbP7g+Vdk4Z9MtS/4wA
egHAytLS6pkk6MGy0orj2anSsrKy2ExFaVlp9WtjOa7U/CsRwGtfH8fOoumSA1MHUAdeAwDu203d
mGu3IWZAnl1yEb6kdBMR4X/6hysvKd1GRPhNEM2rt8kBBGx3/3bXjQTYXTyAeE2+eRAB30TVIjwv
HaYA5gDAfaaqHPgqebZKpx+YNlVVVRnSes+hXHXzAZNOZ8iOOeGN+LSxJjfVAM/Bv8ly+41V+SwR
YdCBY+lMfqueOWjS77fCt6sYdzVXnTCYpiZrdTozWJiAfmcuZ4B3qscAwOeMVVNjWWJBYqUtv6oo
K20/rit7NR8vbQMAK0s5UBK/MpTmJ/NTpVUnyyreLS87pSv7ZRpoOZOd4gEEvPZOI/nAiIBnTRm4
l/cDr6bGYLdgRHjLUCoZkWu3re5BY/BngMe2TcQPRAC3rV5NP3rlw2g6EEC019t4IwO4XkM05VXw
if2oAxFAgENnneIyI2PP/+z50cwUBK8Hs8+PcelD+fSBQ4cODqfzzz93COzGs0C0559/NoMO4QGw
JVwGH8K3b5nihvPP57knD2Xx27/I53+WPZQ7OAUh3kuvHoQP5V/CcO8Xr/7yRTDCmYNohXO5sbFc
5p/Lyn59HET3V8ZS5kRVaQZE+MPyslfHsy8ZS9OTmX8p082WVbytK/uwquwXw8fLKiUAUQeiPUYR
BibmX7+GOtK7dwMEX9+1Gn21q3fvwkhkF8ERIEAZlrkxVN9d/QAP82q0vcTskI9CeQCZ2YNu5OpS
8lF4+xtEfQ7DV7+R3zb0wDAAiDKsm8r+XYbDkk2nuBSHfnN6CMCBkkYHmsPHxJUG2NKpZ026oQw6
ipk0/TZ5xpEbOQ5DFcP4LE2cHQydSeYHXnrJpAMvcQzwG8secJWBeFYcTP+iHO71h35XWfarfy67
/LXs83Wlmakf/qoGZDg+PQmCrP9VfrLM8Ms8DyDitRfgAwZKiO4juYRdq6n8bVq9GgIPtB3oToP+
37dL7khv4h1p9Knho5vIAb8HjvTqh/mswabVNK7btfvGG26kjjb9FFB19c6dQ+mHc8MjgMpYlX5q
Ms0tsKTThxoqLVMkEzYMcQt8e3Kq6GfhxklZr2z2+VWV1v0ZCFgwZklPHzLqG38NfvUva6uTr2bz
QzGAyAXinWMhwMu+aqs5eDB3cLI6BPhNxvNTj0/JjAjprizZzyN6zW/2TSEFe/h4l8S9ux9+mA9t
H8bswjYaym0TkirE6vDRG3yYYAYf6NmGCaueXbsfeADTND270OfbTUM9PiOTGBoCCR5+GAgIdjjD
VVWtyk09B5Hvc/OWZ/Nxg840xVE/OgPsSuO3DzzHB8xCVkx+JyTK+Dh6mEgwAJjP5F789cEMRnov
vTaVze8l8cZBdBEPQHg3nnvuVxCUjE3++uAYRMYHxRwNMvD1vSTFVTIlAYjprAdIwhMTdrtUKRcK
bUEygaYPenrIQx4hPvO3u4fP3OzaJuWxtm27Hw89vUBAkOARUIIgb/mFZ2P0YFICoDPT6QzhYObj
fBucm+BBPg1BWAiXALEcw6SOVsfpGMbI42MkNB4Xc1wEr73koQTg6/t+cgCTpEAbmr3aTRKqD+9W
lR4xyyzLbMlepPBjfhoqeuDh3Q/wr5GXe8jD72NO+gEgIIhvBnQaaLIpzrTAbFa1wTM5RsFLgxnB
7+O3axaYS3xyIp3LihCSkpONidDuT56YHFfkaAhee8njEvkLBzDNvFdMoGIOH7P5mCV9QMrV84lT
eHFIeBWT5Q+QXCq8P4S4YRkeTg/zX9k5RMB+AP6GhvAjQ0PDww89NCxTT5PPPLeA8sxzz0yPpQtK
durgIbH87NChw4cPKWSXZsieP/TseJYvsnw2MDHPj4nQGtKAwxlolmZKSNAIAAKEAgO/Rl74yQFM
pmKunYAH8B34CUlUQ9lLEM09BDjBQyLuDz3wEE3jAxYPP4SfIFgOA7cehlrATX44By8NDxHYyEUY
HoYPDA0PpR8azj2kBCG10MKlNcoCLRDBTihZgt68LJTnCikHBbzkIvy11/eSt39y4CcHsOybIsfx
ffsOHCD9IHvhwb59ZKQCPD9AcSZI7xO6XuBRDsCmIxboP+mreQjZ9tDww/vA1Rzey/flDD80nNZE
Ij2XAeY00ZNKhqhFQkoq35msZsnRA2I4pmSh5rCaCX40DT+eiuLFi7CcgfxYoal9U/gFsS4yqIEO
tuIH/OF1o2M+6HUkWEGTaL8WvACNpy2FMxDe/yG4bQ8OP/jgQzxQn7Bwc78qgjbMY5URHykhlGg4
JteFGhiOqzlYlIH8MCuIYrTKKL1CY8irMfH3s1nZRVZcbzwVMcMMxCgOCMct3AlUMlQbUELBzDBx
/NJFeSgZE94kExbmtXThON9rwieqc3IGTkqITipHqqlHoZF7qjSEi8f37GiUDLnyw/RRhreahdL6
sZnIaeGvAWGGh03gnzaEtFuFh3BOXSiyECEUGCgXYcrAOUbkjvFD+TCIHKPUyxWDL5MZyWaGhzPg
J6fnUHRpFaHS/G1OCtJbmhuSXhAr01KIhIlEHxbThVQf8rqwCAV5FiKQk8jArykYOEkAzBERxzF+
+XGtYaM8eoR+WeGyFeEe0UBEhNMLU3gCDgvEj5OMCVeUqTx+yERBFjQUjVoXEgy17THPwnEeQGIv
SqbGAUL+BcBuQmtsJJIPL4ygKfiBAdrowQ2jCyFS+MTabsFaUUNPFhAxQ9pThIXZnOgV0vPbW5SD
vE/IMxAtSgmxKzwDJybzc4gwf4Fk1kObe6L9mEeDcZ8VmvPrSV4fDhfThRQ+KTjJje2d0yd8iBfh
/FS+ZGoCRDjHi/CEpvjyRn6MVxPSRdPiX3pO5y5djDWfKRfThbCK/uGwpk3OyYITZMpefji2NgcL
RJjXgZoWhA6Oz4nkI2Zrz549I/CLe7LDe7CMZrMje/ZAs/bsyWbgAWnunh1zKrt5yo4dHJfcsQdu
8JjeKUtqXi4Kz6CuHYNwDzfSWi6b4YTWkhsWuJcG25Cz3VskMkGUeMKhS1NCfBf6gtbIcGFgvOD5
kWs1/vLLL784mt37cu7/fBnLU6MjT738cpZLv/hiGm6k5YNPvfygSlAXyDtiXl9+mUs+9fJTyade
5B58ObcDbinxvY9DSGjAj6CFz3DpH738wx/R1nJ7Drz8cmYEWjqaffHFEeJ0v/zy+EhOYCGVtjFN
FhIOPsQzcBwBzAsAPlTAP+r7jYm6j9re7FN3V1ZWGp4Zv3txHz6qrLz7Ry/fVLn4qQM/qqn50UM1
NU9Bs/fAK3f/iJszWh3SRA9fTScXL049dVPlTc/ctPjBtZVrn4Lbg0nyjaGFYSf96g+xjTXP/Oju
xXfLW3sAW/sU3kB+ci/WVN79zKg8RKb2WJOFAgPBmgCAk+MSgNq+nzQAkdrePS/XXAblin+ruazm
Jnx0Wc3LV+DdTS9fdtnLeEtye57RwfMDe3hQ5uGePFEAf6nkg1uwtivgN6647N6nLrvs3y67LJ1K
poY4/ID80/NTcMcztLUvLy7W2j0jI+SVmw6MFNhjLZ8QYBrmRRgsSsm+CQHAYU3fL8fbD3EsXhYB
rIEzg5bBhV182eIfHaiBBt502eJ/EwHknrriCmhRUot6Q2plVoBD8sG78ZQvIwD2wc9dcdnil3do
Qj+vfU4+Q1sLbaw5kNNq7R4uk7ticd9llS/vUdhjnoUaHBx/iAcwv2+8BB3DPHnhIS3fT7K9ZCRZ
lgfwCriYiOMz9HDFZXt+9KOXn3qRXGEEML0D+IkMTM+h6ATGiQ+EQgC8bDEP4L1IxZf7hDeHUjIa
cvNyERl4hYG29sCL8ta+zLd2T3p4z7/BD9301IjMHmd5Fu7NaRhjysBxDI5LJvITvGM4XCjBsrhX
cv32vFhDJQGE4hlyYV+uvKzvmQN39yFnrqAMxAt/0zPJYugVajIymJmgQwGEeqgI9z34IPxacigp
4oufXDAXeREmrT2g2do9YGf2okjvUYQmWTE2KfQJh3+OhAMGTuRLJjHNMKxmID8zTRb3SgUZuPhH
OXo5UUBezK297Io9lZfpQCj+7d94AEG2ax4qovAo24bwwdCQRsYUAay84rIaAuDdwJi1cgoqCuVj
sjgXEcDFDz74FDaUAPjMQ9handTaPWDx4Mf67s4pYhMh3ZrT8AkpA/MYdyCAIMKA6M+HtRxoyffL
yQGseXnPDiK92KQXd7yoQz2N1/TAAWpEnrqCaO4dXDGFByyEf+2UMxqRxVdc9hQB8MGbLqv8t8rL
ap7aUQzBodQcXEQAa17e0f+iCKC6tXu4H91N7cwOrdhEyyekDCR5v5JxEdHhgthD9P1Ucceeu/dk
uAzepTN77t6BTkv6ppte/hF3993pNNxQfa+9ae1Ndz84JD8tyj0EcWjetP3dfdu3pO7e8uCWtX93
99qnYk+tvfvv5vkG5SIwmlPxcMfdeBnTO7ChO6TWPgWt/WHubuBdJsvdDc3ty2nFx9QKqLLVMokF
BoJdHpYzUIo9RFWgDnzGc9idm3sql04/+NSDYOySDz7zFAjuj34Etxxp9o+egj9NBTg0tIB+jwf/
LvVg6sEHU38Hx6eSqeRTD87/HYVulCBM/ygt3qWfwsMO0tr0j+CVp36EYV52/KmnnvpRpkh8LM9W
SwwEvAgDRUQlEZ6Hf1BGMln8XZIP5sgsl1RsjzLcSGLQpPDzBHIsqCTxPyk8oLcFlSG5TqQ/v0cp
4dDaJLSWNh1upFuVG+FG5szRUAKOyUWYMnBchqgW/wrzLiTXjBlKOkVoZ8/OzNjEE49msDWpor4a
KryF44eQDYigJZPJuZBWC7JMgNXtgdb2Qmsfx9amxYCFZK+1UjWquGRMCM5EvMYFBooAEnOTG5Py
fmr2ZTDfB/8027dz59hjvznSu+2vVt/Yg4OC8tk0XGK13luA1qNESwplIDmUznDJeKw/FhsYwCFH
+BpfFkZITjoIJdGbEVobhcbl8rksn3PABOZwQZZG6rqjQ2n2ChyUEU4FoDL2LZL2I+k+At/Q06/f
f8OVZOzVJf/fmhqD0bQywuUzajdvQVpPzjduOBWqr7veUFNTXQ3VXl9Xz6SynETE5MIgVPBwqDdV
0NoWNp3PcQILMWGY0e66E3vuKMkEvMbUACpi3yLIiYnSndyRR64rFaaDXFJVrYdSXW0wd6WzKUq+
efVeUiJdimdXMplOeU0GUptUqg2mzlQ6ybM0lZS+ODeUvD5E+I5MaLaWyfIQZjFhWJC0zmWF/gu0
x3xsXIyBY0LsW+D7Sfl6/AkqvD99ZMklUik1GA2GGtosQ0sqjRDOp/c0Th3Yl6o38GdXYzAYSa0U
TUMjQe5jFl54n/57ZWvrpNa2jeR4XZglnSfFNCEZlFkowpJSHMtLmT+thDP2KfB9HVzvY0eu4dty
5TXf7uUeeWwUbEjcbzWSZhls6XRR7JI7UyLpJAZiSSRSQysN5LSuN3tYQBMNU5L1mK+vIRC2DKUS
CTlj5aW4Ye555GmxtVfR1mbF1gIN2+hYTLDHRBMqWShlq0lsjByUJHZMJcLF+Uf7eXkJHup9/UYq
Dleufvq3P50ArZegQ09y2fhKQiAjmy0mtEUkGYCJD4UJfAYry6WHCKIEr6E0x1ppteGheKIYYEUg
3NlzRGztY795WmxtGhRgssWAEBpjP6b5bNqFp91xJ44q1BbhI8N5oetDw3fmzS+1vUOZI1Qelky8
/sjOngR6VkkhVEtl0x1G5FDbsMYpJhXGVsmieJxrISB1pNKIG70l+Pt0quN6rNaWjsfV1ONrSg1o
AdvLia09MpHoAZJja1PiaKMNRlARNe05noOgCbMa9liMS5CDabkREUU4TXIHytSVYsiGYEB2ToyV
8g1K9Q5xydRollqnbJq2Pp1uQyItS2szJCmQTi2/XB18q8Y2lIrHEwmAiaM/C4QhL6RSNhTkuiFE
cCBZYH60mdj79xna2szTSUAvlUwLrSWmjktls+0GIKE5mxY4OI9PmBtTWOG9FMCrfj4sx08NH9gn
wfomHt9GtEkPwIeXcHwq2em1Wa02rycxmc+izkkOc8uQStK5SGeaKtBeCSq+iSQSty7BwSMgYzYX
a29vsFobXe2xXIYD0BJxLoEQG+ER/VqykIoCI4Wfjj7yV6S19x9J9cDTzPh40ktb25mcGh8jLn4O
R3fq6+bxCWUcHFIxkCB6JC2NOdD0YAT8Hvk+uaBHRnvgAubybFNtndVg7O83GqzGWmsklyV4ZVEa
DUIclpRLcWFB/JJxYG31SkAKSjrLWA11yw3Ge6Ha5VAtk0mTN7hGrDaJcGpDqHLNoxObaWszCF82
x1rlrW1k82MkuZtrAwQNstAkO4c1Hht74Ag1urn8XirCacLAovwD0RWHVg1N7CSzNF/vTXCpsfGQ
saW+dfDU6I7jx3eMnhpZUb/C6M9nsfEPefBUwWqmJNKllKhRBQdlAPiXQvyc6TiIK5fzGleQavve
ON4H1bZCtZ25dC8i2E4uDCLIfzmRSGjxkKiIxGgvae0REN5kNu9Xt7bFGBrH/r5Uzg/22JgVENTy
CWUcTFObgT5hCfGuhwHRI0NFYl9yMQT+DXGPk9nYR3rAx5uKmoxtx2f6to7eu3TRoqX3jm7tm3mz
tXYZOw4IJtJ+OFUjN5BIaes8lf8C8lvdOYQs28ssM7a9idX2reuD/9E+Wm14bzw+EOM6sdpULKGi
sJqHeEgkHqGt3QzPx1nN1pqiU+hq5xhAsC4r9i1r+oQCB9NHeBEeGyvJU7/mqqt+nqbg5QqjNtnw
tJ7fXEmvKLh5U1bj8cPb+0e3rF/3vUUlJYu+t27DhtH+/iffNFjHof1xgqA5HS+0FrTECfVo4UyA
n3cotj0ez1kMtNoN6/giVGsZi8fiMc6L1XIx/psDcaQwz8OEnIep1P1HSGufvh+ejFtrtVtrtE6l
wfHPMSDF1pwIIBCQDOrS4uAQlVhMcpWQeYvAwKuOpDX4x8ceYi9r7xGcvn/dkfvBeE2azCPHXtiw
Zf36dev+K23Sug3rt6w/emzEbMqDQY6nXeBjtafjKsHl0wUDIpTx+JATjIMTzEeMyyyTqm1bC6VN
Vm2OiyVi6Tb88FAsLgrwAG+VVXqx+2m+tWB6x5bN0drJLCA45qmuru7MSZ3KdDiNFgeRgYBXPouO
9ChQMA0MRBEu4F+W8k9UgKNk8vVvAb9cxnjscF/flq7169vWtrZhk9paW9etW79lS1//C68Z01mw
pVkzuCUJyW8jSg+QHQC3BJVdnKCXADKBf2JJIzgpebWtK1a2rGhtXStVmyIfskC1cfLFBGEh/gTe
C3qR/lp0EA3wla9vhoZwc7X2mHE4DwjmrRDXyfAjI2myWhwcOnLVVcSIjI2WkNRfGhk4pMm/jIx/
XO/rfwZNemwn2LOUccOx391zz4aOtW2tK1Y0YZNaVqxobYM29fW98dp6Y5KD8+EMKG1xJfcSUuHF
cKiOmtbYUExRbX19Pdxk1W4wxlLReAwNjilFv8uzkB4HRJ7Do/uPlEFrH+mBZiTmbu0GIwemJJU1
VuvNOU6dJ1TJcQ4BRIkdw8HOJST0QESPDKn5R2Jf2Sg/LvEErulx42M7h9L5tXtAgdwDagpoUr+c
NKl+eX09sAXadG//6GBbBs4wFQIhDg3FKfcGeO5hEVQYPtwJyrI6kIjFdqbb5NXWL19uXm6BWmXV
gp2OxZL4BX9SqoKvFO+ITsTfi07g5PEbH+2Jp4bb5mutawxiqHSkRl8dycoGKWW0OUjwApuBIrwX
s4VpAmBB7kVmfckgoZ4j4NOXvd7DpZ4x9Z2b6O/b0tHe2oqnacEmWczLl69YQdrUP3Gub9kBOB8O
hNiYFsJXiXkJ2cnHh8ACm4ei8eh4nbJas3nZsmVmVbXjsVgshdVyUXklEq15Hm4mrT2yeSA+tYDW
mg6in2gFTz6fkg+uKYxLcgLhSNxbQuK3IQ0AZbEvj2DiUbykqx/ZmRq3L3t8YrRvy5Z1rS31cJ7L
TNgkM57rCriqG/r6R0cfX9aYQz7ARQ2k4oR7cUH1KUsKHJMaQCWabVRVu6wOyjJVtfXZaDQWrUEK
xgrqSog8jD5CWvv30XiuZSGttY+jP4gUTMsHJ2nGxjwDx7IowtmxHM9ANf8ycv7BrQc1YNnrvRA9
Wo+O7ujv27CurZW0qG4ZNgnuzMutoFngom4fHHneyoEQp80YFMdVSk9eohgCAwGjSU5dbZ0RS0G1
yVgUKVg3FNOoTvihzUf+jBAwnuLqF9La+gyE7jmgoHlMOXtCzUEQYp5wuSwyUKKkAr/hrDTKmfZe
DWUSRKckkgdu2XJ6Ynt/3/p1oFEswBOjEZtkvB7bVA9isWFL//bHz2yxjMfiyXA1McSa3CMaMIYk
ZeKxaN685W1VtUbD9TyC8mrzbCwRQtb2RjWrJL+U7MbWPhKNjVsKqtVsrfVAMsXFoFrUhio9iHGJ
BgNzPIBZFYDE7KhHOXM7j1yFJjiRynDG0VG4puCS4iVdtszIN4m2iV7UHaMTo7WpQXCRQcG1QeAQ
L1KiKRvGZtHYQKKgWgMp1xtV1SYTbCx1vV5vS8WK1Zq4/2nMYT0SjXPJBbbWmB4BChrBc+XNiJyD
ysH9PF653GiuJKfFQMVYZ2FqQc9vyjAq70kdaNnw5Ojgjr4t69eiTsETrcUmYQJ+2bLl9eAdgFSM
jB7ubBoDGa4HGebUZ9orAxAQtqbY6A/rC6rli6ra7zWCFkyhvh+KxjRqJIWYkCUgwWONC22tDWK6
XAs4SLlUWpiBIswGVQbGogjnciWjgmOoEmHlJAWSK81QE8JNmU+cGN2zvW/LurXgE8AlhXMUmgQX
lUgFqJXREydMeRAlplpvSMSLcYWN9RrAHsRB15tU1V4P9dbU1BRWuywXi8YDWG2siAzDzw1ia0ej
ib2mBbcWg2IWqk1z4oxQTrZagMRBEcDRbInk1wxJ4Gnwj0s+gk4gADmaND55eHTH9nvWY5NAJ0tN
MvDCRpt0+EljDKkHAIW1JDj2txjaxhHgeG+UYzWqramhCKqqZTk2GgPNuRX7jWNKr5Ln9Q+wtYl4
LxdbeGuTmGKF1sY1xvpjfiajEmHkHhFhOYAZmr4qnIubwH6Z0iM9yUm7+fDo6CD6pa3Fm9Q/ODr6
gtmeh+AfRNSTLKQIPWk20Y7JlSibbdSoluJXUG1TLsqi5LviUcErV0HY8whp7f3xMdvCW+uaSiWz
deD5p2WD/jkZBYXIWNCB8FdC4l984adDgv0d1hwY3vM6Lgjzm57UtPnozAT1C1pXWPkmLV60aDHf
JCoU0KSJmV+YJmLxtEmvb1So+xjSJkbv2KQVwzKWHTNpVCsDUFFtnmVTy/T6+hQbo5XxtclUIC6i
dGRzbNK08NZaDoASNOurW7Mp2UQ8uTXmOTj0Ux7ALAFQRknSJaX0/gQQ7/8t+FVLftqbOmh8AZo0
sh0dK9QqdbyyErU9NImo5YmZo8YpCFzRt5IBqOBKjE0BvvVJls3Xfoxq90V54KkViQk2RKi7d/Pr
uMjc0+H41MJb+49GiEYwk27OpTTm0w6nxTy1JMIyACkDAWN59CGNcU4RI/yNx3pT+4wjTwpNIo4B
bROUWtKkFSvQru2AJj0+YgQRTraiGY7yksZzhdxBQAEAghttA1uS+zjV5mJsEryfOmAghCV8lfG4
yMMYMcLXPBqOj32cavcBgB4VgDIainqQxysnAUgpmaH5Kzn/pPElvdikGx7tzWTrnnwBm0Q8K6pW
qMdhxBaZrahUtvTvGJmYeOHJOi4VTYKSq+NYFftifCEAOkGSU8aFV2tMJtl4GwEwijEgL7wxkePR
zU9Da697pDvFfZxqM+lkulMJoHL2E89BgYEZADArZ2BGMa1cOUit92kCYHwsteLkm49PjFC1Qi8q
Nup62iKQibZ1G+7pHxyZePz4yfr+dCzRXo0eWzQmsQ9oQ0uMJcagPc4O9df/QV2tsVi11v4hNk6M
D8tiLaQqmSqMsZsfxdY+0p2OFVZbvLWDgFwXtDYnH+KalmnCDO1w4gmXVehAAHBYzT85A7+PDLzu
sd7s6LLDRx+nUrF+beuK5aRNdULYjzoFZQK08uNHD9dx6WjKiVSJRgUthYzpF4EkDLTH2dSgUVmt
2Ww2gderXW0yRRiIAPI19YNLGBMNSb/AQI6r+xit/WGWMNCUTSlnr4hjCYepLZbrQKoUf4oAyrN/
6jmBqRQxItc8HR3eb5w4/MTjoyN8fL6C5k2WYXBuFnJs/TtGRx9/4vCEMZ+KpVowZmDjEvUEArL4
hwA2JdiBUaj2SVm1y+sXL7reVKdd7WiSTTRSEUYOojYVeBgllyiIyVTQgam8qto5W7s/k0w7QYSz
KvxkywoQW0zxIjajRDTL8EIx/UdG2N3/2ytJJMc9a3ztxJP0om6BNq1cQTN3Zszb1a9obcUM2w4I
Lh8/fOI14/54lFrhKGqmWFRgnijExAovh+B2UlntCvviS0sWmUnSqbDayRgbt4AVTrL0QkSFimnd
8bjvCLHCm+P7P05rn+WSabjcy6kOTKnmgUqdxoIIg8siAfj0kDz7p5wOjZmyniPED7w/ddB87MRh
bNNgP2kTSb1j7hgu6Aqa492+Y+THE08cPnHMvL+fOGzWJDGXUQE6JA4pUQJEXSrcN2F6Q6p2Xdt6
wK/kUnORaif6w8hca5yvhCU8FPgNf5sxl3DlkTti+81vLLy106kEduO0pJNkXG0xPTic4hkIXp9M
hFOZOabmp1K9j11HIpHUAeeKN3/25BMTRCywTaBa+EL7ae7ZPog65fDhN+sd43FiJdrAT+mXWw+R
gFSXJcJsziardv09BL/FRaq15dhIAqptjRMjIiiEaFSgYrT7EWzt08H4uGPhrXUdoJGIh+PHFWpy
EHgmiTAwcFjSgcX0H86STCVGvw3R5cBgapxb9sYbLzzxOGnTli0b1mOjWltXtrS2oUbe0tePOnni
ycNvvLFsIAsKCaLLrjhLlRQblbhHH0X9en1NP8umY2K12/tiSwl+bS0rWrWqjWfgizV6fVc0IqMg
5SH5nVj3IMbCbKw3u33hreXyqSTGwhGOn01VhIPZnTyA6Sw1IgTRp3dq+384/IYOi3yEZCgT6YPm
E6deIGIxsqOv7x5s1Lp1a9dh5+OGDdCi7diixw8fPXXCfAAiEJL6jKIIs1FWzj1SIizJzkcjybxY
7Y49FL9169rWaVW7bDzBsoh7lI0Il0PBQ3Avwz+4hPgxqcmFt/aZdCoVqRZG9MyhB4eeJoRD7KgI
U5kuov+G6EjT5P2vk/Dy/qGDbTtmjj5/mF7V7SAYcGE3bFjfsWFL15Y+0Mgj5Iq+cHRme8tUgkUb
Au4GJV+UlRjDlzDJB8bD8X0tpFqIG/YR/JZuuXuddrUr9/WGE7RaeVHw0EeDYV9iqmWBrd3RdnAo
PgzxzbJskg5sLcrBncRmAAMzACDQcJggurOI/hOG2FMl+HQ0lc+CVLz2ArTpx6Ojg9v7+/v6+raE
urbcA/cgEKRFT75w7NixOi4DkYYBU8esxBAlfqAEwR8xxBmW44xvvHHshcMTT1L8dkS2FKuWY7cm
oNrGeJhVQij9SpgowUc3xzJc3cJau+zHY6lkGhU2l5SNr9bioCjCmUwJybUSEU5p+3/iSOck10tk
uJd7rnHkj28eO0rkYnRkEK5rf/+9/X39/TugQRhVPvHk0aNv/nHQOg3eC1Otr1ZwRFXCbBg7ednu
+JR18I/Hj77wf1H8QGVt16x2xDo1ABIMXwpHwoX1CTyMMaS13alpqHYBrR2pfw6AY0HfiKPxinKQ
MpCsDFaSwfVoUk/zOrCI/qOlh/Zz3Z/O51fMvHHsKGqWxydAMkYGB3dAGRgcGRxFhYISceyNmfps
NsmSHlwacWnBB0qQyLApEY6ns/Uzbxx9jeIHfsfIjiLVpuNMwkRsd0SrRsrB4NN/hgLjS2azC2rt
yok8F8+iT5WVjTIc0uAgAIgSmyLDhogIp2VGRFP/8TI8gZbt26OJzHPtrTPH3zx6FAVjAhollh9P
4AV9/oWjbxw/0dI2nYpFQSnrXXE2KmNft4qCvRDrVTMRNjnV1jIz8wjBD4KHotVOJVkWeK13RDXx
43nY/YNaTOoPRpPTbQtpbfszmSSO0anu5BKyAf6aHKQMJOtKlQzj4KshykCl/htS8i+VTJKRCX92
5H4u+6pl4sJxelnJdSUF2/P4k3BBf/HaG2/OTlhAJFhkiiHJzlUiYRybuizOxFMHLROzP7gU8PtH
qLVIteaDHHx0GerNcLdgybWKD8PhP3s6mOCeNU/MztvaV7McP44ioRhwXchBjjAQVB72fZRkOZ6S
yMCi+i/FjzfGdbZveDSandy//rUZUPmvQaOgVXi6UJ7c/8RhlIdjv3tj5jXPZHYPG+/Uk2TVnIWJ
4ng1TzQykM23vzazdNHS18i5ala7Lp8diEQ98IW2foaNzFHtZtraRzZzual187W2c3oyO5BCfd3J
DSgnmRRwMM0RvIbSvAjLAFTpP/VswCTRgpc8Gk1lpvPmF06eJI06+sILh392mJQXXsAGvfHGyZOH
zdlJDgJWA44Jn5uAkTATBy1oiDK9yfyw+eipk7+bo9rMWDLKRLHaOIMqcA4IiRa85JHNMW4ya/7H
uVubn05zcXQY6siAUPmg7qFCDoqEy3IlGQlAVfA2xBVM8UikopeQroZ0ZnrSPPOHN9+Acgxk4+jR
o/8IbTv2GrQHXjw5Y85PgQBjoqCa0TIe9+GpRyIRNtwNZpgNgEozgWQmJ7LmmZNzVDuaH4SPYbUB
lmG7w+HuCNaiWbrjDGntHSluasx8Yo7WWqamMxwZhVIT2zlQMNekgIOiCKfTCgYqFykZUs+8gHrv
f+yaS2hOJrf/Wes9J+CyHqfNwoKPjr9x4uSJLdbpyfRQFBNZhc6a/BRFIQa3WG8Db3pobMq8pWi1
5qmxVKIbE1l6a5Th6det0IJyMH2P0tZuHkpPTlvmaO1z+7PcABn42go8TConmwwV6kFehDHJX5KW
A1hE/yVTwgjxeA8Ri2880pvJTT7fsvzEyZkZsHBvHIeGvXn8jTffhKcnTyxvOZRPc2y0DXhV998K
8UPugQ8XRj8OSASFwdSA3hZhEqnR6RXFql15cCwFHrcN54r0MkwYuEsqKcrD4GPY2mt+0J1K5w8V
bW3rS49nM4kkziowcXQ4rXJSY4EeTAginEmXZLhCER5S6T/Z9I44yexf8kgveG1jL3HW+sP//r9n
Zk7M4I5NcDfzv88crrckD2XT4PqhAjTE5tLz3QKSDMMa9FU1LAOmmDs4YNGq1jxwkAP8GLamSm9g
ET8oCjIX/FQ3yexf8oNuNpXOHhrUrNbKPT8GniVRgMbUgDCFRzXhSclB0WakFQwsqv+kGR6JZO/A
I+DgZ6I4l2j04Kv95nX3Hj4x+4cT//7vJ07Onjh87zpz5PnpLJfC0+msNsSVZyVyrzvczZOHFpBH
Q7WbgRJPcpPPRMzr+tXVglZIAe+Y+zzVBjbMiF/lKajJwzD7A2jtYJiNJrns9PMF1a43979wMJ/B
2RUDoRpDKhmXjVIvzkE5AyWznJhD/0lzshLRv//2jY+RAQHgiucPHeKcy+rbV6w9fLh9xbr6ZU7u
ueeyaS5JlbifKebrEhgl/ADBiN/DMsjFWDKV2X9woLWOVrt2xTprXUtqev9IKtWPvGNYj5+V4YcQ
CsAV8HDz4OobH92MjxJcOvvcc8rWtnPPHcI5c3ScJ8MmycyLhDiLO6mad5xSA5imAKoYqOCfpP/I
EN14PBHlMt18JyKXGR2bfunVfCzS3tbWHo6NvfTS9GiGS/UWcVgiBLJuBXJhhhSkFBzw/r5YkstM
Tj+biYScLS2uUGTk8BMTuIICI3yC3NOvqXjY3a3iITMwGKSP/iYFzd3/0qtjpLXrI/GxX750cCyL
0/Bi/NDMWCI+kBAGw8+hBxNi4CEHMKHJv5Scf0kyi7KX5btfe+MJLpMby+9/hiz6/9zBqVwG2BeN
drNahkNy/AToKBbCY0Z6EfjApcempp+Yhv+pMbioiXhYBIwRPxxWiDICF1HzsHuzGN7BhUlnclPP
PgeNfenQc1NjY5k0VNwbk4ZM0CHWCc3VLSQ9KALI8SKckDGwqP4DCAfUY3SjMVBZw7ju3uhoJgtR
DVxObfKx4W6JKSIMYZFOAqVICYTvY0GW6JpOqSG4bmw3E2CYELwXFBhLvxJWMjFCXMPucBHNEf9v
XHoQuyZHf5jNpkfSyURcOVI9jhyUTdfR5iCPFxFhybNOzKv/4ir8yCAKaMBOuGiDg8nEzkRMW3aB
E91EpTMifoxShBX48YX9G5bt72fZ3kjhe2GVAAv1dRMeRoiB184yxBI4WXZwMD40QEeaqAZ20cmP
IMdqPchJelDUgRxXQrxnCUCt+EPgX7xgjDgdZMX3USoyLgr8utH0snLstBH7RCUsMVK8KiwSvWiM
EqV9yWws2huj5xArxkGlHhT7SUSJTautcOpj8i9OxhkIvUVRtrjui8j1nvT4M4FQzkP+WXHfkE8Y
Cn3JRcb5F1vlRybCCZLcKiEZmIQkwh+Lf7QfO8Z3tkWL6L5uQf2FFQb0MyohhUgzok2OFNWF9GIL
3dQxcaynkoOJYrZ4SKYDVSKcUuC3AP0Xl48UKqr7Ikq3ZeEYhkR8pBKci4eMXLvOpQtlHIzOoQcF
+JQcTEmEowzkpBcWzD9hJBTphSXci86v+4qaC80SVN0Wqg8ld6eoLqRdW7SnWhzVJY30l+vBVKEe
5IYkK6wCcOhj8Y9cPGgCxAaF/Cum+xaMXjDg3xhg/B64+YMLh1BllQt1IVh3kYNkdGHB8EIFBxMF
HBziFAyUK8XU0IL1X1ziH5N/Md4dFVoakfgn133y+CFUFDWpgC8Y2Lcv6B/aB4+H4R35m8EF6EOZ
repGURDxy7/Yex//OAZM7Oc5qDDFIgeT2rZYZjPkDNQMQIrwLybxb191RSAVgSubYsSEXESh+5jw
AsgXVJAsEGBSOt1/S1dXdjPeKj960YWaMDQnDwmGEeoXdgu6kBmvrvCnusEhHWJYOlRC1INFOJgs
5KAoscjAlCaAivh3Dv3HMi/ivp7t8VD67yzD//3yip8ESFMxJIgszGagfAYDQcAoGAgEQvAHxe9L
l5WWlplKSy8/UVY25QmQQt4KAAVDPA+Dc2hDMTqMhFEdozRH/P+ArXXGgukhS/bXl1ccZFh+2JjI
QYUeFCyxioO9IgOH5CKs7gGRx78F+o8fX8qyiVL9h6XlL8aMcMLVpaWmJENsbyQi131zYBhUiJ8g
qf6dhtKhRGkZQGgstbIsgU0U3hD/8eA8VllkP7XHcB8v1b9bWv5qFFtbU1pqTkXgJPiBhRocTGpz
UC7CmgBK61slCuJffjC8EHykrKWm42Vlvzx0eWmk0lhadsBPUn68+DJzu36o2kJBSi56RykWCHjG
daVRBgCsKCsrKy3zMn7ysvQBBu8F3ViMhVLOgcUmsUzCUroMWvtP0FoWW3swRKI7MqBLWw9qcXBI
YGBKAWDvQvknjjFF45tqLF02U1b2a8YO5/kToKKfWODCfFVxpReU2QjEBoHy7NWVstHSqjIsurLK
cQ/FLSgwkR5D83iH8igZg/F4IwGQtvaZ0vJ/CvAuYVE9KC7DIOdg79wMlK2vNg//QIQjuVLdyVLd
gYTB8k9AmPJ/9ov5vrn8Pjx7IFCICWgXf7yu1NVYavmH2tJkqbGs4oBH82NB1IsynajtF/KxCQtP
M7S1A3xr/5dPdAk/jh5UMDClZqB8fbqi/BPHSjIHdKDs034QubLS6vLS61NMZD6/D7kXQvYEZbxT
AehJX15aWj6ULKucAb1vYf1q5OROTUiR6SquCdnAOLaWE1trTG1lRQ4W04OFqS0KYEoS4V6lDhR7
QAqWh1DxDy8eM27SD0fDwb3LdKZcWG+JM/OEvUTxhXjdF5RD55cKPM5WV6f9XkuvN2qwRf3yN/0K
CpJjiJfrohaZujSA4DJ9mmUCuWU6896I3pqIyMMSTT2YlHFwDgb+Bc/ABfEvJh+rG+QObEUqcj8B
RzCfkAWlxYyuwD0F8QAiJck8Q0Mgt6w34E8yXjVBZRCSikR9GJzDLyQcHNrHgElm0gehteNxRWhc
RA9KHU2CFhQBTBEAecewt5B/cS3/T9J/ondPe8CYcDcTkuf8NEQXiRcSTYUABuVcwO9XsNDr9ReU
AP1ggOehX+Qh1AkuZEibhWGZJoQHYJLZrQTGbmFIYVTSg8rkDPYCFWQHeQAxs1BCYpNeOQOFCFi9
TESMn2WkmKYgi33DbFjm+80RcCB+wQIy+SmSAaWwFsJH8ZOwF3Ui4SIJWYLaLk1YdKtlPTRSdoGP
SmLqqcdEjJXZwd6n/wIJJ4jwEC/CKON0tb8EroeIfwm6WEQvVNqPXSD4F2Nj9Oci/NCMCEUP/iIR
JiK2VnEecGZB8N1CAYaeqT8YCPB0EkAoYKAWgsJXBOh5uKE+IsoM/Y1g8E4limHxL0La2U1RFLqg
KH6Yo45FSSdJP5ywYIpjBAia40+mBhBBQrgEyb2UcJSBfzEfA2NxcYqqZvJe4p+28cDzCcjYJwKn
jVTnPM95PvpF8EUe8jZ+Tg52RzC4K+QgnaRTyEFxZT1RBwJeghUWX+iVrc+Z0ErA0Pg3Wpi7wpwf
O4fyo7ovxFsOyebKOaRdfPytKCFF9PwymxIKoYcZLO5WR/jB1RF1XwmfWijM8Qur61GOiXhxhIFD
4gtyFzqu0oAxIX2lkbwHYQ6zssyVVr4gpMDOz2uzT1Y6C5hI5Z83TUHi1hSYE2Vox6rTrFFxlk5h
kj+eSCZkqS0eryEeQPEFWQinMsHCEgc0EV6YuGdliStNx4VyL6jwV/yftPi0mUjrVbg1weKhXbhb
q89TSLHKXJlEYWpLxcBCEU6o+UeMe1H+Cakrrf5KJB9JVEm6jxqP+cTWpyjzibOchfS3tDwaBQfl
aVZxhoSUWJgrraAJ4GO9ChdaK4E/H/+Khm4K3Tcn+XxFcRJwnVsfKnXhnByMkKZ3qzub+KBuzpBO
VHkAoGRVeqVBbIne3l6oCw69vT3RaA9WfG93D/zREg5vxgFq9wNcm8ObNwc3400MbHmXDA5yGnnh
j5Y7hJfu8Hql9+/w3QHl9o0bN95xx8Y7NAq+vvGO2+kTsZI7fLJK7hB/S1buvDMgRNw+/hHfYijh
IBPeDKfSfT92P5CTw9PEk45242n3RAkWcIhLHJS8lqRSBwr8Sz6iVf4eyw/+/gdzlUHyTx4Nwv+A
ULaT/wH5c9kdX/r78R/uyZ3GjX+kLNsLKlLWOjA4MCg2b/AH8xQ8R82zf0QaO6jQgYJnLQEIfnfP
DV9AuY4ervtUhdbCHz/f0pMUApJU9DHRb1aKMHWg48nuzxk2Hrobrvu0+IkoXldQ/2deupNxwRLL
Ag8JwMd4BpIUlrb8ziO+ooQIx4HBAY2yXS7O26lECoK70DIgCnJ/US0hE2HSosEFSfEoFWINMU6I
lkTuN8sYGJX5MKg00YyA+ehhe3p6/lqwH/xIF7AhQWYzMSAy6xEM+vDeF/AFAkWsBzwEpX+Hl7cK
d3hv33g72IXb5cXtduOh4IZ3igImB74J9fjQqnh58yFZErmNCkKLaDN9Yi42gK3Hk0Dj3B2+H8+u
m1qSv+7mjSfbQyxIL1ksUwjpBK9FQ4QTiaRGAMensFQeIPp/xaIPwfcTswSaTgl19wiocxbt93kP
0efT8G0CYn6M9wlV/ow4NpYNdxdEJEXTq8KQI0EHEgYKRuSxKJ9CSCS0UviFHmCY9/8Ko48g7/tJ
cYeWs+eXnGWv0mv2FSCGZFJ/SPzavH6htk9Im45hvHoEUlSIimMFWQXaxdT7GDIwKRNh+oJGDCxL
oar5x0qdR4X8C8nzfVr8E0GQMYzcebwesbj5m1BUfPRJPNSCkqcgkYPCuETstSnOwVixmFjNwCTP
QHUMLEYgsejH4l+ICcqSVlrS61czj3Js3uJR8HFjAQ99GjT0853ymhzkO5vkmZmoIsWvOfQy+hgf
uRWKcLwgC80P4Sjgnzz/rI7cQoqclRI+qrQo+SRZBWQ8CyheORd9hH8CD/0a0hwQw2PUg6FgQDvR
r+ag0M0kDn2TcZDExNGniwFY0AcnakB1BMxGikW/Sv5p5VEUtlnA0OP9WMXDi69X0odFVaGQpSno
dJIShOrsoLCGT1QVFFNPRmRgkhdh8kKUbNKjgk/IwRRmoLu1UweKtIGafyL75OTzUkXnVXGsOAe9
4udEcS6qCuUcJH8adqQoBwtzg7SbkweQGhESHfdSALWHQRfmoCNy/RdW6r9AUf5Jus8rN7YeGak0
8HNrybD0FZ/k0XhliS+fBgeDoaBGx6c0waSAgxq5QZ6DEgOTJTS/RQBU92OKfSCFXXBa2o+Ol5K6
iAr5J+g+H6/BPPRvAbwrpg55HvpkNlmd85I4iG0KqUkojP1Qpwfl+WnlcA+AMCp4LaIV5kW4wIBo
5QDxZ2TdR10Uui4/4/dT/Vc06yfXfUqFJpb2do+zXQGU01kUQpk+lPuGBfZY0Qkf6goFtcS4cE6J
wEFVVzsIMa/ykHwlZCgl/0KxGERtgSX4unt27g4z3d0Ms3N39+4eVNT3d28OBjTypLIz5B0+ioES
lJ4eX08Q5BbCObh5fL47e4JOt8/t9uG7+H1tHlIKynRhoTUJbr7//m6gILY2xNwnpajFEena+elY
YTwi6kCVCMdVMUhU9KFV/CMMZLo7FkFZ3LV78aKNvUvh4dKedXC8dFFrsLB/nDceIvk8KupRhedb
DBVc31O3aOn9Kxct3rX4UqitrmfRouD9ixf58Ccu/cr9TrcWDz2SLvSrOEjUSSfUAJW1B6HR/lDP
UmhsKNDzla/sDDHS2KNujRV8CuKRAV6EwWtJIANFsxxVxyAC/1Q+oNgD0t1x6aLFiy5d/MriS/3M
pYuWL1rUvQ5eWbzYE1TCJycfr/u0DIbb2QOILb700vuXXrq4ZwVUDJXDK4DjCgBx92J4trgmuKaY
NpRzkEbIMh529mBli9t3L7300qU9PUvh4A/shlpDAgXJhIgCX0bLEg/0iFY4UZISguPHehKFw3g1
Y2Bh+Fp3F5zjuku/ggAG4cxX+MMdl35lxdLlgcK8gU8Rummxz+NxuQCmXbtWLA1KAN6/e9GlweWX
Lm67dDEAuLTu+pUb3WrLrGChyHOVBHug7ld27/bvRqnZzQOIlyUgU4MQFUeKxcRyCAUGDlAdKDAw
oT2MTcW/CN+HziADoSxaAWe2bufyRfAQGIivBDU1oAI4RchLdZ7b5Q4uWnT/is27EMD7VxIAoSz2
wXkuvnTltsXkWY+TftqtwULJHlMWShT0IQPhL9iKpF65GwFch2j2dHaKXXXoDRaLiRVasEcuwkmZ
CKsNiIYL3S1NnenuBAV16VceBgADKxd3AxGXdsNZ9+zu1sgbeHn/xVOEflSEkXJLv+IGyr1SRwBc
uujSjbffD3K8qAeOzl27dslRL2ChZI95SRYh7MSrsBhpvAi1ztJLl7/ycA+y8pWH+YgkQi1xYUwc
K4iJBQCJFR7QBFCIQQpzgKyYgUERfmsp0YGBlcCNRZe2eS5d9JVFi5bf31mIn5d3mwt0n1sszuD1
8P1LF7k3g7G49NIVIL67oMbNbqh96R0ExkWLAWfeRJNDYZAiY6FflGQfEeEehCwIPAcGQl018ANf
WfSVjm6egzjwKFwsJpYzsFtk4IDMiPSoGBjViEHCPP/4SeaLl/Z0w1VdurizB0wI2Mt1aEVlAAoZ
U8I/4jZrko8XSkCwDiByur3L4TLU+YKLFzs3L/3KCjDOX4H3ln4FAURRl0mwFgs9Cp+Qx3Dz4sXB
Dr9nMVqQxQH8gUVLd2Nzv9Ih9baH1blB0RD3yrVgz2NLRBFOCiL8aFQVg8QKBTjCditSCLt3MsHd
u7t6dgeDPbt37+4JBHbvfvjhh7s15FcI25S6jyInkdB1x65dPXjXs2vXHS7X/T1u5+Zdt8ODXU7y
HhS3rIgVyFjI2xJeEUoc7AQLAg7N7h6Q5t2B7t2vvPLKzq7dD4MIh0PikAUcPBjRGrOl1IICA+NJ
6sZQq9Jd4APOEQNTL74LwpDOLsbfCdFvR2dHZ8Df0eHxdPhV/KMWxKPSfW6BezIhdjvbnG3AMFeb
s9WJz1xup91FXsYX29pa21TwFfJQZY9FDnZ0oEsIjQx2dgQDndBcP9PV0dXVFVLMNS7Iy8T4oauy
eITqwARloKYIF4lBWMUEBin/HAxojVQT+ccnXjyqZLNbVRA4Wbntttsc37kN713KovyWioLUvqs4
6FOOKRQTXOqAWDMvwxb2j8gZSHqLAcAlIgNjcgCLxcDK0UN8WkYJYSH/iqk+OYQ8ER0OD5Cjv6uL
/5TTpfUxt6QNF8JBco8TnBheiEKK3Iw8N6h2p5XxSPejMgBRhJGSj/YUphHUOZhudRaGpMn9Xoet
uamp2Wb3+H2MP9Dpm59/Beyj3OK55wDwHN/CTvdrLFZrg83pAtvrBDVIP+FW85DqgeIclAjIgD22
20hjnR6/Yr6i5A0WrhCg6h/pJkYEe+AoA+NRfKG7sCOzWAwim5bqbrKYzCaTadmyZXA0WxqdiFwn
H8Fp88+thtAle+RyuLq6vnXDny9ZciWWWrI5pMnS6AB16HKKwK1R8VDJQnVcgo2BNvmcjRbaWBM2
1mxpcQUKc4OqmFijfwQYuEQGIA2OH+1W+oCFMYgwClXqhXM1WkzygrtMmExWh+9ODOlF/nmU/FMZ
DpFSgI4LZLfLeSMPHpQlBEACIlwbpCEBUYOHchYWcnAjYOiwmk3QwGWKJlsaXSoAI9LQy26ZQy2X
4W7itZAFaEoS2FOnBFAaSq70YBS9IHDlnFZyHS3WFpsLZMzttDVaLaa6OuCLDaDbyHt/ytDDrZZg
l1yInY6OjhspekuWXHfDjTfWNjdDpbgfIRRTgxMRlPFQoQ/lulAWG3tJW3w2vmnWRhvmc1xOe7OV
Xn6Lk6ETuoWYuEj/iOQLdj+6BHMHohEhnrUAYFEfMKLkn8cKomu2NHsCQTGLCkGwG0hZZ6qzOH2d
YvCmCjzk7HPzeo8i43B21RL4lny1tvm74GFs6ID32sGmNFtMBMImpwNJSD5NvuuWwCwMTWj3J945
LdAooJvH72eCfBcJEwp4mohIWz0qLTiPL9hDjAju+SuIMMg0D2AxH7BbHoNAaYEfNls9ISYUFCcb
+eiUDYcVlYzVJ3ZZeLza2s8l3DkF+jmuIfDd+J2ujnYHKQAVubldDQRCCxFj8nFRgl2FmtArxcZw
57eaQLdYncRJ8Elp6uCdDOO24pm0iIlVpruYLyhzYygDsZOzhPQk9chFeE7+8QLsR/rBdQvyPiAZ
c+8Tx+E6LcuAhC515OFW8o+yx0X0Gv47ur61hMDn6XJS7ISbk9y7mhBCk83poBR0Otc4BeOtxUFe
D3q8bqAfCKpshH+A9wdxQBSVJatfGkI9ly8oujEQuQ2gEcFNz8GNWbJkTgCVMUh3J1hes5PhJ44H
8UUQDSh3+tGHgUtuA4Vjcvg8XrUIy4WXaD6KAcEPtd+SGxxdPPUwPwP3buwXwRcAQiuScKWb5yBi
t0alCxXWmPy2z4FtafaDNOPVJb4rrqQS7t4cvBNn2IE2BxJaPN2qsQoFqVWRgyIDk4SBJDSRRFgj
jy/2AxP6sW74PStZSQMQ7GY8jqZ6a1ubtaHR5gZE0eh5/GvMIDU2f3Hvz0Vllyo0RKjrBqTftyh8
8GZzg8Viqa+Hg7UZPk8QdNqQhI1uB6WgiyDplitCpR6EH/fbltXVWdx+gM/rg+Z5wNRhaxsbbT6G
BbcVXUFghMmMK2jO5QtK8+gAwCXgNwsAogiLDCyWBxQHcjCsB9VuGKelBRjW52is7+RC3xsZ6Qxw
XqvV5mbwWoNLbTHWGe1+7ciDsk8gH2II/AP8/ry5g8Jns1oszoH29qEHnO1xp8XcYCNsdDhdFglB
SkRBF7o09KDb47cbAb9ObJLXz0C92NpObqQzxHU2Njq8LBO4E04l3Agn5WFlIV23xuh9wZ1GBlIA
42oAxbEIRfpBwkzEC8a3CcHzM90bm5qSg5H+0Uho+/ZQJNsfSSatVlcQ7cdGr7WubpnDpxG2kaDX
zROIJyDB76ug/Jx2h7vZYmH7/cxgqP3mm9tDQ4y/n7VYmt1Esh2IYLOcg6ALi3LQ5wD+WYky9oG9
aEgmI/3ZSCgWC0VyMWhtY5O3myHDPprgtHwSgsV8wVhcASAvwoSS3cq+YA0fkFhgP8hvI+IXCIdt
/kDf4MiGUCjUhTo5FNrAJSOd65v8AaJ8rBBCOL1uzfDNSflH4XM2d3wL8LsGxNdp96yxtrlCbLLd
2+5dumjR0vXeds9AX6i9zep02xFCMyLolHEQWbhGbo2lXI9zWZ3RStz4gK/J648kOWwtWhC42zCS
vDfU2cxEyPIfjeCUBcTUYDFfUBLhboGB8UIRLphNI/qADAPec2M4EGL8rLepc2oE2hEK+Ds7v9cJ
pQufjOQ9VlcA2+8HspgKEi8u4ZxF/ed0rHGC/fjzDofdYfc0W9qyA55Ob3t7uwsBhHskUDLbBk4n
IugCPWiiHo6T56FrDbXGkkfICzJ81LIRvx50WdsnOD9e604/aa0fWxvKTnU2+lh/iAmiFFsZacSW
1jgFtQgPxHkjQhGNKcbzavSDQO021H9oPlhPZyQW6Yc2QIM6O73eTr5RfRE24nEGSD84kMXqdbsV
1ld0/Jxiae76KtgPgp+72R4I+UNexK+NAAifa2/3euDFQFuT24ZSjLA4HdL3nYI9lnuEbo/LC1bb
vHEj8s/p2hphIl0hbGpnhwcP/g3Q2ti9sf5OD4uzZMPgztjoSpiFvmBUHs6JEksZKBdhzTyg4ANC
3T6z2Yz219/tastn79mKF7SzkxfSDq+Xtooba3TcCafgdUIMZve45BqQBrFOkX3ooXTciPa3w+6w
uRutI0lvJ47xaHPa7Qjgf7E525xAws7OJGdtIFJsAyFu4n1FSRdSwy6L8nx2CKHJyBC/vWmUA+mA
xno9dOiIt4OKzJZINm9HBIl2Mnt5j7rAF5SPlJGscDEAoxp5QEz4hcFtbwMCBlhv20B/cuuWELLP
0+4CvrTjoJZ2aNSGUCwSa3EyONKgESjgkU7KJbl+En0cjnYQ4Bu6mkF+bdaIP9LhhVC1zW5vIQDa
bTaAsB1qjgS2Wpu8NocN/UGT6GLL7LE8PeNye0EAGkEHuxmnDZoEuq/T2+Fx0da2r/d4EMEtkeS9
A21eFmgRdhL3gtHyBaU+YhUDE3IAJR86qukDsuBxWjEFzXoDj8ciWxnUfh5UVs62NpA0bBm5rExk
zOMIQtM34jlsdKkUoMg/9O3szYSA33XYbJ5m52gArghcjDbAbaUNAbStbLHZgYNQc2cg62ry2EDU
QYitTmJSHEoOihQE3uPV88HDoKNjLIK6hjQWf76tjYAIOge035ZIbCrkjWJEYDWbXUJQp/QFhT5i
Eo2IACYKGRiNzZHIxx/wQ/QbZppiP05GIiGKH7TH3trW2uZoc0K7SKNiWdbqhcZ7HGhHCvSfAB/h
nx0tyI1dzXan0xIajHgJfjZbS2NjEwLYVN9oa7K3kfONpEIW8KZtjiYQTl6CRQwLOGiCz4D28Hmt
kQzw73sovqAZ+NY60Tp1dqIQJ3OxJiYcCIT9ZrNFRsFuVR/xfAwslofhBxMxrMtsamQhgIzaQ8lo
5B68ph6eLVjsrU5E0OvfEGLCMX9jEM4C/Gljs8cl6j+nxD8HDXEpAZ12m91jbd8aIFW22VpaILxp
oAA2Nba0ALrtoAb9EZfVY7fb0BI3rLHTKgiCEgfpjxECWggBG/2xrQwjNtZua4HGtrYhhB0dgCAo
u2TIzqJmAl/GI66a113EDsfkDEyodaCGDRZjECCgFwQ4vDHwZDxCCAjXlODXDCcMrWpDBNfDZWUi
9056HH6322urM1o8JGsgk2CnkCAgEowE7Gi2u5pdowxyGjhia2pqrLdaAcDFVqu1sQkRBMKAlR9z
Nblsdkcj0YJ2kYVSjoZakjUuj9lYh5fOd5tnMsIyoQ1EftuwtS2kta3AatCDgdDWSCw2HfJ3g3Pm
MZsbhMHnEW07HIvHiwEoxMEFUQjvAwYsqAEDQbYpnAUB3goAekiTWkDcQOCaEEEXCgY0JZYJWf1I
PeCKk0fPLbMdlDoIwLeWXLmk2WGzuy2dyTChCXCE4HfLYgAQ7hvrG1vsoLdA4iLJTovHDs7Mslpj
M5/xcjhFTSjYYvh3EPvldgesoXSMQWmhygbqboLWAgtBYKgQR0CII00sRvcWkzkgZLZYDTscU+tA
BYBz5WGICTE7woHgfX47Bx+6JxQgbcIW1Tc2wlk2gbYHZQVXFWV4a6zJ0elyecBiWj1Owf46ZRCS
0oxJhK9uaLY5m8ECE6UKGrAF8bNYEECLxWqtb1wJpwsSBzY+Ym1yNtsdllowIzaHkDV0kCSXpAed
9HddLp+jKcZsRQA9aOtsyO3GBmhtC17udk8HXO1IpJ9Ntvm6QQu2ms1OIS2jaYcRQt6NUQNYpC9E
NCGoILxgeFknl43FiAR3AICtSBc4RzhLRBDsG15VZmuESzYFQJXbQYbdmLlT6D8Hj59NkGCb2xpP
wml6PSDApEYRQAtU3dhkB18GNdaOmNUNZoTIsN2m4KDMH3S6QfnaAUl/0xCH0kK1TRvPbbwmTbY2
EGJvpx/MSH8syznRGYRIv7FbsMMaY7WIM12cgZo2WOzLtJosZKcFW3Y0BvQOUba0tbTQJlnhLImy
RxlmmMgI1+BHGVpmXAbgyfSfQ6QfnnwzSPCtjmaH0zKQIkoBpYwSUATQCuwGGW7vAAufGrC4HODK
GGuNNodUDV8vz0FAEn4WftzrtXIAINO1wUuNO8GPkBqkuM1JAAQGDoxlm1kMVc1wkopVFTSUoOj2
AYDx+URYiuL8FpJFYL22ZCzWTxiIBtMOChDPlip7AiASZSuYtkaHz73GA1RwEABlwisC2Nz+LbDB
65ptrkYrGyJVihJslgGIOqsNr0wgxFqbXM02uwmVoN0h6kGHXA86UQUC8d0+R30Mt67bQKRFICBW
2SAA2AkMZGOxlN0bCQaZekkJFrXDIgPjKhHWsMFh0QaDhTI1hcGJdkY4wJq3Ie1trRKAhCeEgQhg
JBlo8lMl2ExTpy6l+iMAohPz1a7mZnBPeACJD0gBRDdGBLCVBzDqtbqam1EJNogAChzk9eAap7uZ
qkB/sz/BRsCJ4RkoAWhtkgEYjQ1w97hYUILN4MiQlEKkqB1WiHA8JgewwAZHWDEPA16g2R6G9tty
ExKAhC6osJZbqRIk3hWIMDAwN2z1u123ozYHShTqP+LEdF0HYVxHc7PbOsiRYAsuiY1XgRbT9deb
eACJxvKAvIW4JCjBZswLWhySEAsc5HOEbmpD3H4rlwUVCF6gV9DXVN/U17eQxqLLcA/owNjEXhvY
4bAdrAgfjETUORkhHg6LDIypRLh4XwgAaMNrE2SiTXFkIBvBPMJ6r6vNDm0CE4I6EOUMgxFiRNhY
BBwZp7uJmmGXBv/QCH+V2BCHxxKKhHjHyMaTGjiI/0S/AoBODwEwErJ4HM12q7HW4rTLKOgQ3CP8
KeR9E9hiv3VrHFeVA5cBana57PZm0tp65DTGN1glABgf4LYTRwbkzM5Ky/NoxcMKES4EUCXCYl8c
BTAA9/FUIta3tavjuytvXrl8+dKly/GqNhAxs/MxF3jSkUgMwjk3FSa3Q5N/YIS7rrnyytr2ZodL
ANADniUASK0IKRQ/uDTgc3RBzSGzE4xOAwJok+Mn46DDTRWHG8K4eIyFxq77y5XQWGitGQFsqCc1
toluTHwgmWxhwwRAG6s9d0SMh7UBDGuPSRUHtLHNJhN4MWHGmR9YunQxLYvIVJHl9sYm8KNX2lpa
0TPoAD8QVGAkOdLs8TrdNspADf4hgB1/fuUSBNDWkAJ3l/cDV1HDLsCH9t3WJgAYH2y0O5ptCCCK
sJKDvCVxoOmyuZ1eT0u2X2jtIr616Ec3EQEmjnRXKML2xwYyo+0QD6MfY5MPWS2Ih+WhnJKBWnGw
0BeCSqFt+fJOAuC+mxcpy3I7BkfYJNSAXt4Ix1IZm48CaHE7CvlHVCACSBhobyQAUr1qF1WV4B8R
3eDx+jHG4RoAQDsBsFkpw2J+0OleUWdudTm9G5v2areWxp1wSfzEhsSSI6NkiIdXYCBTsEQZb4eL
irAGgN2iE8MEBm788z9fvRVEuGXo5sVSc+DKLl1px/C8xU74145twq1rQU+CESE60OKR0ldyAoIO
3IA6EAB0WxiaHwNPmkQ3xDShtreSKBEJCACGwMFk4Ho0O6w8AzU56OiC1n6r0+n2WWNyAElrIRaG
H0CHy9WBSXSQ4FgymRqw8TpQwcACOxwrzsCoxqBosS/ENwDm8sYBPxiR5ODNoPhuJqX1L8G4OVvt
bfZWHj/wC4AmEdzGjbUGKYBWoR9SASCePjUi3wUrbGH6w4yUn6AcrG+oh7CrsbmljRCQ1gwA2ppt
AKAZGOhQcdDBdxJga7sc7qC1fzu0dimov5tXrlzZ+pfg+WNrMfdG0ll+EBYkYJIbaIkDgC6egULf
SGE8PAeAKgbKbTAycMmVNwz4mJgtv58bSiUS34+GNwfwfF1trjYqOYhfx4YQEhAcg/zwLQhgg9F4
i9sh5V9k/AOb2HEDujG32jwWiBjC2EHFZ8hIyN/Iq6tWih8hYDpl8dia7ZZaSYRV7iAyEKtFABvS
+WQi+v3v9/w1E/ieh8TDzjZqakhGFQQYhAVMyNSY/W8BQCdY4bB8sCAbkXVv0q0L5gKQLRKHMEEE
8DoAkHVHMslkMtbPbt2KOY4OT7vHhUlpkqHsoIYSCRjjuppBhFGdN7ocBfRzQCBrszevQ0d6w602
9y0dceJuEC1IONjc1NIE/82gG1pp1IoEjMS91A+sNVqBiA5NDpJ+5q8CgIHmAEfiJqaLz0hj3wOO
+cKY3dfZtWUrXuuBJJe914V+IPgaLvmY6QiPXbdslEx44SIsDSgK3PftJUuuug8iKX9bdjCZHMB8
AkGQ9gEBeAAfJmIIfpiZ4JqcqAPRHrocKgGm/LPbaCjXDiLcYE0ggNQQu5x84s62qkVMklHdGhmw
Nrqbm20mg7HRDgzU5KDDg0myjtvc/jVNACAiuJVP6pO2ElXj9XdBjZG+fiQgl3X4WXBzrSazXz7c
MqJYY5COUJhLBxbuwSoOafNBk3xMgI3YxyZkCGJPFzjU69s7PTh1IESCkP5YfCCbtaIRhqjeRO2j
woTAeQN7QBQxmfAtGzqCKMOEgph6d7pAV7W2thLTBAC6SacpXBuOs7idzc3NRoiFAUe7Bgfxp7Ba
MP0bfY0jozH0+wmC0FiP17ve413f6cXGhraG2f7oABBwMm9jI0HMeVoU41UVE2/4hJbAwJgWgFGN
MYF0OHT/NVcuWd0fCEc9oz/muEQS4znkTFdoA3YRAnobsL8fPECWCEVusAlUoIt6MYUSTAhoo37M
jd+91e6xbk9FeCH2orJqR22F80YAPs/6Tj/gF7gnwnIxK6jAZmutweQAAG2FHIRfus3RAQDWdjg8
wSYuk4iLCH7ve9hQ0ocNDQcDDAKM+HH5jCvOBIMdZhw3IIxXZakbo7bDRUS4IBeoHBPtG0C9jFYk
0J7luBSoQYJgOBTagEM7ujbgqIktDMVv+/YBzuZCG4JB6RpHIf/4jhRiRb763Vub3U1NAxES9yOC
Xtp/Bv/tru+Ca+RF/gW2wAcGGpvczU0OakMAPw0OOngr8tUuuzvotHEDAxRB1BDQ2g1d/s6uLmjt
PehsRSEIGeS4bHsgyvgZmwm8mIA0XpVAqOZgcQZq5QLFCSH9q+GiBvxB5vu2ZH6ERxCUS+SecIgW
BkNgil+CG723gcFIzmSsIypQ6QEicWyIYXMrSemvarZDNMzFMfXE6ypUVmQVBVSumHkH/CIxjkTC
RIIbUYRtEgflWtDRgdWCQ+1lGtixwYG/xbPDrMJWhrb1HiZyD4abyL9BbmRiu603HAxJKlA7HFYy
MDaPDhRWZ+PnhAT7oEk39vuYeOCe5ziOw4V6KAkBQ2hOeGsEAzhiPxLJ1HSnm/GQOMTkdhTKL3IH
JBEK6VZf12B3N7fliVJAS0L6wDvWt69f74FH2B8Xog7HhKvZbWtqbuAlmGhBwkF1VEwy3V0gw27/
NN/UfrJJ9FaIpqG18ABVNRpgjhv5WSgQp3GIFUf+MHMMdCsKYGEiIaKYl+QbANfgmn5fMBx3xEZx
M4hkcjvq5/6+CIEOFQqoZKgWGjwcaSQENGP/o0MhwHZB/yEBm2/9LunWbMCETFcSd2FHBLHL3ge6
EJCD+84A9tZvJf2PViBgY7PJYLDYEX5Si91uK6AgyvAScGS8TGMELjYR4/4ogRBby0bujd4bw93j
cEeVsVhbPAwSbDWZnOIebEVjkQUCKB+TRWc23LFkyZJvAQVZ1sZNZQkH0RgDhveSxvXHQHpjA/Ed
SS4/2OgPUAIuUyXxET7CP6ICobQiV9ob7E6HJZbejicYomPQyHjm7/n9CF8ICBMZyMQsDre9CUwI
scGCDNvsCi1IQu41YIevrAUK+v2NyTy2Fa82sLA/ci80M9oXi/1tLLkDHJg92am0jWUBP68JbHBQ
OW9EIxZRABiTZWNU+EWUDAyiGVmyZKsvyMT9oecyZDNYUITb4wS3GD0O4Azu1J79nWsYH9GARqtL
gR8ZHWS3C+ghBZErIJZ2d5MzD2cIxh9JCCwM4R4hiB6orjAazLyryW1vbmo2GmotcEcRpBxUUtBB
xwwv6XC4fYyz88nUYJJnId/OGCpqaCnYj3TmuZA/zvAEDAdUE2+K6cDYvEZEPbUrEPItWXIlasFw
vLMzn85SRZhM7kgADwd2gPIj6CUzXMbpYnwep6eBDOVzqk0Ijx+PYDNy5avfbbA5PI0tyVgSLROd
C8jbJmYruJZ9/fCWbZXHYWuwWQwGYxPPQEJCaomVMoyuIIZzXh/jaocmkaYihPHt0NAdCSAf7gXC
jWXynZ1EgJ1IwEBAzcC5AcRBgZSBhbnAbtXUTNSCS5Z8O4IIerwHp+iOxIPibsbkAbwwMeVyMn6f
y2XHAc1OhyoLQ/knwdfQjuN7v+VscDg8DbbRkVisrw+NyVZSIlu34v6O/f2xzFhLg8fhaGwCC2Kw
8gQk+DXzFJT7gs7mDWTUXOdtXn/Q2b4/PwRXe5A2kjR0IDWI+85zUwe9nfEI4w/4zCaTR9CAQVks
oghFZKGcSoQLVyhiVVNbQ+hMX7lkK1ykCEjx6I8zGR5Duox8KglNSnNZrtPF+D1UgC1uh9qHASeG
CjAPYVPDd3GA5a3NjXanp9kZIyTsi4iFjfTF+kE1bHc0A35NjeDC1JpsjQL+PAfVviBctA1/jkLs
cvsCYVcnNGuE4wYRQ7InA0fQy2ZGR0OAXzjoZyymZcSJDioBDHerY7nNRY0Iq5HOl83OhDDNuwQt
cSCICDrjh6a4zAinLJMH+5u8jN/rIRbY5FpTEIXYZQaEIrjqFpwiAgGaw+FttobyWaKp+vtxk3o8
gNbK5kPW5tsdaIHrRAsi2RGbli/oRiG+psvl9vvDnqb+gxN7lE0dyXBTz8btfpDfoD8ICtASCMjW
qxV2siroHP54ACo46O9bDWrwuq3+YJiJR5yB5Fh+ihtJ8+3huMfHRmOdNj/IL80iGG1udRSs5h8R
Yhwgc+WftzY2gRQ7rM5IksvEZGUkxUWcVgfyr6HJVGuota5qkiPYbCv0BYk3XYtj1zuct/v93QGb
fyA7NiGil05zU/l8coMzEsOpNwErThUJBFT7+pG+OfXMObUOpABu1o5DlBP8A75+zGpt9eEPsXG/
rX0kn8/vz46MjY5k9+fHxri2Jg/L+HweCMNov44yD4g+IHGhbXIONd+CavCrtgbwBm1OT5OlKc7t
GcwmY6lULJkd4lLxRkuTxwlfa2i41VQL+K1SfB1rtNsLAaRZrQ6Xy+PzB1lPk5MbGx17UmhtPj/i
svnjOCAh4A80UQUYKpxArOwXiRVzYzYX9ocULJAQDAbAkFzXj7PAg6FwdywWcLY6o/lBbmqSG8xG
2mx2LwvqxEvmwLmtDW5HQUeS4AMqEGi85bs3fHVdY0NDY4PN5nB7mq2Wxs5kJJZO90WS/kYyWQmY
29DUABibLM0NSvyEeERpRej8p+u6cLK7GyxJJOK1N7ZFRmlrx/qdNmcgFu0GzRTAtQCaHQyu0hgs
WEdB3S+i1IEyI6LqD9FYIxWnOPq29vF7+uC0uWiM9bsgknW5WlqanZ1gd0K4zA2OkMLpLxqJfN6F
blaWVQ2trQgfAkQgdDVjp1xjI5nqhVP+4Su3wicwRY0GuKm5UA2qdSB2z3V0OOnoTsCIAZ/E62xq
bILW2ppd/micxYFEgU66xBu/s1oBBQtikQIGhnkAWY1BHYoFOsjinrKFvfDnIn/DxkAMNkcgFOnG
eXw+t8dJpxPeRjszNX1AZWlqItiRQ0NDE9DJuQbnRuC0L49njdMOX2jgy60NBEQVB9W+IJmfiD3E
jtv4uWAepBlEUdF+oFakNxZFhz0YlO9ZFwwo1jzXnIAtBzAmB3Czemx+pHCBDn56q2xhjmBI+CEy
CzIA7BOncwkTuRQmxK4J4CpEsLFBLESv8VNeHSTrQF9HIYcP3gqcb1IxEMdoFnQu8VOzhbkjXj8x
swx4uMREhIJklq6w4x/uSVcgwOFwwdZV4QWIcESezpctEcMvMCvt30h4CDCGAgQ9YUqNy+3SGkxk
5xlYQMBVjXIArVYAirfTMu5RCBsbbm3EVULUWtCmsMPyuWCyOe0dSEPco41wT1o9WdhLSLEOiijC
kY8PoGJcllKEZQCqFkVVTOuSDehVCLAyCqH4AR5y/hWUWxTPUA+qroDgCzoKutkVS1MIKwH4+eVE
1CutBgNFdCCrKcLR2Fw6kGU1jHBQubqstDKg1qxgLRPCp1HVFGzEcbcLLMhBcKeb1DqwAEAtBsrW
2FKvKVMcwEgRHRidU4TZSOEqRcGgen1eaT1o5bRWl4SfRhxsU/KvGbuAiyNmLcQQrEihFlTFwxoA
iqtR+LzylS47pbV+57TC3UWscEwzFo4ULLMjLc+hXh5VsbCJbFJS4WAEbRsMeDR8jIKmZFVToSOj
zgoKq6QUAujxiks0KhdLLsJAWT5hwTowou1IK3Wgf34AHfMD+HEEWKBgU1OzBoCFMswz0KUEUFjy
179QAIuIcG9xBka62QIGKnSgD9eXEBfXKdCAEgEVcbCWF93Ee4FqmRVHZ6mMCOFgU5OGCNsctkIj
QgZNu1QQauvAeUS4mA7UBpANFxVhSYI9Pg+uUOTVWBZGNidJMRqhwAajCGvZYAIdPZA/JQMJfE0F
DCyww8LkJTQhTreTrkThFhGUlqkVth7R2PVGOf1fw5HWdmPCxUTYHw3j7yID/ybA+qEluOyAi2H8
wXZo5hqn2+WAttodhU6MQ8MGNzU3Km2Io8HRiDSEe3qA0NeqhBjsMFiRAgBthcNkXE6/7zYixGvc
3RsZxI8BR9BFZj97kQGd8E8c2qIAFtGBsXn8wEgRAP2sQWeN11ZWVhrDep0eridj1OmM3XgIuNy+
O7sDvh6f09sddC0wDpHrQKvVUV2pMwF+Jp2uunmZrrIaXqhutlSZ5CzU1oFKV5r2ZfkMlRbGgK0N
QGtdHmdQaO0yxrOR6Y5HmAHGFx6If2wdGJtbBxazwv6wWVdhSuurepvD1Tq/rrrX7aysra2048Hp
8ZqN1UaL3hQ06WuchYOybIVxCDBQ7kY3GypMVTqH1VFZZaow6uBg0BkqHVX6oFWhAxubVxVEw/YC
HejwmHQVxp36qrDVX63bqNOzLtJaBx7cPr/FVGO0VluiFr1Bm4ELcaSLAFhUB64J6uqG4WrWDOlq
DtTooiFjZZjRVeuCTKWxk9VXVFdUVVVaK2t01UGHSgfaNQBsbJYLsNVTpQubKiwNlgpTUFdVaQxW
6XQNuhpdTbVMhG9VxsNNNJmg7h/GeSOuRrfOuLNKp6/eqavZW6Nj74TWBqG1THel0d+rr6ypqNJX
NlUaqmrinV+MDoQrVbksBT8IP2pIGXQMU6vz+XR6ncenMwRYfdWUzsBWmir1RrtLBaCmCK9qlsfB
VndVldtUYWoA+rmrdJVGt64KINTBrdohcbDx1gZlSovPCRboQAfIh5E1VFXDBTXEDTr/nQadzwOt
9fp0tUxcX/WMzpCotFTq67zz6kABwM2fUgcyUZ0l7oofMlRVVT9TrUslTJXdDIgZw1SavKxev1Nn
cFQ22Ksr9QG7elSgtg6UMxBQixorrRutFcZunb4SD7cYqvT6akOV2ypZYUw2NBWkE+yFOtATrDQx
tm4QlarqfdW6nXFobRBaG+6uNN8Z1+vTulpPpb29WlfN4qYZX4AOZBpqK/R2vc6iqzHAodZa7dfV
1Oj8lXhw9FZVpSsNrgpjlaNKF7A5FqADVykAbDaC0qtqrmrW6QwVVjwsc4By1euq9C6FFVHpQHSP
FCLMr5tnMVToG6G1ldW1ldBaS7UPWxvEA+NKVFXlKg3+SqPep9dFvf6F6cDNn0oH+sMmvb6q1qOv
MvgZEOK/MVUzDVVVVsZaVdXgcwZrDd01Jnd1c7WuyuJZkA5UpbIcgF+DpcpirdIZwPjqDA3N1Qa7
Ra9XGpFbZQCiDmy2kxFfKh3o8BqrqqoMDr2uxuMHaxQxVgeF1jYGvN21hpjB4q921ej0DcxC/cDN
n9IPDKdSKdYPDPZ72Th7e7DX649GA24/y/raPe7gnc6gz824mUC31+FcoA5UOHngRDY0uMGfcTTz
B0wJ4ovybALqwCa5DS4Y4UGzqj44Zb+7uzvsdjPdTLuf9fijbMAbiPYGIBBhun39QX8sEI8mwl+U
HxjwYyyO67Jh+tnj87q8XpeL3/4IHWm3w+0mC5oUZGOKOdKqWBjzqdZbyLRecriFhiQNKjdGqQNt
zZp+oAtXVnC5yJpwaxxrPG4XLqAK7rTLjdlUPBG/H07C7/Uv2A/c/Kl0oGK5bXGTLo9GMsFZ4EgL
+dSChHRhKHcLHxLfQu+sGsmEVRrZGJs6m4ABpVvawcAtpmPUsbB/rlj4k/iB4fACAJTygV6NZExB
LMwnE5oL3RitUPgWmkq4xaqVjQHVKVGwSSuUo+uhSGv+SjuQ0B3plLtXzR0LRz6BHxgJz5/OklGw
eD5wvmTCKs18qiwFc4tGNoaGcqpYWJg5Z5d3bLokAN2yXIwsH+gTCPhJdWCRhCq7MAZ6vZ86H9ik
mQ+UJhtqpaSbNfOBxfpEVBLs+UzygaIO1GYgu8CEqnceEVZNMLRpJARXNTZ8vIwqscGaCVWbRp+I
UyOh6vGqN6D7JPnAOUV4jj4Rf/E+EQ0J1gBQTUBlOmHe3hFM6Tc3afaJ2AsB1EjpezaKG4zzfSKB
uRk4d59IkX7hyAJ1oCIn7Zb1C6t1YJGBHU1UhhsX0qMpqUCqPT9+p5JbO6UfmJuBn6hPhF2ACPsK
rLBGv7DKjdEyxI1NjR+jS4naYM1Ugt3uWEivnGCFF9atyc7TJ1IIYPd9ih6RAN34NnCnaEL4jDQ4
ohv59fKFHX7aqb5Zw4+MIc6EOBULHelmwQpTR65J6FZvVAjqLVpMtCodadGQNNFYRDHQV1pc8DZ+
rWlcI7SdbybdIItsU0A37/DxG8EiiHSUb0C2FXskfF/kY3Ws/20/FrafzqnYeh8ZqQxHZisd+90V
6uKLv0vY9Kmjc2MHlI2eDo9no7RbK04v/S6u2t6+hleJbc621lZbq40vdLylbVXLqpX8BOFVjUUK
vrGy0bbSpioOqK211dkqW1UVfpOflSn2+Hd4OkjBKZG0QOuxMF1kJgCOZocT3LpVGJtN5w2REbKI
xnxDO8TxgSDud2D5qzv+SlFukx5+hxYH/Enl2/zdt799K95uhX9ZuYUe4A/Ltz7zcsu3sF7+d/gj
X0h7aKvEVmoUjfOEAjDQsvCxMWH2jmuWXLXkP4uiXBOcb3ibXIR50Itw8Dt/pXH9pCtL2IcXXIuB
t/Ic/NZnSsJbaMG6v63mn0BAysDiBPyOeI63zcFAMsp8/vGBvNSTyXlUB95H9ALVgWTmckitA3Ee
LlUyqAUFHfhdqgXbUS21C/pJ0IEOUQNiWWlbtbKYHhSergRVSVbwlGlQJ+i/1tY2UfutIT9Ffxh+
X9KBG9U6kPHzmpzOhgpJGvC+rcL0P4UOpJvdFh0jLYVy4MLch+ksRmaHcegcv3tIQLLCPrTCPg9v
h6kVJoN70Ym5TVgqVWmHSTRs4zuU+OFtzbc2NRZ2r2sEcegE4vjAVQpPULTBdpkN5ocI3uaUFjkX
rTAJRYgNpmOLfPwQS9zMno4RDMjHqMrCuTknG84zT4SHUB4N++bKx0gD3LRyggXxCGAC2DQWi0nw
5VvRAywYXFnYJywt0e0Ul6UVkgn8Ri3qoUV0g5ZQwQjfSKRg8Z3NC53uGp5/hKC4e5xWLOJ2ag8R
1MoooFe4qunWplsbG9VRSSN1nnFMW+OtTcoApEgcLHOjVbtWCYHIgnMxqiG+UXGeiNZUL61h5gtK
qSqSqu6CYb6qAUZzcHAVcPBWabi5bOR5A75RyD/5VK+CTIxMeBcwNovEISFxcq841UsxVw4nRBef
bKjaxGHB+RjVKFX5ACOtFYv4Yb4FHMTB5kSKG3nGNUoPIVy+lYRvqzTSCDginY9B7IoloArG9ypz
MdoABtXTXdWTDTcvaM2EiEavSLGctLB78MdkYAEFsX8E/hqaKHAkb0WnhmD+BZOohYOj+SkOmsN7
nbJ0vjwf7RVGp/oWkEooEGG1FeZXZAyzMToTjCKOxA2zTIRqggBPa/IXxJ/zBdB8oRXzkCHbHn4H
KjfZvGGNh6hAt4Os/emQzXi1O5odOIyv2U6TyLYm2RgPHj9+ItKtzU23NuPtVvICvLyKonirkMmm
5tzezC9CJkvEOBxEfp1kD0kXjx7dKeh2H8kk4HgsPAHMZZF8fhD9jBBzJ51XGabrnjC4HQ27lUcv
AgRkY/33C+tu91IGxopY4Ujxcfp+gYM+WUamOAOVHMQln5Tz5VaJyX3+CALb1LCqARCDWwOiBjg2
Ckn8JjpsEEFtQA5am+xwHRxkOkSzwylbBq9wgDmfjSYb7fj4eRq4Exlu+kU00524RRlu+4XzsgiM
8qVjPs6qHZGCqTboxSCENHHB859AqN4A0q2AkOwmhRsX4n40cF5tbU5cQA2XtRf+6RQ6OlwVLMmq
VTyONN3avApKk9QP3JveuXM42NjgTsVtDTYbxzTbE77m8PDwQ7mgaEOUJkQaok9tCNsbu8/X6WfD
fj/L+gMx3Do9EI0ndiYYZiCVSMWZcDKVSrDhwr2BFuwHUiOC7hCZBRrwe8n16qQ7tJEtF71+v9dX
kNZXJfYBtfZ2V3tb+/r16wG7tWvb1q5tbWlZ29a2dv1aXEm+DUpLEy40Zm9p5jvb4G7VKgU/Zcmr
yvLy8surfN3LKio9AZu1XB9uqKjprYJXy6sDzQ756vqaJsTrbzZUVxuBarV1IabOyNgNBkONJWqC
OwPjxCdG1gV3xnCUCX+8dWOiKgDBi/H7Pdhx7nTZbU6y4Iujje/ftYuj3RVpfcX2e0BAV7sLYGoF
3NauXbGitWXFivq19fWt9fi8paWlfkV9PbnVA4b2pgaBh+AaQhAHeg/XF5W8F3hQWgKl7J/KSkpL
SvVxQ0lJg7WkbIa8Wp5ulAtwIYAQhvg8YWN5RUW5LsBW6HpjuoqU8fLyivLqdOXlFeUVYVM5PNEl
yV2lH9yY+6S5HwoAo/OunUUY6L2NX+kYFzs2m+nCsLi+rtlibXS4+Wk/ym1IFbNtgH6AUj2CRspN
YlG/ABDam5oKCFfQEW9tLikdaqgtKY01l5aOA4BlqZLLT5SWDPdGBRfGIetOckkdcvyem4yx3PiQ
vtwFAMajCGC5KcUy8crKYTAU8GQoFo6byi0HjJfXJhn5TC8s/XOIsGozL+RfZ2sjbq1aV2c01BrE
YiQHk9lq88jT+motiALsWu9qlaNWpBgpgkDBVbLepsKZrfi6gykpPdBdUVLtHi8raTaUlJVUEwaW
lpYafDZhLV/XGo0wjihABLCisrwqylTqeimAekONNVVZYaipjS4rr9RVGrLG8qpqXUVTf1i1YsLH
WTsL8PO1Wc1Gi7+eLDQCHDTUmJdbG0w1BuCfyWC0WF0en9ermiwim6+0xrXeu5bA10qBok9EQOkD
g/AQKCifTb2qWbt4S0r3+itLqqIvAoC1JXpADgEsKyszem2F3XFu5ebXBEC9oarCFK/QpVIEwIrK
itohXXllhS5qAuT0xrSpvLKyzDSk1oGxoqu3Fa5giQLsaTQbl5WXllUbKkuxVJK7smq8KzMa6qx2
fh9knoEqVwb8QG9bC0Kju6IGaHtTTeUVNTfVXIFFd1Pl4puu0BnxLR19AShotzfPX3zAQKujpNRR
BUgaSqqqQfkBgKzPaeFnuirTCIr5IQTAy43xurLqnK7cDngB24xxJgAiPMQwKMJJ1o8inAV85bFw
dG4jUuDHIIDOemML0c5VZSVEddO7GnJXajJYGt0+cSNkDTsCTPgvhGWXXXbFTTU3XXEZlEoDHi+7
wnjZFWsvu8xovOwy+voVLSjDtlXqAE8DwNLSKUu3Dptg6DWU6P6ptKT8ODUt4w0O9QylgjAOjQgU
nZtpqCgvr2yOLStfFvX74zpdPBCMmfC9CtZUvgyArU0x8i5Ndq4VLGMFDGQigVaLwVpSYqgoLa/S
l5WUVQGOZdU6Hd6ZS0qqjaZGl1+a8eopZKCnnRCwEgAy1NTgAZGEAz67ovWKyxYvhhfgrqamBiQZ
GNg0H//ABTeaHLbGbq++mvWtajY2uBzGBreltrbWQJaKU1tg2agY6jf4N4LP6WAZL+PHFSv9PgcE
IqGgh2x1HcR57k64C4ejXq9ogxewhqqaghBJ+9sshmV4acv0OmBdmZ4SsbQGNDY8qiEAijrQU2BG
cGVfANAABNRdVllTibjdBNAJKN4E6F1xma6GMhOVYIt9Xvjg34272jTawwyuNeMD0+tzOzw4Qtfj
cGpNE3YrEjHgyN4JoQYGcwF0pQNB9HWDIT7zxO+lFyU3jf0cFryONAJosxhrgH+AWXU1Agg0BO+r
rJrKS53BsnKNT+YLFrqCXsJAoN4VAFclwa1GAtBIpLkGAAQduPgmwsBicqsYTEmnWGM4jNG1g9zQ
NxVW019zm1srjCNhsDwX45OnUwNiKkuasL7glczDGiIcDgecy+vAzzKCz2pEBtZUExGuBBxL9Xqj
wWR1eHy8J6hMq1II1wCAYH7rESAE6rLLFusAO1GObzLAy1cggCjCRh7A4qLLj00iU0LsqoU6HNIe
aSofUEwk8JlAb0EyWhheHlQv3Va4/KKKgXPtJxIGR9BTX2cmbNNVA4plBmo9SlAf1lWDG9PoIgEe
nUGv4QsigPU3ga2oX1sJMqpDwgHTDJddAZ4RRRFwpUbksoVaYZoOszu9bgf9tMPp9rmlKa7S7l4q
H1CInPyytRIQws1MIBQI3En3smFke7x+grX05RRkWMZjW2606csqiPusrzHUAP0qK3XV1bpqQ+0y
c6NjI8lpCWlVj9oXdBIAbwL7AN9FK7F4MfH8asjBAP4zwAex5+LFQEH0A9vszQLNiLBKvBMLrj9t
d7sbTdAavV5fBbfqGoOpGcLNwmG9yijEw89U90ujYnDfcHuTVdh6o8nmYcS9wiNa+1zH51nJXIlg
wN1oMS6zWgwQi5ituDkyKQaDqQ7ikEYHbYpPysmofEFnu7etVSMOqS8MQ2gk0mafU/fhdAYb+MoN
xho9zmCSSpW+xtjsITuXyHY49BQkshRjowNBvwsiLUUxW5o8TJH9RMiONootgQoAVNlhxu9qsZoB
LAh86U5HpmV1xrplJpO1vtHmERe+oFfWW7gAhWv9eg0ESQhcXxDhgQ22FzJOLJg9tePCRhaKXlWV
vrq6ugZuejofTG9o8GEGskgMAreNslx+Z8DvabCYlsEfnJ4VU99ARDPB0BYQVzyJFN1TqXBHmwJH
hgUnyYUbdzXZnS6P1+W023Cjj4YmsH8QZHg1ujdFX9BD9I97fed/baPJBCGbUN/SQvIwcKhfIeQY
CKgtdqd9Lv6RLJC7oYZHy2hF7QcXydFsNRqqq6DoDc0+p0smv5IG9Kg0oA/gMwMTTJbGNr+4blvA
ZbNaTGaAkFHJsLgtmugHJmIau3oVLD3BgJr1egPMVkSTCeHKYl6/D4e6MVrdmx6lJfascXu87Z52
zPmtFcr3vrf+e+vXk8N6eIo3xHAFxY8fREgNBdF4Nj7nSujnqNUT9MxOj/s20fy63N41FoMeITR6
3E6XLAZxqzrjqAaEg42QrdHjZ8JkyadQkO8OBufNDBC2s2FWC8Ci+8pp7a2JvmRqJz7CN2NRZGUE
uX1vJBKJJ0QMfT6NvCAR4jV0JMB6j7fz3ns3fK/T+z3czz7wPbB7/u9h90BnYMM997hcbfY2538B
G2wXbYW41q/0SrOzsVpXpQOeeZxSPyY/LN/ts9cihDUOD11xbI08CvbQtK+oAT1WYJ8ZFzsM4KJP
inXHWMaJEDZtjahzgbHiW0OKACrw62ZjnIUIh0aptuwMBwV/VNSCMkdG9Kida1weH2sqWpEpcrtT
7NklezRIyX5S6Oq/zS6LHjSfodFNP4hrk2304IpTZF6Uw+lrNiAJrT6nhgWW+YBevxPtRWMnP6AD
BBjPNUx2KEUnBiA0W8zWgERCmguUbRFeuLemxv7WDBvNGlFbaxadzphmAnI7ovIF3VJM7Pb01s5V
EevAzS0cwpAhKq/CjX+12W2Cz+pNHjoKweN3WzBXaTRZLO5gB9mNyum3AAn15oCTRiCKPKCgAX3e
AOJndgZpj3AY10/AjbM82EMS5bdZ9+PegL5oWGWD59/dVUZBIC7HVOlfOqldntdXMXFV/5xqJSjB
n3a5Gd+cFXn8yt1GCgvgZwT8qpudZKnFjmbwA811BvN+s8FoNtSa7D6XA+yJx1EDl8QEHBT1nyIG
wT64oANMr8VHRkoFmaDH3gDXpD3ZbmvzNDn8/JAMlm0CReiNh1UqcO79hZXLccN3J626ptnTb586
feq0ssDz2UadNevnKSj4gpocBD6kLHNWZImThaHoQHFh/IzgN5OXm93LUMHdRjZD89mNxtbl62dm
+kZPjPbNzKxb3mo0Ov24XIj7DoKg3+n2yC0w9QHxQnsZJ+BnpWFId8hu6/SExrKR7Y9vj4zmQ+sC
djft0b0vagNF6I9HFDtrFgcwrrm75rPmSs+FE8nQVnXZMnDigqfSNKUaJ6OORygFwRbnTXNXNOqc
i36Inxnxc+NGLm73MoN5x+mJLYMj67ds37J+ZLBv4tQOs8Hk9eJGqD4D6kG/S84/j5d3YHze0K3g
zDaSQXoBxtXQ1rd/YAvbHwLTEYr1b92xP+axeWmfOGuH6CTAyvZTisYXwECFHX7eUumcfb4Rux2V
paXxpVlnpeVgULUQlJcsxFPAQQSwoKKVUkWmnHyVQeRgs10yIQ67zdmgR/xweSJPc82WmR19o/0b
1q/bsG7duo516zf0j/YNzmypcfhxPIIPOKi3eV0e+YA2fkSRN3Dbkj831dP1I/31oWz/lnsj4BYw
ATrSPBKLbM9HmsCMgOPG2iC8k8XBMXEsEQ9gUr3HegEFCYAZDIDVRZeB8zYfDGpNf/UqOYgQjpvn
rEgGoKYCdDiqdbpq5J/NbzX0TcwA8dYDeMS7bF+3ft36Lf0zP77HUM/giBgPIFjjk1xAabUx30Zc
TfyrZCFdxte0NTYaCTG4PQuOUu2iC/f355MRWzDOdIe7o6ss5paosJsSblUhwytZVIRVDLxoKq8o
LOWmixRACT5lPKIYculBAOeoyJR3zYGf3e6pBe/ZBvajOWxsOzHYv2XLFkCvtXXFipUrV7S2tQEJ
t9zTt+PE2jrWAT6TE+hqDLrlFthL2ufux/XsV28F/rHOznwssoUsv9npx503Orv8uFHQ1kjf9sdD
aD66WdZqNnvjrGSDRT8woWYgshNRVsbDAKDjolHzvI0XHXIG+hRjtZQc9BAGFq/IVmnae9scRtjm
QgE2u5F/RvPozI/7+tZT+MhWrfUrWoGGHVu2jM5MmI2M0+3yWVCIfYrp1ZiJ9jLfxj0KgID+sMMZ
G41t2RLa0AWKkY7xJltfdTGRrYl8ssODCEZDvBALEqxkYBIFufsxQYQFErIqAGs1z7sWzlstwpIl
9ig62j3efeZKm7qicqkiU949FwM9NTqdwQu22Fe/bmJHX9+W9evWtq6or1++3Ax/y+tXAAvXbejq
698xsb4pBJFcAAyJASkoyC8VYXf/dVdeedVWCEbD/u8lcKv40Aa6fw7Zggh3rPKHmHvui/TFkgwD
CEbi4FE7Y6yoAeMSAwmAIMQ90obDMS0jAud9eXlhuVwEMOCXc9ArxsRyDvomTXNWBAws3PlLxM+F
hFoF0Zun2XBiZjsI8Pp1gB/AZ14GfwTClYDglv7+mRMGtCReu75K3+hzK/jn9yEBl3yH8fmYQNPU
D26+OcIAgJ3rPB5X+9r2tesJhGBNwmzfvRP721jiBFrNFibGCgSMqQCE+57HxPRMrGCregKgoUzj
vMsMPIB+dU5BUw9OmeesCBlodziLE7Cq1guWxGPYPjrR37ehow3xMy9btqxuWV3dMpMZEGxtW7+l
r39iYrvBD6570IgUxEBcjIE3+jxIQFyKvSvYEIktXbR4edf3yE6AdCKGq719PdlyeEuE7R9Mxpp6
IZbo7bBY2nopBaXcAQI4QBioBLDADi8AQOXS0j45B6Wo2LdvXgDlc92k1bQRP2cj0An9Z7/p3icH
++/tQ/6tWE5yk1jqli0zWwBBQsHBJ7dbwuADgh3RO5CCAv86/b6u7wABvx3y+xlXOLUVd6ld2tHZ
/l3Erw2zGU66ZSkIMe4YmYn5BzCpb7VY7wMvkNpguQgneBF+7C9EEY6TnIuagTVlWqVGBDCgIqHX
q84NeryEgcUrIjpQNhDTKeHncPiQTT545gIB3rGjbwsYEOCficBnuB6H7iwDDrauBQpuHwQhxvXA
g6AFjYxHykJDu/pvwO08cImixnwuRvb5XbrSS+Brs9nabG3YD9sJ/vUWAHD75FRbHCgYa7NARMei
DRaMyF8IIjygEOGYjIMKAKs1z7u6kIHKmFiuB30EwOIV8QwUVyAX1r4ibHRXV+E6SA7GuOKJ0ZF+
CqAZZNdopGOdjATAFWvXbejrHxx9vN7Iut0BK/iCfhqC8P0g3q1XXbnkW30+H2v3JGPRCEFw8fJ2
ZxvuX49zoFrbnO1e/wbchje2PckFPCnMLljNLTFM6IkM/AvAS2BgQsZAAl+sUISLnPdHCCDjV098
UHPQKwL4UfGKCIAOUXaddO01+sKahqqqanAT17jrnhwdGQQViBYYADSKo8UQQV6Gd4xMPLHM6wPl
V12lt/ND8kkK1XvnbSDBXhBgpm0gHovcE/nuUkRwKdCvZUVjY2OL3Yb7Dnd2BpgI+ILJQc5DXMCV
4MmIEgwAAl5R4B8PYKLnURHAuGhEojIAP9Jrnrf+I8GNUcow30en1IMUwOIVAYAuaelpfqNqerO7
66p0KME+y4b/ODyyHQi4ttW6nAcQh4QggkBBYkb6dwwe/t/rrYzHHTJgTsEj8M/v9+JuKCDBPqYj
9Fyyn4UYpAMRXLR0lR3wqwcEKYB+snP9QHLk+QgDCMZdZktXjI3xQooMfKwnITAwCX7gX/yFBKCq
b2ReABl/QBg1XZSDCwPQqbAiMhH2GXRVdbc77OHa9UcnRkAFrl+LKnAZCjAZ50AoiEoQ7TAw8Oi6
2r91eYKmqqpaogT9tB/kdrTBN4AKZG1+bgAAZLr8nUuJIlzR3AgueePKFtyme31nKARWBEQ4e087
yHCsc7nFFWdlDPwLYOAAYFeCKCaij8kYqPalXyIAlmqcdikP4J0FC8SrOUg6ZCmAxSvK0xHVdL0U
l5OO78d78F3AibGucbj8htGJ0ZEd/QBgiwRgNQ/gMhHA0cdHDIzX7Vulr6oJejzCpC6vdytI8Gq4
4pHGWBL3K92C+yMvp4qwycoD6EIzTAFMcsk2YGr0PqvZGY+y8ZgIIDAwGR9ABiaTiQIGytzpXsLA
Ks3zrpJ04DwcxA4JAuAcFclFWBxgwMtztU7vcDv8DfUnDo+iCGNP6fJlBEADz0BqhnkAD5+ob2Y8
PnBkqnHvAb4fDh4AgLeDCvStnxyMxfoiW0MbOts9KwmCVhDhppYWZ5urHYORCAEwsz8UAeqBI2Mj
oTAFEPB6jOjAJBXh6GMg04IjHRdFmCrCl+YB8FmyPrd/Pg565gPQNM6vlSKjoYuOcnHa9Lpqh8vR
ZTX/4TCxIWCEVwg60FBDrEgd0YFrUQeOTrzwB7N1q4dYEZffK0wq9PndCGDAv9XrepyD0wQAv9fZ
0e5eBYpw8YrG+iawIo52YkS2RjCYS2ae9GxNsNH+Ros1GuuXGZHHokkKYIKK8F+QTpK43BekfSO9
EoClpaobBRBFOCiffKPFQa+MgbI6yB1f0bjbyW/hQqnnEm4ONwLodjgZi/mFx5/clx269571bSvq
Lcuuv94oGGHjMgLguvXoxkxMHDVbWY/HX1OldyLx+Jx5FxrhUMAf8Ti5AdyieyvGcRAEty1dXNey
sqUJrTAQsHNDaCvZup7jMp1MEpSgHcwwjsoXGfhoFI1IkoowAviYUoTF3hEKoK5Uq+gogGSjlkIO
+pQcpADOUdG42Bm+xu1aQ1a8ojeHq6lKV+1xOsKm1uPbb166dPFilLlFl0JZbJQA5P3A7QDg42+0
mXp5AH0ecVJrCOOQrX4/6+rkkjtwa1+G7Om+1uUCR4bMmG1rdxEjDABu3wEAjjEhBNCJAMqNyGPR
AZReZGAy0YMAigykEAoijDqw8aPLS7TK5R81Vlqe3YyT9DQ46FdyEAGcqyKzXISBerdJboyrUb/Y
sNHpDJueOLnoUsU3F4ErfT0fy6EX04Fu4OjE4ZP7EUCIRfR2vzT8ZOtq8GK2+gDA5H4uORDrxz2v
/Z0dnrXtDghFWlvh4AYJ3hCgKnCQyz7LdaYogFEJQKIDQYRTFMBkVAmgzBeMRpGBngsnT2iVkxc8
lIEMP4dTsSiUXA/60IiY5q5on2xelqI43c3/x5/9fzY6nKxp7fFFJSoA64x1GMghfkDALVv6B0cm
Hn/ijTZz3OMJCCLMt2nrt3kAPf4RsrNvZCsT6upc3wFSTGagtTldnnYvleA+snXz2NZACoI4mxzA
HgrgQAJFOCkAGJXBJ/MFKYD/ceH8ubPKcu4cvOoBBoYBv5B6EiJPQFk/HTIQKzonr+jfpYqQgS63
yEE3P0QcRbjrW5dcckmH2xGxmN9YfCkti0hZvNQM2EExI36t7es39O0ACX7yiWNma4yKsNsvDuCh
Irwl4Ge9Lg4kLx7rwx3Duzo7O+gSQR74W+/pFAI5AHBk1MsgA21muQij0eUZmOIZuETBQNEXhH+e
gTPH1WWGEMfyLNkdKxgMzsVBLATA4hWpGMirQNSIjg4EsNnj2NpoPvXCD37wg8E9Q4l77/nef/0v
/6WpHvOBUJbX169sawP8wAb/eOLJ104tbwaa+cEKe+UAohX2BwOs37OfoxS8B/fg9QKC3vb2devW
e9ehBQlFiAkZBAI+1xlJQRTXggyMKhgI5jclY+CjUTl+wjAPVhDh468+Mf3EtFTg2S+OUwDDOKhE
k4OiLSY0pACqK5oWKjJP3q6UXJGOTo8NAPxWh4Npbjl57NnHJ0Z3bO/v6qAZ6frlyy2AnnVFK1jg
LfdQE/LksZMtThYUB/qB8nVS0Q+8IxSIhHz7R1K8EG+9pwv1YEfneq+309exAfh3T7j/XmKDR8ae
DUVT0Tj4gS1xgYEJXoQJgClRhFkZfDJfMI4Azp544f9Mc4OyjVEHufTkL07M8iJMOBjQ1oN+YeMv
BBAqGtesqB0YiFO1NXWgo7/0kktu6Hf4IrVPHn3y8YmJ0UFwpjesW9eKnSK0tK5tBwvct2PHKEjw
4aNPXh8LeAI2fZUhKI7BC4AVuerKJd+O+MNRWxK35wYA++8hUuz3d27YgLfvkc3c+2MxNCFcJsu5
uIEoOtLt8ZhKByaSCOCAqAMTChHm84KUgbMnnkv3/u3fyMvf9qafw/OmAAaFTfsKOUiUIWIIALbT
inrFWnqlisxTt7drGxH3rY+WXXLJkke+40ka+2eO/uxJHsEt69e1ta1tbVnZ2rq2DcQP8RuEMO7x
w0dn7jVynV7GBAB2e6XB0L6B665cglt0x52RLG42PLA92t+3FS1JVwjbDuK8dUskHIndO4AaMJPJ
x7xcnI2HrBZPUsAv0S0ycEDGQKUIxwVvEBkI5z3N9dwXvE8qwft6uGkC4HNhOrY9FAyKtlhhScjR
6+MBxIru1KrIvM/rVo6ngSPhpOc7jyy55JLSR77jjjfec+HNw4efgIAYEAQSrsd+4XVr1yF8WwC/
PSC/jx8+/Ob7W1p2+j0MZmOCPmlZCdyiGxP6TNzHPI8I7hAQvCfUhetNAJS4WlHs3u3JPbj5+tgv
+iJDMTbusli7RBtC/eYo7pEtGRHCwITSihAlyAO4P9F9p5ApJem1YHdiv8RA5GAoEJBxUL35nM9P
AZxKdgeliuDNO/mKzFN3tHvc8slFbuHm6LoRzbDLzTCWN48dfQGkGBDc0Q8QAobw17FhS9eWvn7Q
f8i/54++9qaFDfu8AbAhDnFpQEwaoR+zJIS7lLpwh3gumQAE7+3rg8DtHlyyM4K7Cffdy1vgTHZv
vjMFxjrehDZEKEkiwr0gwAodiPmtuMoXlBg4Hg/63DIA3b5gPC8ykHIwqKkHeU3Y6dtPAJyAijyF
FTkrTVMyBkpDGvDmuq0LAPzqdocvZdpy/NjRw0QPjoAp6YOyJQTc6+vv375jBFzo/YcPH3tjZoMp
HfDc2YjJGIl/CCNJx/T7mbgrtBf3NwcphogkBhXQ5U1wpazYDrQfewC/7GQkkAbju9VqaR0QCSgy
kAcwxTNwIK5AkM/KxF9AAGfG/sa/cY17zRo3f1uz0d87NkMY2C0uKVNMDxJvJnAQh3aQihxSPe41
G31YkRMY6JPvLMkPEKa37zzyZ0SGPZFI3emTR48efgIRBAgBw/57+wHH7TsGQf0R+T129OSpOlzo
P2ysqqrD7Z94/gVwd+QbQIYHfAzbbz/45Ahubw6SCLZke6z/3r5778XKYslYikP9l8k+92x7Kgkq
sN1i8QsAJuIDEgMTJUjDZC8VYTkFY7SPOBbrJQyc+eF9Gx2Ov1yz5i/5m8Oxkf17BND8XFhYkSJU
RA/yHuEUAfCHLFQk1uP8S6jovr+fIQz0qfgnUfC2rSjD3+q6zZ+yTpw49hpI8ZMUwpHBgR07kmA7
RkbB/D7+xJP/ePS1YydG69O4y7Ye4xCfyD9AkMqwl2G6d3ri+UyGRzC5PZEAEO/dvn071DY4yPNv
dCoZSqM1rZfiEFB0POEAPiUDkyoRjhNLTEV4Js24lavk2NxMGs/bcqhbtqxRKBDS1IO41DplYKZY
RWYlgAS7dv7mcjwCjsyfPfKdjWyi9ugM6sHDTyILAUO+wGPw/w6/cPS148ePGof+NuRhsScPCCjw
j2hoH44sumHAz0Tjdi43lskMEQgHkxjTokcCwju4B9RfZm82n8+6hlJxNtlpsTqT1IlBQ0HxAgbC
55GBqRRlIOlfUmEI/y/g6KwZzudQ7Mvd0OzwcQTA58LSqijS2lAaHNxvLqyoQaqIB1CpB4XiGPgq
T8FkaNl/nDr2Bg8hYPjjCVIeB/YdPnz06BtvnDqzLJJifAEXjkxg5PwDJePvX71kyZI7wgwbj7Q/
tx/klHijewZTglsKZRjYl82PPfu8dyCdiPXG6pdbI6IXneBtRm8KsVOKcDKu9gXh9hIBMLWxueEW
eWlo9qXUDCzUgzIMeQYmffKKGqSKChioRBApWProdzoZznvvzBtvvHGMQPgkgvg4ggfovXD06Gtv
vPHmTJ8/wwa83QZCwIA4FRMnBEPLkIKgBcNsYmv/RBYL6DuOG+LAb9nD8cov++OxsfxULJZOgglx
WizOpMC/xABvRHqpEcFjqvdp3qokVL4gFsrA+MYGq+UWq/UW/maxNmwcKABQ0INBDQ4GnyQADqxp
IFuE0Host4gVAYBeYa6YR+yK8vLjI2/rvwEo+Oc/cAS3ZqzrTpwGDI8dPQoYQnni8OGfHX4B4QP7
e/rEemsOZ1Jb9Xq9PUgnY/L8w5AzQCi4uj/AxpIdzOSz+WwukxkdzoxkRn4AB0Qvk/3x6NjkoalI
KD2UjMYZqywTA4ZiQGJgMkVFWDDLaEYS2iIcd9xiUZZbHH9byECiB0lcHFRzMEAB/Ftng6qiBlpR
IQO9In5QvvMoGOJLVnfdxrB5a+TMzHFk4WsI4tGj/3j0KDyEF944PvPvW6yT8bA/4KnWV+HKOnL+
4UyaoB8M8ZIlPpbpjw51soeRhJnsaHYUD1DSWVCoSL/nY0wWzEM01mixdCYEC4IZfLUIizowodKC
+KVeHkDWYbGYcKkY/mayWBz3CQAqVodiinAwSEX4PqxIrAcr5SsSGSgWfmAfv9SLG33BSwa6br+P
zXqXHTtx6jhiCKKMBR+B8J46ccwUGIuzfj+DI1SFrdNxZ3O8stRbZdAXvKZ/KxOLpyKu7PTB/I+z
o2PZsbFRAh2Al88fenLMG0unkuDG2S3LbQIqSeRfcqCAgUSEUaYTKl8QC9GBx+9bZVHOabRYVt13
nBgRJQOpHtTgIBXh4hXJGAiY3U4Hqks3EGJ0ZUo7PV6mPxsx/vj0iZmZmTeOv/Hm7944fvx3gN7M
zIkzo8b+0TgLv4ijzJ2MuLAdgZCfTR3o//aSJVdexzBhQDDmSv5scmwiPwp/BLwfj+Uff3z6+aQ3
yQ0l4/0xUICNrOABgg9IjMjTSgYmRR2IQqzm4C8IgHc2mNSl4c7jAgMVWz4UcjAgA7BoReYD/BB/
n4Cdko1gRyAivmTJD24LbI1mMk3L+k/MngTUjr858yaid3J25t5lLZlMnO3yMTia0MoI/MNLKpuN
DhExIHjjQDAcjSeTXZ7oxC+m8xNT+fzjcHx8YvqXkzFPBJ2beDQWAn29FeRQUICIkejGEABTggj3
ktSgioMxAqDnwsnJNQWqa80kyQc+z5K5UUU5KEgxivBcFaEIUyFWzJOQNqXe2AwI/lmf+3avN8wO
5FOW5VtG3jj3v0+c/OPJE//7P94Y6Vtu4SaS/WHcrCtk1Fu6feImITL+EQ4CgjdEsNkQ4KaSnZ2R
RPb556emX53e/8JLYwMxf4AD8wGuNZjgdmsoLsUgCTF/+rRCBz4tAjigpCB89yWnrnH29NlTheUs
zo+xPcuqlhikHGQEDvp5vzA0ZZuzoqZJ/0Zh8QrN4vW6t1/XtRWHunQGu2OpiaF2s3Ftfeu9x+9t
bWo3mj3cJBfvD/ILUtoYYZepIG1PQN7E/tVbyao4kf54IsUlWa8rEgpFf8yGQmGXP8qlOaAXoAcq
MCblSYkFxk64XrkIpxQAAkcTcRkHY/HE1FjxGVov6av+Ps+SFfLCagrK9CCRYWZ4ZM6KMpxfmJDv
1Szw+l9tv/122s/nD7OxVH4yy3id9fX1Ts+W0ek8F4tKE/eo/sPfZ0QZFheUYIL9/CK9LBtDCNMQ
cLCAMhtNDKfTQyk0v73UCxHll/jQiQIGCgA+TXQg4aAMwGg8kfmddY45gpbfJVm6wIDKkogcFPIg
TOz/tsxRkfVXLG6Y7S1CP37Y8G0EPDLdyM9EYrFUJpefmJzcO5ZNAlciQbI5lxgJ8eoP1yhXLI4K
zQ3ySyJg+ioeG0imhtKkcBzgMjCAZx6NSc6wEINQESZ49RLo5AxMJXkOyr6EOmJqxo8z6jWKvtp/
fCLG8guehwusscBBQsMQm3uzo2hFnt8Nd/vFDa6KF3jfL2QSA2AF2P4YMqQfF0oL8clbYSET8uuA
X1AFn7ikBIuLbOMocpS0AZLfI+hF6YhyOX6iBcbIQwBQyUDeiBAM5QgmuIMzxct0EptOV6wu5CDZ
114wJkzv2PGZ45q1HJ/5lywbELvPfMKsVCnvKlu0mN538g944+APybeW8gvec5ARFoYOKlfnpfus
dLPSdGAKFu3L5efExRX8S9Bkg5yBQzIj8jTPQHU8Eksk02PTv5CVF/j7V3/x/DTqDkZc8byAgyGI
SgQK3hm8L8rln/jZzzD6eh6jr8Pk8LNDP3t2Op9kgwFJfP2F+ElDh4WZAPLeNmkRGBl6hH24NK9S
/4n8C3ez3RHldj/yWcExhfxK/EumoqIIJ0s4tQir4xGoZSCVSo+AZZIVzF3AF4HtEQFAJlxojUls
zFAWgh0OM7gOuKKQrHeM3RpmArL+W/myLkI6UZXhLiii4hNij6CMf4yaf2SFcpZVrTBL5hRKc+Ji
caUFpiUliTCnEmERQjkHcZITDYt7wS8iXcVsFAcOx3pRB4e2wpWUcbAAQ8AuJNPsDA6FuxNOjhhK
xOLOO/mFe0TZJf3JMgryz2UU1OAeyTyLqT8S+4YCQTV6Mv6pF+gV+RejQzMU/CMxMOWfpANRhDkJ
QGQkX+Qc5DLZH6ZiKY7OfogNpeivod2HClJpnI4cKcJBeVwCpAhHo4hilAgaLm4LLcbNVRncu4RR
duT5/QUU1GaeuHZYQJb3430/Rim/YRn/InTzo4KlsXj+9Sr4N0D5RyGU4cUpAUxKHByICxxkTcba
2oZ0gynWC9UPBYymBEAX89c2x7tNBmOtwRpnwuKy8YUclMUl9zpqjYFIwFHrwIkuFgvjMBiMHtbP
kNWHVzE+5eA42a2o3Pp5J1OIFwO83ed9v2Ch/Ir6LxIu4B9dITUWLeAfyQIKGjCVVAI4JENUpGBS
CEiSvoqKyorqZ/SVyRhQrrZCV6mzxcNcTXlVKlKFMwWrhxhojbCZbhEO4irUbHWFrqLCFDdVmFgg
n043ROa+GtgwLl1aYQwXx0hdPB56A9cbgPO6ifnwAnBeKfIIFTovgvXloYvINq4OK/gXU1vguIx/
STUDh2QinEoK3iDlYCzlrzBOpuI5ADDOxr0V1ckonHk4rtNVNkcZtlI/FER3tDvSXZyDeE6hQLel
vCbu1xuTFMAYAlhhiugrrFBZKixKcCd/0yr8655Y2u/hDjB+zxAcvHDwBSDSARQfCvOirME+Jf/E
tZ7j6VSEjQ+nhIVNojQRH1Na4KTAvwHBiED8QgHkhlLxp//iKhRhGQcHaF4GAdQbDQ1T+spELMIZ
K5yxrKGCGbJU/I2uepiJV+pzTJiqk+IcJCD6EzUVd/pray2sAsCYp6KG01VU6arcgYUy0JMy6LrT
+gpXWDi4o36mWedhvLpmNqJ2+2TrATLibq3dvAMYifsMpnjcYzAlyERpjD9i0f6U0gDTGCRBCFig
A8Ef6X36qqsEEZYsMcnLJP0VlTqd4R/0lVwyzpkrGlL56gp/Tl9RXalLhGOV+jQTIdthR+biIHq6
cUPFRr+uQpcA2OKMP0oBTK2pMHC6yurqam9gwQKcKy09Xl5aVpoSDy2BnYbSBrah1MA2ethAIXyi
DEeI/ydsNxqON1fqddUuPHAgv0mGS0SAZX4upeRfgrfASR7AqwgDh7gSAmNCEmE1B4GBtbk4m9dX
hnBL+kpdvKGiittaWVUDspfsrdRnhXWWQQ/SdX+1neoAs6aiyuMGaTVV1Hps7jgB0Nisq3AAGeNB
v0dy4wSLILMQAWnTD+ehstLSdKn+7dLy0qp3+MPBqKGUPcCWGuC90lQgoKH+FPzjRTgSt9b+g0ln
Mx43gmJKVut1+mqdkdHrqrxiFl+KgVM8RATA3iFOg4ESBxOEg7HUnRW1WZbNVVdUVlY2D1sqKyt0
nqypwvN4urI6HdUBgPJlkyNhHsNCGb6TNYLJ0BnBiKDpeYgACBbKFA4TY1QTlzvSAb9Php/cffbs
1ZfqSv2lxl+WlZXW/goP/72s7NX7jLiOeUmtzVJ6+QGP2vfjjQflX0RufmPppM6Qj+or64aYtK46
UGE1VBkqY8tsKTEGTooWWBThq5CBwD2OAMglJACTPAUTYm6QYdElYu+EtsejyYTNkYrHwoEYrjLF
ggsi7Z1BrBluYCAs36qCMdDPWFexbJCsMuwNuj2Mz+W4LRwJBNy4SZBHcuYCQjYgIIsvpMROaUVF
qam09n8hduTwL2Vl/8QaSyt1laWGE2Wl/+Qp9P347ZFUW90iBRmdPhVPGKr0SXZIV5fUxc26KAg0
K8vBDIj8kwOIsZgcwITwtpyDUAGvDJI7kynczxQzZaBr0W1Cf1C5JTErclBUO4rCsqjd8VyCuFNd
EPfKIeFJmJEvpSfg5lfc+BI1ItN0pZUnSmWHsbihNP5ivNRcUXog5S/IvdBr2o0Lz7FyAkaiW3WG
8bSx+p/slWxvCuSjkl2mc/lzuupxttADVAPIMxB04FVCfquAg0JI3EuDQ/Q06coexPeMqHbAkW8t
rmmPQyS6C+IetAEmFKDL54qJdxn9lLyT0zCcflFX+r90paVl/4CHQ3hIecGINLKNpQZcoT6gUn48
/yJE+ylijzBXW6Gvqm4Dr8zAsamquriONVVZdNU6Mxfl9d+AYEEEIyGIMAWQK2Cg3JtOFnTSCWNX
KYaqzQvITlaRMFs0Npb8QhLcBcWh1UoEC+bPyqO1gMfvavDmjPpUYNhYRQ/hAONvgKobvRZDTW1B
7o9sEUz5p7zmIBKepibHQMxsS/XHQF3FmFh/iOs0+dMxZQ4wmZIoqGCgCGA8JStiblA9XoZfW0YY
w68GkOxlJewuzmgoQlV8IkF6JyIqKyKkQbFrQ3zHz3QHvYm9/gAcAkEfPMJK/gZucSaeSqcUS0Hz
sW+3zPoqMjAYZERjXIrPn5JVOKAOSf8pLDC5p4TjcFxSCTnSF4Zk+KVkHEzEC8Yc8RyManAQV5/u
FmJjKQOizUPM2JHtLGnwqhDaoIRfUE5O+gy+4seln1EDBBU6r8sfkv0qISDKRCTczao2+xZXLCan
ElelYAoiYBGdITkD05zSCsu1oMDBgiFb8V4ZBwuluFv0CaXCFCs8FUMKOmIiIHAnoSQmBfjEQFCh
SxntiENleyXfj2XDavFlo1L826vOAMaJIyfmAOUI8gzkOKUOJHkFlSUWomL10FVMDkocLMAQOMjb
Y7GzJKw4bxUTgyFRZoNkEFUIOYb3IaomQ4SfQYmKhLHBO4teF/53hcwfxOrdkUL+YdOF/Es8xo9l
kfWByHKAOyX55AQGcukhGQNBpotwMFGoB+M071iMg7yvpbDH4SKirCBSiIeYDrnmb9L7ofmYV6D7
eMdFij3kq2qTJRWjsf7C/AuNgHEcTKKAf0MCXqj+5ABiUJfS5qB65CW1xfxMEg0ORgSfkC3aX6JJ
RJp5RZVIdmIL8bcAucmtzFzMC8tkOEIg7Fb4fvINkoj89sZoD7C6D06KgOX4cTIRTisAhAcKDgr4
JQc09SCysBgHRZ9QniecWxeq+FiEgvMUmeknfnOElwYN/lENTrtl4nPqv6SSfykZXmoAUzItqLTF
8XghB6XZTFp6kER18N8t2WOt2GQOkQ5KEDLBBUBIuReWsS9CUMTuX1aTfzGRf8r8X4z2gWhZYC4J
tpfgtRM0oArAlJyCCg6qR23xl4v3CLU5SO0xXYtebhHn4GFQZmK1bnOTT6n7IpGwXCdrGl9cUjYa
KxiTK+g/kgBU8i+VUkgsBTDNycyyyhKLUYmsl0SuB+mKjbEiHMQETXdE0EXy0GRhPFx4kbgnsA/i
DoyKugvZF+VlmDSd9ykK9J/gPydV+o8TRRgYSAEECHcKAML7CiGW68GElh6kkXGMjWo71ZI9jojR
CSMzzJ8JdoUlQn9aQ/eJy8nS1QA1rK+k/4rxLyUQTgBQzsChIbUlLu4PShwka3xoSjHJVZP4uJvX
STyGilSxKrCbv4QEeVdeBHEbGi3d1y12nVPnL8r3ACuHECWEPmCxF0TBP5kI7yRDDYgIp3dKIqyy
xCoOaulBOrqgP8Z3yWjAKG5S3q1gYXiuPpQFEo8pJJ/UXalhOoRGUuVN/eaYlv+nSmBR90UYk0EB
TCP5SsiILh5Rbl4OJrT1IF3joz8qqBcNVUhEmMakYTFnLVIxrGlL5tF5jFzvyewu8fu6NS0vTSBF
+6XOXxV6ov5LFOi/IQFCGV4gwhwOipMxEJzr1M5EoldVvh+Nkv+eaI+idJP/nh5o91//dfivw5s1
S1A84H0QHpJNueHgm6cEg/RWvNCaApsDWLHmDypKeDO08q//urtb3nqxROEEvx/9/vejvd9XI5BI
7ExS/skYyKWJDqQA7hREmHvkMWV5VLiDv7nKI48+8v8PBdo5ZxHO9zHpASmPcAJEChFGIyIHMPV4
4sZvfP3ar0vlWnK79jMvX7v2a/j/aQvU81kX/vTlIHz969+4MfFIilJwp+jGEB0oMJD41EOP3Hj1
1Xf9Z9EoV1994yMEv7ScgVlOoQNTj1x39SsXP/rPolEuvnL1dY/IGAjAZdQMTD2y+uq3PpqdvQDl
w/8sYkE8Zmc/euvq1Y/sFBg4BAwcBgbKAEwPDT169V0fXZi9QBD8zyIvCMpHd139aErwm4coA0GE
M5IVzvRe/dbF2dkP/rNolNlZEOLejCDCKQAuywEDM+l0imdgKrP56ndmL3zwwR/Pnzt37r333jtz
7r3z733Jy/n3zp87c/b8+ffOnTmPT86ee+/caXgB3jlzGv7gJfImngvczp4+j6eF/6fPnDl9Dr99
5hz9Nt5IhWfhlfNYzRl4BWs5+8c/fvDBhYvvXL05w0kSy2VRhDPAwJ/yL4xuIwC+9965Dy9+eO78
uYuzcIC6vtTl/z07+9HFs+fPzl4kTy/OwvOPLp5/Gx6i7icvnr3w0UcXztL3yEcuzsK78P7s2bMX
Ll68cBa/LdSAFc6+fR6rgW+RWi6ef++PH1yYfefq+0dBB/IinE2DDhxOD2cyQ4IRyRAA/wj4Pbr4
t7PnPly0dPbMu++e+XID+MHF7br6ixdm+/VnPzj/wVnD6MUBnc74wez5szW4geTpDwC/2eNV+hMX
T+lHLm6oOvtB9YZZw8QFvU5fVdk3O3uyuvrkRfj26dn+6vMfkAr7q7ZfPD87iFuevvlBNRyNF/7f
9/744SxlIEcIlwLmZTPAwOxwekhkIIrwB388M3tzSUnJzbNnShZdnD1z5uI7586/c/7sWZCTc+fp
un/nvzS0PHv+dGkJ/B3/6PKSUxfOXjhVUkaXyVxx8QTZzPzEB2dPz9aVlJaWLL8I75WWrDhZUnmx
5PKLZNfkio+q4Nsl1R+VlZyAG6DNV1h2/qNy/ID5A1LL7Nnzf/yAMpAPPIaAfxkiwtlMSgTwfgTw
vTMXLy25WHLpxUdLHptddGnJonfPAGYfzFLs3oFy9stTTn5UUbL8o+2lGYDt5AenPzgJIAEYJ0pL
Zk+WlH904QL5TFnJzMVK80elpR+UllSYS549X3L5RydPAIonT5eUXjxVWo7w4+09WuHFuhIdfGn2
4uwHWMvsBdSjBMAMijDg9dNUFkQYGDic5UU4JQF47uKll+L/4pKzfyi5dOmiM+/ARbRUnEb6nfk9
lDNfHgBPASofjer0/Qjg+VM8gCc/qi7JnAXmlJZ9cBYavw4e6k5/VFmCg4/KEdvLPzp7Gg4XtpTU
XDx9cRboBhyFGk5jhfAK1Hp5CQjviVMlpfpKMzDwPYGB1GYMZUB6syWZ4Wx2GEX4p0oGIoAfLbp0
9sNFJSWL3jkjAHjmw6XI6KUfnvlSAWgoJbCdnf3gAgXw1Ee6komzJaXlZToAEFp/3lAGb/QDSlUA
4UdAvo9OI4rnJ0r0H104iQrg8vJSEcALF0sQQPjo4dN4GS6/KAOQQ4n96dBwluhAXGOGADgkB3BR
yW9B/wGMv118ZFHJo4gXFeF3/oAJiz98eYT41MWakorT9QS2w8d/cfoUeXTsepBMQrNTJ/EzZaWn
ZgGSUwA0AKKTADwJVDu2nXznIrAQRBgrrPygvKQKVeLs+Q/wU6fPiyIsMTCbQQYigJkhlQ489+Fv
Ly259LfvAob44NIz7yDhTlMViKHNl0kJnp5Fm1G6nep8wyycLz4qfX72BDETy2dPn55dho/WfXix
DMxFackLRD2exsPJ2f5S/tszVAfyFZZ9AC9RpQqfOisBmKZ+80+HELks6kCBgRkRwPPnPjz76Dsf
nrn5X99598Obb/7wXbnAgnP5JVKBWC6eWPEmuHYnj7/x2msnz86cPH/y+GszFy+cPjvzu9dee+MU
gnzxg3VtZ2dPnz85c/r8iRnQ5fApejg9OzsAvsw7J2fOwrtihTMXz77DP505efbts3IGZogRGcoi
djIRTskAPH/u7Idnz5wFpsEBH32py6kPZi+cOn32PIas58+iI3LhwgenQWA+oK8Q6ZmdPQ+vnAej
/EfUih+cFw6n354Fjp4FD5Lc+Ao/OC0+/YB6cCIDMzzhkIAAYJYH8OmhYRmA5wnLpMOXu5w+fZq/
O001jeyF0+Jn6J3sxisl/q3T0gvi98WvqERYBHBYAhBEOMONiQCe/c+iKAUMPFIgwmhVRv8TwHkB
5CQRzooifIS8MJz+TwbOB+C20fQwwQsZmMllJACPoGf9nwycl4Fjaer2HeEZmMvKRPg/deBCGJgR
GZjNZeUMhOD4SwHgmeLl/Nun3/4TAwgMFFQeiLDAwC8RgOh4Fimz787Mzr7/9ttfCgABr1yWApj7
8gB4+vQ7H56+uXip3bTpldn3z4rO3Z8WwCwFEP5EACfkAJ744svJU0duXrqoePk/rr7665t2nTjz
hy+6YTIAM2gzvgZ45XK8EflyMBACnnfPHnmM7DJYlIF33nU1lE2vnHz/vS9YG0pWOKsWYRkDM39C
AN9558y/Pkq2uVz629miWnB2013fBAjvemvm3Ht/IhEeFgBE7uVKRvGoLcJfLH5nztB9Vm9+98N3
ihnhk787/f7sW3cRGu46e/rcnwTAjAhgLjtKGJj7EzMQsxXvPkp2Z1z86IfvFs9enD+x5fTbp997
/+27vvl1pOHps++dffuLBnBCDiAwcAwO2T8lA8+ceefdd5aSnfaWnjr7zpyps1PH4fD22+fOvvfK
16+9+upvfvOtC++f/WLcGomBch04BgDmcmM5Uaa/cADPnPnww98uJYb30bNn5k10C806d+7USdSF
37xr04XZc1+EOZEzkOKVzo0hgHk45NKCX/PFAngGneZHCXyLf/uvZxfQTyA169x7J2c2oS68666T
F9///CGUAMzKRDiPDByTM3DbFwfgmTPvfviHm29G8t185F/fXUg3CxFhEcL3z/6PV4guBOf6wuet
DOUASgwEHbgXRHgsfYR3DL84AMHr+/DIo4R8Nz965sN3FpL2RiMie/r22fcvvLULTfLXd71yeva9
z1UZygDkjW4amJcfQxHeOzb0cwAwnf0iGQhO86PUaX504Z0uCgYSe/Le7MlNVJL/x1sX3vsCRfhr
Px8e25vLZ0vygGJu+Atm4Dvv/OH3RHaX3vz72Q8/RqdLQbPePn1udnYXca6/+dZbZ9/7ohj4NSrC
e4GBY2P5seGfX3XVz784AN859Qfeaf4QneaPcxqaCYgLgnO96fNzrpUAIl7DY3nQfsjAfH6YIvoF
iDB1msm+rIuPzOU0L0iERRq+9/453rk+9Tk513IRRpvxtZ+n83miA4GAY2nQgYDo585AdJrPLCW7
Uy89M4/TPL8RUSjDs//x3luI4De/ifmuz96eCAD2UAYSvMCI5EvI/iPDP//a18CqfM4AotN8hHea
z5z5JKNDijCQL++dOkVM8l13fTD73mftGcpFmDJwOI8bkFARpgz8XHUgIPbhhzcT9i397e8/6QjD
uZt17r1TM7uoc/3WxQufLQvlDCQSewQBzO9FEUYjgjI9Npad6Pl8AESn+feC0/z7dz/x2KT5mnXu
/fNvvULyXZt2zUKM93kwMDeWfwDxQiMCIpzHQkR4OP95AYgRG+80P/ro2YU5zZ9AhHnnepY611dv
2nXyM3SuJQbmxnLpn/MijACO8QBSI/J5APjOh2eO0FTpzUc+1Uil4kZE5Vyf3rTp67xz/f7nIMI8
XoR7EgN//jkxUOY0n5p999ONVJqfgdSrOTs7+wrxDL/+1ltvv3fuMwZwTARwTAVgPjv5WQP4ztlT
v18sOM2ffqDXQpt1+vQHsyd55/rMqfOfrQjn9yoYKBPhsdxnykDiNBPyLV762w/f/SyGyS28WRDj
vf/+JuJcf/MkfO/tzwrAySxvdAmAY0oG5j5DBp7BGTqf3Gn+FCIsGZTz594iUfI3d82+d/bTeYZy
I1JUhD87Bp5Bp/kxmio98smc5k9qRNTO9WneuT47+6nSrhIDcxLh8uP5kvHPgYGfjdP8qRnIO9en
33pFcq5Pf3oGjuWLWuH82GcBIDrNvxWc5j98tgP6P1Gz3n/vrVeQht/ctOvC7LlP6BkWMPB1noGT
cMg/JDBw/6cGUOE0v/MpnObPDsC3z74HzvWmT+dcSwCOFYjweH74dYrop2YgyO4pwWn+7Wc/vP8T
iLDoXJ/ftInEeK+89f77nwbA/Qgg4vUQADdJGDg+/tDrnw0D33n39//Kp0rPfsxU6edkRCTP8OwF
3rm+9pW3Tn9851piYF4Q4XFBhCfyD1FE82OfCsB3zp7+LXWaH/0snObPkIG8c/3+7Km77rqWjGk4
9d6nZmAO+DeRL5nIT4yP5wQR/sQAguH9d8Fp/v27735ec0s+nXcFzvUH4FzTDpRzH8+5lgDMCyI8
Lojw5Dgv0/n8JwQQnebfU6f5ZjJO6OzZLyOA1Lk+S8Y0fP2bm95/72OMadBgIIju+DgAODk5ITDw
EwHIjy9YTJ3ms5/nPMRPJcJy5xpN8rV33XUKnOvTH5+B4+i1vJ6bJCI8CQQkRgQQ/SQAotN8lnea
//X3n+9c9k9jRJQQvv3WK0QX3oVjGk5/MhHOge6bnCzZByI8mfukRgTJ91s6KPfRI6c+91mwnw0D
iXP9vuBcbzq/IM9QyUBKuMn8vnFkoADgx2YgkO+dR+n4gkePfCGTOj+zNCUZ0yA412/Nzt8VKgC4
CwEkDHx4EtVfyRQASK1wDqzKxwLwnQ//cIRGbDd/RtmqLw5AOqbhwi7BuX7v/QUC+P39ILIUr8mp
8SkAcGJyin9h4mMx8J13fv/bTzi+4EsgwtQzfPvCRX5Mw7zOtYyB49Rv3gvMm5oomQL8Jve+zluV
BQMIiB0hsrv0sQ8//KKmsH9mRkRGw/dnz95119fnd65lOnCCJ9zU1AQycHxKYCAoxf3fXwCAJD26
lDrNZ9599wuckP0ZM5BCePb92V3oXF/79bfe+4+iulAGIB947EXqgRGZnJya4hkIIrxrXgBJtop3
mt/9ouezfy4jTjBzLTrX7xdxrmUizBvdvVNIPiLCFMC9CxBh4jRTr2/x70+d/cIX7/jcBo29d+qs
MGB49gMt51rOQAFA4N4kAji1UB0I5Js9Rb2+m3//hz/BAlCfgwhLEJ6dIaOT0LmeLexAkQFIbMY1
KMIAXskUlr08onMCSFKlgtN85k+xdMxnb0SUEF5463+QDpRNmwoHDMsBnBJEeIqKMAHwGrQqcwCI
EdsX6zR/wQxUONd3gXP9vsKgSACO83jtRQKKDLxmHh34zru/F5zm33/47p9sJZTPe+g2GTC8icR4
r7x1/v1zRUQ49/o1agApovlpbQD/FE7znwRApKHoXO+aOSU515oMlIkwRXRck4GAGD+N8siHH/5J
l+H5fEVY9Azfm/2Ad65PnTp/ThPAa3gAJ0URxhcmx59QAyh3ms+++86fdhWjz9mIyFgIzvUr1Ll+
BUiI9kQCcHJSBFCuA+kLSgaeIbNhyDzARY+++yVYBOoLYSDvXL93lg4Y/uZd595/7/TbIoBP5OUM
nCqZlgOYVzBQNr7gD6e+HAvefaHTmM+dPisMGJaWAAUGEryuJQDuVzNQYURmf7+Ud5rPfFlWTf1i
54Gfe+/cCTo66a5d74kMnOTxAiZOHZAYSBCdlDHwnTM30/EFR06/8/bpL0U5e/LNL/onz/GZ66tP
fcADOC3htR8ZCM+np/b+5tprCgD8A53JNjPz5pelHD9sfuOL/s3fzfzr/9y0afWmtwUAn0AAf3Pt
tb8ZB/5NI4DT+6fGf3PNtb+RAPwjWaD5zM033/yHD9/5Mi0feOr4F79gDOa73p+dBUD+KBdhxGs/
BXD/AYooKkUewPcIgrOzs+9+uZaB/+DCn+RnceHs87gWPAC4c3qSMvD18SmU5pID/7/2vu+3jSw7
U4DRMiQQhB40DyawgWgK3T2jliaKMZGBmTc/7z511EiwesrsUxCg9x+QW4sNokVjOuntQWccw5Ag
CFIvCZMyWOsSy+1SaVyDVcVdZMlmmI4o0/rRVsPzlgGCAINJZs+5v2/VrSIlu7MJto9ZJFX8cep+
9Z3vnHNvSa7WLWsDdyCA1s+unPzLbxiC//Bv76/o/+r/nWv8W/r/cnLlZzUawv/h7zYsjF4SwrV1
xsBKZffKj3/7j7+mQfxP3xr/DyNIAP/6H3/74ytPNoQGApRWfehetWbVN3gIbz7A/9HmN7/+1beW
sF//5rcnV/7L7ibARPDaqEP2AAbWLBrCiCikkwffvfLRP3/7nyqZ/kulf/7oyncfbIAEWpSBEMK2
NWQDgDUC4LoF6aRaefAOFo7fWsKgon7nAU69MLw2anXAbsiuWzZjYJVUhhtP/uKdt958m5l4Qp6/
+f+FxQbNn7z1zl882YTMa1XrhIGbll2z68BA27I2GSUtCzi4ufXgb7PsF3/7i0z7+S9+nmoPfv5A
tf/94NUt/h0/zzA4tmyDwaXbg61Nwj8ueYAWhrAlGFiDmhBrw+rmSqrdwbufrfyM2aefwkaf8btP
zfbxpx9/DPcZ9pd/CTfcPqab9trH7DW6kTekGvhKN3a4/AGe/BV7AsPiAzTbJjZtFgbuBmcghrBl
2zZjIGRlEMRaNW4V+QyvhquUK2gbG+R3TFJsTXmygr/ajXaH3qPdvmO22+aXbmd8hLyEL2pewFaU
w0i1DbxIHK+wgmFtkEutcLm3SpZ7tbEj+QCxOvyjANqAnUVDmCEKVkWAqwkM8fvFHfgro+cyOs+A
EP+awBp9vIN/3+cOAw+ekEETrG5zI9CJLW7qa9rH6GvyWwmO+HTlzjr5cwZr4kDM8MGtTMdD0SPA
VTTgqCEo9RqGcI0BCMF7bwhAEwwE+iHAgHOShexcVKihqzKeOXL6BuahIAmnSoxjAxp/6xo7Kyrv
8M+43FmX3FvL5h5eHUlGQx9wrbwaJx7DzyI5gtxvGkOYMBBDGGAm+diAITlBwt1GmYHXl4eUBvg3
flYIF6URUBkugxqDcE1DlfOOhzLjXnYUb+DvGYEm4WW6dFhVBUWVfRaZ/cOaDxgnQ9gmALIsjCFN
6uo6y8f9tbDMtLAfD1cUQLkmrgruJHm5die5xd6maB1+FX6rpnkra9nQUeWjg2DRW01jH829hF4Y
sbVNFUA7xkBUSpBBBnoaBZkWVrgWDsDDuCbe4XrI84qy644Jw7VYJMuPod4J3glfmcEL95WN9Up5
vUJTiByXAT2Se/GGJYudZKDNEQWjMFdJQqkalbDCkYQb0UKZkzcyUYxpImfK+trKnbX1tTUDv+Lb
mtQ5qnXrfYXOSL11ClqZqVFF0s4AH5Z2JPdSEto6XhoDCXo2o2oVYUzDkClhlQAnczI9u7HhrKjw
kYDjmkixIH/BECm5siIoyJQxtq1xvimyJ76FaN6qnm9XVgxZd50mXkJB/Ee5V01hXw3nnWu0gqH8
s5jkJUOYkNFmgUxrQvhcLUML1ZwseKhzsGrb1ThF1iSwaxq4HPEV/rq+raTxjX3Vmq4aK9S3Rj6l
6KuwsoXVfWbto1mD5l7LZghJBjYSIcxAphhC2VPH1GPSwgqvlzhwjIcEwQ0+0mr1T37wgz+pVpOa
yMRqXZFGRb/uZIUwfy+v8dbMyTbmmx6VUvRt8Phl4zCxj+ReoCDJvRJCBa+hhraDvMx4mJWPZV0o
iUhrQ7hjMoMx8slUaXq6NPXJxtpg0ji4rfX52NoG911ZU3VPK/pMBYYavFT2ajT3MvZphGuQEG7o
ScQWwV6rkQiupWghcSu0kFQ2cMPaqsw4cLs0++FPf/rhbOm2iuBKeppeVcub9QTP1mT5w6J+PUVv
1zak76rgHr6iFn0Z7CNVH7ZldZY7CHSMYASvqt2wAMCG3Wg0qhJA8SYWx3Va2dQyMrLgIdXCMi0S
4WjtH0zd/u9gd6Z+z1o7P+1Etl0bhI6xPfbvcd8/sFH9VO6pRZ+xa5Pap+ZeGaCUcI2GTQEUiMr4
lVoIpwD7Y6MS0uiN5+QK5SCwsDz1hx/iID78g6kLhenFbQ18/wH1/YdTZVIjcO7Joi+VfEz7SO6t
ydxrCYETeAGA23CvM1BAzQtr0h+nFoZqTha1Idp65XbpT/8MB/E//hRieL1fjfgaDXTkrxXf+CtZ
gnvVzKKPBi+lHc+9EjgdQGCgw0J488sYgLF8jEpAS3KT3a2YeIhiWAIWwDA+/I/fW+vXq+g6lrUN
AB9aiTHwP32vgvInuKccrBk+nIyCkKvTKBYQqigSvOoAoN0YcmzHseuA6JdVHT8FyRphoSWySjYP
q+xsr69bs1N/hYP4dGrWllXYN0g8ajjJsm7PTn2Kvm9PzVpiqko7TKNx1Oo89ybgwMCtUrwcZKDT
wCRCEU2hoE2hY1pYraZBKLMaxRCz8O9CJvzz38VMWKED+8YiWVbwJN8y3yQLb1RiupdCPqF9dUX7
EjHcoAz8EhnoUAY6lIGNRhxCsxam1IXJ87peJbXY96Z+Wl3XehVBlQHa5+xYVb+MllGsyNN8D6B7
St0X1z5dAlHzkHBfVh2ngQDCnUN21BHbGIS2ZdDC9LpQnbumHLQ++OHv36xXMQMy+kHPXC6bRGug
8lh9z0bsS8rrvJHEfLterX/wwx9+YMFp1HUvNXUYtS+eQUjVQvFqOMjAhw1AsP4lySqYT5IslEhK
LbRStVA/yxsVy21YSgPAZhB5UhTkuYiJj8mWvMx5TvxZzkNLbTjS2TeY9iF+aCRi/64ODHQdFsIE
UYehl9BCS1CQamF6jxzjYbWiNk/MyhDOhDNl2jqvXzSv0M/S3pbwrqJDWmWykal76dpnQI/FKA3h
+85DyL9DbsN1nftMFB07SUHlRMhJWdojZ9IwduITeFZ466wZbbM2NlgppG0VoXEV81dsyP4sQ5kT
3KvVlaZL07548kB0tiXhHPuhM+Q6GgOxPWnYyTBW5wpJNUPWkOspayem+lARR8GTDcZFZZGHb+UN
8mdZ1E28tqGtapSFFFTi8FZ56i2nk49OmRq0L1E+E2QcEsKUgYgdAOi67n2GKNi2Y1JCvS5U5gst
VmIPlpfJD3e1+RuVTHKKmE1O6BtTUO1tQu8IXndTu/Vs8tUH0z7Ab7shCec+BAgxhNmO+5iPCUlt
Uz6WFFTnC6mAZGJYqSg1YpyLFRaaag3MZTK+0bShZxx5FuR6IXeTHbskdij3qny1yFj3Me2zCXoN
UrsAXm9+eR+Ac90hB+/vf/nmmxjCDsGXxrFRDC1lxktoYWqfTI5/M52LiSWCDPrFta8a1zrT5N7d
gblnp9Z9MvfaBB1EkOCVCGFElHCQEtGUj20xLyG0sE55aOyTbTGizU2uiTFdrFbiT2R0x7aNGH4V
o97Rp+sVuw/3KPlIQSaCyjbOHIjcS7EBFF0asS5E70MCIEW0Dkg6jIMO1ohGEsa1MIOH9p9Zrl3d
JMsim3ezyLKJGKvpJ2Pjn9vM0LtKhfqGatreTk+6dRG6ln0vhX0Npn6ONIYXAIgh7LqCgfRFh+JM
phoMGTmphWYeVipRaTQ/XhjP58eLMzctsy5W2JScKo8DGfuKqso/5dtb0vfsUs3EvTqf7OPLRSns
o3ck9xIBBNCQgW/+DgfQoyFMEXVpFHOz+2hhBg8r1aD4hrRc4Y/slJlzhsVFrJK2O+b7P9v4Vp17
omIxBZeZfQ2Ez3E1vAQDGaIIL8kiDXZnm7RQCGIaD4GJ/gQ7/suXL+PDaPHP7cq6uVyEOs3IsgTP
EjQsq1mK42e5Sd8NgjZecFGvMu4J+nFpz2AfzSIsREkI/86XNuDlAQMVRAm6SEOphQ1eASXxU3NW
XeEhHqZ9r8AGgDZC7vML9wNrkN5Ay87VSmXQd7NH21J9X2a+7YCkFUvUy/ctw2BM7BMR6Qp4GF6I
HYawJynJKMgoS/Kxk6aFtqzZYz1K1bHy6hBGqOWKNz5wbet+Xyw2qxe3ilPXfF9WfMNQqjWFeZx7
hrrFqH2MgIxwwEDXc4CBnufaMqYdxsNzaGFMDwG/mhzDyAjHbzSXy+Unpj5YNzGqUn09BuWL4pu7
5r6XKuQKNctcVqSxj5bHnH0yYgE4EsKegqiIYIdrYaOPFlrkUmuFh/WqK8cgh4AsyOcuw1BKa9br
giuJn1tR+CdPnvC9btf4sdqWKXRj7KP8o3HpiihmeHmsjPE8hYECZhnKqhb25WGt6q7xMYyoNjoy
mi/kYOfEJ+43h99t4VvzPsp93/JAB1OFT5BP0T4snAGMh65iBC8bGeixEP6K7FDeQkGngaxqYToP
qZhYVX8jR8cwohAARgCWK0xAPiksN74x/NZyhnOn+r7VsGtpwqeMj2sf/nMdCqHIsa4nNdAd8gFA
jwB4X8VPQTKhhbbZSERU/fU8yYEjI4kxAA2m8iOXc3M2/pY3beVf2fBr6vSa0Iq7muV7Gnzn5xpY
MaRwj/e8Iu5k6nUUSFxCuK+Agd4jYKDHAbSJHErgHE0LZV1ozMi0E0L8cjCAN1QKjErLT07mRnLT
nk2WIOSEnMgjlQHyifaeGv+mWrXir1LfI6m+L+dmfMeqpXGPjowXfTT3OttKCUPiGGAieG3TEPY5
gARRNYp1LeQ9Mp8v1InIZqyrAcbQ+KiC36g6iNzE5MToaAlFkFcTvIKs0XWWGsWkljb3Wa0xUy7d
IRexUPzQ94jRd477fmQsmcV8n6L7atQK8xS8fPiHIeyzHS7RwxiGXAtlj8zmCw1aWA1uwRjyJaV8
UNEbxVKiND5aeN+3KG/I1Sd0RayuNKup+PH5b/52qgLY11Yr3ie671HNNyljSvnRwmKYknnhtt0Q
dZ9R+1wKDtTNiBcw0PNBAxHHbYooQVCjoVEL6dRYkodWgBy4PF0cNQyBjCGXz5dKOWgLHFqP1bUW
WlrdSlpd2V+Lv7Va9W+n+84pvt9vNFQKyurCUfJuwzVqn0fNZYTzfRcZ6PmMgdv0RQF0qhbSuZoE
D63grzEHjt+YyI2OxsgnrTRdyE+XXdqQYtuC6/T1upSyWkp2YfsZYelnyJwKRnXV/5+K79FM374h
AW/bjpjvYzBua+2bZB9PuoCX7+15QwHwkDOQIuiZtTDJQ702tFzgwGUgwXwxl9OVT7HRyblivlSD
jq6aZJOYpMugoP4Ka8yq7ieK7xT4crnJuRL6bmgVnyhYOGaOzBea9rkSHoLXtk810Pf3fLaDY0du
ni6FYjKRl4Vk3lrWTpbVWoBS9Y383EIxnzcPAIGdXZwsFBcdCSBCQCZHuBGecR4qG31J5BBlQqVa
C+ap73nV92jc9/dvom9oiS0eN/hAuccn491U7RPk8nzCwM/9PS/wh/b8wPc+lwxUWOi5SaMQipys
1IaNYKkAFezEjYVioZAzwpeDdupaeXqicMNrsGLCsmMrVYMaveSMVnQ122e+56XvUZPvGfAduDx0
BBeoPVS6NbP2kWc+ZyCELglhQJAz0BcQqlr4kFczriP6O3rO1NrQfmRjCizNLxSKxbwRvtzoG6ML
u3PFwu83XLtqa2CcHz8lkG3nXmnkDfA9z32PpvguFeYeetuUgNuscGbsc+V8n1H7XEEwzsAAwhcA
DILgcxbTxLwBtVD2itt4oVzD6UznLo9OL84XSlPFnAE+IMEb+fKzhVJh6pNAncG07tliUWJA094P
ZI647+Ik+DY5H0Hf74HvWwFdIVJaLDnXrA8zrn2YL9AI4T4PAgzhAHGkOwTACnYGLXTl2onIyXhI
7uO5PJT6NxcKpenZQmIA+XwOCuziF8dLpUIRB1GTF7+L6e3BGchCmKYX0A/q+4/SfOehwC4+Ad8T
pdWW26DCx7nH5ppdR51xMWkfgQYoxgD0gXyYRDgDA42Cirmm/iTWJ8MxBbXC5fzs0mKhWLpWysdH
AABiH3x0vFyamFhouLyjYlhcxOQsUMOjvt9P9z2S+9HR8a3SRHHBcW274ajLbKYgM2kfw4fipYSw
z3Z4AX2b4KCuhZobJ1Ybwin13OIIDGKpUAQlKiTHALVNodw7WgUAZwBA615sdUWplut8wUdMGsde
U3/1CmPYa0yg75vge6I4ngCQ+j46Rt/fdzycbuGTLVz7XIV9D1O0D2/ungxhP9gbCn2ugbgDSxt6
52VqoTo/y9Ox4/mzo/mZm+VCqYDHrKFHBpHLTR99cbRcKhamLde2+hNMybR93ukGM6MQwqtZvo+f
UN+2Ty4y4A2HKe+68YLE54aoCby8MBgKAgEgvEpY6Xm+HsCmHpmXNCoPu4twmAvl8WIJD3hUHQEd
U/7u6e6TmzCI0vsDAHiuWI7A99RCOZ/tewl9L/qu7TSUtaJk3lW6DlX7fKhZfB6xboDkGwqDMAxc
hiixPa6FsqhJ9MiaXFAeQvfdXsrnSjfKxfHpAp1SHxWjIIXE6I2zo50n88WJQnE+SLvg4YIWEd+f
Zfk+3gXfxYnifMuFms8QUCJxaOxTtG8PwxVYxhkYAAPVEBbA7TES+kptbdBCpW6C+21nzyvmirN3
r+WLM3m2MDsiOnloFabOTp/sPJmBQUz8yH69FGx4O8T3bIbvZ7vU9w3HY5OmmvDpECrSR7XP2/NJ
iIoQBgYGjIGhxsBA08JYXZjCw4dIQdc9mMwVppYXoGWfzrOV7ZFRSgUYw+TZ6dHObhkS4cTE5K3A
tl9nDDvtqUzfX58eNXbvlhDAydUQD1aPI2cQ7aP84wCGoR/6CGAQfi4BxHfGtFCpC7N4CDHcupHP
T94ol3Lj098v4EUBl8kIChPQX+UXXgIBy8/mJ3AQ06tB4/XhB62QG6LvHxHfs6rvovD9GfM9sxq5
jYTwaUWvUfvIzQ8kgBDC4RAJZMrAUEKsaaESylk8dFyvVS7kStPlucJoYfraXGHkMgwiXyjduFYs
vnv2SyBg+d4u9PPF4swSNHNWQzdxWWfDMFvb4DPH6hyenAwCAMF3cbJ8jft+Q/F9SnzvMN//zQ3w
bDuJqeZE1OraJ801hrAbBKGIYFULYzkZrwgx8rDhhZVirlB6dxX60cLkzPz8NQiZ0szC3Z0nAB+I
0Nbyk/kCDGL2lt/C6wQ0nGhH0gBcOV4NZZPvtZI5B9fRgrL0XZK+t3Z3ue9nC4WJUnF29YvIdxsm
7nkebzt8s/YRHEXEhoidCmAYBjHDmRrfTzQosjvUsnHDDdpzeSgklucK+cv50vTcza328enZ2dnX
L+HudLe8uFXGIvvarbDtuUkiiWvc2aZCqE0/xoxMCj2KruVymu9nxPdL7vse9b36tBd4ToJ7rqnn
0LWPPNkNecS6DMBQAojgKtixf/TLPN/TIKR5SuMhRMXzhXwO+vnyZD4/AnyYnl/eenJ0SgwoML+8
OwlRdW0V8PPwF80a2xQxtp3HBLL0UlDIqr003xC+4PsW8T23Gvb8QAlfxr14BNOGjGmf1LWQMlAF
sKWEMEEQd/sMQY9se3sQywRBhiTFj5fYAsWHrhfdmsjnJ4qz5RKWX/ni5NzC8t3dZ8fHPaDA3M3d
aSDoHMHvIXZT23Bztrcdtp3H+GcQv20yy9tangDRK84kfB+h78Un4Bvwe9ILfAGdIB1DUcabxwaO
mSBgMSzgEVk4NDAwVHgIrR7noi+aOz9WXHsyeTle0IGjz0O/uVqCDDgOYvTuzfLOs6Od1Zs3vv/+
FpCjeKMcdnyv0aAT6Pw3Ay5mjly/aDh+RH3PqL53j452ysT3FPH9pLfr67KnDkbOuiB+MfYxBDUG
toKhlgJgGDKKaumE4Bd4PmegCGXOQTHn4IIIzuTJKCZvXRuHx9Lktfmbt8o/eX9u9tqt5SKI1A3g
n+/zWTBtRvj8poBvA/1nxtF3YXKZ+C4S35+tLs7NzlHf75bbvdD3YuInqz9OQBZulDwieBm1BF6P
KANbYasVPpKUDOlbtExC72RZY2jzyJ3j+e2b2MyPQ6qdvzVdGC8US9Ozc+/Oz91Y+mwuP5qbmC+H
bdBwm7UA2hXFci1sYPzEQo1ru257EX3n0ffyZCHPfN8A32X0XZwvt3qQAGJ0UypmWbbogyd8UsDh
hAPswjgDxduCGIaJskZr8zzBwNWJQmF8HBAslOb/eH5uenpmbn7p1mdLc1jP4hiAf3wKSa7vXTCC
2eUrFEwPfee57wXue7m8LHwT/NTalWeOeNlCs6+vlH8UEYaPYCAAGAEDW490ABlRBRF9JZUrMqu0
eUJLQvfaZAkwBMtjwp1fWi0vzc9AcYaZcb7c7gQ+di2u0RyBR4q58QlQWUc1XN9J8z1KfQN+jxwj
+cSo9uJlSyC5FwiAKOEgdCMSwk01piVyIc/bTAxZixfIc+XF9BDOaPC0HS5hETtBhsGnQ2AIkBZh
DMg/h8evfhGiNjWRjl/iM0QJEEAvDHe57/F8TvEN1c18rd2h8aukYNmuUe55geCeryQOBUaNgU1k
YDNscga2Qs0CfqfLAXkmeai3KtDNRM96x1556dp0aWKCT25CN1wqAX5PI6Cww6e0TRQ0Xc8T7xhT
XnJ85vsm+C4WYr5rnU4QPIqnW8E92ujGBypETzeK1yPKQAjhiCaRRxjSCQzVk8A8ib4kqYcu9oNh
1D3uPdv5r+9Nl6CdQoMRlCbf2+q0A9EEOMoKFeWVWNPJYKBYdNRpyL4OirewdYC+F9+bnlR8T4Hv
Ds8frtbvcu756nSBL7nHEoIKH2dgC+UPAIyi6BGP6Th+gSqFcR6a9ND1sPKEAqnTO+7ZNShfStSm
39vqAX7pBMqknoFvpp0ewSBsd5K+AT/f9bR6RVRm6qhkzWfQPoQPyxZKuGYEQTwUtSK+IyR5OYYh
/So1JwseBpyHvspDPMfkM63oea933Fh6f3Z6anLmj7d6T9UcaA5Px83goPJ6+pdQ9Qrbz497x/eW
3p+ZngbfjV5bxU+bcfHYND0X+Vje1UO4RbYmZSAAF0VDT2GglIG4A+FtmbQwRkRf3pl5CMeFsEft
3mnPayzeWNzpPfWD2BzOeTg3iPGZZBIDAfg+5r4Bvz2XxaxqsakTLe3GucfYJwkHIfy0hQyMhCg2
GXitBA31nKzUhpKH8byMwURABB72nvTau4EcYnzoDw3XQ/Wzhwb8xJyvF+zi8RLfTwG/0FVznUi6
gaHmC2M46uxDECnhggixG2q32u0ooAxswr8W5WEi88R56Ou6EeOhOFaqAE/a7ZBouFjn82Irz8lM
m7UZ1h/12RSSK3wqZO1OMwzwfGrk25MTfMmaz5R5aXBGBCRKuDZgBwA22yyEgxYLYaqFCQyFFIY6
B3nDHOOhwNBnMuoJikgGmi8BO0fMevplLPFLWnwmZTTb0k0WfFrSDdTxJYKXah+UzKGIWMLA5hDk
4HabMZBaEznYSmqhEIUgLS/H+2U+h6NfLOKm/nBuczN/xMsIWJMrDodcS2VIumrNlwBPaB8FqCUY
2GzTEG7zJBK1aAQ3FeANGIK7L+SUl5BCvgzgirwcu1zJsJ7iua/CQaIBTpx2qldfzo/KJSLOPaVi
FjWfOYqZ9oUEHh6xELrtp0PtiGsg7GgTXWSWlpNlfWRMYWTeRs91lI/uQCw6LwWNMyuP9CigWO0p
kyyp3EtkDmZU+6hBxL4gIdwmSQSN7RDAAdDw0WZozMlKbahhKDsictmwry5umXjoadOK3rm555rB
l+qra56nJFyl4FO5l8y7RPtaQvvgRliGDHwREOgIAxmAZAcPc4CcxjNNKqk5OUUPfamJfIVBXab2
fQXYVzJfLmBItjNfAamTA54sfDE53597dNBU+MJWk4HSwqhleCGAEQJIdhBEI4IeDWP6SfFNCdtV
0vEXyT4lkKK9J7snEwv9V8YvMTlFth0PKhW4JwiKGYPA12bog1BybzeedWnexQeWGiIGTzt69EJh
oIIoQZfxsNU3Jys8DOJ9ik+Om02DkUOGnx/vHwbxVkD++Ihtrqr/8Y3p26Pkx+mr7KKUINg/2Yce
7fBk/+QQaxnv8WPYcD9vCdSZ42TKoNon8i6FQ4AjGKiFMNmB8AoetmRObplzsiybEn3KISPg463h
qycebOQ/K94JXF0bDVHsp+PnJxjnCyXYPzw83CeyGGyhq6W/39m/PjY8tni4A97Hhn8SDF89HB5r
RWNwPIr+pZXNZLyoYxRHiYuKVzvSGEjhjaQUUh62GA/DgXnoB1tXSXPkA4CXrp7sDI+9HLs0BrcT
pKZPfjUgzdgkSdpmMHDzNz8BrIbHtnAxLdi6NAyna+nkOnscHj4ZvnR1+dL1FjycDMNBGAs+Vq7w
tCuy7lOOG4GH4fW2roESQI5hpGBIiqC0nCz0MJQ89ODY3z8k6iMBHD55OTx8KC44AW3c26OLzEIi
uUz6aZun/ezTNV2isvvDly5dGjvE3QFQ7pfe8NgvweXJCXlcBkpeHfaQmiEBMJV7Icu7JIOQVNBm
tYtEUQvhjoqoiqDQQqoDTfZ16TxUumXvcBjJ5nMAPcLAYTj/hzu+2ggqLUwg02S6BaKmU+o6IrGH
1y9dGl4G4QsQwLHu4fAwnK/9u38P9Ls+TOg5fAJygk8ghEVPFRhrvkTeVUFR8OoIBr6tMJCFMI/5
iMmAlpNNmTngmogEvHRpESnoP25cGvvV1iUawtf3ZT4MZFHGKOmT39vbS61u6Gu8ptMuX4EfD1Eg
dnzGwF8tEZfuy7uw9zPg3yJsAOD168MyhLNrPpF3OQXbCoBvv/3iMWVgt93ptB/jDg1AEe4UTCUn
05yewkOCox+EGE/DIOlIRhjY8KWlk7FLJyeHvqF/jpWOfpBufvrrQMHhpX2uGsPA98/2Ebjh4eXw
kEjfpesn/4s8xgBkY+HcU8Q/aqcYY2Cn3RUhbACwLdKOlpPRZTODh2HoR5+NoW09Bjr60RYEzfV9
yIg7vLZRLqGTj2JSOCOEAzmBotMX9+1cZ+CG3tWxsat39719zCwQ1ofXx5b2r455zd2x6yeLY9cP
jd0u4x7vd2nPQbSv3UwAqDKw2+k8NgMoeEi+qil5yFqUVB5GJ2g8sE8I9Q5P2FVLadwS0ia3QJvo
UTY/OSMZBIeiuUDvEZ48eNz3wt1D+Ikcz0l3t3ty+EVc9ShizUiajEBV+3QAO11kIITwAd3xN2mE
pRxsyz45wtWUZpYe7u5AE8DzMqlwQ9yCIMwOT86tdP4FvDJPnguPN7bQgex43DVi6u2Af2w1dr+A
Q9vV2jVWYsBZZ62ryr2UMGYAthHAZ+2DbpcysNNO52CsTzboYSstorUMHcT2v5KF8dnP9Mok2ei2
2E3We0KxMrhHMi+N2McH3fYzGsIHj1lMp0Go5uQoRQ/TNXFXlojazMOeWD58JfwCGe/qOSFo7qbg
J7IHLfhYLEe85otSuacwsIkh3BnqtXtdhiik4w7YOXnY4pCaNDFIrRX1tQIO9YCb/PIg7OchsbKm
dRsx4YuSw43RD41G7ONur/PsYKjX6fW6Ee6IDiCkKUfPwcMo4jxsha2s3KzVitpUcHhBCoYx9vYP
YV7s0SMG4WP1HhlHW9Z8KfB1CDTdDmVgBKFLGNjt9SKKKFoqBfvxsNnUedjKRlKHNLyQBQPKXksp
9iKKlij4RKXW1zqEfwDRAWNgD8jXHeoBAXsshA/wbQcM6Pa59JD0y2zepp8mpknkBSiI+PkD4KcU
ezySaZcqdE+g2cyC8KBDwpjgFfW6wL0hvGMh3CXwdhgPO4PwUK8P6byNWJvK6FcuSLl+dDQvaGia
J6FqsUm+aADuUenrEoR4xEZdQBAY+KzHdwAVATmqgwfpWhjjYVvlIZs/FLltcB6+dpMr24rmiQk+
CiebYeGRnAXiAWpfp3sAILEkEgFwvWcYwgJAtG63Kyg4MA95v9ySNSLRRKVOPJcuXohvitYpvDNo
HqVhVq7V826X3kD7DgA8Fa82hDCiqFKy0+t0DjDYDxgDB+Eh75dZPSM0MV4n4sBbYdhqfUOcU7Ft
iYk9pnmceS152LzZ4Lr31JR3CRCYH5BViFFPMLBLAVRCmBvCzXNyJzsbc89RMjfLOlHXRa0JfVXU
lG9qab0t9a7WeS21QnmaXfBR8rUp9ygcAhw1YocIamIH0UjOQ5mTsyobuVQQy82yTqS6KFb4VQa+
WlDrV/CwrybVQJM1ufJQVOYpFMwsWyj3AAhgXoeDo+DVpWWMpoE9ysMuRXOQnMzOY+xoYlxsCW3U
6NgKY8Q5nyk6J7QuiufayFgbR9kFX5ulXWocFf6gMTABIH0bQRvuB8nJAsLkKRZ1Pk9+gi5NzsVW
Rokc30yX7LEuSL0MTZ6gFg/c2GH1YR4ddEfm3S6hG4/iKEUDJX4cb3YSBuRhUhNRpJvtlqaKJnVS
eRllUC5S9C3Sqs9mZLCmgtQAmif7DVbzYd6V3JMpoi8DGQHxM5jCaY/cGYCHBk1s80HqQETk8psw
kvxjMtnM0LymfJuie7hsGEVxpFXvAzFPpg5W83XbZPiUe10VnQEAlFEvasMD2qgMykPDwRqUKUrs
M72kvqWV/lKisY0G0jxN9xTudXpJ7p0HwFhOJuUhKYtUHsaP66nyQlOZW5Oj0/N0JCRSrP5lhHAk
rlLhi7bqS5rWqXUexLLpEJURdLR+g9d8TMESuGgAPs8AMM7DA66HmTyMUn56ytcHlOVnPrEdndMo
FYmMNjWqR/HTGA2QejsdXfc4aM96KSbwOiYMfJ4FYKI2NPGwjya2FSVqt2PT51Ii1S2VfxEnm4zZ
ts450/xo33qvo3JPqfm66QDu95B8Q8eAYm8/C8A+POwMjKSBAlH6G6OorW7RgF8Ztc9hnQ6XPcG9
Xrzm68fA58jAfYpolqXysN2Xi09jiaRp5ONFra1SsBmj3dMsxNmpp/Ue5143XvMNwMDj4+jFW2+/
aPf6mZGH3f7zNmm8iExQD7LFyTq4S3WCD6vkhO6l5F3dgHBvvdg/xuhFAI963RfvXDnt9voba08Y
DzusPux0BuBhVrlzYe5F54xZzbrk1u52me51WJD1+iHxvHt65cdfdY9JCB/BPYD4f77z0WnUI/Hc
j4XG+rBL6u1za+K/qnW45skul2DWGUj3BHqQc7/66Dv3j3tHlIFHx0jBs+9eOT3t7kfR/v7gFHgc
PU5Y8DgI4P7fosGxmQyGMbDtAz773dPTK9990SXEO6YaCGQ8vXLlo9MXF7SvX/x7tAse9VenH125
coqBe9x7fjR0TA1+fOs7V958+xu1Nwfa9Y34eZ3ffuU7b51S3oENnR5zO/v8x2+9/a+O4L8/P2+9
8/kZx6x3OnT6nP/w/PTFtzaInR0fCgDPhs4wizATM7DdfW7R/vnLC8wtUfQ41XieIdtryA3iq9Jd
4uGcJ1nIpEHzBmSOfYmOAKx3fDb09VnvOGbYohyxeuZ5byATc9+kRsRpNFknarWivMTkgs1fVpGi
TuixYgoXNESh1+105aF2BxvZcwIByRewxZB6fgYMfHmaQPBYsrI3SG1o6lVYzdjtKbViVxSOZKVV
NToTzEbdSd864n365+FcdbpaeRfHqds7vz2Hou843XqnLxHAl6fGF/HzR+I0ZNkzfSmFg0YXATo9
ClZ8xUH00aaZzfQt/cKBOLk75Dz1OurEXneQPkPnXq9HQDg2IXn6EgHEv5FpAFBn6/NznbhuRpgf
dDVTfuS8jHFT55nWRyQt3tSqp7h7HhIC954f97Gzl19jCCOCL89OzRj2LmhdVWwIF7sCFxqDsh99
fa2a1qvpMF8shDkTDdicEtjOzv4v5ZokqpWXElQAAAAASUVORK5CYII=
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACMAAAA/CAMAAABdE4GLAAADAFBMVEVWW1xJTUtDSkNERkw7RTZH
OmE9PFQ6N1k0NUAvOCpKMDk+L0EyMEUvL0AvMC4tLj8tLzQrLTIqMCgoLSwoLCw8KTArKkEqKjUp
KzIpKi0oKTMoKi8oKDAoKSonKysnKS8nKS4nKS0nKDQnKCwmKS4mKDEmKC4mKC0mJzAlJy4mKCol
JywmJyogKR81JSknJj0lJjElJiwlJikkJTAkJiwkJSwkJiskJSskJSkjJisjJS0jJSsjJSojJC4j
JCwjJCsjJCojJCkjJCYiJSoiJCwiJCogJSwiJCkiJCgaJBcnISciIy4iIywiIysiIykiIygiIyUi
IiwhIyshIykhIi0hIiwhIishIiohIyghIighIychIichIiQhISwhISggIykgIiogIikgIiggIicg
IyUgIiYgISwgISogISkgICsgISggIScgISYgISUgICcfIygfISofIScfISYdIykfICofICgeICgf
ICcfICYeICYfISUfISQfICUfICQeISMeICUeICQeICMaIRonHyAfHyofHygeHyseHykeHyceHyUe
HyQeHyMeHikeHiMfHCgdHigdHiYdHyQdHiQdHyMdHiMdHiIdHSodHSgdHSYdGyQcHyQcHiUcHiMb
HiMcHiIcHScbHSQcHSMcHSIbHSIcHiAbHSEbHR4cHCccGygbHCQbHCMcHCAbHCEbHCAbGyAbHB0Z
HSMaHCEaHB8VHRQaGyQaGyAaGx4ZGyAZGxwXGx0aGiQZGiQZGiEaGh8ZGh8YGh8ZGh4YGh4YGh0V
GhscGSYZGSMZGSAYGSEYGSAYGR4YGR0YGCAXGR0XGB8XGB0XFyMXFyIXFyEYGBwXGRsXGBwXFxgW
GB4WGBwWGBsUGR4WFyEWFxwWFxsVFxsWFxoVFxoWFxcSGBEWFSYXFiEVFhwTFhUTEx4QExEPEBcO
DhUNDhUNDRYNDhIMDRALDQ8LDBALDA8KDA8LDA4LDA0KDA4LCxALCw8KCw8KCw0KCwwKCg8JCwsJ
CQ4ICQwHCAoHBw3F5Xj4AAAHuUlEQVR42m2TD1gT5xnADyFP0LH0wJFqI4JSCDE+MDQGFk4MmnCi
SESsORJtkVsISlzhBIUYF7qhwCmFyD+3YtFoiiBWCGCssJRsdUqMmUUGVXD4r6C1QObEIka37w7W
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
X+TiQ6TTuHTpAAAAAElFTkSuQmCC
endef

define RICOCHET3K_KNOB_SVG
<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" width="8320" height="128" viewBox="0 0 8320 128">
<defs>
<radialGradient id="sh" cx=".5" cy=".5" r=".5"><stop offset=".55" stop-color="#000" stop-opacity=".6"/><stop offset="1" stop-color="#000" stop-opacity="0"/></radialGradient>
<radialGradient id="bd" cx=".5" cy=".38" r=".62"><stop offset="0" stop-color="#34353a"/><stop offset="1" stop-color="#111114"/></radialGradient>
<g id="k">
<path d="M21.4 106.6A60.2 60.2 0 1 1 106.6 106.6" fill="none" stroke="#fff" stroke-opacity=".11" stroke-width="5.8"/>
<ellipse cx="64.0" cy="67.0" rx="51.0" ry="52.0" fill="url(#sh)"/>
<circle cx="64.0" cy="64.0" r="46.0" fill="url(#bd)" stroke="#46484f" stroke-width="1"/>
<path d="M105.4 64.0L109.5 64.0M104.8 71.2L108.8 71.9M102.9 78.2L106.8 79.6M99.9 84.7L103.4 86.8M95.7 90.6L98.9 93.3M90.6 95.7L93.3 98.9M84.7 99.9L86.8 103.4M78.2 102.9L79.6 106.8M71.2 104.8L71.9 108.8M64.0 105.4L64.0 109.5M56.8 104.8L56.1 108.8M49.8 102.9L48.4 106.8M43.3 99.9L41.2 103.4M37.4 95.7L34.7 98.9M32.3 90.6L29.1 93.3M28.1 84.7L24.6 86.8M25.1 78.2L21.2 79.6M23.2 71.2L19.2 71.9M22.6 64.0L18.5 64.0M23.2 56.8L19.2 56.1M25.1 49.8L21.2 48.4M28.1 43.3L24.6 41.2M32.3 37.4L29.1 34.7M37.4 32.3L34.7 29.1M43.3 28.1L41.2 24.6M49.8 25.1L48.4 21.2M56.8 23.2L56.1 19.2M64.0 22.6L64.0 18.5M71.2 23.2L71.9 19.2M78.2 25.1L79.6 21.2M84.7 28.1L86.8 24.6M90.6 32.3L93.3 29.1M95.7 37.4L98.9 34.7M99.9 43.3L103.4 41.2M102.9 49.8L106.8 48.4M104.8 56.8L108.8 56.1" stroke="#08080a" stroke-width="1.3"/>
</g></defs>
<g transform="translate(0)"><use xlink:href="#k"/><line x1="55.9" y1="72.1" x2="37.3" y2="90.7" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="55.9" y1="72.1" x2="37.3" y2="90.7" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(128)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 18.4 103.3" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="55.3" y1="71.5" x2="35.4" y2="88.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="55.3" y1="71.5" x2="35.4" y2="88.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(256)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 15.6 99.9" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="54.8" y1="70.9" x2="33.7" y2="86.5" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="54.8" y1="70.9" x2="33.7" y2="86.5" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(384)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 13.1 96.2" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="54.3" y1="70.2" x2="32.1" y2="84.2" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="54.3" y1="70.2" x2="32.1" y2="84.2" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(512)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 10.9 92.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="53.9" y1="69.4" x2="30.7" y2="81.8" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="53.9" y1="69.4" x2="30.7" y2="81.8" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(640)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 9.0 88.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="53.5" y1="68.7" x2="29.5" y2="79.3" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="53.5" y1="68.7" x2="29.5" y2="79.3" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(768)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 7.3 84.3" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="53.2" y1="67.9" x2="28.5" y2="76.7" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="53.2" y1="67.9" x2="28.5" y2="76.7" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(896)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 6.0 80.1" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="52.9" y1="67.1" x2="27.6" y2="74.1" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="52.9" y1="67.1" x2="27.6" y2="74.1" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(1024)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 5.0 75.7" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="52.7" y1="66.2" x2="27.0" y2="71.4" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="52.7" y1="66.2" x2="27.0" y2="71.4" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(1152)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 4.3 71.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="52.6" y1="65.4" x2="26.6" y2="68.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="52.6" y1="65.4" x2="26.6" y2="68.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(1280)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 3.9 67.0" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="52.5" y1="64.6" x2="26.3" y2="65.9" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="52.5" y1="64.6" x2="26.3" y2="65.9" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(1408)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 3.8 62.5" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="52.5" y1="63.7" x2="26.3" y2="63.1" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="52.5" y1="63.7" x2="26.3" y2="63.1" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(1536)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 4.1 58.1" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="52.6" y1="62.9" x2="26.5" y2="60.3" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="52.6" y1="62.9" x2="26.5" y2="60.3" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(1664)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 4.7 53.7" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="52.7" y1="62.0" x2="26.8" y2="57.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="52.7" y1="62.0" x2="26.8" y2="57.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(1792)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 5.6 49.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="52.8" y1="61.2" x2="27.4" y2="54.8" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="52.8" y1="61.2" x2="27.4" y2="54.8" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(1920)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 6.8 45.1" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="53.1" y1="60.4" x2="28.2" y2="52.2" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="53.1" y1="60.4" x2="28.2" y2="52.2" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(2048)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 8.4 41.0" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="53.4" y1="59.6" x2="29.2" y2="49.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="53.4" y1="59.6" x2="29.2" y2="49.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(2176)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 10.2 36.9" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="53.7" y1="58.8" x2="30.3" y2="47.0" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="53.7" y1="58.8" x2="30.3" y2="47.0" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(2304)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 12.4 33.1" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="54.1" y1="58.1" x2="31.6" y2="44.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="54.1" y1="58.1" x2="31.6" y2="44.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(2432)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 14.8 29.3" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="54.6" y1="57.4" x2="33.2" y2="42.3" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="54.6" y1="57.4" x2="33.2" y2="42.3" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(2560)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 17.5 25.8" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="55.1" y1="56.7" x2="34.8" y2="40.1" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="55.1" y1="56.7" x2="34.8" y2="40.1" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(2688)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 20.4 22.5" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="55.7" y1="56.1" x2="36.7" y2="38.0" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="55.7" y1="56.1" x2="36.7" y2="38.0" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(2816)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 23.6 19.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="56.3" y1="55.5" x2="38.7" y2="36.1" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="56.3" y1="55.5" x2="38.7" y2="36.1" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(2944)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 27.0 16.5" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="56.9" y1="54.9" x2="40.8" y2="34.3" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="56.9" y1="54.9" x2="40.8" y2="34.3" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(3072)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 30.6 13.9" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="57.6" y1="54.4" x2="43.0" y2="32.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="57.6" y1="54.4" x2="43.0" y2="32.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(3200)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 34.3 11.6" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="58.3" y1="54.0" x2="45.4" y2="31.2" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="58.3" y1="54.0" x2="45.4" y2="31.2" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(3328)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 38.3 9.6" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="59.1" y1="53.6" x2="47.9" y2="29.9" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="59.1" y1="53.6" x2="47.9" y2="29.9" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(3456)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 42.3 7.8" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="59.9" y1="53.3" x2="50.4" y2="28.8" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="59.9" y1="53.3" x2="50.4" y2="28.8" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(3584)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 46.5 6.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="60.7" y1="53.0" x2="53.1" y2="27.9" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="60.7" y1="53.0" x2="53.1" y2="27.9" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(3712)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 50.8 5.3" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="61.5" y1="52.8" x2="55.7" y2="27.2" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="61.5" y1="52.8" x2="55.7" y2="27.2" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(3840)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 55.2 4.5" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="62.3" y1="52.6" x2="58.5" y2="26.7" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="62.3" y1="52.6" x2="58.5" y2="26.7" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(3968)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 59.6 4.0" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="63.2" y1="52.5" x2="61.2" y2="26.4" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="63.2" y1="52.5" x2="61.2" y2="26.4" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(4096)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 64.0 3.8" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="64.0" y1="52.5" x2="64.0" y2="26.3" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="64.0" y1="52.5" x2="64.0" y2="26.3" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(4224)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 68.4 4.0" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="64.8" y1="52.5" x2="66.8" y2="26.4" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="64.8" y1="52.5" x2="66.8" y2="26.4" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(4352)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 72.8 4.5" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="65.7" y1="52.6" x2="69.5" y2="26.7" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="65.7" y1="52.6" x2="69.5" y2="26.7" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(4480)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 77.2 5.3" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="66.5" y1="52.8" x2="72.3" y2="27.2" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="66.5" y1="52.8" x2="72.3" y2="27.2" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(4608)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 81.5 6.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="67.3" y1="53.0" x2="74.9" y2="27.9" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="67.3" y1="53.0" x2="74.9" y2="27.9" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(4736)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 85.7 7.8" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="68.1" y1="53.3" x2="77.6" y2="28.8" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="68.1" y1="53.3" x2="77.6" y2="28.8" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(4864)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 89.7 9.6" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="68.9" y1="53.6" x2="80.1" y2="29.9" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="68.9" y1="53.6" x2="80.1" y2="29.9" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(4992)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 93.7 11.6" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="69.7" y1="54.0" x2="82.6" y2="31.2" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="69.7" y1="54.0" x2="82.6" y2="31.2" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(5120)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 97.4 13.9" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="70.4" y1="54.4" x2="85.0" y2="32.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="70.4" y1="54.4" x2="85.0" y2="32.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(5248)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 101.0 16.5" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="71.1" y1="54.9" x2="87.2" y2="34.3" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="71.1" y1="54.9" x2="87.2" y2="34.3" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(5376)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 0 1 104.4 19.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="71.7" y1="55.5" x2="89.3" y2="36.1" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="71.7" y1="55.5" x2="89.3" y2="36.1" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(5504)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 107.6 22.5" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="72.3" y1="56.1" x2="91.3" y2="38.0" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="72.3" y1="56.1" x2="91.3" y2="38.0" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(5632)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 110.5 25.8" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="72.9" y1="56.7" x2="93.2" y2="40.1" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="72.9" y1="56.7" x2="93.2" y2="40.1" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(5760)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 113.2 29.3" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="73.4" y1="57.4" x2="94.8" y2="42.3" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="73.4" y1="57.4" x2="94.8" y2="42.3" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(5888)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 115.6 33.1" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="73.9" y1="58.1" x2="96.4" y2="44.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="73.9" y1="58.1" x2="96.4" y2="44.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(6016)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 117.8 36.9" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="74.3" y1="58.8" x2="97.7" y2="47.0" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="74.3" y1="58.8" x2="97.7" y2="47.0" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(6144)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 119.6 41.0" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="74.6" y1="59.6" x2="98.8" y2="49.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="74.6" y1="59.6" x2="98.8" y2="49.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(6272)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 121.2 45.1" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="74.9" y1="60.4" x2="99.8" y2="52.2" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="74.9" y1="60.4" x2="99.8" y2="52.2" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(6400)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 122.4 49.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="75.2" y1="61.2" x2="100.6" y2="54.8" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="75.2" y1="61.2" x2="100.6" y2="54.8" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(6528)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 123.3 53.7" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="75.3" y1="62.0" x2="101.2" y2="57.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="75.3" y1="62.0" x2="101.2" y2="57.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(6656)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 123.9 58.1" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="75.4" y1="62.9" x2="101.5" y2="60.3" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="75.4" y1="62.9" x2="101.5" y2="60.3" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(6784)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 124.2 62.5" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="75.5" y1="63.7" x2="101.7" y2="63.1" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="75.5" y1="63.7" x2="101.7" y2="63.1" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(6912)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 124.1 67.0" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="75.5" y1="64.6" x2="101.7" y2="65.9" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="75.5" y1="64.6" x2="101.7" y2="65.9" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(7040)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 123.7 71.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="75.4" y1="65.4" x2="101.4" y2="68.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="75.4" y1="65.4" x2="101.4" y2="68.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(7168)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 123.0 75.7" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="75.3" y1="66.2" x2="101.0" y2="71.4" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="75.3" y1="66.2" x2="101.0" y2="71.4" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(7296)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 122.0 80.1" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="75.1" y1="67.1" x2="100.4" y2="74.1" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="75.1" y1="67.1" x2="100.4" y2="74.1" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(7424)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 120.7 84.3" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="74.8" y1="67.9" x2="99.5" y2="76.7" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="74.8" y1="67.9" x2="99.5" y2="76.7" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(7552)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 119.0 88.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="74.5" y1="68.7" x2="98.5" y2="79.3" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="74.5" y1="68.7" x2="98.5" y2="79.3" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(7680)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 117.1 92.4" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="74.1" y1="69.4" x2="97.3" y2="81.8" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="74.1" y1="69.4" x2="97.3" y2="81.8" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(7808)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 114.9 96.2" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="73.7" y1="70.2" x2="95.9" y2="84.2" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="73.7" y1="70.2" x2="95.9" y2="84.2" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(7936)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 112.4 99.9" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="73.2" y1="70.9" x2="94.3" y2="86.5" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="73.2" y1="70.9" x2="94.3" y2="86.5" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(8064)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 109.6 103.3" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="72.7" y1="71.5" x2="92.6" y2="88.6" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="72.7" y1="71.5" x2="92.6" y2="88.6" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
<g transform="translate(8192)"><use xlink:href="#k"/><path d="M21.4 106.6A60.2 60.2 0 1 1 106.6 106.6" fill="none" stroke="#7d6bff" stroke-width="5.8"/><line x1="72.1" y1="72.1" x2="90.7" y2="90.7" stroke="#97ff38" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/><line x1="72.1" y1="72.1" x2="90.7" y2="90.7" stroke="#97ff38" stroke-width="4.5" stroke-linecap="round"/></g>
</svg>
endef

define RICOCHET3K_FS_B64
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
CKal3UwAAAAASUVORK5CYII=
endef

define RICOCHET3K_MANUAL_B64
JVBERi0xLjQKJdPr6eEKMSAwIG9iago8PC9UaXRsZSAoUmljb2NoZVQzSyBtYW51YWwpCi9DcmVh
dG9yIChNb3ppbGxhLzUuMCBcKFgxMTsgTGludXggeDg2XzY0XCkgQXBwbGVXZWJLaXQvNTM3LjM2
IFwoS0hUTUwsIGxpa2UgR2Vja29cKSBIZWFkbGVzc0Nocm9tZS8xNTkuMC4wLjAgU2FmYXJpLzUz
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU5KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjMx
MDgyMTUyKzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMzEwODIxNTIrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAz
MDAKL0hlaWdodCA1MzkKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyNTgx
MD4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMAAwICAwICAwMDAwQDAwQFCAUFBAQF
CgcHBggMCgwMCwoLCw0OEhANDhEOCwsQFhARExQVFRUMDxcYFhQYEhQVFP/bAEMBAwQEBQQFCQUF
CRQNCw0UFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFP/A
ABEIAhsBLAMBIgACEQEDEQH/xAAfAAABBQEBAQEBAQAAAAAAAAAAAQIDBAUGBwgJCgv/xAC1EAAC
AQMDAgQDBQUEBAAAAX0BAgMABBEFEiExQQYTUWEHInEUMoGRoQgjQrHBFVLR8CQzYnKCCQoWFxgZ
GiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoOEhYaHiImKkpOU
lZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4eLj5OXm5+jp6vHy8/T1
9vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAAAQIDBAUGBwgJCgv/xAC1EQACAQIEBAMEBwUEBAAB
AncAAQIDEQQFITEGEkFRB2FxEyIygQgUQpGhscEJIzNS8BVictEKFiQ04SXxFxgZGiYnKCkqNTY3
ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqCg4SFhoeIiYqSk5SVlpeYmZqio6Sl
pqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2dri4+Tl5ufo6ery8/T19vf4+fr/2gAMAwEA
AhEDEQA/APzsiiCgZGWNXbfTbu7TfDazTJ03JGSPzpdMtlu9RtYH+5JKiNj0JGafPcTandlnY4Lb
UjBwqDsoHYCuyMU1dkCjQ9R/58Ln/v03+FL/AGHqP/Phc/8Afpv8K7m7+Bfiy2aWL7NaTXUa7jaw
X8TzYxnhN2TxzXFQ6M01je3JureA22zNvNIVll3HHyLjnHU8jArvq4GrQdqtKUd99Nt910AYNC1H
/nwuf+/Tf4Uf2FqP/Phc/wDfpv8ACq32d8MRuIHU84H1pUt5HbaN7H0GSa4+WHZ/f/wALI0LUf8A
nwuf+/TUHQ9R/wCfC5/79N/hVXyn/vHH1qaCxlmuI4huWR2VQGyOScD+dCjFvRP7/wDgASDQ9R/5
8Ln/AL9N/hS/2HqX/Phc/wDfpv8ACrvibwveeFtbvdKvChubOTypGhYsm7APBwM8GsoW0hUn5iB1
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
KQaXzCn3LpG+EAI8zDcqjtFRWsF/JRuSWVa9XCJ9h9IkTrFzcSXEYJQhHa1rACbjUcEHcObieQwL
6lQIyawkQaLSTieKxb4d3DmtovH5IN/8kYeRB747fNfzwf8DI61frgplbmRzdHJlYW0KZW5kb2Jq
CjEwIDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCA2OTM1Pj4gc3RyZWFtCnic
7V1dj904cn3vX6HHJMDKLBY/AcOAu21v8jABdreBPE8mM4MEu5PsZBbIzw/ULemSok6LJdG6t709
D4atOxK/isWqU6eKveb49F+nOtX9rk/+GQz1kWIM3Q9/ufvrHTnbO207styTtp0mE3unoulYk+6t
CaH79ce7f/un7pe7v95xT2Sj0frpu5d/TV/5HSune6s9D1/vfQi664Pi2PVBe9v98fdd+fDXn+/e
/Z67n//37t3jp+79+3ffPfzLp051Hz7cf3q4Ux2RDZ2LqtN26MpPd9RR15vhY+Pffv357vN3D9nr
dHndO/38unt+vQ/BcdeHaKjro4rhqVvFw/mj3//7n3+cv6sv31WsO1JDF557Nfx1eKZ1mJ6xjs/P
2M3/3/Cm5/JNz+WbnhdvEtnizeHZ8s3h2eJN68s3rS/ftH75ZijHOTwr3gzLceqVNvVKm7pok105
zuHZ8s3hWf6msa54c3i2fHN4lr9pY/nm8Gz55vAsf9OFcpzDs+Wbw7P8zUE2l28Oz5ZvDs8Wb660
6Vfa9EWbwZTjHJ4t3xyeJW/2wdK0e53x9LxrFs+mTfPPet4xPO8YrRQ/7cTpi6Rs7Hoi9l1PzPz0
yeLh9M1//e9f/vTbr3/74bf502b89P3j3bsvpiPqvR7UnO0eBy3xpPuoc72zTypOmdg9/uXuvVJs
P3SP/3UXe6XZOWc61T3+R/deKfPw9IPp1bBYTs8/WPf0g+ujt+STF8LT88+Pd712znfpn8Noiod4
NDYdjUWjIeX7xWiIn/rge2Nt0DbMnVPPP3DvtVWW4mU0fhymjSYonfygx0+Ri16z3f4UGdA47JX8
BzwO9fQDUW/ImkBuuV7DuhyVMle1Lsy219GFkK6M/jjJWVAhuMuIzJdxRNraYAwtBXDlBz9NDgdn
o19KoO+1it77I6sPG8fzLG/dxLF10tZGmzRip245pXWyKaFQ4m7B1pnHfRxUiFHZirHD2ZpUgjGs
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
ZLnpM3OMnTVZJrfcR5dj0/hT8NRGNpGc79kQz5AHSqEwNA0RQ58FNiIPfMJZFPO6trwGQXC1KgSW
GkXpaYsgBYyaVtERt+z8jSDbUe8ONZIFulL7EXoAX41/mxEJqw6XqqU6w8C73HZsyRkCgF8W9oQr
Be0GSFuV8gixdYCEV87r3EERhXIlVyUQdEfb4Ay3FvvUcqJkOu3Zrq0BLutC+fOlc1apIfVqqS03
L53LO724dM6yc0NG8rbo2al/1gZPwNhBfg0cETu3fizkCyD2ILA/kJouHsl9tmRow9uZ77ZtR19q
s1W5NlXmGQaPjyEhh8LIH7/MyX3RMlWZCfhcknPJxOb9KXabeBx4QSCD/wyvSkw9PmOAN0lF3MKB
hvI/Zkjt7nU01A05pPap/E/xEJf/McsKdkMxq0H/hEL/xMUdGLG3Q3996dnYnoPPCb/P8j4UoDGs
uMztscO9XD6UVWeJhsxql5XBp+mXMCQxhmLhifqodcgOpYepGRV5RYjWPoY70K78knFV9BDVaaXn
skvpcb5WO/q4UsHbVxxWq7MrjyVd7kAA5HH9KkyvKlBU59RmKyhOutyRBFvlxxxLYoFYVFNeMI5h
y898ecrw2ZQ9GDqgtfsb6jMJIZwAI3QofcxMV+gMBYbNWt2Hep6HPIYlDkntJAYL/OCqFNG6TNdM
kdFa1fYCvkJeCg5Zigk/B+OldUZpmneROeEIA9yRd3GQEA0+VDVVWKJTJRrKw2Aj2l7lmFZ5xZWR
USShcl99h7KCwg4nMV0/EwGLo44o1zCcCUGV1JZQyITLBA7lodSxllSZaFMBX2hliuuY6it9yDOW
oJ1RBavXGVJyT7ahD1/FEXgFnCnI33v+1AY0uZyxEpr0dCxfRA6JyHMtd4BX7TI9TwD0FiPUSOHB
yM1BvvJXUsMHJT81X7KwCiQMyc2XC1L0h7s/PG2K/wemLxR8CmVuZHN0cmVhbQplbmRvYmoKMTIg
MCBvYmoKPDwvQ0EgMQovY2EgMQovTEMgMAovTEogMAovTFcgMQovTUwgNAovU0EgdHJ1ZQovQk0g
L05vcm1hbD4+CmVuZG9iagoxMyAwIG9iago8PC9DQSAxCi9jYSAxCi9MQyAwCi9MSiAwCi9MVyAy
LjUKL01MIDQKL1NBIHRydWUKL0JNIC9Ob3JtYWw+PgplbmRvYmoKMTQgMCBvYmoKPDwvRmlsdGVy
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
Ox9icOOrQaqrpnqCTu8eDd74zctviun+/wFeWGmACmVuZHN0cmVhbQplbmRvYmoKMTYgMCBvYmoK
PDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRoIDQ4MAovSGVpZ2h0IDI2Nwov
Q29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVudCA4Ci9GaWx0ZXIg
L0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDM4NjQwPj4gc3RyZWFtCv/Y/+AA
EEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMFBAQEBQUFBgcMCAcHBwcPCwsJDBEPEhIRDxERExYc
FxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e/9sAQwEFBQUHBgcOCAgOHhQRFB4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e/8AAEQgBCwHgAwEiAAIRAQMR
Af/EAB0AAAAGAwEAAAAAAAAAAAAAAAECAwQGBwAFCAn/xABiEAABAgQEAwUEBQYIBQ8KBwABAgMA
BAURBhIhMQcTQRQiMlFhCBVCcRYjM4GRFyRSYqHSJTRDcpWxwdEYNZKiwiY2N0VTVWN1goWys9Ph
8ERWZXSDk6Ok4vEnZHOElLTD/8QAGQEAAwEBAQAAAAAAAAAAAAAAAAECAwQF/8QANxEAAgEDAgMF
BgUEAwEBAAAAAAECAxESITEEE1EUQVJhoSIyQnGRsQUVI1OBM2LB8CTR4XKC/9oADAMBAAIRAxEA
PwDk3B1CqOJKxL0elS5em5lZSgXsE6aqUegEdScP/Z/wU3Tz9IEzdcmQQHXUvrYYCx4koCCCoA6E
6bRAfZUoSpmjVqqSz3KnpmYapjLgTctJcKcyx/lA/dHVcsy1LS7UtLpCWWUBtsDokCwhZW0LiiCs
8EeFCEgDB7Z6d6dmFf1rg/5EeFRBH0SQBe9hOP8A78Ty6uhgyc2a99D6RLkykivVcDOFKzrha3U2
nn/34IrgNwlJ/wBbDw/m1B8f6cWPuq40NrHSDAgH1+ULKXULFaHgBwmv/rdmvl7xe/ego9n3hQVH
+BagD6VF3++LOvrBgT1MGTCxVa/Z34VkginVNNvh7e4R/XBXfZ24Xq0TKVRBtoROrNv2xa5NzAg9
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
hK8JLC2JHB86XMf3Qq17S/CEeLE67+lLmf3Y8+oyHggyPQtv2meDwHexSu/pS5m3/RhdHtNcGeuK
l+v8GzP7kedsZBigyPRge03wV/8AOxz76bNf9nAj2m+CvXFq/wCjZr/so85oyDFBkejP+E3wU/8A
O53+jZr/ALKEnfaa4M7t4sV0sDTpr7/5KPOuMgxDI9FD7S/Bc3P0vI/5um/+ygivaT4Lk/68D/R0
3/2Med0ZCwDI9Dj7SHBnS2MB/R03/wBjGJ9org8o2GMWdf8A8lND+tqPPGMgwQZHoev2guD6xkOM
pYj/ANWmR/8A5Qq37QHCUk/6spADp9W//wBnHnXGQYBkeizfH3hKCojGdPzEDdD1v+rhdnj7wnKg
hWNKWBbxWd3+WSPOKMh4BkelbPHThHlGTHVItbdS1pP7Uw+a42cJlpH+r2gi9t5sD+sR5jRkGIrn
qGjjNwkJ/wBkLDw+c6j++FEcYeFJGnELDQB/9JND/Sjy4jIdh5HqR+V3hST/ALImGB/zmz+9AK4t
cK1eHiJhf76oz+9HlxGQsQyPUNXFbherbiHhX+lmP3obu8U+GROnEHCv9LsfvR5iRkGKFc9MXuKH
DZRIGPsLkf8AG8v+/DGb4ncPUNqU3jjC7pGw98sD/SJ/ZHm5GQYoLnXfGb2g6LL0uZpmDqm3UqvM
IWyZxpCkS8ik6FSCbFa7HRQuLi/pHKM26FtrPMzqUbklVyTfUwyjIaSQNn//2QplbmRzdHJlYW0K
ZW5kb2JqCjE3IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCA0
ODAKL0hlaWdodCAyNjgKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCA0MDI0
Mz4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABQMEBAQDBQQEBAUFBQYHDAgHBwcH
DwsLCQwRDxISEQ8RERMWHBcTFBoVEREYIRgaHR0fHx8TFyIkIh4kHB4fHv/bAEMBBQUFBwYHDggI
Dh4UERQeHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHv/A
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
U3VidHlwZSAvSW1hZ2UKL1dpZHRoIDQ4MAovSGVpZ2h0IDI3MAovQ29sb3JTcGFjZSBbL0lDQ0Jh
c2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVudCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JU
cmFuc2Zvcm0gMAovTGVuZ3RoIDM5MjgzPj4gc3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sA
QwAFAwQEBAMFBAQEBQUFBgcMCAcHBwcPCwsJDBEPEhIRDxERExYcFxMUGhURERghGBodHR8fHxMX
IiQiHiQcHh8e/9sAQwEFBQUHBgcOCAgOHhQRFB4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4e/8AAEQgBDgHgAwEiAAIRAQMRAf/EAB0AAAEDBQEAAAAAAAAA
AAAAAAYCAwcAAQQFCAn/xABdEAABAgQEAwUDCAUHBQwJBQEBAgMABAURBhIhMQcTQRQiMlFhFXGB
CBYjM0JSkdEXJJKhsTRDYnKCwdIlc5OiwhgmNkRTVGNllaPw8TVVdIOEhbKz4UVHVld1lP/EABkB
AAMBAQEAAAAAAAAAAAAAAAABAgMEBf/EADQRAAIBAwIDBQYHAAMBAAAAAAABAgMREiExBEFRExRS
kaEFIiMyYXEVM0KBscHwQ2LR4f/aAAwDAQACEQMRAD8A46ZZStsKVYXO5NolHBPAnGuKJFufRKyV
KlngCyqovKbW4PNKEgkj4Qj5O+GpOs4hdqtUYL0hR2TMlu1w45fuJPnsTb0EdoUWUdlJa824Hpx3
vPrtax6IHklOw/HrBexUY3OZGfkrYhUBzcUURB65EPK/ikQ5/uVK7awxRRj6lp0R1LmsNouHNbZT
CzZVkcqq+SviMXCcR0NV/NLwt+6G1fJXxYPBXcPqHmVvD/Zjq6684IIy22t1vC7km9oWbFZHJR+S
xjTOR7Ww7b0mHf8ADCf9y1jkqITP4cUPPtbg/wBmOus0UCb3G+28GbHijkFXyXMfiwD2HVC+/bl/
4Ybc+TBxDTqkUBdvKoK1/wBWOxCYoG5sdoM2Fkcbn5MnEa1uz0UkDX9fP+GGj8mniQkgKp9LPqmd
P5R2Y0lLQcCcxC15tTe3oIcBEPIWKOKJj5OHExlKlIokpMEahLc4Ln3ZrD98apfAnighWuA6iUj7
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
cp6jI33CRzUs4uItRn3DTREYuUcgqsb/eOVmYF3xilVmWJbu37CARGIzEqex5VzW+MPDH86ljf8B
FcqTuAplbmRzdHJlYW0KZW5kb2JqCjIgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8
L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUg
PDwvRzMgMyAwIFI+PgovWE9iamVjdCA8PC9YNiA2IDAgUj4+Ci9Gb250IDw8L0Y0IDQgMCBSCi9G
NSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5OF0KL0NvbnRlbnRz
IDggMCBSCi9TdHJ1Y3RQYXJlbnRzIDAKL1RhYnMgL1MKL1BhcmVudCAyMiAwIFI+PgplbmRvYmoK
OSAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4dCAv
SW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+Ci9Gb250IDw8
L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5
OF0KL0NvbnRlbnRzIDEwIDAgUgovU3RydWN0UGFyZW50cyAxCi9UYWJzIC9TCi9QYXJlbnQgMjIg
MCBSPj4KZW5kb2JqCjExIDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0
IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMg
MCBSCi9HMTIgMTIgMCBSCi9HMTMgMTMgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBS
Pj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTQgMCBS
Ci9TdHJ1Y3RQYXJlbnRzIDIKL1RhYnMgL1MKL1BhcmVudCAyMiAwIFI+PgplbmRvYmoKMTUgMCBv
YmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdl
QiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFIKL0cxMiAxMiAwIFI+Pgov
WE9iamVjdCA8PC9YMTYgMTYgMCBSCi9YMTcgMTcgMCBSCi9YMTggMTggMCBSPj4KL0ZvbnQgPDwv
RjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4
XQovQ29udGVudHMgMTkgMCBSCi9TdHJ1Y3RQYXJlbnRzIDMKL1RhYnMgL1MKL1BhcmVudCAyMiAw
IFI+PgplbmRvYmoKMjAgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQg
Wy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAw
IFI+PgovRm9udCA8PC9GNCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45
NTk5NiA4NDEuOTE5OThdCi9Db250ZW50cyAyMSAwIFIKL1N0cnVjdFBhcmVudHMgNAovVGFicyAv
UwovUGFyZW50IDIyIDAgUj4+CmVuZG9iagoyMiAwIG9iago8PC9UeXBlIC9QYWdlcwovQ291bnQg
NQovS2lkcyBbMiAwIFIgOSAwIFIgMTEgMCBSIDE1IDAgUiAyMCAwIFJdPj4KZW5kb2JqCjI2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNSAwIFIKL1BnIDIgMCBS
Ci9LIDc+PgplbmRvYmoKMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDEKL1AgMjQg
MCBSCi9LIDI2IDAgUj4+CmVuZG9iagoyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjcgMCBSCi9QZyAyIDAgUgovSyA4Pj4KZW5kb2JqCjI3IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL0sgMjggMCBSPj4KZW5kb2Jq
CjMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOSAwIFIKL1Bn
IDIgMCBSCi9LIDk+PgplbmRvYmoKMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAov
UCAyNCAwIFIKL0sgMzAgMCBSPj4KZW5kb2JqCjMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0xibAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDEwPj4KZW5kb2JqCjM0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDExPj4K
ZW5kb2JqCjM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAw
IFIKL1BnIDIgMCBSCi9LIDEyPj4KZW5kb2JqCjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0xJCi9QIDMxIDAgUgovSyBbMzMgMCBSIDM0IDAgUiAzNSAwIFJdPj4KZW5kb2JqCjM3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzNiAwIFIKL1BnIDIgMCBSCi9LIDEz
Pj4KZW5kb2JqCjM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
NiAwIFIKL1BnIDIgMCBSCi9LIDE0Pj4KZW5kb2JqCjM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNiAwIFIKL1BnIDIgMCBSCi9LIDE1Pj4KZW5kb2JqCjQwIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNiAwIFIKL1BnIDIgMCBS
Ci9LIDE2Pj4KZW5kb2JqCjQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzNiAwIFIKL1BnIDIgMCBSCi9LIDE3Pj4KZW5kb2JqCjQyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNiAwIFIKL1BnIDIgMCBSCi9LIDE4Pj4KZW5kb2Jq
CjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNiAwIFIKL1Bn
IDIgMCBSCi9LIDE5Pj4KZW5kb2JqCjM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJ
Ci9QIDMxIDAgUgovSyBbMzcgMCBSIDM4IDAgUiAzOSAwIFIgNDAgMCBSIDQxIDAgUiA0MiAwIFIg
NDMgMCBSXT4+CmVuZG9iagozMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDI0
IDAgUgovSyBbMzIgMCBSIDM2IDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rp
c2M+Pl0+PgplbmRvYmoKNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDQ0IDAgUgovUGcgMiAwIFIKL0sgMjA+PgplbmRvYmoKNDYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ0IDAgUgovUGcgMiAwIFIKL0sgMjE+PgplbmRvYmoK
NDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgWzQ1IDAgUiA0
NiAwIFJdPj4KZW5kb2JqCjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA0NyAwIFIKL1BnIDIgMCBSCi9LIDIyPj4KZW5kb2JqCjQ3IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9LIDQ4IDAgUj4+CmVuZG9iago0OSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL0FsdCAoUmljb2NoZVQzSyBwZWRhbCkKL1AgMjQg
MCBSCi9QZyAyIDAgUgovSyAyMz4+CmVuZG9iago1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNTAgMCBSCi9QZyAyIDAgUgovSyAyND4+CmVuZG9iago1MCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyNCAwIFIKL1BnIDIgMCBSCi9LIFswIDUx
IDAgUl0+PgplbmRvYmoKNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDU0IDAgUgovUGcgMiAwIFIKL0sgMjU+PgplbmRvYmoKNTQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEgKL1AgNTMgMCBSCi9QZyAyIDAgUgovSyBbMSA1NSAwIFJdCi9BIFs8PC9P
IC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMDQyKT4+CmVuZG9iago1NyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTYgMCBSCi9QZyAyIDAgUgovSyAy
Nj4+CmVuZG9iago1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA1MyAwIFIK
L1BnIDIgMCBSCi9LIFsyIDU3IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChu
b2RlMDAwMDAwNDQpPj4KZW5kb2JqCjU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA1OCAwIFIKL1BnIDIgMCBSCi9LIDI3Pj4KZW5kb2JqCjU4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDUzIDAgUgovUGcgMiAwIFIKL0sgWzMgNTkgMCBSXQov
QSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDA0Nik+PgplbmRvYmoKNTMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIFs1NCAwIFIgNTYg
MCBSIDU4IDAgUl0+PgplbmRvYmoKNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDYxIDAgUgovUGcgMiAwIFIKL0sgMjg+PgplbmRvYmoKNjEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjAgMCBSCi9QZyAyIDAgUgovSyBbNCA2MiAwIFJdCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKNjAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIDYxIDAgUj4+CmVuZG9iago2NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjQgMCBSCi9QZyAyIDAg
UgovSyAyOT4+CmVuZG9iago2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2
MyAwIFIKL0sgNjUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0Mild
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY2IDAg
UgovUGcgMiAwIFIKL0sgMzA+PgplbmRvYmoKNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgNjMgMCBSCi9LIDY3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA2OCAwIFIKL1BnIDIgMCBSCi9LIDMxPj4KZW5kb2JqCjY4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDYzIDAgUgovSyA2OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9UUgovUCA1MiAwIFIKL0sgWzY0IDAgUiA2NiAwIFIgNjggMCBSXT4+CmVuZG9iago3MiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzEgMCBSCi9QZyAyIDAgUgov
SyAzMj4+CmVuZG9iago3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3MCAw
IFIKL0sgNzIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDczIDAgUgov
UGcgMiAwIFIKL0sgMzM+PgplbmRvYmoKNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNzAgMCBSCi9LIDc0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA3NSAwIFIKL1BnIDIgMCBSCi9LIDM0Pj4KZW5kb2JqCjc1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDcwIDAgUgovSyA3NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago3MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
UgovUCA1MiAwIFIKL0sgWzcxIDAgUiA3MyAwIFIgNzUgMCBSXT4+CmVuZG9iago3OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzggMCBSCi9QZyAyIDAgUgovSyAz
NT4+CmVuZG9iago3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NyAwIFIK
L0sgNzkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
ODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDgwIDAgUgovUGcg
MiAwIFIKL0sgMzY+PgplbmRvYmoKODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNzcgMCBSCi9LIDgxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
NDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4
MiAwIFIKL1BnIDIgMCBSCi9LIDM3Pj4KZW5kb2JqCjgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDc3IDAgUgovSyA4MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgov
UCA1MiAwIFIKL0sgWzc4IDAgUiA4MCAwIFIgODIgMCBSXT4+CmVuZG9iago4NiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODUgMCBSCi9QZyAyIDAgUgovSyAzOD4+
CmVuZG9iago4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NCAwIFIKL1Bn
IDIgMCBSCi9LIFs1IDg2IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+
XT4+CmVuZG9iago4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIK
L0sgODUgMCBSPj4KZW5kb2JqCjg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA4OCAwIFIKL1BnIDkgMCBSCi9LIDQ+PgplbmRvYmoKODggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDg5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA5MCAwIFIKL1BnIDkgMCBSCi9LIDU+PgplbmRvYmoKOTAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDkxIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjkzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5MiAwIFIKL1BnIDkgMCBSCi9LIDY+PgplbmRvYmoK
OTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDkzIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjg3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbODggMCBSIDkwIDAgUiA5MiAw
IFJdPj4KZW5kb2JqCjk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA5NSAwIFIKL1BnIDkgMCBSCi9LIDc+PgplbmRvYmoKOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgOTQgMCBSCi9LIDk2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA5NyAwIFIKL1BnIDkgMCBSCi9LIDg+PgplbmRvYmoKOTcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTQgMCBSCi9LIDk4IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTkgMCBSCi9QZyA5IDAgUgovSyA5Pj4KZW5kb2JqCjk5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDk0IDAgUgovSyAxMDAgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIFs5NSAwIFIgOTcgMCBSIDk5IDAgUl0+
PgplbmRvYmoKMTAzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
MDIgMCBSCi9QZyA5IDAgUgovSyAxMD4+CmVuZG9iagoxMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTAxIDAgUgovSyAxMDMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMDQgMCBSCi9QZyA5IDAgUgovSyAxMT4+CmVuZG9iagoxMDQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTAxIDAgUgovSyAxMDUgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTA3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDYgMCBSCi9QZyA5IDAgUgovSyAxMj4+CmVu
ZG9iagoxMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTAxIDAgUgovSyAx
MDcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTAx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbMTAyIDAgUiAx
MDQgMCBSIDEwNiAwIFJdPj4KZW5kb2JqCjExMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTA5IDAgUgovUGcgOSAwIFIKL0sgMTM+PgplbmRvYmoKMTA5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEwOCAwIFIKL1BnIDkgMCBSCi9LIFswIDEx
MCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKMTA4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyAxMDkgMCBSPj4K
ZW5kb2JqCjExMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTEy
IDAgUgovUGcgOSAwIFIKL0sgMTQ+PgplbmRvYmoKMTEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDExMSAwIFIKL0sgMTEzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjExNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTE0IDAgUgovUGcgOSAwIFIKL0sgMTU+PgplbmRvYmoKMTE0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDExMSAwIFIKL0sgMTE1IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjExNyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE2IDAgUgovUGcgOSAwIFIKL0sgMTY+PgplbmRv
YmoKMTE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTYgMCBS
Ci9QZyA5IDAgUgovSyAxNz4+CmVuZG9iagoxMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDExNiAwIFIKL1BnIDkgMCBSCi9LIDE4Pj4KZW5kb2JqCjEyMCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE2IDAgUgovUGcgOSAwIFIK
L0sgMTk+PgplbmRvYmoKMTE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEx
MSAwIFIKL0sgWzExNyAwIFIgMTE4IDAgUiAxMTkgMCBSIDEyMCAwIFJdCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTExIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbMTEyIDAgUiAxMTQgMCBSIDExNiAwIFJdPj4KZW5k
b2JqCjEyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTIyIDAg
UgovUGcgOSAwIFIKL0sgMjA+PgplbmRvYmoKMTIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDEyMSAwIFIKL0sgMTIzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjEyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTI0IDAgUgovUGcgOSAwIFIKL0sgMjE+PgplbmRvYmoKMTI0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyMSAwIFIKL0sgMTI1IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyNyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI2IDAgUgovUGcgOSAwIFIKL0sgMjI+PgplbmRvYmoK
MTI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyMSAwIFIKL0sgMTI3IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyMSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIKL0sgWzEyMiAwIFIgMTI0IDAg
UiAxMjYgMCBSXT4+CmVuZG9iagoxMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDEyOSAwIFIKL1BnIDkgMCBSCi9LIDIzPj4KZW5kb2JqCjEyOSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEzMCAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzIgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzMSAwIFIKL1BnIDkgMCBSCi9LIDI0Pj4KZW5kb2Jq
CjEzMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEzMiAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzMyAwIFIKL1BnIDkgMCBS
Ci9LIDI1Pj4KZW5kb2JqCjEzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAx
MjggMCBSCi9LIDEzNCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoxMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9L
IFsxMjkgMCBSIDEzMSAwIFIgMTMzIDAgUl0+PgplbmRvYmoKMTM3IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzYgMCBSCi9QZyA5IDAgUgovSyAyNj4+CmVuZG9i
agoxMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTM1IDAgUgovSyAxMzcg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTM5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzggMCBSCi9QZyA5IDAg
UgovSyAyNz4+CmVuZG9iagoxMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MTM1IDAgUgovSyAxMzkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
NDAgMCBSCi9QZyA5IDAgUgovSyAyOD4+CmVuZG9iagoxNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTM1IDAgUgovSyAxNDEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RSCi9QIDUyIDAgUgovSyBbMTM2IDAgUiAxMzggMCBSIDE0MCAwIFJdPj4KZW5kb2JqCjE0NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQzIDAgUgovUGcgOSAw
IFIKL0sgMjk+PgplbmRvYmoKMTQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDE0MiAwIFIKL0sgMTQ0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
NDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjE0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTQ1IDAgUgovUGcgOSAwIFIKL0sgMzA+PgplbmRvYmoKMTQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDE0MiAwIFIKL0sgMTQ2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTQ3IDAgUgovUGcgOSAwIFIKL0sgMzE+PgplbmRvYmoKMTQ3IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE0MiAwIFIKL0sgMTQ4IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE0MiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIKL0sgWzE0MyAwIFIgMTQ1IDAgUiAxNDcgMCBS
XT4+CmVuZG9iagoxNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDE1MCAwIFIKL1BnIDkgMCBSCi9LIDMyPj4KZW5kb2JqCjE1MCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAxNDkgMCBSCi9LIDE1MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDE1MiAwIFIKL1BnIDkgMCBSCi9LIDMzPj4KZW5kb2JqCjE1MiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxNDkgMCBSCi9LIDE1MyAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxNTUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1NCAwIFIKL1BnIDkgMCBSCi9LIDM0Pj4K
ZW5kb2JqCjE1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxNDkgMCBSCi9L
IDE1NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagox
NDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIFsxNTAgMCBS
IDE1MiAwIFIgMTU0IDAgUl0+PgplbmRvYmoKMTU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxNTcgMCBSCi9QZyA5IDAgUgovSyAzNT4+CmVuZG9iagoxNTcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTU2IDAgUgovUGcgOSAwIFIKL0sgWzEg
MTU4IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iagox
NTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIDE1NyAwIFI+
PgplbmRvYmoKMTYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
NjAgMCBSCi9QZyA5IDAgUgovSyAzNj4+CmVuZG9iagoxNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTU5IDAgUgovSyAxNjEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxNjIgMCBSCi9QZyA5IDAgUgovSyAzNz4+CmVuZG9iagoxNjIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTU5IDAgUgovSyAxNjMgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTY1IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjQgMCBSCi9QZyA5IDAgUgovSyAzOD4+CmVu
ZG9iagoxNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTU5IDAgUgovSyAx
NjUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTU5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbMTYwIDAgUiAx
NjIgMCBSIDE2NCAwIFJdPj4KZW5kb2JqCjUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RhYmxlCi9QIDI0IDAgUgovUGcgMiAwIFIKL0sgWzUzIDAgUiA2MCAwIFIgNjMgMCBSIDcwIDAg
UiA3NyAwIFIgODQgMCBSIDYgODcgMCBSIDk0IDAgUiAxMDEgMCBSIDEwOCAwIFIgMTExIDAgUiAx
MjEgMCBSIDEyOCAwIFIgMTM1IDAgUiAxNDIgMCBSIDE0OSAwIFIgMTU2IDAgUiA8PC9UeXBlIC9N
Q1IKL1BnIDkgMCBSCi9NQ0lEIDI+PiAxNTkgMCBSXT4+CmVuZG9iagoxNjcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2NiAwIFIKL1BnIDkgMCBSCi9LIDM5Pj4K
ZW5kb2JqCjE2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTY2
IDAgUgovUGcgOSAwIFIKL0sgNDA+PgplbmRvYmoKMTY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxNjYgMCBSCi9QZyA5IDAgUgovSyA0MT4+CmVuZG9iagoxNzAg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2NiAwIFIKL1BnIDkg
MCBSCi9LIDQyPj4KZW5kb2JqCjE3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTY2IDAgUgovUGcgOSAwIFIKL0sgNDM+PgplbmRvYmoKMTcyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjYgMCBSCi9QZyA5IDAgUgovSyA0ND4+
CmVuZG9iagoxNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sg
WzE2NyAwIFIgMTY4IDAgUiAxNjkgMCBSIDE3MCAwIFIgMTcxIDAgUiAxNzIgMCBSXT4+CmVuZG9i
agoxNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3MyAwIFIK
L1BnIDkgMCBSCi9LIDQ1Pj4KZW5kb2JqCjE3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9IMgovUCAyNCAwIFIKL1BnIDkgMCBSCi9LIFszIDE3NCAwIFJdPj4KZW5kb2JqCjE3NiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc1IDAgUgovUGcgOSAwIFIK
L0sgNDY+PgplbmRvYmoKMTc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQg
MCBSCi9LIDE3NiAwIFI+PgplbmRvYmoKMTc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0xibAovUCAxNzggMCBSCi9QZyAxMSAwIFIKL0sgMj4+CmVuZG9iagoxODAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3OCAwIFIKL1BnIDExIDAgUgovSyAzPj4K
ZW5kb2JqCjE4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc4
IDAgUgovUGcgMTEgMCBSCi9LIDQ+PgplbmRvYmoKMTc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0xJCi9QIDE3NyAwIFIKL0sgWzE3OSAwIFIgMTgwIDAgUiAxODEgMCBSXT4+CmVuZG9i
agoxODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE4MiAwIFIKL1BnIDEx
IDAgUgovSyA1Pj4KZW5kb2JqCjE4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTgyIDAgUgovUGcgMTEgMCBSCi9LIDY+PgplbmRvYmoKMTg1IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODIgMCBSCi9QZyAxMSAwIFIKL0sgNz4+
CmVuZG9iagoxODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTc3IDAgUgov
SyBbMTgzIDAgUiAxODQgMCBSIDE4NSAwIFJdPj4KZW5kb2JqCjE3NyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9MCi9QIDI0IDAgUgovSyBbMTc4IDAgUiAxODIgMCBSXQovQSBbPDwvTyAv
TGlzdAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iagoxODcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4NiAwIFIKL1BnIDExIDAgUgovSyA4Pj4KZW5k
b2JqCjE4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0IDAgUgovSyAxODcg
MCBSPj4KZW5kb2JqCjE4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTg4IDAgUgovUGcgMTEgMCBSCi9LIDk+PgplbmRvYmoKMTg4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0gyCi9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIFswIDE4OSAwIFJdPj4KZW5k
b2JqCjE5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkwIDAg
UgovUGcgMTEgMCBSCi9LIDEwPj4KZW5kb2JqCjE5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9QCi9QIDI0IDAgUgovSyAxOTEgMCBSPj4KZW5kb2JqCjE5MyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkyIDAgUgovUGcgMTEgMCBSCi9LIDExPj4KZW5k
b2JqCjE5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBS
Ci9LIDE5MyAwIFI+PgplbmRvYmoKMTk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAgUgovSyAxMj4+CmVuZG9iagoxOTUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIDEz
Pj4KZW5kb2JqCjE5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTk2IDAgUgovUGcgMTEgMCBSCi9LIDE0Pj4KZW5kb2JqCjE5NiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9LIDE5NyAwIFI+PgplbmRvYmoKMTk4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAg
UgovSyAxNT4+CmVuZG9iagoxOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIDE2Pj4KZW5kb2JqCjIwMSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAwIDAgUgovUGcgMTEgMCBSCi9LIDE3Pj4K
ZW5kb2JqCjIwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQg
MCBSCi9LIDIwMSAwIFI+PgplbmRvYmoKMjAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAgUgovSyAxOD4+CmVuZG9iagoyMDMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9L
IDE5Pj4KZW5kb2JqCjIwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjA0IDAgUgovUGcgMTEgMCBSCi9LIDIwPj4KZW5kb2JqCjIwNCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9LIDIwNSAwIFI+PgplbmRvYmoKMjA2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDEx
IDAgUgovSyAyMT4+CmVuZG9iagoyMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIDIyPj4KZW5kb2JqCjIwOSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjA4IDAgUgovUGcgMTEgMCBSCi9LIDIz
Pj4KZW5kb2JqCjIwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjQgMCBSCi9LIDIwOSAwIFI+PgplbmRvYmoKMjEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAgUgovSyAyND4+CmVuZG9iagoyMTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBS
Ci9LIDI1Pj4KZW5kb2JqCjIxNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1Ag
MjEzIDAgUgovUGcgMTEgMCBSCi9LIDI2Pj4KZW5kb2JqCjIxNSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjEzIDAgUgovUGcgMTEgMCBSCi9LIDI3Pj4KZW5kb2Jq
CjIxNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjEzIDAgUgov
UGcgMTEgMCBSCi9LIDI4Pj4KZW5kb2JqCjIxMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MSQovUCAyMTIgMCBSCi9LIFsyMTQgMCBSIDIxNSAwIFIgMjE2IDAgUl0+PgplbmRvYmoKMjE4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMTcgMCBSCi9QZyAxMSAwIFIK
L0sgMjk+PgplbmRvYmoKMjE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyMTcgMCBSCi9QZyAxMSAwIFIKL0sgMzA+PgplbmRvYmoKMjIwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTcgMCBSCi9QZyAxMSAwIFIKL0sgMzE+Pgpl
bmRvYmoKMjE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIxMiAwIFIKL0sg
WzIxOCAwIFIgMjE5IDAgUiAyMjAgMCBSXT4+CmVuZG9iagoyMjIgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTGJsCi9QIDIyMSAwIFIKL1BnIDExIDAgUgovSyAzMj4+CmVuZG9iagoyMjMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyMSAwIFIKL1BnIDEx
IDAgUgovSyAzMz4+CmVuZG9iagoyMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIyMSAwIFIKL1BnIDExIDAgUgovSyAzND4+CmVuZG9iagoyMjEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjEyIDAgUgovSyBbMjIyIDAgUiAyMjMgMCBSIDIy
NCAwIFJdPj4KZW5kb2JqCjIyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1Ag
MjI1IDAgUgovUGcgMTEgMCBSCi9LIDM1Pj4KZW5kb2JqCjIyNyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjI1IDAgUgovUGcgMTEgMCBSCi9LIDM2Pj4KZW5kb2Jq
CjIyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjI1IDAgUgov
UGcgMTEgMCBSCi9LIDM3Pj4KZW5kb2JqCjIyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MSQovUCAyMTIgMCBSCi9LIFsyMjYgMCBSIDIyNyAwIFIgMjI4IDAgUl0+PgplbmRvYmoKMjEy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1AgMjQgMCBSCi9LIFsyMTMgMCBSIDIx
NyAwIFIgMjIxIDAgUiAyMjUgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlz
Yz4+XT4+CmVuZG9iagoyMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIyOSAwIFIKL1BnIDExIDAgUgovSyAzOD4+CmVuZG9iagoyMjkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvSDIKL1AgMjQgMCBSCi9QZyAxMSAwIFIKL0sgWzEgMjMwIDAgUl0+Pgpl
bmRvYmoKMjMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMzIgMCBSCi9Q
ZyAxMSAwIFIKL0sgMzk+PgplbmRvYmoKMjM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyMzIgMCBSCi9QZyAxMSAwIFIKL0sgNDA+PgplbmRvYmoKMjM1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzIgMCBSCi9QZyAxMSAwIFIK
L0sgNDE+PgplbmRvYmoKMjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIz
MSAwIFIKL0sgWzIzMyAwIFIgMjM0IDAgUiAyMzUgMCBSXT4+CmVuZG9iagoyMzcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDIzNiAwIFIKL1BnIDExIDAgUgovSyA0Mj4+CmVu
ZG9iagoyMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzNiAw
IFIKL1BnIDExIDAgUgovSyA0Mz4+CmVuZG9iagoyMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIzNiAwIFIKL1BnIDExIDAgUgovSyA0ND4+CmVuZG9iagoyMzYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjMxIDAgUgovSyBbMjM3IDAgUiAy
MzggMCBSIDIzOSAwIFJdPj4KZW5kb2JqCjI0MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MYmwKL1AgMjQwIDAgUgovUGcgMTEgMCBSCi9LIDQ1Pj4KZW5kb2JqCjI0MiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQwIDAgUgovUGcgMTEgMCBSCi9LIDQ2
Pj4KZW5kb2JqCjI0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjQwIDAgUgovUGcgMTEgMCBSCi9LIDQ3Pj4KZW5kb2JqCjI0MCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MSQovUCAyMzEgMCBSCi9LIFsyNDEgMCBSIDI0MiAwIFIgMjQzIDAgUl0+Pgpl
bmRvYmoKMjQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyNDQgMCBSCi9Q
ZyAxMSAwIFIKL0sgNDg+PgplbmRvYmoKMjQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyNDQgMCBSCi9QZyAxMSAwIFIKL0sgNDk+PgplbmRvYmoKMjQ3IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDQgMCBSCi9QZyAxMSAwIFIK
L0sgNTA+PgplbmRvYmoKMjQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIz
MSAwIFIKL0sgWzI0NSAwIFIgMjQ2IDAgUiAyNDcgMCBSXT4+CmVuZG9iagoyNDkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDI0OCAwIFIKL1BnIDExIDAgUgovSyA1MT4+CmVu
ZG9iagoyNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0OCAw
IFIKL1BnIDExIDAgUgovSyA1Mj4+CmVuZG9iagoyNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDI0OCAwIFIKL1BnIDExIDAgUgovSyA1Mz4+CmVuZG9iagoyNDgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjMxIDAgUgovSyBbMjQ5IDAgUiAy
NTAgMCBSIDI1MSAwIFJdPj4KZW5kb2JqCjIzMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MCi9QIDI0IDAgUgovSyBbMjMyIDAgUiAyMzYgMCBSIDI0MCAwIFIgMjQ0IDAgUiAyNDggMCBS
XQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iagoyNTMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1MiAwIFIKL1BnIDE1IDAg
UgovSyA5Pj4KZW5kb2JqCjI1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAy
NCAwIFIKL1BnIDE1IDAgUgovSyBbMCAyNTMgMCBSXT4+CmVuZG9iagoyNTUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1NCAwIFIKL1BnIDE1IDAgUgovSyAxMD4+
CmVuZG9iagoyNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sg
MjU1IDAgUj4+CmVuZG9iagoyNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJl
Ci9QIDI1NiAwIFIKL1BnIDE1IDAgUgovSyAxMT4+CmVuZG9iagoyNTkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1OCAwIFIKL1BnIDE1IDAgUgovSyAxMj4+CmVu
ZG9iagoyNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1OCAw
IFIKL1BnIDE1IDAgUgovSyAxMz4+CmVuZG9iagoyNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvQ2FwdGlvbgovUCAyNTYgMCBSCi9LIFsyNTkgMCBSIDI2MCAwIFJdPj4KZW5kb2JqCjI1
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjQgMCBSCi9LIFsyNTcg
MCBSIDI1OCAwIFJdPj4KZW5kb2JqCjI2MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9G
aWd1cmUKL1AgMjYxIDAgUgovUGcgMTUgMCBSCi9LIDE0Pj4KZW5kb2JqCjI2NCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjYzIDAgUgovUGcgMTUgMCBSCi9LIDE1
Pj4KZW5kb2JqCjI2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjYzIDAgUgovUGcgMTUgMCBSCi9LIDE2Pj4KZW5kb2JqCjI2MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDI2MSAwIFIKL0sgWzI2NCAwIFIgMjY1IDAgUl0+PgplbmRv
YmoKMjYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyNCAwIFIKL0sg
WzI2MiAwIFIgMjYzIDAgUl0+PgplbmRvYmoKMjY3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0ZpZ3VyZQovUCAyNjYgMCBSCi9QZyAxNSAwIFIKL0sgMTc+PgplbmRvYmoKMjY5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjggMCBSCi9QZyAxNSAwIFIK
L0sgMTg+PgplbmRvYmoKMjcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyNjggMCBSCi9QZyAxNSAwIFIKL0sgMTk+PgplbmRvYmoKMjY4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0NhcHRpb24KL1AgMjY2IDAgUgovSyBbMjY5IDAgUiAyNzAgMCBSXT4+
CmVuZG9iagoyNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDI0IDAg
UgovSyBbMjY3IDAgUiAyNjggMCBSXT4+CmVuZG9iagoyNzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3MSAwIFIKL1BnIDE1IDAgUgovSyAyMD4+CmVuZG9iagoy
NzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgMjcyIDAgUj4+
CmVuZG9iagoyNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3
MyAwIFIKL1BnIDE1IDAgUgovSyAyMT4+CmVuZG9iagoyNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvSDIKL1AgMjQgMCBSCi9QZyAxNSAwIFIKL0sgWzEgMjc0IDAgUl0+PgplbmRvYmoK
Mjc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzUgMCBSCi9Q
ZyAxNSAwIFIKL0sgMjI+PgplbmRvYmoKMjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyNzUgMCBSCi9QZyAxNSAwIFIKL0sgMjM+PgplbmRvYmoKMjc4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzUgMCBSCi9QZyAxNSAwIFIK
L0sgMjQ+PgplbmRvYmoKMjc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQg
MCBSCi9LIFsyNzYgMCBSIDI3NyAwIFIgMjc4IDAgUl0+PgplbmRvYmoKMjgyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODEgMCBSCi9QZyAxNSAwIFIKL0sgMjU+
PgplbmRvYmoKMjgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDI4MCAwIFIK
L1BnIDE1IDAgUgovSyBbMiAyODIgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQg
KG5vZGUwMDAwMDMyOSk+PgplbmRvYmoKMjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyODMgMCBSCi9QZyAxNSAwIFIKL0sgMjY+PgplbmRvYmoKMjgzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDI4MCAwIFIKL1BnIDE1IDAgUgovSyBbMyAy
ODQgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDMzMSk+Pgpl
bmRvYmoKMjg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODUg
MCBSCi9QZyAxNSAwIFIKL0sgMjc+PgplbmRvYmoKMjg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RICi9QIDI4MCAwIFIKL1BnIDE1IDAgUgovSyBbNCAyODYgMCBSXQovQSBbPDwvTyAv
VGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDMzMyk+PgplbmRvYmoKMjg4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODcgMCBSCi9QZyAxNSAwIFIKL0sg
Mjg+PgplbmRvYmoKMjg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDI4MCAw
IFIKL1BnIDE1IDAgUgovSyBbNSAyODggMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1
bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQov
SUQgKG5vZGUwMDAwMDMzNSk+PgplbmRvYmoKMjkwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyODkgMCBSCi9QZyAxNSAwIFIKL0sgMjk+PgplbmRvYmoKMjg5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDI4MCAwIFIKL1BnIDE1IDAgUgovSyBb
NiAyOTAgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDMzNyk+
PgplbmRvYmoKMjkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
OTEgMCBSCi9QZyAxNSAwIFIKL0sgMzA+PgplbmRvYmoKMjkxIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RICi9QIDI4MCAwIFIKL1BnIDE1IDAgUgovSyBbNyAyOTIgMCBSXQovQSBbPDwv
TyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDMzOSk+PgplbmRvYmoKMjgwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDI3OSAwIFIKL0sgWzI4MSAwIFIgMjgzIDAg
UiAyODUgMCBSIDI4NyAwIFIgMjg5IDAgUiAyOTEgMCBSXT4+CmVuZG9iagoyOTUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5NCAwIFIKL1BnIDE1IDAgUgovSyAz
MT4+CmVuZG9iagoyOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjkzIDAg
UgovSyAyOTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMyOSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTYgMCBS
Ci9QZyAxNSAwIFIKL0sgMzI+PgplbmRvYmoKMjk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI5MyAwIFIKL0sgMjk3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAzMzEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjI5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjk4IDAgUgovUGcgMTUgMCBSCi9LIDMzPj4KZW5kb2JqCjI5OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTMgMCBSCi9LIDI5OSAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzMzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDEgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwMCAwIFIKL1BnIDE1IDAgUgovSyAzND4+CmVuZG9i
agozMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjkzIDAgUgovSyAzMDEg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMzNSldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzAzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDIgMCBSCi9QZyAxNSAw
IFIKL0sgMzU+PgplbmRvYmoKMzAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDI5MyAwIFIKL0sgMzAzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAz
MzcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjMwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzA0IDAgUgovUGcgMTUgMCBSCi9LIDM2Pj4KZW5kb2JqCjMwNCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyOTMgMCBSCi9LIDMwNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMzM5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgMjc5IDAgUgovSyBbMjk0IDAgUiAyOTYgMCBSIDI5OCAwIFIgMzAwIDAgUiAzMDIg
MCBSIDMwNCAwIFJdPj4KZW5kb2JqCjMwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzA3IDAgUgovUGcgMTUgMCBSCi9LIDM3Pj4KZW5kb2JqCjMwNyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDYgMCBSCi9LIDMwOCAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzI5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwOSAwIFIKL1BnIDE1IDAgUgovSyAzOD4+CmVu
ZG9iagozMDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzA2IDAgUgovSyAz
MTAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMzMSldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzEy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTEgMCBSCi9QZyAx
NSAwIFIKL0sgMzk+PgplbmRvYmoKMzExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDMwNiAwIFIKL0sgMzEyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAzMzMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjMxNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzEzIDAgUgovUGcgMTUgMCBSCi9LIDQwPj4KZW5kb2JqCjMxMyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAzMDYgMCBSCi9LIDMxNCAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMzM1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDMxNSAwIFIKL1BnIDE1IDAgUgovSyA0MT4+CmVuZG9iagozMTUg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzA2IDAgUgovSyAzMTYgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMzNyldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzE4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTcgMCBSCi9QZyAxNSAwIFIKL0sg
NDI+PgplbmRvYmoKMzE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwNiAw
IFIKL0sgMzE4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMzkpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjMwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyNzkgMCBSCi9LIFsz
MDcgMCBSIDMwOSAwIFIgMzExIDAgUiAzMTMgMCBSIDMxNSAwIFIgMzE3IDAgUl0+PgplbmRvYmoK
MzIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjAgMCBSCi9Q
ZyAxNSAwIFIKL0sgNDM+PgplbmRvYmoKMzIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDMxOSAwIFIKL0sgMzIxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAzMjkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjMyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMzIyIDAgUgovUGcgMTUgMCBSCi9LIDQ0Pj4KZW5kb2JqCjMyMiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTkgMCBSCi9LIDMyMyAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMzMxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNCAwIFIKL1BnIDE1IDAgUgovSyA0NT4+CmVuZG9iagoz
MjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzE5IDAgUgovSyAzMjUgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMzMyldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzI3IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjYgMCBSCi9QZyAxNSAwIFIK
L0sgNDY+PgplbmRvYmoKMzI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMx
OSAwIFIKL0sgMzI3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMzUp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjMyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzI4
IDAgUgovUGcgMTUgMCBSCi9LIDQ3Pj4KZW5kb2JqCjMyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAzMTkgMCBSCi9LIDMyOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMzM3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDMzMCAwIFIKL1BnIDE1IDAgUgovSyA0OD4+CmVuZG9iagozMzAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzE5IDAgUgovSyAzMzEgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMzOSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzE5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RSCi9QIDI3OSAwIFIKL0sgWzMyMCAwIFIgMzIyIDAgUiAzMjQgMCBS
IDMyNiAwIFIgMzI4IDAgUiAzMzAgMCBSXT4+CmVuZG9iagozMzQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzMyAwIFIKL1BnIDE1IDAgUgovSyA0OT4+CmVuZG9i
agozMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzMyIDAgUgovSyAzMzQg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMyOSldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzM2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzUgMCBSCi9QZyAxNSAw
IFIKL0sgNTA+PgplbmRvYmoKMzM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDMzMiAwIFIKL0sgMzM2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAz
MzEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjMzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzM3IDAgUgovUGcgMTUgMCBSCi9LIDUxPj4KZW5kb2JqCjMzNyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAzMzIgMCBSCi9LIDMzOCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMzMzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDMzOSAwIFIKL1BnIDE1IDAgUgovSyA1Mj4+CmVuZG9iagozMzkgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzMyIDAgUgovSyAzNDAgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMzNSldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzMyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDI3OSAwIFIKL0sgWzMzMyAwIFIgMzM1IDAgUiAzMzcg
MCBSIDMzOSAwIFJdPj4KZW5kb2JqCjM0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzQyIDAgUgovUGcgMTUgMCBSCi9LIDUzPj4KZW5kb2JqCjM0MiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNDEgMCBSCi9LIDM0MyAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzI5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDUgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0NCAwIFIKL1BnIDE1IDAgUgovSyA1ND4+CmVu
ZG9iagozNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzQxIDAgUgovSyAz
NDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMzMSldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzQ3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDYgMCBSCi9QZyAx
NSAwIFIKL0sgNTU+PgplbmRvYmoKMzQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDM0MSAwIFIKL0sgMzQ3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAzMzMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjM0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzQ4IDAgUgovUGcgMTUgMCBSCi9LIDU2Pj4KZW5kb2JqCjM0OCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAzNDEgMCBSCi9LIDM0OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMzM1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgMjc5IDAgUgovSyBbMzQyIDAgUiAzNDQgMCBSIDM0NiAwIFIgMzQ4IDAgUl0+
PgplbmRvYmoKMjc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDI0IDAg
UgovUGcgMTUgMCBSCi9LIFsyODAgMCBSIDggMjkzIDAgUiAzMDYgMCBSIDMxOSAwIFIgMzMyIDAg
UiAzNDEgMCBSXT4+CmVuZG9iagozNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJs
Ci9QIDM1MSAwIFIKL1BnIDE1IDAgUgovSyA1Nz4+CmVuZG9iagozNTMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1MSAwIFIKL1BnIDE1IDAgUgovSyA1OD4+CmVu
ZG9iagozNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1MSAw
IFIKL1BnIDE1IDAgUgovSyA1OT4+CmVuZG9iagozNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTEkKL1AgMzUwIDAgUgovSyBbMzUyIDAgUiAzNTMgMCBSIDM1NCAwIFJdPj4KZW5kb2Jq
CjM1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzU1IDAgUgovUGcgMTUg
MCBSCi9LIDYwPj4KZW5kb2JqCjM1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzU1IDAgUgovUGcgMTUgMCBSCi9LIDYxPj4KZW5kb2JqCjM1OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU1IDAgUgovUGcgMTUgMCBSCi9LIDYy
Pj4KZW5kb2JqCjM1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzNTAgMCBS
Ci9LIFszNTYgMCBSIDM1NyAwIFIgMzU4IDAgUl0+PgplbmRvYmoKMzYwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0xibAovUCAzNTkgMCBSCi9QZyAxNSAwIFIKL0sgNjM+PgplbmRvYmoK
MzYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTkgMCBSCi9Q
ZyAxNSAwIFIKL0sgNjQ+PgplbmRvYmoKMzYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzNTkgMCBSCi9QZyAxNSAwIFIKL0sgNjU+PgplbmRvYmoKMzU5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDM1MCAwIFIKL0sgWzM2MCAwIFIgMzYxIDAg
UiAzNjIgMCBSXT4+CmVuZG9iagozNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJs
Ci9QIDM2MyAwIFIKL1BnIDE1IDAgUgovSyA2Nj4+CmVuZG9iagozNjUgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MyAwIFIKL1BnIDE1IDAgUgovSyA2Nz4+CmVu
ZG9iagozNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MyAw
IFIKL1BnIDE1IDAgUgovSyA2OD4+CmVuZG9iagozNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDM2MyAwIFIKL1BnIDE1IDAgUgovSyA2OT4+CmVuZG9iagozNjgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MyAwIFIKL1BnIDE1
IDAgUgovSyA3MD4+CmVuZG9iagozNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkK
L1AgMzUwIDAgUgovSyBbMzY0IDAgUiAzNjUgMCBSIDM2NiAwIFIgMzY3IDAgUiAzNjggMCBSXT4+
CmVuZG9iagozNzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDM2OSAwIFIK
L1BnIDE1IDAgUgovSyA3MT4+CmVuZG9iagozNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM2OSAwIFIKL1BnIDE1IDAgUgovSyA3Mj4+CmVuZG9iagozNzIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2OSAwIFIKL1BnIDE1IDAg
UgovSyA3Mz4+CmVuZG9iagozNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1Ag
MzUwIDAgUgovSyBbMzcwIDAgUiAzNzEgMCBSIDM3MiAwIFJdPj4KZW5kb2JqCjM3NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzczIDAgUgovUGcgMTUgMCBSCi9LIDc0Pj4K
ZW5kb2JqCjM3NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzcz
IDAgUgovUGcgMTUgMCBSCi9LIDc1Pj4KZW5kb2JqCjM3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzczIDAgUgovUGcgMTUgMCBSCi9LIDc2Pj4KZW5kb2JqCjM3
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzczIDAgUgovUGcg
MTUgMCBSCi9LIDc3Pj4KZW5kb2JqCjM3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzczIDAgUgovUGcgMTUgMCBSCi9LIDc4Pj4KZW5kb2JqCjM3MyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzNTAgMCBSCi9LIFszNzQgMCBSIDM3NSAwIFIg
Mzc2IDAgUiAzNzcgMCBSIDM3OCAwIFJdPj4KZW5kb2JqCjM1MCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MCi9QIDI0IDAgUgovSyBbMzUxIDAgUiAzNTUgMCBSIDM1OSAwIFIgMzYzIDAg
UiAzNjkgMCBSIDM3MyAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5d
Pj4KZW5kb2JqCjM4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
Mzc5IDAgUgovUGcgMjAgMCBSCi9LIDE0Pj4KZW5kb2JqCjM3OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9IMgovUCAyNCAwIFIKL1BnIDIwIDAgUgovSyBbMCAzODAgMCBSXT4+CmVuZG9i
agozODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4MSAwIFIK
L1BnIDIwIDAgUgovSyAxNT4+CmVuZG9iagozODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvUAovUCAyNCAwIFIKL0sgMzgyIDAgUj4+CmVuZG9iagozODYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4NSAwIFIKL1BnIDIwIDAgUgovSyAxNj4+CmVuZG9i
agozODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzg0IDAgUgovUGcgMjAg
MCBSCi9LIFsxIDM4NiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAw
MDAwNDQzKT4+CmVuZG9iagozODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDM4NyAwIFIKL1BnIDIwIDAgUgovSyAxNz4+CmVuZG9iagozODcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzg0IDAgUgovUGcgMjAgMCBSCi9LIFsyIDM4OCAwIFJd
Ci9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDQ1KT4+CmVuZG9iagoz
OTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4OSAwIFIKL1Bn
IDIwIDAgUgovSyAxOD4+CmVuZG9iagozODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgMzg0IDAgUgovUGcgMjAgMCBSCi9LIFszIDM5MCAwIFJdCi9BIFs8PC9PIC9UYWJsZQov
U2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDQ3KT4+CmVuZG9iagozOTIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5MSAwIFIKL1BnIDIwIDAgUgovSyAxOT4+CmVu
ZG9iagozOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzg0IDAgUgovUGcg
MjAgMCBSCi9LIFs0IDM5MiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9k
ZTAwMDAwNDQ5KT4+CmVuZG9iagozOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDM5MyAwIFIKL1BnIDIwIDAgUgovSyAyMD4+CmVuZG9iagozOTMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzg0IDAgUgovUGcgMjAgMCBSCi9LIFs1IDM5NCAw
IFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDUxKT4+CmVuZG9i
agozOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5NSAwIFIK
L1BnIDIwIDAgUgovSyAyMT4+CmVuZG9iagozOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEgKL1AgMzg0IDAgUgovUGcgMjAgMCBSCi9LIFs2IDM5NiAwIFJdCi9BIFs8PC9PIC9UYWJs
ZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDUzKT4+CmVuZG9iagozOTggMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5NyAwIFIKL1BnIDIwIDAgUgovSyAyMj4+
CmVuZG9iagozOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzg0IDAgUgov
UGcgMjAgMCBSCi9LIFs3IDM5OCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAo
bm9kZTAwMDAwNDU1KT4+CmVuZG9iago0MDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDM5OSAwIFIKL1BnIDIwIDAgUgovSyAyMz4+CmVuZG9iagozOTkgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzg0IDAgUgovUGcgMjAgMCBSCi9LIFs4IDQw
MCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDU3KT4+CmVu
ZG9iago0MDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwMSAw
IFIKL1BnIDIwIDAgUgovSyAyND4+CmVuZG9iago0MDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEgKL1AgMzg0IDAgUgovUGcgMjAgMCBSCi9LIFs5IDQwMiAwIFJdCi9BIFs8PC9PIC9U
YWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDU5KT4+CmVuZG9iago0MDQgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwMyAwIFIKL1BnIDIwIDAgUgovSyAy
NT4+CmVuZG9iago0MDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzg0IDAg
UgovUGcgMjAgMCBSCi9LIFsxMCA0MDQgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1
bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQov
SUQgKG5vZGUwMDAwMDQ2MSk+PgplbmRvYmoKNDA2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA0MDUgMCBSCi9QZyAyMCAwIFIKL0sgMjY+PgplbmRvYmoKNDA1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM4NCAwIFIKL1BnIDIwIDAgUgovSyBb
MTEgNDA2IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0NjMp
Pj4KZW5kb2JqCjM4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzODMgMCBS
Ci9LIFszODUgMCBSIDM4NyAwIFIgMzg5IDAgUiAzOTEgMCBSIDM5MyAwIFIgMzk1IDAgUiAzOTcg
MCBSIDM5OSAwIFIgNDAxIDAgUiA0MDMgMCBSIDQwNSAwIFJdPj4KZW5kb2JqCjQwOSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDA4IDAgUgovUGcgMjAgMCBSCi9L
IDI3Pj4KZW5kb2JqCjQwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MDcg
MCBSCi9LIDQwOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDQzKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago0MTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQxMCAw
IFIKL1BnIDIwIDAgUgovSyAyOD4+CmVuZG9iago0MTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDA3IDAgUgovSyA0MTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQ0NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0MTIgMCBSCi9QZyAyMCAwIFIKL0sgMjk+PgplbmRvYmoKNDEyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwNyAwIFIKL0sgNDEzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NDcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxNSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDE0IDAgUgovUGcgMjAgMCBSCi9LIDMwPj4KZW5k
b2JqCjQxNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MDcgMCBSCi9LIDQx
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDQ5KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MTcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQxNiAwIFIKL1BnIDIw
IDAgUgovSyAzMT4+CmVuZG9iago0MTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDA3IDAgUgovSyA0MTcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQ1MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNDE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA0MTggMCBSCi9QZyAyMCAwIFIKL0sgMzI+PgplbmRvYmoKNDE4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQwNyAwIFIKL0sgNDE5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0NTMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDIwIDAgUgovUGcgMjAgMCBSCi9LIDMzPj4KZW5kb2JqCjQyMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MDcgMCBSCi9LIDQyMSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDU1KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MjMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyMiAwIFIKL1BnIDIwIDAgUgovSyAz
ND4+CmVuZG9iago0MjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDA3IDAg
UgovSyA0MjMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQ1NyldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNDI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MjQgMCBS
Ci9QZyAyMCAwIFIKL0sgMzU+PgplbmRvYmoKNDI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDQwNyAwIFIKL0sgNDI1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDA0NTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjQyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNDI2IDAgUgovUGcgMjAgMCBSCi9LIDM2Pj4KZW5kb2JqCjQyNiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MDcgMCBSCi9LIDQyNyAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDYxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MjkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyOCAwIFIKL1BnIDIwIDAgUgovSyAzNz4+CmVuZG9i
ago0MjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDA3IDAgUgovSyA0Mjkg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQ2MyldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDA3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM4MyAwIFIKL0sgWzQwOCAwIFIgNDEw
IDAgUiA0MTIgMCBSIDQxNCAwIFIgNDE2IDAgUiA0MTggMCBSIDQyMCAwIFIgNDIyIDAgUiA0MjQg
MCBSIDQyNiAwIFIgNDI4IDAgUl0+PgplbmRvYmoKNDMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA0MzEgMCBSCi9QZyAyMCAwIFIKL0sgMzg+PgplbmRvYmoKNDMx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQzMCAwIFIKL0sgNDMyIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NDMpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQzNCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDMzIDAgUgovUGcgMjAgMCBSCi9L
IDM5Pj4KZW5kb2JqCjQzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MzAg
MCBSCi9LIDQzNCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDQ1KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago0MzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQzNSAw
IFIKL1BnIDIwIDAgUgovSyA0MD4+CmVuZG9iago0MzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDMwIDAgUgovSyA0MzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQ0NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0MzcgMCBSCi9QZyAyMCAwIFIKL0sgNDE+PgplbmRvYmoKNDM3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQzMCAwIFIKL0sgNDM4IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NDkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ0MCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDM5IDAgUgovUGcgMjAgMCBSCi9LIDQyPj4KZW5k
b2JqCjQzOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MzAgMCBSCi9LIDQ0
MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDUxKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ0MSAwIFIKL1BnIDIw
IDAgUgovSyA0Mz4+CmVuZG9iago0NDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDMwIDAgUgovSyA0NDIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQ1MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNDQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA0NDMgMCBSCi9QZyAyMCAwIFIKL0sgNDQ+PgplbmRvYmoKNDQzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQzMCAwIFIKL0sgNDQ0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0NTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDQ1IDAgUgovUGcgMjAgMCBSCi9LIDQ1Pj4KZW5kb2JqCjQ0NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MzAgMCBSCi9LIDQ0NiAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDU3KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ0NyAwIFIKL1BnIDIwIDAgUgovSyA0
Nj4+CmVuZG9iago0NDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDMwIDAg
UgovSyA0NDggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQ1OSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNDUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NDkgMCBS
Ci9QZyAyMCAwIFIKL0sgNDc+PgplbmRvYmoKNDQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDQzMCAwIFIKL0sgNDUwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDA0NjEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjQ1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNDUxIDAgUgovUGcgMjAgMCBSCi9LIDQ4Pj4KZW5kb2JqCjQ1MSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MzAgMCBSCi9LIDQ1MiAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDYzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MzAgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVFIKL1AgMzgzIDAgUgovSyBbNDMxIDAgUiA0MzMgMCBSIDQzNSAwIFIgNDM3
IDAgUiA0MzkgMCBSIDQ0MSAwIFIgNDQzIDAgUiA0NDUgMCBSIDQ0NyAwIFIgNDQ5IDAgUiA0NTEg
MCBSXT4+CmVuZG9iago0NTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDQ1NCAwIFIKL1BnIDIwIDAgUgovSyA0OT4+CmVuZG9iago0NTQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgNDUzIDAgUgovSyA0NTUgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDQ0MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA0NTYgMCBSCi9QZyAyMCAwIFIKL0sgNTA+PgplbmRvYmoKNDU2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ1MyAwIFIKL0sgNDU3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NDUpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ1OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDU4IDAgUgovUGcgMjAgMCBSCi9L
IDUxPj4KZW5kb2JqCjQ1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NTMg
MCBSCi9LIDQ1OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDQ3KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago0NjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2MCAw
IFIKL1BnIDIwIDAgUgovSyA1Mj4+CmVuZG9iago0NjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDUzIDAgUgovSyA0NjEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQ0OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0NjIgMCBSCi9QZyAyMCAwIFIKL0sgNTM+PgplbmRvYmoKNDYyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ1MyAwIFIKL0sgNDYzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NTEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ2NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDY0IDAgUgovUGcgMjAgMCBSCi9LIDU0Pj4KZW5k
b2JqCjQ2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NTMgMCBSCi9LIDQ2
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDUzKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0Njcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2NiAwIFIKL1BnIDIw
IDAgUgovSyA1NT4+CmVuZG9iago0NjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDUzIDAgUgovSyA0NjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQ1NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNDY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA0NjggMCBSCi9QZyAyMCAwIFIKL0sgNTY+PgplbmRvYmoKNDY4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQ1MyAwIFIKL0sgNDY5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0NTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDcwIDAgUgovUGcgMjAgMCBSCi9LIDU3Pj4KZW5kb2JqCjQ3MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NTMgMCBSCi9LIDQ3MSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDU5KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NzMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ3MiAwIFIKL1BnIDIwIDAgUgovSyA1
OD4+CmVuZG9iago0NzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDUzIDAg
UgovSyA0NzMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQ2MSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNDc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NzQgMCBS
Ci9QZyAyMCAwIFIKL0sgNTk+PgplbmRvYmoKNDc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDQ1MyAwIFIKL0sgNDc1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDA0NjMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjQ1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgov
UCAzODMgMCBSCi9LIFs0NTQgMCBSIDQ1NiAwIFIgNDU4IDAgUiA0NjAgMCBSIDQ2MiAwIFIgNDY0
IDAgUiA0NjYgMCBSIDQ2OCAwIFIgNDcwIDAgUiA0NzIgMCBSIDQ3NCAwIFJdPj4KZW5kb2JqCjQ3
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDc3IDAgUgovUGcg
MjAgMCBSCi9LIDYwPj4KZW5kb2JqCjQ3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA0NzYgMCBSCi9LIDQ3OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwNDQzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago0ODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDQ3OSAwIFIKL1BnIDIwIDAgUgovSyA2MT4+CmVuZG9iago0NzkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgNDc2IDAgUgovSyA0ODAgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDQ0NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA0ODEgMCBSCi9QZyAyMCAwIFIKL0sgNjI+PgplbmRvYmoKNDgx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ3NiAwIFIKL0sgNDgyIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NDcpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ4NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDgzIDAgUgovUGcgMjAgMCBSCi9L
IDYzPj4KZW5kb2JqCjQ4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NzYg
MCBSCi9LIDQ4NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDQ5KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago0ODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ4NSAw
IFIKL1BnIDIwIDAgUgovSyA2ND4+CmVuZG9iago0ODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDc2IDAgUgovSyA0ODYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQ1MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0ODcgMCBSCi9QZyAyMCAwIFIKL0sgNjU+PgplbmRvYmoKNDg3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ3NiAwIFIKL0sgNDg4IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NTMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ5MCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDg5IDAgUgovUGcgMjAgMCBSCi9LIDY2Pj4KZW5k
b2JqCjQ4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NzYgMCBSCi9LIDQ5
MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDU1KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5MSAwIFIKL1BnIDIw
IDAgUgovSyA2Nz4+CmVuZG9iago0OTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDc2IDAgUgovSyA0OTIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQ1NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNDk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA0OTMgMCBSCi9QZyAyMCAwIFIKL0sgNjg+PgplbmRvYmoKNDkzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQ3NiAwIFIKL0sgNDk0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0NTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ5NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDk1IDAgUgovUGcgMjAgMCBSCi9LIDY5Pj4KZW5kb2JqCjQ5NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NzYgMCBSCi9LIDQ5NiAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDYxKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5NyAwIFIKL1BnIDIwIDAgUgovSyA3
MD4+CmVuZG9iago0OTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDc2IDAg
UgovSyA0OTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQ2MyldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNDc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM4MyAwIFIKL0sgWzQ3
NyAwIFIgNDc5IDAgUiA0ODEgMCBSIDQ4MyAwIFIgNDg1IDAgUiA0ODcgMCBSIDQ4OSAwIFIgNDkx
IDAgUiA0OTMgMCBSIDQ5NSAwIFIgNDk3IDAgUl0+PgplbmRvYmoKNTAxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MDAgMCBSCi9QZyAyMCAwIFIKL0sgNzE+Pgpl
bmRvYmoKNTAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5OSAwIFIKL0sg
NTAxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NDMpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUw
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTAyIDAgUgovUGcg
MjAgMCBSCi9LIDcyPj4KZW5kb2JqCjUwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA0OTkgMCBSCi9LIDUwMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwNDQ1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago1MDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDUwNCAwIFIKL1BnIDIwIDAgUgovSyA3Mz4+CmVuZG9iago1MDQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgNDk5IDAgUgovSyA1MDUgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDQ0NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA1MDYgMCBSCi9QZyAyMCAwIFIKL0sgNzQ+PgplbmRvYmoKNTA2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5OSAwIFIKL0sgNTA3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NDkpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUwOSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTA4IDAgUgovUGcgMjAgMCBSCi9L
IDc1Pj4KZW5kb2JqCjUwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0OTkg
MCBSCi9LIDUwOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDUxKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago1MTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxMCAw
IFIKL1BnIDIwIDAgUgovSyA3Nj4+CmVuZG9iago1MTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDk5IDAgUgovSyA1MTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQ1MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNTEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA1MTIgMCBSCi9QZyAyMCAwIFIKL0sgNzc+PgplbmRvYmoKNTEyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5OSAwIFIKL0sgNTEzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUxNSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTE0IDAgUgovUGcgMjAgMCBSCi9LIDc4Pj4KZW5k
b2JqCjUxNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0OTkgMCBSCi9LIDUx
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDU3KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1MTcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxNiAwIFIKL1BnIDIw
IDAgUgovSyA3OT4+CmVuZG9iago1MTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDk5IDAgUgovSyA1MTcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQ1OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNTE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA1MTggMCBSCi9QZyAyMCAwIFIKL0sgODA+PgplbmRvYmoKNTE4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQ5OSAwIFIKL0sgNTE5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0NjEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNTIwIDAgUgovUGcgMjAgMCBSCi9LIDgxPj4KZW5kb2JqCjUyMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0OTkgMCBSCi9LIDUyMSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDYzKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzgzIDAgUgovSyBbNTAwIDAgUiA1MDIgMCBSIDUw
NCAwIFIgNTA2IDAgUiA1MDggMCBSIDUxMCAwIFIgNTEyIDAgUiA1MTQgMCBSIDUxNiAwIFIgNTE4
IDAgUiA1MjAgMCBSXT4+CmVuZG9iago1MjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDUyMyAwIFIKL1BnIDIwIDAgUgovSyA4Mj4+CmVuZG9iago1MjMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNTIyIDAgUgovSyA1MjQgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQ0MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTI2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MjUgMCBSCi9QZyAyMCAwIFIKL0sgODM+Pgpl
bmRvYmoKNTI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDUyMiAwIFIKL0sg
NTI2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NDUpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUy
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTI3IDAgUgovUGcg
MjAgMCBSCi9LIDg0Pj4KZW5kb2JqCjUyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA1MjIgMCBSCi9LIDUyOCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwNDQ3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago1MzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDUyOSAwIFIKL1BnIDIwIDAgUgovSyA4NT4+CmVuZG9iago1MjkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgNTIyIDAgUgovSyA1MzAgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDQ0OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA1MzEgMCBSCi9QZyAyMCAwIFIKL0sgODY+PgplbmRvYmoKNTMx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDUyMiAwIFIKL0sgNTMyIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NTEpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUzNCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTMzIDAgUgovUGcgMjAgMCBSCi9L
IDg3Pj4KZW5kb2JqCjUzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1MjIg
MCBSCi9LIDUzNCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDUzKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago1MzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUzNSAw
IFIKL1BnIDIwIDAgUgovSyA4OD4+CmVuZG9iago1MzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNTIyIDAgUgovSyA1MzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQ1NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNTM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA1MzcgMCBSCi9QZyAyMCAwIFIKL0sgODk+PgplbmRvYmoKNTM3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDUyMiAwIFIKL0sgNTM4IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0NTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjU0MCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTM5IDAgUgovUGcgMjAgMCBSCi9LIDkwPj4KZW5k
b2JqCjUzOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1MjIgMCBSCi9LIDU0
MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDU5KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1NDIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU0MSAwIFIKL1BnIDIw
IDAgUgovSyA5MT4+CmVuZG9iago1NDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNTIyIDAgUgovSyA1NDIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQ2MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNTQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA1NDMgMCBSCi9QZyAyMCAwIFIKL0sgOTI+PgplbmRvYmoKNTQzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDUyMiAwIFIKL0sgNTQ0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0NjMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUyMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCAzODMgMCBSCi9LIFs1MjMgMCBSIDUyNSAwIFIgNTI3IDAgUiA1MjkgMCBSIDUz
MSAwIFIgNTMzIDAgUiA1MzUgMCBSIDUzNyAwIFIgNTM5IDAgUiA1NDEgMCBSIDU0MyAwIFJdPj4K
ZW5kb2JqCjM4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQovUCAyNCAwIFIK
L1BnIDIwIDAgUgovSyBbMzg0IDAgUiAxMiA0MDcgMCBSIDQzMCAwIFIgNDUzIDAgUiA0NzYgMCBS
IDQ5OSAwIFIgNTIyIDAgUl0+PgplbmRvYmoKNTQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA1NDUgMCBSCi9QZyAyMCAwIFIKL0sgOTM+PgplbmRvYmoKNTQ1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDI0IDAgUgovUGcgMjAgMCBSCi9LIFsx
MyA1NDYgMCBSXT4+CmVuZG9iago1NDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDU0NyAwIFIKL1BnIDIwIDAgUgovSyA5ND4+CmVuZG9iago1NDcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgNTQ4IDAgUj4+CmVuZG9iago1NTAg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU0OSAwIFIKL1BnIDIw
IDAgUgovSyA5NT4+CmVuZG9iago1NTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDU0OSAwIFIKL1BnIDIwIDAgUgovSyA5Nj4+CmVuZG9iago1NDkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgWzU1MCAwIFIgNTUxIDAgUl0+Pgpl
bmRvYmoKNTUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1NTIg
MCBSCi9QZyAyMCAwIFIKL0sgOTc+PgplbmRvYmoKNTUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1AKL1AgMjQgMCBSCi9LIDU1MyAwIFI+PgplbmRvYmoKNTU1IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1NTQgMCBSCi9QZyAyMCAwIFIKL0sgOTg+Pgpl
bmRvYmoKNTU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9LIDU1
NSAwIFI+PgplbmRvYmoKMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRG9jdW1lbnQK
L0xhbmcgKGVuKQovUCAyMyAwIFIKL0sgWzI1IDAgUiAyNyAwIFIgMjkgMCBSIDMxIDAgUiA0NCAw
IFIgNDcgMCBSIDQ5IDAgUiA1MCAwIFIgNTIgMCBSIDE2NiAwIFIgMTczIDAgUiAxNzUgMCBSIDE3
NyAwIFIgMTg2IDAgUiAxODggMCBSIDE5MCAwIFIgMTkyIDAgUiAxOTQgMCBSIDE5NSAwIFIgMTk2
IDAgUiAxOTggMCBSIDE5OSAwIFIgMjAwIDAgUiAyMDIgMCBSIDIwMyAwIFIgMjA0IDAgUiAyMDYg
MCBSIDIwNyAwIFIgMjA4IDAgUiAyMTAgMCBSIDIxMSAwIFIgMjEyIDAgUiAyMjkgMCBSIDIzMSAw
IFIgMjUyIDAgUiAyNTQgMCBSIDI1NiAwIFIgMjYxIDAgUiAyNjYgMCBSIDI3MSAwIFIgMjczIDAg
UiAyNzUgMCBSIDI3OSAwIFIgMzUwIDAgUiAzNzkgMCBSIDM4MSAwIFIgMzgzIDAgUiA1NDUgMCBS
IDU0NyAwIFIgNTQ5IDAgUiA1NTIgMCBSIDU1NCAwIFJdPj4KZW5kb2JqCjU1NiAwIG9iagpbNTAg
MCBSIDU0IDAgUiA1NiAwIFIgNTggMCBSIDYxIDAgUiA4NSAwIFIgNTIgMCBSIDI2IDAgUiAyOCAw
IFIgMzAgMCBSIDMzIDAgUiAzNCAwIFIgMzUgMCBSIDM3IDAgUiAzOCAwIFIgMzkgMCBSIDQwIDAg
UiA0MSAwIFIgNDIgMCBSIDQzIDAgUiA0NSAwIFIgNDYgMCBSIDQ4IDAgUiA0OSAwIFIgNTEgMCBS
IDU1IDAgUiA1NyAwIFIgNTkgMCBSIDYyIDAgUiA2NSAwIFIgNjcgMCBSIDY5IDAgUiA3MiAwIFIg
NzQgMCBSIDc2IDAgUiA3OSAwIFIgODEgMCBSIDgzIDAgUiA4NiAwIFJdCmVuZG9iago1NTcgMCBv
YmoKWzEwOSAwIFIgMTU3IDAgUiA1MiAwIFIgMTczIDAgUiA4OSAwIFIgOTEgMCBSIDkzIDAgUiA5
NiAwIFIgOTggMCBSIDEwMCAwIFIgMTAzIDAgUiAxMDUgMCBSIDEwNyAwIFIgMTEwIDAgUiAxMTMg
MCBSIDExNSAwIFIgMTE3IDAgUiAxMTggMCBSIDExOSAwIFIgMTIwIDAgUiAxMjMgMCBSIDEyNSAw
IFIgMTI3IDAgUiAxMzAgMCBSIDEzMiAwIFIgMTM0IDAgUiAxMzcgMCBSIDEzOSAwIFIgMTQxIDAg
UiAxNDQgMCBSIDE0NiAwIFIgMTQ4IDAgUiAxNTEgMCBSIDE1MyAwIFIgMTU1IDAgUiAxNTggMCBS
IDE2MSAwIFIgMTYzIDAgUiAxNjUgMCBSIDE2NyAwIFIgMTY4IDAgUiAxNjkgMCBSIDE3MCAwIFIg
MTcxIDAgUiAxNzIgMCBSIDE3NCAwIFIgMTc2IDAgUl0KZW5kb2JqCjU1OCAwIG9iagpbMTg4IDAg
UiAyMjkgMCBSIDE3OSAwIFIgMTgwIDAgUiAxODEgMCBSIDE4MyAwIFIgMTg0IDAgUiAxODUgMCBS
IDE4NyAwIFIgMTg5IDAgUiAxOTEgMCBSIDE5MyAwIFIgMTk0IDAgUiAxOTUgMCBSIDE5NyAwIFIg
MTk4IDAgUiAxOTkgMCBSIDIwMSAwIFIgMjAyIDAgUiAyMDMgMCBSIDIwNSAwIFIgMjA2IDAgUiAy
MDcgMCBSIDIwOSAwIFIgMjEwIDAgUiAyMTEgMCBSIDIxNCAwIFIgMjE1IDAgUiAyMTYgMCBSIDIx
OCAwIFIgMjE5IDAgUiAyMjAgMCBSIDIyMiAwIFIgMjIzIDAgUiAyMjQgMCBSIDIyNiAwIFIgMjI3
IDAgUiAyMjggMCBSIDIzMCAwIFIgMjMzIDAgUiAyMzQgMCBSIDIzNSAwIFIgMjM3IDAgUiAyMzgg
MCBSIDIzOSAwIFIgMjQxIDAgUiAyNDIgMCBSIDI0MyAwIFIgMjQ1IDAgUiAyNDYgMCBSIDI0NyAw
IFIgMjQ5IDAgUiAyNTAgMCBSIDI1MSAwIFJdCmVuZG9iago1NTkgMCBvYmoKWzI1MiAwIFIgMjcz
IDAgUiAyODEgMCBSIDI4MyAwIFIgMjg1IDAgUiAyODcgMCBSIDI4OSAwIFIgMjkxIDAgUiAyNzkg
MCBSIDI1MyAwIFIgMjU1IDAgUiAyNTcgMCBSIDI1OSAwIFIgMjYwIDAgUiAyNjIgMCBSIDI2NCAw
IFIgMjY1IDAgUiAyNjcgMCBSIDI2OSAwIFIgMjcwIDAgUiAyNzIgMCBSIDI3NCAwIFIgMjc2IDAg
UiAyNzcgMCBSIDI3OCAwIFIgMjgyIDAgUiAyODQgMCBSIDI4NiAwIFIgMjg4IDAgUiAyOTAgMCBS
IDI5MiAwIFIgMjk1IDAgUiAyOTcgMCBSIDI5OSAwIFIgMzAxIDAgUiAzMDMgMCBSIDMwNSAwIFIg
MzA4IDAgUiAzMTAgMCBSIDMxMiAwIFIgMzE0IDAgUiAzMTYgMCBSIDMxOCAwIFIgMzIxIDAgUiAz
MjMgMCBSIDMyNSAwIFIgMzI3IDAgUiAzMjkgMCBSIDMzMSAwIFIgMzM0IDAgUiAzMzYgMCBSIDMz
OCAwIFIgMzQwIDAgUiAzNDMgMCBSIDM0NSAwIFIgMzQ3IDAgUiAzNDkgMCBSIDM1MiAwIFIgMzUz
IDAgUiAzNTQgMCBSIDM1NiAwIFIgMzU3IDAgUiAzNTggMCBSIDM2MCAwIFIgMzYxIDAgUiAzNjIg
MCBSIDM2NCAwIFIgMzY1IDAgUiAzNjYgMCBSIDM2NyAwIFIgMzY4IDAgUiAzNzAgMCBSIDM3MSAw
IFIgMzcyIDAgUiAzNzQgMCBSIDM3NSAwIFIgMzc2IDAgUiAzNzcgMCBSIDM3OCAwIFJdCmVuZG9i
ago1NjAgMCBvYmoKWzM3OSAwIFIgMzg1IDAgUiAzODcgMCBSIDM4OSAwIFIgMzkxIDAgUiAzOTMg
MCBSIDM5NSAwIFIgMzk3IDAgUiAzOTkgMCBSIDQwMSAwIFIgNDAzIDAgUiA0MDUgMCBSIDM4MyAw
IFIgNTQ1IDAgUiAzODAgMCBSIDM4MiAwIFIgMzg2IDAgUiAzODggMCBSIDM5MCAwIFIgMzkyIDAg
UiAzOTQgMCBSIDM5NiAwIFIgMzk4IDAgUiA0MDAgMCBSIDQwMiAwIFIgNDA0IDAgUiA0MDYgMCBS
IDQwOSAwIFIgNDExIDAgUiA0MTMgMCBSIDQxNSAwIFIgNDE3IDAgUiA0MTkgMCBSIDQyMSAwIFIg
NDIzIDAgUiA0MjUgMCBSIDQyNyAwIFIgNDI5IDAgUiA0MzIgMCBSIDQzNCAwIFIgNDM2IDAgUiA0
MzggMCBSIDQ0MCAwIFIgNDQyIDAgUiA0NDQgMCBSIDQ0NiAwIFIgNDQ4IDAgUiA0NTAgMCBSIDQ1
MiAwIFIgNDU1IDAgUiA0NTcgMCBSIDQ1OSAwIFIgNDYxIDAgUiA0NjMgMCBSIDQ2NSAwIFIgNDY3
IDAgUiA0NjkgMCBSIDQ3MSAwIFIgNDczIDAgUiA0NzUgMCBSIDQ3OCAwIFIgNDgwIDAgUiA0ODIg
MCBSIDQ4NCAwIFIgNDg2IDAgUiA0ODggMCBSIDQ5MCAwIFIgNDkyIDAgUiA0OTQgMCBSIDQ5NiAw
IFIgNDk4IDAgUiA1MDEgMCBSIDUwMyAwIFIgNTA1IDAgUiA1MDcgMCBSIDUwOSAwIFIgNTExIDAg
UiA1MTMgMCBSIDUxNSAwIFIgNTE3IDAgUiA1MTkgMCBSIDUyMSAwIFIgNTI0IDAgUiA1MjYgMCBS
IDUyOCAwIFIgNTMwIDAgUiA1MzIgMCBSIDUzNCAwIFIgNTM2IDAgUiA1MzggMCBSIDU0MCAwIFIg
NTQyIDAgUiA1NDQgMCBSIDU0NiAwIFIgNTQ4IDAgUiA1NTAgMCBSIDU1MSAwIFIgNTUzIDAgUiA1
NTUgMCBSXQplbmRvYmoKNTYxIDAgb2JqCjw8L1R5cGUgL1BhcmVudFRyZWUKL051bXMgWzAgNTU2
IDAgUiAxIDU1NyAwIFIgMiA1NTggMCBSIDMgNTU5IDAgUiA0IDU2MCAwIFJdPj4KZW5kb2JqCjU2
MiAwIG9iago8PC9MaW1pdHMgWyhub2RlMDAwMDAwNDIpIChub2RlMDAwMDA0NjMpXQovTmFtZXMg
Wyhub2RlMDAwMDAwNDIpIDU0IDAgUiAobm9kZTAwMDAwMDQ0KSA1NiAwIFIgKG5vZGUwMDAwMDA0
NikgNTggMCBSIChub2RlMDAwMDAzMjkpIDI4MSAwIFIgKG5vZGUwMDAwMDMzMSkgMjgzIDAgUiAo
bm9kZTAwMDAwMzMzKSAyODUgMCBSIChub2RlMDAwMDAzMzUpIDI4NyAwIFIgKG5vZGUwMDAwMDMz
NykgMjg5IDAgUiAobm9kZTAwMDAwMzM5KSAyOTEgMCBSIChub2RlMDAwMDA0NDMpIDM4NSAwIFIg
KG5vZGUwMDAwMDQ0NSkgMzg3IDAgUiAobm9kZTAwMDAwNDQ3KSAzODkgMCBSIChub2RlMDAwMDA0
NDkpIDM5MSAwIFIgKG5vZGUwMDAwMDQ1MSkgMzkzIDAgUiAobm9kZTAwMDAwNDUzKSAzOTUgMCBS
IChub2RlMDAwMDA0NTUpIDM5NyAwIFIgKG5vZGUwMDAwMDQ1NykgMzk5IDAgUiAobm9kZTAwMDAw
NDU5KSA0MDEgMCBSIChub2RlMDAwMDA0NjEpIDQwMyAwIFIgKG5vZGUwMDAwMDQ2MykgNDA1IDAg
Ul0+PgplbmRvYmoKNTYzIDAgb2JqCjw8L0tpZHMgWzU2MiAwIFJdPj4KZW5kb2JqCjIzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdFRyZWVSb290Ci9LIDI0IDAgUgovUGFyZW50VHJlZU5leHRLZXkgNQov
UGFyZW50VHJlZSA1NjEgMCBSCi9JRFRyZWUgNTYzIDAgUj4+CmVuZG9iago1NjQgMCBvYmoKPDwv
VHlwZSAvQ2F0YWxvZwovUGFnZXMgMjIgMCBSCi9NYXJrSW5mbyA8PC9UeXBlIC9NYXJrSW5mbwov
TWFya2VkIHRydWU+PgovU3RydWN0VHJlZVJvb3QgMjMgMCBSCi9WaWV3ZXJQcmVmZXJlbmNlcyA8
PC9UeXBlIC9WaWV3ZXJQcmVmZXJlbmNlcwovRGlzcGxheURvY1RpdGxlIHRydWU+PgovTGFuZyAo
ZW4pPj4KZW5kb2JqCjU2NSAwIG9iago8PC9MZW5ndGgxIDQ1NjE2Ci9GaWx0ZXIgL0ZsYXRlRGVj
b2RlCi9MZW5ndGggMTE1Njc+PiBzdHJlYW0KeJztfQl0VFXW7j5nn3Onmm4lVZVUpqpKKEIIkJAJ
A0FKZA4iIiJTMExhkCESUDEgoW1naaARCIgyNiIixkCrYFDUaCtDAy3RRkS0AbXtEvl9qBiSk/fu
rYTBv3v9/db633trvVXfTt06VXXr3HP2Pnu8t26AAIAdqgCh9Nbbs3JmTrJWAJCnAWDExJnjy8+6
Sl8DIGEA2DHx3rn+G/d0VQB4HwA6vKx8yswx9O4LALTa+HzK+IpykEEGAGN/65QZ88v+cHT3/wAo
2ALQ6dDUyeMndZg+uAiAjAWAgqlTJ4+3v5zoByA3AEC7qTPn3l+eFtgEMLEcYMibM2ZPHL9v8a4b
ABwhgPQJM8ffX+79UeoMAJcAwD9r/MzJwR03PQiAfQCIKJ9dMbflJIwGIPHG5+VzJpcvGL/pawC5
GkB+HgAoKEBbWgCBAMTW4BDIhPvBChR0CIExs+9oABRggGCi5a9Gf/8EBECeKZIB9MDPc37JcRw2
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
+H2Rh7Q8Mk7aaJyXA5ByoY57oU7+CeqkWqiTDkMZPxV5ljKgjr8LK/g80KRFUGf0qXxknD/4r8HL
YCTfCzvYm+bzWD4TRmIlpJvtWthB3zRyMgA+LNJWRsB2432+KPI9c34/wA72LkzHjyCR18IG3g18
8iQYwDPAx7uBl20zLNtVGLz8d8YWRRRRRBFFFFFEEUUUUUQRRRRRRBFFFFFEEUUUUUQRRRRRRBFF
FFFEEUUUUUQRRRRRRBFFFFFEEUUUUUTxfwvR3ztEEUUUUUQRRRRRRBFFFFFEEUUUUUQRRRRRRBFF
FFFEEUUUbZCM+7Gdh0zjLnr/E7mM2rYKZW5kc3RyZWFtCmVuZG9iago1NjYgMCBvYmoKPDwvVHlw
ZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1lIC9BQUFBQUErRGVqYVZ1U2Fucy1Cb2xkCi9GbGFn
cyA0Ci9Bc2NlbnQgOTI4LjIyMjY2Ci9EZXNjZW50IC0yMzUuODM5ODQKL1N0ZW1WIDkxLjc5Njg3
NQovQ2FwSGVpZ2h0IDM1OC4zOTg0NAovSXRhbGljQW5nbGUgMAovRm9udEJCb3ggWy0xMDY5LjMz
NTk0IC00MTUuMDM5MDYgMTk3NS4wOTc3IDExNzUuMjkyOTddCi9Gb250RmlsZTIgNTY1IDAgUj4+
CmVuZG9iago1NjcgMCBvYmoKPDwvVHlwZSAvRm9udAovRm9udERlc2NyaXB0b3IgNTY2IDAgUgov
QmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL1N1YnR5cGUgL0NJREZvbnRUeXBlMgov
Q0lEVG9HSURNYXAgL0lkZW50aXR5Ci9DSURTeXN0ZW1JbmZvIDw8L1JlZ2lzdHJ5IChBZG9iZSkK
L09yZGVyaW5nIChJZGVudGl0eSkKL1N1cHBsZW1lbnQgMD4+Ci9XIFswIFs2MDAuMDk3NjYgMCAw
IDM0OC4xNDQ1M10gOCBbMTAwMS45NTMxMyAwIDAgNDU3LjAzMTI1IDQ1Ny4wMzEyNSAwIDgzNy44
OTA2MyAzNzkuODgyODEgNDE1LjAzOTA2IDM3OS44ODI4MSAzNjUuMjM0MzhdIDE5IDI3IDY5NS44
MDA3OCAyOSBbMzk5LjkwMjM0XSAzNCBbNTgwLjA3ODEzIDAgNzczLjkyNTc4IDc2Mi4yMDcwMyA3
MzMuODg2NzIgODMwLjA3ODEzIDY4My4xMDU0NyA2ODMuMTA1NDcgODIwLjgwMDc4IDAgMzcyLjA3
MDMxIDAgNzc0LjkwMjM0IDYzNy4yMDcwMyA5OTUuMTE3MTkgODM2LjkxNDA2IDg1MC4wOTc2NiA3
MzIuOTEwMTYgODUwLjA5NzY2IDc3MC4wMTk1MyA3MjAuMjE0ODQgNjgyLjEyODkxIDgxMi4wMTE3
MiA3NzMuOTI1NzggMTEwMy4wMjczNF0gNjggWzY3NC44MDQ2OSA3MTUuODIwMzEgNTkyLjc3MzQ0
IDcxNS44MjAzMSA2NzguMjIyNjYgNDM1LjA1ODU5IDcxNS44MjAzMSA3MTEuOTE0MDYgMzQyLjc3
MzQ0IDAgNjY1LjAzOTA2IDM0Mi43NzM0NCAxMDQxLjk5MjE5IDcxMS45MTQwNiA2ODcuMDExNzIg
NzE1LjgyMDMxIDAgNDkzLjE2NDA2IDU5NS4yMTQ4NCA0NzguMDI3MzQgNzExLjkxNDA2IDY1MS44
NTU0NyA5MjMuODI4MTMgNjQ1LjAxOTUzIDY1MS44NTU0NyA1ODIuMDMxMjVdIDk3IDMyMjkgODM3
Ljg5MDYzIDUwMzcgWzgxMC4wNTg1OSA3NDEuMjEwOTQgNzQxLjIxMDk0XV0KL0RXIDA+PgplbmRv
YmoKNTY4IDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAzNDM+PiBzdHJlYW0K
eJxdkstugzAQRff+Ci+bReQHkIeEkAgJEos+VJoPIGaglopBxlnw95U9NJG6AOmM73jueIYV1bky
2lH2YUdVg6OdNq2FebxbBfQGvTZESNpq5VYKfzU0E2FFda6X2cFQmW4kaUop+4Rez84u9CVvxxts
CHu3LVhtevpyLeoNYfV9mn5gAOMoJ1lGW+gIK16b6a0ZgLKQtq1aME67ZXst6qfia5mAysAC3aix
hXlqFNjG9EBSzjnPaFqWZZkRMO2/8wNm3Tr13digjjKaci55FuiAlAQSp0DRAemMlAeSEqlEKgLF
x0A7EWh/8VQcfZ6UQgY/a+WHj6dtLMbxJok1+SWQWG2dsFiMlGNNgcHLn7sQRGWMyhjv3KEyRmWC
je9QmSQYxB73MiOpiHJPIspL/6AnztcG0LJ/W78Dj8Gpu7VgXFiUMCw/Jm3gsUvTOPks//0Cz4qt
WgplbmRzdHJlYW0KZW5kb2JqCjQgMCBvYmoKPDwvVHlwZSAvRm9udAovU3VidHlwZSAvVHlwZTAK
L0Jhc2VGb250IC9BQUFBQUErRGVqYVZ1U2Fucy1Cb2xkCi9FbmNvZGluZyAvSWRlbnRpdHktSAov
RGVzY2VuZGFudEZvbnRzIFs1NjcgMCBSXQovVG9Vbmljb2RlIDU2OCAwIFI+PgplbmRvYmoKNTY5
IDAgb2JqCjw8L0xlbmd0aDEgNDgzODgKL0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAxMzcx
Mj4+IHN0cmVhbQp4nO29CXxUVbY3uvZ0phpPDRkrSSWVgTAlJgQIoJQRkEmNCkjQYIAQhhZBERAi
HQZJiEAzJiBGiAqIQTGiYgJxjgMGbG2INg19bSWKQ0Tai1Oo7Ly3TyUQ6O773Xvf+737vvdqrdSp
kxr2WWfttdfwP+skgADACsuAQMEtt6dl3DNktgUAbQGACdPmTJk3L/KO4wB4GwC8NG3hA16YFZMN
wLwAiBfNmzHnvn4LZwOgVgDYN2PK/HkggwwA4nfzjHsWFz1+67pYgMwLAIMGzZw+pTAlb+wtAOgu
AOg/c+b0KZad0QkAaCAAJM6c88CDh57q9ybAvekAN5+4Z+60KbelFfwEYF4NkHLPnCkPzotIkO4D
gF8BwHvvlDnT4/Ov/RaAjAVAJ+bNnf9AxymYBIAixPvz7p8+b7D8dwCQvQBsJgBgUAB3dAABBOB8
mYyDXjATzIDBDo+CAkDdOAwUoEDAoI4/i/H+CSEAeQ6PAbDyXz5pu9WaJ17pTs6XjVfw5Lo3vrqx
7G7bkJ8gTjHe+Vvbx9ldz798EhhrzVNPAwjJusamVrQBGADLZI8CoNjgM/kUirADAJskQhSKMV0G
QPwA/q5j5hYNLwQ/eC8SycVdaLs8B50pANTxWYd49xVZYpRgBL299lqcNKqw1n/rRO/7efF9el/1
q9cue2sht9ay2FvX0ZE7kUazvFrmqSVJSi1N8n3+r978vE/vMbkTvbXtw4d1jjq8YFif3mNun1iL
k8Rvw/Li4/v0Hj7MeE8ctJYl1bKkUQW13mkzvY/YH/ENesQ+fVAfMOYKjFlwBWcLXEChWtgJeIH+
n/teSIXBcC3kwh2QB0vgGXgBXoFPvU5vpDcmwXGRdIiz9kIS9IJr4Xq4DfJgyhWf8iQ4LkJHR8eZ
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
oGfEleF/TfQsFDMXHKJFcB9zwX20Fe7DH0Oa2GcOOISz4U2c3XGKPhncl5vgkHidfml8/pD4HBkN
h2gvmEt8MIA5YD9tgGulNTCBNsBgsU8zRUb3XycFRPb0r+lqXXaRmJ//zvH+7yLpJRT5P3n8EIUo
RCEKUYhCFKIQhShEIQpRiEIUohCFKEQhClGIQhSiEIUoRCEKUYhCFKIQhShEIQpRiEIUov8diIL4
O+n/SHgNHLj0mSTYLx7/jwoWohCFKEQh+v8t/av7FEIUohCF6L9LFKD2ygdeJ57/p+UKUYhCFKIQ
hShEIQpRiEIUohCFKEQhClGIQhSiEIUoRP91YishjWnBh9wAaf8Hv35ZuAplbmRzdHJlYW0KZW5k
b2JqCjU3MCAwIG9iago8PC9UeXBlIC9Gb250RGVzY3JpcHRvcgovRm9udE5hbWUgL0JBQUFBQStE
ZWphVnVTYW5zCi9GbGFncyA0Ci9Bc2NlbnQgOTI4LjIyMjY2Ci9EZXNjZW50IC0yMzUuODM5ODQK
L1N0ZW1WIDQ1Ljg5ODQzOAovQ2FwSGVpZ2h0IDM1OC4zOTg0NAovSXRhbGljQW5nbGUgMAovRm9u
dEJCb3ggWy0xMDIwLjUwNzgxIC00NjIuODkwNjMgMTc5My40NTcgMTIzMi40MjE4OF0KL0ZvbnRG
aWxlMiA1NjkgMCBSPj4KZW5kb2JqCjU3MSAwIG9iago8PC9UeXBlIC9Gb250Ci9Gb250RGVzY3Jp
cHRvciA1NzAgMCBSCi9CYXNlRm9udCAvQkFBQUFBK0RlamFWdVNhbnMKL1N1YnR5cGUgL0NJREZv
bnRUeXBlMgovQ0lEVG9HSURNYXAgL0lkZW50aXR5Ci9DSURTeXN0ZW1JbmZvIDw8L1JlZ2lzdHJ5
IChBZG9iZSkKL09yZGVyaW5nIChJZGVudGl0eSkKL1N1cHBsZW1lbnQgMD4+Ci9XIFswIFs2MDAu
MDk3NjYgMCAwIDMxNy44NzEwOV0gOCBbOTUwLjE5NTMxIDc3OS43ODUxNiAyNzQuOTAyMzQgMzkw
LjEzNjcyIDM5MC4xMzY3MiAwIDgzNy44OTA2MyAzMTcuODcxMDkgMzYwLjgzOTg0IDMxNy44NzEw
OSAzMzYuOTE0MDZdIDE5IDI4IDYzNi4yMzA0NyAyOSAzMCAzMzYuOTE0MDYgMzIgWzgzNy44OTA2
MyAwIDAgMCA2ODQuMDgyMDMgNjg2LjAzNTE2IDY5OC4yNDIxOSA3NzAuMDE5NTMgNjMxLjgzNTk0
IDU3NS4xOTUzMSA3NzQuOTAyMzQgNzUxLjk1MzEzIDI5NC45MjE4OCAyOTQuOTIxODggNjU1Ljc2
MTcyIDU1Ny4xMjg5MSA4NjIuNzkyOTcgNzQ4LjA0Njg4IDc4Ny4xMDkzOCA2MDMuMDI3MzQgMCA2
OTQuODI0MjIgNjM0Ljc2NTYzIDYxMC44Mzk4NCA3MzEuOTMzNTkgNjg0LjA4MjAzIDk4OC43Njk1
MyAwIDYxMC44Mzk4NF0gNjggWzYxMi43OTI5NyA2MzQuNzY1NjMgNTQ5LjgwNDY5IDYzNC43NjU2
MyA2MTUuMjM0MzggMzUyLjA1MDc4IDYzNC43NjU2MyA2MzMuNzg5MDYgMjc3LjgzMjAzIDI3Ny44
MzIwMyA1NzkuMTAxNTYgMjc3LjgzMjAzIDk3NC4xMjEwOSA2MzMuNzg5MDYgNjExLjgxNjQxIDYz
NC43NjU2MyA2MzQuNzY1NjMgNDExLjEzMjgxIDUyMC45OTYwOSAzOTIuMDg5ODQgNjMzLjc4OTA2
IDU5MS43OTY4OCA4MTcuODcxMDkgNTkxLjc5Njg4IDU5MS43OTY4OCA1MjQuOTAyMzRdIDEwNyBb
MTAwMF0gMTE1IFs4MzcuODkwNjNdIDEyMSBbMzE3Ljg3MTA5XSAxNTMgWzgzNy44OTA2M10gMjgx
MiBbMzE3Ljg3MTA5IDAgMCA1MTguMDY2NDEgNTE4LjA2NjQxXSAzMjI5IFs4MzcuODkwNjNdIDUw
NDEgWzY4OC45NjQ4NCA2MjkuODgyODEgNjI5Ljg4MjgxIDk2Ni43OTY4OF1dCi9EVyA1MDA+Pgpl
bmRvYmoKNTcyIDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAzNTE+PiBzdHJl
YW0KeJxdks1ugzAMgO95ihzXQ0USSjskhARhSBz2o7E+AAXDkEZAIT3w9lPsrpV2INaX2MpnnEBX
RWVGx4MPO7c1ON6PprOwzlfbAr/AMBomFe/G1t0I13ZqFhboqqi31cFUmX5mScJ58AnDuDq78aes
my+wY8G77cCOZuBPZ13vWFBfl+UHJjCOC5amvIOeBfq1Wd6aCXiAZfuqA+NGt+3Pun5kfG0LcIUs
yaadO1iXpgXbmAFYIoQQKU/KsixTBqb7dy4VlV369ruxmB6mPBFCiZRR8BQWSKFGimKkY46UEZ2o
LpdEMdEJKSYqkLLymPJECRkSaaKYqCTSnnJUV0Li7TouPCmpsJGb8fHP/9HvM14myFVFaCBekCQF
lVNzB2qOzA9kHka0mVGrCjcPlBkVGI4+U4a5TLkP/qz0rqRFIv5X+ydxn2N7tRaMw3eDs/NTGw3c
n9YyL77Kf7/XK7B5CmVuZHN0cmVhbQplbmRvYmoKNSAwIG9iago8PC9UeXBlIC9Gb250Ci9TdWJ0
eXBlIC9UeXBlMAovQmFzZUZvbnQgL0JBQUFBQStEZWphVnVTYW5zCi9FbmNvZGluZyAvSWRlbnRp
dHktSAovRGVzY2VuZGFudEZvbnRzIFs1NzEgMCBSXQovVG9Vbmljb2RlIDU3MiAwIFI+PgplbmRv
YmoKeHJlZgowIDU3MwowMDAwMDAwMDAwIDY1NTM1IGYgCjAwMDAwMDAwMTUgMDAwMDAgbiAKMDAw
MDE5MDY4NyAwMDAwMCBuIAowMDAwMDAwMjg3IDAwMDAwIG4gCjAwMDAyNjYzMjMgMDAwMDAgbiAK
MDAwMDI4MjAwOSAwMDAwMCBuIAowMDAwMDAwNjkyIDAwMDAwIG4gCjAwMDAwMDAzMjQgMDAwMDAg
biAKMDAwMDAyNjY5NCAwMDAwMCBuIAowMDAwMTkwOTUwIDAwMDAwIG4gCjAwMDAwMzM4NTkgMDAw
MDAgbiAKMDAwMDE5MTE5MSAwMDAwMCBuIAowMDAwMDQwODY2IDAwMDAwIG4gCjAwMDAwNDA5NDMg
MDAwMDAgbiAKMDAwMDA0MTAyMiAwMDAwMCBuIAowMDAwMTkxNDU3IDAwMDAwIG4gCjAwMDAwNTY1
OTIgMDAwMDAgbiAKMDAwMDA5NTQyNSAwMDAwMCBuIAowMDAwMTM1ODYxIDAwMDAwIG4gCjAwMDAx
NzUzMzcgMDAwMDAgbiAKMDAwMDE5MTc2MCAwMDAwMCBuIAowMDAwMTg1MDI1IDAwMDAwIG4gCjAw
MDAxOTIwMDIgMDAwMDAgbiAKMDAwMDI1Mjc4NyAwMDAwMCBuIAowMDAwMjQ5MDQ4IDAwMDAwIG4g
CjAwMDAxOTIxNjIgMDAwMDAgbiAKMDAwMDE5MjA4NSAwMDAwMCBuIAowMDAwMTkyMzA0IDAwMDAw
IG4gCjAwMDAxOTIyMjcgMDAwMDAgbiAKMDAwMDE5MjQ1MyAwMDAwMCBuIAowMDAwMTkyMzc2IDAw
MDAwIG4gCjAwMDAxOTM0NzUgMDAwMDAgbiAKMDAwMDE5Mjc0NSAwMDAwMCBuIAowMDAwMTkyNTE3
IDAwMDAwIG4gCjAwMDAxOTI1ODkgMDAwMDAgbiAKMDAwMDE5MjY2NyAwMDAwMCBuIAowMDAwMTkz
MzY2IDAwMDAwIG4gCjAwMDAxOTI4MjYgMDAwMDAgbiAKMDAwMDE5Mjg5OCAwMDAwMCBuIAowMDAw
MTkyOTc2IDAwMDAwIG4gCjAwMDAxOTMwNTQgMDAwMDAgbiAKMDAwMDE5MzEzMiAwMDAwMCBuIAow
MDAwMTkzMjEwIDAwMDAwIG4gCjAwMDAxOTMyODggMDAwMDAgbiAKMDAwMDE5Mzc0MyAwMDAwMCBu
IAowMDAwMTkzNTg3IDAwMDAwIG4gCjAwMDAxOTM2NjUgMDAwMDAgbiAKMDAwMDE5Mzg5NCAwMDAw
MCBuIAowMDAwMTkzODE2IDAwMDAwIG4gCjAwMDAxOTM5NTggMDAwMDAgbiAKMDAwMDE5NDEzNSAw
MDAwMCBuIAowMDAwMTk0MDU3IDAwMDAwIG4gCjAwMDAyMDcxMDYgMDAwMDAgbiAKMDAwMDE5NDk5
NCAwMDAwMCBuIAowMDAwMTk0MjkyIDAwMDAwIG4gCjAwMDAxOTQyMTQgMDAwMDAgbiAKMDAwMDE5
NDU1MiAwMDAwMCBuIAowMDAwMTk0NDc0IDAwMDAwIG4gCjAwMDAxOTQ4MTIgMDAwMDAgbiAKMDAw
MDE5NDczNCAwMDAwMCBuIAowMDAwMTk1MzI3IDAwMDAwIG4gCjAwMDAxOTUxNTMgMDAwMDAgbiAK
MDAwMDE5NTA3NSAwMDAwMCBuIAowMDAwMTk2MTA2IDAwMDAwIG4gCjAwMDAxOTU0NzAgMDAwMDAg
biAKMDAwMDE5NTM5MiAwMDAwMCBuIAowMDAwMTk1NzA4IDAwMDAwIG4gCjAwMDAxOTU2MzAgMDAw
MDAgbiAKMDAwMDE5NTk0NiAwMDAwMCBuIAowMDAwMTk1ODY4IDAwMDAwIG4gCjAwMDAxOTY5MDEg
MDAwMDAgbiAKMDAwMDE5NjI2NSAwMDAwMCBuIAowMDAwMTk2MTg3IDAwMDAwIG4gCjAwMDAxOTY1
MDMgMDAwMDAgbiAKMDAwMDE5NjQyNSAwMDAwMCBuIAowMDAwMTk2NzQxIDAwMDAwIG4gCjAwMDAx
OTY2NjMgMDAwMDAgbiAKMDAwMDE5NzY5NiAwMDAwMCBuIAowMDAwMTk3MDYwIDAwMDAwIG4gCjAw
MDAxOTY5ODIgMDAwMDAgbiAKMDAwMDE5NzI5OCAwMDAwMCBuIAowMDAwMTk3MjIwIDAwMDAwIG4g
CjAwMDAxOTc1MzYgMDAwMDAgbiAKMDAwMDE5NzQ1OCAwMDAwMCBuIAowMDAwMTk4MDI5IDAwMDAw
IG4gCjAwMDAxOTc4NTUgMDAwMDAgbiAKMDAwMDE5Nzc3NyAwMDAwMCBuIAowMDAwMTk4ODA1IDAw
MDAwIG4gCjAwMDAxOTgxNzEgMDAwMDAgbiAKMDAwMDE5ODA5NCAwMDAwMCBuIAowMDAwMTk4NDA4
IDAwMDAwIG4gCjAwMDAxOTgzMzEgMDAwMDAgbiAKMDAwMDE5ODY0NSAwMDAwMCBuIAowMDAwMTk4
NTY4IDAwMDAwIG4gCjAwMDAxOTk1OTkgMDAwMDAgbiAKMDAwMDE5ODk2MyAwMDAwMCBuIAowMDAw
MTk4ODg2IDAwMDAwIG4gCjAwMDAxOTkyMDAgMDAwMDAgbiAKMDAwMDE5OTEyMyAwMDAwMCBuIAow
MDAwMTk5NDM4IDAwMDAwIG4gCjAwMDAxOTkzNjAgMDAwMDAgbiAKMDAwMDIwMDQwOSAwMDAwMCBu
IAowMDAwMTk5NzYwIDAwMDAwIG4gCjAwMDAxOTk2ODAgMDAwMDAgbiAKMDAwMDIwMDAwMyAwMDAw
MCBuIAowMDAwMTk5OTIzIDAwMDAwIG4gCjAwMDAyMDAyNDYgMDAwMDAgbiAKMDAwMDIwMDE2NiAw
MDAwMCBuIAowMDAwMjAwNzUxIDAwMDAwIG4gCjAwMDAyMDA1NzQgMDAwMDAgbiAKMDAwMDIwMDQ5
NCAwMDAwMCBuIAowMDAwMjAxODEzIDAwMDAwIG4gCjAwMDAyMDA4OTggMDAwMDAgbiAKMDAwMDIw
MDgxOCAwMDAwMCBuIAowMDAwMjAxMTQxIDAwMDAwIG4gCjAwMDAyMDEwNjEgMDAwMDAgbiAKMDAw
MDIwMTYyNCAwMDAwMCBuIAowMDAwMjAxMzA0IDAwMDAwIG4gCjAwMDAyMDEzODQgMDAwMDAgbiAK
MDAwMDIwMTQ2NCAwMDAwMCBuIAowMDAwMjAxNTQ0IDAwMDAwIG4gCjAwMDAyMDI2MjcgMDAwMDAg
biAKMDAwMDIwMTk3OCAwMDAwMCBuIAowMDAwMjAxODk4IDAwMDAwIG4gCjAwMDAyMDIyMjEgMDAw
MDAgbiAKMDAwMDIwMjE0MSAwMDAwMCBuIAowMDAwMjAyNDY0IDAwMDAwIG4gCjAwMDAyMDIzODQg
MDAwMDAgbiAKMDAwMDIwMzQ0MSAwMDAwMCBuIAowMDAwMjAyNzkyIDAwMDAwIG4gCjAwMDAyMDI3
MTIgMDAwMDAgbiAKMDAwMDIwMzAzNSAwMDAwMCBuIAowMDAwMjAyOTU1IDAwMDAwIG4gCjAwMDAy
MDMyNzggMDAwMDAgbiAKMDAwMDIwMzE5OCAwMDAwMCBuIAowMDAwMjA0MjU1IDAwMDAwIG4gCjAw
MDAyMDM2MDYgMDAwMDAgbiAKMDAwMDIwMzUyNiAwMDAwMCBuIAowMDAwMjAzODQ5IDAwMDAwIG4g
CjAwMDAyMDM3NjkgMDAwMDAgbiAKMDAwMDIwNDA5MiAwMDAwMCBuIAowMDAwMjA0MDEyIDAwMDAw
IG4gCjAwMDAyMDUwNjkgMDAwMDAgbiAKMDAwMDIwNDQyMCAwMDAwMCBuIAowMDAwMjA0MzQwIDAw
MDAwIG4gCjAwMDAyMDQ2NjMgMDAwMDAgbiAKMDAwMDIwNDU4MyAwMDAwMCBuIAowMDAwMjA0OTA2
IDAwMDAwIG4gCjAwMDAyMDQ4MjYgMDAwMDAgbiAKMDAwMDIwNTg4MyAwMDAwMCBuIAowMDAwMjA1
MjM0IDAwMDAwIG4gCjAwMDAyMDUxNTQgMDAwMDAgbiAKMDAwMDIwNTQ3NyAwMDAwMCBuIAowMDAw
MjA1Mzk3IDAwMDAwIG4gCjAwMDAyMDU3MjAgMDAwMDAgbiAKMDAwMDIwNTY0MCAwMDAwMCBuIAow
MDAwMjA2MjI1IDAwMDAwIG4gCjAwMDAyMDYwNDggMDAwMDAgbiAKMDAwMDIwNTk2OCAwMDAwMCBu
IAowMDAwMjA3MDIxIDAwMDAwIG4gCjAwMDAyMDYzNzIgMDAwMDAgbiAKMDAwMDIwNjI5MiAwMDAw
MCBuIAowMDAwMjA2NjE1IDAwMDAwIG4gCjAwMDAyMDY1MzUgMDAwMDAgbiAKMDAwMDIwNjg1OCAw
MDAwMCBuIAowMDAwMjA2Nzc4IDAwMDAwIG4gCjAwMDAyMDc4MzAgMDAwMDAgbiAKMDAwMDIwNzM1
MCAwMDAwMCBuIAowMDAwMjA3NDMwIDAwMDAwIG4gCjAwMDAyMDc1MTAgMDAwMDAgbiAKMDAwMDIw
NzU5MCAwMDAwMCBuIAowMDAwMjA3NjcwIDAwMDAwIG4gCjAwMDAyMDc3NTAgMDAwMDAgbiAKMDAw
MDIwODAxOCAwMDAwMCBuIAowMDAwMjA3OTM4IDAwMDAwIG4gCjAwMDAyMDgxNzkgMDAwMDAgbiAK
MDAwMDIwODA5OSAwMDAwMCBuIAowMDAwMjA4ODg1IDAwMDAwIG4gCjAwMDAyMDg0NzkgMDAwMDAg
biAKMDAwMDIwODI0NSAwMDAwMCBuIAowMDAwMjA4MzE5IDAwMDAwIG4gCjAwMDAyMDgzOTkgMDAw
MDAgbiAKMDAwMDIwODc5OSAwMDAwMCBuIAowMDAwMjA4NTY1IDAwMDAwIG4gCjAwMDAyMDg2Mzkg
MDAwMDAgbiAKMDAwMDIwODcxOSAwMDAwMCBuIAowMDAwMjA5MDgwIDAwMDAwIG4gCjAwMDAyMDkw
MDAgMDAwMDAgbiAKMDAwMDIwOTIyNiAwMDAwMCBuIAowMDAwMjA5MTQ2IDAwMDAwIG4gCjAwMDAy
MDkzODkgMDAwMDAgbiAKMDAwMDIwOTMwOCAwMDAwMCBuIAowMDAwMjA5NTM2IDAwMDAwIG4gCjAw
MDAyMDk0NTUgMDAwMDAgbiAKMDAwMDIwOTYxMCAwMDAwMCBuIAowMDAwMjA5NjkwIDAwMDAwIG4g
CjAwMDAyMDk4NTEgMDAwMDAgbiAKMDAwMDIwOTc3MCAwMDAwMCBuIAowMDAwMjA5OTI1IDAwMDAw
IG4gCjAwMDAyMTAwMDUgMDAwMDAgbiAKMDAwMDIxMDE2NiAwMDAwMCBuIAowMDAwMjEwMDg1IDAw
MDAwIG4gCjAwMDAyMTAyNDAgMDAwMDAgbiAKMDAwMDIxMDMyMCAwMDAwMCBuIAowMDAwMjEwNDgx
IDAwMDAwIG4gCjAwMDAyMTA0MDAgMDAwMDAgbiAKMDAwMDIxMDU1NSAwMDAwMCBuIAowMDAwMjEw
NjM1IDAwMDAwIG4gCjAwMDAyMTA3OTYgMDAwMDAgbiAKMDAwMDIxMDcxNSAwMDAwMCBuIAowMDAw
MjEwODcwIDAwMDAwIG4gCjAwMDAyMTA5NTAgMDAwMDAgbiAKMDAwMDIxMjMyMiAwMDAwMCBuIAow
MDAwMjExMjY3IDAwMDAwIG4gCjAwMDAyMTEwMzAgMDAwMDAgbiAKMDAwMDIxMTEwNSAwMDAwMCBu
IAowMDAwMjExMTg2IDAwMDAwIG4gCjAwMDAyMTE1OTAgMDAwMDAgbiAKMDAwMDIxMTM1MyAwMDAw
MCBuIAowMDAwMjExNDI4IDAwMDAwIG4gCjAwMDAyMTE1MDkgMDAwMDAgbiAKMDAwMDIxMTkxMyAw
MDAwMCBuIAowMDAwMjExNjc2IDAwMDAwIG4gCjAwMDAyMTE3NTEgMDAwMDAgbiAKMDAwMDIxMTgz
MiAwMDAwMCBuIAowMDAwMjEyMjM2IDAwMDAwIG4gCjAwMDAyMTE5OTkgMDAwMDAgbiAKMDAwMDIx
MjA3NCAwMDAwMCBuIAowMDAwMjEyMTU1IDAwMDAwIG4gCjAwMDAyMTI1MzQgMDAwMDAgbiAKMDAw
MDIxMjQ1MyAwMDAwMCBuIAowMDAwMjE0MjMxIDAwMDAwIG4gCjAwMDAyMTI4NTMgMDAwMDAgbiAK
MDAwMDIxMjYxNiAwMDAwMCBuIAowMDAwMjEyNjkxIDAwMDAwIG4gCjAwMDAyMTI3NzIgMDAwMDAg
biAKMDAwMDIxMzE3NiAwMDAwMCBuIAowMDAwMjEyOTM5IDAwMDAwIG4gCjAwMDAyMTMwMTQgMDAw
MDAgbiAKMDAwMDIxMzA5NSAwMDAwMCBuIAowMDAwMjEzNDk5IDAwMDAwIG4gCjAwMDAyMTMyNjIg
MDAwMDAgbiAKMDAwMDIxMzMzNyAwMDAwMCBuIAowMDAwMjEzNDE4IDAwMDAwIG4gCjAwMDAyMTM4
MjIgMDAwMDAgbiAKMDAwMDIxMzU4NSAwMDAwMCBuIAowMDAwMjEzNjYwIDAwMDAwIG4gCjAwMDAy
MTM3NDEgMDAwMDAgbiAKMDAwMDIxNDE0NSAwMDAwMCBuIAowMDAwMjEzOTA4IDAwMDAwIG4gCjAw
MDAyMTM5ODMgMDAwMDAgbiAKMDAwMDIxNDA2NCAwMDAwMCBuIAowMDAwMjE0NDUwIDAwMDAwIG4g
CjAwMDAyMTQzNzAgMDAwMDAgbiAKMDAwMDIxNDYxMyAwMDAwMCBuIAowMDAwMjE0NTMyIDAwMDAw
IG4gCjAwMDAyMTUwMDIgMDAwMDAgbiAKMDAwMDIxNDY3OSAwMDAwMCBuIAowMDAwMjE0OTE5IDAw
MDAwIG4gCjAwMDAyMTQ3NTcgMDAwMDAgbiAKMDAwMDIxNDgzOCAwMDAwMCBuIAowMDAwMjE1NDA2
IDAwMDAwIG4gCjAwMDAyMTUwODMgMDAwMDAgbiAKMDAwMDIxNTMyMyAwMDAwMCBuIAowMDAwMjE1
MTYxIDAwMDAwIG4gCjAwMDAyMTUyNDIgMDAwMDAgbiAKMDAwMDIxNTgxMCAwMDAwMCBuIAowMDAw
MjE1NDg3IDAwMDAwIG4gCjAwMDAyMTU3MjcgMDAwMDAgbiAKMDAwMDIxNTU2NSAwMDAwMCBuIAow
MDAwMjE1NjQ2IDAwMDAwIG4gCjAwMDAyMTU5NzIgMDAwMDAgbiAKMDAwMDIxNTg5MSAwMDAwMCBu
IAowMDAwMjE2MTE5IDAwMDAwIG4gCjAwMDAyMTYwMzggMDAwMDAgbiAKMDAwMDIxNjQ0NCAwMDAw
MCBuIAowMDAwMjE2MjAxIDAwMDAwIG4gCjAwMDAyMTYyODIgMDAwMDAgbiAKMDAwMDIxNjM2MyAw
MDAwMCBuIAowMDAwMjI1MTAyIDAwMDAwIG4gCjAwMDAyMTgxMzAgMDAwMDAgbiAKMDAwMDIxNjYw
OSAwMDAwMCBuIAowMDAwMjE2NTI4IDAwMDAwIG4gCjAwMDAyMTY4NzYgMDAwMDAgbiAKMDAwMDIx
Njc5NSAwMDAwMCBuIAowMDAwMjE3MTQzIDAwMDAwIG4gCjAwMDAyMTcwNjIgMDAwMDAgbiAKMDAw
MDIxNzQxMCAwMDAwMCBuIAowMDAwMjE3MzI5IDAwMDAwIG4gCjAwMDAyMTc2NzcgMDAwMDAgbiAK
MDAwMDIxNzU5NiAwMDAwMCBuIAowMDAwMjE3OTQ0IDAwMDAwIG4gCjAwMDAyMTc4NjMgMDAwMDAg
biAKMDAwMDIxOTcwNCAwMDAwMCBuIAowMDAwMjE4MzIxIDAwMDAwIG4gCjAwMDAyMTgyNDAgMDAw
MDAgbiAKMDAwMDIxODU2NSAwMDAwMCBuIAowMDAwMjE4NDg0IDAwMDAwIG4gCjAwMDAyMTg4MDkg
MDAwMDAgbiAKMDAwMDIxODcyOCAwMDAwMCBuIAowMDAwMjE5MDUzIDAwMDAwIG4gCjAwMDAyMTg5
NzIgMDAwMDAgbiAKMDAwMDIxOTI5NyAwMDAwMCBuIAowMDAwMjE5MjE2IDAwMDAwIG4gCjAwMDAy
MTk1NDEgMDAwMDAgbiAKMDAwMDIxOTQ2MCAwMDAwMCBuIAowMDAwMjIxMjc4IDAwMDAwIG4gCjAw
MDAyMTk4OTUgMDAwMDAgbiAKMDAwMDIxOTgxNCAwMDAwMCBuIAowMDAwMjIwMTM5IDAwMDAwIG4g
CjAwMDAyMjAwNTggMDAwMDAgbiAKMDAwMDIyMDM4MyAwMDAwMCBuIAowMDAwMjIwMzAyIDAwMDAw
IG4gCjAwMDAyMjA2MjcgMDAwMDAgbiAKMDAwMDIyMDU0NiAwMDAwMCBuIAowMDAwMjIwODcxIDAw
MDAwIG4gCjAwMDAyMjA3OTAgMDAwMDAgbiAKMDAwMDIyMTExNSAwMDAwMCBuIAowMDAwMjIxMDM0
IDAwMDAwIG4gCjAwMDAyMjI4NTIgMDAwMDAgbiAKMDAwMDIyMTQ2OSAwMDAwMCBuIAowMDAwMjIx
Mzg4IDAwMDAwIG4gCjAwMDAyMjE3MTMgMDAwMDAgbiAKMDAwMDIyMTYzMiAwMDAwMCBuIAowMDAw
MjIxOTU3IDAwMDAwIG4gCjAwMDAyMjE4NzYgMDAwMDAgbiAKMDAwMDIyMjIwMSAwMDAwMCBuIAow
MDAwMjIyMTIwIDAwMDAwIG4gCjAwMDAyMjI0NDUgMDAwMDAgbiAKMDAwMDIyMjM2NCAwMDAwMCBu
IAowMDAwMjIyNjg5IDAwMDAwIG4gCjAwMDAyMjI2MDggMDAwMDAgbiAKMDAwMDIyMzkzOCAwMDAw
MCBuIAowMDAwMjIzMDQzIDAwMDAwIG4gCjAwMDAyMjI5NjIgMDAwMDAgbiAKMDAwMDIyMzI4NyAw
MDAwMCBuIAowMDAwMjIzMjA2IDAwMDAwIG4gCjAwMDAyMjM1MzEgMDAwMDAgbiAKMDAwMDIyMzQ1
MCAwMDAwMCBuIAowMDAwMjIzNzc1IDAwMDAwIG4gCjAwMDAyMjM2OTQgMDAwMDAgbiAKMDAwMDIy
NTAwOCAwMDAwMCBuIAowMDAwMjI0MTEzIDAwMDAwIG4gCjAwMDAyMjQwMzIgMDAwMDAgbiAKMDAw
MDIyNDM1NyAwMDAwMCBuIAowMDAwMjI0Mjc2IDAwMDAwIG4gCjAwMDAyMjQ2MDEgMDAwMDAgbiAK
MDAwMDIyNDUyMCAwMDAwMCBuIAowMDAwMjI0ODQ1IDAwMDAwIG4gCjAwMDAyMjQ3NjQgMDAwMDAg
biAKMDAwMDIyNzUyMSAwMDAwMCBuIAowMDAwMjI1NDY0IDAwMDAwIG4gCjAwMDAyMjUyMjcgMDAw
MDAgbiAKMDAwMDIyNTMwMiAwMDAwMCBuIAowMDAwMjI1MzgzIDAwMDAwIG4gCjAwMDAyMjU3ODcg
MDAwMDAgbiAKMDAwMDIyNTU1MCAwMDAwMCBuIAowMDAwMjI1NjI1IDAwMDAwIG4gCjAwMDAyMjU3
MDYgMDAwMDAgbiAKMDAwMDIyNjExMCAwMDAwMCBuIAowMDAwMjI1ODczIDAwMDAwIG4gCjAwMDAy
MjU5NDggMDAwMDAgbiAKMDAwMDIyNjAyOSAwMDAwMCBuIAowMDAwMjI2NTk1IDAwMDAwIG4gCjAw
MDAyMjYxOTYgMDAwMDAgbiAKMDAwMDIyNjI3MSAwMDAwMCBuIAowMDAwMjI2MzUyIDAwMDAwIG4g
CjAwMDAyMjY0MzMgMDAwMDAgbiAKMDAwMDIyNjUxNCAwMDAwMCBuIAowMDAwMjI2OTM0IDAwMDAw
IG4gCjAwMDAyMjY2OTcgMDAwMDAgbiAKMDAwMDIyNjc3MiAwMDAwMCBuIAowMDAwMjI2ODUzIDAw
MDAwIG4gCjAwMDAyMjc0MTkgMDAwMDAgbiAKMDAwMDIyNzAyMCAwMDAwMCBuIAowMDAwMjI3MDk1
IDAwMDAwIG4gCjAwMDAyMjcxNzYgMDAwMDAgbiAKMDAwMDIyNzI1NyAwMDAwMCBuIAowMDAwMjI3
MzM4IDAwMDAwIG4gCjAwMDAyMjc3NDkgMDAwMDAgbiAKMDAwMDIyNzY2OCAwMDAwMCBuIAowMDAw
MjI3OTEyIDAwMDAwIG4gCjAwMDAyMjc4MzEgMDAwMDAgbiAKMDAwMDI0ODA3MSAwMDAwMCBuIAow
MDAwMjMwOTE3IDAwMDAwIG4gCjAwMDAyMjgwNTkgMDAwMDAgbiAKMDAwMDIyNzk3OCAwMDAwMCBu
IAowMDAwMjI4MzI2IDAwMDAwIG4gCjAwMDAyMjgyNDUgMDAwMDAgbiAKMDAwMDIyODU5MyAwMDAw
MCBuIAowMDAwMjI4NTEyIDAwMDAwIG4gCjAwMDAyMjg4NjAgMDAwMDAgbiAKMDAwMDIyODc3OSAw
MDAwMCBuIAowMDAwMjI5MTI3IDAwMDAwIG4gCjAwMDAyMjkwNDYgMDAwMDAgbiAKMDAwMDIyOTM5
NCAwMDAwMCBuIAowMDAwMjI5MzEzIDAwMDAwIG4gCjAwMDAyMjk2NjEgMDAwMDAgbiAKMDAwMDIy
OTU4MCAwMDAwMCBuIAowMDAwMjI5OTI4IDAwMDAwIG4gCjAwMDAyMjk4NDcgMDAwMDAgbiAKMDAw
MDIzMDE5NSAwMDAwMCBuIAowMDAwMjMwMTE0IDAwMDAwIG4gCjAwMDAyMzA0NjIgMDAwMDAgbiAK
MDAwMDIzMDM4MSAwMDAwMCBuIAowMDAwMjMwNzMwIDAwMDAwIG4gCjAwMDAyMzA2NDkgMDAwMDAg
biAKMDAwMDIzMzc1MSAwMDAwMCBuIAowMDAwMjMxMTQ4IDAwMDAwIG4gCjAwMDAyMzEwNjcgMDAw
MDAgbiAKMDAwMDIzMTM5MiAwMDAwMCBuIAowMDAwMjMxMzExIDAwMDAwIG4gCjAwMDAyMzE2MzYg
MDAwMDAgbiAKMDAwMDIzMTU1NSAwMDAwMCBuIAowMDAwMjMxODgwIDAwMDAwIG4gCjAwMDAyMzE3
OTkgMDAwMDAgbiAKMDAwMDIzMjEyNCAwMDAwMCBuIAowMDAwMjMyMDQzIDAwMDAwIG4gCjAwMDAy
MzIzNjggMDAwMDAgbiAKMDAwMDIzMjI4NyAwMDAwMCBuIAowMDAwMjMyNjEyIDAwMDAwIG4gCjAw
MDAyMzI1MzEgMDAwMDAgbiAKMDAwMDIzMjg1NiAwMDAwMCBuIAowMDAwMjMyNzc1IDAwMDAwIG4g
CjAwMDAyMzMxMDAgMDAwMDAgbiAKMDAwMDIzMzAxOSAwMDAwMCBuIAowMDAwMjMzMzQ0IDAwMDAw
IG4gCjAwMDAyMzMyNjMgMDAwMDAgbiAKMDAwMDIzMzU4OCAwMDAwMCBuIAowMDAwMjMzNTA3IDAw
MDAwIG4gCjAwMDAyMzY1ODUgMDAwMDAgbiAKMDAwMDIzMzk4MiAwMDAwMCBuIAowMDAwMjMzOTAx
IDAwMDAwIG4gCjAwMDAyMzQyMjYgMDAwMDAgbiAKMDAwMDIzNDE0NSAwMDAwMCBuIAowMDAwMjM0
NDcwIDAwMDAwIG4gCjAwMDAyMzQzODkgMDAwMDAgbiAKMDAwMDIzNDcxNCAwMDAwMCBuIAowMDAw
MjM0NjMzIDAwMDAwIG4gCjAwMDAyMzQ5NTggMDAwMDAgbiAKMDAwMDIzNDg3NyAwMDAwMCBuIAow
MDAwMjM1MjAyIDAwMDAwIG4gCjAwMDAyMzUxMjEgMDAwMDAgbiAKMDAwMDIzNTQ0NiAwMDAwMCBu
IAowMDAwMjM1MzY1IDAwMDAwIG4gCjAwMDAyMzU2OTAgMDAwMDAgbiAKMDAwMDIzNTYwOSAwMDAw
MCBuIAowMDAwMjM1OTM0IDAwMDAwIG4gCjAwMDAyMzU4NTMgMDAwMDAgbiAKMDAwMDIzNjE3OCAw
MDAwMCBuIAowMDAwMjM2MDk3IDAwMDAwIG4gCjAwMDAyMzY0MjIgMDAwMDAgbiAKMDAwMDIzNjM0
MSAwMDAwMCBuIAowMDAwMjM5NDE5IDAwMDAwIG4gCjAwMDAyMzY4MTYgMDAwMDAgbiAKMDAwMDIz
NjczNSAwMDAwMCBuIAowMDAwMjM3MDYwIDAwMDAwIG4gCjAwMDAyMzY5NzkgMDAwMDAgbiAKMDAw
MDIzNzMwNCAwMDAwMCBuIAowMDAwMjM3MjIzIDAwMDAwIG4gCjAwMDAyMzc1NDggMDAwMDAgbiAK
MDAwMDIzNzQ2NyAwMDAwMCBuIAowMDAwMjM3NzkyIDAwMDAwIG4gCjAwMDAyMzc3MTEgMDAwMDAg
biAKMDAwMDIzODAzNiAwMDAwMCBuIAowMDAwMjM3OTU1IDAwMDAwIG4gCjAwMDAyMzgyODAgMDAw
MDAgbiAKMDAwMDIzODE5OSAwMDAwMCBuIAowMDAwMjM4NTI0IDAwMDAwIG4gCjAwMDAyMzg0NDMg
MDAwMDAgbiAKMDAwMDIzODc2OCAwMDAwMCBuIAowMDAwMjM4Njg3IDAwMDAwIG4gCjAwMDAyMzkw
MTIgMDAwMDAgbiAKMDAwMDIzODkzMSAwMDAwMCBuIAowMDAwMjM5MjU2IDAwMDAwIG4gCjAwMDAy
MzkxNzUgMDAwMDAgbiAKMDAwMDI0MjI1MyAwMDAwMCBuIAowMDAwMjM5NjUwIDAwMDAwIG4gCjAw
MDAyMzk1NjkgMDAwMDAgbiAKMDAwMDIzOTg5NCAwMDAwMCBuIAowMDAwMjM5ODEzIDAwMDAwIG4g
CjAwMDAyNDAxMzggMDAwMDAgbiAKMDAwMDI0MDA1NyAwMDAwMCBuIAowMDAwMjQwMzgyIDAwMDAw
IG4gCjAwMDAyNDAzMDEgMDAwMDAgbiAKMDAwMDI0MDYyNiAwMDAwMCBuIAowMDAwMjQwNTQ1IDAw
MDAwIG4gCjAwMDAyNDA4NzAgMDAwMDAgbiAKMDAwMDI0MDc4OSAwMDAwMCBuIAowMDAwMjQxMTE0
IDAwMDAwIG4gCjAwMDAyNDEwMzMgMDAwMDAgbiAKMDAwMDI0MTM1OCAwMDAwMCBuIAowMDAwMjQx
Mjc3IDAwMDAwIG4gCjAwMDAyNDE2MDIgMDAwMDAgbiAKMDAwMDI0MTUyMSAwMDAwMCBuIAowMDAw
MjQxODQ2IDAwMDAwIG4gCjAwMDAyNDE3NjUgMDAwMDAgbiAKMDAwMDI0MjA5MCAwMDAwMCBuIAow
MDAwMjQyMDA5IDAwMDAwIG4gCjAwMDAyNDUwODcgMDAwMDAgbiAKMDAwMDI0MjQ4NCAwMDAwMCBu
IAowMDAwMjQyNDAzIDAwMDAwIG4gCjAwMDAyNDI3MjggMDAwMDAgbiAKMDAwMDI0MjY0NyAwMDAw
MCBuIAowMDAwMjQyOTcyIDAwMDAwIG4gCjAwMDAyNDI4OTEgMDAwMDAgbiAKMDAwMDI0MzIxNiAw
MDAwMCBuIAowMDAwMjQzMTM1IDAwMDAwIG4gCjAwMDAyNDM0NjAgMDAwMDAgbiAKMDAwMDI0MzM3
OSAwMDAwMCBuIAowMDAwMjQzNzA0IDAwMDAwIG4gCjAwMDAyNDM2MjMgMDAwMDAgbiAKMDAwMDI0
Mzk0OCAwMDAwMCBuIAowMDAwMjQzODY3IDAwMDAwIG4gCjAwMDAyNDQxOTIgMDAwMDAgbiAKMDAw
MDI0NDExMSAwMDAwMCBuIAowMDAwMjQ0NDM2IDAwMDAwIG4gCjAwMDAyNDQzNTUgMDAwMDAgbiAK
MDAwMDI0NDY4MCAwMDAwMCBuIAowMDAwMjQ0NTk5IDAwMDAwIG4gCjAwMDAyNDQ5MjQgMDAwMDAg
biAKMDAwMDI0NDg0MyAwMDAwMCBuIAowMDAwMjQ3OTIxIDAwMDAwIG4gCjAwMDAyNDUzMTggMDAw
MDAgbiAKMDAwMDI0NTIzNyAwMDAwMCBuIAowMDAwMjQ1NTYyIDAwMDAwIG4gCjAwMDAyNDU0ODEg
MDAwMDAgbiAKMDAwMDI0NTgwNiAwMDAwMCBuIAowMDAwMjQ1NzI1IDAwMDAwIG4gCjAwMDAyNDYw
NTAgMDAwMDAgbiAKMDAwMDI0NTk2OSAwMDAwMCBuIAowMDAwMjQ2Mjk0IDAwMDAwIG4gCjAwMDAy
NDYyMTMgMDAwMDAgbiAKMDAwMDI0NjUzOCAwMDAwMCBuIAowMDAwMjQ2NDU3IDAwMDAwIG4gCjAw
MDAyNDY3ODIgMDAwMDAgbiAKMDAwMDI0NjcwMSAwMDAwMCBuIAowMDAwMjQ3MDI2IDAwMDAwIG4g
CjAwMDAyNDY5NDUgMDAwMDAgbiAKMDAwMDI0NzI3MCAwMDAwMCBuIAowMDAwMjQ3MTg5IDAwMDAw
IG4gCjAwMDAyNDc1MTQgMDAwMDAgbiAKMDAwMDI0NzQzMyAwMDAwMCBuIAowMDAwMjQ3NzU4IDAw
MDAwIG4gCjAwMDAyNDc2NzcgMDAwMDAgbiAKMDAwMDI0ODI4NiAwMDAwMCBuIAowMDAwMjQ4MjA1
IDAwMDAwIG4gCjAwMDAyNDg0NTAgMDAwMDAgbiAKMDAwMDI0ODM2OSAwMDAwMCBuIAowMDAwMjQ4
Njc4IDAwMDAwIG4gCjAwMDAyNDg1MTYgMDAwMDAgbiAKMDAwMDI0ODU5NyAwMDAwMCBuIAowMDAw
MjQ4ODM1IDAwMDAwIG4gCjAwMDAyNDg3NTQgMDAwMDAgbiAKMDAwMDI0ODk4MiAwMDAwMCBuIAow
MDAwMjQ4OTAxIDAwMDAwIG4gCjAwMDAyNDk1MzIgMDAwMDAgbiAKMDAwMDI0OTgyNCAwMDAwMCBu
IAowMDAwMjUwMjEzIDAwMDAwIG4gCjAwMDAyNTA2NjQgMDAwMDAgbiAKMDAwMDI1MTMxNSAwMDAw
MCBuIAowMDAwMjUyMTI2IDAwMDAwIG4gCjAwMDAyNTIyMjMgMDAwMDAgbiAKMDAwMDI1Mjc1MCAw
MDAwMCBuIAowMDAwMjUyODk2IDAwMDAwIG4gCjAwMDAyNTMwOTMgMDAwMDAgbiAKMDAwMDI2NDc0
OSAwMDAwMCBuIAowMDAwMjY1MDAxIDAwMDAwIG4gCjAwMDAyNjU5MDggMDAwMDAgbiAKMDAwMDI2
NjQ3MiAwMDAwMCBuIAowMDAwMjgwMjczIDAwMDAwIG4gCjAwMDAyODA1MTkgMDAwMDAgbiAKMDAw
MDI4MTU4NiAwMDAwMCBuIAp0cmFpbGVyCjw8L1NpemUgNTczCi9Sb290IDU2NCAwIFIKL0luZm8g
MSAwIFI+PgpzdGFydHhyZWYKMjgyMTUzCiUlRU9GCg==
endef

export RICOCHET3K_CPP

define RICOCHET3K_CONFIGURE_CMDS
	mkdir -p $(@D)/ricochet3k
	printf '%s\n' "$$RICOCHET3K_CPP" > $(@D)/ricochet3k/Ricochet3k.cpp
endef

define RICOCHET3K_BUILD_CMDS
	$(TARGET_CXX) $(TARGET_CXXFLAGS) -O3 -fno-math-errno -fno-trapping-math -std=c++14 -fPIC -shared -fvisibility=hidden \
		-I$(@D)/distrho/src/lv2 $(@D)/ricochet3k/Ricochet3k.cpp \
		-o $(@D)/ricochet3k/ricochet3k.so $(TARGET_LDFLAGS) -lm
endef

define RICOCHET3K_INSTALL_TARGET_CMDS
	mkdir -p $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui
	cp $(@D)/ricochet3k/ricochet3k.so $($(PKG)_PKGDIR)/ricochet3k.lv2/
	$(file >$(@D)/.m.ttl,$(RICOCHET3K_MANIFEST_TTL))
	cp $(@D)/.m.ttl $($(PKG)_PKGDIR)/ricochet3k.lv2/manifest.ttl
	$(file >$(@D)/.pr.ttl,$(RICOCHET3K_PRESETS_TTL))
	cp $(@D)/.pr.ttl $($(PKG)_PKGDIR)/ricochet3k.lv2/presets.ttl
	$(file >$(@D)/.p.ttl,$(RICOCHET3K_PLUGIN_TTL))
	cp $(@D)/.p.ttl $($(PKG)_PKGDIR)/ricochet3k.lv2/ricochet3k.ttl
	$(file >$(@D)/.g.ttl,$(RICOCHET3K_MODGUI_TTL))
	cp $(@D)/.g.ttl $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui.ttl
	$(file >$(@D)/.g.html,$(RICOCHET3K_MODGUI_HTML))
	cp $(@D)/.g.html $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/icon-ricochet3k.html
	$(file >$(@D)/.g.css,$(RICOCHET3K_MODGUI_CSS))
	cp $(@D)/.g.css $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/stylesheet-ricochet3k.css
	$(file >$(@D)/.g.js,$(RICOCHET3K_MODGUI_JS))
	cp $(@D)/.g.js $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/script-ricochet3k.js
	$(file >$(@D)/.s.b64,$(RICOCHET3K_SCREENSHOT_B64))
	base64 -d $(@D)/.s.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/screenshot-ricochet3k.png
	$(file >$(@D)/.t.b64,$(RICOCHET3K_THUMBNAIL_B64))
	base64 -d $(@D)/.t.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/thumbnail-ricochet3k.png
	$(file >$(@D)/.k.svg,$(RICOCHET3K_KNOB_SVG))
	cp $(@D)/.k.svg $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/ricochet3k-knob.svg
	$(file >$(@D)/.f.b64,$(RICOCHET3K_FS_B64))
	base64 -d $(@D)/.f.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/ricochet3k-fs.png
	$(file >$(@D)/.man.b64,$(RICOCHET3K_MANUAL_B64))
	base64 -d $(@D)/.man.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/manual.pdf
endef

$(eval $(generic-package))
