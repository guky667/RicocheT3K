# Copyright (c) 2026 guky667, Gemini & Claude
# Pitch-shifter engine ported from the TONE3000 plugin (https://github.com/tone-3000/tone3000-plugin):
# Copyright (c) 2026 TONE3000. Used under the MIT License.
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
constexpr int kWinMinMs = 12, kWinMaxMs = 48, kDefWin = 24;  // Buffer port, whole ms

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
  Smoother vs;  // 0 = this voice outputs the aligned dry, 1 = it outputs its shifted signal
  // splice plan, refreshed once per sub-block
  double r = 1, drift = 0, ld = 0, longTrig = 0;
  int ldI = 0, fd = 0, guard = 0, lLo = 0, lHi = 0, longCap = 1;
};
struct PitchShift {
  struct Params {
    float st = 0, st2 = 0, rise = 150, fall = 150, tone = 0, mix = 0, curve = 0;
    bool step = true, glideMode = false, remote = false; Glide glide = Glide::None; int win = kDefWin;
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
  double hpA = 0, hpZ1 = 0, hpZ2 = 0, smA = 0, eHf = 0, minAcc = 1e9, maxAcc = 0;
  double cachedMin = 1e9, cachedMax = 0;
  int cellPos = 0, cellIdx = 0; bool cachedDirty = true;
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
    p.mix = np.mix; p.remote = np.remote;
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
    v = &vo[0];
    hpZ1 = hpZ2 = eHf = 0; minH.fill(1e9f); maxH.fill(0); minAcc = 1e9; maxAcc = 0;
    cellPos = 0; cellIdx = 0; cachedMin = 1e9; cachedMax = 0; cachedDirty = true;
  }

  void wakeReset(bool up) {
    v->rA = v->rB = double(written - (up ? dMax : dMin)); v->fading = false; v->fadeLeft = 0; v->sc = Search{};
    v->lastOnset = written;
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

    for (int i = 0; i < n; ++i) {
      int64_t now = written++; float dry = buf[i];
      writeSample(now, dry);
      bool onset = detectOnset(dry);
      bool took = false;
      float w0 = 0.0f, w1 = 0.0f;
      if (act0) { v = &vo[0]; w0 = tickVoice(now, onset, took); }
      if (act1) { v = &vo[1]; w1 = tickVoice(now, onset, took); }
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
constexpr int kNumCc = 12, kResyncCc = 26;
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
};
constexpr double kCcMinGapSec = 0.010;  // at most one message per control every 10 ms while turning

struct Inst {
  PitchShift sh; PitchShift::Params p;
  const float* in = nullptr; float* out = nullptr; float* outR = nullptr;  // outR: right (Pitch 2), optional
  const float *pitch = nullptr, *mix = nullptr, *pitch2 = nullptr, *rise = nullptr, *curve = nullptr, *fall = nullptr;
  const float *step = nullptr, *glideMode = nullptr, *tone = nullptr, *buf = nullptr, *up = nullptr, *down = nullptr;
  const float* ctl[14] = {};  // control ports 2..13 by index, for MIDI out
  const float* remote = nullptr;
  const r3k_lv2::AtomSequence* midiIn = nullptr;
  r3k_lv2::AtomSequence* midiOut = nullptr;
  uint32_t uMidi = 0, uSeq = 0;
  int lastSent[kNumCc]; int64_t lastSentAt[kNumCc] = {};
  int64_t clock = 0, minGap = 480; bool dump = true, remoteIdle = false;
};

int ccValue(const CcMap& m, float v) {
  const int full = m.fine ? 16383 : 127;
  float x = clampV((v - m.lo) / (m.hi - m.lo), 0.0f, 1.0f);
  if (m.port == 8 || m.port == 9 || m.port == 12 || m.port == 13) x = v >= 0.5f ? 1.0f : 0.0f;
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
    default: break;
  }
  if (port >= 2 && port <= 13) s->ctl[port] = static_cast<const float*>(d);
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
  lv2:port [ lv2:symbol "pitch" ; pset:value -8.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 24.0 ] .

<urn:guky667:ricochet3k#preset_monu>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-4 Monu" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -4.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 24.0 ] .

<urn:guky667:ricochet3k#preset_peri>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-1 Peri" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -1.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 24.0 ] .

<urn:guky667:ricochet3k#preset_tess>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "+1 Tess" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 1.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 24.0 ] .

<urn:guky667:ricochet3k#preset_bitter>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "~12 Bitter" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -6.0 ] , [ lv2:symbol "mix" ; pset:value 50.0 ] , [ lv2:symbol "pitch2" ; pset:value 6.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 24.0 ] .

<urn:guky667:ricochet3k#preset_strand>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "/24 Strand" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 0.0 ] , [ lv2:symbol "mix" ; pset:value 50.0 ] , [ lv2:symbol "pitch2" ; pset:value 24.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value -25.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 0.0 ] , [ lv2:symbol "glide" ; pset:value 1.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 24.0 ] .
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
  lv2:minorVersion 4 ; lv2:microVersion 4 ;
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
    lv2:portProperty lv2:integer ; lv2:default 24 ; lv2:minimum 12 ; lv2:maximum 48 ;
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
                [ lv2:index 11 ; lv2:symbol "glide_down" ; lv2:name "Glide Down" ] ;
  ] .
endef

define RICOCHET3K_MODGUI_HTML
<div class="mod-pedal r3k{{{cns}}}">
  <svg class="r3k-svg" viewBox="0 0 320 580" width="320" height="580" aria-hidden="true">
    <rect x="8" y="8" width="304" height="564" rx="6" fill="none" stroke="#cfb47e" stroke-opacity=".3"/>
  </svg>
  <div mod-role="drag-handle" class="mod-drag-handle"></div>
  <div class="r3k-ui">
    <div class="r3k-hd"><b>RicocheT3K</b><div class="r3k-rm" mod-role="input-control-port" mod-port-symbol="remote" mod-widget="switch" title="Remote: no shifting here, controls go out as MIDI">REMOTE</div><span>guky667</span></div>
    <div class="r3k-row r3k-r1"><div class="r3k-c r3k-p1"><span>PITCH 1</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch"></div><i r-pv="pitch"></i></div><div class="r3k-c r3k-mx"><span>MIX</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="mix"></div><i mod-role="input-control-value" mod-port-symbol="mix"></i></div><div class="r3k-c r3k-p2"><span>PITCH 2</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch2"></div><i r-pv="pitch2"></i></div></div>
    <div class="r3k-row r3k-r2"><div class="r3k-c"><span>RISE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="rise"></div><i mod-role="input-control-value" mod-port-symbol="rise"></i></div><div class="r3k-c"><span>CURVE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="curve"></div><i mod-role="input-control-value" mod-port-symbol="curve"></i></div><div class="r3k-c"><span>FALL</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="fall"></div><i mod-role="input-control-value" mod-port-symbol="fall"></i></div></div>
    <div class="r3k-row r3k-r3"><div class="r3k-c r3k-sw"><span class="t-on st">STEP</span><div class="r3k-rk" mod-role="input-control-port" mod-port-symbol="step" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-off st">FLOAT</span></div><div class="r3k-c r3k-sw"><span class="t-off gl">ACTIVE</span><div class="r3k-rk r3k-inv" mod-role="input-control-port" mod-port-symbol="glide" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-on gl">GLIDE</span></div><div class="r3k-c"><span>TONE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="tone"></div><i mod-role="input-control-value" mod-port-symbol="tone"></i></div><div class="r3k-c"><span>BUFFER</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="buffer"></div><i mod-role="input-control-value" mod-port-symbol="buffer"></i></div></div>
    <div class="r3k-scr" r-scope="1">
      <div class="r3k-sh"><span>GLIDE CURVE</span><i r-scope-txt="1"></i></div>
      <svg viewBox="0 0 276 66" width="276" height="66">
        <line x1="4" y1="6" x2="272" y2="6" stroke="#ffffff" stroke-opacity=".08"/>
        <line x1="4" y1="60" x2="272" y2="60" stroke="#ffffff" stroke-opacity=".14"/>
        <line r-rel="1" x1="0" y1="4" x2="0" y2="62" stroke="#c8ced8" stroke-opacity=".35" stroke-dasharray="2 3"/>
        <polyline r-lin="1" points="" fill="none" stroke="#7b8390" stroke-width="1" stroke-dasharray="3 3"/>
        <polyline r-rise="1" points="" fill="none" stroke="#f3cf82" stroke-width="2" stroke-linejoin="round"/>
        <polyline r-fall="1" points="" fill="none" stroke="#8ad4f5" stroke-width="2" stroke-linejoin="round"/>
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
.mod-pedal.r3k{{{cns}}}{position:relative;width:320px;height:580px;border-radius:10px;background:radial-gradient(circle at 50% 40%,#26282e,#141519);box-shadow:0 8px 22px rgba(0,0,0,.65);user-select:none;-webkit-user-select:none}
.mod-pedal.r3k{{{cns}}} *{box-sizing:border-box}
.mod-pedal.r3k{{{cns}}} .r3k-svg{position:absolute;top:0;left:0;pointer-events:none;z-index:0}
.mod-pedal.r3k{{{cns}}} .mod-drag-handle{position:absolute;top:0;left:0;right:0;bottom:0;z-index:1}
.mod-pedal.r3k{{{cns}}} .mod-pedal-input,.mod-pedal.r3k{{{cns}}} .mod-pedal-output{top:245px}
.mod-pedal.r3k{{{cns}}} .r3k-ui{position:relative;width:320px;height:580px;padding:12px 12px 14px;z-index:2;pointer-events:none;display:flex;flex-direction:column}
.mod-pedal.r3k{{{cns}}} .r3k-hd{display:flex;justify-content:space-between;align-items:baseline;padding:0 4px;margin-bottom:10px}
.mod-pedal.r3k{{{cns}}} .r3k-hd b{font-size:15px;letter-spacing:2px;color:#dcc08c}
.mod-pedal.r3k{{{cns}}} .r3k-hd span{font-size:9px;letter-spacing:1.4px;color:rgba(200,206,216,.65);text-transform:uppercase}
.mod-pedal.r3k{{{cns}}} .r3k-hd .r3k-rm{align-self:center;font-size:8px;font-weight:700;letter-spacing:1.2px;line-height:10px;padding:2px 7px;border-radius:9px;border:1px solid rgba(160,170,184,.3);color:rgba(160,170,184,.4);cursor:pointer;pointer-events:auto;transition:color .1s,border-color .1s,box-shadow .1s}
.mod-pedal.r3k{{{cns}}} .r3k-hd .r3k-rm.on{color:#66e0ff;border-color:#66e0ff;text-shadow:0 0 6px rgba(102,224,255,.6);box-shadow:0 0 8px rgba(102,224,255,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-row{display:flex;justify-content:space-around;align-items:flex-start}
.mod-pedal.r3k{{{cns}}} .r3k-r1{margin:2px 10px 0;padding:0 0 10px;justify-content:space-evenly;border-bottom:1px solid rgba(207,180,126,.18)}
.mod-pedal.r3k{{{cns}}} .r3k-r2{margin:12px 10px 0;padding:0 0 10px;justify-content:space-evenly;border-bottom:1px solid rgba(207,180,126,.18)}
.mod-pedal.r3k{{{cns}}} .r3k-r3{margin:10px 2px 0;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-r4{margin:12px 50px 0;justify-content:space-between}
.mod-pedal.r3k{{{cns}}} .r3k-r1>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-r4>.r3k-f{transition:opacity .15s;will-change:opacity;backface-visibility:hidden}
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r4>.r3k-f{opacity:.35}
.mod-pedal.r3k{{{cns}}} .r3k-c{width:72px;display:flex;flex-direction:column;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-c span{font-size:9px;font-weight:700;letter-spacing:1px;color:#ff6666;margin-bottom:2px;white-space:nowrap;transition:color .15s}
.mod-pedal.r3k{{{cns}}} .r3k-c i{font-style:normal;font-size:9px;line-height:13px;color:rgba(212,216,224,.75);min-height:13px;white-space:nowrap}
.mod-pedal.r3k{{{cns}}} .r3k-k{width:60px;height:60px;background:url(/resources/ricochet3k-knob.png{{{ns}}}) no-repeat;background-size:auto 60px;cursor:pointer;pointer-events:auto}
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
.mod-pedal.r3k{{{cns}}} .r3k-scr{position:relative;margin:14px 4px 0;width:288px;height:88px;flex:none;padding:5px 6px 0;border-radius:6px;background:#0b0c0f;border:1px solid rgba(207,180,126,.28);box-shadow:inset 0 1px 6px rgba(0,0,0,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-sh{display:flex;justify-content:space-between;font-size:9px;font-weight:700;letter-spacing:1px;line-height:11px;color:#d8be8a;white-space:nowrap}
.mod-pedal.r3k{{{cns}}} .r3k-sh i{font-style:normal;color:rgba(212,216,224,.8)}
.mod-pedal.r3k{{{cns}}} .r3k-scr svg{display:block;margin-top:3px}
.mod-pedal.r3k{{{cns}}} .r3k-scr.dim svg{opacity:.35}
.mod-pedal.r3k{{{cns}}} .r3k-f span{margin-top:3px;color:#ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-led{width:10px;height:10px;border-radius:50%;margin-bottom:4px;background:#26282e;border:1px solid rgba(200,204,212,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-led.on{background:#ffff66;border-color:#ffffb0;box-shadow:0 0 8px #ffff66}
.mod-pedal.r3k{{{cns}}} .r3k-fs{width:56px;height:56px;background:url(/resources/ricochet3k-fs.png{{{ns}}}) 0 0 no-repeat;background-size:56px 112px;cursor:pointer;pointer-events:auto}
.mod-pedal.r3k{{{cns}}} .r3k-fs:active,.mod-pedal.r3k{{{cns}}} .r3k-fs.on{background-position:0 -56px}
endef

define RICOCHET3K_MODGUI_JS
function (event, funcs) {
  var root = event && event.icon ? (event.icon[0] || event.icon) : null;
  if (!root) return;
  var state = root.__r3k || (root.__r3k = {
    st: { step: 1, glide: 0, glide_up: 0, glide_down: 0, remote: 0 },
    lt: 0,
    held: null,
    bound: false,
    setPort: null
  });
  if (funcs && typeof funcs.set_port_value === 'function') {
    state.setPort = funcs.set_port_value;
  }
  var st = state.st;
  var cv = state.cv || (state.cv = { pitch: 0, pitch2: 0, mix: 0, step: 1, rise: 150, fall: 150, curve: 0, glide: 0 });

  function setClass(el, cls, on) {
    if (!el) return;
    if (on) el.classList.add(cls);
    else el.classList.remove(cls);
  }

  function sync() {
    var togStep = root.querySelector('[mod-port-symbol="step"]');
    var togGlide = root.querySelector('[mod-port-symbol="glide"]');
    setClass(togStep, 'on', !!st.step);
    setClass(togStep, 'off', !st.step);
    setClass(togGlide, 'on', !!st.glide);
    setClass(togGlide, 'off', !st.glide);
    var togRemote = root.querySelector('[mod-port-symbol="remote"]');
    setClass(togRemote, 'on', !!st.remote);
    setClass(togRemote, 'off', !st.remote);
    var ui = root.querySelector('.r3k-ui');
    setClass(ui, 'r3k-gl-off', !st.glide);
    setClass(ui, 'r3k-gl-on', !!st.glide);
    [togStep, togGlide].forEach(function (t) {
      if (!t || !t.parentNode) return;
      setClass(t.parentNode, 'is-on', t.classList.contains('on'));
      setClass(t.parentNode, 'is-off', !t.classList.contains('on'));
    });
    ['glide_up', 'glide_down'].forEach(function (s) {
      var a = !!st[s];
      setClass(root.querySelector('[r-mom="' + s + '"]'), 'on', a);
      setClass(root.querySelector('[r-led="' + s + '"]'), 'on', a && !!st.glide);
    });
  }

  function applyPort(sym, val) {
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
    var el = root.querySelector(sel);
    if (el) el.setAttribute(name, v);
  }
  function fmtSt(x) {
    var s = cv.step >= 0.5 ? String(Math.abs(x)) : Math.abs(x).toFixed(1);
    return (x < 0 ? '\u2212' : x > 0 ? '+' : '') + s;
  }
  function drawScope() {
    state.raf = 0;
    var box = root.querySelector('[r-scope]');
    if (!box) return;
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
    else if (span <= 0) txt = 'SET PITCH 1 OR 2 TO GLIDE';
    else if (cv.mix <= 0) txt = 'MIX 0%: GLIDE MUTED';
    else txt = (pc > 0 ? '+' : pc < 0 ? '\u2212' : '') + Math.abs(pc) + '% \u00b7 ' + fmtSt(base) + ' \u2192 \u00b1' + (step ? mag : mag.toFixed(1)) + ' st';
    ['pitch', 'pitch2'].forEach(function (k) {
      var pv = root.querySelector('[r-pv="' + k + '"]');
      if (!pv) return;
      var pr = Math.round(cv[k] * 10) / 10;
      if (step) pr = (pr < 0 ? -1 : 1) * Math.round(Math.abs(pr));
      if (pr === 0) pr = 0;
      pv.textContent = fmtSt(pr) + ' st';
    });
    var t = root.querySelector('[r-scope-txt]');
    if (t) t.textContent = txt;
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
    if (!state.bound) {
      state.bound = true;
      var switches = root.querySelectorAll('[r-mom]');
      for (var j = 0; j < switches.length; j++) {
        (function (el) {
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
        })(switches[j]);
      }
      var onWinRel = function () {
        if (!document.body.contains(root)) return;
        if (state.held) setMomentary(state.held, 0);
      };
      window.addEventListener('mouseup', onWinRel, false);
      window.addEventListener('touchend', onWinRel, false);
      window.addEventListener('touchcancel', onWinRel, false);
      window.addEventListener('blur', onWinRel, false);
    }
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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAJECAMAAABQNw0TAAADAFBMVEXfzrmwqJuLiIZvcW6iYllh
YV1bXFtNV12CT0NTUUxPUE9LTlFJSUlBS1NERklCRElBQkQ9QUZROjc+Ozc9Ozk9OjM9OTQ8Ozo8
ODM8Nis7PD07NzI6NzE6NjE6NTA6NSw4Oj8zNz04NTEyNTo3Miw2Miw3Mio0Mi8xMjY1MSwxMTJB
Ky8zLyoyLiwuLzMtKiwqLDAoKi8nKS0pJiomKC0mJy0lJy4lJy0lJywlJiskJywkJi0kJiwkJysk
JiskJiokJSwkJSskJSkiKC0jJSwjJSsjJSojJSkhJSooIx4mIhskJCcjJCsjJCojJCgiJCsiJCoi
JCkiIyoiIykiIyghJCkhIyohIykhIyghIikhIighIicgIyggIikgIiggIicgIiYfIicjICIgISgg
IScgISYgISQgICQfIScfISYfISUfICcfICYfICUfHyUfHyMeISYeICceICYeICUeICQeHyceHyUe
HyQeHiQeHyIdICUdHyYdHyQdHiYdHiQdHyMdHiMdHiIcHyYcHiQcHiMcHiIcHiEaHiQcHSMdHSIc
HSIcHSEbHSQbHSIbHSEbHSAZHSIaHCMcHCEbHCEbGyEaHCEaGyEbHCAaHCAaGyAcHB0aHB8aGx8a
Gx4ZHCMZGyIZGyAZGx8YGx8ZGx4YGiEaGh8ZGh8ZGR8YGh8aGh4ZGh4ZGR4YGh4YGR4ZGR0YGh0Y
GR0YGRwYGBwXGiAXGR8XGR0WGR0XGRwWGB8XGB0WGB0XGBwWGBwXGBsWFx4XFxwWFxwXFxsWFxsW
FxoVGR4VFx4VFxsVFxoSGB4VFhwWFhsVFhsWFhoVFhoVFRoVFhkUFhsSFRsUFRkTFRkTFBcSFBcS
ExYRExkSEhcSEhQQEhgQERQPERcODxINDhEMDRINDRAMDRALDRAMDQ8LDBEMDA8LDA8LDA0IDhMK
Cw8LCw4KCw4KCg4LCwwKCw0KCwwKCgwJCg4JCg0JCQwHCQ0JCQsHCAkHBwkHBwcHBwYGBwoGBgcF
BQUDBAkAAgUBAQJo4u8oAADWAElEQVR42uy9DVhb15kuClIwcbCNhY/7NGnSEYczDdMkMtikhpRL
h+RAnLi4UnEGjXAlp5VixEjjxKLSca2AqKWGCEtNq0OQUiZFNwnHl0JCanNsB9ObwbGT3hkPNmAa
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
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACMAAABACAMAAACnZz6fAAADAFBMVEVlZGNUVFdST0xLTlZMSEJG
SExDRUxAQkdKPDk9Ozc8PUI4Oj81Njw0NTtHMDIzMzYxMjQvMTcvMS8uLi4tLzUrLTMtLisrLDEp
LDE/KS04JywvKSwqKy0pKzEoKi0oKS0nKS8nKC4mKC4mKC0nKSkmJywlJy0jJywlJiwkJi0kJiwj
JiwlJiskJisjJislJicvJCYkJSskJSokJSkkJCgjJSwjJSsjJSojJCojJCkjIykjJCgjJCcjIycj
JCAiJSoiJCoiJCkiJCgiIyoiIykiIygiIyciIyYhJCohIyohIykhIygfJCkhIycgIychIyEmISMi
IiYiIBshIikhIighIichIiYhIiMhISQgIikgIiggIicgIiYgISggIScgISYgISUgISQgICQgICMg
HyMfIicfIScfISYfISUfICcfICYfICUfICQfICIfHyQfHyMfHyEeISYeICYeICUeICMeHyUeHyQe
HyMeHyIeHyAdHyYdHyUdHyQdHyMdHyIdHx4ZICUeHiIdHiQdHiMdHiIdHSIcHiQcHiMcHiIcHSMc
HSIeHiEeHiAgHhodHiEdHR8cHSAcHB8bHiMbHSIbHSEaHSIbHCIbHCEaHCIbHCAbHB8aHCAbGx8a
GyEaGyAaGx8bGx4dGxkaGx0aGh4aGh0bGhgYHiMYHCEVHCEZGyAZGx8ZGx4WGyAZGiAZGh8ZGh4Z
Gh0YGh8YGh4UGh8ZGR0ZGRwYGR4YGR0YGRwXGR4XGR0XGRwUGR8YGBwXGB4XGB0XGBwYGBoWGBwW
GBsWFx0WFxwXFxsWFxsXFxcWFhcVFxwTGB0VFhwVFhsTFh0UFhkUFRgTFRoTFRgTFRYSFRkVFBQU
FBUUFBQSFBcTExQRExYREhUREhMRERMRERIQEhUNERUPEBIPDxEODxEODhENDxINDhENDhAMDRAM
DQ8LDRAMDA8LDBALDA8MDA0JDhIKDA8LCw4KCw8KCw0KCg0JCw4JCg4ICg4JCQwICQ0HCAwICAkH
BwgGBgYFBgoEBAO/ybdlAAAH+ElEQVR42lWUC1xSWRrAj5mZmBmOymSZ5quGzbawBdzKhQKahdrG
Fvk53IZrunkbxJzxJulCMxqOGJXmIwlpsJzKYndR2QSjWtSGFMvV3Hn0cifTTCuc9TE+Mqc9YDM7
+4d7z3e+87+cw+F8gFpNu0ajUevVap2uPn1PcnJKekZGRnpKSkp6enZ23tGjRSagDZz/1rLAZV6B
vl5eXtsU+w8KwkPDw6MEn+TlH5RIJPv3px8FBr958+e73l7z5m24pFLxw4KDw8iISqVjE/1DiaS8
bPAnzT//prt269ata5c+v6JQKmouFqThOC6t+St8XdKoLxVlgPT8ihM17y0NClqXWCpV5J0MWrru
JFRPzqVq1J/np4OUvFOqmnVLly4O2lwql0svLF28rlQql5a6Uu/VqE7lpYDkgxWqz04+8vD+XgYV
uTr34ldqOYxKHy0gfF+qUlUcTAZ7DlYUKk/3LvJ9UoVLs+RN33W1dklhpO718XlSK4fOHpCYUaaU
dnd2dnb3YDhW+Mw79k6vPvUA1tXV2XmnV6osy0gEiZIjCvzpU8ul3mEsjd+53M14dcYslCJ9ztSY
VHFEkggE0MnsfD38cPYBgmHyJa/7hmdUSJqw9fXwg9ke/NARiQA6SrjUB7OzjwsxDEN0w7MzrSIU
w8T3Z2f71VK5EjrxSQXSLFzM242jIhGCIbxIXIQgiAjDeKgUz5IWJMVD53AWjouJPqnOIb54JSEs
VeiUUok+GI5nHYbOtqQDKJqQsA9ls9ms2NjYLfu2wDsL9tA0JAFFDyRtAxxULIjnJHwgZG+IiaFQ
6Fu3bqVTKDExG3hCPocTL0hDOYAjkOGYLCIwMEbI43Lfjwh8yy9CyOLyUiMCIxIysSyZYDPYLMjC
sA8j/Px+/T6LyeQu9/PzW8FlMlnCCL/AmA8xLAs6mwQ4hoqUslNZLCaDQf/jB4sK+DQGg8mV/blM
DncMdzmZmIhPSVMeQX7HoNGwj4k4TqMxmLHrMWUZjmCZgk1gE5wUI/lElSkLqTQqQ4HLcRVvLY0b
4BN2qkwjxDITNoGNCZkoV3OjLFOjoVLXs/Sy1FR9ApkWnd9UINPWCtHMhI1g446PRTzFVX154yEq
NZpcXqso19KiqdGYuar8arlQNOeIRQi/3GIuZ1Kp5Hdoqr9oeGQylUpTmq1aESLK3OFyEIQVRaGs
hg+TyWGhoaFRZDKMV0bTqSwEEXPmnFQ6KTiYFMWATlQA0d/pMMgBwcHBVEwk3rEBOih7S+yW38bS
KVGR4eErwyMjV4aHha+OpsfSmbFMNuqaC2EfkO6jrFkT+au1q1ZFhYSGhFCY7Kg1ayhoEnogGXE5
ON/XexGDy/j9sqCgoGW/WU0N9VywgMp8l+np6bmAoGRDhyMPAQDQuLTtixcuXLh4+2pyGJHoH81g
svzfDg4IlsHvDvcZQVIxHhf+Wozt765dH72+pfvGfQWDrvR1775vFMN93iQQ4wQ3T4TLYvAIbgQW
lUoleLe030UY/G731XfvyuecQ+7AXczl0jHYItHcAALB0v5UQy7vu9/aMmRmu84Pspu2m8fn8Zi7
aSidQcVfTxhvvKqilr+6a2x9NefI0L3v7OUhfB5z7yqMyWQyHswOzwyLefy+18MzY0p4fuBZTUP+
AAtByOcjPITFYnHx/pkhHR9BpH0zz6tk8DxvSzpMCw19m4khGJkU7E8TclNDvX2JYRgsMaJ/AC6H
dQEdfC8ixDBYgXAePsLHIn2IxPBMWIUBAf7yw9CJT8KTsTTUWX/OooLrieXh+9JE/AQEVRxSSHBY
g4IU+zf2Nru9rc1+75ufsHc12+325uYue7M9JR5wquP8vLzi4B/v2R/HJsanX758Of3jCtIiUgiB
tGTF8kXNJRwg+Giot69/4PHgwNPBQcdk/9f3vv1u7Hlv38DAgMN5jXwkAIk5I6MOF4Ojk4/P7jrf
1nYh96vxKcezuexITiJIOjbiDJ87Jib/fXzX16OTEz+MP7mYe8sxNeKyRo4lgT1OZ8gx+cO3x4/f
m5iE4eDg6NTAtdy/D0yNPnM6e5zOkGPa0bbrbO/0xHPXnINwninHrdyLj6bGX4wcSwaSYyPTT8/v
Ot8/PTr0Zl2D8PbMMT52N/fC/fHxYxKQXjx2flebYxoufPQ/Ll68cDUOx8TUo4u5T0okIKP43vme
vp6HPT0P4eXE1TpvD+/19nf/qzgDZBepdSeKivI/yy/K/wSSnZ3vbPNdmaLCytMnskHeiXodRKtV
I3L1z2jliFqrdQ7Un8gDR0vq9XoYq4319br/SSZ9vVPR6+tLjoKiSpPBoNdrbRQCSfsTOouvt8AA
DYPBVFkEik9fqYWSaaO7m/sSk0bnwuDj5uaBWgwGQ+2V08XQsZqMRoN1iaeHh79eXwXRmZK8PTw8
BSaD0Wj6B3RKqq1mk8lo4RAIpMhCOK8Lf0+fkBiL0WQyW6tLQMkXLRaz2WTNX0IKkVhqXRgsIb4h
a/RmiKXlixJQWWezWq0Ws9WmqLDBB+e4bcr68rbZAkdsdZXgzOX2pqYm2Mn5NKLYanZhrdwZFxcY
96UVjrRfPgPONHTYbC1NTbacT3ea4Qc6sdYV5+yMy2lparHZOhrOgOrGjtbWVmi12243/Yztdsed
29Bobe1orAbnbt7pcAHF/wMOO7lz8xyoO3ez+fr1xsaGhobLvwT2GxuvX2++ea4OdDece0P1mV9S
/SZb19D9XzZoUsLc+v4jAAAAAElFTkSuQmCC
endef

define RICOCHET3K_KNOB_B64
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
endef

define RICOCHET3K_FS_B64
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
CKal3UwAAAAASUVORK5CYII=
endef

define RICOCHET3K_MANUAL_B64
JVBERi0xLjQKJdPr6eEKMSAwIG9iago8PC9UaXRsZSAoUmljb2NoZVQzSyBtYW51YWwpCi9DcmVh
dG9yIChNb3ppbGxhLzUuMCBcKFgxMTsgTGludXggeDg2XzY0XCkgQXBwbGVXZWJLaXQvNTM3LjM2
IFwoS0hUTUwsIGxpa2UgR2Vja29cKSBIZWFkbGVzc0Nocm9tZS8xNTguMC4wLjAgU2FmYXJpLzUz
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU4KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjE3
MjM0MTIzKzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTcyMzQxMjMrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAz
MDAKL0hlaWdodCA1NDQKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyNDc5
ND4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMAAwICAwICAwMDAwQDAwQFCAUFBAQF
CgcHBggMCgwMCwoLCw0OEhANDhEOCwsQFhARExQVFRUMDxcYFhQYEhQVFP/bAEMBAwQEBQQFCQUF
CRQNCw0UFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFP/A
ABEIAiABLAMBIgACEQEDEQH/xAAfAAABBQEBAQEBAQAAAAAAAAAAAQIDBAUGBwgJCgv/xAC1EAAC
AQMDAgQDBQUEBAAAAX0BAgMABBEFEiExQQYTUWEHInEUMoGRoQgjQrHBFVLR8CQzYnKCCQoWFxgZ
GiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoOEhYaHiImKkpOU
lZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4eLj5OXm5+jp6vHy8/T1
9vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAAAQIDBAUGBwgJCgv/xAC1EQACAQIEBAMEBwUEBAAB
AncAAQIDEQQFITEGEkFRB2FxEyIygQgUQpGhscEJIzNS8BVictEKFiQ04SXxFxgZGiYnKCkqNTY3
ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqCg4SFhoeIiYqSk5SVlpeYmZqio6Sl
pqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2dri4+Tl5ufo6ery8/T19vf4+fr/2gAMAwEA
AhEDEQA/APzsiiCgZGWq9b6bd3ab4LWeZOm6OMkfnRplst3qNrA+dkkqI2PQkZpbu7m1G6JZjy21
IwcKgzgKB2ArXyRJINC1H/oH3P8A35b/AAo/sPUv+gfc/wDfpv8ACvW9Q/ZC+J2nTXFv/Z+l3moQ
RmR9Ns9atpbwqF3HEIfeeOcAZry2x0Fr7RdW1BtRsbRtP8sGyuZilzcb224hTHzberZIwPWsYVoV
FeEk/TzNJQlH4k0VxoWpf8+Fz/36b/Cj+wtR/wCfC5/78t/hVRVdkdgGKJ95gCQv1PalRXlbagd2
67VBJ/IVtqZ6FsaFqQ/5cLr/AL9N/hR/YWpH/mH3P/flv8Kp7v8AaP51Pb2c9xewWgDRzTSJGqyZ
XBYgDPtzRr3DQm/sLUf+gfc/9+m/wo/sLUv+fC5/79N/hWr4/wDA+p/DbxjrHhnVzE2o6VcfZbh7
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
ZHN0cmVhbQplbmRvYmoKMTAgMCBvYmoKPDwvQ0EgMQovY2EgMQovTEMgMAovTEogMAovTFcgMQov
TUwgNAovU0EgdHJ1ZQovQk0gL05vcm1hbD4+CmVuZG9iagoxMSAwIG9iago8PC9DQSAxCi9jYSAx
Ci9MQyAwCi9MSiAwCi9MVyAyLjUKL01MIDQKL1NBIHRydWUKL0JNIC9Ob3JtYWw+PgplbmRvYmoK
MTIgMCBvYmoKPDwvRmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDExNTc2Pj4gc3RyZWFtCnic
7X1tjyQ3cub3+hX50TawFBnB4AsgCNCMpL0Dbg+wV4A/r+dWso3W2itrAf/8QzAzyWBmxnSyOlU9
Grcw2O1iVfItgsHg8wQjDWAu/012stPvjPiYvDPZ5ZymDz/d/npzgUwAmhyhcUATOJ9NsNlPCA4M
+ZSmn/98++d/mP5y++sNjXOUPUCpt31aa/kd2gCGICLXbmJKMJlkMU8mQaTpn34/7Qt//vH2xe9x
+vG/bl98/8305Zdf/OH9//5mstNXX7375v3NTs5RmkK2ExB35Yebm9xkPFe2/PXzj7dv//C+e9y1
xwNR97hJKeBkUvZuMtnmVLq1K6yV/ulfnv5c64VWr0WYnOUuzL3iP7kMIK1lCHkuw1B/x09G3D8Z
cf9kxM2TztHuSS7bPsllmycp7p+kuH+S4vbJtB8nl+2eTNtxwkGbcNAm7NrEsB8nl22f5LL+SU9h
9ySXbZ/ksv5JSnb3JJdtn+Sy/slAfvckl22f5LLNkwdthoM2w67NiGn3JJdtn+Qy8aRJ5NY1GHx0
s+5vylbV/19Q9R6b3sfky3paa3SW8mScwzgZh4ilyl3hWuf//Y+//PGXn//24ZdatV+qfvf97Yvv
/OScicDGiqbvea0XC+amYAIVQ2V9nr7/6faltUhfTd//+y0bCxhC8JOdvv9/05fW+vflC2+sCykG
qF9QKF8EkyO5KB5Ipfzb728GQoiT/F8eza5QHw3J0ZA2Gmej2YzGYelDNJ4oAaXaOTt/gSYCWXK5
jSYuw6TskwXxBSxVuZAjID1flfNK42qvxr/Qx2HLF84Z78gnF7byYrm8VMvCKbkgkoEcUpKSga9X
PUs2pdBG5L9bRgREyXu3VcCDL+I6OZgC5bjVwGjA5hjjS6SvNq7P83jrPi+tOyDKJBqhtVvBAohF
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
SW1hZ2UKL1dpZHRoIDY0MAovSGVpZ2h0IDM2MAovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBS
XQovQml0c1BlckNvbXBvbmVudCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0g
MAovTGVuZ3RoIDQxOTE4Pj4gc3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMF
BAQEBQUFBgcMCAcHBwcPCwsJDBEPEhIRDxERExYcFxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e
/9sAQwEFBQUHBgcOCAgOHhQRFB4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4e/8AAEQgBaAKAAwEiAAIRAQMRAf/EAB8AAAEFAQEBAQEBAAAAAAAAAAABAgME
BQYHCAkKC//EALUQAAIBAwMCBAMFBQQEAAABfQECAwAEEQUSITFBBhNRYQcicRQygZGhCCNCscEV
UtHwJDNicoIJChYXGBkaJSYnKCkqNDU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3
eHl6g4SFhoeIiYqSk5SVlpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2drh
4uPk5ebn6Onq8fLz9PX29/j5+v/EAB8BAAMBAQEBAQEBAQEAAAAAAAABAgMEBQYHCAkKC//EALUR
AAIBAgQEAwQHBQQEAAECdwABAgMRBAUhMQYSQVEHYXETIjKBCBRCkaGxwQkjM1LwFWJy0QoWJDTh
JfEXGBkaJicoKSo1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoKDhIWGh4iJ
ipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uLj5OXm5+jp6vLz
9PX29/j5+v/aAAwDAQACEQMRAD8A+PKMUUCqEGKUCnYp8UE0ozFBLIPVIyf5UwIqKtf2fqHX+z7z
/vw3+FPXS9TYZXTL5h6iBv8ACkFinSVeOk6qoGdKvhnpm3bn9KcNG1jOP7Jv8+n2dqAM+l/CtWLw
9r8hxHoWpMf+vdqmPhPxOASfD+o4/wCuNAGIOtLWyvhXxMylhoGo4H/TE0R+FvEkkjxpod+XQAsP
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
pKfzoGq3hPM7AUUUXHYDq14Rjzj+dJ/a16B/rmooouIT+1rw/wDLZvzpP7UvP+ezCiigYh1O8zjz
j+dIdTvMczN+dFFADW1C5YYMrfnVeSaR/vOTRRSERk0hNFFDAqyffb602iioKP/ZCmVuZHN0cmVh
bQplbmRvYmoKMTUgMCBvYmoKPDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRo
IDY0MAovSGVpZ2h0IDM2MAovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNv
bXBvbmVudCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDQz
MTY1Pj4gc3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMFBAQEBQUFBgcMCAcH
BwcPCwsJDBEPEhIRDxERExYcFxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e/9sAQwEFBQUHBgcO
CAgOHhQRFB4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
/8AAEQgBaAKAAwEiAAIRAQMRAf/EAB8AAAEFAQEBAQEBAAAAAAAAAAABAgMEBQYHCAkKC//EALUQ
AAIBAwMCBAMFBQQEAAABfQECAwAEEQUSITFBBhNRYQcicRQygZGhCCNCscEVUtHwJDNicoIJChYX
GBkaJSYnKCkqNDU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6g4SFhoeIiYqS
k5SVlpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2drh4uPk5ebn6Onq8fLz
9PX29/j5+v/EAB8BAAMBAQEBAQEBAQEAAAAAAAABAgMEBQYHCAkKC//EALURAAIBAgQEAwQHBQQE
AAECdwABAgMRBAUhMQYSQVEHYXETIjKBCBRCkaGxwQkjM1LwFWJy0QoWJDThJfEXGBkaJicoKSo1
Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoKDhIWGh4iJipKTlJWWl5iZmqKj
pKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uLj5OXm5+jp6vLz9PX29/j5+v/aAAwD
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
xvrTadJ/rG+tNqRl2iiiqJF3H1pQx9TRRRcBd5/vGjec9TRRRcADt6ml8xvU0UU7gKJX9T+dHmt6
n86KKYCiVv7x/OlEr/3j+dFFA7CGV/7x/Ojznz94/nRRQKweY/8AfNHmyZGWP50UUh2FMjY4Y5+t
J5j8fMaKKAsL5r+po81v7xoopoLCea3940qyvydx/OiigQGVx/GfzoE74xuNFFADhM/XcaDPJ/fP
50UUAL58h/jb86BPIP42/OiikAvnyf8APRsfWg3Ev/PRqKKAAXMo/wCWjUG4l/vk0UUBYQXEvHzm
g3EnXe350UUwD7RJ18xvzo+0SnnefzoooABcy5Pzmj7RKerGiikAefJn75pPPlz980UUAKJ5P77f
nQJ5P77fnRRQAefJ/fb86PtEn98/nRRTAX7TN/z0P50ouZgOJG/OiikAfbJwMeY350fa58f6xvzo
opgKLuf/AJ6NR9sn/wCejUUUgEF3P3kb86Ptc4/5at+dFFACC7nz/rG/Onfa5/8Anq350UUAIbqf
n94x/Gk+1TH/AJaN+dFFO4B9rn/56n86Q3c/TzGoooAPtk//AD0b86X7ZP18xvzoooAPts+f9a35
0pvJxg+aaKKAAX1x/wA9W/Ol+3XH/PVvzoooAPt9x/z1b86Pt9x/z2aiimADULkf8tmpRf3P/PZv
zoopMBDf3PTzmpPt91/z2aiimgEF9c5/1ppTe3OP9a1FFJjSGm8uM/61vzpGvJ/+erfnRRQAhvJz
1kJqF5GY8sTRRQIaabRRUsCtJ99vrTaKKko//9kKZW5kc3RyZWFtCmVuZG9iagoxNiAwIG9iago8
PC9UeXBlIC9YT2JqZWN0Ci9TdWJ0eXBlIC9JbWFnZQovV2lkdGggNjQwCi9IZWlnaHQgMzYwCi9D
b2xvclNwYWNlIFsvSUNDQmFzZWQgNyAwIFJdCi9CaXRzUGVyQ29tcG9uZW50IDgKL0ZpbHRlciAv
RENURGVjb2RlCi9Db2xvclRyYW5zZm9ybSAwCi9MZW5ndGggNDE4NDk+PiBzdHJlYW0K/9j/4AAQ
SkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwX
ExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAFoAoADASIAAhEBAxEB
/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQID
AAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RF
RkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKz
tLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEB
AQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdh
cRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldY
WVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPE
xcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwD48oooqiQoxS9a
UYFMBKKXI9RSfL/eH50rjCijK/3h+dKCn94fnTASilLIP4h+dJuT+8v50gsKKWm7kH8Q/OnblPcU
WCwlFLkf3hSjnpk/QE0WASk79Kdtb+63/fJpwjkxnypSPXYcfyp2AZQaXIzgnB9DxR+VFgEpAKfQ
BnuKLANx3op3HqKTj1H50AJRToyu7aSv50hK/wB5fzoCwlFGV/vD86Nyf3h+dABRRuQfxL+dG6P+
8v50BYKKAyf31/Ojcn99fzoCwUUoZWOFO4nsOTWjDoWuTxCWHRdRkj7MtsxB/SgLGbRWnZ6Brl5v
+y6NfzeWdr7IT8p9DU6eFvEzsVXw9qe4df3BpBYxaK2T4V8TA4Ph3VM/9e5qI+HteSZYX0PUhIwJ
Vfs7ZIFMZmUhrV/4R3xBux/YWpknsLZqX/hHPEIDE6BqgC9c2zcUCsZNFaw8N+I9u4aBqZU/9O7U
5fDPiRztHh7VCf8Ar3agDHpQM1sSeFvEiHDeH9TB/wCvc00eG/ERO1NA1Mn/AK92oAySKStr/hFf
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
0+hhB/kiCAY7xygIjQoJMjioE2iVnXCFdq5xs92hvB5VOqGQI2EaP8jAcQOzQljfcIaMJrDPu+Z2
nHnwyaVD35SDGuYdOIfjR51xXI8JT6mDalByYg9AwM+BaxFFxAVZ6IFjxToVk4iQXcc9iDrtDxaa
OqeMTkJTkTD88G884kkoTdEp5MRhE000Xv7hvfWMbQr7WMO1wkRBk+KRKggQFyCBa7fxEzteKLjm
XXijy4Jy4XCxVkAHFHykgVsein+gYSB9OeKWjFOBZQCDvJAj90hLZ9loocVu3OpxYmWHtwdmK7Qc
xemhGG4XYvOcrQpQYfkdJLl2YoKQmvldCvOmY/cKIbou5JXRPedC9MPKV2ZygYSzjd+uZeqCDu7f
4Hwl5f6BCssYfvZcw2fV5HXUSj3WTb5pbXuRdQfzd3Fi8SkkY/hwZcwYNzbc4qQFzy6PyZgRXlhk
jN+7zh1lidsLbW2MVT1nsD5rM+yjYDjTXmQ/YDh+8hXv0nrIoDUyfLmw48NtTDNszYnfOC3WPPA+
HmPRQjAgUyC2uqFzdxf7ONLgECR5IMxDLNrXBySQ60Et2hvgM/vEEsK7etDL1qix6EFivvYTNpic
Ll0LS23Gip0p4bLEMy8xlwzSaXCE5pj/hJ0HGWHMgOXE5NoL75OOXNKBHqIGygxUeQYLq1jxA3wj
gB++KHbO6WOlD06HnmMRNHdAIIWgJR5VSs0TlA079y92+sAmlXF8N+5a4GqKQ16I7zDpaAlV4jgt
rSCeMjgxFsmge5j6Qh81Ru4WTFUhfzQTMwX0ihEwu+qrz+kHjZfj/mM0JX1MIkwT3v7dp5dfv/x6
tm38L3p310AKZW5kc3RyZWFtCmVuZG9iagoyIDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNl
cyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0
YXRlIDw8L0czIDMgMCBSPj4KL1hPYmplY3QgPDwvWDYgNiAwIFI+PgovRm9udCA8PC9GNCA0IDAg
UgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250
ZW50cyA4IDAgUgovU3RydWN0UGFyZW50cyAwCi9UYWJzIC9TCi9QYXJlbnQgMjAgMCBSPj4KZW5k
b2JqCjkgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1Rl
eHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFIKL0cxMCAx
MCAwIFIKL0cxMSAxMSAwIFI+PgovRm9udCA8PC9GNCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRp
YUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250ZW50cyAxMiAwIFIKL1N0cnVjdFBh
cmVudHMgMQovVGFicyAvUwovUGFyZW50IDIwIDAgUj4+CmVuZG9iagoxMyAwIG9iago8PC9UeXBl
IC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMg
L0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUgovRzEwIDEwIDAgUj4+Ci9YT2JqZWN0IDw8
L1gxNCAxNCAwIFIKL1gxNSAxNSAwIFIKL1gxNiAxNiAwIFI+PgovRm9udCA8PC9GNCA0IDAgUgov
RjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250ZW50
cyAxNyAwIFIKL1N0cnVjdFBhcmVudHMgMgovVGFicyAvUwovUGFyZW50IDIwIDAgUj4+CmVuZG9i
agoxOCAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4
dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+Ci9Gb250
IDw8L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45
MTk5OF0KL0NvbnRlbnRzIDE5IDAgUgovU3RydWN0UGFyZW50cyAzCi9UYWJzIC9TCi9QYXJlbnQg
MjAgMCBSPj4KZW5kb2JqCjIwIDAgb2JqCjw8L1R5cGUgL1BhZ2VzCi9Db3VudCA0Ci9LaWRzIFsy
IDAgUiA5IDAgUiAxMyAwIFIgMTggMCBSXT4+CmVuZG9iagoyNCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjMgMCBSCi9QZyAyIDAgUgovSyA3Pj4KZW5kb2JqCjIz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gxCi9QIDIyIDAgUgovSyAyNCAwIFI+Pgpl
bmRvYmoKMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1IDAg
UgovUGcgMiAwIFIKL0sgOD4+CmVuZG9iagoyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjIgMCBSCi9LIDI2IDAgUj4+CmVuZG9iagoyOCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjcgMCBSCi9QZyAyIDAgUgovSyA5Pj4KZW5k
b2JqCjI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBSCi9LIDI4IDAg
Uj4+CmVuZG9iagozMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzAgMCBS
Ci9QZyAyIDAgUgovSyAxMD4+CmVuZG9iagozMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMzAgMCBSCi9QZyAyIDAgUgovSyAxMT4+CmVuZG9iagozMyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzAgMCBSCi9QZyAyIDAgUgovSyAx
Mj4+CmVuZG9iagozMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyOSAwIFIK
L0sgWzMxIDAgUiAzMiAwIFIgMzMgMCBSXT4+CmVuZG9iagozNSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MYmwKL1AgMzQgMCBSCi9QZyAyIDAgUgovSyAxMz4+CmVuZG9iagozNiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQgMCBSCi9QZyAyIDAgUgov
SyAxND4+CmVuZG9iagozNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzQgMCBSCi9QZyAyIDAgUgovSyAxNT4+CmVuZG9iagozOCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQgMCBSCi9QZyAyIDAgUgovSyAxNj4+CmVuZG9iagoz
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQgMCBSCi9QZyAy
IDAgUgovSyAxNz4+CmVuZG9iago0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzQgMCBSCi9QZyAyIDAgUgovSyAxOD4+CmVuZG9iago0MSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQgMCBSCi9QZyAyIDAgUgovSyAxOT4+CmVu
ZG9iagozNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyOSAwIFIKL0sgWzM1
IDAgUiAzNiAwIFIgMzcgMCBSIDM4IDAgUiAzOSAwIFIgNDAgMCBSIDQxIDAgUl0+PgplbmRvYmoK
MjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAyMiAwIFIKL0sgWzMwIDAgUiAz
NCAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjQz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MiAwIFIKL1BnIDIg
MCBSCi9LIDIwPj4KZW5kb2JqCjQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA0MiAwIFIKL1BnIDIgMCBSCi9LIDIxPj4KZW5kb2JqCjQyIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBSCi9LIFs0MyAwIFIgNDQgMCBSXT4+CmVuZG9iago0
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDUgMCBSCi9QZyAy
IDAgUgovSyAyMj4+CmVuZG9iago0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9Q
IDIyIDAgUgovSyA0NiAwIFI+PgplbmRvYmoKNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvRmlndXJlCi9BbHQgKFJpY29jaGVUM0sgcGVkYWwpCi9QIDIyIDAgUgovUGcgMiAwIFIKL0sg
MjM+PgplbmRvYmoKNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDQ4IDAgUgovUGcgMiAwIFIKL0sgMjQ+PgplbmRvYmoKNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvSDIKL1AgMjIgMCBSCi9QZyAyIDAgUgovSyBbMCA0OSAwIFJdPj4KZW5kb2JqCjUz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MiAwIFIKL1BnIDIg
MCBSCi9LIDI1Pj4KZW5kb2JqCjUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9Q
IDUxIDAgUgovUGcgMiAwIFIKL0sgWzEgNTMgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9D
b2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XQovSUQgKG5vZGUwMDAwMDA0Mik+PgplbmRvYmoKNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDU0IDAgUgovUGcgMiAwIFIKL0sgMjY+PgplbmRvYmoKNTQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgNTEgMCBSCi9QZyAyIDAgUgovSyBbMiA1
NSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMDQ0KT4+CmVu
ZG9iago1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTYgMCBS
Ci9QZyAyIDAgUgovSyAyNz4+CmVuZG9iago1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9USAovUCA1MSAwIFIKL1BnIDIgMCBSCi9LIFszIDU3IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9T
Y29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwNDYpPj4KZW5kb2JqCjUxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBbNTIgMCBSIDU0IDAgUiA1NiAwIFJdPj4KZW5k
b2JqCjYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1OSAwIFIK
L1BnIDIgMCBSCi9LIDI4Pj4KZW5kb2JqCjU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDU4IDAgUgovUGcgMiAwIFIKL0sgWzQgNjAgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RSCi9QIDUwIDAgUgovSyA1OSAwIFI+PgplbmRvYmoKNjMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDYyIDAgUgovUGcgMiAwIFIKL0sgMjk+PgplbmRvYmoK
NjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjEgMCBSCi9LIDYzIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjY1IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2NCAwIFIKL1BnIDIgMCBSCi9LIDMw
Pj4KZW5kb2JqCjY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDYxIDAgUgov
SyA2NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjYgMCBSCi9QZyAy
IDAgUgovSyAzMT4+CmVuZG9iago2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA2MSAwIFIKL0sgNjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9L
IFs2MiAwIFIgNjQgMCBSIDY2IDAgUl0+PgplbmRvYmoKNzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY5IDAgUgovUGcgMiAwIFIKL0sgMzI+PgplbmRvYmoKNjkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjggMCBSCi9LIDcwIDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjcyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3MSAwIFIKL1BnIDIgMCBSCi9LIDMzPj4K
ZW5kb2JqCjcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDY4IDAgUgovSyA3
MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago3NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzMgMCBSCi9QZyAyIDAg
UgovSyAzND4+CmVuZG9iago3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2
OCAwIFIKL0sgNzQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0Nild
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9LIFs2
OSAwIFIgNzEgMCBSIDczIDAgUl0+PgplbmRvYmoKNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDc2IDAgUgovUGcgMiAwIFIKL0sgMzU+PgplbmRvYmoKNzYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzUgMCBSCi9LIDc3IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjc5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3OCAwIFIKL1BnIDIgMCBSCi9LIDM2Pj4KZW5k
b2JqCjc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDc1IDAgUgovSyA3OSAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4MSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODAgMCBSCi9QZyAyIDAgUgov
SyAzNz4+CmVuZG9iago4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NSAw
IFIKL0sgODEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9LIFs3NiAw
IFIgNzggMCBSIDgwIDAgUl0+PgplbmRvYmoKODQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDgzIDAgUgovUGcgMiAwIFIKL0sgMzg+PgplbmRvYmoKODMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODIgMCBSCi9QZyAyIDAgUgovSyBbNSA4NCAw
IFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKODIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9LIDgzIDAgUj4+CmVuZG9i
ago4NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODYgMCBSCi9Q
ZyA5IDAgUgovSyA0Pj4KZW5kb2JqCjg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDg1IDAgUgovSyA4NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
ODggMCBSCi9QZyA5IDAgUgovSyA1Pj4KZW5kb2JqCjg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDg1IDAgUgovSyA4OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgOTAgMCBSCi9QZyA5IDAgUgovSyA2Pj4KZW5kb2JqCjkwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDg1IDAgUgovSyA5MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCA1MCAwIFIKL0sgWzg2IDAgUiA4OCAwIFIgOTAgMCBSXT4+CmVuZG9iago5NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTMgMCBSCi9QZyA5IDAg
UgovSyA3Pj4KZW5kb2JqCjkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDky
IDAgUgovSyA5NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago5NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTUgMCBS
Ci9QZyA5IDAgUgovSyA4Pj4KZW5kb2JqCjk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDkyIDAgUgovSyA5NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgOTcgMCBSCi9QZyA5IDAgUgovSyA5Pj4KZW5kb2JqCjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDkyIDAgUgovSyA5OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
UgovUCA1MCAwIFIKL0sgWzkzIDAgUiA5NSAwIFIgOTcgMCBSXT4+CmVuZG9iagoxMDEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwMCAwIFIKL1BnIDkgMCBSCi9L
IDEwPj4KZW5kb2JqCjEwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5OSAw
IFIKL0sgMTAxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjEwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTAyIDAg
UgovUGcgOSAwIFIKL0sgMTE+PgplbmRvYmoKMTAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDk5IDAgUgovSyAxMDMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMTA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAxMDQgMCBSCi9QZyA5IDAgUgovSyAxMj4+CmVuZG9iagoxMDQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTkgMCBSCi9LIDEwNSAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9UUgovUCA1MCAwIFIKL0sgWzEwMCAwIFIgMTAyIDAgUiAxMDQgMCBSXT4+CmVuZG9i
agoxMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwNyAwIFIK
L1BnIDkgMCBSCi9LIDEzPj4KZW5kb2JqCjEwNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAxMDYgMCBSCi9QZyA5IDAgUgovSyBbMCAxMDggMCBSXQovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjEwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9UUgovUCA1MCAwIFIKL0sgMTA3IDAgUj4+CmVuZG9iagoxMTEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExMCAwIFIKL1BnIDkgMCBSCi9LIDE0Pj4K
ZW5kb2JqCjExMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDkgMCBSCi9L
IDExMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagox
MTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExMiAwIFIKL1Bn
IDkgMCBSCi9LIDE1Pj4KZW5kb2JqCjExMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxMDkgMCBSCi9LIDExMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoxMTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDExNCAwIFIKL1BnIDkgMCBSCi9LIDE2Pj4KZW5kb2JqCjExNiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE0IDAgUgovUGcgOSAwIFIKL0sgMTc+PgplbmRv
YmoKMTE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTQgMCBS
Ci9QZyA5IDAgUgovSyAxOD4+CmVuZG9iagoxMTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDExNCAwIFIKL1BnIDkgMCBSCi9LIDE5Pj4KZW5kb2JqCjExNCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDkgMCBSCi9LIFsxMTUgMCBSIDExNiAw
IFIgMTE3IDAgUiAxMTggMCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
NDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjEwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MCAwIFIK
L0sgWzExMCAwIFIgMTEyIDAgUiAxMTQgMCBSXT4+CmVuZG9iagoxMjEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEyMCAwIFIKL1BnIDkgMCBSCi9LIDIwPj4KZW5k
b2JqCjEyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTkgMCBSCi9LIDEy
MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEyMiAwIFIKL1BnIDkg
MCBSCi9LIDIxPj4KZW5kb2JqCjEyMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAxMTkgMCBSCi9LIDEyMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoxMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDEyNCAwIFIKL1BnIDkgMCBSCi9LIDIyPj4KZW5kb2JqCjEyNCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAxMTkgMCBSCi9LIDEyNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNTAgMCBSCi9LIFsxMjAgMCBSIDEyMiAwIFIgMTI0IDAgUl0+PgplbmRvYmoKMTI4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjcgMCBSCi9QZyA5
IDAgUgovSyAyMz4+CmVuZG9iagoxMjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMTI2IDAgUgovSyAxMjggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMTMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxMjkgMCBSCi9QZyA5IDAgUgovSyAyND4+CmVuZG9iagoxMjkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMTI2IDAgUgovSyAxMzAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxMzEgMCBSCi9QZyA5IDAgUgovSyAyNT4+CmVuZG9iagoxMzEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTI2IDAgUgovSyAxMzIgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBbMTI3IDAgUiAxMjkgMCBSIDEzMSAw
IFJdPj4KZW5kb2JqCjEzNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTM0IDAgUgovUGcgOSAwIFIKL0sgMjY+PgplbmRvYmoKMTM0IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDEzMyAwIFIKL0sgMTM1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTM2IDAgUgovUGcgOSAwIFIKL0sgMjc+PgplbmRvYmoKMTM2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEzMyAwIFIKL0sgMTM3IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzOSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTM4IDAgUgovUGcgOSAwIFIKL0sgMjg+
PgplbmRvYmoKMTM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEzMyAwIFIK
L0sgMTM5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjEzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MCAwIFIKL0sgWzEzNCAw
IFIgMTM2IDAgUiAxMzggMCBSXT4+CmVuZG9iagoxNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDE0MSAwIFIKL1BnIDkgMCBSCi9LIDI5Pj4KZW5kb2JqCjE0MSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxNDAgMCBSCi9LIDE0MiAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxNDQgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0MyAwIFIKL1BnIDkgMCBSCi9LIDMw
Pj4KZW5kb2JqCjE0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxNDAgMCBS
Ci9LIDE0NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agoxNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0NSAwIFIK
L1BnIDkgMCBSCi9LIDMxPj4KZW5kb2JqCjE0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAxNDAgMCBSCi9LIDE0NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagoxNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1Ag
NTAgMCBSCi9LIFsxNDEgMCBSIDE0MyAwIFIgMTQ1IDAgUl0+PgplbmRvYmoKMTQ5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDggMCBSCi9QZyA5IDAgUgovSyAz
Mj4+CmVuZG9iagoxNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTQ3IDAg
UgovUGcgOSAwIFIKL0sgWzEgMTQ5IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMz4+XT4+CmVuZG9iagoxNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1Ag
NTAgMCBSCi9LIDE0OCAwIFI+PgplbmRvYmoKMTUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxNTEgMCBSCi9QZyA5IDAgUgovSyAzMz4+CmVuZG9iagoxNTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTUwIDAgUgovSyAxNTIgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTU0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTMgMCBSCi9QZyA5IDAgUgovSyAzND4+
CmVuZG9iagoxNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTUwIDAgUgov
SyAxNTQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MTU2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTUgMCBSCi9Q
ZyA5IDAgUgovSyAzNT4+CmVuZG9iagoxNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMTUwIDAgUgovSyAxNTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMTUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUw
IDAgUgovSyBbMTUxIDAgUiAxNTMgMCBSIDE1NSAwIFJdPj4KZW5kb2JqCjUwIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDIyIDAgUgovUGcgMiAwIFIKL0sgWzUxIDAgUiA1
OCAwIFIgNjEgMCBSIDY4IDAgUiA3NSAwIFIgODIgMCBSIDYgODUgMCBSIDkyIDAgUiA5OSAwIFIg
MTA2IDAgUiAxMDkgMCBSIDExOSAwIFIgMTI2IDAgUiAxMzMgMCBSIDE0MCAwIFIgMTQ3IDAgUiA8
PC9UeXBlIC9NQ1IKL1BnIDkgMCBSCi9NQ0lEIDI+PiAxNTAgMCBSXT4+CmVuZG9iagoxNTggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1NyAwIFIKL1BnIDkgMCBS
Ci9LIDM2Pj4KZW5kb2JqCjE1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAy
MiAwIFIKL1BnIDkgMCBSCi9LIFszIDE1OCAwIFJdPj4KZW5kb2JqCjE2MCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU5IDAgUgovUGcgOSAwIFIKL0sgMzc+Pgpl
bmRvYmoKMTU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBSCi9LIDE2
MCAwIFI+PgplbmRvYmoKMTYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxNjEgMCBSCi9QZyA5IDAgUgovSyAzOD4+CmVuZG9iagoxNjEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovSyAxNjIgMCBSPj4KZW5kb2JqCjE2
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIgMCBSCi9QZyA5
IDAgUgovSyAzOT4+CmVuZG9iagoxNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sgNDA+PgplbmRvYmoKMTY2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjUgMCBSCi9QZyA5IDAgUgovSyA0MT4+
CmVuZG9iagoxNjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIy
IDAgUgovSyAxNjYgMCBSPj4KZW5kb2JqCjE2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjIgMCBSCi9QZyA5IDAgUgovSyA0Mj4+CmVuZG9iagoxNjggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sg
NDM+PgplbmRvYmoKMTcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxNjkgMCBSCi9QZyA5IDAgUgovSyA0ND4+CmVuZG9iagoxNjkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovSyAxNzAgMCBSPj4KZW5kb2JqCjE3MSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIgMCBSCi9QZyA5IDAg
UgovSyA0NT4+CmVuZG9iagoxNzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sgNDY+PgplbmRvYmoKMTc0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzMgMCBSCi9QZyA5IDAgUgovSyA0Nz4+CmVu
ZG9iagoxNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAg
UgovSyAxNzQgMCBSPj4KZW5kb2JqCjE3NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjIgMCBSCi9QZyA5IDAgUgovSyA0OD4+CmVuZG9iagoxNzYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sgNDk+
PgplbmRvYmoKMTc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
NzcgMCBSCi9QZyA5IDAgUgovSyA1MD4+CmVuZG9iagoxNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovSyAxNzggMCBSPj4KZW5kb2JqCjE3OSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIgMCBSCi9QZyA5IDAgUgov
SyA1MT4+CmVuZG9iagoxODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sgNTI+PgplbmRvYmoKMTgzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0xibAovUCAxODIgMCBSCi9QZyA5IDAgUgovSyA1Mz4+CmVuZG9iagoxODQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4MiAwIFIKL1BnIDkg
MCBSCi9LIDU0Pj4KZW5kb2JqCjE4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTgyIDAgUgovUGcgOSAwIFIKL0sgNTU+PgplbmRvYmoKMTgyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE4MSAwIFIKL0sgWzE4MyAwIFIgMTg0IDAgUiAxODUg
MCBSXT4+CmVuZG9iagoxODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE4
NiAwIFIKL1BnIDEzIDAgUgovSyAyPj4KZW5kb2JqCjE4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTg2IDAgUgovUGcgMTMgMCBSCi9LIDM+PgplbmRvYmoKMTg5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODYgMCBSCi9QZyAx
MyAwIFIKL0sgND4+CmVuZG9iagoxODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkK
L1AgMTgxIDAgUgovSyBbMTg3IDAgUiAxODggMCBSIDE4OSAwIFJdPj4KZW5kb2JqCjE5MSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTkwIDAgUgovUGcgMTMgMCBSCi9LIDU+
PgplbmRvYmoKMTkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
OTAgMCBSCi9QZyAxMyAwIFIKL0sgNj4+CmVuZG9iagoxOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5MCAwIFIKL1BnIDEzIDAgUgovSyA3Pj4KZW5kb2JqCjE5
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxODEgMCBSCi9LIFsxOTEgMCBS
IDE5MiAwIFIgMTkzIDAgUl0+PgplbmRvYmoKMTk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0xibAovUCAxOTQgMCBSCi9QZyAxMyAwIFIKL0sgOD4+CmVuZG9iagoxOTYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5NCAwIFIKL1BnIDEzIDAgUgovSyA5
Pj4KZW5kb2JqCjE5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTk0IDAgUgovUGcgMTMgMCBSCi9LIDEwPj4KZW5kb2JqCjE5NCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MSQovUCAxODEgMCBSCi9LIFsxOTUgMCBSIDE5NiAwIFIgMTk3IDAgUl0+Pgpl
bmRvYmoKMTgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1AgMjIgMCBSCi9LIFsx
ODIgMCBSIDE4NiAwIFIgMTkwIDAgUiAxOTQgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJl
cmluZyAvRGlzYz4+XT4+CmVuZG9iagoxOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDE5OCAwIFIKL1BnIDEzIDAgUgovSyAxMT4+CmVuZG9iagoxOTggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjIgMCBSCi9QZyAxMyAwIFIKL0sgWzAgMTk5
IDAgUl0+PgplbmRvYmoKMjAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAy
MDEgMCBSCi9QZyAxMyAwIFIKL0sgMTI+PgplbmRvYmoKMjAzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDEgMCBSCi9QZyAxMyAwIFIKL0sgMTM+PgplbmRvYmoK
MjA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDEgMCBSCi9Q
ZyAxMyAwIFIKL0sgMTQ+PgplbmRvYmoKMjAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0xJCi9QIDIwMCAwIFIKL0sgWzIwMiAwIFIgMjAzIDAgUiAyMDQgMCBSXT4+CmVuZG9iagoyMDYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDIwNSAwIFIKL1BnIDEzIDAgUgov
SyAxNT4+CmVuZG9iagoyMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIwNSAwIFIKL1BnIDEzIDAgUgovSyAxNj4+CmVuZG9iagoyMDggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwNSAwIFIKL1BnIDEzIDAgUgovSyAxNz4+CmVu
ZG9iagoyMDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjAwIDAgUgovSyBb
MjA2IDAgUiAyMDcgMCBSIDIwOCAwIFJdPj4KZW5kb2JqCjIxMCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MYmwKL1AgMjA5IDAgUgovUGcgMTMgMCBSCi9LIDE4Pj4KZW5kb2JqCjIxMSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjA5IDAgUgovUGcgMTMg
MCBSCi9LIDE5Pj4KZW5kb2JqCjIxMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjA5IDAgUgovUGcgMTMgMCBSCi9LIDIwPj4KZW5kb2JqCjIwOSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyMDAgMCBSCi9LIFsyMTAgMCBSIDIxMSAwIFIgMjEy
IDAgUl0+PgplbmRvYmoKMjE0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAy
MTMgMCBSCi9QZyAxMyAwIFIKL0sgMjE+PgplbmRvYmoKMjE1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTMgMCBSCi9QZyAxMyAwIFIKL0sgMjI+PgplbmRvYmoK
MjE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTMgMCBSCi9Q
ZyAxMyAwIFIKL0sgMjM+PgplbmRvYmoKMjEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0xJCi9QIDIwMCAwIFIKL0sgWzIxNCAwIFIgMjE1IDAgUiAyMTYgMCBSXT4+CmVuZG9iagoyMTgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDIxNyAwIFIKL1BnIDEzIDAgUgov
SyAyND4+CmVuZG9iagoyMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIxNyAwIFIKL1BnIDEzIDAgUgovSyAyNT4+CmVuZG9iagoyMjAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxNyAwIFIKL1BnIDEzIDAgUgovSyAyNj4+CmVu
ZG9iagoyMTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjAwIDAgUgovSyBb
MjE4IDAgUiAyMTkgMCBSIDIyMCAwIFJdPj4KZW5kb2JqCjIwMCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MCi9QIDIyIDAgUgovSyBbMjAxIDAgUiAyMDUgMCBSIDIwOSAwIFIgMjEzIDAg
UiAyMTcgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9i
agoyMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyMSAwIFIK
L1BnIDEzIDAgUgovSyAyNz4+CmVuZG9iagoyMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvSDIKL1AgMjIgMCBSCi9QZyAxMyAwIFIKL0sgWzEgMjIyIDAgUl0+PgplbmRvYmoKMjI0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjMgMCBSCi9QZyAxMyAw
IFIKL0sgMjg+PgplbmRvYmoKMjIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1Ag
MjIgMCBSCi9LIDIyNCAwIFI+PgplbmRvYmoKMjI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0ZpZ3VyZQovUCAyMjUgMCBSCi9QZyAxMyAwIFIKL0sgMjk+PgplbmRvYmoKMjI4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjcgMCBSCi9QZyAxMyAwIFIK
L0sgMzA+PgplbmRvYmoKMjI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyMjcgMCBSCi9QZyAxMyAwIFIKL0sgMzE+PgplbmRvYmoKMjI3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0NhcHRpb24KL1AgMjI1IDAgUgovSyBbMjI4IDAgUiAyMjkgMCBSXT4+
CmVuZG9iagoyMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIyIDAg
UgovSyBbMjI2IDAgUiAyMjcgMCBSXT4+CmVuZG9iagoyMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvRmlndXJlCi9QIDIzMCAwIFIKL1BnIDEzIDAgUgovSyAzMj4+CmVuZG9iagoyMzMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzMiAwIFIKL1BnIDEz
IDAgUgovSyAzMz4+CmVuZG9iagoyMzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIzMiAwIFIKL1BnIDEzIDAgUgovSyAzND4+CmVuZG9iagoyMzIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlvbgovUCAyMzAgMCBSCi9LIFsyMzMgMCBSIDIzNCAw
IFJdPj4KZW5kb2JqCjIzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1Ag
MjIgMCBSCi9LIFsyMzEgMCBSIDIzMiAwIFJdPj4KZW5kb2JqCjIzNiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIDM1Pj4KZW5kb2Jq
CjIzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjM3IDAgUgov
UGcgMTMgMCBSCi9LIDM2Pj4KZW5kb2JqCjIzOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjM3IDAgUgovUGcgMTMgMCBSCi9LIDM3Pj4KZW5kb2JqCjIzNyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDIzNSAwIFIKL0sgWzIzOCAwIFIg
MjM5IDAgUl0+PgplbmRvYmoKMjM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3Vy
ZQovUCAyMiAwIFIKL0sgWzIzNiAwIFIgMjM3IDAgUl0+PgplbmRvYmoKMjQxIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDAgMCBSCi9QZyAxMyAwIFIKL0sgMzg+
PgplbmRvYmoKMjQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBSCi9L
IDI0MSAwIFI+PgplbmRvYmoKMjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyNDIgMCBSCi9QZyAxOCAwIFIKL0sgMjI+PgplbmRvYmoKMjQyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIyIDAgUgovUGcgMTggMCBSCi9LIFswIDI0MyAwIFJd
Pj4KZW5kb2JqCjI0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjQ0IDAgUgovUGcgMTggMCBSCi9LIDIzPj4KZW5kb2JqCjI0NiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQ0IDAgUgovUGcgMTggMCBSCi9LIDI0Pj4KZW5kb2Jq
CjI0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQ0IDAgUgov
UGcgMTggMCBSCi9LIDI1Pj4KZW5kb2JqCjI0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9QCi9QIDIyIDAgUgovSyBbMjQ1IDAgUiAyNDYgMCBSIDI0NyAwIFJdPj4KZW5kb2JqCjI1MSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUwIDAgUgovUGcgMTgg
MCBSCi9LIDI2Pj4KZW5kb2JqCjI1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAov
UCAyNDkgMCBSCi9QZyAxOCAwIFIKL0sgWzEgMjUxIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29w
ZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0KL0lEIChub2RlMDAwMDAyOTUpPj4KZW5kb2JqCjI1MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUyIDAgUgovUGcgMTggMCBSCi9LIDI3Pj4KZW5kb2Jq
CjI1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyNDkgMCBSCi9QZyAxOCAw
IFIKL0sgWzIgMjUzIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAw
MDAyOTcpPj4KZW5kb2JqCjI1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjU0IDAgUgovUGcgMTggMCBSCi9LIDI4Pj4KZW5kb2JqCjI1NCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyNDkgMCBSCi9QZyAxOCAwIFIKL0sgWzMgMjU1IDAgUl0K
L0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyOTkpPj4KZW5kb2JqCjI1
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjU2IDAgUgovUGcg
MTggMCBSCi9LIDI5Pj4KZW5kb2JqCjI1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
SAovUCAyNDkgMCBSCi9QZyAxOCAwIFIKL0sgWzQgMjU3IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9T
Y29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0KL0lEIChub2RlMDAwMDAzMDEpPj4KZW5kb2JqCjI1OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjU4IDAgUgovUGcgMTggMCBSCi9LIDMwPj4KZW5k
b2JqCjI1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyNDkgMCBSCi9QZyAx
OCAwIFIKL0sgWzUgMjU5IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2Rl
MDAwMDAzMDMpPj4KZW5kb2JqCjI2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjYwIDAgUgovUGcgMTggMCBSCi9LIDMxPj4KZW5kb2JqCjI2MCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyNDkgMCBSCi9QZyAxOCAwIFIKL0sgWzYgMjYxIDAg
Ul0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAzMDUpPj4KZW5kb2Jq
CjI0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyNDggMCBSCi9LIFsyNTAg
MCBSIDI1MiAwIFIgMjU0IDAgUiAyNTYgMCBSIDI1OCAwIFIgMjYwIDAgUl0+PgplbmRvYmoKMjY0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjMgMCBSCi9QZyAx
OCAwIFIKL0sgMzI+PgplbmRvYmoKMjYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDI2MiAwIFIKL0sgMjY0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAyOTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjI2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjY1IDAgUgovUGcgMTggMCBSCi9LIDMzPj4KZW5kb2JqCjI2NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAyNjIgMCBSCi9LIDI2NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDI2NyAwIFIKL1BnIDE4IDAgUgovSyAzND4+CmVuZG9iagoyNjcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjYyIDAgUgovSyAyNjggMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5OSldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjcwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjkgMCBSCi9QZyAxOCAwIFIKL0sg
MzU+PgplbmRvYmoKMjY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI2MiAw
IFIKL0sgMjcwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDEpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjI3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjcxIDAg
UgovUGcgMTggMCBSCi9LIDM2Pj4KZW5kb2JqCjI3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAyNjIgMCBSCi9LIDI3MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMzAzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagoyNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI3MyAwIFIKL1BnIDE4IDAgUgovSyAzNz4+CmVuZG9iagoyNzMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjYyIDAgUgovSyAyNzQgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwNSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjYyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RSCi9QIDI0OCAwIFIKL0sgWzI2MyAwIFIgMjY1IDAgUiAyNjcgMCBSIDI2
OSAwIFIgMjcxIDAgUiAyNzMgMCBSXT4+CmVuZG9iagoyNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3NiAwIFIKL1BnIDE4IDAgUgovSyAzOD4+CmVuZG9iagoy
NzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc1IDAgUgovSyAyNzcgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5NSldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzggMCBSCi9QZyAxOCAwIFIK
L0sgMzk+PgplbmRvYmoKMjc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3
NSAwIFIKL0sgMjc5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTcp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjI4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjgw
IDAgUgovUGcgMTggMCBSCi9LIDQwPj4KZW5kb2JqCjI4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAyNzUgMCBSCi9LIDI4MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMjk5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDI4MiAwIFIKL1BnIDE4IDAgUgovSyA0MT4+CmVuZG9iagoyODIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc1IDAgUgovSyAyODMgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwMSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjg1IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODQgMCBSCi9QZyAxOCAwIFIKL0sgNDI+Pgpl
bmRvYmoKMjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3NSAwIFIKL0sg
Mjg1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDMpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjg2IDAgUgovUGcg
MTggMCBSCi9LIDQzPj4KZW5kb2JqCjI4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAyNzUgMCBSCi9LIDI4NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMzA1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoyNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjQ4
IDAgUgovSyBbMjc2IDAgUiAyNzggMCBSIDI4MCAwIFIgMjgyIDAgUiAyODQgMCBSIDI4NiAwIFJd
Pj4KZW5kb2JqCjI5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
Mjg5IDAgUgovUGcgMTggMCBSCi9LIDQ0Pj4KZW5kb2JqCjI4OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyODggMCBSCi9LIDI5MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjk1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI5MSAwIFIKL1BnIDE4IDAgUgovSyA0NT4+CmVuZG9iagoyOTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjg4IDAgUgovSyAyOTIgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5NyldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjk0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTMgMCBSCi9QZyAxOCAwIFIKL0sgNDY+
PgplbmRvYmoKMjkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4OCAwIFIK
L0sgMjk0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTkpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjI5NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk1IDAgUgov
UGcgMTggMCBSCi9LIDQ3Pj4KZW5kb2JqCjI5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyODggMCBSCi9LIDI5NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMzAxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagoyOTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI5NyAwIFIKL1BnIDE4IDAgUgovSyA0OD4+CmVuZG9iagoyOTcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjg4IDAgUgovSyAyOTggMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwMyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzAwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTkgMCBSCi9QZyAxOCAwIFIKL0sgNDk+PgplbmRvYmoK
Mjk5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4OCAwIFIKL0sgMzAwIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDUpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4OCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyNDggMCBSCi9LIFsyODkgMCBSIDI5MSAw
IFIgMjkzIDAgUiAyOTUgMCBSIDI5NyAwIFIgMjk5IDAgUl0+PgplbmRvYmoKMzAzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDIgMCBSCi9QZyAxOCAwIFIKL0sg
NTA+PgplbmRvYmoKMzAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwMSAw
IFIKL0sgMzAzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTUpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjMwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA0IDAg
UgovUGcgMTggMCBSCi9LIDUxPj4KZW5kb2JqCjMwNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAzMDEgMCBSCi9LIDMwNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagozMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDMwNiAwIFIKL1BnIDE4IDAgUgovSyA1Mj4+CmVuZG9iagozMDYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAxIDAgUgovSyAzMDcgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzA5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDggMCBSCi9QZyAxOCAwIFIKL0sgNTM+PgplbmRv
YmoKMzA4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwMSAwIFIKL0sgMzA5
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDEpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxMSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzEwIDAgUgovUGcgMTgg
MCBSCi9LIDU0Pj4KZW5kb2JqCjMxMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAzMDEgMCBSCi9LIDMxMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MzAzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagozMTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDMxMiAwIFIKL1BnIDE4IDAgUgovSyA1NT4+CmVuZG9iagozMTIgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMzAxIDAgUgovSyAzMTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDMwNSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RSCi9QIDI0OCAwIFIKL0sgWzMwMiAwIFIgMzA0IDAgUiAzMDYgMCBSIDMwOCAwIFIgMzEw
IDAgUiAzMTIgMCBSXT4+CmVuZG9iagoyNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VGFibGUKL1AgMjIgMCBSCi9QZyAxOCAwIFIKL0sgWzI0OSAwIFIgNyAyNjIgMCBSIDI3NSAwIFIg
Mjg4IDAgUiAzMDEgMCBSXT4+CmVuZG9iagozMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTGJsCi9QIDMxNSAwIFIKL1BnIDE4IDAgUgovSyA1Nj4+CmVuZG9iagozMTcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxNSAwIFIKL1BnIDE4IDAgUgovSyA1
Nz4+CmVuZG9iagozMTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDMxNSAwIFIKL1BnIDE4IDAgUgovSyA1OD4+CmVuZG9iagozMTUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTEkKL1AgMzE0IDAgUgovSyBbMzE2IDAgUiAzMTcgMCBSIDMxOCAwIFJdPj4K
ZW5kb2JqCjMyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzE5IDAgUgov
UGcgMTggMCBSCi9LIDU5Pj4KZW5kb2JqCjMyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMzE5IDAgUgovUGcgMTggMCBSCi9LIDYwPj4KZW5kb2JqCjMyMiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzE5IDAgUgovUGcgMTggMCBS
Ci9LIDYxPj4KZW5kb2JqCjMxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAz
MTQgMCBSCi9LIFszMjAgMCBSIDMyMSAwIFIgMzIyIDAgUl0+PgplbmRvYmoKMzI0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzMjMgMCBSCi9QZyAxOCAwIFIKL0sgNjI+Pgpl
bmRvYmoKMzI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjMg
MCBSCi9QZyAxOCAwIFIKL0sgNjM+PgplbmRvYmoKMzI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMjMgMCBSCi9QZyAxOCAwIFIKL0sgNjQ+PgplbmRvYmoKMzIz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDMxNCAwIFIKL0sgWzMyNCAwIFIg
MzI1IDAgUiAzMjYgMCBSXT4+CmVuZG9iagozMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTGJsCi9QIDMyNyAwIFIKL1BnIDE4IDAgUgovSyA2NT4+CmVuZG9iagozMjkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNyAwIFIKL1BnIDE4IDAgUgovSyA2
Nj4+CmVuZG9iagozMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDMyNyAwIFIKL1BnIDE4IDAgUgovSyA2Nz4+CmVuZG9iagozMzEgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNyAwIFIKL1BnIDE4IDAgUgovSyA2OD4+CmVuZG9i
agozMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNyAwIFIK
L1BnIDE4IDAgUgovSyA2OT4+CmVuZG9iagozMjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTEkKL1AgMzE0IDAgUgovSyBbMzI4IDAgUiAzMjkgMCBSIDMzMCAwIFIgMzMxIDAgUiAzMzIg
MCBSXT4+CmVuZG9iagozMzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMz
MyAwIFIKL1BnIDE4IDAgUgovSyA3MD4+CmVuZG9iagozMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzMyAwIFIKL1BnIDE4IDAgUgovSyA3MT4+CmVuZG9iagoz
MzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzMyAwIFIKL1Bn
IDE4IDAgUgovSyA3Mj4+CmVuZG9iagozMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
TEkKL1AgMzE0IDAgUgovSyBbMzM0IDAgUiAzMzUgMCBSIDMzNiAwIFJdPj4KZW5kb2JqCjMxNCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDIyIDAgUgovSyBbMzE1IDAgUiAzMTkg
MCBSIDMyMyAwIFIgMzI3IDAgUiAzMzMgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmlu
ZyAvRGlzYz4+XT4+CmVuZG9iagozMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDMzNyAwIFIKL1BnIDE4IDAgUgovSyA3Mz4+CmVuZG9iagozMzcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjIgMCBSCi9QZyAxOCAwIFIKL0sgWzggMzM4IDAg
Ul0+PgplbmRvYmoKMzQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMzkgMCBSCi9QZyAxOCAwIFIKL0sgNzQ+PgplbmRvYmoKMzM5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBSCi9LIDM0MCAwIFI+PgplbmRvYmoKMzQ0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDMgMCBSCi9QZyAxOCAwIFIKL0sg
NzU+PgplbmRvYmoKMzQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0MiAw
IFIKL1BnIDE4IDAgUgovSyBbOSAzNDQgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1
bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQov
SUQgKG5vZGUwMDAwMDM5Nik+PgplbmRvYmoKMzQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzNDUgMCBSCi9QZyAxOCAwIFIKL0sgNzY+PgplbmRvYmoKMzQ1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0MiAwIFIKL1BnIDE4IDAgUgovSyBb
MTAgMzQ2IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAzOTgp
Pj4KZW5kb2JqCjM0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzQ3IDAgUgovUGcgMTggMCBSCi9LIDc3Pj4KZW5kb2JqCjM0NyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9USAovUCAzNDIgMCBSCi9QZyAxOCAwIFIKL0sgWzExIDM0OCAwIFJdCi9BIFs8
PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDAwKT4+CmVuZG9iagozNTAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0OSAwIFIKL1BnIDE4IDAg
UgovSyA3OD4+CmVuZG9iagozNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1Ag
MzQyIDAgUgovUGcgMTggMCBSCi9LIFsxMiAzNTAgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3Bl
IC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XQovSUQgKG5vZGUwMDAwMDQwMik+PgplbmRvYmoKMzUyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTEgMCBSCi9QZyAxOCAwIFIKL0sgNzk+PgplbmRvYmoK
MzUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0MiAwIFIKL1BnIDE4IDAg
UgovSyBbMTMgMzUyIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAw
MDA0MDQpPj4KZW5kb2JqCjM1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMzUzIDAgUgovUGcgMTggMCBSCi9LIDgwPj4KZW5kb2JqCjM1MyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAzNDIgMCBSCi9QZyAxOCAwIFIKL0sgWzE0IDM1NCAwIFJd
Ci9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDA2KT4+CmVuZG9iagoz
NTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1NSAwIFIKL1Bn
IDE4IDAgUgovSyA4MT4+CmVuZG9iagozNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgMzQyIDAgUgovUGcgMTggMCBSCi9LIFsxNSAzNTYgMCBSXQovQSBbPDwvTyAvVGFibGUK
L1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDQwOCk+PgplbmRvYmoKMzU4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgODI+Pgpl
bmRvYmoKMzU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0MiAwIFIKL1Bn
IDE4IDAgUgovSyBbMTYgMzU4IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChu
b2RlMDAwMDA0MTApPj4KZW5kb2JqCjM2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzU5IDAgUgovUGcgMTggMCBSCi9LIDgzPj4KZW5kb2JqCjM1OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAzNDIgMCBSCi9QZyAxOCAwIFIKL0sgWzE3IDM2
MCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDEyKT4+CmVu
ZG9iagozNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MSAw
IFIKL1BnIDE4IDAgUgovSyA4ND4+CmVuZG9iagozNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEgKL1AgMzQyIDAgUgovUGcgMTggMCBSCi9LIFsxOCAzNjIgMCBSXQovQSBbPDwvTyAv
VGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDQxNCk+PgplbmRvYmoKMzY0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNjMgMCBSCi9QZyAxOCAwIFIKL0sg
ODU+PgplbmRvYmoKMzYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0MiAw
IFIKL1BnIDE4IDAgUgovSyBbMTkgMzY0IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29s
dW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0K
L0lEIChub2RlMDAwMDA0MTYpPj4KZW5kb2JqCjM0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCAzNDEgMCBSCi9LIFszNDMgMCBSIDM0NSAwIFIgMzQ3IDAgUiAzNDkgMCBSIDM1
MSAwIFIgMzUzIDAgUiAzNTUgMCBSIDM1NyAwIFIgMzU5IDAgUiAzNjEgMCBSIDM2MyAwIFJdPj4K
ZW5kb2JqCjM2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY2
IDAgUgovUGcgMTggMCBSCi9LIDg2Pj4KZW5kb2JqCjM2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAzNjUgMCBSCi9LIDM2NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMzk2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDM2OCAwIFIKL1BnIDE4IDAgUgovSyA4Nz4+CmVuZG9iagozNjggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzY1IDAgUgovSyAzNjkgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDM5OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzcxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzAgMCBSCi9QZyAxOCAwIFIKL0sgODg+Pgpl
bmRvYmoKMzcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM2NSAwIFIKL0sg
MzcxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDApXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM3
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzcyIDAgUgovUGcg
MTggMCBSCi9LIDg5Pj4KZW5kb2JqCjM3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzNjUgMCBSCi9LIDM3MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwNDAyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM3NCAwIFIKL1BnIDE4IDAgUgovSyA5MD4+CmVuZG9iagozNzQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzY1IDAgUgovSyAzNzUgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDQwNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNzYgMCBSCi9QZyAxOCAwIFIKL0sgOTE+PgplbmRvYmoKMzc2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM2NSAwIFIKL0sgMzc3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDYpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM3OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzc4IDAgUgovUGcgMTggMCBSCi9L
IDkyPj4KZW5kb2JqCjM3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNjUg
MCBSCi9LIDM3OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA4KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4MCAw
IFIKL1BnIDE4IDAgUgovSyA5Mz4+CmVuZG9iagozODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzY1IDAgUgovSyAzODEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQxMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzODIgMCBSCi9QZyAxOCAwIFIKL0sgOTQ+PgplbmRvYmoKMzgyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM2NSAwIFIKL0sgMzgzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM4NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzg0IDAgUgovUGcgMTggMCBSCi9LIDk1Pj4KZW5k
b2JqCjM4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNjUgMCBSCi9LIDM4
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozODcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4NiAwIFIKL1BnIDE4
IDAgUgovSyA5Nj4+CmVuZG9iagozODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzY1IDAgUgovSyAzODcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQxNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM0MSAw
IFIKL0sgWzM2NiAwIFIgMzY4IDAgUiAzNzAgMCBSIDM3MiAwIFIgMzc0IDAgUiAzNzYgMCBSIDM3
OCAwIFIgMzgwIDAgUiAzODIgMCBSIDM4NCAwIFIgMzg2IDAgUl0+PgplbmRvYmoKMzkwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzODkgMCBSCi9QZyAxOCAwIFIK
L0sgOTc+PgplbmRvYmoKMzg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM4
OCAwIFIKL0sgMzkwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzOTYp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjM5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzkx
IDAgUgovUGcgMTggMCBSCi9LIDk4Pj4KZW5kb2JqCjM5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAzODggMCBSCi9LIDM5MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMzk4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagozOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDM5MyAwIFIKL1BnIDE4IDAgUgovSyA5OT4+CmVuZG9iagozOTMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzg4IDAgUgovSyAzOTQgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzk2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzOTUgMCBSCi9QZyAxOCAwIFIKL0sgMTAwPj4K
ZW5kb2JqCjM5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzODggMCBSCi9L
IDM5NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDAyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoz
OTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5NyAwIFIKL1Bn
IDE4IDAgUgovSyAxMDE+PgplbmRvYmoKMzk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDM4OCAwIFIKL0sgMzk4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDA0MDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjQwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMzk5IDAgUgovUGcgMTggMCBSCi9LIDEwMj4+CmVuZG9iagozOTkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzg4IDAgUgovSyA0MDAgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDAyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0MDEgMCBSCi9QZyAxOCAwIFIKL0sgMTAzPj4KZW5kb2Jq
CjQwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzODggMCBSCi9LIDQwMiAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA4KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MDQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwMyAwIFIKL1BnIDE4IDAg
UgovSyAxMDQ+PgplbmRvYmoKNDAzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDM4OCAwIFIKL0sgNDA0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0
MTApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjQwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NDA1IDAgUgovUGcgMTggMCBSCi9LIDEwNT4+CmVuZG9iago0MDUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMzg4IDAgUgovSyA0MDYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDQxMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDA4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA0MDcgMCBSCi9QZyAxOCAwIFIKL0sgMTA2Pj4KZW5kb2JqCjQwNyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzODggMCBSCi9LIDQwOCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MTAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwOSAwIFIKL1BnIDE4IDAgUgovSyAx
MDc+PgplbmRvYmoKNDA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM4OCAw
IFIKL0sgNDEwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTYpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjM4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzNDEgMCBSCi9LIFsz
ODkgMCBSIDM5MSAwIFIgMzkzIDAgUiAzOTUgMCBSIDM5NyAwIFIgMzk5IDAgUiA0MDEgMCBSIDQw
MyAwIFIgNDA1IDAgUiA0MDcgMCBSIDQwOSAwIFJdPj4KZW5kb2JqCjQxMyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDEyIDAgUgovUGcgMTggMCBSCi9LIDEwOD4+
CmVuZG9iago0MTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDExIDAgUgov
SyA0MTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDM5NildPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
NDE1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MTQgMCBSCi9Q
ZyAxOCAwIFIKL0sgMTA5Pj4KZW5kb2JqCjQxNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA0MTEgMCBSCi9LIDQxNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMzk4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago0MTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDQxNiAwIFIKL1BnIDE4IDAgUgovSyAxMTA+PgplbmRvYmoKNDE2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQxMSAwIFIKL0sgNDE3IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxOSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDE4IDAgUgovUGcgMTggMCBSCi9LIDExMT4+CmVuZG9i
ago0MTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDExIDAgUgovSyA0MTkg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwMildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDIxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MjAgMCBSCi9QZyAxOCAw
IFIKL0sgMTEyPj4KZW5kb2JqCjQyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA0MTEgMCBSCi9LIDQyMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
NDA0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago0MjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDQyMiAwIFIKL1BnIDE4IDAgUgovSyAxMTM+PgplbmRvYmoKNDIyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQxMSAwIFIKL0sgNDIzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0MDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDI0IDAgUgovUGcgMTggMCBSCi9LIDExND4+CmVuZG9iago0MjQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDExIDAgUgovSyA0MjUgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwOCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDI3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MjYgMCBSCi9QZyAxOCAwIFIKL0sg
MTE1Pj4KZW5kb2JqCjQyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MTEg
MCBSCi9LIDQyNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDEwKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago0MjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyOCAw
IFIKL1BnIDE4IDAgUgovSyAxMTY+PgplbmRvYmoKNDI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDQxMSAwIFIKL0sgNDI5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDA0MTIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjQzMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNDMwIDAgUgovUGcgMTggMCBSCi9LIDExNz4+CmVuZG9iago0MzAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDExIDAgUgovSyA0MzEgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDMzIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MzIgMCBSCi9QZyAxOCAwIFIKL0sgMTE4Pj4K
ZW5kb2JqCjQzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MTEgMCBSCi9L
IDQzMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0
MTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzQxIDAgUgovSyBbNDEyIDAg
UiA0MTQgMCBSIDQxNiAwIFIgNDE4IDAgUiA0MjAgMCBSIDQyMiAwIFIgNDI0IDAgUiA0MjYgMCBS
IDQyOCAwIFIgNDMwIDAgUiA0MzIgMCBSXT4+CmVuZG9iago0MzYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQzNSAwIFIKL1BnIDE4IDAgUgovSyAxMTk+PgplbmRv
YmoKNDM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQzNCAwIFIKL0sgNDM2
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzOTYpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQzOCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDM3IDAgUgovUGcgMTgg
MCBSCi9LIDEyMD4+CmVuZG9iago0MzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDM0IDAgUgovSyA0MzggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDM5OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNDQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA0MzkgMCBSCi9QZyAxOCAwIFIKL0sgMTIxPj4KZW5kb2JqCjQzOSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA0MzQgMCBSCi9LIDQ0MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwNDAwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDQ0MSAwIFIKL1BnIDE4IDAgUgovSyAxMjI+PgplbmRvYmoKNDQx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQzNCAwIFIKL0sgNDQyIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDIpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ0NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDQzIDAgUgovUGcgMTggMCBSCi9L
IDEyMz4+CmVuZG9iago0NDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDM0
IDAgUgovSyA0NDQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwNCld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKNDQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NDUg
MCBSCi9QZyAxOCAwIFIKL0sgMTI0Pj4KZW5kb2JqCjQ0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA0MzQgMCBSCi9LIDQ0NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwNDA2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDQ0NyAwIFIKL1BnIDE4IDAgUgovSyAxMjU+PgplbmRvYmoKNDQ3IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQzNCAwIFIKL0sgNDQ4IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ1MCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDQ5IDAgUgovUGcgMTggMCBSCi9LIDEyNj4+
CmVuZG9iago0NDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDM0IDAgUgov
SyA0NTAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxMCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
NDUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NTEgMCBSCi9Q
ZyAxOCAwIFIKL0sgMTI3Pj4KZW5kb2JqCjQ1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA0MzQgMCBSCi9LIDQ1MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwNDEyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago0NTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDQ1MyAwIFIKL1BnIDE4IDAgUgovSyAxMjg+PgplbmRvYmoKNDUzIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQzNCAwIFIKL0sgNDU0IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ1NiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDU1IDAgUgovUGcgMTggMCBSCi9LIDEyOT4+CmVuZG9i
ago0NTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDM0IDAgUgovSyA0NTYg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDM0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM0MSAwIFIKL0sgWzQzNSAwIFIgNDM3
IDAgUiA0MzkgMCBSIDQ0MSAwIFIgNDQzIDAgUiA0NDUgMCBSIDQ0NyAwIFIgNDQ5IDAgUiA0NTEg
MCBSIDQ1MyAwIFIgNDU1IDAgUl0+PgplbmRvYmoKNDU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA0NTggMCBSCi9QZyAxOCAwIFIKL0sgMTMwPj4KZW5kb2JqCjQ1
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NTcgMCBSCi9LIDQ1OSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzk2KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NjEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2MCAwIFIKL1BnIDE4IDAgUgov
SyAxMzE+PgplbmRvYmoKNDYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ1
NyAwIFIKL0sgNDYxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzOTgp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjQ2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDYy
IDAgUgovUGcgMTggMCBSCi9LIDEzMj4+CmVuZG9iago0NjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgNDU3IDAgUgovSyA0NjMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDQwMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA0NjQgMCBSCi9QZyAxOCAwIFIKL0sgMTMzPj4KZW5kb2JqCjQ2NCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NTcgMCBSCi9LIDQ2NSAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDAyKV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NjcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2NiAwIFIKL1BnIDE4IDAgUgovSyAxMzQ+
PgplbmRvYmoKNDY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ1NyAwIFIK
L0sgNDY3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDQpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjQ2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDY4IDAgUgov
UGcgMTggMCBSCi9LIDEzNT4+CmVuZG9iago0NjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgNDU3IDAgUgovSyA0NjkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDQwNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKNDcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA0NzAgMCBSCi9QZyAxOCAwIFIKL0sgMTM2Pj4KZW5kb2JqCjQ3MCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NTcgMCBSCi9LIDQ3MSAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NzMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ3MiAwIFIKL1BnIDE4IDAgUgovSyAxMzc+PgplbmRv
YmoKNDcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ1NyAwIFIKL0sgNDcz
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTApXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ3NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDc0IDAgUgovUGcgMTgg
MCBSCi9LIDEzOD4+CmVuZG9iago0NzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDU3IDAgUgovSyA0NzUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQxMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNDc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA0NzYgMCBSCi9QZyAxOCAwIFIKL0sgMTM5Pj4KZW5kb2JqCjQ3NiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA0NTcgMCBSCi9LIDQ3NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDQ3OCAwIFIKL1BnIDE4IDAgUgovSyAxNDA+PgplbmRvYmoKNDc4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ1NyAwIFIKL0sgNDc5IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTYpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ1NyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzNDEgMCBSCi9LIFs0NTggMCBSIDQ2MCAwIFIg
NDYyIDAgUiA0NjQgMCBSIDQ2NiAwIFIgNDY4IDAgUiA0NzAgMCBSIDQ3MiAwIFIgNDc0IDAgUiA0
NzYgMCBSIDQ3OCAwIFJdPj4KZW5kb2JqCjQ4MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNDgxIDAgUgovUGcgMTggMCBSCi9LIDE0MT4+CmVuZG9iago0ODEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDgwIDAgUgovSyA0ODIgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDM5NildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDg0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0ODMgMCBSCi9QZyAxOCAwIFIKL0sgMTQy
Pj4KZW5kb2JqCjQ4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0ODAgMCBS
Ci9LIDQ4NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzk4KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago0ODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ4NSAwIFIK
L1BnIDE4IDAgUgovSyAxNDM+PgplbmRvYmoKNDg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDQ4MCAwIFIKL0sgNDg2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDA0MDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjQ4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNDg3IDAgUgovUGcgMTggMCBSCi9LIDE0ND4+CmVuZG9iago0ODcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDgwIDAgUgovSyA0ODggMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDkwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0ODkgMCBSCi9QZyAxOCAwIFIKL0sgMTQ1Pj4KZW5k
b2JqCjQ4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0ODAgMCBSCi9LIDQ5
MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA0KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5MSAwIFIKL1BnIDE4
IDAgUgovSyAxNDY+PgplbmRvYmoKNDkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDQ4MCAwIFIKL0sgNDkyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDA0MDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjQ5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgNDkzIDAgUgovUGcgMTggMCBSCi9LIDE0Nz4+CmVuZG9iago0OTMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgNDgwIDAgUgovSyA0OTQgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDQwOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA0OTUgMCBSCi9QZyAxOCAwIFIKL0sgMTQ4Pj4KZW5kb2JqCjQ5
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0ODAgMCBSCi9LIDQ5NiAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDEwKV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5NyAwIFIKL1BnIDE4IDAgUgov
SyAxNDk+PgplbmRvYmoKNDk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ4
MCAwIFIKL0sgNDk4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTIp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjUwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDk5
IDAgUgovUGcgMTggMCBSCi9LIDE1MD4+CmVuZG9iago0OTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgNDgwIDAgUgovSyA1MDAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDQxNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA1MDEgMCBSCi9QZyAxOCAwIFIKL0sgMTUxPj4KZW5kb2JqCjUwMSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0ODAgMCBSCi9LIDUwMiAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0ODAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzQxIDAgUgovSyBbNDgxIDAgUiA0ODMgMCBSIDQ4NSAw
IFIgNDg3IDAgUiA0ODkgMCBSIDQ5MSAwIFIgNDkzIDAgUiA0OTUgMCBSIDQ5NyAwIFIgNDk5IDAg
UiA1MDEgMCBSXT4+CmVuZG9iagozNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVGFi
bGUKL1AgMjIgMCBSCi9QZyAxOCAwIFIKL0sgWzM0MiAwIFIgMjAgMzY1IDAgUiAzODggMCBSIDQx
MSAwIFIgNDM0IDAgUiA0NTcgMCBSIDQ4MCAwIFJdPj4KZW5kb2JqCjUwNCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTAzIDAgUgovUGcgMTggMCBSCi9LIDE1Mj4+
CmVuZG9iago1MDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjIgMCBSCi9Q
ZyAxOCAwIFIKL0sgWzIxIDUwNCAwIFJdPj4KZW5kb2JqCjUwNiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTA1IDAgUgovUGcgMTggMCBSCi9LIDE1Mz4+CmVuZG9i
ago1MDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMiAwIFIKL0sgNTA2IDAg
Uj4+CmVuZG9iago1MDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDUwNyAwIFIKL1BnIDE4IDAgUgovSyAxNTQ+PgplbmRvYmoKNTA5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MDcgMCBSCi9QZyAxOCAwIFIKL0sgMTU1Pj4KZW5k
b2JqCjUwNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyBbNTA4
IDAgUiA1MDkgMCBSXT4+CmVuZG9iago1MTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDUxMCAwIFIKL1BnIDE4IDAgUgovSyAxNTY+PgplbmRvYmoKNTEwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBSCi9LIDUxMSAwIFI+PgplbmRvYmoK
NTEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MTIgMCBSCi9Q
ZyAxOCAwIFIKL0sgMTU3Pj4KZW5kb2JqCjUxMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9QCi9QIDIyIDAgUgovSyA1MTMgMCBSPj4KZW5kb2JqCjIyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0RvY3VtZW50Ci9MYW5nIChlbikKL1AgMjEgMCBSCi9LIFsyMyAwIFIgMjUgMCBS
IDI3IDAgUiAyOSAwIFIgNDIgMCBSIDQ1IDAgUiA0NyAwIFIgNDggMCBSIDUwIDAgUiAxNTcgMCBS
IDE1OSAwIFIgMTYxIDAgUiAxNjMgMCBSIDE2NCAwIFIgMTY1IDAgUiAxNjcgMCBSIDE2OCAwIFIg
MTY5IDAgUiAxNzEgMCBSIDE3MiAwIFIgMTczIDAgUiAxNzUgMCBSIDE3NiAwIFIgMTc3IDAgUiAx
NzkgMCBSIDE4MCAwIFIgMTgxIDAgUiAxOTggMCBSIDIwMCAwIFIgMjIxIDAgUiAyMjMgMCBSIDIy
NSAwIFIgMjMwIDAgUiAyMzUgMCBSIDI0MCAwIFIgMjQyIDAgUiAyNDQgMCBSIDI0OCAwIFIgMzE0
IDAgUiAzMzcgMCBSIDMzOSAwIFIgMzQxIDAgUiA1MDMgMCBSIDUwNSAwIFIgNTA3IDAgUiA1MTAg
MCBSIDUxMiAwIFJdPj4KZW5kb2JqCjUxNCAwIG9iagpbNDggMCBSIDUyIDAgUiA1NCAwIFIgNTYg
MCBSIDU5IDAgUiA4MyAwIFIgNTAgMCBSIDI0IDAgUiAyNiAwIFIgMjggMCBSIDMxIDAgUiAzMiAw
IFIgMzMgMCBSIDM1IDAgUiAzNiAwIFIgMzcgMCBSIDM4IDAgUiAzOSAwIFIgNDAgMCBSIDQxIDAg
UiA0MyAwIFIgNDQgMCBSIDQ2IDAgUiA0NyAwIFIgNDkgMCBSIDUzIDAgUiA1NSAwIFIgNTcgMCBS
IDYwIDAgUiA2MyAwIFIgNjUgMCBSIDY3IDAgUiA3MCAwIFIgNzIgMCBSIDc0IDAgUiA3NyAwIFIg
NzkgMCBSIDgxIDAgUiA4NCAwIFJdCmVuZG9iago1MTUgMCBvYmoKWzEwNyAwIFIgMTQ4IDAgUiA1
MCAwIFIgMTU3IDAgUiA4NyAwIFIgODkgMCBSIDkxIDAgUiA5NCAwIFIgOTYgMCBSIDk4IDAgUiAx
MDEgMCBSIDEwMyAwIFIgMTA1IDAgUiAxMDggMCBSIDExMSAwIFIgMTEzIDAgUiAxMTUgMCBSIDEx
NiAwIFIgMTE3IDAgUiAxMTggMCBSIDEyMSAwIFIgMTIzIDAgUiAxMjUgMCBSIDEyOCAwIFIgMTMw
IDAgUiAxMzIgMCBSIDEzNSAwIFIgMTM3IDAgUiAxMzkgMCBSIDE0MiAwIFIgMTQ0IDAgUiAxNDYg
MCBSIDE0OSAwIFIgMTUyIDAgUiAxNTQgMCBSIDE1NiAwIFIgMTU4IDAgUiAxNjAgMCBSIDE2MiAw
IFIgMTYzIDAgUiAxNjQgMCBSIDE2NiAwIFIgMTY3IDAgUiAxNjggMCBSIDE3MCAwIFIgMTcxIDAg
UiAxNzIgMCBSIDE3NCAwIFIgMTc1IDAgUiAxNzYgMCBSIDE3OCAwIFIgMTc5IDAgUiAxODAgMCBS
IDE4MyAwIFIgMTg0IDAgUiAxODUgMCBSXQplbmRvYmoKNTE2IDAgb2JqClsxOTggMCBSIDIyMSAw
IFIgMTg3IDAgUiAxODggMCBSIDE4OSAwIFIgMTkxIDAgUiAxOTIgMCBSIDE5MyAwIFIgMTk1IDAg
UiAxOTYgMCBSIDE5NyAwIFIgMTk5IDAgUiAyMDIgMCBSIDIwMyAwIFIgMjA0IDAgUiAyMDYgMCBS
IDIwNyAwIFIgMjA4IDAgUiAyMTAgMCBSIDIxMSAwIFIgMjEyIDAgUiAyMTQgMCBSIDIxNSAwIFIg
MjE2IDAgUiAyMTggMCBSIDIxOSAwIFIgMjIwIDAgUiAyMjIgMCBSIDIyNCAwIFIgMjI2IDAgUiAy
MjggMCBSIDIyOSAwIFIgMjMxIDAgUiAyMzMgMCBSIDIzNCAwIFIgMjM2IDAgUiAyMzggMCBSIDIz
OSAwIFIgMjQxIDAgUl0KZW5kb2JqCjUxNyAwIG9iagpbMjQyIDAgUiAyNTAgMCBSIDI1MiAwIFIg
MjU0IDAgUiAyNTYgMCBSIDI1OCAwIFIgMjYwIDAgUiAyNDggMCBSIDMzNyAwIFIgMzQzIDAgUiAz
NDUgMCBSIDM0NyAwIFIgMzQ5IDAgUiAzNTEgMCBSIDM1MyAwIFIgMzU1IDAgUiAzNTcgMCBSIDM1
OSAwIFIgMzYxIDAgUiAzNjMgMCBSIDM0MSAwIFIgNTAzIDAgUiAyNDMgMCBSIDI0NSAwIFIgMjQ2
IDAgUiAyNDcgMCBSIDI1MSAwIFIgMjUzIDAgUiAyNTUgMCBSIDI1NyAwIFIgMjU5IDAgUiAyNjEg
MCBSIDI2NCAwIFIgMjY2IDAgUiAyNjggMCBSIDI3MCAwIFIgMjcyIDAgUiAyNzQgMCBSIDI3NyAw
IFIgMjc5IDAgUiAyODEgMCBSIDI4MyAwIFIgMjg1IDAgUiAyODcgMCBSIDI5MCAwIFIgMjkyIDAg
UiAyOTQgMCBSIDI5NiAwIFIgMjk4IDAgUiAzMDAgMCBSIDMwMyAwIFIgMzA1IDAgUiAzMDcgMCBS
IDMwOSAwIFIgMzExIDAgUiAzMTMgMCBSIDMxNiAwIFIgMzE3IDAgUiAzMTggMCBSIDMyMCAwIFIg
MzIxIDAgUiAzMjIgMCBSIDMyNCAwIFIgMzI1IDAgUiAzMjYgMCBSIDMyOCAwIFIgMzI5IDAgUiAz
MzAgMCBSIDMzMSAwIFIgMzMyIDAgUiAzMzQgMCBSIDMzNSAwIFIgMzM2IDAgUiAzMzggMCBSIDM0
MCAwIFIgMzQ0IDAgUiAzNDYgMCBSIDM0OCAwIFIgMzUwIDAgUiAzNTIgMCBSIDM1NCAwIFIgMzU2
IDAgUiAzNTggMCBSIDM2MCAwIFIgMzYyIDAgUiAzNjQgMCBSIDM2NyAwIFIgMzY5IDAgUiAzNzEg
MCBSIDM3MyAwIFIgMzc1IDAgUiAzNzcgMCBSIDM3OSAwIFIgMzgxIDAgUiAzODMgMCBSIDM4NSAw
IFIgMzg3IDAgUiAzOTAgMCBSIDM5MiAwIFIgMzk0IDAgUiAzOTYgMCBSIDM5OCAwIFIgNDAwIDAg
UiA0MDIgMCBSIDQwNCAwIFIgNDA2IDAgUiA0MDggMCBSIDQxMCAwIFIgNDEzIDAgUiA0MTUgMCBS
IDQxNyAwIFIgNDE5IDAgUiA0MjEgMCBSIDQyMyAwIFIgNDI1IDAgUiA0MjcgMCBSIDQyOSAwIFIg
NDMxIDAgUiA0MzMgMCBSIDQzNiAwIFIgNDM4IDAgUiA0NDAgMCBSIDQ0MiAwIFIgNDQ0IDAgUiA0
NDYgMCBSIDQ0OCAwIFIgNDUwIDAgUiA0NTIgMCBSIDQ1NCAwIFIgNDU2IDAgUiA0NTkgMCBSIDQ2
MSAwIFIgNDYzIDAgUiA0NjUgMCBSIDQ2NyAwIFIgNDY5IDAgUiA0NzEgMCBSIDQ3MyAwIFIgNDc1
IDAgUiA0NzcgMCBSIDQ3OSAwIFIgNDgyIDAgUiA0ODQgMCBSIDQ4NiAwIFIgNDg4IDAgUiA0OTAg
MCBSIDQ5MiAwIFIgNDk0IDAgUiA0OTYgMCBSIDQ5OCAwIFIgNTAwIDAgUiA1MDIgMCBSIDUwNCAw
IFIgNTA2IDAgUiA1MDggMCBSIDUwOSAwIFIgNTExIDAgUiA1MTMgMCBSXQplbmRvYmoKNTE4IDAg
b2JqCjw8L1R5cGUgL1BhcmVudFRyZWUKL051bXMgWzAgNTE0IDAgUiAxIDUxNSAwIFIgMiA1MTYg
MCBSIDMgNTE3IDAgUl0+PgplbmRvYmoKNTE5IDAgb2JqCjw8L0xpbWl0cyBbKG5vZGUwMDAwMDA0
MikgKG5vZGUwMDAwMDQxNildCi9OYW1lcyBbKG5vZGUwMDAwMDA0MikgNTIgMCBSIChub2RlMDAw
MDAwNDQpIDU0IDAgUiAobm9kZTAwMDAwMDQ2KSA1NiAwIFIgKG5vZGUwMDAwMDI5NSkgMjUwIDAg
UiAobm9kZTAwMDAwMjk3KSAyNTIgMCBSIChub2RlMDAwMDAyOTkpIDI1NCAwIFIgKG5vZGUwMDAw
MDMwMSkgMjU2IDAgUiAobm9kZTAwMDAwMzAzKSAyNTggMCBSIChub2RlMDAwMDAzMDUpIDI2MCAw
IFIgKG5vZGUwMDAwMDM5NikgMzQzIDAgUiAobm9kZTAwMDAwMzk4KSAzNDUgMCBSIChub2RlMDAw
MDA0MDApIDM0NyAwIFIgKG5vZGUwMDAwMDQwMikgMzQ5IDAgUiAobm9kZTAwMDAwNDA0KSAzNTEg
MCBSIChub2RlMDAwMDA0MDYpIDM1MyAwIFIgKG5vZGUwMDAwMDQwOCkgMzU1IDAgUiAobm9kZTAw
MDAwNDEwKSAzNTcgMCBSIChub2RlMDAwMDA0MTIpIDM1OSAwIFIgKG5vZGUwMDAwMDQxNCkgMzYx
IDAgUiAobm9kZTAwMDAwNDE2KSAzNjMgMCBSXT4+CmVuZG9iago1MjAgMCBvYmoKPDwvS2lkcyBb
NTE5IDAgUl0+PgplbmRvYmoKMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0VHJlZVJvb3QKL0sgMjIg
MCBSCi9QYXJlbnRUcmVlTmV4dEtleSA0Ci9QYXJlbnRUcmVlIDUxOCAwIFIKL0lEVHJlZSA1MjAg
MCBSPj4KZW5kb2JqCjUyMSAwIG9iago8PC9UeXBlIC9DYXRhbG9nCi9QYWdlcyAyMCAwIFIKL01h
cmtJbmZvIDw8L1R5cGUgL01hcmtJbmZvCi9NYXJrZWQgdHJ1ZT4+Ci9TdHJ1Y3RUcmVlUm9vdCAy
MSAwIFIKL1ZpZXdlclByZWZlcmVuY2VzIDw8L1R5cGUgL1ZpZXdlclByZWZlcmVuY2VzCi9EaXNw
bGF5RG9jVGl0bGUgdHJ1ZT4+Ci9MYW5nIChlbik+PgplbmRvYmoKNTIyIDAgb2JqCjw8L0xlbmd0
aDEgNDU1NDAKL0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAxMTUyND4+IHN0cmVhbQp4nO29
CXRUVdY/us/Z59yppluVqkoqU1UlVEIIkJCQQCBIicxBRKRppmCYwiBDJKBiQELbztJAIxAQZWxE
RIyBTwWDosZuZWigJdqIiDbQ2naJfD5UDMnJ/39vJYh+3ev73lr/995ab9Vvp+49dYdzz9n7nD3d
WzdAAMAO1YBQdtsdOXlzplorAchTADB6ypxJFT3PWp4AIBEA2D7lngWBm/Z3UwB4MQAdVV4xfc54
etdlALoSAHZPn1RZATLIAGAcb50+e1H5QbE9AlC4EaDzwzOmTZracdawYgAyAQAKZ8yYNsn+UlIA
gPT83/V3mDFnwX2zLwcOAkzpADD8jdnzpkwq/9uEgwCOngCZk+dMuq/C953UBQCuAkBg7qQ500K7
b34AAI06RcW8ygWtZ2AcAEkw9lfMn1axeNLWLwDklQDycwBAQQHa2goIBCCuFodDNtwHVqCgQxiM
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
fVAvfw/1Uh3US8egnJ+NrqUsqOfvwGq+EDRpKdQbdSofGHcQ/nvwchjDD8Bu9oa5nsDnwBisgkyz
XAe76RtGVAbAR0bLymjYZWznS6PnmXz6Fnazd2AWfgBJvA428x7gl6fCYJ4Fft4DfGynodt+gsHL
/0nbYoghhhhiiCGGGGKIIYYYYoghhhhiiCGGGGKIIYYYYoghhhhiiCGGGGKIIYYYYoghhhhiiCGG
GGKIIYYY/t9C7PcOMcQQQwwxxBBDDDHEEEMMMcQQQwwxxBBDDDHEEEMMMcQQQzsk431slyDbeI/e
/wIpgyBcCmVuZHN0cmVhbQplbmRvYmoKNTIzIDAgb2JqCjw8L1R5cGUgL0ZvbnREZXNjcmlwdG9y
Ci9Gb250TmFtZSAvQUFBQUFBK0RlamFWdVNhbnMtQm9sZAovRmxhZ3MgNAovQXNjZW50IDkyOC4y
MjI2NgovRGVzY2VudCAtMjM1LjgzOTg0Ci9TdGVtViA5MS43OTY4NzUKL0NhcEhlaWdodCAzNTgu
Mzk4NDQKL0l0YWxpY0FuZ2xlIDAKL0ZvbnRCQm94IFstMTA2OS4zMzU5NCAtNDE1LjAzOTA2IDE5
NzUuMDk3NyAxMTc1LjI5Mjk3XQovRm9udEZpbGUyIDUyMiAwIFI+PgplbmRvYmoKNTI0IDAgb2Jq
Cjw8L1R5cGUgL0ZvbnQKL0ZvbnREZXNjcmlwdG9yIDUyMyAwIFIKL0Jhc2VGb250IC9BQUFBQUEr
RGVqYVZ1U2Fucy1Cb2xkCi9TdWJ0eXBlIC9DSURGb250VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVu
dGl0eQovQ0lEU3lzdGVtSW5mbyA8PC9SZWdpc3RyeSAoQWRvYmUpCi9PcmRlcmluZyAoSWRlbnRp
dHkpCi9TdXBwbGVtZW50IDA+PgovVyBbMCBbNjAwLjA5NzY2IDAgMCAzNDguMTQ0NTNdIDggWzEw
MDEuOTUzMTMgMCAwIDQ1Ny4wMzEyNSA0NTcuMDMxMjUgMCA4MzcuODkwNjMgMzc5Ljg4MjgxIDQx
NS4wMzkwNiAzNzkuODgyODEgMzY1LjIzNDM4XSAxOSAyNyA2OTUuODAwNzggMzQgWzU4MC4wNzgx
MyAwIDc3My45MjU3OCA3NjIuMjA3MDMgNzMzLjg4NjcyIDgzMC4wNzgxMyA2ODMuMTA1NDcgNjgz
LjEwNTQ3IDgyMC44MDA3OCAwIDM3Mi4wNzAzMSAwIDc3NC45MDIzNCA2MzcuMjA3MDMgOTk1LjEx
NzE5IDgzNi45MTQwNiA4NTAuMDk3NjYgNzMyLjkxMDE2IDg1MC4wOTc2NiA3NzAuMDE5NTMgNzIw
LjIxNDg0IDY4Mi4xMjg5MSA4MTIuMDExNzIgNzczLjkyNTc4IDExMDMuMDI3MzRdIDY4IFs2NzQu
ODA0NjkgNzE1LjgyMDMxIDU5Mi43NzM0NCA3MTUuODIwMzEgNjc4LjIyMjY2IDQzNS4wNTg1OSA3
MTUuODIwMzEgNzExLjkxNDA2IDM0Mi43NzM0NCAwIDY2NS4wMzkwNiAzNDIuNzczNDQgMTA0MS45
OTIxOSA3MTEuOTE0MDYgNjg3LjAxMTcyIDcxNS44MjAzMSAwIDQ5My4xNjQwNiA1OTUuMjE0ODQg
NDc4LjAyNzM0IDcxMS45MTQwNiA2NTEuODU1NDcgOTIzLjgyODEzIDY0NS4wMTk1MyA2NTEuODU1
NDcgNTgyLjAzMTI1XSA5NyAzMjI5IDgzNy44OTA2MyA1MDM3IFs4MTAuMDU4NTkgNzQxLjIxMDk0
IDc0MS4yMTA5NF1dCi9EVyAwPj4KZW5kb2JqCjUyNSAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVj
b2RlCi9MZW5ndGggMzQxPj4gc3RyZWFtCnicXZJNj4MgEIbv/AqO20MjoPYjMSZWa+JhP7Juf4CF
0TVZkSA99N9vYNw22QMkz/DOzAtDVDZVo0dHow87yxYc7UetLCzzzUqgVxhGTbigapRupbDLqTMk
KpuqvS8Opkb3M8kySqNPGMbF2Tt9KdR8hQ2J3q0CO+qBvlzKdkOi9mbMD0ygHWUkz6mCnkTla2fe
ugloFNK2jQLtRnffXsr2qfi6G6AiMEc3clawmE6C7fQAJGOMsZxmdV3XOQGt/p3vMevay+/OBnWc
04wxwfJAB6Q0ED8Fig+BhECqkcpAyTHQjgfanz2VxyqnmRBcBAdrr8Nf56dRLM+wksAu7ByIr0ZO
2CxBKrAnxyAq4zWIygSVCdbcoTJBZYpX3aEyTTFYoXORk4zHhSceF7V/whNj6wXQsn9NP/XHqOTN
WtAufI0wHj+YUcPj95jZ+Cy/fgFD9qqSCmVuZHN0cmVhbQplbmRvYmoKNCAwIG9iago8PC9UeXBl
IC9Gb250Ci9TdWJ0eXBlIC9UeXBlMAovQmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQK
L0VuY29kaW5nIC9JZGVudGl0eS1ICi9EZXNjZW5kYW50Rm9udHMgWzUyNCAwIFJdCi9Ub1VuaWNv
ZGUgNTI1IDAgUj4+CmVuZG9iago1MjYgMCBvYmoKPDwvTGVuZ3RoMSA0Nzc5NgovRmlsdGVyIC9G
bGF0ZURlY29kZQovTGVuZ3RoIDEzMzAzPj4gc3RyZWFtCnic7X0JeFRVtu7a05lqPDVkrIyVgTAl
JAQIIJQRkEmNCkjQYIAQBkVQBIRIh0ESItCMCYgBogJiVIyomECcIwqBbm2I3TT0tZUoDhFpG6dQ
2Xlvn0og0N3v3n7vfd/93vtqrVSdk1NV+6yz9tpr+M+qBBAAWGEZEMi/7c7U9PsHfWMBQFsAYMK0
OVPmZa03TwJALQCwZdrCh2NhVlQWAAMAxAvnzZjzYN+FswHwMgB4fsaU+fNABhkAxPvNM+5fXJh0
ZMzfATJOAQwwz5w+pSA5d+xtAOgeAOg3c+b0KZZdkfEAaAAAJMyc8/Ajuwf0eQ3gvr8C3Hrq/rnT
pry08I27AcwzAZLvnzPlkXlh8dKDAPALAMQ+MGXO9Li8G74BID0B0Kl5c+c/3H4GhLxh4vV5D02f
N0j+G4AhEpsJ/1NQUAC3twMBBOB8jYyDHjATzIDBDk+AAkDdOAQUoEDAoPY/ifH+CSEAeQ6PArDy
nz9pvd2aK450JedrxhE8uXZd7isP3msb/CPEKMYrf239OKtz+/Mn/rHWXPUsgJCsc2xqRRuEklkG
ewIARQe25I9QiB0A2CQRolCMKQAQH4Cv85w5hcMLwAexl4nk4i60XZ6DzuUDav+0veMN4gziylwB
DYALKIi584AdCJghFlJgINwAOXAXLIHn4GV4Hf4Y77hM2sUIsZAIPeAGuBHugCldXoX29vZz1/C7
Af5mTdjL1+vlWnpdlhglGEHPWHsNThxVUOO7fWLsh7lxvXpe92usXY6tgZway+LY2vb2nIk0kuXW
ME8NSVRqaKL3s3/14me9eo7JmRhb0zZ8WMeow/OH9eo55s6JNThR/DYsNy6uV8/hw4zXxElrWGIN
SxyVXxM7bWbs4/bHvQMft08f2AsMQ5okNEdVAJQGozv2EYRA3459YWE9O/ZJl+O0yz6DsMAMUBUk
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
NdOSk9Cv1+CbnRjnE926zZwWwDpTRRe85AI3hMMdPj1yBIQqITYXVRQSokljI67Ky8U3JXwOhTwH
9lJr2JshL1u3qlDPkJD2Aje6ddPTfKb2yKrIDZHLIu0GNP+PIktRCGW4vXR0QNIXX6kTkv9aVycQ
v04ZX39JCI0OfN2h0w4Z+/tsoSOQQjWzotipwzo2RMgXEE9IZ7GZnlNpKWzV1XoLFoJxQyqjUSPu
eiAYj8ZQx1+/igULKIsVXYcGpwJIfskFKdALJvnCUkeE9lC62yPdSkR3FWIkJSFajU8a2/uqohrS
xbPxxRJfaGSM97kEHZVCrze7v2yHrSFyQn14VJwAu9LTRT5gb0m3t3TMcsds9u/X/4qqOue8C3zN
MtxeAWGL6b3Lk3zryv01027BB4Q6O+ae/FpXJ7k6Znm8x5kslNmp3M5Lw18DPWH8P5vAP39a84//
f0neDg9KN8BynAHvkxioITGwWxyXXoXTeA3sxOegAK+BM/gAAAuFUhYKn7FQqGChUMlCoYCFwk4W
CutZKOxjobCGhcJyfEB0xQZIjNP1fGwx2NlSOMoqYL6UAkeZFY7S7XBUyoD5EoWj+B7xaK9gQ+Eo
XQBHpfNwlPnhqDQW5tOTol8DgK2Ho8wFpfRceys7AwfEmPLX4l7vf070PBQxFxyihfAgc8GDtAUe
xB9DqthnDjiEs+AdnNV+hj4d2Jcb4ZA4Tr8w3n9IvI+MhkO0B8wlXujPHLCf1sMN0hqYQOthkNin
GSJn+fdJAZEf/Gu6XpedJObnf+d8/7dIehWF/3eeP0hBClKQghSkIAUpSEEKUpCCFKQgBSlIQQpS
kIIUpCAFKUhBClKQghSkIAUpSEEKUpCCFKQgBSlIQQpSkIIUpCD9+/SvvqcQpCAFKUj/u0QBaq59
4HVi+98tV5CCFKQgBSlIQQpSkIIUpCAFKUhBClKQghSkIAUpSEH694mthFSmBR5yPaT+DypGWhoK
ZW5kc3RyZWFtCmVuZG9iago1MjcgMCBvYmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnRO
YW1lIC9CQUFBQUErRGVqYVZ1U2FucwovRmxhZ3MgNAovQXNjZW50IDkyOC4yMjI2NgovRGVzY2Vu
dCAtMjM1LjgzOTg0Ci9TdGVtViA0NS44OTg0MzgKL0NhcEhlaWdodCAzNTguMzk4NDQKL0l0YWxp
Y0FuZ2xlIDAKL0ZvbnRCQm94IFstMTAyMC41MDc4MSAtNDYyLjg5MDYzIDE3OTMuNDU3IDEyMzIu
NDIxODhdCi9Gb250RmlsZTIgNTI2IDAgUj4+CmVuZG9iago1MjggMCBvYmoKPDwvVHlwZSAvRm9u
dAovRm9udERlc2NyaXB0b3IgNTI3IDAgUgovQmFzZUZvbnQgL0JBQUFBQStEZWphVnVTYW5zCi9T
dWJ0eXBlIC9DSURGb250VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVudGl0eQovQ0lEU3lzdGVtSW5m
byA8PC9SZWdpc3RyeSAoQWRvYmUpCi9PcmRlcmluZyAoSWRlbnRpdHkpCi9TdXBwbGVtZW50IDA+
PgovVyBbMCBbNjAwLjA5NzY2IDAgMCAzMTcuODcxMDldIDggWzk1MC4xOTUzMSA3NzkuNzg1MTYg
Mjc0LjkwMjM0IDM5MC4xMzY3MiAzOTAuMTM2NzIgMCA4MzcuODkwNjMgMzE3Ljg3MTA5IDM2MC44
Mzk4NCAzMTcuODcxMDkgMzM2LjkxNDA2XSAxOSAyOCA2MzYuMjMwNDcgMjkgWzMzNi45MTQwNiAw
IDAgODM3Ljg5MDYzIDAgMCAwIDY4NC4wODIwMyA2ODYuMDM1MTYgNjk4LjI0MjE5IDc3MC4wMTk1
MyA2MzEuODM1OTQgNTc1LjE5NTMxIDc3NC45MDIzNCA3NTEuOTUzMTMgMjk0LjkyMTg4IDI5NC45
MjE4OCA2NTUuNzYxNzIgNTU3LjEyODkxIDg2Mi43OTI5NyA3NDguMDQ2ODggNzg3LjEwOTM4IDYw
My4wMjczNCAwIDY5NC44MjQyMiA2MzQuNzY1NjMgNjEwLjgzOTg0IDczMS45MzM1OSA2ODQuMDgy
MDMgOTg4Ljc2OTUzXSA2OCBbNjEyLjc5Mjk3IDYzNC43NjU2MyA1NDkuODA0NjkgNjM0Ljc2NTYz
IDYxNS4yMzQzOCAzNTIuMDUwNzggNjM0Ljc2NTYzIDYzMy43ODkwNiAyNzcuODMyMDMgMjc3Ljgz
MjAzIDU3OS4xMDE1NiAyNzcuODMyMDMgOTc0LjEyMTA5IDYzMy43ODkwNiA2MTEuODE2NDEgNjM0
Ljc2NTYzIDYzNC43NjU2MyA0MTEuMTMyODEgNTIwLjk5NjA5IDM5Mi4wODk4NCA2MzMuNzg5MDYg
NTkxLjc5Njg4IDgxNy44NzEwOSA1OTEuNzk2ODggNTkxLjc5Njg4IDUyNC45MDIzNF0gMTE1IFs4
MzcuODkwNjNdIDEyMSBbMzE3Ljg3MTA5XSAxNTMgMzIyOSA4MzcuODkwNjMgNTA0MSBbNjg4Ljk2
NDg0IDYyOS44ODI4MSA2MjkuODgyODEgOTY2Ljc5Njg4XV0KL0RXIDEwMDA+PgplbmRvYmoKNTI5
IDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAzMjg+PiBzdHJlYW0KeJxdkk1u
gzAQhfc+hZfNIrKBkBQJWQpQJBb9UWkOQOyBIhWDjLPI7SvPpInUBYy+8Xv4aQZRNlVjR8/Fh5t1
C573ozUO1vniNPAzDKNlUczNqP2N8K2nbmGibKr2unqYGtvPLM85F58wjKt3V/50NPMZNky8OwNu
tAN/OpXthon2siw/MIH1XDKluIGeifK1W966CbhA27YxYP3or9tT2T4UX9cFeIwcURo9G1iXToPr
7AAsl1JKxfO6rmvFwJp/5wdynXv93TlUJ4rnUsZSMSqBkgppXyAdM6QDKYuIKCM6IGVEFVKZVYrn
cRzFmOB21/7v5kfQZzTJkhKk+CX5ghRV1Cwo1o5iUYIdJUhSah6xpDE2d6RMyb4PyigpIsVDCWd1
IeUtFgUJMwq7vC9AX5wD63HhOPQw7tHC/Z9Y5iW4wvML/PeiHQplbmRzdHJlYW0KZW5kb2JqCjUg
MCBvYmoKPDwvVHlwZSAvRm9udAovU3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9CQUFBQUErRGVq
YVZ1U2FucwovRW5jb2RpbmcgL0lkZW50aXR5LUgKL0Rlc2NlbmRhbnRGb250cyBbNTI4IDAgUl0K
L1RvVW5pY29kZSA1MjkgMCBSPj4KZW5kb2JqCnhyZWYKMCA1MzAKMDAwMDAwMDAwMCA2NTUzNSBm
IAowMDAwMDAwMDE1IDAwMDAwIG4gCjAwMDAxOTIxNzMgMDAwMDAgbiAKMDAwMDAwMDI4NyAwMDAw
MCBuIAowMDAwMjYzNTUzIDAwMDAwIG4gCjAwMDAyNzg3MjggMDAwMDAgbiAKMDAwMDAwMDY5MiAw
MDAwMCBuIAowMDAwMDAwMzI0IDAwMDAwIG4gCjAwMDAwMjU2NzggMDAwMDAgbiAKMDAwMDE5MjQz
NiAwMDAwMCBuIAowMDAwMDMyODQ3IDAwMDAwIG4gCjAwMDAwMzI5MjQgMDAwMDAgbiAKMDAwMDAz
MzAwMyAwMDAwMCBuIAowMDAwMTkyNzAxIDAwMDAwIG4gCjAwMDAwNDQ2NTIgMDAwMDAgbiAKMDAw
MDA4Njc2MyAwMDAwMCBuIAowMDAwMTMwMTIxIDAwMDAwIG4gCjAwMDAxNzIxNjMgMDAwMDAgbiAK
MDAwMDE5MzAwNCAwMDAwMCBuIAowMDAwMTgyMTMwIDAwMDAwIG4gCjAwMDAxOTMyNDYgMDAwMDAg
biAKMDAwMDI1MDA3NyAwMDAwMCBuIAowMDAwMjQ2NjE2IDAwMDAwIG4gCjAwMDAxOTMzOTkgMDAw
MDAgbiAKMDAwMDE5MzMyMiAwMDAwMCBuIAowMDAwMTkzNTQxIDAwMDAwIG4gCjAwMDAxOTM0NjQg
MDAwMDAgbiAKMDAwMDE5MzY5MCAwMDAwMCBuIAowMDAwMTkzNjEzIDAwMDAwIG4gCjAwMDAxOTQ3
MTIgMDAwMDAgbiAKMDAwMDE5Mzk4MiAwMDAwMCBuIAowMDAwMTkzNzU0IDAwMDAwIG4gCjAwMDAx
OTM4MjYgMDAwMDAgbiAKMDAwMDE5MzkwNCAwMDAwMCBuIAowMDAwMTk0NjAzIDAwMDAwIG4gCjAw
MDAxOTQwNjMgMDAwMDAgbiAKMDAwMDE5NDEzNSAwMDAwMCBuIAowMDAwMTk0MjEzIDAwMDAwIG4g
CjAwMDAxOTQyOTEgMDAwMDAgbiAKMDAwMDE5NDM2OSAwMDAwMCBuIAowMDAwMTk0NDQ3IDAwMDAw
IG4gCjAwMDAxOTQ1MjUgMDAwMDAgbiAKMDAwMDE5NDk4MCAwMDAwMCBuIAowMDAwMTk0ODI0IDAw
MDAwIG4gCjAwMDAxOTQ5MDIgMDAwMDAgbiAKMDAwMDE5NTEzMSAwMDAwMCBuIAowMDAwMTk1MDUz
IDAwMDAwIG4gCjAwMDAxOTUxOTUgMDAwMDAgbiAKMDAwMDE5NTM3MiAwMDAwMCBuIAowMDAwMTk1
Mjk0IDAwMDAwIG4gCjAwMDAyMDc1MjMgMDAwMDAgbiAKMDAwMDE5NjIzMSAwMDAwMCBuIAowMDAw
MTk1NTI5IDAwMDAwIG4gCjAwMDAxOTU0NTEgMDAwMDAgbiAKMDAwMDE5NTc4OSAwMDAwMCBuIAow
MDAwMTk1NzExIDAwMDAwIG4gCjAwMDAxOTYwNDkgMDAwMDAgbiAKMDAwMDE5NTk3MSAwMDAwMCBu
IAowMDAwMTk2NTY0IDAwMDAwIG4gCjAwMDAxOTYzOTAgMDAwMDAgbiAKMDAwMDE5NjMxMiAwMDAw
MCBuIAowMDAwMTk3MzQzIDAwMDAwIG4gCjAwMDAxOTY3MDcgMDAwMDAgbiAKMDAwMDE5NjYyOSAw
MDAwMCBuIAowMDAwMTk2OTQ1IDAwMDAwIG4gCjAwMDAxOTY4NjcgMDAwMDAgbiAKMDAwMDE5NzE4
MyAwMDAwMCBuIAowMDAwMTk3MTA1IDAwMDAwIG4gCjAwMDAxOTgxMzggMDAwMDAgbiAKMDAwMDE5
NzUwMiAwMDAwMCBuIAowMDAwMTk3NDI0IDAwMDAwIG4gCjAwMDAxOTc3NDAgMDAwMDAgbiAKMDAw
MDE5NzY2MiAwMDAwMCBuIAowMDAwMTk3OTc4IDAwMDAwIG4gCjAwMDAxOTc5MDAgMDAwMDAgbiAK
MDAwMDE5ODkzMyAwMDAwMCBuIAowMDAwMTk4Mjk3IDAwMDAwIG4gCjAwMDAxOTgyMTkgMDAwMDAg
biAKMDAwMDE5ODUzNSAwMDAwMCBuIAowMDAwMTk4NDU3IDAwMDAwIG4gCjAwMDAxOTg3NzMgMDAw
MDAgbiAKMDAwMDE5ODY5NSAwMDAwMCBuIAowMDAwMTk5MjY2IDAwMDAwIG4gCjAwMDAxOTkwOTIg
MDAwMDAgbiAKMDAwMDE5OTAxNCAwMDAwMCBuIAowMDAwMjAwMDQyIDAwMDAwIG4gCjAwMDAxOTk0
MDggMDAwMDAgbiAKMDAwMDE5OTMzMSAwMDAwMCBuIAowMDAwMTk5NjQ1IDAwMDAwIG4gCjAwMDAx
OTk1NjggMDAwMDAgbiAKMDAwMDE5OTg4MiAwMDAwMCBuIAowMDAwMTk5ODA1IDAwMDAwIG4gCjAw
MDAyMDA4MzQgMDAwMDAgbiAKMDAwMDIwMDIwMCAwMDAwMCBuIAowMDAwMjAwMTIzIDAwMDAwIG4g
CjAwMDAyMDA0MzcgMDAwMDAgbiAKMDAwMDIwMDM2MCAwMDAwMCBuIAowMDAwMjAwNjc0IDAwMDAw
IG4gCjAwMDAyMDA1OTcgMDAwMDAgbiAKMDAwMDIwMTY0MSAwMDAwMCBuIAowMDAwMjAwOTk1IDAw
MDAwIG4gCjAwMDAyMDA5MTUgMDAwMDAgbiAKMDAwMDIwMTIzNyAwMDAwMCBuIAowMDAwMjAxMTU3
IDAwMDAwIG4gCjAwMDAyMDE0NzkgMDAwMDAgbiAKMDAwMDIwMTM5OSAwMDAwMCBuIAowMDAwMjAx
OTgyIDAwMDAwIG4gCjAwMDAyMDE4MDUgMDAwMDAgbiAKMDAwMDIwMTcyNSAwMDAwMCBuIAowMDAw
MjAzMDQ0IDAwMDAwIG4gCjAwMDAyMDIxMjkgMDAwMDAgbiAKMDAwMDIwMjA0OSAwMDAwMCBuIAow
MDAwMjAyMzcyIDAwMDAwIG4gCjAwMDAyMDIyOTIgMDAwMDAgbiAKMDAwMDIwMjg1NSAwMDAwMCBu
IAowMDAwMjAyNTM1IDAwMDAwIG4gCjAwMDAyMDI2MTUgMDAwMDAgbiAKMDAwMDIwMjY5NSAwMDAw
MCBuIAowMDAwMjAyNzc1IDAwMDAwIG4gCjAwMDAyMDM4NTggMDAwMDAgbiAKMDAwMDIwMzIwOSAw
MDAwMCBuIAowMDAwMjAzMTI5IDAwMDAwIG4gCjAwMDAyMDM0NTIgMDAwMDAgbiAKMDAwMDIwMzM3
MiAwMDAwMCBuIAowMDAwMjAzNjk1IDAwMDAwIG4gCjAwMDAyMDM2MTUgMDAwMDAgbiAKMDAwMDIw
NDY3MiAwMDAwMCBuIAowMDAwMjA0MDIzIDAwMDAwIG4gCjAwMDAyMDM5NDMgMDAwMDAgbiAKMDAw
MDIwNDI2NiAwMDAwMCBuIAowMDAwMjA0MTg2IDAwMDAwIG4gCjAwMDAyMDQ1MDkgMDAwMDAgbiAK
MDAwMDIwNDQyOSAwMDAwMCBuIAowMDAwMjA1NDg2IDAwMDAwIG4gCjAwMDAyMDQ4MzcgMDAwMDAg
biAKMDAwMDIwNDc1NyAwMDAwMCBuIAowMDAwMjA1MDgwIDAwMDAwIG4gCjAwMDAyMDUwMDAgMDAw
MDAgbiAKMDAwMDIwNTMyMyAwMDAwMCBuIAowMDAwMjA1MjQzIDAwMDAwIG4gCjAwMDAyMDYzMDAg
MDAwMDAgbiAKMDAwMDIwNTY1MSAwMDAwMCBuIAowMDAwMjA1NTcxIDAwMDAwIG4gCjAwMDAyMDU4
OTQgMDAwMDAgbiAKMDAwMDIwNTgxNCAwMDAwMCBuIAowMDAwMjA2MTM3IDAwMDAwIG4gCjAwMDAy
MDYwNTcgMDAwMDAgbiAKMDAwMDIwNjY0MiAwMDAwMCBuIAowMDAwMjA2NDY1IDAwMDAwIG4gCjAw
MDAyMDYzODUgMDAwMDAgbiAKMDAwMDIwNzQzOCAwMDAwMCBuIAowMDAwMjA2Nzg5IDAwMDAwIG4g
CjAwMDAyMDY3MDkgMDAwMDAgbiAKMDAwMDIwNzAzMiAwMDAwMCBuIAowMDAwMjA2OTUyIDAwMDAw
IG4gCjAwMDAyMDcyNzUgMDAwMDAgbiAKMDAwMDIwNzE5NSAwMDAwMCBuIAowMDAwMjA3ODM4IDAw
MDAwIG4gCjAwMDAyMDc3NTggMDAwMDAgbiAKMDAwMDIwNzk5OSAwMDAwMCBuIAowMDAwMjA3OTE5
IDAwMDAwIG4gCjAwMDAyMDgxNDUgMDAwMDAgbiAKMDAwMDIwODA2NSAwMDAwMCBuIAowMDAwMjA4
MjE5IDAwMDAwIG4gCjAwMDAyMDgyOTggMDAwMDAgbiAKMDAwMDIwODQ1NyAwMDAwMCBuIAowMDAw
MjA4Mzc3IDAwMDAwIG4gCjAwMDAyMDg1MzEgMDAwMDAgbiAKMDAwMDIwODYxMCAwMDAwMCBuIAow
MDAwMjA4NzY5IDAwMDAwIG4gCjAwMDAyMDg2ODkgMDAwMDAgbiAKMDAwMDIwODg0MyAwMDAwMCBu
IAowMDAwMjA4OTIyIDAwMDAwIG4gCjAwMDAyMDkwODEgMDAwMDAgbiAKMDAwMDIwOTAwMSAwMDAw
MCBuIAowMDAwMjA5MTU1IDAwMDAwIG4gCjAwMDAyMDkyMzQgMDAwMDAgbiAKMDAwMDIwOTM5MyAw
MDAwMCBuIAowMDAwMjA5MzEzIDAwMDAwIG4gCjAwMDAyMDk0NjcgMDAwMDAgbiAKMDAwMDIwOTU0
NiAwMDAwMCBuIAowMDAwMjEwOTA2IDAwMDAwIG4gCjAwMDAyMDk4NTkgMDAwMDAgbiAKMDAwMDIw
OTYyNSAwMDAwMCBuIAowMDAwMjA5Njk5IDAwMDAwIG4gCjAwMDAyMDk3NzkgMDAwMDAgbiAKMDAw
MDIxMDE3OSAwMDAwMCBuIAowMDAwMjA5OTQ1IDAwMDAwIG4gCjAwMDAyMTAwMTkgMDAwMDAgbiAK
MDAwMDIxMDA5OSAwMDAwMCBuIAowMDAwMjEwNDk5IDAwMDAwIG4gCjAwMDAyMTAyNjUgMDAwMDAg
biAKMDAwMDIxMDMzOSAwMDAwMCBuIAowMDAwMjEwNDE5IDAwMDAwIG4gCjAwMDAyMTA4MjAgMDAw
MDAgbiAKMDAwMDIxMDU4NSAwMDAwMCBuIAowMDAwMjEwNjU5IDAwMDAwIG4gCjAwMDAyMTA3Mzkg
MDAwMDAgbiAKMDAwMDIxMTExOCAwMDAwMCBuIAowMDAwMjExMDM3IDAwMDAwIG4gCjAwMDAyMTI4
MTUgMDAwMDAgbiAKMDAwMDIxMTQzNyAwMDAwMCBuIAowMDAwMjExMjAwIDAwMDAwIG4gCjAwMDAy
MTEyNzUgMDAwMDAgbiAKMDAwMDIxMTM1NiAwMDAwMCBuIAowMDAwMjExNzYwIDAwMDAwIG4gCjAw
MDAyMTE1MjMgMDAwMDAgbiAKMDAwMDIxMTU5OCAwMDAwMCBuIAowMDAwMjExNjc5IDAwMDAwIG4g
CjAwMDAyMTIwODMgMDAwMDAgbiAKMDAwMDIxMTg0NiAwMDAwMCBuIAowMDAwMjExOTIxIDAwMDAw
IG4gCjAwMDAyMTIwMDIgMDAwMDAgbiAKMDAwMDIxMjQwNiAwMDAwMCBuIAowMDAwMjEyMTY5IDAw
MDAwIG4gCjAwMDAyMTIyNDQgMDAwMDAgbiAKMDAwMDIxMjMyNSAwMDAwMCBuIAowMDAwMjEyNzI5
IDAwMDAwIG4gCjAwMDAyMTI0OTIgMDAwMDAgbiAKMDAwMDIxMjU2NyAwMDAwMCBuIAowMDAwMjEy
NjQ4IDAwMDAwIG4gCjAwMDAyMTMwMzUgMDAwMDAgbiAKMDAwMDIxMjk1NCAwMDAwMCBuIAowMDAw
MjEzMTk4IDAwMDAwIG4gCjAwMDAyMTMxMTcgMDAwMDAgbiAKMDAwMDIxMzU4NyAwMDAwMCBuIAow
MDAwMjEzMjY0IDAwMDAwIG4gCjAwMDAyMTM1MDQgMDAwMDAgbiAKMDAwMDIxMzM0MiAwMDAwMCBu
IAowMDAwMjEzNDIzIDAwMDAwIG4gCjAwMDAyMTM5OTEgMDAwMDAgbiAKMDAwMDIxMzY2OCAwMDAw
MCBuIAowMDAwMjEzOTA4IDAwMDAwIG4gCjAwMDAyMTM3NDYgMDAwMDAgbiAKMDAwMDIxMzgyNyAw
MDAwMCBuIAowMDAwMjE0Mzk1IDAwMDAwIG4gCjAwMDAyMTQwNzIgMDAwMDAgbiAKMDAwMDIxNDMx
MiAwMDAwMCBuIAowMDAwMjE0MTUwIDAwMDAwIG4gCjAwMDAyMTQyMzEgMDAwMDAgbiAKMDAwMDIx
NDU1NyAwMDAwMCBuIAowMDAwMjE0NDc2IDAwMDAwIG4gCjAwMDAyMTQ3MDQgMDAwMDAgbiAKMDAw
MDIxNDYyMyAwMDAwMCBuIAowMDAwMjE1MDI5IDAwMDAwIG4gCjAwMDAyMTQ3ODYgMDAwMDAgbiAK
MDAwMDIxNDg2NyAwMDAwMCBuIAowMDAwMjE0OTQ4IDAwMDAwIG4gCjAwMDAyMjMxMjEgMDAwMDAg
biAKMDAwMDIxNjcxNSAwMDAwMCBuIAowMDAwMjE1MTk0IDAwMDAwIG4gCjAwMDAyMTUxMTMgMDAw
MDAgbiAKMDAwMDIxNTQ2MSAwMDAwMCBuIAowMDAwMjE1MzgwIDAwMDAwIG4gCjAwMDAyMTU3Mjgg
MDAwMDAgbiAKMDAwMDIxNTY0NyAwMDAwMCBuIAowMDAwMjE1OTk1IDAwMDAwIG4gCjAwMDAyMTU5
MTQgMDAwMDAgbiAKMDAwMDIxNjI2MiAwMDAwMCBuIAowMDAwMjE2MTgxIDAwMDAwIG4gCjAwMDAy
MTY1MjkgMDAwMDAgbiAKMDAwMDIxNjQ0OCAwMDAwMCBuIAowMDAwMjE4Mjg5IDAwMDAwIG4gCjAw
MDAyMTY5MDYgMDAwMDAgbiAKMDAwMDIxNjgyNSAwMDAwMCBuIAowMDAwMjE3MTUwIDAwMDAwIG4g
CjAwMDAyMTcwNjkgMDAwMDAgbiAKMDAwMDIxNzM5NCAwMDAwMCBuIAowMDAwMjE3MzEzIDAwMDAw
IG4gCjAwMDAyMTc2MzggMDAwMDAgbiAKMDAwMDIxNzU1NyAwMDAwMCBuIAowMDAwMjE3ODgyIDAw
MDAwIG4gCjAwMDAyMTc4MDEgMDAwMDAgbiAKMDAwMDIxODEyNiAwMDAwMCBuIAowMDAwMjE4MDQ1
IDAwMDAwIG4gCjAwMDAyMTk4NjMgMDAwMDAgbiAKMDAwMDIxODQ4MCAwMDAwMCBuIAowMDAwMjE4
Mzk5IDAwMDAwIG4gCjAwMDAyMTg3MjQgMDAwMDAgbiAKMDAwMDIxODY0MyAwMDAwMCBuIAowMDAw
MjE4OTY4IDAwMDAwIG4gCjAwMDAyMTg4ODcgMDAwMDAgbiAKMDAwMDIxOTIxMiAwMDAwMCBuIAow
MDAwMjE5MTMxIDAwMDAwIG4gCjAwMDAyMTk0NTYgMDAwMDAgbiAKMDAwMDIxOTM3NSAwMDAwMCBu
IAowMDAwMjE5NzAwIDAwMDAwIG4gCjAwMDAyMTk2MTkgMDAwMDAgbiAKMDAwMDIyMTQzNyAwMDAw
MCBuIAowMDAwMjIwMDU0IDAwMDAwIG4gCjAwMDAyMTk5NzMgMDAwMDAgbiAKMDAwMDIyMDI5OCAw
MDAwMCBuIAowMDAwMjIwMjE3IDAwMDAwIG4gCjAwMDAyMjA1NDIgMDAwMDAgbiAKMDAwMDIyMDQ2
MSAwMDAwMCBuIAowMDAwMjIwNzg2IDAwMDAwIG4gCjAwMDAyMjA3MDUgMDAwMDAgbiAKMDAwMDIy
MTAzMCAwMDAwMCBuIAowMDAwMjIwOTQ5IDAwMDAwIG4gCjAwMDAyMjEyNzQgMDAwMDAgbiAKMDAw
MDIyMTE5MyAwMDAwMCBuIAowMDAwMjIzMDExIDAwMDAwIG4gCjAwMDAyMjE2MjggMDAwMDAgbiAK
MDAwMDIyMTU0NyAwMDAwMCBuIAowMDAwMjIxODcyIDAwMDAwIG4gCjAwMDAyMjE3OTEgMDAwMDAg
biAKMDAwMDIyMjExNiAwMDAwMCBuIAowMDAwMjIyMDM1IDAwMDAwIG4gCjAwMDAyMjIzNjAgMDAw
MDAgbiAKMDAwMDIyMjI3OSAwMDAwMCBuIAowMDAwMjIyNjA0IDAwMDAwIG4gCjAwMDAyMjI1MjMg
MDAwMDAgbiAKMDAwMDIyMjg0OCAwMDAwMCBuIAowMDAwMjIyNzY3IDAwMDAwIG4gCjAwMDAyMjUw
MzEgMDAwMDAgbiAKMDAwMDIyMzQ3NSAwMDAwMCBuIAowMDAwMjIzMjM4IDAwMDAwIG4gCjAwMDAy
MjMzMTMgMDAwMDAgbiAKMDAwMDIyMzM5NCAwMDAwMCBuIAowMDAwMjIzNzk4IDAwMDAwIG4gCjAw
MDAyMjM1NjEgMDAwMDAgbiAKMDAwMDIyMzYzNiAwMDAwMCBuIAowMDAwMjIzNzE3IDAwMDAwIG4g
CjAwMDAyMjQxMjEgMDAwMDAgbiAKMDAwMDIyMzg4NCAwMDAwMCBuIAowMDAwMjIzOTU5IDAwMDAw
IG4gCjAwMDAyMjQwNDAgMDAwMDAgbiAKMDAwMDIyNDYwNiAwMDAwMCBuIAowMDAwMjI0MjA3IDAw
MDAwIG4gCjAwMDAyMjQyODIgMDAwMDAgbiAKMDAwMDIyNDM2MyAwMDAwMCBuIAowMDAwMjI0NDQ0
IDAwMDAwIG4gCjAwMDAyMjQ1MjUgMDAwMDAgbiAKMDAwMDIyNDk0NSAwMDAwMCBuIAowMDAwMjI0
NzA4IDAwMDAwIG4gCjAwMDAyMjQ3ODMgMDAwMDAgbiAKMDAwMDIyNDg2NCAwMDAwMCBuIAowMDAw
MjI1MjUxIDAwMDAwIG4gCjAwMDAyMjUxNzAgMDAwMDAgbiAKMDAwMDIyNTQxNCAwMDAwMCBuIAow
MDAwMjI1MzMzIDAwMDAwIG4gCjAwMDAyNDU2MzMgMDAwMDAgbiAKMDAwMDIyODQyNyAwMDAwMCBu
IAowMDAwMjI1NTYxIDAwMDAwIG4gCjAwMDAyMjU0ODAgMDAwMDAgbiAKMDAwMDIyNTgyOCAwMDAw
MCBuIAowMDAwMjI1NzQ3IDAwMDAwIG4gCjAwMDAyMjYwOTYgMDAwMDAgbiAKMDAwMDIyNjAxNSAw
MDAwMCBuIAowMDAwMjI2MzY0IDAwMDAwIG4gCjAwMDAyMjYyODMgMDAwMDAgbiAKMDAwMDIyNjYz
MiAwMDAwMCBuIAowMDAwMjI2NTUxIDAwMDAwIG4gCjAwMDAyMjY5MDAgMDAwMDAgbiAKMDAwMDIy
NjgxOSAwMDAwMCBuIAowMDAwMjI3MTY4IDAwMDAwIG4gCjAwMDAyMjcwODcgMDAwMDAgbiAKMDAw
MDIyNzQzNiAwMDAwMCBuIAowMDAwMjI3MzU1IDAwMDAwIG4gCjAwMDAyMjc3MDQgMDAwMDAgbiAK
MDAwMDIyNzYyMyAwMDAwMCBuIAowMDAwMjI3OTcyIDAwMDAwIG4gCjAwMDAyMjc4OTEgMDAwMDAg
biAKMDAwMDIyODI0MCAwMDAwMCBuIAowMDAwMjI4MTU5IDAwMDAwIG4gCjAwMDAyMzEyNjEgMDAw
MDAgbiAKMDAwMDIyODY1OCAwMDAwMCBuIAowMDAwMjI4NTc3IDAwMDAwIG4gCjAwMDAyMjg5MDIg
MDAwMDAgbiAKMDAwMDIyODgyMSAwMDAwMCBuIAowMDAwMjI5MTQ2IDAwMDAwIG4gCjAwMDAyMjkw
NjUgMDAwMDAgbiAKMDAwMDIyOTM5MCAwMDAwMCBuIAowMDAwMjI5MzA5IDAwMDAwIG4gCjAwMDAy
Mjk2MzQgMDAwMDAgbiAKMDAwMDIyOTU1MyAwMDAwMCBuIAowMDAwMjI5ODc4IDAwMDAwIG4gCjAw
MDAyMjk3OTcgMDAwMDAgbiAKMDAwMDIzMDEyMiAwMDAwMCBuIAowMDAwMjMwMDQxIDAwMDAwIG4g
CjAwMDAyMzAzNjYgMDAwMDAgbiAKMDAwMDIzMDI4NSAwMDAwMCBuIAowMDAwMjMwNjEwIDAwMDAw
IG4gCjAwMDAyMzA1MjkgMDAwMDAgbiAKMDAwMDIzMDg1NCAwMDAwMCBuIAowMDAwMjMwNzczIDAw
MDAwIG4gCjAwMDAyMzEwOTggMDAwMDAgbiAKMDAwMDIzMTAxNyAwMDAwMCBuIAowMDAwMjM0MTAz
IDAwMDAwIG4gCjAwMDAyMzE0OTIgMDAwMDAgbiAKMDAwMDIzMTQxMSAwMDAwMCBuIAowMDAwMjMx
NzM2IDAwMDAwIG4gCjAwMDAyMzE2NTUgMDAwMDAgbiAKMDAwMDIzMTk4MCAwMDAwMCBuIAowMDAw
MjMxODk5IDAwMDAwIG4gCjAwMDAyMzIyMjUgMDAwMDAgbiAKMDAwMDIzMjE0MyAwMDAwMCBuIAow
MDAwMjMyNDcwIDAwMDAwIG4gCjAwMDAyMzIzODggMDAwMDAgbiAKMDAwMDIzMjcxNSAwMDAwMCBu
IAowMDAwMjMyNjMzIDAwMDAwIG4gCjAwMDAyMzI5NjAgMDAwMDAgbiAKMDAwMDIzMjg3OCAwMDAw
MCBuIAowMDAwMjMzMjA1IDAwMDAwIG4gCjAwMDAyMzMxMjMgMDAwMDAgbiAKMDAwMDIzMzQ1MCAw
MDAwMCBuIAowMDAwMjMzMzY4IDAwMDAwIG4gCjAwMDAyMzM2OTUgMDAwMDAgbiAKMDAwMDIzMzYx
MyAwMDAwMCBuIAowMDAwMjMzOTQwIDAwMDAwIG4gCjAwMDAyMzM4NTggMDAwMDAgbiAKMDAwMDIz
Njk0OCAwMDAwMCBuIAowMDAwMjM0MzM1IDAwMDAwIG4gCjAwMDAyMzQyNTMgMDAwMDAgbiAKMDAw
MDIzNDU4MCAwMDAwMCBuIAowMDAwMjM0NDk4IDAwMDAwIG4gCjAwMDAyMzQ4MjUgMDAwMDAgbiAK
MDAwMDIzNDc0MyAwMDAwMCBuIAowMDAwMjM1MDcwIDAwMDAwIG4gCjAwMDAyMzQ5ODggMDAwMDAg
biAKMDAwMDIzNTMxNSAwMDAwMCBuIAowMDAwMjM1MjMzIDAwMDAwIG4gCjAwMDAyMzU1NjAgMDAw
MDAgbiAKMDAwMDIzNTQ3OCAwMDAwMCBuIAowMDAwMjM1ODA1IDAwMDAwIG4gCjAwMDAyMzU3MjMg
MDAwMDAgbiAKMDAwMDIzNjA1MCAwMDAwMCBuIAowMDAwMjM1OTY4IDAwMDAwIG4gCjAwMDAyMzYy
OTUgMDAwMDAgbiAKMDAwMDIzNjIxMyAwMDAwMCBuIAowMDAwMjM2NTQwIDAwMDAwIG4gCjAwMDAy
MzY0NTggMDAwMDAgbiAKMDAwMDIzNjc4NSAwMDAwMCBuIAowMDAwMjM2NzAzIDAwMDAwIG4gCjAw
MDAyMzk3OTMgMDAwMDAgbiAKMDAwMDIzNzE4MCAwMDAwMCBuIAowMDAwMjM3MDk4IDAwMDAwIG4g
CjAwMDAyMzc0MjUgMDAwMDAgbiAKMDAwMDIzNzM0MyAwMDAwMCBuIAowMDAwMjM3NjcwIDAwMDAw
IG4gCjAwMDAyMzc1ODggMDAwMDAgbiAKMDAwMDIzNzkxNSAwMDAwMCBuIAowMDAwMjM3ODMzIDAw
MDAwIG4gCjAwMDAyMzgxNjAgMDAwMDAgbiAKMDAwMDIzODA3OCAwMDAwMCBuIAowMDAwMjM4NDA1
IDAwMDAwIG4gCjAwMDAyMzgzMjMgMDAwMDAgbiAKMDAwMDIzODY1MCAwMDAwMCBuIAowMDAwMjM4
NTY4IDAwMDAwIG4gCjAwMDAyMzg4OTUgMDAwMDAgbiAKMDAwMDIzODgxMyAwMDAwMCBuIAowMDAw
MjM5MTQwIDAwMDAwIG4gCjAwMDAyMzkwNTggMDAwMDAgbiAKMDAwMDIzOTM4NSAwMDAwMCBuIAow
MDAwMjM5MzAzIDAwMDAwIG4gCjAwMDAyMzk2MzAgMDAwMDAgbiAKMDAwMDIzOTU0OCAwMDAwMCBu
IAowMDAwMjQyNjM4IDAwMDAwIG4gCjAwMDAyNDAwMjUgMDAwMDAgbiAKMDAwMDIzOTk0MyAwMDAw
MCBuIAowMDAwMjQwMjcwIDAwMDAwIG4gCjAwMDAyNDAxODggMDAwMDAgbiAKMDAwMDI0MDUxNSAw
MDAwMCBuIAowMDAwMjQwNDMzIDAwMDAwIG4gCjAwMDAyNDA3NjAgMDAwMDAgbiAKMDAwMDI0MDY3
OCAwMDAwMCBuIAowMDAwMjQxMDA1IDAwMDAwIG4gCjAwMDAyNDA5MjMgMDAwMDAgbiAKMDAwMDI0
MTI1MCAwMDAwMCBuIAowMDAwMjQxMTY4IDAwMDAwIG4gCjAwMDAyNDE0OTUgMDAwMDAgbiAKMDAw
MDI0MTQxMyAwMDAwMCBuIAowMDAwMjQxNzQwIDAwMDAwIG4gCjAwMDAyNDE2NTggMDAwMDAgbiAK
MDAwMDI0MTk4NSAwMDAwMCBuIAowMDAwMjQxOTAzIDAwMDAwIG4gCjAwMDAyNDIyMzAgMDAwMDAg
biAKMDAwMDI0MjE0OCAwMDAwMCBuIAowMDAwMjQyNDc1IDAwMDAwIG4gCjAwMDAyNDIzOTMgMDAw
MDAgbiAKMDAwMDI0NTQ4MyAwMDAwMCBuIAowMDAwMjQyODcwIDAwMDAwIG4gCjAwMDAyNDI3ODgg
MDAwMDAgbiAKMDAwMDI0MzExNSAwMDAwMCBuIAowMDAwMjQzMDMzIDAwMDAwIG4gCjAwMDAyNDMz
NjAgMDAwMDAgbiAKMDAwMDI0MzI3OCAwMDAwMCBuIAowMDAwMjQzNjA1IDAwMDAwIG4gCjAwMDAy
NDM1MjMgMDAwMDAgbiAKMDAwMDI0Mzg1MCAwMDAwMCBuIAowMDAwMjQzNzY4IDAwMDAwIG4gCjAw
MDAyNDQwOTUgMDAwMDAgbiAKMDAwMDI0NDAxMyAwMDAwMCBuIAowMDAwMjQ0MzQwIDAwMDAwIG4g
CjAwMDAyNDQyNTggMDAwMDAgbiAKMDAwMDI0NDU4NSAwMDAwMCBuIAowMDAwMjQ0NTAzIDAwMDAw
IG4gCjAwMDAyNDQ4MzAgMDAwMDAgbiAKMDAwMDI0NDc0OCAwMDAwMCBuIAowMDAwMjQ1MDc1IDAw
MDAwIG4gCjAwMDAyNDQ5OTMgMDAwMDAgbiAKMDAwMDI0NTMyMCAwMDAwMCBuIAowMDAwMjQ1MjM4
IDAwMDAwIG4gCjAwMDAyNDU4NDkgMDAwMDAgbiAKMDAwMDI0NTc2NyAwMDAwMCBuIAowMDAwMjQ2
MDE0IDAwMDAwIG4gCjAwMDAyNDU5MzIgMDAwMDAgbiAKMDAwMDI0NjI0NCAwMDAwMCBuIAowMDAw
MjQ2MDgwIDAwMDAwIG4gCjAwMDAyNDYxNjIgMDAwMDAgbiAKMDAwMDI0NjQwMiAwMDAwMCBuIAow
MDAwMjQ2MzIwIDAwMDAwIG4gCjAwMDAyNDY1NTAgMDAwMDAgbiAKMDAwMDI0NjQ2OCAwMDAwMCBu
IAowMDAwMjQ3MDYwIDAwMDAwIG4gCjAwMDAyNDczNTIgMDAwMDAgbiAKMDAwMDI0NzgxMiAwMDAw
MCBuIAowMDAwMjQ4MTQzIDAwMDAwIG4gCjAwMDAyNDk0MjYgMDAwMDAgbiAKMDAwMDI0OTUxMyAw
MDAwMCBuIAowMDAwMjUwMDQwIDAwMDAwIG4gCjAwMDAyNTAxODYgMDAwMDAgbiAKMDAwMDI1MDM4
MyAwMDAwMCBuIAowMDAwMjYxOTk2IDAwMDAwIG4gCjAwMDAyNjIyNDggMDAwMDAgbiAKMDAwMDI2
MzE0MCAwMDAwMCBuIAowMDAwMjYzNzAyIDAwMDAwIG4gCjAwMDAyNzcwOTQgMDAwMDAgbiAKMDAw
MDI3NzM0MCAwMDAwMCBuIAowMDAwMjc4MzI4IDAwMDAwIG4gCnRyYWlsZXIKPDwvU2l6ZSA1MzAK
L1Jvb3QgNTIxIDAgUgovSW5mbyAxIDAgUj4+CnN0YXJ0eHJlZgoyNzg4NzIKJSVFT0YK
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
	$(file >$(@D)/.k.b64,$(RICOCHET3K_KNOB_B64))
	base64 -d $(@D)/.k.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/ricochet3k-knob.png
	$(file >$(@D)/.f.b64,$(RICOCHET3K_FS_B64))
	base64 -d $(@D)/.f.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/ricochet3k-fs.png
	$(file >$(@D)/.man.b64,$(RICOCHET3K_MANUAL_B64))
	base64 -d $(@D)/.man.b64 > $($(PKG)_PKGDIR)/ricochet3k.lv2/modgui/manual.pdf
endef

$(eval $(generic-package))
