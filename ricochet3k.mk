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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAJECAMAAABQNw0TAAADAFBMVEXfzrmxqZuMiIdvcW6iYllh
YV1bXFtNV11qUEdPUE9LTlFJSUlBS1NERklCRElBQkQ9QUZROjc+Ozc9Ozk9OjM9OTQ8Ozo8ODM8
Nis7PD07NzI6NzE6NjE6NTA6NSw4Oj8zNz04NTEyNTo3Miw2Miw3Mio0Mi8xMjY1MSwxMTJBKy8z
LyoyLiwuLzMtKiwqLDAoKi8nKS0pJiomKC0mJy0lJy4lJy0lJywlJiskJywkJi0kJiwkJyskJisk
JiokJSwkJSskJSkiKC0jJSwjJSsjJSojJSkhJSooIx4mIhskJCcjJCsjJCojJCgiJCsiJCoiJCki
IyoiIykiIyghJCkhIyohIykhIyghIikhIighIicgIyggIikgIiggIicgIiYfIicjICIgISggIScg
ISYgISQgICQfIScfISYfISUfICcfICYfICUfHyUfHyMeISYeICceICYeICUeICQeHyceHyUeHyQe
HiQeHyIdICUdHyYdHyQdHiYdHiQdHyMdHiMdHiIcHyYcHiQcHiMcHiIcHiEaHiQcHSMdHSIcHSIc
HSEbHSQbHSIbHSEbHSAZHSIaHCMcHCEbHCEbGyEaHCEaGyEbHCAaHCAaGyAcHB0aHB8aGx8aGx4Z
HCMZGyIZGyAZGx8YGx8ZGx4YGiEaGh8ZGh8ZGR8YGh8aGh4ZGh4ZGR4YGh4YGR4ZGR0YGh0YGR0Y
GRwYGBwXGiAXGR8XGR0WGR0XGRwWGB8XGB0WGB0XGBwWGBwXGBsWFx4XFxwWFxwXFxsWFxsWFxoV
GR4VFx4VFxsVFxoSGB4VFhwWFhsVFhsWFhoVFhoVFRoVFhkUFhsSFRsUFRkTFRkTFBcSFBgSExcS
EhcSEhQQEhgQERQPERcPDxINDhINDhAMDRINDRAMDRALDRAMDQ8LDBEMDA8LDA8LDA4IDhMKCw8L
Cw4KCw4KCg4LCwwKCw0KCwwKCgwJCg4JCg0JCQwHCQ0JCQsHCAkHBwkIBwcHBwcHBwYGBwoGBgcF
BQUDBAkAAgUBAQJFlvQOAADVZ0lEQVR42uz9C1hb15kvjIMUDME2Fjnu06RJRxzONEwTy2CTGlI+
OiQDceLiSsUZaYQrOa0UI0aaJBaVjmsFRC01RFhqWh2ClDIpOkn4/KmQkNgc28H0y+DYSc+MBxsT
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
RU5ErkJggg==
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACMAAABACAMAAACnZz6fAAADAFBMVEVlZGNUVFdPT1FOSD9GSExC
REpMPDg/Pj89P0Q9OTM6PEI3OD01NjxGMTMzNDkxMzcxMy4xMDQvMTMvLy4uMDYsLjQrLTMsLjEt
LiksLC8qLDEpLDE/KS04JywvKSwqKywpKzEoKi0oKS0nKS8nKC4mKC4mKC0nKSkmJywlJy0jJywl
JiwkJi0kJiwjJiwlJiskJisjJislJicvJCYkJSskJSokJSkkJCgjJSwjJSsjJSojJCojJCkjIykj
JCgjJCcjIycjJCMiJSoiJCoiJCkiJCgiIyoiIykiIygiIyciIyYhJCohIyohIykhIygfJCkhIycg
IychIyEmISMiIiYiIBshIikhIighIichIiYhIiMhISQgIikgIiggIicgIiYgISggIScgISYgISUg
ISQgICQgICMgHyMfIicfIScfISYfISUfICcfICYfICUfICQfHyQfICMfIB8fHyMeISYeICYeICUe
ICMeHyUeHyQeHyMeHyIeHyAdHyYdHyUdHyQdHyMdHyIdHx4ZICUeHiIdHiQdHiMdHiIdHSIcHiQc
HiMcHiIcHSMcHSIeHiEeHiAgHhodHiEdHR8cHSAcHB8bHiMbHSIbHSEaHSIbHCIbHCEaHCIbHCAb
HB8aHCAbGx8aGyEaGyAaGx8bGx4dGxkaGx0aGh4aGh0bGhgYHiMYHCEVHCEZGyAZGx8ZGx4WGyAZ
GiAZGh8ZGh4ZGh0YGh8YGh4UGh8ZGR0ZGRwYGR4YGR0YGRwXGR4XGR0XGRwUGR8YGBwXGB4XGB0X
GBwYGBoWGBwWGBsWFx0WFxwXFxsWFxsXFxcWFhcUFxwVFhwVFhsTFh0UFhkUFRgTFRkTFRcSFRkV
FBQUFBUUFBQSFBgTExQRExcREhUREhMRERMRERIPEhUPEBIPDxEODxEODhENDxINDhENDhAMDRAM
DQ8LDRAMDA8LDBALDA8MDA0JDhIKDA8LCw4KCw8KCw0KCg0JCw4JCg4ICg4JCQwICQ0HCAwICAkH
BwgGBgYFBgoEAwPvlMSBAAAH9ElEQVR42lWUC1xT1xnADwhrAEtYQUQmSkFe2kycBpeE+ViiSVwT
reKS/GiuzUWYXBsiUq5EXGILhhKMCvLQGGKjUhXNtgCZJBh1ATRCFAX7EmUgCPgIHY/yEKk7N9qu
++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
jv8C2d1nYeIgKT0AAAAASUVORK5CYII=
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
MjM1ODExKzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTcyMzU4MTErMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAz
MDAKL0hlaWdodCA1NDQKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyNDc3
OD4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMAAwICAwICAwMDAwQDAwQFCAUFBAQF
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
MCAwIG9iago8PC9DQSAxCi9jYSAxCi9MQyAwCi9MSiAwCi9MVyAxCi9NTCA0Ci9TQSB0cnVlCi9C
TSAvTm9ybWFsPj4KZW5kb2JqCjExIDAgb2JqCjw8L0NBIDEKL2NhIDEKL0xDIDAKL0xKIDAKL0xX
IDIuNQovTUwgNAovU0EgdHJ1ZQovQk0gL05vcm1hbD4+CmVuZG9iagoxMiAwIG9iago8PC9GaWx0
ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMTE1NzQ+PiBzdHJlYW0KeJztfW2PJDdy5vf6FfnRNrAU
GcHgCyAI0IykvQNuD7BXgD+v51ayjdbaK2sB//xDMDPJYGbGdLI6VT0atzDY7WJV8i2CweDzBCMN
YC7/TXay0++M+Ji8M9nlnKYPP93+enOBTACaHKFxQBM4n02w2U8IDgz5lKaf/3z753+Y/nL76w2N
c5Q9QKm3fVpr+R3aAIYgItduYkowmWQxTyZBpOmffj/tC3/+8fbF73H68b9uX3z/zfTll1/84f3/
/may01dfvfvm/c1OzlGaQrYTEHflh5ub3GQ8V7b89fOPt2//8L573LXHA1H3uEkp4GRS9m4y2eZU
urUrrJX+6V+e/lzrhVavRZic5S7MveI/uQwgrWUIeS7DUH/HT0bcPxlx/2TEzZPO0e5JLts+yWWb
Jynun6S4f5Li9sm0HyeX7Z5M23HCQZtw0Cbs2sSwHyeXbZ/ksv5JT2H3JJdtn+Sy/klKdvckl22f
5LL+yUB+9ySXbZ/kss2TB22GgzbDrs2Iafckl22f5DLxpEnk1jUYfHSz7m/KVtX/X1D1Hpvex+TL
elprdJbyZJzDOBmHiKXKXeFa5//9j7/88Zef//bhl1q1X6p+9/3ti+/85JyJwMaKpu95rRcL5qZg
AhVDZX2evv/p9qW1SF9N3//7LRsLGELwk52+/3/Tl9b69+ULb6wLKQaoX1AoXwSTI7koHkil/Nvv
bwZCiJP8Xx7NrlAfDcnRkDYaZ6PZjMZh6UM0nigBpdo5O3+BJgJZcrmNJi7DpOyTBfEFLFW5kCMg
PV+V80rjaq/Gv9DHYcsXzhnvyCcXtvJiubxUy8IpuSCSgRxSkpKBr1c9Szal0Ebkv1tGBETJe7dV
wIMv4jo5mALluNXAaMDmGONLpK82rs/zeOs+L607IMokGqG1W8ECiEWpKqXeLbV1xGUdJ5tytnRi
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
SGVpZ2h0IDM2MAovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVu
dCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDQxOTE4Pj4g
c3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMFBAQEBQUFBgcMCAcHBwcPCwsJ
DBEPEhIRDxERExYcFxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e/9sAQwEFBQUHBgcOCAgOHhQR
FB4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e/8AAEQgB
aAKAAwEiAAIRAQMRAf/EAB8AAAEFAQEBAQEBAAAAAAAAAAABAgMEBQYHCAkKC//EALUQAAIBAwMC
BAMFBQQEAAABfQECAwAEEQUSITFBBhNRYQcicRQygZGhCCNCscEVUtHwJDNicoIJChYXGBkaJSYn
KCkqNDU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6g4SFhoeIiYqSk5SVlpeY
mZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2drh4uPk5ebn6Onq8fLz9PX29/j5
+v/EAB8BAAMBAQEBAQEBAQEAAAAAAAABAgMEBQYHCAkKC//EALURAAIBAgQEAwQHBQQEAAECdwAB
AgMRBAUhMQYSQVEHYXETIjKBCBRCkaGxwQkjM1LwFWJy0QoWJDThJfEXGBkaJicoKSo1Njc4OTpD
REVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoKDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ip
qrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uLj5OXm5+jp6vLz9PX29/j5+v/aAAwDAQACEQMR
AD8A+PKMUUCqEGKUCnYp8UE0ozFBLIPVIyf5UwIqKtf2fqHX+z7z/vw3+FPXS9TYZXTL5h6iBv8A
CkFinSVeOk6qoGdKvhnpm3bn9KcNG1jOP7Jv8+n2dqAM+l/CtWLw9r8hxHoWpMf+vdqmPhPxOASf
D+o4/wCuNAGIOtLWyvhXxMylhoGo4H/TE0R+FvEkkjxpod+XQAsPL5ANAGMaK3z4M8Vhdx8O34GM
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
jzj+dJ/a16B/rmooouIT+1rw/wDLZvzpP7UvP+ezCiigYh1O8zjzj+dIdTvMczN+dFFADW1C5YYM
rfnVeSaR/vOTRRSERk0hNFFDAqyffb602iioKP/ZCmVuZHN0cmVhbQplbmRvYmoKMTUgMCBvYmoK
PDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRoIDY0MAovSGVpZ2h0IDM2MAov
Q29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVudCA4Ci9GaWx0ZXIg
L0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDQzMTY1Pj4gc3RyZWFtCv/Y/+AA
EEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMFBAQEBQUFBgcMCAcHBwcPCwsJDBEPEhIRDxERExYc
FxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e/9sAQwEFBQUHBgcOCAgOHhQRFB4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e/8AAEQgBaAKAAwEiAAIRAQMR
Af/EAB8AAAEFAQEBAQEBAAAAAAAAAAABAgMEBQYHCAkKC//EALUQAAIBAwMCBAMFBQQEAAABfQEC
AwAEEQUSITFBBhNRYQcicRQygZGhCCNCscEVUtHwJDNicoIJChYXGBkaJSYnKCkqNDU2Nzg5OkNE
RUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6g4SFhoeIiYqSk5SVlpeYmZqio6Slpqeoqaqy
s7S1tre4ubrCw8TFxsfIycrS09TV1tfY2drh4uPk5ebn6Onq8fLz9PX29/j5+v/EAB8BAAMBAQEB
AQEBAQEAAAAAAAABAgMEBQYHCAkKC//EALURAAIBAgQEAwQHBQQEAAECdwABAgMRBAUhMQYSQVEH
YXETIjKBCBRCkaGxwQkjM1LwFWJy0QoWJDThJfEXGBkaJicoKSo1Njc4OTpDREVGR0hJSlNUVVZX
WFlaY2RlZmdoaWpzdHV2d3h5eoKDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLD
xMXGx8jJytLT1NXW19jZ2uLj5OXm5+jp6vLz9PX29/j5+v/aAAwDAQACEQMRAD8A+PKKKMVZIUAU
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
H1pQx9TRRRcBd5/vGjec9TRRRcADt6ml8xvU0UU7gKJX9T+dHmt6n86KKYCiVv7x/OlEr/3j+dFF
A7CGV/7x/Ojznz94/nRRQKweY/8AfNHmyZGWP50UUh2FMjY4Y5+tJ5j8fMaKKAsL5r+po81v7xoo
poLCea3940qyvydx/OiigQGVx/GfzoE74xuNFFADhM/XcaDPJ/fP50UUAL58h/jb86BPIP42/Oii
kAvnyf8APRsfWg3Ev/PRqKKAAXMo/wCWjUG4l/vk0UUBYQXEvHzmg3EnXe350UUwD7RJ18xvzo+0
SnnefzoooABcy5Pzmj7RKerGiikAefJn75pPPlz980UUAKJ5P77fnQJ5P77fnRRQAefJ/fb86PtE
n98/nRRTAX7TN/z0P50ouZgOJG/OiikAfbJwMeY350fa58f6xvzoopgKLuf/AJ6NR9sn/wCejUUU
gEF3P3kb86Ptc4/5at+dFFACC7nz/rG/Onfa5/8Anq350UUAIbqfn94x/Gk+1TH/AJaN+dFFO4B9
rn/56n86Q3c/TzGoooAPtk//AD0b86X7ZP18xvzoooAPts+f9a350pvJxg+aaKKAAX1x/wA9W/Ol
+3XH/PVvzoooAPt9x/z1b86Pt9x/z2aiimADULkf8tmpRf3P/PZvzoopMBDf3PTzmpPt91/z2aii
mgEF9c5/1ppTe3OP9a1FFJjSGm8uM/61vzpGvJ/+erfnRRQAhvJz1kJqF5GY8sTRRQIaabRRUsCt
J99vrTaKKko//9kKZW5kc3RyZWFtCmVuZG9iagoxNiAwIG9iago8PC9UeXBlIC9YT2JqZWN0Ci9T
dWJ0eXBlIC9JbWFnZQovV2lkdGggNjQwCi9IZWlnaHQgMzYwCi9Db2xvclNwYWNlIFsvSUNDQmFz
ZWQgNyAwIFJdCi9CaXRzUGVyQ29tcG9uZW50IDgKL0ZpbHRlciAvRENURGVjb2RlCi9Db2xvclRy
YW5zZm9ybSAwCi9MZW5ndGggNDE4NDk+PiBzdHJlYW0K/9j/4AAQSkZJRgABAQAAAQABAAD/2wBD
AAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExci
JCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAFoAoADASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAA
AAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKB
kaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZn
aGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT
1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcI
CQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAV
YnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6
goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk
5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwD48oooqiQoxS9aUYFMBKKXI9RSfL/eH50rjCij
K/3h+dKCn94fnTASilLIP4h+dJuT+8v50gsKKWm7kH8Q/OnblPcUWCwlFLkf3hSjnpk/QE0WASk7
9Kdtb+63/fJpwjkxnypSPXYcfyp2AZQaXIzgnB9DxR+VFgEpAKfQBnuKLANx3op3HqKTj1H50AJR
Toyu7aSv50hK/wB5fzoCwlFGV/vD86Nyf3h+dABRRuQfxL+dG6P+8v50BYKKAyf31/Ojcn99fzoC
wUUoZWOFO4nsOTWjDoWuTxCWHRdRkj7MtsxB/SgLGbRWnZ6Brl5v+y6NfzeWdr7IT8p9DU6eFvEz
sVXw9qe4df3BpBYxaK2T4V8TA4Ph3VM/9e5qI+HteSZYX0PUhIwJVfs7ZIFMZmUhrV/4R3xBux/Y
WpknsLZqX/hHPEIDE6BqgC9c2zcUCsZNFaw8N+I9u4aBqZU/9O7U5fDPiRztHh7VCf8Ar3agDHpQ
M1sSeFvEiHDeH9TB/wCvc00eG/ERO1NA1Mn/AK92oAySKStr/hFfE+Mnw9qf/gOaSPwn4okOE8Pa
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
+7a//OHtx998evvup7+vX9TbF40KF63sxbjbJ/ufmvWn+TfrjxX8sV1/bOqPnYE/pvXH1rnyZQ1/
7NYfk/Prjy0es19/7GIav7zE6O1liYl0np8UbyvRN9ZZ++2//PF39cuBTZw114lbl+I2P9e2ujym
tjlT2m7UXn+nS9uNqNxm6/duY29/l3t1YezVhbFXF8ZeXRh7dWHstf1d7jXu0Bp3aI07tMYdWuMO
rbGn1ao49Hpra3u9tnW93n7X9npt63rtfpd7zb/oe722db3mtr7X6++6XnNb32v7O6lsuDIkEwxx
40Zv7RmCIW1fDEpdEt6QukilpG+/9Q7/tsgbnSck/5jw5tVV4qR0/OUqcTzdfuzu/LhKHF2+fIe+
InFsXCfD3xlzkThEdh1GwD8uQsSp8mUsJHVZY+fN+uOEf1yWz9t1UVw6R+4ZpoOCcZkxVk67Lr9x
eZHKjrkusnF5kUvTdSmbX90WzLi8YGUL6fKr+vXb5Oem+q3bFOcXQ91TqvyqbsfbdOWmVJpuk5Jf
TGy7B6d6apwaqHFqoKb51Y0apwZqnBqocWqgxqmBGqcGapwaqHGqoyb4nprgB2qCH6hpfnWjJviB
mvyrjprc1FGTX+yoyb/qqMlNHTX5RU5NVLqjJrd01OSmjpr2V1dqclNHzfVXLTXXppaa64stNddf
tdRcm1pqri821Jh+bXJLT40Z1qb91Y0aM6zN9VcdNWZYm+uLHTVmWJtrU0eN6dfGmZ4aZwZqnBmo
aX51o8aZgZr8q46a3NRRk1/sqMm/6qjJTR01+cWGmhB6akIYqAlhoKb51Y2aEAZq8q86anJTR01+
saMm/6qjJjd11OQXa9OjxoRhh4JkWmuCdPKXxVy1hDLWXb85NJaP/sP//vM///Uv//7zX7dvF53+
8ae37z7TRfvFu3wEi5effv+mb+ey/J/V2l5++tPb90pZ9avLT//rTfvFBUrZileXn/7H5XulzKfr
E7/oFEzyensQbq/YJRqXYoz9Kz/+9LZo5dJl0dqGy6KzIZZpGRrv0GI5Le6izXI7T/qBFqq0uGv3
MZ8lraY6LLoNyy5Exhm1UUJ+JTFqQ8ZutDtzfRAWF1VIzh6/QR/XN6KziozfHsT1gTdW27iNyobS
h48+uW1U2pdPRWuVYtP740qfNs4qZ+oDZVcCk43epO2BK8Ml5yhQOh6V04iOMtzonSYTj/uAo8Kd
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
GgbSVyNutQs2sQxgkBdq5J4mEzwbLUTs5lGPB1Z2entgtkLL0ZwemuGKLLbI2aoxKjy/g2TWTlxS
hpjfpYE3A7tXCK3rRl45kpwL0YOVr9wSklbBD367kakbOrh/g/OVMfsHKixj+NlzDZ+1S6SslSTo
Jt+0frzIumPzizix+RSSMXy4Jmd+nBtuc9KCZ5fnZMwML9xkTNy7zp1lSdgLbR3AKskZTIY2wz4a
hnPjRfYDhuMnX/WhrIdJRAj4CmnHhztAM2zNNb9x2qx54n08x6KNYEBQIEbd0LlbxD5BEzgEGR4I
8xSLyvqABHI9SGq8AX5ln1xEeFcPRjOCGjc9qJmv/QEMpubiy468MWPFzpRwWRKZl5hLBhMIHKG5
zf8AzoNAGCdHTnJW1LX2wseiI2/pQA+tBl0ZqPMMNqhY8wC+kcCDr2o71/SxJqZASXIsgnAHNKSQ
aYlHVVLzJOvTzv2LnT4wpDJv3827Fria4iYvtO8w6WgJbeE4Ml5pnjK4MJY2iSRMfaKPGlvuHkxV
I3+IiZnG9MoRMLvqS+b0g+DlvP8YTYmMSZQbwtt//OntH9/+8Ypt/H/DJkmVCmVuZHN0cmVhbQpl
bmRvYmoKMiAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAv
VGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+Ci9Y
T2JqZWN0IDw8L1g2IDYgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVk
aWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgOCAwIFIKL1N0cnVjdFBh
cmVudHMgMAovVGFicyAvUwovUGFyZW50IDIwIDAgUj4+CmVuZG9iago5IDAgb2JqCjw8L1R5cGUg
L1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAv
SW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSCi9HMTAgMTAgMCBSCi9HMTEgMTEgMCBSPj4K
L0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYg
ODQxLjkxOTk4XQovQ29udGVudHMgMTIgMCBSCi9TdHJ1Y3RQYXJlbnRzIDEKL1RhYnMgL1MKL1Bh
cmVudCAyMCAwIFI+PgplbmRvYmoKMTMgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8
L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUg
PDwvRzMgMyAwIFIKL0cxMCAxMCAwIFI+PgovWE9iamVjdCA8PC9YMTQgMTQgMCBSCi9YMTUgMTUg
MCBSCi9YMTYgMTYgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFC
b3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTcgMCBSCi9TdHJ1Y3RQYXJl
bnRzIDIKL1RhYnMgL1MKL1BhcmVudCAyMCAwIFI+PgplbmRvYmoKMTggMCBvYmoKPDwvVHlwZSAv
UGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9J
bWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFI+PgovRm9udCA8PC9GNCA0IDAgUgovRjUgNSAw
IFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250ZW50cyAxOSAw
IFIKL1N0cnVjdFBhcmVudHMgMwovVGFicyAvUwovUGFyZW50IDIwIDAgUj4+CmVuZG9iagoyMCAw
IG9iago8PC9UeXBlIC9QYWdlcwovQ291bnQgNAovS2lkcyBbMiAwIFIgOSAwIFIgMTMgMCBSIDE4
IDAgUl0+PgplbmRvYmoKMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIzIDAgUgovUGcgMiAwIFIKL0sgNz4+CmVuZG9iagoyMyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9IMQovUCAyMiAwIFIKL0sgMjQgMCBSPj4KZW5kb2JqCjI2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNSAwIFIKL1BnIDIgMCBSCi9LIDg+Pgpl
bmRvYmoKMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAg
UgovSyAyNiAwIFI+PgplbmRvYmoKMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI3IDAgUgovUGcgMiAwIFIKL0sgOT4+CmVuZG9iagoyNyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyAyOCAwIFI+PgplbmRvYmoKMzEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMwIDAgUgovUGcgMiAwIFIKL0sgMTA+Pgpl
bmRvYmoKMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwIDAg
UgovUGcgMiAwIFIKL0sgMTE+PgplbmRvYmoKMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDMwIDAgUgovUGcgMiAwIFIKL0sgMTI+PgplbmRvYmoKMzAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjkgMCBSCi9LIFszMSAwIFIgMzIgMCBSIDMz
IDAgUl0+PgplbmRvYmoKMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDM0
IDAgUgovUGcgMiAwIFIKL0sgMTM+PgplbmRvYmoKMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDM0IDAgUgovUGcgMiAwIFIKL0sgMTQ+PgplbmRvYmoKMzcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0IDAgUgovUGcgMiAwIFIK
L0sgMTU+PgplbmRvYmoKMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM0IDAgUgovUGcgMiAwIFIKL0sgMTY+PgplbmRvYmoKMzkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0IDAgUgovUGcgMiAwIFIKL0sgMTc+PgplbmRvYmoK
NDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0IDAgUgovUGcg
MiAwIFIKL0sgMTg+PgplbmRvYmoKNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDM0IDAgUgovUGcgMiAwIFIKL0sgMTk+PgplbmRvYmoKMzQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjkgMCBSCi9LIFszNSAwIFIgMzYgMCBSIDM3IDAgUiAz
OCAwIFIgMzkgMCBSIDQwIDAgUiA0MSAwIFJdPj4KZW5kb2JqCjI5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0wKL1AgMjIgMCBSCi9LIFszMCAwIFIgMzQgMCBSXQovQSBbPDwvTyAvTGlz
dAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iago0MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDIgMCBSCi9QZyAyIDAgUgovSyAyMD4+CmVuZG9iago0
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDIgMCBSCi9QZyAy
IDAgUgovSyAyMT4+CmVuZG9iago0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9Q
IDIyIDAgUgovSyBbNDMgMCBSIDQ0IDAgUl0+PgplbmRvYmoKNDYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1IDAgUgovUGcgMiAwIFIKL0sgMjI+PgplbmRvYmoK
NDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMiAwIFIKL0sgNDYgMCBSPj4K
ZW5kb2JqCjQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovQWx0IChSaWNv
Y2hlVDNLIHBlZGFsKQovUCAyMiAwIFIKL1BnIDIgMCBSCi9LIDIzPj4KZW5kb2JqCjQ5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0OCAwIFIKL1BnIDIgMCBSCi9L
IDI0Pj4KZW5kb2JqCjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIyIDAg
UgovUGcgMiAwIFIKL0sgWzAgNDkgMCBSXT4+CmVuZG9iago1MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTIgMCBSCi9QZyAyIDAgUgovSyAyNT4+CmVuZG9iago1
MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA1MSAwIFIKL1BnIDIgMCBSCi9L
IFsxIDUzIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwNDIp
Pj4KZW5kb2JqCjU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1
NCAwIFIKL1BnIDIgMCBSCi9LIDI2Pj4KZW5kb2JqCjU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RICi9QIDUxIDAgUgovUGcgMiAwIFIKL0sgWzIgNTUgMCBSXQovQSBbPDwvTyAvVGFi
bGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDA0NCk+PgplbmRvYmoKNTcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU2IDAgUgovUGcgMiAwIFIKL0sgMjc+Pgpl
bmRvYmoKNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgNTEgMCBSCi9QZyAy
IDAgUgovSyBbMyA1NyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAw
MDAwMDQ2KT4+CmVuZG9iago1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1
MCAwIFIKL0sgWzUyIDAgUiA1NCAwIFIgNTYgMCBSXT4+CmVuZG9iago2MCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTkgMCBSCi9QZyAyIDAgUgovSyAyOD4+CmVu
ZG9iago1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1OCAwIFIKL1BnIDIg
MCBSCi9LIFs0IDYwIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQy
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+
CmVuZG9iago1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MCAwIFIKL0sg
NTkgMCBSPj4KZW5kb2JqCjYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA2MiAwIFIKL1BnIDIgMCBSCi9LIDI5Pj4KZW5kb2JqCjYyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDYxIDAgUgovSyA2MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNjQgMCBSCi9QZyAyIDAgUgovSyAzMD4+CmVuZG9iago2NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MSAwIFIKL0sgNjUgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY2IDAgUgovUGcgMiAwIFIKL0sgMzE+PgplbmRvYmoK
NjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjEgMCBSCi9LIDY3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjYxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBbNjIgMCBSIDY0IDAgUiA2NiAw
IFJdPj4KZW5kb2JqCjcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA2OSAwIFIKL1BnIDIgMCBSCi9LIDMyPj4KZW5kb2JqCjY5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDY4IDAgUgovSyA3MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNzEgMCBSCi9QZyAyIDAgUgovSyAzMz4+CmVuZG9iago3MSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2OCAwIFIKL0sgNzIgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDczIDAgUgovUGcgMiAwIFIKL0sgMzQ+PgplbmRvYmoKNzMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjggMCBSCi9LIDc0IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjY4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBbNjkgMCBSIDcxIDAgUiA3MyAwIFJd
Pj4KZW5kb2JqCjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3
NiAwIFIKL1BnIDIgMCBSCi9LIDM1Pj4KZW5kb2JqCjc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDc1IDAgUgovSyA3NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNzggMCBSCi9QZyAyIDAgUgovSyAzNj4+CmVuZG9iago3OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NSAwIFIKL0sgNzkgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDgwIDAgUgovUGcgMiAwIFIKL0sgMzc+PgplbmRvYmoKODAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzUgMCBSCi9LIDgxIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjc1IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBbNzYgMCBSIDc4IDAgUiA4MCAwIFJdPj4K
ZW5kb2JqCjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4MyAw
IFIKL1BnIDIgMCBSCi9LIDM4Pj4KZW5kb2JqCjgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDgyIDAgUgovUGcgMiAwIFIKL0sgWzUgODQgMCBSXQovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RSCi9QIDUwIDAgUgovSyA4MyAwIFI+PgplbmRvYmoKODcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg2IDAgUgovUGcgOSAwIFIKL0sgND4+CmVuZG9i
ago4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NSAwIFIKL0sgODcgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODkgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg4IDAgUgovUGcgOSAwIFIKL0sg
NT4+CmVuZG9iago4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NSAwIFIK
L0sgODkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
OTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDkwIDAgUgovUGcg
OSAwIFIKL0sgNj4+CmVuZG9iago5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA4NSAwIFIKL0sgOTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9L
IFs4NiAwIFIgODggMCBSIDkwIDAgUl0+PgplbmRvYmoKOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDkzIDAgUgovUGcgOSAwIFIKL0sgNz4+CmVuZG9iago5MyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5MiAwIFIKL0sgOTQgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTYgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk1IDAgUgovUGcgOSAwIFIKL0sgOD4+CmVu
ZG9iago5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5MiAwIFIKL0sgOTYg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk3IDAgUgovUGcgOSAwIFIK
L0sgOT4+CmVuZG9iago5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5MiAw
IFIKL0sgOTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9LIFs5MyAw
IFIgOTUgMCBSIDk3IDAgUl0+PgplbmRvYmoKMTAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxMDAgMCBSCi9QZyA5IDAgUgovSyAxMD4+CmVuZG9iagoxMDAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTkgMCBSCi9LIDEwMSAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwMiAwIFIKL1BnIDkgMCBSCi9LIDExPj4K
ZW5kb2JqCjEwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5OSAwIFIKL0sg
MTAzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEw
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTA0IDAgUgovUGcg
OSAwIFIKL0sgMTI+PgplbmRvYmoKMTA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDk5IDAgUgovSyAxMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBS
Ci9LIFsxMDAgMCBSIDEwMiAwIFIgMTA0IDAgUl0+PgplbmRvYmoKMTA4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDcgMCBSCi9QZyA5IDAgUgovSyAxMz4+CmVu
ZG9iagoxMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTA2IDAgUgovUGcg
OSAwIFIKL0sgWzAgMTA4IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+
XT4+CmVuZG9iagoxMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBS
Ci9LIDEwNyAwIFI+PgplbmRvYmoKMTExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxMTAgMCBSCi9QZyA5IDAgUgovSyAxND4+CmVuZG9iagoxMTAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTA5IDAgUgovSyAxMTEgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTEzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTIgMCBSCi9QZyA5IDAgUgovSyAxNT4+CmVuZG9i
agoxMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTA5IDAgUgovSyAxMTMg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTE1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTQgMCBSCi9QZyA5IDAg
UgovSyAxNj4+CmVuZG9iagoxMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDExNCAwIFIKL1BnIDkgMCBSCi9LIDE3Pj4KZW5kb2JqCjExNyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE0IDAgUgovUGcgOSAwIFIKL0sgMTg+Pgpl
bmRvYmoKMTE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTQg
MCBSCi9QZyA5IDAgUgovSyAxOT4+CmVuZG9iagoxMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMTA5IDAgUgovSyBbMTE1IDAgUiAxMTYgMCBSIDExNyAwIFIgMTE4IDAgUl0K
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDkgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9LIFsxMTAgMCBSIDExMiAwIFIg
MTE0IDAgUl0+PgplbmRvYmoKMTIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAxMjAgMCBSCi9QZyA5IDAgUgovSyAyMD4+CmVuZG9iagoxMjAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTE5IDAgUgovSyAxMjEgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTIzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjIgMCBSCi9QZyA5IDAgUgovSyAyMT4+CmVuZG9iagox
MjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTE5IDAgUgovSyAxMjMgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjQgMCBSCi9QZyA5IDAgUgov
SyAyMj4+CmVuZG9iagoxMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTE5
IDAgUgovSyAxMjUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0Nild
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMTE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBb
MTIwIDAgUiAxMjIgMCBSIDEyNCAwIFJdPj4KZW5kb2JqCjEyOCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI3IDAgUgovUGcgOSAwIFIKL0sgMjM+PgplbmRvYmoK
MTI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyNiAwIFIKL0sgMTI4IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzMCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI5IDAgUgovUGcgOSAwIFIK
L0sgMjQ+PgplbmRvYmoKMTI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEy
NiAwIFIKL0sgMTMwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjEzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTMx
IDAgUgovUGcgOSAwIFIKL0sgMjU+PgplbmRvYmoKMTMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDEyNiAwIFIKL0sgMTMyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
UgovUCA1MCAwIFIKL0sgWzEyNyAwIFIgMTI5IDAgUiAxMzEgMCBSXT4+CmVuZG9iagoxMzUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzNCAwIFIKL1BnIDkgMCBS
Ci9LIDI2Pj4KZW5kb2JqCjEzNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAx
MzMgMCBSCi9LIDEzNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQy
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoxMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEz
NiAwIFIKL1BnIDkgMCBSCi9LIDI3Pj4KZW5kb2JqCjEzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAxMzMgMCBSCi9LIDEzNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDEzOCAwIFIKL1BnIDkgMCBSCi9LIDI4Pj4KZW5kb2JqCjEzOCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMzMgMCBSCi9LIDEzOSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9LIFsxMzQgMCBSIDEzNiAwIFIgMTM4IDAgUl0+
PgplbmRvYmoKMTQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
NDEgMCBSCi9QZyA5IDAgUgovSyAyOT4+CmVuZG9iagoxNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTQwIDAgUgovSyAxNDIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxNDMgMCBSCi9QZyA5IDAgUgovSyAzMD4+CmVuZG9iagoxNDMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTQwIDAgUgovSyAxNDQgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTQ2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDUgMCBSCi9QZyA5IDAgUgovSyAzMT4+CmVu
ZG9iagoxNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTQwIDAgUgovSyAx
NDYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTQw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBbMTQxIDAgUiAx
NDMgMCBSIDE0NSAwIFJdPj4KZW5kb2JqCjE0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTQ4IDAgUgovUGcgOSAwIFIKL0sgMzI+PgplbmRvYmoKMTQ4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE0NyAwIFIKL1BnIDkgMCBSCi9LIFsxIDE0
OSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKMTQ3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyAxNDggMCBSPj4K
ZW5kb2JqCjE1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTUx
IDAgUgovUGcgOSAwIFIKL0sgMzM+PgplbmRvYmoKMTUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDE1MCAwIFIKL0sgMTUyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjE1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTUzIDAgUgovUGcgOSAwIFIKL0sgMzQ+PgplbmRvYmoKMTUzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE1MCAwIFIKL0sgMTU0IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE1NiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU1IDAgUgovUGcgOSAwIFIKL0sgMzU+PgplbmRv
YmoKMTU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE1MCAwIFIKL0sgMTU2
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE1MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MCAwIFIKL0sgWzE1MSAwIFIgMTUz
IDAgUiAxNTUgMCBSXT4+CmVuZG9iago1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
YWJsZQovUCAyMiAwIFIKL1BnIDIgMCBSCi9LIFs1MSAwIFIgNTggMCBSIDYxIDAgUiA2OCAwIFIg
NzUgMCBSIDgyIDAgUiA2IDg1IDAgUiA5MiAwIFIgOTkgMCBSIDEwNiAwIFIgMTA5IDAgUiAxMTkg
MCBSIDEyNiAwIFIgMTMzIDAgUiAxNDAgMCBSIDE0NyAwIFIgPDwvVHlwZSAvTUNSCi9QZyA5IDAg
UgovTUNJRCAyPj4gMTUwIDAgUl0+PgplbmRvYmoKMTU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxNTcgMCBSCi9QZyA5IDAgUgovSyAzNj4+CmVuZG9iagoxNTcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjIgMCBSCi9QZyA5IDAgUgovSyBb
MyAxNTggMCBSXT4+CmVuZG9iagoxNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDE1OSAwIFIKL1BnIDkgMCBSCi9LIDM3Pj4KZW5kb2JqCjE1OSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyAxNjAgMCBSPj4KZW5kb2JqCjE2MiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTYxIDAgUgovUGcgOSAw
IFIKL0sgMzg+PgplbmRvYmoKMTYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMiAwIFIKL0sgMTYyIDAgUj4+CmVuZG9iagoxNjMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sgMzk+PgplbmRvYmoK
MTY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL1Bn
IDkgMCBSCi9LIDQwPj4KZW5kb2JqCjE2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTY1IDAgUgovUGcgOSAwIFIKL0sgNDE+PgplbmRvYmoKMTY1IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL0sgMTY2IDAgUj4+CmVu
ZG9iagoxNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAg
UgovUGcgOSAwIFIKL0sgNDI+PgplbmRvYmoKMTY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyMiAwIFIKL1BnIDkgMCBSCi9LIDQzPj4KZW5kb2JqCjE3MCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTY5IDAgUgovUGcgOSAwIFIK
L0sgNDQ+PgplbmRvYmoKMTY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyMiAwIFIKL0sgMTcwIDAgUj4+CmVuZG9iagoxNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sgNDU+PgplbmRvYmoKMTcy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL1BnIDkg
MCBSCi9LIDQ2Pj4KZW5kb2JqCjE3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTczIDAgUgovUGcgOSAwIFIKL0sgNDc+PgplbmRvYmoKMTczIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL0sgMTc0IDAgUj4+CmVuZG9i
agoxNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgov
UGcgOSAwIFIKL0sgNDg+PgplbmRvYmoKMTc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyMiAwIFIKL1BnIDkgMCBSCi9LIDQ5Pj4KZW5kb2JqCjE3OCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc3IDAgUgovUGcgOSAwIFIKL0sg
NTA+PgplbmRvYmoKMTc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyMiAwIFIKL0sgMTc4IDAgUj4+CmVuZG9iagoxNzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sgNTE+PgplbmRvYmoKMTgwIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL1BnIDkgMCBS
Ci9LIDUyPj4KZW5kb2JqCjE4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1Ag
MTgyIDAgUgovUGcgOSAwIFIKL0sgNTM+PgplbmRvYmoKMTg0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAxODIgMCBSCi9QZyA5IDAgUgovSyA1ND4+CmVuZG9iagox
ODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4MiAwIFIKL1Bn
IDkgMCBSCi9LIDU1Pj4KZW5kb2JqCjE4MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9M
SQovUCAxODEgMCBSCi9LIFsxODMgMCBSIDE4NCAwIFIgMTg1IDAgUl0+PgplbmRvYmoKMTg3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxODYgMCBSCi9QZyAxMyAwIFIKL0sg
Mj4+CmVuZG9iagoxODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDE4NiAwIFIKL1BnIDEzIDAgUgovSyAzPj4KZW5kb2JqCjE4OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTg2IDAgUgovUGcgMTMgMCBSCi9LIDQ+PgplbmRvYmoK
MTg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE4MSAwIFIKL0sgWzE4NyAw
IFIgMTg4IDAgUiAxODkgMCBSXT4+CmVuZG9iagoxOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTGJsCi9QIDE5MCAwIFIKL1BnIDEzIDAgUgovSyA1Pj4KZW5kb2JqCjE5MiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkwIDAgUgovUGcgMTMgMCBSCi9L
IDY+PgplbmRvYmoKMTkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxOTAgMCBSCi9QZyAxMyAwIFIKL0sgNz4+CmVuZG9iagoxOTAgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTEkKL1AgMTgxIDAgUgovSyBbMTkxIDAgUiAxOTIgMCBSIDE5MyAwIFJdPj4K
ZW5kb2JqCjE5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTk0IDAgUgov
UGcgMTMgMCBSCi9LIDg+PgplbmRvYmoKMTk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxOTQgMCBSCi9QZyAxMyAwIFIKL0sgOT4+CmVuZG9iagoxOTcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5NCAwIFIKL1BnIDEzIDAgUgov
SyAxMD4+CmVuZG9iagoxOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTgx
IDAgUgovSyBbMTk1IDAgUiAxOTYgMCBSIDE5NyAwIFJdPj4KZW5kb2JqCjE4MSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDIyIDAgUgovSyBbMTgyIDAgUiAxODYgMCBSIDE5MCAw
IFIgMTk0IDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRv
YmoKMTk5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTggMCBS
Ci9QZyAxMyAwIFIKL0sgMTE+PgplbmRvYmoKMTk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0gyCi9QIDIyIDAgUgovUGcgMTMgMCBSCi9LIFswIDE5OSAwIFJdPj4KZW5kb2JqCjIwMiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjAxIDAgUgovUGcgMTMgMCBSCi9L
IDEyPj4KZW5kb2JqCjIwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjAxIDAgUgovUGcgMTMgMCBSCi9LIDEzPj4KZW5kb2JqCjIwNCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAxIDAgUgovUGcgMTMgMCBSCi9LIDE0Pj4KZW5k
b2JqCjIwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyMDAgMCBSCi9LIFsy
MDIgMCBSIDIwMyAwIFIgMjA0IDAgUl0+PgplbmRvYmoKMjA2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0xibAovUCAyMDUgMCBSCi9QZyAxMyAwIFIKL0sgMTU+PgplbmRvYmoKMjA3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDUgMCBSCi9QZyAxMyAw
IFIKL0sgMTY+PgplbmRvYmoKMjA4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMDUgMCBSCi9QZyAxMyAwIFIKL0sgMTc+PgplbmRvYmoKMjA1IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIwMCAwIFIKL0sgWzIwNiAwIFIgMjA3IDAgUiAyMDgg
MCBSXT4+CmVuZG9iagoyMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDIw
OSAwIFIKL1BnIDEzIDAgUgovSyAxOD4+CmVuZG9iagoyMTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwOSAwIFIKL1BnIDEzIDAgUgovSyAxOT4+CmVuZG9iagoy
MTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwOSAwIFIKL1Bn
IDEzIDAgUgovSyAyMD4+CmVuZG9iagoyMDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
TEkKL1AgMjAwIDAgUgovSyBbMjEwIDAgUiAyMTEgMCBSIDIxMiAwIFJdPj4KZW5kb2JqCjIxNCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjEzIDAgUgovUGcgMTMgMCBSCi9L
IDIxPj4KZW5kb2JqCjIxNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjEzIDAgUgovUGcgMTMgMCBSCi9LIDIyPj4KZW5kb2JqCjIxNiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjEzIDAgUgovUGcgMTMgMCBSCi9LIDIzPj4KZW5k
b2JqCjIxMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyMDAgMCBSCi9LIFsy
MTQgMCBSIDIxNSAwIFIgMjE2IDAgUl0+PgplbmRvYmoKMjE4IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0xibAovUCAyMTcgMCBSCi9QZyAxMyAwIFIKL0sgMjQ+PgplbmRvYmoKMjE5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTcgMCBSCi9QZyAxMyAw
IFIKL0sgMjU+PgplbmRvYmoKMjIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMTcgMCBSCi9QZyAxMyAwIFIKL0sgMjY+PgplbmRvYmoKMjE3IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIwMCAwIFIKL0sgWzIxOCAwIFIgMjE5IDAgUiAyMjAg
MCBSXT4+CmVuZG9iagoyMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAyMiAw
IFIKL0sgWzIwMSAwIFIgMjA1IDAgUiAyMDkgMCBSIDIxMyAwIFIgMjE3IDAgUl0KL0EgWzw8L08g
L0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRvYmoKMjIyIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjEgMCBSCi9QZyAxMyAwIFIKL0sgMjc+Pgpl
bmRvYmoKMjIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIyIDAgUgovUGcg
MTMgMCBSCi9LIFsxIDIyMiAwIFJdPj4KZW5kb2JqCjIyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIzIDAgUgovUGcgMTMgMCBSCi9LIDI4Pj4KZW5kb2JqCjIy
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyAyMjQgMCBSPj4K
ZW5kb2JqCjIyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjI1IDAg
UgovUGcgMTMgMCBSCi9LIDI5Pj4KZW5kb2JqCjIyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjI3IDAgUgovUGcgMTMgMCBSCi9LIDMwPj4KZW5kb2JqCjIyOSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjI3IDAgUgovUGcgMTMg
MCBSCi9LIDMxPj4KZW5kb2JqCjIyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9DYXB0
aW9uCi9QIDIyNSAwIFIKL0sgWzIyOCAwIFIgMjI5IDAgUl0+PgplbmRvYmoKMjI1IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyMiAwIFIKL0sgWzIyNiAwIFIgMjI3IDAg
Ul0+PgplbmRvYmoKMjMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAy
MzAgMCBSCi9QZyAxMyAwIFIKL0sgMzI+PgplbmRvYmoKMjMzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzIgMCBSCi9QZyAxMyAwIFIKL0sgMzM+PgplbmRvYmoK
MjM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzIgMCBSCi9Q
ZyAxMyAwIFIKL0sgMzQ+PgplbmRvYmoKMjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0NhcHRpb24KL1AgMjMwIDAgUgovSyBbMjMzIDAgUiAyMzQgMCBSXT4+CmVuZG9iagoyMzAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIyIDAgUgovSyBbMjMxIDAgUiAy
MzIgMCBSXT4+CmVuZG9iagoyMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJl
Ci9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyAzNT4+CmVuZG9iagoyMzggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzNyAwIFIKL1BnIDEzIDAgUgovSyAzNj4+CmVu
ZG9iagoyMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzNyAw
IFIKL1BnIDEzIDAgUgovSyAzNz4+CmVuZG9iagoyMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvQ2FwdGlvbgovUCAyMzUgMCBSCi9LIFsyMzggMCBSIDIzOSAwIFJdPj4KZW5kb2JqCjIz
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjIgMCBSCi9LIFsyMzYg
MCBSIDIzNyAwIFJdPj4KZW5kb2JqCjI0MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjQwIDAgUgovUGcgMTMgMCBSCi9LIDM4Pj4KZW5kb2JqCjI0MCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyAyNDEgMCBSPj4KZW5kb2JqCjI0
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQyIDAgUgovUGcg
MTggMCBSCi9LIDIyPj4KZW5kb2JqCjI0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9I
MgovUCAyMiAwIFIKL1BnIDE4IDAgUgovSyBbMCAyNDMgMCBSXT4+CmVuZG9iagoyNDUgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0NCAwIFIKL1BnIDE4IDAgUgov
SyAyMz4+CmVuZG9iagoyNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDI0NCAwIFIKL1BnIDE4IDAgUgovSyAyND4+CmVuZG9iagoyNDcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0NCAwIFIKL1BnIDE4IDAgUgovSyAyNT4+CmVu
ZG9iagoyNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMiAwIFIKL0sgWzI0
NSAwIFIgMjQ2IDAgUiAyNDcgMCBSXT4+CmVuZG9iagoyNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1MCAwIFIKL1BnIDE4IDAgUgovSyAyNj4+CmVuZG9iagoy
NTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjQ5IDAgUgovUGcgMTggMCBS
Ci9LIFsxIDI1MSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAw
Mjk1KT4+CmVuZG9iagoyNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDI1MiAwIFIKL1BnIDE4IDAgUgovSyAyNz4+CmVuZG9iagoyNTIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEgKL1AgMjQ5IDAgUgovUGcgMTggMCBSCi9LIFsyIDI1MyAwIFJdCi9B
IFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjk3KT4+CmVuZG9iagoyNTUg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1NCAwIFIKL1BnIDE4
IDAgUgovSyAyOD4+CmVuZG9iagoyNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgK
L1AgMjQ5IDAgUgovUGcgMTggMCBSCi9LIFszIDI1NSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2Nv
cGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dCi9JRCAobm9kZTAwMDAwMjk5KT4+CmVuZG9iagoyNTcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1NiAwIFIKL1BnIDE4IDAgUgovSyAyOT4+CmVuZG9i
agoyNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjQ5IDAgUgovUGcgMTgg
MCBSCi9LIFs0IDI1NyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAw
MDAwMzAxKT4+CmVuZG9iagoyNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI1OCAwIFIKL1BnIDE4IDAgUgovSyAzMD4+CmVuZG9iagoyNTggMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjQ5IDAgUgovUGcgMTggMCBSCi9LIFs1IDI1OSAwIFJd
Ci9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMzAzKT4+CmVuZG9iagoy
NjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2MCAwIFIKL1Bn
IDE4IDAgUgovSyAzMT4+CmVuZG9iagoyNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgMjQ5IDAgUgovUGcgMTggMCBSCi9LIFs2IDI2MSAwIFJdCi9BIFs8PC9PIC9UYWJsZQov
U2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMzA1KT4+CmVuZG9iagoyNDkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgMjQ4IDAgUgovSyBbMjUwIDAgUiAyNTIgMCBSIDI1NCAwIFIg
MjU2IDAgUiAyNTggMCBSIDI2MCAwIFJdPj4KZW5kb2JqCjI2NCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjYzIDAgUgovUGcgMTggMCBSCi9LIDMyPj4KZW5kb2Jq
CjI2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNjIgMCBSCi9LIDI2NCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk1KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2NSAwIFIKL1BnIDE4IDAg
UgovSyAzMz4+CmVuZG9iagoyNjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MjYyIDAgUgovSyAyNjYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5
NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
NjcgMCBSCi9QZyAxOCAwIFIKL0sgMzQ+PgplbmRvYmoKMjY3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDI2MiAwIFIKL0sgMjY4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAyOTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjY5IDAgUgovUGcgMTggMCBSCi9LIDM1Pj4KZW5kb2JqCjI2OSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNjIgMCBSCi9LIDI3MCAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzAxKV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3MSAwIFIKL1BnIDE4IDAgUgovSyAzNj4+
CmVuZG9iagoyNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjYyIDAgUgov
SyAyNzIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwMyldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
Mjc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzMgMCBSCi9Q
ZyAxOCAwIFIKL0sgMzc+PgplbmRvYmoKMjczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDI2MiAwIFIKL0sgMjc0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAzMDUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjI2MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAy
NDggMCBSCi9LIFsyNjMgMCBSIDI2NSAwIFIgMjY3IDAgUiAyNjkgMCBSIDI3MSAwIFIgMjczIDAg
Ul0+PgplbmRvYmoKMjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNzYgMCBSCi9QZyAxOCAwIFIKL0sgMzg+PgplbmRvYmoKMjc2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDI3NSAwIFIKL0sgMjc3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyOTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjc4IDAgUgovUGcgMTggMCBSCi9LIDM5Pj4KZW5kb2JqCjI3OCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzUgMCBSCi9LIDI3OSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4MCAwIFIKL1BnIDE4IDAgUgovSyA0
MD4+CmVuZG9iagoyODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc1IDAg
UgovSyAyODEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5OSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMjgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODIgMCBS
Ci9QZyAxOCAwIFIKL0sgNDE+PgplbmRvYmoKMjgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI3NSAwIFIKL0sgMjgzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAzMDEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjI4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjg0IDAgUgovUGcgMTggMCBSCi9LIDQyPj4KZW5kb2JqCjI4NCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzUgMCBSCi9LIDI4NSAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzAzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4NiAwIFIKL1BnIDE4IDAgUgovSyA0Mz4+CmVuZG9i
agoyODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjc1IDAgUgovSyAyODcg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwNSldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDI0OCAwIFIKL0sgWzI3NiAwIFIgMjc4
IDAgUiAyODAgMCBSIDI4MiAwIFIgMjg0IDAgUiAyODYgMCBSXT4+CmVuZG9iagoyOTAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4OSAwIFIKL1BnIDE4IDAgUgov
SyA0ND4+CmVuZG9iagoyODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjg4
IDAgUgovSyAyOTAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5NSld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMjkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTEg
MCBSCi9QZyAxOCAwIFIKL0sgNDU+PgplbmRvYmoKMjkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDI4OCAwIFIKL0sgMjkyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyOTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjkzIDAgUgovUGcgMTggMCBSCi9LIDQ2Pj4KZW5kb2JqCjI5MyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODggMCBSCi9LIDI5NCAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTYgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5NSAwIFIKL1BnIDE4IDAgUgovSyA0Nz4+CmVu
ZG9iagoyOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjg4IDAgUgovSyAy
OTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwMSldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjk4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTcgMCBSCi9QZyAx
OCAwIFIKL0sgNDg+PgplbmRvYmoKMjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDI4OCAwIFIKL0sgMjk4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAzMDMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjMwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjk5IDAgUgovUGcgMTggMCBSCi9LIDQ5Pj4KZW5kb2JqCjI5OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAyODggMCBSCi9LIDMwMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMzA1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgMjQ4IDAgUgovSyBbMjg5IDAgUiAyOTEgMCBSIDI5MyAwIFIgMjk1IDAgUiAy
OTcgMCBSIDI5OSAwIFJdPj4KZW5kb2JqCjMwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMzAyIDAgUgovUGcgMTggMCBSCi9LIDUwPj4KZW5kb2JqCjMwMiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDEgMCBSCi9LIDMwMyAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk1KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwNCAwIFIKL1BnIDE4IDAgUgovSyA1MT4+
CmVuZG9iagozMDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAxIDAgUgov
SyAzMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5NyldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MzA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDYgMCBSCi9Q
ZyAxOCAwIFIKL0sgNTI+PgplbmRvYmoKMzA2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDMwMSAwIFIKL0sgMzA3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAyOTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjMwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMzA4IDAgUgovUGcgMTggMCBSCi9LIDUzPj4KZW5kb2JqCjMwOCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDEgMCBSCi9LIDMwOSAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMzAxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxMCAwIFIKL1BnIDE4IDAgUgovSyA1ND4+CmVuZG9iagoz
MTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzAxIDAgUgovSyAzMTEgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwMyldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzEzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTIgMCBSCi9QZyAxOCAwIFIK
L0sgNTU+PgplbmRvYmoKMzEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMw
MSAwIFIKL0sgMzEzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDUp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjMwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyNDggMCBSCi9L
IFszMDIgMCBSIDMwNCAwIFIgMzA2IDAgUiAzMDggMCBSIDMxMCAwIFIgMzEyIDAgUl0+PgplbmRv
YmoKMjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDIyIDAgUgovUGcg
MTggMCBSCi9LIFsyNDkgMCBSIDcgMjYyIDAgUiAyNzUgMCBSIDI4OCAwIFIgMzAxIDAgUl0+Pgpl
bmRvYmoKMzE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzMTUgMCBSCi9Q
ZyAxOCAwIFIKL0sgNTY+PgplbmRvYmoKMzE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzMTUgMCBSCi9QZyAxOCAwIFIKL0sgNTc+PgplbmRvYmoKMzE4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTUgMCBSCi9QZyAxOCAwIFIK
L0sgNTg+PgplbmRvYmoKMzE1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDMx
NCAwIFIKL0sgWzMxNiAwIFIgMzE3IDAgUiAzMTggMCBSXT4+CmVuZG9iagozMjAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMxOSAwIFIKL1BnIDE4IDAgUgovSyA1OT4+CmVu
ZG9iagozMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxOSAw
IFIKL1BnIDE4IDAgUgovSyA2MD4+CmVuZG9iagozMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDMxOSAwIFIKL1BnIDE4IDAgUgovSyA2MT4+CmVuZG9iagozMTkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMzE0IDAgUgovSyBbMzIwIDAgUiAz
MjEgMCBSIDMyMiAwIFJdPj4KZW5kb2JqCjMyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MYmwKL1AgMzIzIDAgUgovUGcgMTggMCBSCi9LIDYyPj4KZW5kb2JqCjMyNSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIzIDAgUgovUGcgMTggMCBSCi9LIDYz
Pj4KZW5kb2JqCjMyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzIzIDAgUgovUGcgMTggMCBSCi9LIDY0Pj4KZW5kb2JqCjMyMyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MSQovUCAzMTQgMCBSCi9LIFszMjQgMCBSIDMyNSAwIFIgMzI2IDAgUl0+Pgpl
bmRvYmoKMzI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzMjcgMCBSCi9Q
ZyAxOCAwIFIKL0sgNjU+PgplbmRvYmoKMzI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzMjcgMCBSCi9QZyAxOCAwIFIKL0sgNjY+PgplbmRvYmoKMzMwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjcgMCBSCi9QZyAxOCAwIFIK
L0sgNjc+PgplbmRvYmoKMzMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzMjcgMCBSCi9QZyAxOCAwIFIKL0sgNjg+PgplbmRvYmoKMzMyIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjcgMCBSCi9QZyAxOCAwIFIKL0sgNjk+Pgpl
bmRvYmoKMzI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDMxNCAwIFIKL0sg
WzMyOCAwIFIgMzI5IDAgUiAzMzAgMCBSIDMzMSAwIFIgMzMyIDAgUl0+PgplbmRvYmoKMzM0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzMzMgMCBSCi9QZyAxOCAwIFIKL0sg
NzA+PgplbmRvYmoKMzM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMzMgMCBSCi9QZyAxOCAwIFIKL0sgNzE+PgplbmRvYmoKMzM2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzMgMCBSCi9QZyAxOCAwIFIKL0sgNzI+PgplbmRv
YmoKMzMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDMxNCAwIFIKL0sgWzMz
NCAwIFIgMzM1IDAgUiAzMzYgMCBSXT4+CmVuZG9iagozMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTGJsCi9QIDMzNyAwIFIKL1BnIDE4IDAgUgovSyA3Mz4+CmVuZG9iagozMzkgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNyAwIFIKL1BnIDE4IDAg
UgovSyA3ND4+CmVuZG9iagozNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDMzNyAwIFIKL1BnIDE4IDAgUgovSyA3NT4+CmVuZG9iagozNDEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNyAwIFIKL1BnIDE4IDAgUgovSyA3Nj4+
CmVuZG9iagozNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMz
NyAwIFIKL1BnIDE4IDAgUgovSyA3Nz4+CmVuZG9iagozMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTEkKL1AgMzE0IDAgUgovSyBbMzM4IDAgUiAzMzkgMCBSIDM0MCAwIFIgMzQxIDAg
UiAzNDIgMCBSXT4+CmVuZG9iagozMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAov
UCAyMiAwIFIKL0sgWzMxNSAwIFIgMzE5IDAgUiAzMjMgMCBSIDMyNyAwIFIgMzMzIDAgUiAzMzcg
MCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iagozNDQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0MyAwIFIKL1BnIDE4
IDAgUgovSyA3OD4+CmVuZG9iagozNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIK
L1AgMjIgMCBSCi9QZyAxOCAwIFIKL0sgWzggMzQ0IDAgUl0+PgplbmRvYmoKMzQ2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDUgMCBSCi9QZyAxOCAwIFIKL0sg
Nzk+PgplbmRvYmoKMzQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBS
Ci9LIDM0NiAwIFI+PgplbmRvYmoKMzUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNDkgMCBSCi9QZyAxOCAwIFIKL0sgODA+PgplbmRvYmoKMzQ5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0OCAwIFIKL1BnIDE4IDAgUgovSyBbOSAzNTAg
MCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDQwNCk+PgplbmRv
YmoKMzUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTEgMCBS
Ci9QZyAxOCAwIFIKL0sgODE+PgplbmRvYmoKMzUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RICi9QIDM0OCAwIFIKL1BnIDE4IDAgUgovSyBbMTAgMzUyIDAgUl0KL0EgWzw8L08gL1Rh
YmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MDYpPj4KZW5kb2JqCjM1NCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzUzIDAgUgovUGcgMTggMCBSCi9LIDgy
Pj4KZW5kb2JqCjM1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAzNDggMCBS
Ci9QZyAxOCAwIFIKL0sgWzExIDM1NCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVt
bj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9J
RCAobm9kZTAwMDAwNDA4KT4+CmVuZG9iagozNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM1NSAwIFIKL1BnIDE4IDAgUgovSyA4Mz4+CmVuZG9iagozNTUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzQ4IDAgUgovUGcgMTggMCBSCi9LIFsx
MiAzNTYgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDQxMCk+
PgplbmRvYmoKMzU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
NTcgMCBSCi9QZyAxOCAwIFIKL0sgODQ+PgplbmRvYmoKMzU3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RICi9QIDM0OCAwIFIKL1BnIDE4IDAgUgovSyBbMTMgMzU4IDAgUl0KL0EgWzw8
L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MTIpPj4KZW5kb2JqCjM2MCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU5IDAgUgovUGcgMTggMCBS
Ci9LIDg1Pj4KZW5kb2JqCjM1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAz
NDggMCBSCi9QZyAxOCAwIFIKL0sgWzE0IDM2MCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUg
L0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dCi9JRCAobm9kZTAwMDAwNDE0KT4+CmVuZG9iagozNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MSAwIFIKL1BnIDE4IDAgUgovSyA4Nj4+CmVuZG9iagoz
NjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzQ4IDAgUgovUGcgMTggMCBS
Ci9LIFsxNSAzNjIgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAw
MDQxNik+PgplbmRvYmoKMzY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzNjMgMCBSCi9QZyAxOCAwIFIKL0sgODc+PgplbmRvYmoKMzYzIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0OCAwIFIKL1BnIDE4IDAgUgovSyBbMTYgMzY0IDAgUl0K
L0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MTgpPj4KZW5kb2JqCjM2
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY1IDAgUgovUGcg
MTggMCBSCi9LIDg4Pj4KZW5kb2JqCjM2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
SAovUCAzNDggMCBSCi9QZyAxOCAwIFIKL0sgWzE3IDM2NiAwIFJdCi9BIFs8PC9PIC9UYWJsZQov
U2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDIwKT4+CmVuZG9iagozNjggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2NyAwIFIKL1BnIDE4IDAgUgovSyA4OT4+CmVu
ZG9iagozNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzQ4IDAgUgovUGcg
MTggMCBSCi9LIFsxOCAzNjggMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5v
ZGUwMDAwMDQyMik+PgplbmRvYmoKMzcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNjkgMCBSCi9QZyAxOCAwIFIKL0sgOTA+PgplbmRvYmoKMzY5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0OCAwIFIKL1BnIDE4IDAgUgovSyBbMTkgMzcw
IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MjQpPj4KZW5k
b2JqCjM0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzNDcgMCBSCi9LIFsz
NDkgMCBSIDM1MSAwIFIgMzUzIDAgUiAzNTUgMCBSIDM1NyAwIFIgMzU5IDAgUiAzNjEgMCBSIDM2
MyAwIFIgMzY1IDAgUiAzNjcgMCBSIDM2OSAwIFJdPj4KZW5kb2JqCjM3MyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzcyIDAgUgovUGcgMTggMCBSCi9LIDkxPj4K
ZW5kb2JqCjM3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzEgMCBSCi9L
IDM3MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA0KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoz
NzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM3NCAwIFIKL1Bn
IDE4IDAgUgovSyA5Mj4+CmVuZG9iagozNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMzcxIDAgUgovSyAzNzUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDQwNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMzc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzNzYgMCBSCi9QZyAxOCAwIFIKL0sgOTM+PgplbmRvYmoKMzc2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MSAwIFIKL0sgMzc3IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDA0MDgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzc4IDAgUgovUGcgMTggMCBSCi9LIDk0Pj4KZW5kb2JqCjM3
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzEgMCBSCi9LIDM3OSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDEwKV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozODEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4MCAwIFIKL1BnIDE4IDAgUgov
SyA5NT4+CmVuZG9iagozODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzcx
IDAgUgovSyAzODEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxMild
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMzgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzODIg
MCBSCi9QZyAxOCAwIFIKL0sgOTY+PgplbmRvYmoKMzgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDM3MSAwIFIKL0sgMzgzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDA0MTQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjM4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzg0IDAgUgovUGcgMTggMCBSCi9LIDk3Pj4KZW5kb2JqCjM4NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzEgMCBSCi9LIDM4NSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozODcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4NiAwIFIKL1BnIDE4IDAgUgovSyA5OD4+CmVu
ZG9iagozODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzcxIDAgUgovSyAz
ODcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxOCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzg5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzODggMCBSCi9QZyAx
OCAwIFIKL0sgOTk+PgplbmRvYmoKMzg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDM3MSAwIFIKL0sgMzg5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDA0MjApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjM5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzkwIDAgUgovUGcgMTggMCBSCi9LIDEwMD4+CmVuZG9iagozOTAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzcxIDAgUgovSyAzOTEgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDQyMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzOTIgMCBSCi9QZyAxOCAwIFIKL0sgMTAxPj4KZW5kb2JqCjM5
MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzEgMCBSCi9LIDM5MyAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI0KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNzEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzQ3IDAgUgovSyBbMzcyIDAgUiAzNzQgMCBS
IDM3NiAwIFIgMzc4IDAgUiAzODAgMCBSIDM4MiAwIFIgMzg0IDAgUiAzODYgMCBSIDM4OCAwIFIg
MzkwIDAgUiAzOTIgMCBSXT4+CmVuZG9iagozOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM5NSAwIFIKL1BnIDE4IDAgUgovSyAxMDI+PgplbmRvYmoKMzk1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM5NCAwIFIKL0sgMzk2IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM5OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzk3IDAgUgovUGcgMTggMCBSCi9LIDEw
Mz4+CmVuZG9iagozOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzk0IDAg
UgovSyAzOTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwNildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNDAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzOTkgMCBS
Ci9QZyAxOCAwIFIKL0sgMTA0Pj4KZW5kb2JqCjM5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAzOTQgMCBSCi9LIDQwMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwNDA4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago0MDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDQwMSAwIFIKL1BnIDE4IDAgUgovSyAxMDU+PgplbmRvYmoKNDAxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM5NCAwIFIKL0sgNDAyIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQwNCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDAzIDAgUgovUGcgMTggMCBSCi9LIDEwNj4+CmVu
ZG9iago0MDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzk0IDAgUgovSyA0
MDQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxMildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDA2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MDUgMCBSCi9QZyAx
OCAwIFIKL0sgMTA3Pj4KZW5kb2JqCjQwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzOTQgMCBSCi9LIDQwNiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwNDE0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago0MDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDQwNyAwIFIKL1BnIDE4IDAgUgovSyAxMDg+PgplbmRvYmoKNDA3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDM5NCAwIFIKL0sgNDA4IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDA0MTYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDA5IDAgUgovUGcgMTggMCBSCi9LIDEwOT4+CmVuZG9iago0
MDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzk0IDAgUgovSyA0MTAgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxOCldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDEyIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MTEgMCBSCi9QZyAxOCAwIFIK
L0sgMTEwPj4KZW5kb2JqCjQxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAz
OTQgMCBSCi9LIDQxMiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIw
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iago0MTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQx
MyAwIFIKL1BnIDE4IDAgUgovSyAxMTE+PgplbmRvYmoKNDEzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDM5NCAwIFIKL0sgNDE0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDA0MjIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNDE1IDAgUgovUGcgMTggMCBSCi9LIDExMj4+CmVuZG9iago0MTUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzk0IDAgUgovSyA0MTYgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyNCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzk0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM0NyAwIFIKL0sgWzM5NSAwIFIgMzk3IDAgUiAzOTkg
MCBSIDQwMSAwIFIgNDAzIDAgUiA0MDUgMCBSIDQwNyAwIFIgNDA5IDAgUiA0MTEgMCBSIDQxMyAw
IFIgNDE1IDAgUl0+PgplbmRvYmoKNDE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0MTggMCBSCi9QZyAxOCAwIFIKL0sgMTEzPj4KZW5kb2JqCjQxOCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MTcgMCBSCi9LIDQxOSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MjEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyMCAwIFIKL1BnIDE4IDAgUgovSyAxMTQ+Pgpl
bmRvYmoKNDIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQxNyAwIFIKL0sg
NDIxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDYpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQy
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDIyIDAgUgovUGcg
MTggMCBSCi9LIDExNT4+CmVuZG9iago0MjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNDE3IDAgUgovSyA0MjMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDQwOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKNDI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA0MjQgMCBSCi9QZyAxOCAwIFIKL0sgMTE2Pj4KZW5kb2JqCjQyNCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MTcgMCBSCi9LIDQyNSAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwNDEwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyNiAwIFIKL1BnIDE4IDAgUgovSyAxMTc+PgplbmRvYmoK
NDI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQxNyAwIFIKL0sgNDI3IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTIpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQyOSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDI4IDAgUgovUGcgMTggMCBS
Ci9LIDExOD4+CmVuZG9iago0MjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
NDE3IDAgUgovSyA0MjkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQx
NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKNDMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0
MzAgMCBSCi9QZyAxOCAwIFIKL0sgMTE5Pj4KZW5kb2JqCjQzMCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCA0MTcgMCBSCi9LIDQzMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDQzMiAwIFIKL1BnIDE4IDAgUgovSyAxMjA+PgplbmRvYmoKNDMyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQxNyAwIFIKL0sgNDMzIDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTgpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQzNSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDM0IDAgUgovUGcgMTggMCBSCi9LIDEy
MT4+CmVuZG9iago0MzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDE3IDAg
UgovSyA0MzUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMCldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNDM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MzYgMCBS
Ci9QZyAxOCAwIFIKL0sgMTIyPj4KZW5kb2JqCjQzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCA0MTcgMCBSCi9LIDQzNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwNDIyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago0MzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDQzOCAwIFIKL1BnIDE4IDAgUgovSyAxMjM+PgplbmRvYmoKNDM4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQxNyAwIFIKL0sgNDM5IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxNyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9UUgovUCAzNDcgMCBSCi9LIFs0MTggMCBSIDQyMCAwIFIgNDIyIDAgUiA0
MjQgMCBSIDQyNiAwIFIgNDI4IDAgUiA0MzAgMCBSIDQzMiAwIFIgNDM0IDAgUiA0MzYgMCBSIDQz
OCAwIFJdPj4KZW5kb2JqCjQ0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNDQxIDAgUgovUGcgMTggMCBSCi9LIDEyND4+CmVuZG9iago0NDEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQwIDAgUgovSyA0NDIgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0NDMgMCBSCi9QZyAxOCAwIFIKL0sgMTI1Pj4KZW5kb2Jq
CjQ0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDAgMCBSCi9LIDQ0NCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA2KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ0NSAwIFIKL1BnIDE4IDAg
UgovSyAxMjY+PgplbmRvYmoKNDQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDQ0MCAwIFIKL0sgNDQ2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0
MDgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjQ0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NDQ3IDAgUgovUGcgMTggMCBSCi9LIDEyNz4+CmVuZG9iago0NDcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgNDQwIDAgUgovSyA0NDggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDQxMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA0NDkgMCBSCi9QZyAxOCAwIFIKL0sgMTI4Pj4KZW5kb2JqCjQ0OSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDAgMCBSCi9LIDQ1MCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDEyKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NTIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1MSAwIFIKL1BnIDE4IDAgUgovSyAx
Mjk+PgplbmRvYmoKNDUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ0MCAw
IFIKL0sgNDUyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTQpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjQ1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDUzIDAg
UgovUGcgMTggMCBSCi9LIDEzMD4+CmVuZG9iago0NTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDQwIDAgUgovSyA0NTQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQxNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDU2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0NTUgMCBSCi9QZyAxOCAwIFIKL0sgMTMxPj4KZW5kb2JqCjQ1NSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDAgMCBSCi9LIDQ1NiAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NTggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1NyAwIFIKL1BnIDE4IDAgUgovSyAxMzI+Pgpl
bmRvYmoKNDU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ0MCAwIFIKL0sg
NDU4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjApXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ2
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDU5IDAgUgovUGcg
MTggMCBSCi9LIDEzMz4+CmVuZG9iago0NTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNDQwIDAgUgovSyA0NjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDQyMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKNDYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA0NjEgMCBSCi9QZyAxOCAwIFIKL0sgMTM0Pj4KZW5kb2JqCjQ2MSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDAgMCBSCi9LIDQ2MiAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwNDI0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVFIKL1AgMzQ3IDAgUgovSyBbNDQxIDAgUiA0NDMgMCBSIDQ0NSAwIFIgNDQ3IDAg
UiA0NDkgMCBSIDQ1MSAwIFIgNDUzIDAgUiA0NTUgMCBSIDQ1NyAwIFIgNDU5IDAgUiA0NjEgMCBS
XT4+CmVuZG9iago0NjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDQ2NCAwIFIKL1BnIDE4IDAgUgovSyAxMzU+PgplbmRvYmoKNDY0IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQ2MyAwIFIKL0sgNDY1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0MDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDY2IDAgUgovUGcgMTggMCBSCi9LIDEzNj4+CmVuZG9iago0NjYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDYzIDAgUgovSyA0NjcgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwNildPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDY5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NjggMCBSCi9QZyAxOCAwIFIKL0sg
MTM3Pj4KZW5kb2JqCjQ2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NjMg
MCBSCi9LIDQ2OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA4KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago0NzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ3MCAw
IFIKL1BnIDE4IDAgUgovSyAxMzg+PgplbmRvYmoKNDcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDQ2MyAwIFIKL0sgNDcxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDA0MTApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNDcyIDAgUgovUGcgMTggMCBSCi9LIDEzOT4+CmVuZG9iago0NzIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDYzIDAgUgovSyA0NzMgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDc1IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NzQgMCBSCi9QZyAxOCAwIFIKL0sgMTQwPj4K
ZW5kb2JqCjQ3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NjMgMCBSCi9L
IDQ3NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0
NzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ3NiAwIFIKL1Bn
IDE4IDAgUgovSyAxNDE+PgplbmRvYmoKNDc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDQ2MyAwIFIKL0sgNDc3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDA0MTYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjQ3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNDc4IDAgUgovUGcgMTggMCBSCi9LIDE0Mj4+CmVuZG9iago0NzggMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDYzIDAgUgovSyA0NzkgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDgxIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0ODAgMCBSCi9QZyAxOCAwIFIKL0sgMTQzPj4KZW5kb2Jq
CjQ4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NjMgMCBSCi9LIDQ4MSAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIwKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0ODMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ4MiAwIFIKL1BnIDE4IDAg
UgovSyAxNDQ+PgplbmRvYmoKNDgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDQ2MyAwIFIKL0sgNDgzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0
MjIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjQ4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NDg0IDAgUgovUGcgMTggMCBSCi9LIDE0NT4+CmVuZG9iago0ODQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgNDYzIDAgUgovSyA0ODUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDQyNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RSCi9QIDM0NyAwIFIKL0sgWzQ2NCAwIFIgNDY2IDAgUiA0NjggMCBSIDQ3MCAwIFIgNDcy
IDAgUiA0NzQgMCBSIDQ3NiAwIFIgNDc4IDAgUiA0ODAgMCBSIDQ4MiAwIFIgNDg0IDAgUl0+Pgpl
bmRvYmoKNDg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0ODcg
MCBSCi9QZyAxOCAwIFIKL0sgMTQ2Pj4KZW5kb2JqCjQ4NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA0ODYgMCBSCi9LIDQ4OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwNDA0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDQ4OSAwIFIKL1BnIDE4IDAgUgovSyAxNDc+PgplbmRvYmoKNDg5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ4NiAwIFIKL0sgNDkwIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ5MiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDkxIDAgUgovUGcgMTggMCBSCi9LIDE0OD4+
CmVuZG9iago0OTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDg2IDAgUgov
SyA0OTIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwOCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
NDk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0OTMgMCBSCi9Q
ZyAxOCAwIFIKL0sgMTQ5Pj4KZW5kb2JqCjQ5MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA0ODYgMCBSCi9LIDQ5NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwNDEwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago0OTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDQ5NSAwIFIKL1BnIDE4IDAgUgovSyAxNTA+PgplbmRvYmoKNDk1IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ4NiAwIFIKL0sgNDk2IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ5OCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDk3IDAgUgovUGcgMTggMCBSCi9LIDE1MT4+CmVuZG9i
ago0OTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDg2IDAgUgovSyA0OTgg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTAwIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0OTkgMCBSCi9QZyAxOCAw
IFIKL0sgMTUyPj4KZW5kb2JqCjQ5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA0ODYgMCBSCi9LIDUwMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
NDE2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago1MDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDUwMSAwIFIKL1BnIDE4IDAgUgovSyAxNTM+PgplbmRvYmoKNTAxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQ4NiAwIFIKL0sgNTAyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0MTgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUwNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNTAzIDAgUgovUGcgMTggMCBSCi9LIDE1ND4+CmVuZG9iago1MDMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDg2IDAgUgovSyA1MDQgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTA2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MDUgMCBSCi9QZyAxOCAwIFIKL0sg
MTU1Pj4KZW5kb2JqCjUwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0ODYg
MCBSCi9LIDUwNiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIyKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago1MDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUwNyAw
IFIKL1BnIDE4IDAgUgovSyAxNTY+PgplbmRvYmoKNTA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDQ4NiAwIFIKL0sgNTA4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDA0MjQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
UgovUCAzNDcgMCBSCi9LIFs0ODcgMCBSIDQ4OSAwIFIgNDkxIDAgUiA0OTMgMCBSIDQ5NSAwIFIg
NDk3IDAgUiA0OTkgMCBSIDUwMSAwIFIgNTAzIDAgUiA1MDUgMCBSIDUwNyAwIFJdPj4KZW5kb2Jq
CjM0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQovUCAyMiAwIFIKL1BnIDE4
IDAgUgovSyBbMzQ4IDAgUiAyMCAzNzEgMCBSIDM5NCAwIFIgNDE3IDAgUiA0NDAgMCBSIDQ2MyAw
IFIgNDg2IDAgUl0+PgplbmRvYmoKNTEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA1MDkgMCBSCi9QZyAxOCAwIFIKL0sgMTU3Pj4KZW5kb2JqCjUwOSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMiAwIFIKL1BnIDE4IDAgUgovSyBbMjEgNTEw
IDAgUl0+PgplbmRvYmoKNTEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA1MTEgMCBSCi9QZyAxOCAwIFIKL0sgMTU4Pj4KZW5kb2JqCjUxMSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyA1MTIgMCBSPj4KZW5kb2JqCjUxNCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTEzIDAgUgovUGcgMTggMCBS
Ci9LIDE1OT4+CmVuZG9iago1MTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDUxMyAwIFIKL1BnIDE4IDAgUgovSyAxNjA+PgplbmRvYmoKNTEzIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBSCi9LIFs1MTQgMCBSIDUxNSAwIFJdPj4KZW5k
b2JqCjUxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTE2IDAg
UgovUGcgMTggMCBSCi9LIDE2MT4+CmVuZG9iago1MTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvUAovUCAyMiAwIFIKL0sgNTE3IDAgUj4+CmVuZG9iago1MTkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxOCAwIFIKL1BnIDE4IDAgUgovSyAxNjI+Pgpl
bmRvYmoKNTE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBSCi9LIDUx
OSAwIFI+PgplbmRvYmoKMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRG9jdW1lbnQK
L0xhbmcgKGVuKQovUCAyMSAwIFIKL0sgWzIzIDAgUiAyNSAwIFIgMjcgMCBSIDI5IDAgUiA0MiAw
IFIgNDUgMCBSIDQ3IDAgUiA0OCAwIFIgNTAgMCBSIDE1NyAwIFIgMTU5IDAgUiAxNjEgMCBSIDE2
MyAwIFIgMTY0IDAgUiAxNjUgMCBSIDE2NyAwIFIgMTY4IDAgUiAxNjkgMCBSIDE3MSAwIFIgMTcy
IDAgUiAxNzMgMCBSIDE3NSAwIFIgMTc2IDAgUiAxNzcgMCBSIDE3OSAwIFIgMTgwIDAgUiAxODEg
MCBSIDE5OCAwIFIgMjAwIDAgUiAyMjEgMCBSIDIyMyAwIFIgMjI1IDAgUiAyMzAgMCBSIDIzNSAw
IFIgMjQwIDAgUiAyNDIgMCBSIDI0NCAwIFIgMjQ4IDAgUiAzMTQgMCBSIDM0MyAwIFIgMzQ1IDAg
UiAzNDcgMCBSIDUwOSAwIFIgNTExIDAgUiA1MTMgMCBSIDUxNiAwIFIgNTE4IDAgUl0+PgplbmRv
YmoKNTIwIDAgb2JqCls0OCAwIFIgNTIgMCBSIDU0IDAgUiA1NiAwIFIgNTkgMCBSIDgzIDAgUiA1
MCAwIFIgMjQgMCBSIDI2IDAgUiAyOCAwIFIgMzEgMCBSIDMyIDAgUiAzMyAwIFIgMzUgMCBSIDM2
IDAgUiAzNyAwIFIgMzggMCBSIDM5IDAgUiA0MCAwIFIgNDEgMCBSIDQzIDAgUiA0NCAwIFIgNDYg
MCBSIDQ3IDAgUiA0OSAwIFIgNTMgMCBSIDU1IDAgUiA1NyAwIFIgNjAgMCBSIDYzIDAgUiA2NSAw
IFIgNjcgMCBSIDcwIDAgUiA3MiAwIFIgNzQgMCBSIDc3IDAgUiA3OSAwIFIgODEgMCBSIDg0IDAg
Ul0KZW5kb2JqCjUyMSAwIG9iagpbMTA3IDAgUiAxNDggMCBSIDUwIDAgUiAxNTcgMCBSIDg3IDAg
UiA4OSAwIFIgOTEgMCBSIDk0IDAgUiA5NiAwIFIgOTggMCBSIDEwMSAwIFIgMTAzIDAgUiAxMDUg
MCBSIDEwOCAwIFIgMTExIDAgUiAxMTMgMCBSIDExNSAwIFIgMTE2IDAgUiAxMTcgMCBSIDExOCAw
IFIgMTIxIDAgUiAxMjMgMCBSIDEyNSAwIFIgMTI4IDAgUiAxMzAgMCBSIDEzMiAwIFIgMTM1IDAg
UiAxMzcgMCBSIDEzOSAwIFIgMTQyIDAgUiAxNDQgMCBSIDE0NiAwIFIgMTQ5IDAgUiAxNTIgMCBS
IDE1NCAwIFIgMTU2IDAgUiAxNTggMCBSIDE2MCAwIFIgMTYyIDAgUiAxNjMgMCBSIDE2NCAwIFIg
MTY2IDAgUiAxNjcgMCBSIDE2OCAwIFIgMTcwIDAgUiAxNzEgMCBSIDE3MiAwIFIgMTc0IDAgUiAx
NzUgMCBSIDE3NiAwIFIgMTc4IDAgUiAxNzkgMCBSIDE4MCAwIFIgMTgzIDAgUiAxODQgMCBSIDE4
NSAwIFJdCmVuZG9iago1MjIgMCBvYmoKWzE5OCAwIFIgMjIxIDAgUiAxODcgMCBSIDE4OCAwIFIg
MTg5IDAgUiAxOTEgMCBSIDE5MiAwIFIgMTkzIDAgUiAxOTUgMCBSIDE5NiAwIFIgMTk3IDAgUiAx
OTkgMCBSIDIwMiAwIFIgMjAzIDAgUiAyMDQgMCBSIDIwNiAwIFIgMjA3IDAgUiAyMDggMCBSIDIx
MCAwIFIgMjExIDAgUiAyMTIgMCBSIDIxNCAwIFIgMjE1IDAgUiAyMTYgMCBSIDIxOCAwIFIgMjE5
IDAgUiAyMjAgMCBSIDIyMiAwIFIgMjI0IDAgUiAyMjYgMCBSIDIyOCAwIFIgMjI5IDAgUiAyMzEg
MCBSIDIzMyAwIFIgMjM0IDAgUiAyMzYgMCBSIDIzOCAwIFIgMjM5IDAgUiAyNDEgMCBSXQplbmRv
YmoKNTIzIDAgb2JqClsyNDIgMCBSIDI1MCAwIFIgMjUyIDAgUiAyNTQgMCBSIDI1NiAwIFIgMjU4
IDAgUiAyNjAgMCBSIDI0OCAwIFIgMzQzIDAgUiAzNDkgMCBSIDM1MSAwIFIgMzUzIDAgUiAzNTUg
MCBSIDM1NyAwIFIgMzU5IDAgUiAzNjEgMCBSIDM2MyAwIFIgMzY1IDAgUiAzNjcgMCBSIDM2OSAw
IFIgMzQ3IDAgUiA1MDkgMCBSIDI0MyAwIFIgMjQ1IDAgUiAyNDYgMCBSIDI0NyAwIFIgMjUxIDAg
UiAyNTMgMCBSIDI1NSAwIFIgMjU3IDAgUiAyNTkgMCBSIDI2MSAwIFIgMjY0IDAgUiAyNjYgMCBS
IDI2OCAwIFIgMjcwIDAgUiAyNzIgMCBSIDI3NCAwIFIgMjc3IDAgUiAyNzkgMCBSIDI4MSAwIFIg
MjgzIDAgUiAyODUgMCBSIDI4NyAwIFIgMjkwIDAgUiAyOTIgMCBSIDI5NCAwIFIgMjk2IDAgUiAy
OTggMCBSIDMwMCAwIFIgMzAzIDAgUiAzMDUgMCBSIDMwNyAwIFIgMzA5IDAgUiAzMTEgMCBSIDMx
MyAwIFIgMzE2IDAgUiAzMTcgMCBSIDMxOCAwIFIgMzIwIDAgUiAzMjEgMCBSIDMyMiAwIFIgMzI0
IDAgUiAzMjUgMCBSIDMyNiAwIFIgMzI4IDAgUiAzMjkgMCBSIDMzMCAwIFIgMzMxIDAgUiAzMzIg
MCBSIDMzNCAwIFIgMzM1IDAgUiAzMzYgMCBSIDMzOCAwIFIgMzM5IDAgUiAzNDAgMCBSIDM0MSAw
IFIgMzQyIDAgUiAzNDQgMCBSIDM0NiAwIFIgMzUwIDAgUiAzNTIgMCBSIDM1NCAwIFIgMzU2IDAg
UiAzNTggMCBSIDM2MCAwIFIgMzYyIDAgUiAzNjQgMCBSIDM2NiAwIFIgMzY4IDAgUiAzNzAgMCBS
IDM3MyAwIFIgMzc1IDAgUiAzNzcgMCBSIDM3OSAwIFIgMzgxIDAgUiAzODMgMCBSIDM4NSAwIFIg
Mzg3IDAgUiAzODkgMCBSIDM5MSAwIFIgMzkzIDAgUiAzOTYgMCBSIDM5OCAwIFIgNDAwIDAgUiA0
MDIgMCBSIDQwNCAwIFIgNDA2IDAgUiA0MDggMCBSIDQxMCAwIFIgNDEyIDAgUiA0MTQgMCBSIDQx
NiAwIFIgNDE5IDAgUiA0MjEgMCBSIDQyMyAwIFIgNDI1IDAgUiA0MjcgMCBSIDQyOSAwIFIgNDMx
IDAgUiA0MzMgMCBSIDQzNSAwIFIgNDM3IDAgUiA0MzkgMCBSIDQ0MiAwIFIgNDQ0IDAgUiA0NDYg
MCBSIDQ0OCAwIFIgNDUwIDAgUiA0NTIgMCBSIDQ1NCAwIFIgNDU2IDAgUiA0NTggMCBSIDQ2MCAw
IFIgNDYyIDAgUiA0NjUgMCBSIDQ2NyAwIFIgNDY5IDAgUiA0NzEgMCBSIDQ3MyAwIFIgNDc1IDAg
UiA0NzcgMCBSIDQ3OSAwIFIgNDgxIDAgUiA0ODMgMCBSIDQ4NSAwIFIgNDg4IDAgUiA0OTAgMCBS
IDQ5MiAwIFIgNDk0IDAgUiA0OTYgMCBSIDQ5OCAwIFIgNTAwIDAgUiA1MDIgMCBSIDUwNCAwIFIg
NTA2IDAgUiA1MDggMCBSIDUxMCAwIFIgNTEyIDAgUiA1MTQgMCBSIDUxNSAwIFIgNTE3IDAgUiA1
MTkgMCBSXQplbmRvYmoKNTI0IDAgb2JqCjw8L1R5cGUgL1BhcmVudFRyZWUKL051bXMgWzAgNTIw
IDAgUiAxIDUyMSAwIFIgMiA1MjIgMCBSIDMgNTIzIDAgUl0+PgplbmRvYmoKNTI1IDAgb2JqCjw8
L0xpbWl0cyBbKG5vZGUwMDAwMDA0MikgKG5vZGUwMDAwMDQyNCldCi9OYW1lcyBbKG5vZGUwMDAw
MDA0MikgNTIgMCBSIChub2RlMDAwMDAwNDQpIDU0IDAgUiAobm9kZTAwMDAwMDQ2KSA1NiAwIFIg
KG5vZGUwMDAwMDI5NSkgMjUwIDAgUiAobm9kZTAwMDAwMjk3KSAyNTIgMCBSIChub2RlMDAwMDAy
OTkpIDI1NCAwIFIgKG5vZGUwMDAwMDMwMSkgMjU2IDAgUiAobm9kZTAwMDAwMzAzKSAyNTggMCBS
IChub2RlMDAwMDAzMDUpIDI2MCAwIFIgKG5vZGUwMDAwMDQwNCkgMzQ5IDAgUiAobm9kZTAwMDAw
NDA2KSAzNTEgMCBSIChub2RlMDAwMDA0MDgpIDM1MyAwIFIgKG5vZGUwMDAwMDQxMCkgMzU1IDAg
UiAobm9kZTAwMDAwNDEyKSAzNTcgMCBSIChub2RlMDAwMDA0MTQpIDM1OSAwIFIgKG5vZGUwMDAw
MDQxNikgMzYxIDAgUiAobm9kZTAwMDAwNDE4KSAzNjMgMCBSIChub2RlMDAwMDA0MjApIDM2NSAw
IFIgKG5vZGUwMDAwMDQyMikgMzY3IDAgUiAobm9kZTAwMDAwNDI0KSAzNjkgMCBSXT4+CmVuZG9i
ago1MjYgMCBvYmoKPDwvS2lkcyBbNTI1IDAgUl0+PgplbmRvYmoKMjEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0VHJlZVJvb3QKL0sgMjIgMCBSCi9QYXJlbnRUcmVlTmV4dEtleSA0Ci9QYXJlbnRUcmVl
IDUyNCAwIFIKL0lEVHJlZSA1MjYgMCBSPj4KZW5kb2JqCjUyNyAwIG9iago8PC9UeXBlIC9DYXRh
bG9nCi9QYWdlcyAyMCAwIFIKL01hcmtJbmZvIDw8L1R5cGUgL01hcmtJbmZvCi9NYXJrZWQgdHJ1
ZT4+Ci9TdHJ1Y3RUcmVlUm9vdCAyMSAwIFIKL1ZpZXdlclByZWZlcmVuY2VzIDw8L1R5cGUgL1Zp
ZXdlclByZWZlcmVuY2VzCi9EaXNwbGF5RG9jVGl0bGUgdHJ1ZT4+Ci9MYW5nIChlbik+PgplbmRv
YmoKNTI4IDAgb2JqCjw8L0xlbmd0aDEgNDU2MTYKL0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0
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
FULO+CT/xoBO19vSN7vlwK6ElKyiszk5Riyih3Nyso3SgGzUBvLzuhXkBtpeXTmhblYLukXKBSkp
ZG1Z2cckxmyapQNRZpQPysqM+kFiUp8hQ167c6TZiFQS2qoJd44ECpkAvLeZ5XlhXChW8qrMBjYL
WeRQbbF93c7hCW2jbyo6ZK6OUKxHpTH2jfSUxtcz2OzSdulWY/xNRWH9u0iRI+S8kLg/sSaxKrEq
sTyxNDGUqBDzcju8tuhxtexxwigJDnq/uDsVYrW4W6yuqTGqH+Iz0s6ogFy+ZtQvt9ZlzFG7IRRy
clA0tJFFVsWm942xD/e0jripdbx6rMIclo0qWw+bneouGzUHe6UeY47k15UYWkn/JFaL84OLiFd8
bVZjjOyWZ/yqHsMOQ1nb/zigH/7n/3ugMOjd1sZtUIPbYIvRlnbDCdRgJg6D2ajBMRoG4MthAl8O
X/PlsIkvh8f5chjLl8Nzbd/ny2Gh2U+uee/168C2GFdeAUhdQZO8UMdPQ5m0Ber4fZGHtDwyTtpo
nJcDkHKhjnuhTv4J6qRaqJMOQxk/FXmWMqCOvwsr+DzQpEVQZ/SpfGScP/ivwctgJN8LO9ib5vNY
PhNGYiWkm+1a2EHfNHIyAD4s0lZGwHbjfb4o8j1zfj/ADvYuTMePIJHXwgbeDXzyJBjAM8DHu4GX
bTMs21UYvPx3xhZFFFFEEUUUUUQRRRRRRBFFFFFEEUUUUUQRRRRRRBFFFFFEEUUUUUQRRRRRRBFF
FFFEEUUUUUQRRRRRRPF/C9HfO0QRRRRRRBFFFFFEEUUUUUQRRRRRRBFFFFFEEUUUUUQRRRRtkIz7
sZ2HTOMuev8TuYzatgplbmRzdHJlYW0KZW5kb2JqCjUyOSAwIG9iago8PC9UeXBlIC9Gb250RGVz
Y3JpcHRvcgovRm9udE5hbWUgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL0ZsYWdzIDQKL0FzY2Vu
dCA5MjguMjIyNjYKL0Rlc2NlbnQgLTIzNS44Mzk4NAovU3RlbVYgOTEuNzk2ODc1Ci9DYXBIZWln
aHQgMzU4LjM5ODQ0Ci9JdGFsaWNBbmdsZSAwCi9Gb250QkJveCBbLTEwNjkuMzM1OTQgLTQxNS4w
MzkwNiAxOTc1LjA5NzcgMTE3NS4yOTI5N10KL0ZvbnRGaWxlMiA1MjggMCBSPj4KZW5kb2JqCjUz
MCAwIG9iago8PC9UeXBlIC9Gb250Ci9Gb250RGVzY3JpcHRvciA1MjkgMCBSCi9CYXNlRm9udCAv
QUFBQUFBK0RlamFWdVNhbnMtQm9sZAovU3VidHlwZSAvQ0lERm9udFR5cGUyCi9DSURUb0dJRE1h
cCAvSWRlbnRpdHkKL0NJRFN5c3RlbUluZm8gPDwvUmVnaXN0cnkgKEFkb2JlKQovT3JkZXJpbmcg
KElkZW50aXR5KQovU3VwcGxlbWVudCAwPj4KL1cgWzAgWzYwMC4wOTc2NiAwIDAgMzQ4LjE0NDUz
XSA4IFsxMDAxLjk1MzEzIDAgMCA0NTcuMDMxMjUgNDU3LjAzMTI1IDAgODM3Ljg5MDYzIDM3OS44
ODI4MSA0MTUuMDM5MDYgMzc5Ljg4MjgxIDM2NS4yMzQzOF0gMTkgMjcgNjk1LjgwMDc4IDI5IFsz
OTkuOTAyMzRdIDM0IFs1ODAuMDc4MTMgMCA3NzMuOTI1NzggNzYyLjIwNzAzIDczMy44ODY3MiA4
MzAuMDc4MTMgNjgzLjEwNTQ3IDY4My4xMDU0NyA4MjAuODAwNzggMCAzNzIuMDcwMzEgMCA3NzQu
OTAyMzQgNjM3LjIwNzAzIDk5NS4xMTcxOSA4MzYuOTE0MDYgODUwLjA5NzY2IDczMi45MTAxNiA4
NTAuMDk3NjYgNzcwLjAxOTUzIDcyMC4yMTQ4NCA2ODIuMTI4OTEgODEyLjAxMTcyIDc3My45MjU3
OCAxMTAzLjAyNzM0XSA2OCBbNjc0LjgwNDY5IDcxNS44MjAzMSA1OTIuNzczNDQgNzE1LjgyMDMx
IDY3OC4yMjI2NiA0MzUuMDU4NTkgNzE1LjgyMDMxIDcxMS45MTQwNiAzNDIuNzczNDQgMCA2NjUu
MDM5MDYgMzQyLjc3MzQ0IDEwNDEuOTkyMTkgNzExLjkxNDA2IDY4Ny4wMTE3MiA3MTUuODIwMzEg
MCA0OTMuMTY0MDYgNTk1LjIxNDg0IDQ3OC4wMjczNCA3MTEuOTE0MDYgNjUxLjg1NTQ3IDkyMy44
MjgxMyA2NDUuMDE5NTMgNjUxLjg1NTQ3IDU4Mi4wMzEyNV0gOTcgMzIyOSA4MzcuODkwNjMgNTAz
NyBbODEwLjA1ODU5IDc0MS4yMTA5NCA3NDEuMjEwOTRdXQovRFcgMD4+CmVuZG9iago1MzEgMCBv
YmoKPDwvRmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDM0Mz4+IHN0cmVhbQp4nF2Sy26DMBBF
9/4KL5tF5AeQh4SQCAkSiz5Umg8gZqCWikHGWfD3lT00kboA6YzveO54hhXVuTLaUfZhR1WDo502
rYV5vFsF9Aa9NkRI2mrlVgp/NTQTYUV1rpfZwVCZbiRpSin7hF7Pzi70JW/HG2wIe7ctWG16+nIt
6g1h9X2afmAA4ygnWUZb6AgrXpvprRmAspC2rVowTrtley3qp+JrmYDKwALdqLGFeWoU2Mb0QFLO
Oc9oWpZlmREw7b/zA2bdOvXd2KCOMppyLnkW6ICUBBKnQNEB6YyUB5ISqUQqAsXHQDsRaH/xVBx9
npRCBj9r5YePp20sxvEmiTX5JZBYbZ2wWIyUY02BwcufuxBEZYzKGO/coTJGZYKN71CZJBjEHvcy
I6mIck8iykv/oCfO1wbQsn9bvwOPwam7tWBcWJQwLD8mbeCxS9M4+Sz//QLPiq1aCmVuZHN0cmVh
bQplbmRvYmoKNCAwIG9iago8PC9UeXBlIC9Gb250Ci9TdWJ0eXBlIC9UeXBlMAovQmFzZUZvbnQg
L0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL0VuY29kaW5nIC9JZGVudGl0eS1ICi9EZXNjZW5kYW50
Rm9udHMgWzUzMCAwIFJdCi9Ub1VuaWNvZGUgNTMxIDAgUj4+CmVuZG9iago1MzIgMCBvYmoKPDwv
TGVuZ3RoMSA0Nzc5NgovRmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDEzMzAzPj4gc3RyZWFt
Cnic7X0JeFRVtu7a05lqPDVkrIyVgTAlJAQIIJQRkEmNCkjQYIAQBkVQBIRIh0ESItCMCYgBogJi
VIyomECcIwqBbm2I3TT0tZUoDhFpG6dQ2Xlvn0og0N3v3n7vfd/93vtqrVSdk1NV+6yz9tpr+M+q
BBAAWGEZEMi/7c7U9PsHfWMBQFsAYMK0OVPmZa03TwJALQCwZdrCh2NhVlQWAAMAxAvnzZjzYN+F
swHwMgB4fsaU+fNABhkAxPvNM+5fXJh0ZMzfATJOAQwwz5w+pSA5d+xtAOgeAOg3c+b0KZZdkfEA
aAAAJMyc8/Ajuwf0eQ3gvr8C3Hrq/rnTpry08I27AcwzAZLvnzPlkXlh8dKDAPALAMQ+MGXO9Li8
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
mPLX4l7vf070PBQxFxyihfAgc8GDtAUexB9DqthnDjiEs+AdnNV+hj4d2Jcb4ZA4Tr8w3n9IvI+M
hkO0B8wlXujPHLCf1sMN0hqYQOthkNinGSJn+fdJAZEf/Gu6XpedJObnf+d8/7dIehWF/3eeP0hB
ClKQghSkIAUpSEEKUpCCFKQgBSlIQQpSkIIUpCAFKUhBClKQghSkIAUpSEEKUpCCFKQgBSlIQQpS
kIIUpCD9+/SvvqcQpCAFKUj/u0QBaq594HVi+98tV5CCFKQgBSlIQQpSkIIUpCAFKUhBClKQghSk
IAUpSEH694mthFSmBR5yPaT+DypGWhoKZW5kc3RyZWFtCmVuZG9iago1MzMgMCBvYmoKPDwvVHlw
ZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1lIC9CQUFBQUErRGVqYVZ1U2FucwovRmxhZ3MgNAov
QXNjZW50IDkyOC4yMjI2NgovRGVzY2VudCAtMjM1LjgzOTg0Ci9TdGVtViA0NS44OTg0MzgKL0Nh
cEhlaWdodCAzNTguMzk4NDQKL0l0YWxpY0FuZ2xlIDAKL0ZvbnRCQm94IFstMTAyMC41MDc4MSAt
NDYyLjg5MDYzIDE3OTMuNDU3IDEyMzIuNDIxODhdCi9Gb250RmlsZTIgNTMyIDAgUj4+CmVuZG9i
ago1MzQgMCBvYmoKPDwvVHlwZSAvRm9udAovRm9udERlc2NyaXB0b3IgNTMzIDAgUgovQmFzZUZv
bnQgL0JBQUFBQStEZWphVnVTYW5zCi9TdWJ0eXBlIC9DSURGb250VHlwZTIKL0NJRFRvR0lETWFw
IC9JZGVudGl0eQovQ0lEU3lzdGVtSW5mbyA8PC9SZWdpc3RyeSAoQWRvYmUpCi9PcmRlcmluZyAo
SWRlbnRpdHkpCi9TdXBwbGVtZW50IDA+PgovVyBbMCBbNjAwLjA5NzY2IDAgMCAzMTcuODcxMDld
IDggWzk1MC4xOTUzMSA3NzkuNzg1MTYgMjc0LjkwMjM0IDM5MC4xMzY3MiAzOTAuMTM2NzIgMCA4
MzcuODkwNjMgMzE3Ljg3MTA5IDM2MC44Mzk4NCAzMTcuODcxMDkgMzM2LjkxNDA2XSAxOSAyOCA2
MzYuMjMwNDcgMjkgWzMzNi45MTQwNiAwIDAgODM3Ljg5MDYzIDAgMCAwIDY4NC4wODIwMyA2ODYu
MDM1MTYgNjk4LjI0MjE5IDc3MC4wMTk1MyA2MzEuODM1OTQgNTc1LjE5NTMxIDc3NC45MDIzNCA3
NTEuOTUzMTMgMjk0LjkyMTg4IDI5NC45MjE4OCA2NTUuNzYxNzIgNTU3LjEyODkxIDg2Mi43OTI5
NyA3NDguMDQ2ODggNzg3LjEwOTM4IDYwMy4wMjczNCAwIDY5NC44MjQyMiA2MzQuNzY1NjMgNjEw
LjgzOTg0IDczMS45MzM1OSA2ODQuMDgyMDMgOTg4Ljc2OTUzXSA2OCBbNjEyLjc5Mjk3IDYzNC43
NjU2MyA1NDkuODA0NjkgNjM0Ljc2NTYzIDYxNS4yMzQzOCAzNTIuMDUwNzggNjM0Ljc2NTYzIDYz
My43ODkwNiAyNzcuODMyMDMgMjc3LjgzMjAzIDU3OS4xMDE1NiAyNzcuODMyMDMgOTc0LjEyMTA5
IDYzMy43ODkwNiA2MTEuODE2NDEgNjM0Ljc2NTYzIDYzNC43NjU2MyA0MTEuMTMyODEgNTIwLjk5
NjA5IDM5Mi4wODk4NCA2MzMuNzg5MDYgNTkxLjc5Njg4IDgxNy44NzEwOSA1OTEuNzk2ODggNTkx
Ljc5Njg4IDUyNC45MDIzNF0gMTE1IFs4MzcuODkwNjNdIDEyMSBbMzE3Ljg3MTA5XSAxNTMgMzIy
OSA4MzcuODkwNjMgNTA0MSBbNjg4Ljk2NDg0IDYyOS44ODI4MSA2MjkuODgyODEgOTY2Ljc5Njg4
XV0KL0RXIDEwMDA+PgplbmRvYmoKNTM1IDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xl
bmd0aCAzMjg+PiBzdHJlYW0KeJxdkk1ugzAQhfc+hZfNIrKBkBQJWQpQJBb9UWkOQOyBIhWDjLPI
7SvPpInUBYy+8Xv4aQZRNlVjR8/Fh5t1C573ozUO1vniNPAzDKNlUczNqP2N8K2nbmGibKr2unqY
GtvPLM85F58wjKt3V/50NPMZNky8OwNutAN/OpXthon2siw/MIH1XDKluIGeifK1W966CbhA27Yx
YP3or9tT2T4UX9cFeIwcURo9G1iXToPr7AAsl1JKxfO6rmvFwJp/5wdynXv93TlUJ4rnUsZSMSqB
kgppXyAdM6QDKYuIKCM6IGVEFVKZVYrncRzFmOB21/7v5kfQZzTJkhKk+CX5ghRV1Cwo1o5iUYId
JUhSah6xpDE2d6RMyb4PyigpIsVDCWd1IeUtFgUJMwq7vC9AX5wD63HhOPQw7tHC/Z9Y5iW4wvML
/PeiHQplbmRzdHJlYW0KZW5kb2JqCjUgMCBvYmoKPDwvVHlwZSAvRm9udAovU3VidHlwZSAvVHlw
ZTAKL0Jhc2VGb250IC9CQUFBQUErRGVqYVZ1U2FucwovRW5jb2RpbmcgL0lkZW50aXR5LUgKL0Rl
c2NlbmRhbnRGb250cyBbNTM0IDAgUl0KL1RvVW5pY29kZSA1MzUgMCBSPj4KZW5kb2JqCnhyZWYK
MCA1MzYKMDAwMDAwMDAwMCA2NTUzNSBmIAowMDAwMDAwMDE1IDAwMDAwIG4gCjAwMDAxOTI4OTQg
MDAwMDAgbiAKMDAwMDAwMDI4NyAwMDAwMCBuIAowMDAwMjY0ODg4IDAwMDAwIG4gCjAwMDAyODAw
NjMgMDAwMDAgbiAKMDAwMDAwMDY5MiAwMDAwMCBuIAowMDAwMDAwMzI0IDAwMDAwIG4gCjAwMDAw
MjU2NjIgMDAwMDAgbiAKMDAwMDE5MzE1NyAwMDAwMCBuIAowMDAwMDMyODMxIDAwMDAwIG4gCjAw
MDAwMzI5MDggMDAwMDAgbiAKMDAwMDAzMjk4NyAwMDAwMCBuIAowMDAwMTkzNDIyIDAwMDAwIG4g
CjAwMDAwNDQ2MzQgMDAwMDAgbiAKMDAwMDA4Njc0NSAwMDAwMCBuIAowMDAwMTMwMTAzIDAwMDAw
IG4gCjAwMDAxNzIxNDUgMDAwMDAgbiAKMDAwMDE5MzcyNSAwMDAwMCBuIAowMDAwMTgyMTEyIDAw
MDAwIG4gCjAwMDAxOTM5NjcgMDAwMDAgbiAKMDAwMDI1MTM1MiAwMDAwMCBuIAowMDAwMjQ3ODUx
IDAwMDAwIG4gCjAwMDAxOTQxMjAgMDAwMDAgbiAKMDAwMDE5NDA0MyAwMDAwMCBuIAowMDAwMTk0
MjYyIDAwMDAwIG4gCjAwMDAxOTQxODUgMDAwMDAgbiAKMDAwMDE5NDQxMSAwMDAwMCBuIAowMDAw
MTk0MzM0IDAwMDAwIG4gCjAwMDAxOTU0MzMgMDAwMDAgbiAKMDAwMDE5NDcwMyAwMDAwMCBuIAow
MDAwMTk0NDc1IDAwMDAwIG4gCjAwMDAxOTQ1NDcgMDAwMDAgbiAKMDAwMDE5NDYyNSAwMDAwMCBu
IAowMDAwMTk1MzI0IDAwMDAwIG4gCjAwMDAxOTQ3ODQgMDAwMDAgbiAKMDAwMDE5NDg1NiAwMDAw
MCBuIAowMDAwMTk0OTM0IDAwMDAwIG4gCjAwMDAxOTUwMTIgMDAwMDAgbiAKMDAwMDE5NTA5MCAw
MDAwMCBuIAowMDAwMTk1MTY4IDAwMDAwIG4gCjAwMDAxOTUyNDYgMDAwMDAgbiAKMDAwMDE5NTcw
MSAwMDAwMCBuIAowMDAwMTk1NTQ1IDAwMDAwIG4gCjAwMDAxOTU2MjMgMDAwMDAgbiAKMDAwMDE5
NTg1MiAwMDAwMCBuIAowMDAwMTk1Nzc0IDAwMDAwIG4gCjAwMDAxOTU5MTYgMDAwMDAgbiAKMDAw
MDE5NjA5MyAwMDAwMCBuIAowMDAwMTk2MDE1IDAwMDAwIG4gCjAwMDAyMDgyNDQgMDAwMDAgbiAK
MDAwMDE5Njk1MiAwMDAwMCBuIAowMDAwMTk2MjUwIDAwMDAwIG4gCjAwMDAxOTYxNzIgMDAwMDAg
biAKMDAwMDE5NjUxMCAwMDAwMCBuIAowMDAwMTk2NDMyIDAwMDAwIG4gCjAwMDAxOTY3NzAgMDAw
MDAgbiAKMDAwMDE5NjY5MiAwMDAwMCBuIAowMDAwMTk3Mjg1IDAwMDAwIG4gCjAwMDAxOTcxMTEg
MDAwMDAgbiAKMDAwMDE5NzAzMyAwMDAwMCBuIAowMDAwMTk4MDY0IDAwMDAwIG4gCjAwMDAxOTc0
MjggMDAwMDAgbiAKMDAwMDE5NzM1MCAwMDAwMCBuIAowMDAwMTk3NjY2IDAwMDAwIG4gCjAwMDAx
OTc1ODggMDAwMDAgbiAKMDAwMDE5NzkwNCAwMDAwMCBuIAowMDAwMTk3ODI2IDAwMDAwIG4gCjAw
MDAxOTg4NTkgMDAwMDAgbiAKMDAwMDE5ODIyMyAwMDAwMCBuIAowMDAwMTk4MTQ1IDAwMDAwIG4g
CjAwMDAxOTg0NjEgMDAwMDAgbiAKMDAwMDE5ODM4MyAwMDAwMCBuIAowMDAwMTk4Njk5IDAwMDAw
IG4gCjAwMDAxOTg2MjEgMDAwMDAgbiAKMDAwMDE5OTY1NCAwMDAwMCBuIAowMDAwMTk5MDE4IDAw
MDAwIG4gCjAwMDAxOTg5NDAgMDAwMDAgbiAKMDAwMDE5OTI1NiAwMDAwMCBuIAowMDAwMTk5MTc4
IDAwMDAwIG4gCjAwMDAxOTk0OTQgMDAwMDAgbiAKMDAwMDE5OTQxNiAwMDAwMCBuIAowMDAwMTk5
OTg3IDAwMDAwIG4gCjAwMDAxOTk4MTMgMDAwMDAgbiAKMDAwMDE5OTczNSAwMDAwMCBuIAowMDAw
MjAwNzYzIDAwMDAwIG4gCjAwMDAyMDAxMjkgMDAwMDAgbiAKMDAwMDIwMDA1MiAwMDAwMCBuIAow
MDAwMjAwMzY2IDAwMDAwIG4gCjAwMDAyMDAyODkgMDAwMDAgbiAKMDAwMDIwMDYwMyAwMDAwMCBu
IAowMDAwMjAwNTI2IDAwMDAwIG4gCjAwMDAyMDE1NTUgMDAwMDAgbiAKMDAwMDIwMDkyMSAwMDAw
MCBuIAowMDAwMjAwODQ0IDAwMDAwIG4gCjAwMDAyMDExNTggMDAwMDAgbiAKMDAwMDIwMTA4MSAw
MDAwMCBuIAowMDAwMjAxMzk1IDAwMDAwIG4gCjAwMDAyMDEzMTggMDAwMDAgbiAKMDAwMDIwMjM2
MiAwMDAwMCBuIAowMDAwMjAxNzE2IDAwMDAwIG4gCjAwMDAyMDE2MzYgMDAwMDAgbiAKMDAwMDIw
MTk1OCAwMDAwMCBuIAowMDAwMjAxODc4IDAwMDAwIG4gCjAwMDAyMDIyMDAgMDAwMDAgbiAKMDAw
MDIwMjEyMCAwMDAwMCBuIAowMDAwMjAyNzAzIDAwMDAwIG4gCjAwMDAyMDI1MjYgMDAwMDAgbiAK
MDAwMDIwMjQ0NiAwMDAwMCBuIAowMDAwMjAzNzY1IDAwMDAwIG4gCjAwMDAyMDI4NTAgMDAwMDAg
biAKMDAwMDIwMjc3MCAwMDAwMCBuIAowMDAwMjAzMDkzIDAwMDAwIG4gCjAwMDAyMDMwMTMgMDAw
MDAgbiAKMDAwMDIwMzU3NiAwMDAwMCBuIAowMDAwMjAzMjU2IDAwMDAwIG4gCjAwMDAyMDMzMzYg
MDAwMDAgbiAKMDAwMDIwMzQxNiAwMDAwMCBuIAowMDAwMjAzNDk2IDAwMDAwIG4gCjAwMDAyMDQ1
NzkgMDAwMDAgbiAKMDAwMDIwMzkzMCAwMDAwMCBuIAowMDAwMjAzODUwIDAwMDAwIG4gCjAwMDAy
MDQxNzMgMDAwMDAgbiAKMDAwMDIwNDA5MyAwMDAwMCBuIAowMDAwMjA0NDE2IDAwMDAwIG4gCjAw
MDAyMDQzMzYgMDAwMDAgbiAKMDAwMDIwNTM5MyAwMDAwMCBuIAowMDAwMjA0NzQ0IDAwMDAwIG4g
CjAwMDAyMDQ2NjQgMDAwMDAgbiAKMDAwMDIwNDk4NyAwMDAwMCBuIAowMDAwMjA0OTA3IDAwMDAw
IG4gCjAwMDAyMDUyMzAgMDAwMDAgbiAKMDAwMDIwNTE1MCAwMDAwMCBuIAowMDAwMjA2MjA3IDAw
MDAwIG4gCjAwMDAyMDU1NTggMDAwMDAgbiAKMDAwMDIwNTQ3OCAwMDAwMCBuIAowMDAwMjA1ODAx
IDAwMDAwIG4gCjAwMDAyMDU3MjEgMDAwMDAgbiAKMDAwMDIwNjA0NCAwMDAwMCBuIAowMDAwMjA1
OTY0IDAwMDAwIG4gCjAwMDAyMDcwMjEgMDAwMDAgbiAKMDAwMDIwNjM3MiAwMDAwMCBuIAowMDAw
MjA2MjkyIDAwMDAwIG4gCjAwMDAyMDY2MTUgMDAwMDAgbiAKMDAwMDIwNjUzNSAwMDAwMCBuIAow
MDAwMjA2ODU4IDAwMDAwIG4gCjAwMDAyMDY3NzggMDAwMDAgbiAKMDAwMDIwNzM2MyAwMDAwMCBu
IAowMDAwMjA3MTg2IDAwMDAwIG4gCjAwMDAyMDcxMDYgMDAwMDAgbiAKMDAwMDIwODE1OSAwMDAw
MCBuIAowMDAwMjA3NTEwIDAwMDAwIG4gCjAwMDAyMDc0MzAgMDAwMDAgbiAKMDAwMDIwNzc1MyAw
MDAwMCBuIAowMDAwMjA3NjczIDAwMDAwIG4gCjAwMDAyMDc5OTYgMDAwMDAgbiAKMDAwMDIwNzkx
NiAwMDAwMCBuIAowMDAwMjA4NTU5IDAwMDAwIG4gCjAwMDAyMDg0NzkgMDAwMDAgbiAKMDAwMDIw
ODcyMCAwMDAwMCBuIAowMDAwMjA4NjQwIDAwMDAwIG4gCjAwMDAyMDg4NjYgMDAwMDAgbiAKMDAw
MDIwODc4NiAwMDAwMCBuIAowMDAwMjA4OTQwIDAwMDAwIG4gCjAwMDAyMDkwMTkgMDAwMDAgbiAK
MDAwMDIwOTE3OCAwMDAwMCBuIAowMDAwMjA5MDk4IDAwMDAwIG4gCjAwMDAyMDkyNTIgMDAwMDAg
biAKMDAwMDIwOTMzMSAwMDAwMCBuIAowMDAwMjA5NDkwIDAwMDAwIG4gCjAwMDAyMDk0MTAgMDAw
MDAgbiAKMDAwMDIwOTU2NCAwMDAwMCBuIAowMDAwMjA5NjQzIDAwMDAwIG4gCjAwMDAyMDk4MDIg
MDAwMDAgbiAKMDAwMDIwOTcyMiAwMDAwMCBuIAowMDAwMjA5ODc2IDAwMDAwIG4gCjAwMDAyMDk5
NTUgMDAwMDAgbiAKMDAwMDIxMDExNCAwMDAwMCBuIAowMDAwMjEwMDM0IDAwMDAwIG4gCjAwMDAy
MTAxODggMDAwMDAgbiAKMDAwMDIxMDI2NyAwMDAwMCBuIAowMDAwMjExNjI3IDAwMDAwIG4gCjAw
MDAyMTA1ODAgMDAwMDAgbiAKMDAwMDIxMDM0NiAwMDAwMCBuIAowMDAwMjEwNDIwIDAwMDAwIG4g
CjAwMDAyMTA1MDAgMDAwMDAgbiAKMDAwMDIxMDkwMCAwMDAwMCBuIAowMDAwMjEwNjY2IDAwMDAw
IG4gCjAwMDAyMTA3NDAgMDAwMDAgbiAKMDAwMDIxMDgyMCAwMDAwMCBuIAowMDAwMjExMjIwIDAw
MDAwIG4gCjAwMDAyMTA5ODYgMDAwMDAgbiAKMDAwMDIxMTA2MCAwMDAwMCBuIAowMDAwMjExMTQw
IDAwMDAwIG4gCjAwMDAyMTE1NDEgMDAwMDAgbiAKMDAwMDIxMTMwNiAwMDAwMCBuIAowMDAwMjEx
MzgwIDAwMDAwIG4gCjAwMDAyMTE0NjAgMDAwMDAgbiAKMDAwMDIxMTgzOSAwMDAwMCBuIAowMDAw
MjExNzU4IDAwMDAwIG4gCjAwMDAyMTM1MzYgMDAwMDAgbiAKMDAwMDIxMjE1OCAwMDAwMCBuIAow
MDAwMjExOTIxIDAwMDAwIG4gCjAwMDAyMTE5OTYgMDAwMDAgbiAKMDAwMDIxMjA3NyAwMDAwMCBu
IAowMDAwMjEyNDgxIDAwMDAwIG4gCjAwMDAyMTIyNDQgMDAwMDAgbiAKMDAwMDIxMjMxOSAwMDAw
MCBuIAowMDAwMjEyNDAwIDAwMDAwIG4gCjAwMDAyMTI4MDQgMDAwMDAgbiAKMDAwMDIxMjU2NyAw
MDAwMCBuIAowMDAwMjEyNjQyIDAwMDAwIG4gCjAwMDAyMTI3MjMgMDAwMDAgbiAKMDAwMDIxMzEy
NyAwMDAwMCBuIAowMDAwMjEyODkwIDAwMDAwIG4gCjAwMDAyMTI5NjUgMDAwMDAgbiAKMDAwMDIx
MzA0NiAwMDAwMCBuIAowMDAwMjEzNDUwIDAwMDAwIG4gCjAwMDAyMTMyMTMgMDAwMDAgbiAKMDAw
MDIxMzI4OCAwMDAwMCBuIAowMDAwMjEzMzY5IDAwMDAwIG4gCjAwMDAyMTM3NTYgMDAwMDAgbiAK
MDAwMDIxMzY3NSAwMDAwMCBuIAowMDAwMjEzOTE5IDAwMDAwIG4gCjAwMDAyMTM4MzggMDAwMDAg
biAKMDAwMDIxNDMwOCAwMDAwMCBuIAowMDAwMjEzOTg1IDAwMDAwIG4gCjAwMDAyMTQyMjUgMDAw
MDAgbiAKMDAwMDIxNDA2MyAwMDAwMCBuIAowMDAwMjE0MTQ0IDAwMDAwIG4gCjAwMDAyMTQ3MTIg
MDAwMDAgbiAKMDAwMDIxNDM4OSAwMDAwMCBuIAowMDAwMjE0NjI5IDAwMDAwIG4gCjAwMDAyMTQ0
NjcgMDAwMDAgbiAKMDAwMDIxNDU0OCAwMDAwMCBuIAowMDAwMjE1MTE2IDAwMDAwIG4gCjAwMDAy
MTQ3OTMgMDAwMDAgbiAKMDAwMDIxNTAzMyAwMDAwMCBuIAowMDAwMjE0ODcxIDAwMDAwIG4gCjAw
MDAyMTQ5NTIgMDAwMDAgbiAKMDAwMDIxNTI3OCAwMDAwMCBuIAowMDAwMjE1MTk3IDAwMDAwIG4g
CjAwMDAyMTU0MjUgMDAwMDAgbiAKMDAwMDIxNTM0NCAwMDAwMCBuIAowMDAwMjE1NzUwIDAwMDAw
IG4gCjAwMDAyMTU1MDcgMDAwMDAgbiAKMDAwMDIxNTU4OCAwMDAwMCBuIAowMDAwMjE1NjY5IDAw
MDAwIG4gCjAwMDAyMjM4NDIgMDAwMDAgbiAKMDAwMDIxNzQzNiAwMDAwMCBuIAowMDAwMjE1OTE1
IDAwMDAwIG4gCjAwMDAyMTU4MzQgMDAwMDAgbiAKMDAwMDIxNjE4MiAwMDAwMCBuIAowMDAwMjE2
MTAxIDAwMDAwIG4gCjAwMDAyMTY0NDkgMDAwMDAgbiAKMDAwMDIxNjM2OCAwMDAwMCBuIAowMDAw
MjE2NzE2IDAwMDAwIG4gCjAwMDAyMTY2MzUgMDAwMDAgbiAKMDAwMDIxNjk4MyAwMDAwMCBuIAow
MDAwMjE2OTAyIDAwMDAwIG4gCjAwMDAyMTcyNTAgMDAwMDAgbiAKMDAwMDIxNzE2OSAwMDAwMCBu
IAowMDAwMjE5MDEwIDAwMDAwIG4gCjAwMDAyMTc2MjcgMDAwMDAgbiAKMDAwMDIxNzU0NiAwMDAw
MCBuIAowMDAwMjE3ODcxIDAwMDAwIG4gCjAwMDAyMTc3OTAgMDAwMDAgbiAKMDAwMDIxODExNSAw
MDAwMCBuIAowMDAwMjE4MDM0IDAwMDAwIG4gCjAwMDAyMTgzNTkgMDAwMDAgbiAKMDAwMDIxODI3
OCAwMDAwMCBuIAowMDAwMjE4NjAzIDAwMDAwIG4gCjAwMDAyMTg1MjIgMDAwMDAgbiAKMDAwMDIx
ODg0NyAwMDAwMCBuIAowMDAwMjE4NzY2IDAwMDAwIG4gCjAwMDAyMjA1ODQgMDAwMDAgbiAKMDAw
MDIxOTIwMSAwMDAwMCBuIAowMDAwMjE5MTIwIDAwMDAwIG4gCjAwMDAyMTk0NDUgMDAwMDAgbiAK
MDAwMDIxOTM2NCAwMDAwMCBuIAowMDAwMjE5Njg5IDAwMDAwIG4gCjAwMDAyMTk2MDggMDAwMDAg
biAKMDAwMDIxOTkzMyAwMDAwMCBuIAowMDAwMjE5ODUyIDAwMDAwIG4gCjAwMDAyMjAxNzcgMDAw
MDAgbiAKMDAwMDIyMDA5NiAwMDAwMCBuIAowMDAwMjIwNDIxIDAwMDAwIG4gCjAwMDAyMjAzNDAg
MDAwMDAgbiAKMDAwMDIyMjE1OCAwMDAwMCBuIAowMDAwMjIwNzc1IDAwMDAwIG4gCjAwMDAyMjA2
OTQgMDAwMDAgbiAKMDAwMDIyMTAxOSAwMDAwMCBuIAowMDAwMjIwOTM4IDAwMDAwIG4gCjAwMDAy
MjEyNjMgMDAwMDAgbiAKMDAwMDIyMTE4MiAwMDAwMCBuIAowMDAwMjIxNTA3IDAwMDAwIG4gCjAw
MDAyMjE0MjYgMDAwMDAgbiAKMDAwMDIyMTc1MSAwMDAwMCBuIAowMDAwMjIxNjcwIDAwMDAwIG4g
CjAwMDAyMjE5OTUgMDAwMDAgbiAKMDAwMDIyMTkxNCAwMDAwMCBuIAowMDAwMjIzNzMyIDAwMDAw
IG4gCjAwMDAyMjIzNDkgMDAwMDAgbiAKMDAwMDIyMjI2OCAwMDAwMCBuIAowMDAwMjIyNTkzIDAw
MDAwIG4gCjAwMDAyMjI1MTIgMDAwMDAgbiAKMDAwMDIyMjgzNyAwMDAwMCBuIAowMDAwMjIyNzU2
IDAwMDAwIG4gCjAwMDAyMjMwODEgMDAwMDAgbiAKMDAwMDIyMzAwMCAwMDAwMCBuIAowMDAwMjIz
MzI1IDAwMDAwIG4gCjAwMDAyMjMyNDQgMDAwMDAgbiAKMDAwMDIyMzU2OSAwMDAwMCBuIAowMDAw
MjIzNDg4IDAwMDAwIG4gCjAwMDAyMjYyNTMgMDAwMDAgbiAKMDAwMDIyNDE5NiAwMDAwMCBuIAow
MDAwMjIzOTU5IDAwMDAwIG4gCjAwMDAyMjQwMzQgMDAwMDAgbiAKMDAwMDIyNDExNSAwMDAwMCBu
IAowMDAwMjI0NTE5IDAwMDAwIG4gCjAwMDAyMjQyODIgMDAwMDAgbiAKMDAwMDIyNDM1NyAwMDAw
MCBuIAowMDAwMjI0NDM4IDAwMDAwIG4gCjAwMDAyMjQ4NDIgMDAwMDAgbiAKMDAwMDIyNDYwNSAw
MDAwMCBuIAowMDAwMjI0NjgwIDAwMDAwIG4gCjAwMDAyMjQ3NjEgMDAwMDAgbiAKMDAwMDIyNTMy
NyAwMDAwMCBuIAowMDAwMjI0OTI4IDAwMDAwIG4gCjAwMDAyMjUwMDMgMDAwMDAgbiAKMDAwMDIy
NTA4NCAwMDAwMCBuIAowMDAwMjI1MTY1IDAwMDAwIG4gCjAwMDAyMjUyNDYgMDAwMDAgbiAKMDAw
MDIyNTY2NiAwMDAwMCBuIAowMDAwMjI1NDI5IDAwMDAwIG4gCjAwMDAyMjU1MDQgMDAwMDAgbiAK
MDAwMDIyNTU4NSAwMDAwMCBuIAowMDAwMjI2MTUxIDAwMDAwIG4gCjAwMDAyMjU3NTIgMDAwMDAg
biAKMDAwMDIyNTgyNyAwMDAwMCBuIAowMDAwMjI1OTA4IDAwMDAwIG4gCjAwMDAyMjU5ODkgMDAw
MDAgbiAKMDAwMDIyNjA3MCAwMDAwMCBuIAowMDAwMjI2NDgxIDAwMDAwIG4gCjAwMDAyMjY0MDAg
MDAwMDAgbiAKMDAwMDIyNjY0NCAwMDAwMCBuIAowMDAwMjI2NTYzIDAwMDAwIG4gCjAwMDAyNDY4
NjggMDAwMDAgbiAKMDAwMDIyOTY1NyAwMDAwMCBuIAowMDAwMjI2NzkxIDAwMDAwIG4gCjAwMDAy
MjY3MTAgMDAwMDAgbiAKMDAwMDIyNzA1OCAwMDAwMCBuIAowMDAwMjI2OTc3IDAwMDAwIG4gCjAw
MDAyMjczMjYgMDAwMDAgbiAKMDAwMDIyNzI0NSAwMDAwMCBuIAowMDAwMjI3NTk0IDAwMDAwIG4g
CjAwMDAyMjc1MTMgMDAwMDAgbiAKMDAwMDIyNzg2MiAwMDAwMCBuIAowMDAwMjI3NzgxIDAwMDAw
IG4gCjAwMDAyMjgxMzAgMDAwMDAgbiAKMDAwMDIyODA0OSAwMDAwMCBuIAowMDAwMjI4Mzk4IDAw
MDAwIG4gCjAwMDAyMjgzMTcgMDAwMDAgbiAKMDAwMDIyODY2NiAwMDAwMCBuIAowMDAwMjI4NTg1
IDAwMDAwIG4gCjAwMDAyMjg5MzQgMDAwMDAgbiAKMDAwMDIyODg1MyAwMDAwMCBuIAowMDAwMjI5
MjAyIDAwMDAwIG4gCjAwMDAyMjkxMjEgMDAwMDAgbiAKMDAwMDIyOTQ3MCAwMDAwMCBuIAowMDAw
MjI5Mzg5IDAwMDAwIG4gCjAwMDAyMzI0OTMgMDAwMDAgbiAKMDAwMDIyOTg4OCAwMDAwMCBuIAow
MDAwMjI5ODA3IDAwMDAwIG4gCjAwMDAyMzAxMzIgMDAwMDAgbiAKMDAwMDIzMDA1MSAwMDAwMCBu
IAowMDAwMjMwMzc2IDAwMDAwIG4gCjAwMDAyMzAyOTUgMDAwMDAgbiAKMDAwMDIzMDYyMCAwMDAw
MCBuIAowMDAwMjMwNTM5IDAwMDAwIG4gCjAwMDAyMzA4NjQgMDAwMDAgbiAKMDAwMDIzMDc4MyAw
MDAwMCBuIAowMDAwMjMxMTA4IDAwMDAwIG4gCjAwMDAyMzEwMjcgMDAwMDAgbiAKMDAwMDIzMTM1
MiAwMDAwMCBuIAowMDAwMjMxMjcxIDAwMDAwIG4gCjAwMDAyMzE1OTYgMDAwMDAgbiAKMDAwMDIz
MTUxNSAwMDAwMCBuIAowMDAwMjMxODQwIDAwMDAwIG4gCjAwMDAyMzE3NTkgMDAwMDAgbiAKMDAw
MDIzMjA4NSAwMDAwMCBuIAowMDAwMjMyMDAzIDAwMDAwIG4gCjAwMDAyMzIzMzAgMDAwMDAgbiAK
MDAwMDIzMjI0OCAwMDAwMCBuIAowMDAwMjM1MzM4IDAwMDAwIG4gCjAwMDAyMzI3MjUgMDAwMDAg
biAKMDAwMDIzMjY0MyAwMDAwMCBuIAowMDAwMjMyOTcwIDAwMDAwIG4gCjAwMDAyMzI4ODggMDAw
MDAgbiAKMDAwMDIzMzIxNSAwMDAwMCBuIAowMDAwMjMzMTMzIDAwMDAwIG4gCjAwMDAyMzM0NjAg
MDAwMDAgbiAKMDAwMDIzMzM3OCAwMDAwMCBuIAowMDAwMjMzNzA1IDAwMDAwIG4gCjAwMDAyMzM2
MjMgMDAwMDAgbiAKMDAwMDIzMzk1MCAwMDAwMCBuIAowMDAwMjMzODY4IDAwMDAwIG4gCjAwMDAy
MzQxOTUgMDAwMDAgbiAKMDAwMDIzNDExMyAwMDAwMCBuIAowMDAwMjM0NDQwIDAwMDAwIG4gCjAw
MDAyMzQzNTggMDAwMDAgbiAKMDAwMDIzNDY4NSAwMDAwMCBuIAowMDAwMjM0NjAzIDAwMDAwIG4g
CjAwMDAyMzQ5MzAgMDAwMDAgbiAKMDAwMDIzNDg0OCAwMDAwMCBuIAowMDAwMjM1MTc1IDAwMDAw
IG4gCjAwMDAyMzUwOTMgMDAwMDAgbiAKMDAwMDIzODE4MyAwMDAwMCBuIAowMDAwMjM1NTcwIDAw
MDAwIG4gCjAwMDAyMzU0ODggMDAwMDAgbiAKMDAwMDIzNTgxNSAwMDAwMCBuIAowMDAwMjM1NzMz
IDAwMDAwIG4gCjAwMDAyMzYwNjAgMDAwMDAgbiAKMDAwMDIzNTk3OCAwMDAwMCBuIAowMDAwMjM2
MzA1IDAwMDAwIG4gCjAwMDAyMzYyMjMgMDAwMDAgbiAKMDAwMDIzNjU1MCAwMDAwMCBuIAowMDAw
MjM2NDY4IDAwMDAwIG4gCjAwMDAyMzY3OTUgMDAwMDAgbiAKMDAwMDIzNjcxMyAwMDAwMCBuIAow
MDAwMjM3MDQwIDAwMDAwIG4gCjAwMDAyMzY5NTggMDAwMDAgbiAKMDAwMDIzNzI4NSAwMDAwMCBu
IAowMDAwMjM3MjAzIDAwMDAwIG4gCjAwMDAyMzc1MzAgMDAwMDAgbiAKMDAwMDIzNzQ0OCAwMDAw
MCBuIAowMDAwMjM3Nzc1IDAwMDAwIG4gCjAwMDAyMzc2OTMgMDAwMDAgbiAKMDAwMDIzODAyMCAw
MDAwMCBuIAowMDAwMjM3OTM4IDAwMDAwIG4gCjAwMDAyNDEwMjggMDAwMDAgbiAKMDAwMDIzODQx
NSAwMDAwMCBuIAowMDAwMjM4MzMzIDAwMDAwIG4gCjAwMDAyMzg2NjAgMDAwMDAgbiAKMDAwMDIz
ODU3OCAwMDAwMCBuIAowMDAwMjM4OTA1IDAwMDAwIG4gCjAwMDAyMzg4MjMgMDAwMDAgbiAKMDAw
MDIzOTE1MCAwMDAwMCBuIAowMDAwMjM5MDY4IDAwMDAwIG4gCjAwMDAyMzkzOTUgMDAwMDAgbiAK
MDAwMDIzOTMxMyAwMDAwMCBuIAowMDAwMjM5NjQwIDAwMDAwIG4gCjAwMDAyMzk1NTggMDAwMDAg
biAKMDAwMDIzOTg4NSAwMDAwMCBuIAowMDAwMjM5ODAzIDAwMDAwIG4gCjAwMDAyNDAxMzAgMDAw
MDAgbiAKMDAwMDI0MDA0OCAwMDAwMCBuIAowMDAwMjQwMzc1IDAwMDAwIG4gCjAwMDAyNDAyOTMg
MDAwMDAgbiAKMDAwMDI0MDYyMCAwMDAwMCBuIAowMDAwMjQwNTM4IDAwMDAwIG4gCjAwMDAyNDA4
NjUgMDAwMDAgbiAKMDAwMDI0MDc4MyAwMDAwMCBuIAowMDAwMjQzODczIDAwMDAwIG4gCjAwMDAy
NDEyNjAgMDAwMDAgbiAKMDAwMDI0MTE3OCAwMDAwMCBuIAowMDAwMjQxNTA1IDAwMDAwIG4gCjAw
MDAyNDE0MjMgMDAwMDAgbiAKMDAwMDI0MTc1MCAwMDAwMCBuIAowMDAwMjQxNjY4IDAwMDAwIG4g
CjAwMDAyNDE5OTUgMDAwMDAgbiAKMDAwMDI0MTkxMyAwMDAwMCBuIAowMDAwMjQyMjQwIDAwMDAw
IG4gCjAwMDAyNDIxNTggMDAwMDAgbiAKMDAwMDI0MjQ4NSAwMDAwMCBuIAowMDAwMjQyNDAzIDAw
MDAwIG4gCjAwMDAyNDI3MzAgMDAwMDAgbiAKMDAwMDI0MjY0OCAwMDAwMCBuIAowMDAwMjQyOTc1
IDAwMDAwIG4gCjAwMDAyNDI4OTMgMDAwMDAgbiAKMDAwMDI0MzIyMCAwMDAwMCBuIAowMDAwMjQz
MTM4IDAwMDAwIG4gCjAwMDAyNDM0NjUgMDAwMDAgbiAKMDAwMDI0MzM4MyAwMDAwMCBuIAowMDAw
MjQzNzEwIDAwMDAwIG4gCjAwMDAyNDM2MjggMDAwMDAgbiAKMDAwMDI0NjcxOCAwMDAwMCBuIAow
MDAwMjQ0MTA1IDAwMDAwIG4gCjAwMDAyNDQwMjMgMDAwMDAgbiAKMDAwMDI0NDM1MCAwMDAwMCBu
IAowMDAwMjQ0MjY4IDAwMDAwIG4gCjAwMDAyNDQ1OTUgMDAwMDAgbiAKMDAwMDI0NDUxMyAwMDAw
MCBuIAowMDAwMjQ0ODQwIDAwMDAwIG4gCjAwMDAyNDQ3NTggMDAwMDAgbiAKMDAwMDI0NTA4NSAw
MDAwMCBuIAowMDAwMjQ1MDAzIDAwMDAwIG4gCjAwMDAyNDUzMzAgMDAwMDAgbiAKMDAwMDI0NTI0
OCAwMDAwMCBuIAowMDAwMjQ1NTc1IDAwMDAwIG4gCjAwMDAyNDU0OTMgMDAwMDAgbiAKMDAwMDI0
NTgyMCAwMDAwMCBuIAowMDAwMjQ1NzM4IDAwMDAwIG4gCjAwMDAyNDYwNjUgMDAwMDAgbiAKMDAw
MDI0NTk4MyAwMDAwMCBuIAowMDAwMjQ2MzEwIDAwMDAwIG4gCjAwMDAyNDYyMjggMDAwMDAgbiAK
MDAwMDI0NjU1NSAwMDAwMCBuIAowMDAwMjQ2NDczIDAwMDAwIG4gCjAwMDAyNDcwODQgMDAwMDAg
biAKMDAwMDI0NzAwMiAwMDAwMCBuIAowMDAwMjQ3MjQ5IDAwMDAwIG4gCjAwMDAyNDcxNjcgMDAw
MDAgbiAKMDAwMDI0NzQ3OSAwMDAwMCBuIAowMDAwMjQ3MzE1IDAwMDAwIG4gCjAwMDAyNDczOTcg
MDAwMDAgbiAKMDAwMDI0NzYzNyAwMDAwMCBuIAowMDAwMjQ3NTU1IDAwMDAwIG4gCjAwMDAyNDc3
ODUgMDAwMDAgbiAKMDAwMDI0NzcwMyAwMDAwMCBuIAowMDAwMjQ4Mjk1IDAwMDAwIG4gCjAwMDAy
NDg1ODcgMDAwMDAgbiAKMDAwMDI0OTA0NyAwMDAwMCBuIAowMDAwMjQ5Mzc4IDAwMDAwIG4gCjAw
MDAyNTA3MDEgMDAwMDAgbiAKMDAwMDI1MDc4OCAwMDAwMCBuIAowMDAwMjUxMzE1IDAwMDAwIG4g
CjAwMDAyNTE0NjEgMDAwMDAgbiAKMDAwMDI1MTY1OCAwMDAwMCBuIAowMDAwMjYzMzE0IDAwMDAw
IG4gCjAwMDAyNjM1NjYgMDAwMDAgbiAKMDAwMDI2NDQ3MyAwMDAwMCBuIAowMDAwMjY1MDM3IDAw
MDAwIG4gCjAwMDAyNzg0MjkgMDAwMDAgbiAKMDAwMDI3ODY3NSAwMDAwMCBuIAowMDAwMjc5NjYz
IDAwMDAwIG4gCnRyYWlsZXIKPDwvU2l6ZSA1MzYKL1Jvb3QgNTI3IDAgUgovSW5mbyAxIDAgUj4+
CnN0YXJ0eHJlZgoyODAyMDcKJSVFT0YK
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
