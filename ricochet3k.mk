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
constexpr int kMaxSt = 24, kHistCells = 50, kHistSkip = 5, kSubBlock = 16, kDefWin = 1;
constexpr std::array<int, 11> kWinMs = {{20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60}};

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
    bool step = true, glideMode = false; Glide glide = Glide::None; int win = kDefWin;
  };

  double sr = 48000;
  Params p; float envSt = 0, gF = 0; int gSign = 1, gDir = 0; double gTau = 0.0;
  bool enabled = false, running = false, toneWasOff = true;
  Smoother wetSm, mixSm, toneSm;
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
  LR4 wetLP, dryHP;

  int winSamp(int i) const { return int(sr * kWinMs[size_t(i)] * 0.001); }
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
    int reach = winSamp(int(kWinMs.size()) - 1) + maxCorr + fMax + 2 * sLead + 3 * (sLeadLong + 4) + 64;
    ring.init(reach);
    ringDec.init(reach / coarse + 8);
    for (Voice& V : vo) {
      V.ref.assign(size_t(maxCorr), 0);
      V.refDec.assign(size_t(maxCorr / coarse + 1), 0);
      V.vs.reset(sr, kBlendSec);
    }
    dryRing.init(minDel() + 8);
    wetLP.prepare(sr, LR4::Type::LP); dryHP.prepare(sr, LR4::Type::HP);
    toneSm.reset(sr, kBlendSec); toneWasOff = true; setTone(p.tone);
    wetSm.reset(sr, kBlendSec); mixSm.reset(sr, kBlendSec); mixSm.setNow(mixTarget());
    applyWin(); hardReset();
  }

  void applyWin() {
    dMin = minDel(); dMax = winSamp(p.win);
    corrLen = std::min(dMax, int(sr * kMaxCorrMs * 0.001));
    corrLenDec = corrLen / coarse;
    for (Voice& V : vo) { v = &V; updateFade(); }
    v = &vo[0];
  }

  // Weight of voice 1 in the output (voice 0 gets the rest).
  // Active: voice 0 = Pitch 1, voice 1 = Pitch 2, Mix crossfades them.
  // Glide: voice 0 glides from Pitch 1 by +-|Pitch 2|, voice 1 holds Pitch 1. Mix sets where the
  // glide lands: 100% = all gliding voice (classic glide), 50% = both, 0% = glide muted.
  // The held voice fades in over the first semitone of travel, so at rest only voice 0 sounds
  // (two shifters on the same pitch would comb-filter).
  float mixTarget() const {
    float m = clampV(p.mix, 0.0f, 1.0f);
    if (!p.glideMode) return m;
    float a1 = p.step ? std::round(p.st) : p.st;
    float mag = std::abs(p.step ? std::round(p.st2) : p.st2);
    if (mag <= 1e-3f) return 0.0f;
    float g = clampV(a1 + float(gSign) * mag * gF, -float(kMaxSt), float(kMaxSt));  // where the glide is now
    float s = std::min(1.0f, std::abs(g - a1) / std::min(1.0f, mag));
    return (1.0f - m) * s;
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
      wetLP.set(c); dryHP.set(c);
      if (toneWasOff && !toneSm.active() && toneSm.cur <= 0.0f) {
        wetLP.reset(); dryHP.reset(); dryRing.clear();
      }
      toneWasOff = false;
    } else {
      toneWasOff = true;
    }
    toneSm.set(on ? 1.0f : 0.0f);
  }

  void setParams(const Params& np) {
    int w = clampV(np.win, 0, int(kWinMs.size()) - 1);
    if (w != p.win) { p.win = w; applyWin(); for (Voice& V : vo) V.sc = Search{}; }
    p.st = clampV(np.st, -float(kMaxSt), float(kMaxSt));
    p.st2 = clampV(np.st2, -float(kMaxSt), float(kMaxSt));
    p.step = np.step; p.glideMode = np.glideMode; p.glide = np.glide;
    p.rise = std::max(0.0f, np.rise); p.fall = std::max(0.0f, np.fall);
    p.curve = clampV(np.curve, -1.0f, 1.0f);
    if (np.tone != p.tone) { p.tone = np.tone; setTone(p.tone); }
    p.mix = np.mix;
    mixSm.set(mixTarget());
  }

  void hardReset() {
    ring.clear(); ringDec.clear(); dryRing.clear(); wetLP.reset(); dryHP.reset();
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
    // Glide: Pitch 1 is the base, Up/Down glide by |Pitch 2| from it (sign ignored).
    float mag = std::abs(a2);
    if (p.glide != Glide::None && gF <= kGZero) gSign = (p.glide == Glide::Down) ? -1 : 1;
    float tgt = glideTarget();
    float tMs = p.glide != Glide::None ? p.rise : p.fall;
    if (gF == tgt) {
      v->gliding = false; gDir = 0;
    } else if (tMs <= 0.0f || mag <= 0.0f) {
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
    envSt = clampV(a1 + float(gSign) * mag * gF, -float(kMaxSt), float(kMaxSt));
    applySt(p.step ? std::round(envSt) : envSt);
  }

  int maxLeadNow() const {
    if (!v->gliding) return sLeadLong;
    float activeSt = p.step ? std::round(p.st2) : p.st2;
    float mag = std::abs(activeSt);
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
      running = enabled = true; wetSm.set(1); wetLP.reset();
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

  void subBlock(float* buf, int n) {
    mixSm.set(mixTarget());
    if (!running) mixSm.setNow(mixSm.tgt);
    float a1 = p.step ? std::round(p.st) : p.st;
    float a2 = p.step ? std::round(p.st2) : p.st2;
    bool w1on = (mixSm.tgt < 1.0f) || (mixSm.cur < 1.0f);
    bool w2on = (mixSm.tgt > 0.0f) || (mixSm.cur > 0.0f);
    bool want[2], up[2];
    if (!p.glideMode) {
      want[0] = w1on && std::abs(a1) > 1e-3f;
      up[0] = a1 > 0.0f;
    } else {
      bool held = p.glide != Glide::None && std::abs(a2) > 1e-3f;
      want[0] = w1on && (std::abs(a1) > 1e-3f || held || std::abs(envSt) > 1e-3f);
      float goal = a1 + (p.glide == Glide::Up ? std::abs(a2) : p.glide == Glide::Down ? -std::abs(a2) : 0.0f);
      up[0] = goal > 0.0f;
    }
    const float b1 = p.glideMode ? a1 : a2;  // voice 1: Pitch 2, or the held Pitch 1 in Glide
    want[1] = w2on && std::abs(b1) > 1e-3f;
    up[1] = b1 > 0.0f;
    manageVoices(want, up);

    if (!running) {
      bool hp = (p.tone > 0.0f) || toneSm.active();
      for (int i = 0; i < n; ++i) {
        int64_t now = written++; float dry = buf[i];
        writeSample(now, dry);
        if (hp) dryRing.write(now, dryHP.run(dry));
        detectOnset(dry);
      }
      return;
    }
    v = &vo[0]; updateEnv(n);
    if (vo[0].act) planVoice();
    v = &vo[1];
    if (vo[1].act) { applySt(b1); planVoice(); }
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

  bool needSubBlock() const {
    if (!p.glideMode) return false;
    return gF != glideTarget();
  }

  void process(float* buf, int n) {
    if (sr <= 0 || !buf || n <= 0) return;
    if (!needSubBlock()) {
      subBlock(buf, n);
      return;
    }
    for (int off = 0; off < n; off += kSubBlock) subBlock(buf + off, std::min(kSubBlock, n - off));
  }
};

struct Inst {
  PitchShift sh; PitchShift::Params p;
  const float* in = nullptr; float* out = nullptr;
  const float *pitch = nullptr, *mix = nullptr, *pitch2 = nullptr, *rise = nullptr, *curve = nullptr, *fall = nullptr;
  const float *step = nullptr, *glideMode = nullptr, *tone = nullptr, *buf = nullptr, *up = nullptr, *down = nullptr;
};

LV2_Handle instantiate(const LV2_Descriptor*, double sr, const char*, const LV2_Feature* const*) {
  auto* s = new Inst(); s->sh.prepare(sr); return s;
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
    default: break;
  }
}
void activate(LV2_Handle h) { static_cast<Inst*>(h)->sh.hardReset(); }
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
  s->sh.setParams(s->p);
  if (s->out != s->in) std::memcpy(s->out, s->in, size_t(n) * sizeof(float));
  s->sh.process(s->out, int(n));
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
  lv2:port [ lv2:symbol "pitch" ; pset:value -8.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_monu>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-4 Monu" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -4.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_peri>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "-1 Peri" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -1.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_tess>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "+1 Tess" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 1.0 ] , [ lv2:symbol "mix" ; pset:value 0.0 ] , [ lv2:symbol "pitch2" ; pset:value 0.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_bitter>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "~12 Bitter" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value -6.0 ] , [ lv2:symbol "mix" ; pset:value 50.0 ] , [ lv2:symbol "pitch2" ; pset:value 6.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value 0.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 1.0 ] , [ lv2:symbol "glide" ; pset:value 0.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .

<urn:guky667:ricochet3k#preset_strand>
  a pset:Preset ;
  lv2:appliesTo <urn:guky667:ricochet3k> ;
  rdfs:label "/24 Strand" ;
  lv2:port [ lv2:symbol "pitch" ; pset:value 0.0 ] , [ lv2:symbol "mix" ; pset:value 50.0 ] , [ lv2:symbol "pitch2" ; pset:value 24.0 ] , [ lv2:symbol "rise" ; pset:value 150.0 ] , [ lv2:symbol "curve" ; pset:value -25.0 ] , [ lv2:symbol "fall" ; pset:value 150.0 ] , [ lv2:symbol "step" ; pset:value 0.0 ] , [ lv2:symbol "glide" ; pset:value 1.0 ] , [ lv2:symbol "tone" ; pset:value 4000.0 ] , [ lv2:symbol "buffer" ; pset:value 1.0 ] .
endef

define RICOCHET3K_PLUGIN_TTL
@prefix doap: <http://usefulinc.com/ns/doap#> .
@prefix foaf: <http://xmlns.com/foaf/0.1/> .
@prefix lv2: <http://lv2plug.in/ns/lv2core#> .
@prefix mod: <http://moddevices.com/ns/mod#> .
@prefix pg: <http://lv2plug.in/ns/ext/port-groups#> .
@prefix pprops: <http://lv2plug.in/ns/ext/port-props#> .
@prefix rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .
@prefix units: <http://lv2plug.in/ns/extensions/units#> .

<urn:guky667:ricochet3k>
  a lv2:Plugin , lv2:PitchPlugin ;
  doap:name "RicocheT3K" ;
  mod:brand "guky667" ;
  mod:label "RicocheT3K" ;
  doap:license <http://opensource.org/licenses/MIT> ;
  doap:maintainer [ foaf:name "guky667, Gemini & Claude" ; foaf:homepage <https://mod.audio> ] ;
  rdfs:comment "Low-latency mono TD-PSOLA pitch shifter with two blendable pitches, quantized STEP and momentary Glide modes." ;
  lv2:minorVersion 4 ; lv2:microVersion 2 ;
  lv2:optionalFeature lv2:hardRTCapable ;
  lv2:port [
    a lv2:InputPort , lv2:AudioPort ; lv2:index 0 ; lv2:symbol "in" ; lv2:name "Audio In"
  ] , [
    a lv2:OutputPort , lv2:AudioPort ; lv2:index 1 ; lv2:symbol "out" ; lv2:name "Audio Out"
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
    lv2:portProperty lv2:integer , lv2:enumeration ; lv2:default 1 ; lv2:minimum 0 ; lv2:maximum 10 ;
    lv2:scalePoint [ rdfs:label "20 ms" ; rdf:value 0 ] ;
    lv2:scalePoint [ rdfs:label "24 ms" ; rdf:value 1 ] ;
    lv2:scalePoint [ rdfs:label "28 ms" ; rdf:value 2 ] ;
    lv2:scalePoint [ rdfs:label "32 ms" ; rdf:value 3 ] ;
    lv2:scalePoint [ rdfs:label "36 ms" ; rdf:value 4 ] ;
    lv2:scalePoint [ rdfs:label "40 ms" ; rdf:value 5 ] ;
    lv2:scalePoint [ rdfs:label "44 ms" ; rdf:value 6 ] ;
    lv2:scalePoint [ rdfs:label "48 ms" ; rdf:value 7 ] ;
    lv2:scalePoint [ rdfs:label "52 ms" ; rdf:value 8 ] ;
    lv2:scalePoint [ rdfs:label "56 ms" ; rdf:value 9 ] ;
    lv2:scalePoint [ rdfs:label "60 ms" ; rdf:value 10 ]
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 12 ; lv2:symbol "glide_up" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Glide Up" ;
    lv2:portProperty lv2:integer , lv2:toggled , mod:preferMomentaryOnByDefault ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
  ] , [
    a lv2:InputPort , lv2:ControlPort ; lv2:index 13 ; lv2:symbol "glide_down" ; pg:group <urn:guky667:ricochet3k#g_glide> ; lv2:name "Glide Down" ;
    lv2:portProperty lv2:integer , lv2:toggled , mod:preferMomentaryOnByDefault ;
    lv2:default 0 ; lv2:minimum 0 ; lv2:maximum 1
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
    <div class="r3k-hd"><b>RicocheT3K</b><span>guky667</span></div>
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
  <div class="mod-pedal-input">{{#effect.ports.audio.input}}<div class="mod-input mod-input-disconnected" title="{{name}}" mod-role="input-audio-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-input-image"></div></div>{{/effect.ports.audio.input}}</div>
  <div class="mod-pedal-output">{{#effect.ports.audio.output}}<div class="mod-output mod-output-disconnected" title="{{name}}" mod-role="output-audio-port" mod-port-symbol="{{symbol}}"><div class="mod-pedal-output-image"></div></div>{{/effect.ports.audio.output}}</div>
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
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-on .r3k-r1>.r3k-p2 span{color:#ffff66}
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
    st: { step: 1, glide: 0, glide_up: 0, glide_down: 0 },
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
    var rise = Math.max(0, cv.rise), fall = Math.max(0, cv.fall);
    var X0 = 4, W = 268, TOP = 6, BOT = 60, wh = W * 0.1, wr = 0, wf = 0;
    if (rise + fall > 0) { wr = (W - wh) * rise / (rise + fall); wf = (W - wh) * fall / (rise + fall); }
    else wh = W;
    function yOf(f) {
      if (step && mag > 0) f = Math.round(f * mag) / mag;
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
    else if (mag <= 0) txt = 'SET PITCH 2 TO GLIDE';
    else if (cv.mix <= 0) txt = 'MIX 0%: GLIDE MUTED';
    else txt = (pc > 0 ? '+' : pc < 0 ? '\u2212' : '') + Math.abs(pc) + '% \u00b7 ' + fmtSt(base) + ' \u00b1' + (step ? mag : mag.toFixed(1)) + ' st';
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
    setClass(box, 'dim', !cv.glide || mag <= 0 || cv.mix <= 0);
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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAJECAMAAABQNw0TAAADAFBMVEXbzbvVvZHBr5Kjp6+cmJOK
iIl8eXltcGjlYF9oaVhjZmhhX1daXmdaXFJVVld0Tj5WTkFRUlZPTk1LTlVMTU1JSkxJR0VGSU9G
R0g6TlhDREhDQT4+QUVYNzZBPjlBOi9BOi1BLTJAPDc8PkU6PUQ8PT49Ojc4Oj03Nzg4NjI3NTE2
My4zNjo0MzE1Mi8xMjQ0MS0vMTQyLyoxLikwLiowLSkzLiMuLi4pLjM8KS4wKiotKigrKioqJygo
KjAoKS0mKC4nKCwnJiklKC4lJy4lJy0lKCslJywlJyslJiwkJywkJiwkJiskJiokJSwkJSskJSkh
Jy0jJSsjJSojJSkhJSomJCcjJCsjJCojJCgiJCoiJCkiJCgiIykiIychJCkhIykhIyghIychIigh
IiYgIyggIikgIiggIicgIiYeIicjICMgIScgISYgISQgHyEfIScfISYfISUfICYfICUfICMfHyEe
ISUeICYeICUeICQeHyUeHyQeHyMeHiMdICQdHyUdHyQdHyMdHiQdHiMdHiIdHSIYICUcHiQcHiMc
HiIbHiIcHiAcHSMcHSIcHSEbHSIbHSEbHSAWHSMcHCEbHCIbHCEbHB8aHCEaHCAaHB8aGyEaGyAa
Gx8aGx4ZHCAZGyAZGx8ZGx4aGh8ZGh8aGh4ZGh4ZGR4ZGR0YGh8YGh4YGh0YGR4YGR0YGRwYGBwV
GyAXGR4XGR0XGRwUGR4XGB0XGBwXGBsWGBwWGBsTGB0XFxwWFxwWFxsWFxoVFxsVFxoSFx0WFhoV
FhsVFhoVFhkVFRkUFhoUFhkUFhgUFRoUFRkUFRgUFBgTFRgTFBgTFBcSFBcTExcSExcSExYSEhYS
EhUREhURERQQEhUQERUQERQQERMPERQQEBMPEBMPEBIOEBIPDxIODxMODxIODxENDxINDhAMDhAM
DRAMDQ8LDQ8MDA4LDA8LDA0KCw4KCwwKCgsJCg0JCgsJCQwICQwJCQoICAsICAgHCAkHBwkHBwgH
BwcGBwkGBgcFBgcUIEOlAAC8ZElEQVR42u39D2BTV3rnjZsYm+AyxAyhznqchBlgnYBewJkJeCbB
hnQpcSE/GHuan7HH1Irpz0pjZxB2ZiNbma1sMY20QVjTGdlKrRQxqoYRFuwramHeWJhfsIMndrAJ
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
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACMAAABACAMAAACnZz6fAAADAFBMVEVhYWFZVU5QTkxKTVJKSUtG
SE1ER01CREpNPkA+PkA9PT87PUI6NzI2NzwzNDc0MzNMLzM+LDExMTAwLi0vMDYuLzMuLjIvMCwu
LystLzUrLTMsLS0qLDEpKzEqKy47KCwpKSsoKjAoKS4oKionKS8nKS4nKSsnKC0nJysmKC0mJywm
JiglKC4lJy0lJywlJyslJiwkJiwlJiokJiskJiohJiw0JSknJCckJSskJSokJCokJScjJSsjJSoj
JSkjJCojJCkjJCgjJCcjIyciJSwiJCoiJCkiJCgiIyoiIykiIygiIyciIyYgJSohIykhIyghIycg
IykoIiUjIB4iIiYiHxshIikhIighIichIiYhIiQhHyAgIikgIiggIicgIiYgISggIScgISYgISUg
ISQgICQfIicfISgfIScfISYfISUfICYfICUfICQfICMfHyIeICYeICUeICQdICUeHyUeHyQdHyUd
HyQeHyMeHyIdHyMdHyIeHiMdHiQdHiMdHiIeHiAdHiAcHiUcHiMcHiIYICYZHiMdHSEcHSMcHSIc
HSEeHR4fHRkcHR8cHB8bHSIbHSEbHR4bHCIbHCEbHCAbHB8bHB4aHSIaHCIaHCEaHCAaHB4bGyAa
GyEaGyAaGx8bGx4cGxobGx0aGx4aGx0aGh0aGhwbGRgZHSIZGyAZGx8XHCEVHCAZGiAZGh8ZGh4Z
Gh0ZGhwYGh4VGh8ZGR0YGR4YGR0ZGRwZGRsYGRwYGRsXGR4XGR0XGRwTGR4YGBsZGBYXGB0XGBwX
GBsWGBwWFx0WFxwYFxgWFxsWFxoWFhYVFxsTGB0VFhsVFhoVFhgTFhoUFRgTFRkRFRkUFBYTFBcU
FBQSEhQRExYSERMPEhUQEBMQEBIOEBMPDxEODxIODhANDhANDRAMDREMDRANDQ8MDQ8MDA4KDRAL
DBALDA8KDA8LDA0LCw4KCw8KCw4LCw0LCg0KCg0JCw4JCg4JCg0ICg4JCQsICQ0ICQwICAoHCQ0H
CAwHBwgGBgYEBAQUzTzHAAAH30lEQVR42m2Vf1hT1xnHL00xKj+UDYvQUAvIUnDILrRM5g3Bdrk2
RBO0YsAulyboyhUQLiW7lNkb8IqaPECYiSLpliCIE3QJTU2QmQ6CiCBFBMHf4OwQbazi8BdSxJ4b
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
YII=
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
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU4KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjEz
MTAwMzQzKzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTMxMDAzNDMrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAz
MDAKL0hlaWdodCA1NDQKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyMjIy
Nz4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABAMDAwMCBAMDAwQEBAUGCgYGBQUG
DAgJBwoODA8ODgwNDQ8RFhMPEBURDQ0TGhMVFxgZGRkPEhsdGxgdFhgZGP/bAEMBBAQEBgUGCwYG
CxgQDRAYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGBgYGP/A
ABEIAiABLAMBIgACEQEDEQH/xAAfAAABBQEBAQEBAQAAAAAAAAAAAQIDBAUGBwgJCgv/xAC1EAAC
AQMDAgQDBQUEBAAAAX0BAgMABBEFEiExQQYTUWEHInEUMoGRoQgjQrHBFVLR8CQzYnKCCQoWFxgZ
GiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoOEhYaHiImKkpOU
lZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4eLj5OXm5+jp6vHy8/T1
9vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAAAQIDBAUGBwgJCgv/xAC1EQACAQIEBAMEBwUEBAAB
AncAAQIDEQQFITEGEkFRB2FxEyIygQgUQpGhscEJIzNS8BVictEKFiQ04SXxFxgZGiYnKCkqNTY3
ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqCg4SFhoeIiYqSk5SVlpeYmZqio6Sl
pqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2dri4+Tl5ufo6ery8/T19vf4+fr/2gAMAwEA
AhEDEQA/APjFEAHIyatRWd3Om+C1nkXpuRCRRZwrPqNvA+dskiqcehNLPPNd3WWY8ttRAcKozgAD
sK08kIf/AGZqP/QPuf8Av0aP7M1L/oH3P/fs16Jd/AH4nWk01v8A2fpdzeQoZGsbXVreW5IA3cRB
tx45wBXBWultc6LqGoNqNjbmy2ZtbiUpPPubb+6THzberZIwKyhWhNXjJMqUHHdEP9mal/z4XP8A
37NH9maj/wA+Fz/36NV1VyjMAxVfvMM4X6ntSqHdtqB2b+6oJP5VrqToTjTNS/58Lr/v0aX+zNS/
6B9z/wB+jVXP+0fzqaK3nlvYrQBklldY1D5XBYgDPtzRqBJ/Zmo/9A+5/wC/Ro/szUv+fC5/79mt
DxV4a1Pwd4x1Lwzq5ia806f7PM9u5eMvtDYVsDPBFY+HKswDFV+8RnA+vpSjLmSaegNWdmWf7L1L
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
w+eh5b7ye76f8EwDDg5MgDrQ23aDaIenYnxNDlJMUGGOupzHNBGZanKxpelSAMEjgrlp0h9cdCom
7bkgq1BVNO+G9WubyBcFbadCt94G7Yvnf4YC1jEXLAt+rYo8sv62MC1vvKp4wi2Mpbcr4y9hizzW
dP7SVYMDXbdtJummKtA7EkQOy6v/rKLB5OUr5CnBO1KbLtYianb97MixhZRGbt5oevPsQDnviSrA
yDNp7vuiXJMyWLL2W6xqh3I1uf4hTdkhuB74TgeMljpDzSnjjY96q7Dw96fve2nj/wHUCv+XCmVu
ZHN0cmVhbQplbmRvYmoKMTAgMCBvYmoKPDwvQ0EgMQovY2EgMQovTEMgMAovTEogMAovTFcgMQov
TUwgNAovU0EgdHJ1ZQovQk0gL05vcm1hbD4+CmVuZG9iagoxMSAwIG9iago8PC9DQSAxCi9jYSAx
Ci9MQyAwCi9MSiAwCi9MVyAyLjUKL01MIDQKL1NBIHRydWUKL0JNIC9Ob3JtYWw+PgplbmRvYmoK
MTIgMCBvYmoKPDwvRmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDE0ODE5Pj4gc3RyZWFtCnic
7X1tr+W4jeb38yv8cWaAuEVR1AvQaKCruiu7wGaBTAqYz5nadM8sqrOTngwwP39B2ZIo26xjneu6
t6pxgyCpKx9bEqkX8nkoaraY8n8mM5npd7P4MzqYE6QUpw+/3P52A0+ztzQB4QyWJgsuzd4kN6EF
O5OLcfr1L7d/+afpr7e/3XAGoOSszd9tf5Wv/A6NtzPZgPx1mGCa3fTPv5/Wf/368+2b3+P083/e
vnn/w/Ttt9/84e3//GEy03ffvfnh7c1MYIOdfDKT9VzpT7c5Ro/THJODaU4mRf7YvvDXn28//uHt
7Zv3f/7Xj3+p34X2XYN2AsOtyJ/N/8xl5EuZpbCUOcRSZiYAi7s3c9nmTS7bvJnC/k0u276ZwuZN
lsL2zVy2eZPLNm8e1GkP6rS7OhHT7s1ctnmTy8SbcySY5hCjnWbvAiz62ZQV9fwPW3Vjm24wUtb5
+sXtL7H9MlqUv5zBUJpmAAzTDIiYK98Vltr/9//765/+/ut/ffh7/bRbP/3m/e2bd24CmIPlWULT
+59usEwdmPzsKc8Q49L0/pfbt8bY77+b3v/fW5o9xECJZ8P7/zN9a4x7lx+42YCPwYsHb7UHIT+I
M8ZIkLA9iPlBmJMLyUKsDwyWT4UUIYb6AOz6wEZjksH7b1i39sP45JxtD5zPD/ycnCeP7QEtzaXZ
G4jRpvsdpLT2w2NMCLsO/vj+NlvvwyT/lxW5K9QVSVKRpCkSTJg3ily742ZKLhrRHbJrq8GnYJFa
q79fHziMnlI48WAZEzhbougcHAngqSPZnxKA9TgnH0M/lt3a7ggGk2v6sX4dmRAtWfL1AYYiG4o2
JNfeeLv21JEHoCYCTOunDHjixbu+UQa5Mw5tcNshi3OwZAiaYsyborEACdxuZA6oklDRmHmr1AE/
rK1KLlqAcL+5rkgXIoAP/v6ooLK2cLH1Jz5Fb8tkRQJI4kGZxWDI2d16sG+t9oJ7UyRlgwUxFNxb
bWynIilIziDcV1Nd76xJIYS23rmgqemdNkZUbdCDc3TfKgJNJFpzH+jgcD/UoaB+Ck1+AGYGMJEI
7uuW3iiVAIhKfIDj2tG3N+pGaqKJAcSDd2sdZGP0og51jbGhfMqij/JTYo2xySvDpGuuXGNsOiN3
ucaYiMfDHeLxPAhRzmb5KYxixK2agtkBOS9WUblexSQW5G69Wqz2OwrpVgATxOiVS4DzyjCxUQjr
zBLQdf3eDPnx/cAG52nd4K6cLLi+EU1MydCJuaIud0XQzqGxqAhaLixqq6BsDI41QMJSHF8gx40Y
dQdQ10FVVuqSqrXqWRbIL1PnpOlc3dtVu2J8cx/eLcftI/2NtEoXLFES+5Vu56kPVJNRsYN0GZ4Z
C/1aJ8cCOXuoDoikbKJyu1JX4K4bGJXlv/uUVrm+NMuxQGLvOWe2yb1HbVUndmfP9Fzbdsel2xtI
wbgTtWsGkt5DddtV7U/VflC7rjZXrrvd1v79+LYboWy72rKiT0dtdulrWmcSSaOPolL7hWuwjhFo
S5T+KXXLUBfn8aVWdX6u83H0Dqo+qjoaNA3qHRyWle5SU6nDAUQx5zsX55RJpeIrqs7HP/WyUM2w
lTm+Op8b7d1OJudgSIrO4ynr7FTlcic7Z/vK3VJ37sY3caQyGpxl9Z6ofXj7Gd/E1TGqTvR1Ero5
QkjeigdJWUzuNXdoJ0uxIKRLdTR7jyGeWT50A1l7MG4gX7k4P8fu89Wa7U904fTddRSdHYe+H2jU
sH+sS2R45A7j0nrHx13X8Zk5bE+d69+w+d9toR13IbFLfbOSeiIpXdUvOLXCdLCi6garsOLwpotx
3WAoBEQ4wfOshOkeHu2wZAJlsepwXs1FPTfYO32oHrW2feuonWZP6bC0H94oAVxhU4en6TClpc9G
1eS6Y+PvzQv341p5iB6d3xn/P77XaNgwFlAAzqySW+10PzukaKT1Z4s5TiZB3C2icUZng9vzaFfQ
6nGMVm/dURFpwMsejFszqkExjrJe2I/xDto3q+ojQCIj7IAfquqfGlCQRgMKmvJ1Q79MOPLGWjGv
dEtPW1C0cvVDwx6Dujro407bZnScaJgJUcf2A7iEqiZViMOtGkeWxkGRcTNMD724DpnEEicFnsCY
M3Wo/ty4r6WOqy89IKQDg54WL9GBEsJz6ghyFQx6onfd2XOngk46e+6LCTrpELWncaqdqd5xKijR
ORWiUjkVNfihWmvnNzHydzexr2x1VCGqU6EsT9tDH1igxjt43Vr3HCuzBpaMBymOu0hX8lXX0TkP
GFpqHapHp+5Kquc8HqRyCgyWS9oDQVjDCMC55nY0iGyupIn1jUEFkDTU54FQhjuAxR16pJOuGmAn
rTyQZPIpDKfj87VZ+0DEQlsybEp4HCjSQWcPkB0QbMFwLgwTuo5qr5AM+midOWEq6ZuruqAObxin
lHxOIhrk9AAvpMIfwyjcszT3QhprFH4c3y8uDFHUjbxxuEDz0saJiOHdTV+YxYbfY89S6t2Cpu0j
4zvoc3Aa5xbELiJ62EsbJ//PMS3jVuy5aLVxkUhYAPEMYzSO2H1fKrdAdt+PoY0ylnNTusk1vqpc
iOpdF230HFEBVx7a+o2E6enDZ3wLVb2b4VapsQdfJ0XiZ2C/NR2foek6+LKDQXNJVONfZahVv+6J
67/clfRl/mn+6RONgeGwtwd6rkYuqi77MwDidwlrMGOMta1cvy1BhgktgNy4l1Z+86f/+PNfv/32
m+8//P2//vzx/V/+++/TP/z00z9O3303cX1b3hrw+5W8/MPbW5pdsjEcHSzZHoZfV8sr2G6AMbq7
yWJ8DXwW8jpd1yo9zv6yILYHKAxt/9Z3SvVUgEoJDptN+mAImtjf1jH8VNoe7ChvL2Z0OXKL1npv
n0RHqcv98J75mzHrNB99/GDlcJz6OLL1kgJ5yVwDD5ARGl76AEuhoWrj+rsw4FlTx7hvil6sCs65
4zpOGbP60YBxykElQk8ZMlvBAL6BasjE2QQMScSinht5EhU7Z6R29q5YAD08CSx/gLtScZsnRa/q
NPgpC7mZiec3RqwnGV8Su1Ytlgsp9PEVd1hlF8LgD6zqo+vnc2j8Aet1lN94gLlSrZHhSO0LOZQH
YFDNln0gyOPC5BNf7Y6ihsnJkF4Ae79V49DKJ45Gqkz+cDqe8ZOnqngfCDwApXLdaNHAvHvBDUM7
oAslKOAlF+kLs3wNr6xf5Mahdm94ux4/TTMeIq2PnfFEd2XKeYAQzOewt57D+9TqfmCb007xj2Mg
nysovlvitXVOX7XGWeBxxlzlWNQgAjWC4VSo9zny5Z3SXH2TVkE3TbrjRxD1jfU6DvJc7o1z6QXv
zI+h3dC7e0ljnwEdeyC+9hmcVJUeeDjzygGyc1089zDIp/tqT0NUnhSv/oCvNmyUXZhBcJzAGt6j
xzX+MEKsrk6f4FpxkGutoUa2MHlkUyC36/DB6WD1gZa/uwo7BQKR3WfdHcHM0Xo+rbO1iA4yfqs5
wrWs4q6EayiHmQ94X6W562DapzpfeUeakSju18191foB6+GM7euYoTmEZP0+XHbfWl2Ew5JS69Bz
vKsi0fpxL8f7QKseGW/DmtKnR1e7lUH1laTVpvfgbQJYidc1cUWaCSh4ua+i0n5Veg9cAVBSXQQb
XNhBKPdEJBVEdQV8eizGYEb/JszXPEOKR3RJeMHwPQNNMXpInkrkqwbOdRmuxq2SZ0mRfGF6rfGk
C6o1rzO7uI7WLytHspoXWx0mqhN1XdTxA97HM4BxD5AZ4+dPn+Y3Jzzh8Z8biaMH7x4ZiRKg6GLC
wCirzDnGpZudyZ8hPYahAT272Km0j+c6cmGGhfFECuNhInf82hEoCWtowW9/XxrmYsYPHT4QiaSl
xX2OhIkPUNAqZjSeJm1Y7A9EF4wfIR6OMH3R0MXu1proT4B7n2uqnTqVpxMc6sGIr+zWgusSEEjV
JiPyOHYXEmESD05dSCSTSHaZtCnsjvuxp+Z4Ns82X3FpeJFgT21X+AlPbZuKkHEH3pRitynx9YvB
90kIAWb0EIyM5XlTnkQKUaIB6zAFmG3yvstCsIiY5pBiiEIpq4gBZx/A+V0oNM3BJLRmN1QOHtQW
J2tjlDdDPNCuZdyBna3FaMwOEDvoPpVTMBac9SgG8eKPMUpCwfl9StdL3PFtgkY7L/e8+q2SnamJ
jcrgizZGmfO0TiJKNiai/ZyPYN2hHRwJjTvyZBJGb8X1mNWNip7A2YO0T85Z6jSsVV6ndqRonXDu
qrW7bVVzvCwEPCKpvEXAeBDkuutHXQaJXHAHm8yu8rLpUzQh0Q4z4lRYiMmJOwXVStRmqSrUO1IQ
XZMcJHvgLm0VonddfQMUmVSLdTsa9A5qb9SNdzd+1IEVtE+po+Gd0iq9uQWUQW8B/Y4Q2A9FfZiY
sjgZn1LwJ4SFZbJBSg7leR5VU3JOoTnY9nkWojLc+dLnw0Z1oZz1fHpENOa4G5T2jNXSqHAEYLGs
LpMH0oEZxFWD0MZLysP8WBYMjNYceTvbN7qO+6Ms6dxx4w6M6O3i2nXcxAPHiXsubRpVHRUT2fa8
unOn51l158hH39HzWqu6SW605nb2uFwvQLLR2qIrV0oypMhKjhJ16VEXK33peaeMaV3ncKZV/igh
2HbA6XVoIlHFXvMwegIPcABqbZsrtzSLEgYrJCWiDcYq+/+5Dqo61xYr9VP1MO5uAXiniGR8pTw3
4E71vLPg4OgcI+vc0wHisLMr74xEgajpdq3FwvsNWwC6XaJOQ1Xtmhn1ZVoyws+MfMXTHLNLmfjK
G3ZBdoW//nz75vdgpp//M7siM01Ayc/eczT+L/lv58yMiBimj7fZZW2lMIHDNPtkMU6zt9ZjdH4p
NIF8nObo+TADARfG2UUkO324Afs/LMj84zDHxBkGYHbeOgwel1L0MYQJ5gTkyeSf+uWP6cPN8uPo
EZdifnOy/CFytJYBoHETcq0++dxY4gbF6UMmyim64JdSb7ktLnclLd+kmSbKXUakUvDhBnaRi3el
7OMNbJjRBG9sKeOSZB04kN8HG2cCbyN0bQGbZjCRIxtEu7nUIwAk0UNAM5vo1hY1aXA5YSAMnejQ
sK5DoipmF5mznQGtiVUn3uVPwIwhoKeqQG4nwkxSzaWgDoflzW7EfGxFWTDcKvF1Lk156RZNocSy
oZTW3pR2U8rCAZpkH7nUIw9dKRFv8r8trkIt4uNywsA/EaLm0hh9rxZvuEWMw3y4SSVyObffTlLZ
XJpDR+uQWEo+3MTIWYo+3sToWorEGGyfL8OV+raIoV3bLaaA6OE6XbbiWOcWz0QhPDEPm6DFpJVa
ERO8aVAsBU3Z/Wj4cPu3259uf7z98fa3GyQzE1nKkwfnEIK1E3qYHWcEmSxDMNEZnH79y+1f/mn6
6+1vN5wNJOtzJgkztb+WTyUX66fQTR9+uc286vB/80q3/lcscH7ybvrlxreaeDd9vP3pZvKX//n3
0/KP/Fvkn85+Wv7Lnyr//vVnxpY8Onb4PHIbyNjpl1ucnfEOUpy8ncEZsDB95HiIkMgF4N/yGSqI
08ebnxkz9Ggn72bnjEtcCjAbx4cM7OTNHKzhFCm/ZCSNpU1hojSjAfT8ZXCcfJ4A+ccQLdL6DbKW
2LvzwOFlAXOxnxEJA0zEpgikmL8c5xQim4+UFxhv8ofT7AhcSPxbdMjGSf5CNNElP1Gcg7cp8Hct
zOz7op+IZr440PJ3rZutd2gnQt6cIsvZujlgcM5P5GYyLuatxFreUxm/I+LJZiGX+jmZgIYmsrM1
zmWV2TQTGRvDRGYOkUz+Ls9/iw5wIuARZ3KzwozROOQGmEguCwztDAmtj5NLM3riu15/uaGbI3KQ
keMoNo+W1y+kGU3COLk4R8vzMr/O4znl6q3z3FAMMwe+IU6OkWPPGdl+uTkzg7UW0uRoBt4J+ZvO
zJQIXeTSFCP55QOJLHrL1TvDXNXHm7Nz8GSNnRzOPkaI+as0OxMhusnZ2foYDX/AEauTY/IczuBS
NLkunHl6IkyOI0NSHnSOg70AwuTMHF1ik+iXG5nZJ8fOL6bZIbuA08cbwQw+2Gj5twjAoswfIOtw
cjAHNqm4jHBGDIA0Id8pabzPX+UeGh7r6GdKYGP+KjsGyMfOstwsfz9/IYKxPn8hJlh2EIrZrJmQ
ZgiQDH/VA8eVmRgmnvDEidt5LnFrkgU/oZs9Itn81TSbxMF26GdDNhkuZIrWJL46Hi0v0OCIP+t5
TTJEE5o5MWDOqvVhNpYg0oQwh8TL9Mebd+yVQyJugQUHLn82zRzyhJPlzEYOY5h+uQWYI0ZjJ8tn
OslkbQXL0gTiwkQM2C+vex+BEtfPGxwrK7jZRTD8UYb2yWdthTCDxRRpssRLiM3aCmyxhvxZth6C
xbR8IZEDtJMNM6H3kEvTHLznuALLcvcx6yva2RlmtC2b4sFldUXLTovJv7Qh8oLw8RZ57BuTwmR5
QwuRcillISNO1vCSAibxV8PsE/FhVuCpG4PNv43MjBrn+LcOU8j6isTzx3g7WYbhE2SFJbYyIsd5
QJwBEzr+brIzBznGyLRHgJR8ZJEl5mjIQJggzN6w+pdPRLAGcyOMNZhVltgmc5G3rRnZ2wyssxRn
60PkXRZ5WlkTeISlOAdnUmTzjpc+a/LQT37Om6hnXop45/x4A8NDyMRsa8zOA68evNIa3ikwQpzy
Km8dbwn8ezcbXjfClFkOdC6rCdggiJjtAOTA12jt8ns/A2sv8fQw3qf88ThH5JV8irM16GMewWDS
jGAT2In5LudLE3ln5tx4YHghNj6vucAhJ+xX0sQUvEOeJrxP4rLbsTW87HU+/9otWxj/Om9gwa0f
SUQxuSnM3hNvVtPH20839u+n2ZFL02y463lL3ZQtuzSIXTrM0fB/7LJXJ1arMWbdupnJWv3G5W9k
CCyTYMvftP6/n0MuX/+M8/oCD8D1X7zPGL7IZfmzFFN9k5eO3JK8u/i+IPF3RAFC/RyWL3y8IfZ/
OvHxsPz84y0vmEsfsPzr440N9VUQuFiTRtTgSr0uP7elBoeiBlO+5ajVwH+G+mnbmuFS/b7NFVL+
V/002frpvNy6+k1oreYFf/10FUhe2sunTZOGN/xn7Qmv6ssjSk2uTSSUWls8lffYNCnV+LCMhjBl
w8hnc6a+E8wytJBNH1qW5vJpaj3gZXj9tGufDr5+WugoRDZXaFlky8ehdSlWyZBp2ohVfU40PlKp
wYUmuRgmJxoXY6nGuWWlWx85295Jtn7fiFJXvo9RlPoJeXanUD6MYmSmVL7Pw7sIkleqtQIrOsAL
3lqDpXn5IU153eQFaP28NfnvWD7cZirP7joceAlcJzqX2/LlVJeHj4tBn+351dXwtMSOE3LQ7GTB
8fKR3IQW7Ewuxs7LAKC08KXsZZS/yld+h4bnAS/m7GOcZnZXT+KI3E0bBh9nXIUqQbBQzhOwsZOh
sLfph0JXgw8y8GAlG9JsAwZ5hfcKQg48MJXFVrhpu80saeaEi1KPm+8KktfiJjxv0geAYXAYrAQl
C7ILkFw6YnadCS6YAww1GjaXBMxfWYkul3mlmgy67qhMjcbEaKgjROiegLbpJu8JyJttJL0Fy97b
Bp707A1Gol0UlecoCfCSs/2+PECbLbkNUE+zT8b6/bkdnF2AsA8lPagirg8CJIL9rQMHrS3kqEsG
HRzwP9u6C+5to0W/p+PURgmE+Z7wA5WITVuaHS3fN3W/2XXYGnSOREpuVfrqG7qUNWFWOHn7qWFF
6h1Xxa+pvlIbm7ovV/C+6j23cE/zyfS32+7nxLhWCBXNj887TTSqup5ByONV3F0LbOJQiXhi7qia
1yp/KhsCDNz0hMhaJDmRUtSAcmcWxJQkIcKlDK8a2jAibsFig+sYEbfgthA7WN8tIC+6DQngFkS4
kAMLY+AW6NhSRy64BWcO2DMRbsGkbU9buAW6zs1f6A234Ns2NmLEsqXE/2m8iPWeEWGqRVzAiLr8
uvUho+89P2N9zEC9bDSXMaQvGR+fPVu0G3LIp0wVOCk2LuRoXpBkiA3miAzhYsbjOy6EC92W9uLC
DR+yFkk+RLzaYHJRSQPURYMk+C4a34B60c2G6QuRSAKgCa9xBU3IjVNYteE29ENVXGMqhHYXPkOM
gEKDyIFSeBA5nFYCRQw7QbSIMdrRMmJENw5HjH1BhoiZ0rEhYl4JNkTMQUE7iRnbkVRifgtGqywW
lfjarh6SDvEWGfpbONNGhzBkS9llOU+H5E+lFOCVDnmlQ17pkFc65JUOeaVDXumQVzqkUAkVQ2dW
RP7pJQtRwde4UBwVz12oEoF2C8ZkYSSs67iHjjqpCPNKnVTORDAOgjNZUHSmSwSQLegSEEyLl8RD
z5SA4DyM5BwqyZEtiwO6hFITRUPcJefQWBPJOTTWhGKrnLKZQR1rQgLpbuQJefFWJU+IGonQyJP2
ViZPSChLkCf2kDyxPWuyoUvMQpe42N5tdIkLreGNM3FesCOVM3GLH9joEueaPkOc8jbayBInqKNG
lkjaopElGFszGlmCguHhfZEEo1LJEnRNyI0zwWXQNboEBTnV6JK8ZifPm0ijTSpdYml2HVNiMRdI
kmT1gho/wgbmyo9AkMRKpUmA6kzu6RLc8CRsvdTfNZ4kdvTJ18WTWHuKJwHmyU7SJCUf04VsyDb3
2zHqWBvZyJBy7DTxXnJ0WSoGA/I0S73hDsnHII+gvVVYEpUMqeH6ZEz0aZc+gWZr2WygE60qEdIc
B32QLO4TonOneJIqukaTfL/SJM7zybpdbnIVHD7AvlXgUoPXx7FRFV1+HDTdMhHqpy7EhNVGVT2f
1GNjXFTJaCi6zjmpD8JlgHzUxpDW2uugfSojnt32hLtpOYKvj6qr0SSfn0cYn8Cqfp8K/tuQtuD/
WiTB/1IkUOGUwUErsX8uZHg79dC/jWYJw5bIPxfmiO0OwY5mhbh7tDtCxj6dBMYjZJAUOgCd/VpG
VHuoPeISiN6h8hErj7FA99Hl7rqG+DuzQ/yd2SD+XJCsM6E7Z2EqyCyPZJg95M9lG8jfmUPIn4tp
iW9vAuNCPkjQnX9wsCDstof8ubgCzwXy58Id5M+FG8h/LZKQv3i1ocGikoYZlwZtAGbR+IZGi242
4FqIRKLcTXgNEW9CrtC50IaE2YXmGiYv9LueYTA7zF+MlAL5i9G0UgVtzAlCoQ3PjntoQ7nRFG3I
CzpjnR5b5mOdSh1Jss657tyDmJ8d9dLmsqRpUo/z7xaK7tiDWYLYMB2ce0A3du5h+dbKTb0i/a9I
/yvS/4r0vyL9r0j/K9L/m0T6sUf6bQMvJeAvsG6J+4tAc6AMYNcA7QpAk4gAz7g/CWwz4/7kBa5f
IXkiUep4dzsA/0mcTsjgP1lRwMinDJFvHACZwgG4tPyrwv+8GnfIvwtHByWcb6UNQ5bx887yLtHA
+wr/O4GltxecPB5R4X8Hgiqo8nUCPCbgLab9WTkAFAB7Q/N5Z6yllQNgV2fPAeRofW8mpA71R9fB
/SgOfzTUH8VIauA/n8he4H8UuHuD/60YQg3+t2IINfjfyvMWlQOwYjCFmNfz+melAqzLmHhjAVYg
vREA1i4FFftfgfUYeHmlDvGHZQg1sD8Pcwn288LZ4fycUG+dchnvBxLQegP8wcni1IB5CcQ38B+s
PLEgKADoyjMcIwsqE5Dm2JD8RgREWdz4gHUkLTO70QHha6QB6BQNYKPnTZQ9zcoEPAXX96dwfVlr
g/br4QRvImvj8eMMNZVJCOTwKO3MeWi/5qPjBNpIB8litrXrzcJ74gunsH0pvgbvl9vEPV9DcQoe
VeH9C7H3YQphnBB4Bti75uA6GaGP5UM+ANld5qHHT2BI1TdGQJWASseo5yOGj1qooLQaka42Sj0Y
oqlFVeRTYWwHOxh7LZIwNhcdoJ0Z/qIkoWwuZKjM91C2swushhLK5kLnbZ+ahgtXrK5Dce0eyuay
HZTt7BGU7SyWvDUCbbYbKNvZHZRNHJPs2amoUDZx6LKEsrlgB2UTW5ng+zB6cmGHZHPZBskmxiWi
2+by4eJd8DoXMhhsJZJNLq0oaYdkczEGpoYFks2FrFsndUsubZHstUgi2eLVhneKShoqKhokEVTR
+Ia2im42XFaIREK4TXgN7W1Crqjwqowtki0U18Bmod4FkhZDoCDZYqDUJD52g2SLISdgcnuIZIuR
3NB3e4Bki9nRAfptJgnwv805QRO0+dlRCm0uS/ohHREVn4KzXWI82uNR3DqkMTg7f8sF/xq4/gpn
v8LZr3D2K5z9Cme/wtm/XThbxPg2VFtGVgtUm0IPZ5MTEep5U2n5RhqcbVoNGedb8eKMZEtQuCHZ
ToRSZ4+jVdOQbFfj11FgoBnCxiW6u6HXSCJCPUcc1+41HBvtUdYfFJlyGphtZUB6BWZtnJd9hpEW
CWC3VksA27rFhq3YtZW5gmqnrAi6J+B5DB1snZO2NLw6j/MGVOctqiHUEBY82fD8Wirr0/vwxK3Y
ZcOsGVit+GsDrXk+t19X1FqMkYxdw5qHp8LWbJHW9xpuzWOtwqwNuO7iqBtyzXE6rTjP3fZnahBt
+2TDryVC20DsZWQ2DJuDc0qnY5iCAIEbmh02YHYQFTZEO3RwthdfYrroEMxeEiE1FHvV6ZrPp4LY
XtQnMGzfxajzepLphW0se19cEewNcr1J9PNVBq7HU4i1s9mayv5bRazLJQDPEru+TUR0jNTJdlaM
G2vGoei8vACjQMZbwFrN8dNungoOkmj/ei1cmK1HF45uytvl+Hmn1aFWXi7yCMRm60D0OppTCLcU
XkO4f1ibYy3wnDgRY2wKeO+RT9CLDOWXZRzRodTh+F79UxoAOhwRPB4kr8K19bI955EQxEB7dw7L
lkpuWPbluW0GIOtxqWmjRW/U8PgaRuS/gBw4Q7pvofLPkGvpqcwAUdwyA2uRZAa4aI8eZ99+TeJf
mAEuPGAGiFIJuG3MABeuSWoa0M3RrfsYd/JmRwxw2ZrSXuDsHFSbgfAOkeewmUChi3HnQu5JzdpP
HnOPoREDPu6IAR83xAAX7IgBHzMWDT1B4WMGrbGjBrjQIxjZNx8zEF6uBChi4GLC4Lp8QFzIWLKX
3ICPh9wAF++4AS7caZcLN9zAWiS5AfFqA49FJQ1mFg2SkLRofIOvRTcb0C1EIkFxIb0GoAs5V6R9
1ciWHRDaawC+0PEC84txUFP8t9FS2AExolZSYRl3PTuwDtENOSBGcyM02qgXxEebIR1HUieToFPa
rBPES5uhHUnTZrMgdNq8F9TPdsnoM/xzhJDLqXB2Gf7tYIZ//hSRfWUGXpmBV2bglRl4ZQZemYFX
ZuA3ywzI9OSNGRCAvWQGRE4ZSRCYhRlwoaMEnMj4sVACIoF55gVQJHFp+Df6LsId+ysBUER+Z15A
gvSZF7AiV0rD9bN4scY4N0LACt6hEQJWtLURApDmngtYQ5pdjmWmjg1g06CCz40OWCZGuTmgkgLg
5K8rKwBYrgEAK9DjRgtAH8beQeuCHpDQuqAJjEC+vZmSRP+rnJNE+VFA67WixhTInCeNKFj5gSCR
e9MD640dCIfkQOg4AS9CrEPsgPVGCay6XNLSQIPXqSMDJNzeKAGJtsceZW+UgCxtxICE2hsx0JUK
gkCU+qm/BcD3tMCGDtjQAAX+38D+v3W4H+EU3E/ez6ZP6P8JtP8ZE/rjNs/OMdAl2t9YgDWm3OZF
Ht3BzaQ7HkBNJKNm3P/Ekwsz32iR9nqD7wXBI56iCIRgK0OAZtWms4hsCd4HEIdD3VWsVKtiJUtw
jo6MtydSzj9D5nGdGFEllRS4/yzkKxRW0f4H8uaoxM3wMYDx8w/DHNB1o0hP5VKmJvc0iUs67l03
MKKwz5HNZpyeUZmQy86SjGfLvzAVltqqxlnkJfN//evHtliWbGDsdUHKDsJil1AumC1fgswH21yy
lBOGs+dp2WcJc3QhEEOPXMgACwOrYQ4MfDGGag0DGJbY/jMQHKf64EJrPfH77O1DRm/ZKQDOD87v
W+t9yHirNfyiZ9PQgMGUM6Jbk2tgyyr47IYvhXy1a0aYuX2IcS1OGQj13BPLkAB4C5Nf/o8vjg3o
QlwaARMx+lS/uLzKuIBbrn0Vtbg5xeT5nm3RIjeHgGitl213M0UKzAt1/WSzP1qG/4RM3GwZdXZe
Ss/NQNYyiNsJ2s2GTHBZ0lUpuKovSvUtv5g+3LqnMXfdTd13IgvApb7OyBLIEfqieRBYAozoiY4A
7+RoQtdpdpAi+RwRLwQEgV/Mv22i5IyMlPHTJnWOaaJVW1U9ELjZDNoLDUKYli/nYdA0zuXLqAhe
vruOIPJdLetgQy/bI4dlbbkcwqKXcrhXiYh5UUXXTaEsZVymgJhuRSPdxCy6i0Wz/3b7STWItkc5
j69/Z4d2uaPF11vgkVaDiBwYNLtVmd1j9GB2dL+bLa+ZYbedHLzh1gfogeHB7XrGJiCZg3Ob+0+t
67WbETDg3lyxjCSlzmB+qzR3jWdg9M94OFFu1zYRd8La+y9ovVM7UZJEJoapyG63TsbVwXizS8w4
ICcsX/LJnem1WoPaO/XBZpM6GMZ+Y9cfD2NrOJlAjgxo47hu5InzZabWzuJKwZxCYiJsby04Z8ka
2O/YkaJ1+4CdMEdiLP/ALdrWXp0cSjYmOoi12r6xaijMkRd2G7fjj9cgE5I4ZlxdL0fkgjSsxjuo
vlFOWCNaXt634yNk5gHjwUHqbQfXY8i8FoEnOSGjIt2aCtUkx3erf45Wjev8gTo01T6gqKLzCNZZ
cb/eA0P0nVK52kF1UI/rQx27T1QUhd1OtlRuglIHM7aHdQDtTkUf9LwEx8XMdQh9fC90HvAgOcC2
VV3l4Sg1QcJISd7m6JQ6uhnFyNzhgDNHviKPK+mrlJhRCOSkay8HDxtRteq3ylDQFVvzKABnHwZl
THfdkDL0cec57t/Qa9faK5fdyDDsXeGem2lSWBeOBXW8dduHACx2rv5d29HB1tV/+prZKezcsjW+
Oqn75HWrU7sNdbvEa63SV3I55dCcGV/qNqJJV9Wgamy87AaqmkCahaCKpJsn5/ZiTYi6arWdVe+g
qii156rYNenWTCXbyp/fhCZlM+5XtFMmdLd9a6u/vmaoo0FdTE6Z0N2OKI0jo80DuYupIulM6CCp
E21PkhPEyvX/QhNaNSoe2MXUnVKVrqpzVbXqqi8XkxB2Lm/eDsjQrh/f/Ok//vzXb7/95vsPf/+v
P398/5f//vv0Dz/9+z9O3303sVe77Sbgm2VWszvMzLDzFE5oTG5K7gjk3on5nSLmBwzgU0a2urOr
ZpKsfD3LsmgM7G4QO4ZBAqeIuW+jSY+rs4Y0IX4KSQ8CSae4QdI58mKHpHNcrzW5sMGAORaUf9kh
6Rx8Bxz6I6FFPsW7Q9I5LPkASScm7yH/tiHpfO2S8yZ1SDqlQySdo6Bdgg5I57KUYsygqzcbOL0+
Faht+YpAd0V9EgiubZOQce2FhJdFjyUUXaUjQesqR4lvC5FLLLyqR6LmVZHLLzaYOoUDTJ3CAabO
OT/3mDp5loD1HabOV1ftMHWO0zrA1MkfYOqcTnSLqZM/wNT5Oqwdps6HK5b/6zF1LheYen1XYuqt
Fomp1/Z0A9QfYOqil93A93tMvYqum0zhEFOvGummaBCYetbspzD17WHTu36Rt/0VRHxwhNweUDnA
UjXgV0eEVVQb1jp2UHG56mSL/GpQsfqCCoSrXxonBjQ0WuMeVvedw4Y5Tna3y+zbpArwDmp/Z5Pf
VAT4/Y91j08zRGe6U72qtjSR3QfR0ykQHfi+BxsziF4Hro7ZFrPLk7NeBvGUc77IRxr8QSDEQ0BL
7+JouLBehzQU8Cgf6M4BuBAEHYYZHkAT1FZp+rjnOg/I6hVDP0/zqLjwOGJxJbj+TunHA9CSJt3u
U04Qsqpv0c1z6VvoQgTtDc28152O+xo87XSoTrjqo0qPR7opuoMs5zmbPIfNddoCIIorcW74svtT
K/iVQL0mXX1Qj08DzZPWpauiDKdGuzpxuk+pQ/SdMkR1/qdTSLCjkMzBUj3CB4TUn84fQC91sf0g
Gt6tNypJrA5kdcv4hK/vjPD1U9j4+olzp1Dn6aeQXcnON0khe529n5/ykb/ezeczVNb3Xn6K+Y+N
k59iDjnrfPx81MpD5+KnmNux8fBT3Hv4XJavgOZ/p42DXx4KD7J8Q3iarTLpk5ZmSee1NF/6ua2j
0iUuIpG+cxGd9LIXGePGsS/akJ77qrTl8carT37OdXTf8NmF7GvjQ8jObXz6RDnYq3PpE82Bz+51
PaXs624c+sTpuvhmPCk7yv5zJ2TidvTefKLc3s6ZT7SokjbOPJcLZ768Kn35WoV05UtTulG4Nrkb
r7Vz3chexSAnwCqtbqZUuXZzatVAN/VWTcWixk+48G57gOTeUhZMoTaxIOzJYgKJjFYuxDkfJVer
e5SqE19dTeciJ0XeLMIHbuHnd/v1uC4VpNCcdc27V3uhNlYViNoo1e9P6wvIZ5r3dt5A2J8acqjV
jbHs08YDOkHpqmF5w6GCw+CMDaVRNhLEvcV40HN1DtA9dMLZcyF+PpVLDNqcfMAnHPbRf/MxAuM+
ugoQjAM2Ohc37HFj0Tmk5OTpsRfFAaBGYkVEs0/DdoYhFB88YAilu6XHRarDW5PBeFCAXYTDx+UD
+DNBGjrGFrRhMR6LoY2w8dmoOcway6o6v3rVqhOvVD3YIp0pvtJhlLNHniF9gCoeX0rvhGcMuLEB
YnFj1XVNHXXqCjIO+apLpDp71BAndVr91veycbzhK9tOPoVcYEMuOLlZh1wEpC1ywUVb5ILLdshF
4KxAG+SCy7bIBZftkQsu3SIXXLZFLrhsj1xw6Ra5yGUrchGWm3aaG1wfNm+5fqM51aIy4X3XZgkv
vTZf+POio8LzryIRCEEVncASVhlvkIuqDYFOFKUtj3vkInCukw1ywWUuJOprcwfRCAGRu+2mrv2c
GI6zYMmeYv6jRy64dItccNkGueCiLXLBZVvkgnHv5as9cpHLG3JRXxXIRatCIBe1Kd0oxB1yITrX
jexVDHICrNLqZkqVazenVg10U89V5GJR46eQCzeKXGDqL0mMM9uKAGL3KstPSpyNaWc/DDj2ahyD
fgpv+KDa8NHAFw2iePzQm6NzfL2zc7QRemXr1nnBXixFi1pk3ykGI2AxFpFzIEY6sT3h6IM1mQoA
TzoCPENDPQPb/KLWmN5znepQTdfnOJmlUjMaPvMclh0EZcilpI3rcw6bjK54AGgajttXw5KvjOJV
+6Ex7c8Swj0egzNO+Z4K9D8XvD7MHj8w164bV/qAU2HV4TVjfNc5dQy6C7vQoQttXKmqlWjYuYB5
LOsrATrOsnkoq4PIh4NTBuMnJzWcp5vnUSpKLqMuKROH81VvZDUCqFDoc0ww95sQzvjW14XQjR8Z
022qQh2lGMPBXckDB8AeOBk2fmRftRKu3PP1WKAvM7vC8Ar1AP1xITitYUkvmytBXZvVVqkTevg4
4Dj+/kAHh5urH6gvJiM4B/7M+cHr7D9dIuNpDK7DknVbYDgqVa9DOeyuSuqdpj7VqNDOAupG93XJ
CoaJo2FzeDiMVIvdPUf5qlGyw7xRr4szYcBXri7joa1dPpIzkZ/9uFUTR6gikWu3PFyp9kPuQRhO
rXmn7CFPB6kQd9NMGsNGswk6p1cNy65I3GkLNriShVSz13QjQDWMXvTwv7piiluvHF+fM9t8wZWx
SDl1867w159VRNNvwGu+jGHhK6ScDZ9BKgLGpYt8Pwslh2mHxfItNxQi7J0xzh4fQ7Q7sYQ5eQvO
7rbvg2+5ij/a5D2TP3drWVMJg58puCQ3S70zJdgK52gpST9RrUZ/pQwxmjGGLkBrnYDcG0wBaLeu
R76Iw3bJSFPV/+nU3XvuUZyQjs703GPkzPo998hFW+6Ry3bcY3SQT/VK7pHLLD8VXA6X8Unhnnvk
0i33yGVb7pHLogvUc49cuuUec9nKPUZne+6xPmx8V/1Go8VEZYI/q80SPFttvmDkREcFd1dFIji+
KjrBBgoZC96wakPwi0Vpy+Oee4yYdtwjl22jprlsHzUdMe6iprlsGzXNZfuoaS7dco9ctuEeuWh3
CJoLt+RjxHzEPeaDxFLRGCX5WF8V5KOoQ7CPtTFyHJZGyxHbuifHdhGEmAJFXnKuNMnKWVV0ICdf
0VUsivwU+zh69Dm6so7bVJdeoLBHnA6CSdUHKp+nRii/bGz2cKbM+9zgybO8QLOFGDpN3KcGXfAW
4ElBscPZlcbzfNnlU0taCAlbvCQDh+XSaOMTWGl6DFNd5yiXDkbS+vF1yXA1bPaZhx+wqceH1XNk
PvtEe8cPxJ062H2CJhknoU5ivCrT1YEgWn7Jcff6TgafgfOTWAY1+RisvE9gGFIcJ2/OHTx2Gnx/
Lp9pRwW4U4eYH2APhnm2U/ztE8kxPb57/FPDi58K1Ok9V1O2qhCJymL+sD6A4MgbhR3RsJOeFhzG
TqKvWULPHRfvdjh1+xlO0/GieUj0MzXXnZF42WwcT9wzPldA9TiTsCjk8HzOT/V8zlZfgG/WifGH
t+zBoA9wyvh4YEpclzn3WUb+8ER9ILWC6mSUfqDnO3dEwKIeNk/iwH8Mm2tyYkg76CqkPXSVL4rd
QlfR7KGraPbQVTRH0FU0e+gqmj10Fc0RdBXNHrrisgJdxc0FOfWhQEvKNwSq0iqT8EtploRpSvMl
oNM6KqGfIhIJERXRSTCpyVjCTkUbEp5albY83kBXIe6hqxD30FVYrmzZQFch7KGrEPbQVQhH0FXg
u2VC6qCrEHbQVTi4E4cLd9BVyFfixLC5EieXC+iqvCqhq3B0I05tjByHpdFyxLbuybFdBCGmQJFX
N1eqZLtZFffQVdFVLIr8BHRFo0f+Y8THA+e1U9vPcJmKjmipeJoW1K6G4Gvd0/P5Be0NNRWAltDv
LjZG506Sc9w8h52FTtf3Yrz4dj0yTkuf/7Q4svGoJd0CUrfZC0++q8a41qoHDuqrDpTqcg3H3IFZ
h5oLYDCesC/HI7wujCIbjx0cF+KlBqo64vTTCvoT1Tcft+xPBaudgiteNCbtFIarxtl34RkXnkT5
IjHDB5L8aXWrn1IPWHW5+Z3Y6iTK6BOJoAAtueoaVL4wNVZMD1uHro3R+qckdsR2z28ydJCl50BR
Re6nY3IulPu5E2QuyeM8wwn1znEyBxkcBwCyZMqNuc+yV19HyH1lR+WfgwEa5/D0T5Wp7QyB92KP
kbOuQ23UDW44s++FA27cdvpCrcbxxDglBAJ4dUytVWtaeL4fHSCJVXuNF0szoYtGyMrW5gISJBF7
pu0lD5wZ1WXy49regNhF0Q1TcleeUHwWG+W6s3IPNOvc6d6nUL36qYvhm2Ie3ioHRIVeeUM3qaSB
REGYVEVPLkD0WuXnuNNzE4cEjfa0maMfMpWh1OMm1SPs8HV3WekdGeYcE5QThw+k8dPXx2Gz5oGT
YY/Ga4/sS19k3NdzpHg76eN0tWvW1gMZ8lWw6MIz3OpSNA79vOh22dVO6cwGJOM7Th1o0S8g0NPi
aSE3X+YNtBemitBlcuaM3Tkz/guOIjukikWGtbTNsJb2GdbSQYa1dJRhLS1pwjqqOC3pxDqqOC2J
xzZUcTrIsJYOMqylJenZhipOBxnWksiwlrYZ1tI+w1raZ1gTlQm6Mx1kWEsHGdZERwXVWkUiKNkq
OkHeChkLmjcdZFhLLcNa2mZYSwcZ1tJBhrV0mGEtLTnDaOran1OL2b6nRxnW0kGGtbTPsJaW9Gc9
VZwOUqylJcVa2qZYS32KtfXVKKnitY5NjrW1MWHqxuE+x1o6zLFWBSGnwCqvbq4c5VhLBznWksix
lu7lWKPRHGuppt3CaiwiGrBiBRpnX9U37jOg5zKHeZjJ+Xw6IN1PHDacq2OcPRtH/VQ7QnUAobqM
GzjQ/rj2Dyz7vmcMu3HGazyNxnUew5UG6nieh/Egrmc4/vAc0h2PndPdx1Ni76670gylB2LhS+WW
eIl/SuW6yT6cZPo+XP701GDnzqCP+4JqKiot3ckDUbwqQnrqeMADKbxVf3M4CdcD7Jz0+ORtabqX
9li+jDtHL86tutpqpfpo5y6QP5fB5/NkVOmc0OdIpaHXMZz57GmJes7lc6FiuJ0GLskX4PJOANHB
fZHXJVq/MP/+laFs40v8OMX4HEjno9zjIQbhBQYRcINBBNxhEAH3GETAAwwiuD0GEdwegwjuCIMI
bo9BBLfHIII7wiCC22MQXFYwiPyC9GfLQ+H2lm8I97hVJv3o0izpb5fmS8+8dVT68EUk0tcvopOo
QJOxxA+KNiTOsCptebzBIILdYxDB7jGIYI8wiAB7DCLAHoMIcIRBBNhjEAF2GESAAwwiwB6DCLDo
EjYYBJcLDGJ5tccgljq2GERpTDcOYY9BtO51Yxt2GESRVzdX7BEGUXTQTT7bMIisyE9hEGEUgwiF
4lrjzNJsEmtKkKJYHkSwVuwU+vVjWgS4fj+7miBdiwBXq9ACwPW61ZQNanS92lotycNq8vt9mNFd
UCaeC0tHn69f73X6isqcR2WGc8c+cEJYvcds+HzqAwmQL0xQME40qqbVuC88nmNi+Ja4C1NKXnnv
9Hjw36k42afhanoEZeng7tIGLYO+fqJC+ttWnnZQwZfx0wMP+OJ3Jvrd0789DLI//eujVfyWU5m/
n+iedHDLD+sbZPii0xMYyThU2MWty3jGB0KQFBxGTQV6HVZ3Lnz2RApUHUUbJp/V7J3j+T7vxbiP
oBSJCkpxisp/7hDwZznXrjb3whDwYYPrXB6VU4cTH8gacd2mNc7HjIeAX3jXxgP5S4azgV8XHtel
gwmfx4Z4yRiflz19dAahPpcnfJwQ0QPExuPARjfi8VxUF15KNLzAPM9pt/G0++M+q2Zhn4sEPcea
aW88MBCvO2tr3pQ30BknFHVSt12I+dd2kvEZVoDPdalf35G3ihLXxe+8VWoN2HKOcvwc//htMOPW
w4VZ3YftjQeshOFzBfX0WiAbDm7R/Kx5xp7DBLswrcIX6Td9ofPmJdPXPQ8cdWH84Dg4qWbYVLEH
FWu6c+PGwBkIqAjd8YXnI2+8UR48gAk/7YzjKdPpnK917uCLmhFkOHPrhSagarF+tjMpMoGpXok6
3FUr/kkRRF0g1IWWN2qDYfic6DMcrjkVidjdNaSvMcP+9frGiIlp071UHTq1cF1c8HjuC33VjMob
D1yK/ByI4QOnXbWkOr+RGwgeuAP8ytpf1DhTDfKnJXJ74sYnTTCvVX4CcDrHI40fShil1ToQbPwa
NtW+VKEgrVWX3kp7alfv1HHKmjoXZ3/Gxuutwu+VYTh+YeU4/vfA+Y1xHHPYqNB7/qRzQQ+gZqMz
LSpTVk+HcSrN/wNZd7rpAfs8rXfifryS6/PkKY0zAev9RZMyYD34XYD0QLoarFdEpZA4w94TBL+O
3RFD0pVIvwfsxeuuzX5RGOrCy8cvJIZOEXsnAxDHae/xa7OfQYh6LOO46fnAZdDX4em6YS9TdZJA
rrssUUmsXeq9X58LVCINFZA+/iML/Sk+Xl1mTvHuWAK1nQfvk3LB12chmS+k6Z4lRd2ZWN/eQtHw
nlFmXz0aec5COTV0HjDg1cOR47NGjSb+TF7vdWdxewRMhiMG6TedgcbU8ML+wal8b9L80wMS75jQ
h7G2/15jbbeCAXyztI1jbcMcDZ/VUfaqc8bbcHTuA2jmqavdDq6G//H97Y+3P+a+/n8Y+gxbCmVu
ZHN0cmVhbQplbmRvYmoKMTQgMCBvYmoKPDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UK
L1dpZHRoIDY0MAovSGVpZ2h0IDM2MAovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0
c1BlckNvbXBvbmVudCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVu
Z3RoIDQxOTE4Pj4gc3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMFBAQEBQUF
BgcMCAcHBwcPCwsJDBEPEhIRDxERExYcFxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e/9sAQwEF
BQUHBgcOCAgOHhQRFB4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4e/8AAEQgBaAKAAwEiAAIRAQMRAf/EAB8AAAEFAQEBAQEBAAAAAAAAAAABAgMEBQYHCAkK
C//EALUQAAIBAwMCBAMFBQQEAAABfQECAwAEEQUSITFBBhNRYQcicRQygZGhCCNCscEVUtHwJDNi
coIJChYXGBkaJSYnKCkqNDU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6g4SF
hoeIiYqSk5SVlpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2drh4uPk5ebn
6Onq8fLz9PX29/j5+v/EAB8BAAMBAQEBAQEBAQEAAAAAAAABAgMEBQYHCAkKC//EALURAAIBAgQE
AwQHBQQEAAECdwABAgMRBAUhMQYSQVEHYXETIjKBCBRCkaGxwQkjM1LwFWJy0QoWJDThJfEXGBka
JicoKSo1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoKDhIWGh4iJipKTlJWW
l5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uLj5OXm5+jp6vLz9PX29/j5
+v/aAAwDAQACEQMRAD8A+PKMUUCqEGKUCnYp8UE0ozFBLIPVIyf5UwIqKtf2fqHX+z7z/vw3+FPX
S9TYZXTL5h6iBv8ACkFinSVeOk6qoGdKvhnpm3bn9KcNG1jOP7Jv8+n2dqAM+l/CtWLw9r8hxHoW
pMf+vdqmPhPxOASfD+o4/wCuNAGIOtLWyvhXxMylhoGo4H/TE0R+FvEkkjxpod+XQAsPL5ANAGMa
K3z4M8Vhdx8O34GM/cHT86fD4H8XTDMfh69I9wo/maAsc7QK6VvAXjIDJ8PXYH1X/Gnr8PvGbRCQ
aBcFTyPnX/GgLHL0YrU1PQNb0xtt/pN5B7mPcPzFUBBOTxbzn/tk3+FMCLFFS+TN/wA8Jv8Av23+
FKLacjP2e4/79N/hQBDRU32W5zgWtyT/ANcW/wAKebG9wD9gvP8Avw3+FAWK4GaSrkWn6hnP9nXu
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
SGVpZ2h0IDM2MAovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVu
dCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDQzMTY1Pj4g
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
AD8A+PKKKMVZIUAU7FKqlm2qrMfRQT/KkMbiipvs9wRkW05/7ZN/hSpZ3b/cs7lvpCx/pQBBRVv+
z9QAz/Z95j18hv8AClXTdRIB/s6856HyG5/SgCpSVoJpGrPjZpV+30t2/wAKmHh3xARkaDqeP+vZ
v8KAsZVLWovh7X2OF0LUyf8Ar2akHh/XTIsf9i6hvfO1TAQTigLGZRWyvhXxKy7l8P6kR/1wNOi8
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
h/jb86BPIP42/OiikAvnyf8APRsfWg3Ev/PRqKKAAXMo/wCWjUG4l/vk0UUBYQXEvHzmg3EnXe35
0UUwD7RJ18xvzo+0SnnefzoooABcy5Pzmj7RKerGiikAefJn75pPPlz980UUAKJ5P77fnQJ5P77f
nRRQAefJ/fb86PtEn98/nRRTAX7TN/z0P50ouZgOJG/OiikAfbJwMeY350fa58f6xvzoopgKLuf/
AJ6NR9sn/wCejUUUgEF3P3kb86Ptc4/5at+dFFACC7nz/rG/Onfa5/8Anq350UUAIbqfn94x/Gk+
1TH/AJaN+dFFO4B9rn/56n86Q3c/TzGoooAPtk//AD0b86X7ZP18xvzoooAPts+f9a350pvJxg+a
aKKAAX1x/wA9W/Ol+3XH/PVvzoooAPt9x/z1b86Pt9x/z2aiimADULkf8tmpRf3P/PZvzoopMBDf
3PTzmpPt91/z2aiimgEF9c5/1ppTe3OP9a1FFJjSGm8uM/61vzpGvJ/+erfnRRQAhvJz1kJqF5GY
8sTRRQIaabRRUsCtJ99vrTaKKko//9kKZW5kc3RyZWFtCmVuZG9iagoxNiAwIG9iago8PC9UeXBl
IC9YT2JqZWN0Ci9TdWJ0eXBlIC9JbWFnZQovV2lkdGggNjQwCi9IZWlnaHQgMzYwCi9Db2xvclNw
YWNlIFsvSUNDQmFzZWQgNyAwIFJdCi9CaXRzUGVyQ29tcG9uZW50IDgKL0ZpbHRlciAvRENURGVj
b2RlCi9Db2xvclRyYW5zZm9ybSAwCi9MZW5ndGggNDE4NDk+PiBzdHJlYW0K/9j/4AAQSkZJRgAB
AQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRER
GCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAFoAoADASIAAhEBAxEB/8QAHwAA
AQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIh
MUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpT
VFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5
usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAA
AAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEI
FEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVm
Z2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK
0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwD48oooqiQoxS9aUYFMBKKX
I9RSfL/eH50rjCijK/3h+dKCn94fnTASilLIP4h+dJuT+8v50gsKKWm7kH8Q/OnblPcUWCwlFLkf
3hSjnpk/QE0WASk79Kdtb+63/fJpwjkxnypSPXYcfyp2AZQaXIzgnB9DxR+VFgEpAKfQBnuKLANx
3op3HqKTj1H50AJRToyu7aSv50hK/wB5fzoCwlFGV/vD86Nyf3h+dABRRuQfxL+dG6P+8v50BYKK
Ayf31/Ojcn99fzoCwUUoZWOFO4nsOTWjDoWuTxCWHRdRkj7MtsxB/SgLGbRWnZ6Brl5v+y6NfzeW
dr7IT8p9DU6eFvEzsVXw9qe4df3BpBYxaK2T4V8TA4Ph3VM/9e5qI+HteSZYX0PUhIwJVfs7ZIFM
ZmUhrV/4R3xBux/YWpknsLZqX/hHPEIDE6BqgC9c2zcUCsZNFaw8N+I9u4aBqZU/9O7U5fDPiRzt
Hh7VCf8Ar3agDHpQM1sSeFvEiHDeH9TB/wCvc00eG/ERO1NA1Mn/AK92oAySKStr/hFfE+Mnw9qf
/gOaSPwn4okOE8PamT/1wIoAxiKK15/DPiODAm0DU0/7d2NSJ4S8UvF5ieHdSKnofJNAGJRW0vhT
xQwJHh3U+OuYDVWXRdahlEUujagjnopt2yf0oCxn0VdbS9TjYrJpd8rDqDbtx+lMFhfE8WF2c9MQ
N/hRYdiqelJzirFxa3NuMz2txCPV4mX+YqAkY5OPqDQKwdqTmgMpOFOT6AGnYbGdj47/ACmgBKTF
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
7LkdnyUTXbZKI+imnLT+eJH1xOcf0sTuU9oaI4eL4GbXmC7SUmOX+9aYGV24rDHx7Dp3XkvC2dHW
A1g1EoONoc1qH53C8fEi+xWFk5GvfVPkgck5DfgK6WQP9wDNCJmDvHHayTzJPu5T0W5h0KBAHXXT
4u4h9QnglCAI5UGYu1R0rA+VQGkHnT3eAF/VJxcGPrWDEY+gxsUOgthrvwGDqXnSnfVwzFhxwhK5
lkSxSyxXBgxOCaGlz38DzqOBMDyBnKRacOFtsZGXdKBXvQaoCrTbGexQse6B+kZSHnxT37mmj8WY
gksjYZEKd6iOlOZa6qMqqXkS+XRy/+KkDx1Smffv5rcWpJmSLq/q3+mkayKkonEOvQWZMrgoFmBy
I0r9wD1q3XP3Cqu69ceJZaZzvfIJmFPzNbbpp4KX8/vHGkvGlMTy4Xj7+49Pv3r61Ypt/A9q7LGK
CmVuZHN0cmVhbQplbmRvYmoKMiAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJv
Y1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9H
MyAzIDAgUj4+Ci9YT2JqZWN0IDw8L1g2IDYgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUg
MCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgOCAw
IFIKL1N0cnVjdFBhcmVudHMgMAovVGFicyAvUwovUGFyZW50IDE4IDAgUj4+CmVuZG9iago5IDAg
b2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9JbWFn
ZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSCi9HMTAgMTAgMCBSCi9H
MTEgMTEgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAg
MCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTIgMCBSCi9TdHJ1Y3RQYXJlbnRzIDEK
L1RhYnMgL1MKL1BhcmVudCAxOCAwIFI+PgplbmRvYmoKMTMgMCBvYmoKPDwvVHlwZSAvUGFnZQov
UmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUld
Ci9FeHRHU3RhdGUgPDwvRzMgMyAwIFIKL0cxMCAxMCAwIFI+PgovWE9iamVjdCA8PC9YMTQgMTQg
MCBSCi9YMTUgMTUgMCBSCi9YMTYgMTYgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBS
Pj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTcgMCBS
Ci9TdHJ1Y3RQYXJlbnRzIDIKL1RhYnMgL1MKL1BhcmVudCAxOCAwIFI+PgplbmRvYmoKMTggMCBv
YmoKPDwvVHlwZSAvUGFnZXMKL0NvdW50IDMKL0tpZHMgWzIgMCBSIDkgMCBSIDEzIDAgUl0+Pgpl
bmRvYmoKMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxIDAg
UgovUGcgMiAwIFIKL0sgOD4+CmVuZG9iagoyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9IMQovUCAyMCAwIFIKL0sgMjIgMCBSPj4KZW5kb2JqCjI0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMyAwIFIKL1BnIDIgMCBSCi9LIDk+PgplbmRvYmoKMjMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAyNCAw
IFI+PgplbmRvYmoKMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI1IDAgUgovUGcgMiAwIFIKL0sgMTA+PgplbmRvYmoKMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMjYgMCBSPj4KZW5kb2JqCjI5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0xibAovUCAyOCAwIFIKL1BnIDIgMCBSCi9LIDExPj4KZW5kb2JqCjMw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOCAwIFIKL1BnIDIg
MCBSCi9LIDEyPj4KZW5kb2JqCjMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyOCAwIFIKL1BnIDIgMCBSCi9LIDEzPj4KZW5kb2JqCjI4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0xJCi9QIDI3IDAgUgovSyBbMjkgMCBSIDMwIDAgUiAzMSAwIFJdPj4K
ZW5kb2JqCjMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzMiAwIFIKL1Bn
IDIgMCBSCi9LIDE0Pj4KZW5kb2JqCjM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE1Pj4KZW5kb2JqCjM1IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE2Pj4K
ZW5kb2JqCjM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAw
IFIKL1BnIDIgMCBSCi9LIDE3Pj4KZW5kb2JqCjM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDE4Pj4KZW5kb2JqCjM4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9L
IDE5Pj4KZW5kb2JqCjM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMiAwIFIKL1BnIDIgMCBSCi9LIDIwPj4KZW5kb2JqCjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0xJCi9QIDI3IDAgUgovSyBbMzMgMCBSIDM0IDAgUiAzNSAwIFIgMzYgMCBSIDM3
IDAgUiAzOCAwIFIgMzkgMCBSXT4+CmVuZG9iagoyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9MCi9QIDIwIDAgUgovSyBbMjggMCBSIDMyIDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3RO
dW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRvYmoKNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDQwIDAgUgovUGcgMiAwIFIKL0sgMjE+PgplbmRvYmoKNDAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgNDEgMCBSPj4KZW5kb2JqCjQy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovQWx0IChSaWNvY2hlVDNLIHBl
ZGFsKQovUCAyMCAwIFIKL1BnIDIgMCBSCi9LIDIyPj4KZW5kb2JqCjQ0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MyAwIFIKL1BnIDIgMCBSCi9LIDIzPj4KZW5k
b2JqCjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgMiAw
IFIKL0sgWzAgNDQgMCBSXT4+CmVuZG9iago0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNDcgMCBSCi9QZyAyIDAgUgovSyAyND4+CmVuZG9iago0NyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA0NiAwIFIKL1BnIDIgMCBSCi9LIFsxIDQ4IDAg
Ul0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwMzgpPj4KZW5kb2Jq
CjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0OSAwIFIKL1Bn
IDIgMCBSCi9LIDI1Pj4KZW5kb2JqCjQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RI
Ci9QIDQ2IDAgUgovUGcgMiAwIFIKL0sgWzIgNTAgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3Bl
IC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XQovSUQgKG5vZGUwMDAwMDA0MCk+PgplbmRvYmoKNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxIDAgUgovUGcgMiAwIFIKL0sgMjY+PgplbmRvYmoKNTEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgNDYgMCBSCi9QZyAyIDAgUgovSyBb
MyA1MiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMDQyKT4+
CmVuZG9iago0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sg
WzQ3IDAgUiA0OSAwIFIgNTEgMCBSXT4+CmVuZG9iago1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTQgMCBSCi9QZyAyIDAgUgovSyAyNz4+CmVuZG9iago1NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1MyAwIFIKL1BnIDIgMCBSCi9LIFs0
IDU1IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iago1
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgNTQgMCBSPj4K
ZW5kb2JqCjU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1NyAw
IFIKL1BnIDIgMCBSCi9LIDI4Pj4KZW5kb2JqCjU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDU2IDAgUgovSyA1OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNTkgMCBSCi9QZyAyIDAgUgovSyAyOT4+CmVuZG9iago1OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA1NiAwIFIKL0sgNjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDYxIDAgUgovUGcgMiAwIFIKL0sgMzA+PgplbmRvYmoKNjEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNTYgMCBSCi9LIDYyIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjU2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbNTcgMCBSIDU5IDAgUiA2MSAwIFJdPj4KZW5k
b2JqCjY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2NCAwIFIK
L1BnIDIgMCBSCi9LIDMxPj4KZW5kb2JqCjY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDYzIDAgUgovSyA2NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgNjYgMCBSCi9QZyAyIDAgUgovSyAzMj4+CmVuZG9iago2NiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCA2MyAwIFIKL0sgNjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDY4IDAgUgovUGcgMiAwIFIKL0sgMzM+PgplbmRvYmoKNjggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjMgMCBSCi9LIDY5IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjYzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbNjQgMCBSIDY2IDAgUiA2OCAwIFJdPj4KZW5kb2Jq
CjcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3MSAwIFIKL1Bn
IDIgMCBSCi9LIDM0Pj4KZW5kb2JqCjcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDcwIDAgUgovSyA3MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NzMgMCBSCi9QZyAyIDAgUgovSyAzNT4+CmVuZG9iago3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA3MCAwIFIKL0sgNzQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDc1IDAgUgovUGcgMiAwIFIKL0sgMzY+PgplbmRvYmoKNzUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzAgMCBSCi9LIDc2IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbNzEgMCBSIDczIDAgUiA3NSAwIFJdPj4KZW5kb2JqCjc5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3OCAwIFIKL1BnIDIg
MCBSCi9LIDM3Pj4KZW5kb2JqCjc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDc3IDAgUgovUGcgMiAwIFIKL0sgWzUgNzkgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAzPj5dPj4KZW5kb2JqCjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RS
Ci9QIDQ1IDAgUgovSyA3OCAwIFI+PgplbmRvYmoKODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDgxIDAgUgovUGcgMiAwIFIKL0sgMzg+PgplbmRvYmoKODEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODAgMCBSCi9LIDgyIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjg0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4MyAwIFIKL1BnIDIgMCBSCi9LIDM5Pj4KZW5k
b2JqCjgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDgwIDAgUgovSyA4NCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4NiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODUgMCBSCi9QZyAyIDAgUgov
SyA0MD4+CmVuZG9iago4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4MCAw
IFIKL0sgODYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFs4MSAw
IFIgODMgMCBSIDg1IDAgUl0+PgplbmRvYmoKODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDg4IDAgUgovUGcgMiAwIFIKL0sgNDE+PgplbmRvYmoKODggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDg5IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjkxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5MCAwIFIKL1BnIDIgMCBSCi9LIDQyPj4KZW5kb2Jq
CjkwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDg3IDAgUgovSyA5MSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago5MyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTIgMCBSCi9QZyAyIDAgUgovSyA0
Mz4+CmVuZG9iago5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NyAwIFIK
L0sgOTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
ODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFs4OCAwIFIg
OTAgMCBSIDkyIDAgUl0+PgplbmRvYmoKOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDk1IDAgUgovUGcgMiAwIFIKL0sgNDQ+PgplbmRvYmoKOTUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTQgMCBSCi9LIDk2IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjk4IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA5NyAwIFIKL1BnIDIgMCBSCi9LIDQ1Pj4KZW5kb2JqCjk3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDk0IDAgUgovSyA5OCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk5IDAgUgovUGcgMiAwIFIKL0sgNDY+
PgplbmRvYmoKOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTQgMCBSCi9L
IDEwMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago5
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzk1IDAgUiA5
NyAwIFIgOTkgMCBSXT4+CmVuZG9iagoxMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDEwMiAwIFIKL1BnIDIgMCBSCi9LIDQ3Pj4KZW5kb2JqCjEwMiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDEgMCBSCi9QZyAyIDAgUgovSyBbNiAxMDMg
MCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjEwMSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgMTAyIDAgUj4+CmVu
ZG9iagoxMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwNSAw
IFIKL1BnIDIgMCBSCi9LIDQ4Pj4KZW5kb2JqCjEwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAxMDQgMCBSCi9LIDEwNiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagoxMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDEwNyAwIFIKL1BnIDIgMCBSCi9LIDQ5Pj4KZW5kb2JqCjEwNyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDQgMCBSCi9LIDEwOCAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTAgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwOSAwIFIKL1BnIDIgMCBSCi9LIDUwPj4KZW5kb2Jq
CjExMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTA5IDAgUgov
UGcgMiAwIFIKL0sgNTE+PgplbmRvYmoKMTEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMDkgMCBSCi9QZyAyIDAgUgovSyA1Mj4+CmVuZG9iagoxMTMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwOSAwIFIKL1BnIDIgMCBSCi9L
IDUzPj4KZW5kb2JqCjEwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDQg
MCBSCi9LIFsxMTAgMCBSIDExMSAwIFIgMTEyIDAgUiAxMTMgMCBSXQovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEwNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzEwNSAwIFIgMTA3IDAgUiAxMDkgMCBSXT4+CmVuZG9i
agoxMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExNSAwIFIK
L1BnIDkgMCBSCi9LIDQ+PgplbmRvYmoKMTE1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDExNCAwIFIKL0sgMTE2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjExOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTE3IDAgUgovUGcgOSAwIFIKL0sgNT4+CmVuZG9iagoxMTcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMTE0IDAgUgovSyAxMTggMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxMTkgMCBSCi9QZyA5IDAgUgovSyA2Pj4KZW5kb2JqCjExOSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTQgMCBSCi9LIDEyMCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTQgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFsxMTUgMCBSIDExNyAwIFIgMTE5
IDAgUl0+PgplbmRvYmoKMTIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxMjIgMCBSCi9QZyA5IDAgUgovSyA3Pj4KZW5kb2JqCjEyMiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAxMjEgMCBSCi9LIDEyMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDEyNCAwIFIKL1BnIDkgMCBSCi9LIDg+PgplbmRvYmoKMTI0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyMSAwIFIKL0sgMTI1IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyNyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI2IDAgUgovUGcgOSAwIFIKL0sgOT4+
CmVuZG9iagoxMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTIxIDAgUgov
SyAxMjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MTIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbMTIyIDAg
UiAxMjQgMCBSIDEyNiAwIFJdPj4KZW5kb2JqCjEzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTI5IDAgUgovUGcgOSAwIFIKL0sgMTA+PgplbmRvYmoKMTI5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyOCAwIFIKL0sgMTMwIDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzMiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTMxIDAgUgovUGcgOSAwIFIKL0sgMTE+
PgplbmRvYmoKMTMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyOCAwIFIK
L0sgMTMyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjEzNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTMzIDAgUgov
UGcgOSAwIFIKL0sgMTI+PgplbmRvYmoKMTMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDEyOCAwIFIKL0sgMTM0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjEyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0
NSAwIFIKL0sgWzEyOSAwIFIgMTMxIDAgUiAxMzMgMCBSXT4+CmVuZG9iagoxMzcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzNiAwIFIKL1BnIDkgMCBSCi9LIDEz
Pj4KZW5kb2JqCjEzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMzUgMCBS
Ci9QZyA5IDAgUgovSyBbMCAxMzcgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAzPj5dPj4KZW5kb2JqCjEzNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0
NSAwIFIKL0sgMTM2IDAgUj4+CmVuZG9iagoxNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDEzOSAwIFIKL1BnIDkgMCBSCi9LIDE0Pj4KZW5kb2JqCjEzOSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMzggMCBSCi9LIDE0MCAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxNDIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0MSAwIFIKL1BnIDkgMCBSCi9LIDE1Pj4K
ZW5kb2JqCjE0MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMzggMCBSCi9L
IDE0MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQwKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagox
NDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0MyAwIFIKL1Bn
IDkgMCBSCi9LIDE2Pj4KZW5kb2JqCjE0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxMzggMCBSCi9LIDE0NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoxMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUg
MCBSCi9LIFsxMzkgMCBSIDE0MSAwIFIgMTQzIDAgUl0+PgplbmRvYmoKNDUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVGFibGUKL1AgMjAgMCBSCi9QZyAyIDAgUgovSyBbNDYgMCBSIDUz
IDAgUiA1NiAwIFIgNjMgMCBSIDcwIDAgUiA3NyAwIFIgODAgMCBSIDg3IDAgUiA5NCAwIFIgMTAx
IDAgUiA3IDEwNCAwIFIgMTE0IDAgUiAxMjEgMCBSIDEyOCAwIFIgMTM1IDAgUiA8PC9UeXBlIC9N
Q1IKL1BnIDkgMCBSCi9NQ0lEIDE+PiAxMzggMCBSXT4+CmVuZG9iagoxNDYgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0NSAwIFIKL1BnIDkgMCBSCi9LIDE3Pj4K
ZW5kb2JqCjE0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMCAwIFIKL1Bn
IDkgMCBSCi9LIFsyIDE0NiAwIFJdPj4KZW5kb2JqCjE0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQ3IDAgUgovUGcgOSAwIFIKL0sgMTg+PgplbmRvYmoKMTQ3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDE0OCAwIFI+Pgpl
bmRvYmoKMTUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDkg
MCBSCi9QZyA5IDAgUgovSyAxOT4+CmVuZG9iagoxNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAxNTAgMCBSPj4KZW5kb2JqCjE1MSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAy
MD4+CmVuZG9iagoxNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIwIDAgUgovUGcgOSAwIFIKL0sgMjE+PgplbmRvYmoKMTU0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTMgMCBSCi9QZyA5IDAgUgovSyAyMj4+CmVuZG9iagox
NTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAx
NTQgMCBSPj4KZW5kb2JqCjE1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAyMz4+CmVuZG9iagoxNTYgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMjQ+PgplbmRv
YmoKMTU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTcgMCBS
Ci9QZyA5IDAgUgovSyAyNT4+CmVuZG9iagoxNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAxNTggMCBSPj4KZW5kb2JqCjE1OSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAyNj4+
CmVuZG9iagoxNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIw
IDAgUgovUGcgOSAwIFIKL0sgMjc+PgplbmRvYmoKMTYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxNjEgMCBSCi9QZyA5IDAgUgovSyAyOD4+CmVuZG9iagoxNjEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovSyAxNjIg
MCBSPj4KZW5kb2JqCjE2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjAgMCBSCi9QZyA5IDAgUgovSyAyOT4+CmVuZG9iagoxNjQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMzA+PgplbmRvYmoK
MTY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjUgMCBSCi9Q
ZyA5IDAgUgovSyAzMT4+CmVuZG9iagoxNjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDIwIDAgUgovSyAxNjYgMCBSPj4KZW5kb2JqCjE2NyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAzMj4+CmVu
ZG9iagoxNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAg
UgovUGcgOSAwIFIKL0sgMzM+PgplbmRvYmoKMTcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0xibAovUCAxNzAgMCBSCi9QZyA5IDAgUgovSyAzND4+CmVuZG9iagoxNzIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3MCAwIFIKL1BnIDkgMCBSCi9LIDM1
Pj4KZW5kb2JqCjE3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTcwIDAgUgovUGcgOSAwIFIKL0sgMzY+PgplbmRvYmoKMTcwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0xJCi9QIDE2OSAwIFIKL0sgWzE3MSAwIFIgMTcyIDAgUiAxNzMgMCBSXT4+CmVu
ZG9iagoxNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE3NCAwIFIKL1Bn
IDkgMCBSCi9LIDM3Pj4KZW5kb2JqCjE3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTc0IDAgUgovUGcgOSAwIFIKL0sgMzg+PgplbmRvYmoKMTc3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzQgMCBSCi9QZyA5IDAgUgovSyAz
OT4+CmVuZG9iagoxNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTY5IDAg
UgovSyBbMTc1IDAgUiAxNzYgMCBSIDE3NyAwIFJdPj4KZW5kb2JqCjE3OSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTc4IDAgUgovUGcgOSAwIFIKL0sgNDA+PgplbmRvYmoK
MTgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzggMCBSCi9Q
ZyA5IDAgUgovSyA0MT4+CmVuZG9iagoxODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDE3OCAwIFIKL1BnIDkgMCBSCi9LIDQyPj4KZW5kb2JqCjE3OCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNjkgMCBSCi9LIFsxNzkgMCBSIDE4MCAwIFIg
MTgxIDAgUl0+PgplbmRvYmoKMTgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAov
UCAxODIgMCBSCi9QZyA5IDAgUgovSyA0Mz4+CmVuZG9iagoxODQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4MiAwIFIKL1BnIDkgMCBSCi9LIDQ0Pj4KZW5kb2Jq
CjE4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTgyIDAgUgov
UGcgOSAwIFIKL0sgNDU+PgplbmRvYmoKMTgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0xJCi9QIDE2OSAwIFIKL0sgWzE4MyAwIFIgMTg0IDAgUiAxODUgMCBSXT4+CmVuZG9iagoxNjkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAyMCAwIFIKL0sgWzE3MCAwIFIgMTc0
IDAgUiAxNzggMCBSIDE4MiAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNj
Pj5dPj4KZW5kb2JqCjE4NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTg2IDAgUgovUGcgOSAwIFIKL0sgNDY+PgplbmRvYmoKMTg2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgOSAwIFIKL0sgWzMgMTg3IDAgUl0+PgplbmRv
YmoKMTkwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxODkgMCBSCi9QZyA5
IDAgUgovSyA0Nz4+CmVuZG9iagoxOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDE4OSAwIFIKL1BnIDkgMCBSCi9LIDQ4Pj4KZW5kb2JqCjE5MiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTg5IDAgUgovUGcgOSAwIFIKL0sgNDk+
PgplbmRvYmoKMTg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE4OCAwIFIK
L0sgWzE5MCAwIFIgMTkxIDAgUiAxOTIgMCBSXT4+CmVuZG9iagoxOTQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTGJsCi9QIDE5MyAwIFIKL1BnIDkgMCBSCi9LIDUwPj4KZW5kb2JqCjE5
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkzIDAgUgovUGcg
OSAwIFIKL0sgNTE+PgplbmRvYmoKMTk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxOTMgMCBSCi9QZyA5IDAgUgovSyA1Mj4+CmVuZG9iagoxOTMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTg4IDAgUgovSyBbMTk0IDAgUiAxOTUgMCBSIDE5
NiAwIFJdPj4KZW5kb2JqCjE5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1Ag
MTk3IDAgUgovUGcgOSAwIFIKL0sgNTM+PgplbmRvYmoKMTk5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTcgMCBSCi9QZyA5IDAgUgovSyA1ND4+CmVuZG9iagoy
MDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5NyAwIFIKL1Bn
IDkgMCBSCi9LIDU1Pj4KZW5kb2JqCjE5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9M
SQovUCAxODggMCBSCi9LIFsxOTggMCBSIDE5OSAwIFIgMjAwIDAgUl0+PgplbmRvYmoKMjAyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMDEgMCBSCi9QZyA5IDAgUgovSyA1
Nj4+CmVuZG9iagoyMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIwMSAwIFIKL1BnIDkgMCBSCi9LIDU3Pj4KZW5kb2JqCjIwNCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAxIDAgUgovUGcgOSAwIFIKL0sgWzU4IDw8L1R5cGUg
L01DUgovUGcgMTMgMCBSCi9NQ0lEIDE1Pj5dPj4KZW5kb2JqCjIwMSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9MSQovUCAxODggMCBSCi9LIFsyMDIgMCBSIDIwMyAwIFIgMjA0IDAgUl0+
PgplbmRvYmoKMjA2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMDUgMCBS
Ci9QZyAxMyAwIFIKL0sgMTY+PgplbmRvYmoKMjA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyMDUgMCBSCi9QZyAxMyAwIFIKL0sgMTc+PgplbmRvYmoKMjA4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDUgMCBSCi9QZyAxMyAw
IFIKL0sgMTg+PgplbmRvYmoKMjA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9Q
IDE4OCAwIFIKL0sgWzIwNiAwIFIgMjA3IDAgUiAyMDggMCBSXT4+CmVuZG9iagoxODggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAyMCAwIFIKL0sgWzE4OSAwIFIgMTkzIDAgUiAx
OTcgMCBSIDIwMSAwIFIgMjA1IDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rp
c2M+Pl0+PgplbmRvYmoKMjEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyMDkgMCBSCi9QZyAxMyAwIFIKL0sgMTk+PgplbmRvYmoKMjA5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgMTMgMCBSCi9LIFswIDIxMCAwIFJdPj4K
ZW5kb2JqCjIxMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjEx
IDAgUgovUGcgMTMgMCBSCi9LIDIwPj4KZW5kb2JqCjIxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9QCi9QIDIwIDAgUgovSyAyMTIgMCBSPj4KZW5kb2JqCjIxNCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjEzIDAgUgovUGcgMTMgMCBSCi9LIDIxPj4KZW5k
b2JqCjIxNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjE1IDAg
UgovUGcgMTMgMCBSCi9LIDIyPj4KZW5kb2JqCjIxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjE1IDAgUgovUGcgMTMgMCBSCi9LIDIzPj4KZW5kb2JqCjIxNSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDIxMyAwIFIKL0sgWzIxNiAw
IFIgMjE3IDAgUl0+PgplbmRvYmoKMjEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0Zp
Z3VyZQovUCAyMCAwIFIKL0sgWzIxNCAwIFIgMjE1IDAgUl0+PgplbmRvYmoKMjE5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyMTggMCBSCi9QZyAxMyAwIFIKL0sgMjQ+
PgplbmRvYmoKMjIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
MjAgMCBSCi9QZyAxMyAwIFIKL0sgMjU+PgplbmRvYmoKMjIyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjAgMCBSCi9QZyAxMyAwIFIKL0sgMjY+PgplbmRvYmoK
MjIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0NhcHRpb24KL1AgMjE4IDAgUgovSyBb
MjIxIDAgUiAyMjIgMCBSXT4+CmVuZG9iagoyMTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvRmlndXJlCi9QIDIwIDAgUgovSyBbMjE5IDAgUiAyMjAgMCBSXT4+CmVuZG9iagoyMjQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIyMyAwIFIKL1BnIDEzIDAgUgov
SyAyNz4+CmVuZG9iagoyMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIyNSAwIFIKL1BnIDEzIDAgUgovSyAyOD4+CmVuZG9iagoyMjcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyNSAwIFIKL1BnIDEzIDAgUgovSyAyOT4+CmVu
ZG9iagoyMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlvbgovUCAyMjMgMCBS
Ci9LIFsyMjYgMCBSIDIyNyAwIFJdPj4KZW5kb2JqCjIyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9GaWd1cmUKL1AgMjAgMCBSCi9LIFsyMjQgMCBSIDIyNSAwIFJdPj4KZW5kb2JqCjIy
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjI4IDAgUgovUGcg
MTMgMCBSCi9LIDMwPj4KZW5kb2JqCjIyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Q
Ci9QIDIwIDAgUgovSyAyMjkgMCBSPj4KZW5kb2JqCjIzMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjMwIDAgUgovUGcgMTMgMCBSCi9LIDMxPj4KZW5kb2JqCjIz
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMCAwIFIKL1BnIDEzIDAgUgov
SyBbMSAyMzEgMCBSXT4+CmVuZG9iagoyMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDIzMiAwIFIKL1BnIDEzIDAgUgovSyAzMj4+CmVuZG9iagoyMzIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMjMzIDAgUj4+CmVuZG9iagoy
MzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzNiAwIFIKL1Bn
IDEzIDAgUgovSyAzMz4+CmVuZG9iagoyMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIFsyIDIzNyAwIFJdCi9BIFs8PC9PIC9UYWJsZQov
U2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjgxKT4+CmVuZG9iagoyMzkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzOCAwIFIKL1BnIDEzIDAgUgovSyAzND4+CmVu
ZG9iagoyMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjM1IDAgUgovUGcg
MTMgMCBSCi9LIFszIDIzOSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9k
ZTAwMDAwMjgzKT4+CmVuZG9iagoyNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI0MCAwIFIKL1BnIDEzIDAgUgovSyAzNT4+CmVuZG9iagoyNDAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIFs0IDI0MSAw
IFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjg1KT4+CmVuZG9i
agoyNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0MiAwIFIK
L1BnIDEzIDAgUgovSyAzNj4+CmVuZG9iagoyNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEgKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIFs1IDI0MyAwIFJdCi9BIFs8PC9PIC9UYWJs
ZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjg3KT4+CmVuZG9iagoyNDUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0NCAwIFIKL1BnIDEzIDAgUgovSyAzNz4+
CmVuZG9iagoyNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjM1IDAgUgov
UGcgMTMgMCBSCi9LIFs2IDI0NSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAo
bm9kZTAwMDAwMjg5KT4+CmVuZG9iagoyNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDI0NiAwIFIKL1BnIDEzIDAgUgovSyAzOD4+CmVuZG9iagoyNDYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIFs3IDI0
NyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjkxKT4+CmVu
ZG9iagoyNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0OCAw
IFIKL1BnIDEzIDAgUgovSyAzOT4+CmVuZG9iagoyNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEgKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIFs4IDI0OSAwIFJdCi9BIFs8PC9PIC9U
YWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjkzKT4+CmVuZG9iagoyNTEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1MCAwIFIKL1BnIDEzIDAgUgovSyA0
MD4+CmVuZG9iagoyNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjM1IDAg
UgovUGcgMTMgMCBSCi9LIFs5IDI1MSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVt
bj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9J
RCAobm9kZTAwMDAwMjk1KT4+CmVuZG9iagoyNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI1MiAwIFIKL1BnIDEzIDAgUgovSyA0MT4+CmVuZG9iagoyNTIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIFsx
MCAyNTMgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI5Nyk+
PgplbmRvYmoKMjU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
NTQgMCBSCi9QZyAxMyAwIFIKL0sgNDI+PgplbmRvYmoKMjU0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbMTEgMjU1IDAgUl0KL0EgWzw8
L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAyOTkpPj4KZW5kb2JqCjI1NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjU2IDAgUgovUGcgMTMgMCBS
Ci9LIDQzPj4KZW5kb2JqCjI1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAy
MzUgMCBSCi9QZyAxMyAwIFIKL0sgWzEyIDI1NyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUg
L0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dCi9JRCAobm9kZTAwMDAwMzAxKT4+CmVuZG9iagoyMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVFIKL1AgMjM0IDAgUgovSyBbMjM2IDAgUiAyMzggMCBSIDI0MCAwIFIgMjQyIDAg
UiAyNDQgMCBSIDI0NiAwIFIgMjQ4IDAgUiAyNTAgMCBSIDI1MiAwIFIgMjU0IDAgUiAyNTYgMCBS
XT4+CmVuZG9iagoyNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI1OSAwIFIKL1BnIDEzIDAgUgovSyA0ND4+CmVuZG9iagoyNTkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMjU4IDAgUgovSyAyNjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDI4MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyNjEgMCBSCi9QZyAxMyAwIFIKL0sgNDU+PgplbmRvYmoKMjYxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OCAwIFIKL0sgMjYyIDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODMpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2NCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjYzIDAgUgovUGcgMTMgMCBSCi9LIDQ2
Pj4KZW5kb2JqCjI2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTggMCBS
Ci9LIDI2NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg1KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agoyNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2NSAwIFIK
L1BnIDEzIDAgUgovSyA0Nz4+CmVuZG9iagoyNjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMjU4IDAgUgovSyAyNjYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDI4NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyNjcgMCBSCi9QZyAxMyAwIFIKL0sgNDg+PgplbmRvYmoKMjY3IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OCAwIFIKL0sgMjY4IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3MCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjY5IDAgUgovUGcgMTMgMCBSCi9LIDQ5Pj4KZW5kb2Jq
CjI2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTggMCBSCi9LIDI3MCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkxKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3MSAwIFIKL1BnIDEzIDAg
UgovSyA1MD4+CmVuZG9iagoyNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MjU4IDAgUgovSyAyNzIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5
MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMjc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
NzMgMCBSCi9QZyAxMyAwIFIKL0sgNTE+PgplbmRvYmoKMjczIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDI1OCAwIFIKL0sgMjc0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAyOTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjc1IDAgUgovUGcgMTMgMCBSCi9LIDUyPj4KZW5kb2JqCjI3NSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTggMCBSCi9LIDI3NiAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzggMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3NyAwIFIKL1BnIDEzIDAgUgovSyA1Mz4+
CmVuZG9iagoyNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU4IDAgUgov
SyAyNzggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5OSldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MjgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzkgMCBSCi9Q
ZyAxMyAwIFIKL0sgNTQ+PgplbmRvYmoKMjc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDI1OCAwIFIKL0sgMjgwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAzMDEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjI1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAy
MzQgMCBSCi9LIFsyNTkgMCBSIDI2MSAwIFIgMjYzIDAgUiAyNjUgMCBSIDI2NyAwIFIgMjY5IDAg
UiAyNzEgMCBSIDI3MyAwIFIgMjc1IDAgUiAyNzcgMCBSIDI3OSAwIFJdPj4KZW5kb2JqCjI4MyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjgyIDAgUgovUGcgMTMg
MCBSCi9LIDU1Pj4KZW5kb2JqCjI4MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAyODEgMCBSCi9LIDI4MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MjgxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoyODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI4NCAwIFIKL1BnIDEzIDAgUgovSyA1Nj4+CmVuZG9iagoyODQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMjgxIDAgUgovSyAyODUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDI4MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyODYgMCBSCi9QZyAxMyAwIFIKL0sgNTc+PgplbmRvYmoKMjg2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MSAwIFIKL0sgMjg3IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODUpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4OSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjg4IDAgUgovUGcgMTMgMCBSCi9LIDU4
Pj4KZW5kb2JqCjI4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODEgMCBS
Ci9LIDI4OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg3KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agoyOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5MCAwIFIK
L1BnIDEzIDAgUgovSyA1OT4+CmVuZG9iagoyOTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMjgxIDAgUgovSyAyOTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDI4OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMjkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyOTIgMCBSCi9QZyAxMyAwIFIKL0sgNjA+PgplbmRvYmoKMjkyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MSAwIFIKL0sgMjkzIDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5NSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk0IDAgUgovUGcgMTMgMCBSCi9LIDYxPj4KZW5kb2Jq
CjI5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODEgMCBSCi9LIDI5NSAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkzKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5NiAwIFIKL1BnIDEzIDAg
UgovSyA2Mj4+CmVuZG9iagoyOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MjgxIDAgUgovSyAyOTcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5
NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMjk5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
OTggMCBSCi9QZyAxMyAwIFIKL0sgNjM+PgplbmRvYmoKMjk4IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDI4MSAwIFIKL0sgMjk5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAyOTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMzAwIDAgUgovUGcgMTMgMCBSCi9LIDY0Pj4KZW5kb2JqCjMwMCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODEgMCBSCi9LIDMwMSAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk5KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwMiAwIFIKL1BnIDEzIDAgUgovSyA2NT4+
CmVuZG9iagozMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgxIDAgUgov
SyAzMDMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwMSldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MjgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIzNCAwIFIKL0sgWzI4MiAw
IFIgMjg0IDAgUiAyODYgMCBSIDI4OCAwIFIgMjkwIDAgUiAyOTIgMCBSIDI5NCAwIFIgMjk2IDAg
UiAyOTggMCBSIDMwMCAwIFIgMzAyIDAgUl0+PgplbmRvYmoKMzA2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDUgMCBSCi9QZyAxMyAwIFIKL0sgNjY+PgplbmRv
YmoKMzA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwNCAwIFIKL0sgMzA2
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODEpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwOCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA3IDAgUgovUGcgMTMg
MCBSCi9LIDY3Pj4KZW5kb2JqCjMwNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAzMDQgMCBSCi9LIDMwOCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MjgzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagozMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDMwOSAwIFIKL1BnIDEzIDAgUgovSyA2OD4+CmVuZG9iagozMDkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMzA0IDAgUgovSyAzMTAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDI4NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzMTEgMCBSCi9QZyAxMyAwIFIKL0sgNjk+PgplbmRvYmoKMzExIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwNCAwIFIKL0sgMzEyIDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODcpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxNCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzEzIDAgUgovUGcgMTMgMCBSCi9LIDcw
Pj4KZW5kb2JqCjMxMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDQgMCBS
Ci9LIDMxNCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg5KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agozMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxNSAwIFIK
L1BnIDEzIDAgUgovSyA3MT4+CmVuZG9iagozMTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMzA0IDAgUgovSyAzMTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDI5MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMzE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAzMTcgMCBSCi9QZyAxMyAwIFIKL0sgNzI+PgplbmRvYmoKMzE3IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwNCAwIFIKL0sgMzE4IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyMCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzE5IDAgUgovUGcgMTMgMCBSCi9LIDczPj4KZW5kb2Jq
CjMxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDQgMCBSCi9LIDMyMCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk1KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyMSAwIFIKL1BnIDEzIDAg
UgovSyA3ND4+CmVuZG9iagozMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MzA0IDAgUgovSyAzMjIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5
NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMzI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
MjMgMCBSCi9QZyAxMyAwIFIKL0sgNzU+PgplbmRvYmoKMzIzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDMwNCAwIFIKL0sgMzI0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAyOTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMzI1IDAgUgovUGcgMTMgMCBSCi9LIDc2Pj4KZW5kb2JqCjMyNSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDQgMCBSCi9LIDMyNiAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzAxKV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjM0IDAgUgovSyBbMzA1IDAgUiAzMDcgMCBSIDMwOSAw
IFIgMzExIDAgUiAzMTMgMCBSIDMxNSAwIFIgMzE3IDAgUiAzMTkgMCBSIDMyMSAwIFIgMzIzIDAg
UiAzMjUgMCBSXT4+CmVuZG9iagozMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDMyOCAwIFIKL1BnIDEzIDAgUgovSyA3Nz4+CmVuZG9iagozMjggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzI3IDAgUgovSyAzMjkgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzMxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzAgMCBSCi9QZyAxMyAwIFIKL0sgNzg+PgplbmRv
YmoKMzMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzMx
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODMpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzMyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzMyIDAgUgovUGcgMTMg
MCBSCi9LIDc5Pj4KZW5kb2JqCjMzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAzMjcgMCBSCi9LIDMzMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
Mjg1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagozMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDMzNCAwIFIKL1BnIDEzIDAgUgovSyA4MD4+CmVuZG9iagozMzQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMzI3IDAgUgovSyAzMzUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDI4NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzMzYgMCBSCi9QZyAxMyAwIFIKL0sgODE+PgplbmRvYmoKMzM2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzM3IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODkpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzOSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzM4IDAgUgovUGcgMTMgMCBSCi9LIDgy
Pj4KZW5kb2JqCjMzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjcgMCBS
Ci9LIDMzOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkxKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agozNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0MCAwIFIK
L1BnIDEzIDAgUgovSyA4Mz4+CmVuZG9iagozNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMzI3IDAgUgovSyAzNDEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDI5MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMzQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAzNDIgMCBSCi9QZyAxMyAwIFIKL0sgODQ+PgplbmRvYmoKMzQyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzQzIDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0NSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQ0IDAgUgovUGcgMTMgMCBSCi9LIDg1Pj4KZW5kb2Jq
CjM0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjcgMCBSCi9LIDM0NSAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0NiAwIFIKL1BnIDEzIDAg
UgovSyA4Nj4+CmVuZG9iagozNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MzI3IDAgUgovSyAzNDcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5
OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMzQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
NDggMCBSCi9QZyAxMyAwIFIKL0sgODc+PgplbmRvYmoKMzQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzQ5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAzMDEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9UUgovUCAyMzQgMCBSCi9LIFszMjggMCBSIDMzMCAwIFIgMzMyIDAgUiAzMzQgMCBSIDMzNiAw
IFIgMzM4IDAgUiAzNDAgMCBSIDM0MiAwIFIgMzQ0IDAgUiAzNDYgMCBSIDM0OCAwIFJdPj4KZW5k
b2JqCjM1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzUxIDAg
UgovUGcgMTMgMCBSCi9LIDg4Pj4KZW5kb2JqCjM1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAzNTAgMCBSCi9LIDM1MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMjgxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagozNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDM1MyAwIFIKL1BnIDEzIDAgUgovSyA4OT4+CmVuZG9iagozNTMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzUwIDAgUgovSyAzNTQgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzU2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTUgMCBSCi9QZyAxMyAwIFIKL0sgOTA+PgplbmRv
YmoKMzU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIKL0sgMzU2
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODUpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM1OCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU3IDAgUgovUGcgMTMg
MCBSCi9LIDkxPj4KZW5kb2JqCjM1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAzNTAgMCBSCi9LIDM1OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
Mjg3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagozNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDM1OSAwIFIKL1BnIDEzIDAgUgovSyA5Mj4+CmVuZG9iagozNTkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMzUwIDAgUgovSyAzNjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDI4OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzNjEgMCBSCi9QZyAxMyAwIFIKL0sgOTM+PgplbmRvYmoKMzYxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIKL0sgMzYyIDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTEpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM2NCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzYzIDAgUgovUGcgMTMgMCBSCi9LIDk0
Pj4KZW5kb2JqCjM2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNTAgMCBS
Ci9LIDM2NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkzKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agozNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2NSAwIFIK
L1BnIDEzIDAgUgovSyA5NT4+CmVuZG9iagozNjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMzUwIDAgUgovSyAzNjYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDI5NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMzY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAzNjcgMCBSCi9QZyAxMyAwIFIKL0sgOTY+PgplbmRvYmoKMzY3IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIKL0sgMzY4IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM3MCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY5IDAgUgovUGcgMTMgMCBSCi9LIDk3Pj4KZW5kb2Jq
CjM2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNTAgMCBSCi9LIDM3MCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk5KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNzIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM3MSAwIFIKL1BnIDEzIDAg
UgovSyA5OD4+CmVuZG9iagozNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MzUwIDAgUgovSyAzNzIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMw
MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMzUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIzNCAwIFIK
L0sgWzM1MSAwIFIgMzUzIDAgUiAzNTUgMCBSIDM1NyAwIFIgMzU5IDAgUiAzNjEgMCBSIDM2MyAw
IFIgMzY1IDAgUiAzNjcgMCBSIDM2OSAwIFIgMzcxIDAgUl0+PgplbmRvYmoKMzc1IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzQgMCBSCi9QZyAxMyAwIFIKL0sg
OTk+PgplbmRvYmoKMzc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAw
IFIKL0sgMzc1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODEpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjM3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzc2IDAg
UgovUGcgMTMgMCBSCi9LIDEwMD4+CmVuZG9iagozNzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzczIDAgUgovSyAzNzcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI4MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNzggMCBSCi9QZyAxMyAwIFIKL0sgMTAxPj4KZW5kb2JqCjM3OCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzMgMCBSCi9LIDM3OSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozODEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4MCAwIFIKL1BnIDEzIDAgUgovSyAxMDI+Pgpl
bmRvYmoKMzgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sg
MzgxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODcpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM4
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzgyIDAgUgovUGcg
MTMgMCBSCi9LIDEwMz4+CmVuZG9iagozODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMzczIDAgUgovSyAzODMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI4OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMzg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzODQgMCBSCi9QZyAxMyAwIFIKL0sgMTA0Pj4KZW5kb2JqCjM4NCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzMgMCBSCi9LIDM4NSAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMjkxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4NiAwIFIKL1BnIDEzIDAgUgovSyAxMDU+PgplbmRvYmoK
Mzg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sgMzg3IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTMpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM4OSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzg4IDAgUgovUGcgMTMgMCBS
Ci9LIDEwNj4+CmVuZG9iagozODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MzczIDAgUgovSyAzODkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5
NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMzkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
OTAgMCBSCi9QZyAxMyAwIFIKL0sgMTA3Pj4KZW5kb2JqCjM5MCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAzNzMgMCBSCi9LIDM5MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM5MiAwIFIKL1BnIDEzIDAgUgovSyAxMDg+PgplbmRvYmoKMzkyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sgMzkzIDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM5NSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzk0IDAgUgovUGcgMTMgMCBSCi9LIDEw
OT4+CmVuZG9iagozOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzczIDAg
UgovSyAzOTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwMSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIzNCAwIFIKL0sgWzM3
NCAwIFIgMzc2IDAgUiAzNzggMCBSIDM4MCAwIFIgMzgyIDAgUiAzODQgMCBSIDM4NiAwIFIgMzg4
IDAgUiAzOTAgMCBSIDM5MiAwIFIgMzk0IDAgUl0+PgplbmRvYmoKMjM0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDIwIDAgUgovUGcgMTMgMCBSCi9LIFsyMzUgMCBSIDEz
IDI1OCAwIFIgMjgxIDAgUiAzMDQgMCBSIDMyNyAwIFIgMzUwIDAgUiAzNzMgMCBSXT4+CmVuZG9i
agozOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5NiAwIFIK
L1BnIDEzIDAgUgovSyAxMTA+PgplbmRvYmoKMzk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0gyCi9QIDIwIDAgUgovUGcgMTMgMCBSCi9LIFsxNCAzOTcgMCBSXT4+CmVuZG9iagozOTkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5OCAwIFIKL1BnIDEz
IDAgUgovSyAxMTE+PgplbmRvYmoKMzk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AK
L1AgMjAgMCBSCi9LIDM5OSAwIFI+PgplbmRvYmoKNDAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA0MDAgMCBSCi9QZyAxMyAwIFIKL0sgMTEyPj4KZW5kb2JqCjQw
MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDAwIDAgUgovUGcg
MTMgMCBSCi9LIDExMz4+CmVuZG9iago0MDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
UAovUCAyMCAwIFIKL0sgWzQwMSAwIFIgNDAyIDAgUl0+PgplbmRvYmoKNDA0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MDMgMCBSCi9QZyAxMyAwIFIKL0sgMTE0
Pj4KZW5kb2JqCjQwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIwIDAgUgov
SyA0MDQgMCBSPj4KZW5kb2JqCjQwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNDA1IDAgUgovUGcgMTMgMCBSCi9LIDExNT4+CmVuZG9iago0MDUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgNDA2IDAgUj4+CmVuZG9iagoyMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Eb2N1bWVudAovTGFuZyAoZW4pCi9QIDE5IDAg
UgovSyBbMjEgMCBSIDIzIDAgUiAyNSAwIFIgMjcgMCBSIDQwIDAgUiA0MiAwIFIgNDMgMCBSIDQ1
IDAgUiAxNDUgMCBSIDE0NyAwIFIgMTQ5IDAgUiAxNTEgMCBSIDE1MiAwIFIgMTUzIDAgUiAxNTUg
MCBSIDE1NiAwIFIgMTU3IDAgUiAxNTkgMCBSIDE2MCAwIFIgMTYxIDAgUiAxNjMgMCBSIDE2NCAw
IFIgMTY1IDAgUiAxNjcgMCBSIDE2OCAwIFIgMTY5IDAgUiAxODYgMCBSIDE4OCAwIFIgMjA5IDAg
UiAyMTEgMCBSIDIxMyAwIFIgMjE4IDAgUiAyMjMgMCBSIDIyOCAwIFIgMjMwIDAgUiAyMzIgMCBS
IDIzNCAwIFIgMzk2IDAgUiAzOTggMCBSIDQwMCAwIFIgNDAzIDAgUiA0MDUgMCBSXT4+CmVuZG9i
ago0MDcgMCBvYmoKWzQzIDAgUiA0NyAwIFIgNDkgMCBSIDUxIDAgUiA1NCAwIFIgNzggMCBSIDEw
MiAwIFIgNDUgMCBSIDIyIDAgUiAyNCAwIFIgMjYgMCBSIDI5IDAgUiAzMCAwIFIgMzEgMCBSIDMz
IDAgUiAzNCAwIFIgMzUgMCBSIDM2IDAgUiAzNyAwIFIgMzggMCBSIDM5IDAgUiA0MSAwIFIgNDIg
MCBSIDQ0IDAgUiA0OCAwIFIgNTAgMCBSIDUyIDAgUiA1NSAwIFIgNTggMCBSIDYwIDAgUiA2MiAw
IFIgNjUgMCBSIDY3IDAgUiA2OSAwIFIgNzIgMCBSIDc0IDAgUiA3NiAwIFIgNzkgMCBSIDgyIDAg
UiA4NCAwIFIgODYgMCBSIDg5IDAgUiA5MSAwIFIgOTMgMCBSIDk2IDAgUiA5OCAwIFIgMTAwIDAg
UiAxMDMgMCBSIDEwNiAwIFIgMTA4IDAgUiAxMTAgMCBSIDExMSAwIFIgMTEyIDAgUiAxMTMgMCBS
XQplbmRvYmoKNDA4IDAgb2JqClsxMzYgMCBSIDQ1IDAgUiAxNDUgMCBSIDE4NiAwIFIgMTE2IDAg
UiAxMTggMCBSIDEyMCAwIFIgMTIzIDAgUiAxMjUgMCBSIDEyNyAwIFIgMTMwIDAgUiAxMzIgMCBS
IDEzNCAwIFIgMTM3IDAgUiAxNDAgMCBSIDE0MiAwIFIgMTQ0IDAgUiAxNDYgMCBSIDE0OCAwIFIg
MTUwIDAgUiAxNTEgMCBSIDE1MiAwIFIgMTU0IDAgUiAxNTUgMCBSIDE1NiAwIFIgMTU4IDAgUiAx
NTkgMCBSIDE2MCAwIFIgMTYyIDAgUiAxNjMgMCBSIDE2NCAwIFIgMTY2IDAgUiAxNjcgMCBSIDE2
OCAwIFIgMTcxIDAgUiAxNzIgMCBSIDE3MyAwIFIgMTc1IDAgUiAxNzYgMCBSIDE3NyAwIFIgMTc5
IDAgUiAxODAgMCBSIDE4MSAwIFIgMTgzIDAgUiAxODQgMCBSIDE4NSAwIFIgMTg3IDAgUiAxOTAg
MCBSIDE5MSAwIFIgMTkyIDAgUiAxOTQgMCBSIDE5NSAwIFIgMTk2IDAgUiAxOTggMCBSIDE5OSAw
IFIgMjAwIDAgUiAyMDIgMCBSIDIwMyAwIFIgMjA0IDAgUl0KZW5kb2JqCjQwOSAwIG9iagpbMjA5
IDAgUiAyMzAgMCBSIDIzNiAwIFIgMjM4IDAgUiAyNDAgMCBSIDI0MiAwIFIgMjQ0IDAgUiAyNDYg
MCBSIDI0OCAwIFIgMjUwIDAgUiAyNTIgMCBSIDI1NCAwIFIgMjU2IDAgUiAyMzQgMCBSIDM5NiAw
IFIgMjA0IDAgUiAyMDYgMCBSIDIwNyAwIFIgMjA4IDAgUiAyMTAgMCBSIDIxMiAwIFIgMjE0IDAg
UiAyMTYgMCBSIDIxNyAwIFIgMjE5IDAgUiAyMjEgMCBSIDIyMiAwIFIgMjI0IDAgUiAyMjYgMCBS
IDIyNyAwIFIgMjI5IDAgUiAyMzEgMCBSIDIzMyAwIFIgMjM3IDAgUiAyMzkgMCBSIDI0MSAwIFIg
MjQzIDAgUiAyNDUgMCBSIDI0NyAwIFIgMjQ5IDAgUiAyNTEgMCBSIDI1MyAwIFIgMjU1IDAgUiAy
NTcgMCBSIDI2MCAwIFIgMjYyIDAgUiAyNjQgMCBSIDI2NiAwIFIgMjY4IDAgUiAyNzAgMCBSIDI3
MiAwIFIgMjc0IDAgUiAyNzYgMCBSIDI3OCAwIFIgMjgwIDAgUiAyODMgMCBSIDI4NSAwIFIgMjg3
IDAgUiAyODkgMCBSIDI5MSAwIFIgMjkzIDAgUiAyOTUgMCBSIDI5NyAwIFIgMjk5IDAgUiAzMDEg
MCBSIDMwMyAwIFIgMzA2IDAgUiAzMDggMCBSIDMxMCAwIFIgMzEyIDAgUiAzMTQgMCBSIDMxNiAw
IFIgMzE4IDAgUiAzMjAgMCBSIDMyMiAwIFIgMzI0IDAgUiAzMjYgMCBSIDMyOSAwIFIgMzMxIDAg
UiAzMzMgMCBSIDMzNSAwIFIgMzM3IDAgUiAzMzkgMCBSIDM0MSAwIFIgMzQzIDAgUiAzNDUgMCBS
IDM0NyAwIFIgMzQ5IDAgUiAzNTIgMCBSIDM1NCAwIFIgMzU2IDAgUiAzNTggMCBSIDM2MCAwIFIg
MzYyIDAgUiAzNjQgMCBSIDM2NiAwIFIgMzY4IDAgUiAzNzAgMCBSIDM3MiAwIFIgMzc1IDAgUiAz
NzcgMCBSIDM3OSAwIFIgMzgxIDAgUiAzODMgMCBSIDM4NSAwIFIgMzg3IDAgUiAzODkgMCBSIDM5
MSAwIFIgMzkzIDAgUiAzOTUgMCBSIDM5NyAwIFIgMzk5IDAgUiA0MDEgMCBSIDQwMiAwIFIgNDA0
IDAgUiA0MDYgMCBSXQplbmRvYmoKNDEwIDAgb2JqCjw8L1R5cGUgL1BhcmVudFRyZWUKL051bXMg
WzAgNDA3IDAgUiAxIDQwOCAwIFIgMiA0MDkgMCBSXT4+CmVuZG9iago0MTEgMCBvYmoKPDwvTGlt
aXRzIFsobm9kZTAwMDAwMDM4KSAobm9kZTAwMDAwMzAxKV0KL05hbWVzIFsobm9kZTAwMDAwMDM4
KSA0NyAwIFIgKG5vZGUwMDAwMDA0MCkgNDkgMCBSIChub2RlMDAwMDAwNDIpIDUxIDAgUiAobm9k
ZTAwMDAwMjgxKSAyMzYgMCBSIChub2RlMDAwMDAyODMpIDIzOCAwIFIgKG5vZGUwMDAwMDI4NSkg
MjQwIDAgUiAobm9kZTAwMDAwMjg3KSAyNDIgMCBSIChub2RlMDAwMDAyODkpIDI0NCAwIFIgKG5v
ZGUwMDAwMDI5MSkgMjQ2IDAgUiAobm9kZTAwMDAwMjkzKSAyNDggMCBSIChub2RlMDAwMDAyOTUp
IDI1MCAwIFIgKG5vZGUwMDAwMDI5NykgMjUyIDAgUiAobm9kZTAwMDAwMjk5KSAyNTQgMCBSIChu
b2RlMDAwMDAzMDEpIDI1NiAwIFJdPj4KZW5kb2JqCjQxMiAwIG9iago8PC9LaWRzIFs0MTEgMCBS
XT4+CmVuZG9iagoxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RUcmVlUm9vdAovSyAyMCAwIFIKL1Bh
cmVudFRyZWVOZXh0S2V5IDMKL1BhcmVudFRyZWUgNDEwIDAgUgovSURUcmVlIDQxMiAwIFI+Pgpl
bmRvYmoKNDEzIDAgb2JqCjw8L1R5cGUgL0NhdGFsb2cKL1BhZ2VzIDE4IDAgUgovTWFya0luZm8g
PDwvVHlwZSAvTWFya0luZm8KL01hcmtlZCB0cnVlPj4KL1N0cnVjdFRyZWVSb290IDE5IDAgUgov
Vmlld2VyUHJlZmVyZW5jZXMgPDwvVHlwZSAvVmlld2VyUHJlZmVyZW5jZXMKL0Rpc3BsYXlEb2NU
aXRsZSB0cnVlPj4KL0xhbmcgKGVuKT4+CmVuZG9iago0MTQgMCBvYmoKPDwvTGVuZ3RoMSA0NTIy
NAovRmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDExMzYzPj4gc3RyZWFtCnic7XwJdFRV1u4+
Z59zp5puJVWVVKaqSqiEECAhIcEwSInMQUREZAqGqRhkiARUDEjobieUBhqBgCiDNCIiRqBVMChi
tJWhgZZoIyLagNpaIu1DxJCcvHdvJYj+3ev/31r/e2+tt+rbyb2n7nDuOXufs6c7AAEAO1QBQtmt
t+fmz5honQ1AngSA4RNmjCs/V1B2FIBEAGD7hHvn+G/c00kB4L0B6LBw+eQZo+ndFwFotbF/8riK
cpBBBgDjeOvk6fPCf6rovBegaANAzqApk8ZNbDttUHcAMgYAiqZMmTTO/lKyH4DcAABtpsyYc3+4
2r8LYFwEYHDt9FkTxlGHPQ/AEQLIKpsx7v5y7yWpAwBcAQD/zHEzJgW33/QgAPYGIKJ8VsWc5lMw
CoAkGvvLZ08qnz9u05cAcjWA/BwAUFCANjcDAgGIfwkHQw7cD1agoEMIjJ59SwOgAAMEE81/M+r7
FyAA8gyRCqAHfpz9U77jiLHlesS/ZG6hY1+zIPvmLkf3H8CnmHs+azhe3Lr+cXbjDscRdTIQo2Wt
dbOVtBY4AC/gawBIWnSNH0GYxgFQi4IoMUqZcWwIINR6zSHhPhPBD/6rRHIJF1krzyBny4A0Nze3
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
mDxnJ26ZMuPC2abhtL8tJem+u7eub/qY9t979/NPN51kZZvvKiuH1jHLKv/DmN31r8fsuf98zLr/
kzH71PLWMcvKNhtDtkWHZrFKMw7tEIqXNsbBRutBIw7t5RiEvdzdfhWHvtIlvqe3n+FBXp95vz4E
pW/dt2DBfXPnz59LAqSPeF2cEZ+KPaQfVr6wceMLxj8B8Z6IiIh4j9xAXMRlfO6UwnYxnI9llaad
6RZK/dnOHLRXk09xV2pSL0vItDbXWWX93Llfm5rgNVa02OP46xpK4wyeXGeSNxu3iyvmzdvUtFvS
Nl9nkLGLYaNNS2PKCiOsEpzQJeRx2lVJBtxvedJ+UN0la5INFD3OGHbxxrBTzBtu5lw37kfVmXfE
88ivxZSAkdzS3MUrjfb02bUgrl1bzPW4X/5jUyMre23mJOTGGJnWfJaNZ5WQBZ+EQjYrtVuK0nxp
XJIVlTOtyOdLC0ZjLtNTcB12n0hc72Trgwd/jrtuTx5qd8lD0m9pa+juE5Fzv4y8fjB8h7iEX94M
tLfEl4rFiC/HqqqqqRaL1WJTHTwjyZpkS7InOtorHdWOWkdLR2tHW7a/WOmmdtO6Wbpau9pK1IHa
QMtAa38zCt+r7FX3anste617bUG7ZJftil21azZLF1vP7LuyVcNPvi4wY55f37SLBmZFxrRLqPjw
rvCEknE9Sfwb4opomPXtgrs/nzN12oAZPb/bf6lxwsesh7iYl1dQmNPRomZseGHX7owMonfu3LU4
L9empG36487taQZfkwFwM38G4mFGKMnOFQdudJJdykbQFItKVQY2Pc4+zHVdErKkxmks4ky7bDft
ct3Pdrkucqm7oVYMlZLYE3rGG5+mRIfucA6hQ3CIu4yWYbSjhqp3eboRZyA9s9Aw105aQO4RS28c
85o4cuLlnTv5M+JAM4jg4C7N8PIJcooAuREIbGg+yyVWZmbskx0IxHrKdSyhWie74iQK8Q6bsx+1
gZ4U9cGi6u5c/s86I7nK8A3jnQG3y8h2JESZe80ry9xAplC709OvY3mVoYJv+9OMA4fIbrq9fLT4
tuMj9yVnZG5fQ7Ovbthk6g0CPgDuZWUgwQehLDTuStNUQrmxQiqBZER7UpAinOESN3KODGT9xO71
4APacoMokv9vso0kNN/4tqdOdeqneTREh9MwraLL6AZa00L76X56jB6jn5l0kV6kXg6U2FBjbogn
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
dG9yCi9Gb250TmFtZSAvQUFBQUFBK0RlamFWdVNhbnMtQm9sZAovRmxhZ3MgNAovQXNjZW50IDky
OC4yMjI2NgovRGVzY2VudCAtMjM1LjgzOTg0Ci9TdGVtViA5MS43OTY4NzUKL0NhcEhlaWdodCAz
NTguMzk4NDQKL0l0YWxpY0FuZ2xlIDAKL0ZvbnRCQm94IFstMTA2OS4zMzU5NCAtNDE1LjAzOTA2
IDE5NzUuMDk3NyAxMTc1LjI5Mjk3XQovRm9udEZpbGUyIDQxNCAwIFI+PgplbmRvYmoKNDE2IDAg
b2JqCjw8L1R5cGUgL0ZvbnQKL0ZvbnREZXNjcmlwdG9yIDQxNSAwIFIKL0Jhc2VGb250IC9BQUFB
QUErRGVqYVZ1U2Fucy1Cb2xkCi9TdWJ0eXBlIC9DSURGb250VHlwZTIKL0NJRFRvR0lETWFwIC9J
ZGVudGl0eQovQ0lEU3lzdGVtSW5mbyA8PC9SZWdpc3RyeSAoQWRvYmUpCi9PcmRlcmluZyAoSWRl
bnRpdHkpCi9TdXBwbGVtZW50IDA+PgovVyBbMCBbNjAwLjA5NzY2IDAgMCAzNDguMTQ0NTNdIDgg
WzEwMDEuOTUzMTMgMCAwIDQ1Ny4wMzEyNSA0NTcuMDMxMjUgMCA4MzcuODkwNjMgMzc5Ljg4Mjgx
IDQxNS4wMzkwNiAzNzkuODgyODEgMzY1LjIzNDM4XSAxOSAyNyA2OTUuODAwNzggMzQgWzU4MC4w
NzgxMyAwIDc3My45MjU3OCA3NjIuMjA3MDMgNzMzLjg4NjcyIDgzMC4wNzgxMyA2ODMuMTA1NDcg
NjgzLjEwNTQ3IDgyMC44MDA3OCAwIDM3Mi4wNzAzMSAwIDc3NC45MDIzNCA2MzcuMjA3MDMgOTk1
LjExNzE5IDgzNi45MTQwNiA4NTAuMDk3NjYgNzMyLjkxMDE2IDg1MC4wOTc2NiA3NzAuMDE5NTMg
NzIwLjIxNDg0IDY4Mi4xMjg5MSA4MTIuMDExNzIgMCAxMTAzLjAyNzM0XSA2OCBbNjc0LjgwNDY5
IDcxNS44MjAzMSA1OTIuNzczNDQgNzE1LjgyMDMxIDY3OC4yMjI2NiA0MzUuMDU4NTkgNzE1Ljgy
MDMxIDcxMS45MTQwNiAzNDIuNzczNDQgMCA2NjUuMDM5MDYgMzQyLjc3MzQ0IDEwNDEuOTkyMTkg
NzExLjkxNDA2IDY4Ny4wMTE3MiA3MTUuODIwMzEgMCA0OTMuMTY0MDYgNTk1LjIxNDg0IDQ3OC4w
MjczNCA3MTEuOTE0MDYgNjUxLjg1NTQ3IDkyMy44MjgxMyA2NDUuMDE5NTMgNjUxLjg1NTQ3IDU4
Mi4wMzEyNV0gOTcgMzIyOSA4MzcuODkwNjMgNTAzNyBbODEwLjA1ODU5IDc0MS4yMTA5NF1dCi9E
VyAwPj4KZW5kb2JqCjQxNyAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMzQ0
Pj4gc3RyZWFtCnicXZLLboMwEEX3/govm0XkB5CHhJAIBIlFHyrNBxAzUKRikHEW+fuKGZpIXYB0
hju+18yIrMxL23suPtxoKvC87W3jYB5vzgC/QtdbpjRveuNXwrcZ6omJrMyr++xhKG07sjjmXHxC
18/e3flL2oxX2DDx7hpwve34yyWrNkxUt2n6gQGs55IlCW+gZSJ7rae3egAusG1bNmB97+/bS1Y9
FV/3CbhGVpTGjA3MU23A1bYDFkspZcLjoiiKhIFt/n0/UNe1Nd+1Q3WQ8FhKLROkA1GEpE5IwQFJ
a6KCKEMKj0hBihTtkXYKaX9eKDvmCY+1VhrzrM6PHM/YZCbpXE2e8oyk1lgnsg6JyDNUVDz/ZcUi
KUNShnTmjpQhKSO6+I6UUUTFnJLrhMUqSBdSQbo0FCcp1wtQ5OXfLjvwGJy5OQfW46LgsJYx9RYe
uzSN09K1PL+97a1HCmVuZHN0cmVhbQplbmRvYmoKNCAwIG9iago8PC9UeXBlIC9Gb250Ci9TdWJ0
eXBlIC9UeXBlMAovQmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL0VuY29kaW5nIC9J
ZGVudGl0eS1ICi9EZXNjZW5kYW50Rm9udHMgWzQxNiAwIFJdCi9Ub1VuaWNvZGUgNDE3IDAgUj4+
CmVuZG9iago0MTggMCBvYmoKPDwvTGVuZ3RoMSA0NzU5MgovRmlsdGVyIC9GbGF0ZURlY29kZQov
TGVuZ3RoIDEzMTQ0Pj4gc3RyZWFtCnic7X0JeFRVtu7a05lqPDVkHiqpDIQpISFAAKWMgExqVECC
HQwQwqAIGgEh0mGQhAg0YwJihKiAGBQj0phAnCMKgW5tiN009LWVKGpHpG3aIVR23rdPJRDo7ntv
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
GP6FeHVUsmFwjC6AY9IFOMb8cEwaB0X0lFivAcDWwzHmgjJ6vqONnYUDok35azHX+1+DXoBi5oLD
tBAeZi54mLbCw/hjSBXHzAGHcRa8g7M6ztLnAsdyExwW5+kXxvsPi/eRMXCY9oJ5xAsDmQP20wa4
SVoDE2kDDBHHNEPELP8+FBDxwb/GjbLsguif/537/d+CdBCF/0/eP4gggggiiCCCCCKIIIIIIogg
gggiiCCCCCKIIIIIIogggggiiCCCCCKIIIIIIogggggiiCCCCCKIIIL49/GvvqcQRBBBBPG/CwpQ
e/0LrxP7/2m+gggiiCCCCCKIIIIIIogggggiiCCCCCKIIIIIIoh/H2wlpDIt8JIbIPV/AUT4LXoK
ZW5kc3RyZWFtCmVuZG9iago0MTkgMCBvYmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnRO
YW1lIC9CQUFBQUErRGVqYVZ1U2FucwovRmxhZ3MgNAovQXNjZW50IDkyOC4yMjI2NgovRGVzY2Vu
dCAtMjM1LjgzOTg0Ci9TdGVtViA0NS44OTg0MzgKL0NhcEhlaWdodCAzNTguMzk4NDQKL0l0YWxp
Y0FuZ2xlIDAKL0ZvbnRCQm94IFstMTAyMC41MDc4MSAtNDYyLjg5MDYzIDE3OTMuNDU3IDEyMzIu
NDIxODhdCi9Gb250RmlsZTIgNDE4IDAgUj4+CmVuZG9iago0MjAgMCBvYmoKPDwvVHlwZSAvRm9u
dAovRm9udERlc2NyaXB0b3IgNDE5IDAgUgovQmFzZUZvbnQgL0JBQUFBQStEZWphVnVTYW5zCi9T
dWJ0eXBlIC9DSURGb250VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVudGl0eQovQ0lEU3lzdGVtSW5m
byA8PC9SZWdpc3RyeSAoQWRvYmUpCi9PcmRlcmluZyAoSWRlbnRpdHkpCi9TdXBwbGVtZW50IDA+
PgovVyBbMCBbNjAwLjA5NzY2IDAgMCAzMTcuODcxMDldIDggWzk1MC4xOTUzMSA3NzkuNzg1MTYg
Mjc0LjkwMjM0IDM5MC4xMzY3MiAzOTAuMTM2NzIgMCA4MzcuODkwNjMgMzE3Ljg3MTA5IDM2MC44
Mzk4NCAzMTcuODcxMDkgMzM2LjkxNDA2XSAxOSAyNyA2MzYuMjMwNDcgMjkgWzMzNi45MTQwNiAw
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
NDg0IDYyOS44ODI4MSA2MjkuODgyODEgOTY2Ljc5Njg4XV0KL0RXIDEwMDA+PgplbmRvYmoKNDIx
IDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAzMzE+PiBzdHJlYW0KeJxdkstu
gzAQRff+Ci+bReQHIQkSQgpQJBZ9qDQfQGCgSMUg4yz4+8ozeUhdgHXsufbBg8jKvDSD4+LTTk0F
jneDaS0s09U2wC/QD4YpzduhcTfCdzPWMxNZmVfr4mAsTTexOOZcfEE/LM6u/OXUThfYMPFhW7CD
6fnLOas2TFTXef6FEYzjkiUJb6FjInur5/d6BC4wti1bMG5w6/acVc+K73UGrpEV2TRTC8tcN2Br
0wOLpZQy4XFRFEXCwLT/1o+UunTNT22xOkh4LKWWiSeVIwUnJC2JcqR9inSKkA6USxVRRHRAiohy
pCzye2qtNPrcTt7fPZ7aRwzJjHxC3Em+Iik6WqektSMtMtiRQRDezf0QapzcUWVIX7X3lSpIVcL9
4NeKVMqbFon4G/OdfbSjuVoLxmH7sQX+8gcDjz9knmaf8s8fFISk4wplbmRzdHJlYW0KZW5kb2Jq
CjUgMCBvYmoKPDwvVHlwZSAvRm9udAovU3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9CQUFBQUEr
RGVqYVZ1U2FucwovRW5jb2RpbmcgL0lkZW50aXR5LUgKL0Rlc2NlbmRhbnRGb250cyBbNDIwIDAg
Ul0KL1RvVW5pY29kZSA0MjEgMCBSPj4KZW5kb2JqCnhyZWYKMCA0MjIKMDAwMDAwMDAwMCA2NTUz
NSBmIAowMDAwMDAwMDE1IDAwMDAwIG4gCjAwMDAxODI3NjAgMDAwMDAgbiAKMDAwMDAwMDI4NyAw
MDAwMCBuIAowMDAwMjQxMzY4IDAwMDAwIG4gCjAwMDAyNTYzODcgMDAwMDAgbiAKMDAwMDAwMDY5
MiAwMDAwMCBuIAowMDAwMDAwMzI0IDAwMDAwIG4gCjAwMDAwMjMxMTEgMDAwMDAgbiAKMDAwMDE4
MzAyMyAwMDAwMCBuIAowMDAwMDMwMzM5IDAwMDAwIG4gCjAwMDAwMzA0MTYgMDAwMDAgbiAKMDAw
MDAzMDQ5NSAwMDAwMCBuIAowMDAwMTgzMjg4IDAwMDAwIG4gCjAwMDAwNDUzODcgMDAwMDAgbiAK
MDAwMDA4NzQ5OCAwMDAwMCBuIAowMDAwMTMwODU2IDAwMDAwIG4gCjAwMDAxNzI4OTggMDAwMDAg
biAKMDAwMDE4MzU5MSAwMDAwMCBuIAowMDAwMjI4MDY4IDAwMDAwIG4gCjAwMDAyMjUzMTcgMDAw
MDAgbiAKMDAwMDE4MzczNyAwMDAwMCBuIAowMDAwMTgzNjYwIDAwMDAwIG4gCjAwMDAxODM4Nzkg
MDAwMDAgbiAKMDAwMDE4MzgwMiAwMDAwMCBuIAowMDAwMTg0MDI5IDAwMDAwIG4gCjAwMDAxODM5
NTEgMDAwMDAgbiAKMDAwMDE4NTA1MSAwMDAwMCBuIAowMDAwMTg0MzIxIDAwMDAwIG4gCjAwMDAx
ODQwOTMgMDAwMDAgbiAKMDAwMDE4NDE2NSAwMDAwMCBuIAowMDAwMTg0MjQzIDAwMDAwIG4gCjAw
MDAxODQ5NDIgMDAwMDAgbiAKMDAwMDE4NDQwMiAwMDAwMCBuIAowMDAwMTg0NDc0IDAwMDAwIG4g
CjAwMDAxODQ1NTIgMDAwMDAgbiAKMDAwMDE4NDYzMCAwMDAwMCBuIAowMDAwMTg0NzA4IDAwMDAw
IG4gCjAwMDAxODQ3ODYgMDAwMDAgbiAKMDAwMDE4NDg2NCAwMDAwMCBuIAowMDAwMTg1MjQxIDAw
MDAwIG4gCjAwMDAxODUxNjMgMDAwMDAgbiAKMDAwMDE4NTMwNSAwMDAwMCBuIAowMDAwMTg1NDgy
IDAwMDAwIG4gCjAwMDAxODU0MDQgMDAwMDAgbiAKMDAwMDE5NjgwNiAwMDAwMCBuIAowMDAwMTg2
MzQxIDAwMDAwIG4gCjAwMDAxODU2MzkgMDAwMDAgbiAKMDAwMDE4NTU2MSAwMDAwMCBuIAowMDAw
MTg1ODk5IDAwMDAwIG4gCjAwMDAxODU4MjEgMDAwMDAgbiAKMDAwMDE4NjE1OSAwMDAwMCBuIAow
MDAwMTg2MDgxIDAwMDAwIG4gCjAwMDAxODY2NzQgMDAwMDAgbiAKMDAwMDE4NjUwMCAwMDAwMCBu
IAowMDAwMTg2NDIyIDAwMDAwIG4gCjAwMDAxODc0NTMgMDAwMDAgbiAKMDAwMDE4NjgxNyAwMDAw
MCBuIAowMDAwMTg2NzM5IDAwMDAwIG4gCjAwMDAxODcwNTUgMDAwMDAgbiAKMDAwMDE4Njk3NyAw
MDAwMCBuIAowMDAwMTg3MjkzIDAwMDAwIG4gCjAwMDAxODcyMTUgMDAwMDAgbiAKMDAwMDE4ODI0
OCAwMDAwMCBuIAowMDAwMTg3NjEyIDAwMDAwIG4gCjAwMDAxODc1MzQgMDAwMDAgbiAKMDAwMDE4
Nzg1MCAwMDAwMCBuIAowMDAwMTg3NzcyIDAwMDAwIG4gCjAwMDAxODgwODggMDAwMDAgbiAKMDAw
MDE4ODAxMCAwMDAwMCBuIAowMDAwMTg5MDQzIDAwMDAwIG4gCjAwMDAxODg0MDcgMDAwMDAgbiAK
MDAwMDE4ODMyOSAwMDAwMCBuIAowMDAwMTg4NjQ1IDAwMDAwIG4gCjAwMDAxODg1NjcgMDAwMDAg
biAKMDAwMDE4ODg4MyAwMDAwMCBuIAowMDAwMTg4ODA1IDAwMDAwIG4gCjAwMDAxODkzNzYgMDAw
MDAgbiAKMDAwMDE4OTIwMiAwMDAwMCBuIAowMDAwMTg5MTI0IDAwMDAwIG4gCjAwMDAxOTAxNTUg
MDAwMDAgbiAKMDAwMDE4OTUxOSAwMDAwMCBuIAowMDAwMTg5NDQxIDAwMDAwIG4gCjAwMDAxODk3
NTcgMDAwMDAgbiAKMDAwMDE4OTY3OSAwMDAwMCBuIAowMDAwMTg5OTk1IDAwMDAwIG4gCjAwMDAx
ODk5MTcgMDAwMDAgbiAKMDAwMDE5MDk1MCAwMDAwMCBuIAowMDAwMTkwMzE0IDAwMDAwIG4gCjAw
MDAxOTAyMzYgMDAwMDAgbiAKMDAwMDE5MDU1MiAwMDAwMCBuIAowMDAwMTkwNDc0IDAwMDAwIG4g
CjAwMDAxOTA3OTAgMDAwMDAgbiAKMDAwMDE5MDcxMiAwMDAwMCBuIAowMDAwMTkxNzQ3IDAwMDAw
IG4gCjAwMDAxOTExMDkgMDAwMDAgbiAKMDAwMDE5MTAzMSAwMDAwMCBuIAowMDAwMTkxMzQ3IDAw
MDAwIG4gCjAwMDAxOTEyNjkgMDAwMDAgbiAKMDAwMDE5MTU4NiAwMDAwMCBuIAowMDAwMTkxNTA3
IDAwMDAwIG4gCjAwMDAxOTIwODUgMDAwMDAgbiAKMDAwMDE5MTkwOCAwMDAwMCBuIAowMDAwMTkx
ODI4IDAwMDAwIG4gCjAwMDAxOTMxNDcgMDAwMDAgbiAKMDAwMDE5MjIzMiAwMDAwMCBuIAowMDAw
MTkyMTUyIDAwMDAwIG4gCjAwMDAxOTI0NzUgMDAwMDAgbiAKMDAwMDE5MjM5NSAwMDAwMCBuIAow
MDAwMTkyOTU4IDAwMDAwIG4gCjAwMDAxOTI2MzggMDAwMDAgbiAKMDAwMDE5MjcxOCAwMDAwMCBu
IAowMDAwMTkyNzk4IDAwMDAwIG4gCjAwMDAxOTI4NzggMDAwMDAgbiAKMDAwMDE5Mzk1OCAwMDAw
MCBuIAowMDAwMTkzMzExIDAwMDAwIG4gCjAwMDAxOTMyMzIgMDAwMDAgbiAKMDAwMDE5MzU1MyAw
MDAwMCBuIAowMDAwMTkzNDc0IDAwMDAwIG4gCjAwMDAxOTM3OTUgMDAwMDAgbiAKMDAwMDE5Mzcx
NiAwMDAwMCBuIAowMDAwMTk0NzY5IDAwMDAwIG4gCjAwMDAxOTQxMjIgMDAwMDAgbiAKMDAwMDE5
NDA0MyAwMDAwMCBuIAowMDAwMTk0MzY0IDAwMDAwIG4gCjAwMDAxOTQyODUgMDAwMDAgbiAKMDAw
MDE5NDYwNiAwMDAwMCBuIAowMDAwMTk0NTI3IDAwMDAwIG4gCjAwMDAxOTU1ODMgMDAwMDAgbiAK
MDAwMDE5NDkzNCAwMDAwMCBuIAowMDAwMTk0ODU0IDAwMDAwIG4gCjAwMDAxOTUxNzcgMDAwMDAg
biAKMDAwMDE5NTA5NyAwMDAwMCBuIAowMDAwMTk1NDIwIDAwMDAwIG4gCjAwMDAxOTUzNDAgMDAw
MDAgbiAKMDAwMDE5NTkyNSAwMDAwMCBuIAowMDAwMTk1NzQ4IDAwMDAwIG4gCjAwMDAxOTU2Njgg
MDAwMDAgbiAKMDAwMDE5NjcyMSAwMDAwMCBuIAowMDAwMTk2MDcyIDAwMDAwIG4gCjAwMDAxOTU5
OTIgMDAwMDAgbiAKMDAwMDE5NjMxNSAwMDAwMCBuIAowMDAwMTk2MjM1IDAwMDAwIG4gCjAwMDAx
OTY1NTggMDAwMDAgbiAKMDAwMDE5NjQ3OCAwMDAwMCBuIAowMDAwMTk3MTEzIDAwMDAwIG4gCjAw
MDAxOTcwMzMgMDAwMDAgbiAKMDAwMDE5NzI3NCAwMDAwMCBuIAowMDAwMTk3MTk0IDAwMDAwIG4g
CjAwMDAxOTc0MjAgMDAwMDAgbiAKMDAwMDE5NzM0MCAwMDAwMCBuIAowMDAwMTk3NDk0IDAwMDAw
IG4gCjAwMDAxOTc1NzMgMDAwMDAgbiAKMDAwMDE5NzczMiAwMDAwMCBuIAowMDAwMTk3NjUyIDAw
MDAwIG4gCjAwMDAxOTc4MDYgMDAwMDAgbiAKMDAwMDE5Nzg4NSAwMDAwMCBuIAowMDAwMTk4MDQ0
IDAwMDAwIG4gCjAwMDAxOTc5NjQgMDAwMDAgbiAKMDAwMDE5ODExOCAwMDAwMCBuIAowMDAwMTk4
MTk3IDAwMDAwIG4gCjAwMDAxOTgzNTYgMDAwMDAgbiAKMDAwMDE5ODI3NiAwMDAwMCBuIAowMDAw
MTk4NDMwIDAwMDAwIG4gCjAwMDAxOTg1MDkgMDAwMDAgbiAKMDAwMDE5ODY2OCAwMDAwMCBuIAow
MDAwMTk4NTg4IDAwMDAwIG4gCjAwMDAxOTg3NDIgMDAwMDAgbiAKMDAwMDE5ODgyMSAwMDAwMCBu
IAowMDAwMjAwMTgwIDAwMDAwIG4gCjAwMDAxOTkxMzQgMDAwMDAgbiAKMDAwMDE5ODkwMCAwMDAw
MCBuIAowMDAwMTk4OTc0IDAwMDAwIG4gCjAwMDAxOTkwNTQgMDAwMDAgbiAKMDAwMDE5OTQ1NCAw
MDAwMCBuIAowMDAwMTk5MjIwIDAwMDAwIG4gCjAwMDAxOTkyOTQgMDAwMDAgbiAKMDAwMDE5OTM3
NCAwMDAwMCBuIAowMDAwMTk5Nzc0IDAwMDAwIG4gCjAwMDAxOTk1NDAgMDAwMDAgbiAKMDAwMDE5
OTYxNCAwMDAwMCBuIAowMDAwMTk5Njk0IDAwMDAwIG4gCjAwMDAyMDAwOTQgMDAwMDAgbiAKMDAw
MDE5OTg2MCAwMDAwMCBuIAowMDAwMTk5OTM0IDAwMDAwIG4gCjAwMDAyMDAwMTQgMDAwMDAgbiAK
MDAwMDIwMDM5MSAwMDAwMCBuIAowMDAwMjAwMzExIDAwMDAwIG4gCjAwMDAyMDIxMTIgMDAwMDAg
biAKMDAwMDIwMDcwNiAwMDAwMCBuIAowMDAwMjAwNDcyIDAwMDAwIG4gCjAwMDAyMDA1NDYgMDAw
MDAgbiAKMDAwMDIwMDYyNiAwMDAwMCBuIAowMDAwMjAxMDI2IDAwMDAwIG4gCjAwMDAyMDA3OTIg
MDAwMDAgbiAKMDAwMDIwMDg2NiAwMDAwMCBuIAowMDAwMjAwOTQ2IDAwMDAwIG4gCjAwMDAyMDEz
NDYgMDAwMDAgbiAKMDAwMDIwMTExMiAwMDAwMCBuIAowMDAwMjAxMTg2IDAwMDAwIG4gCjAwMDAy
MDEyNjYgMDAwMDAgbiAKMDAwMDIwMTcwMyAwMDAwMCBuIAowMDAwMjAxNDMyIDAwMDAwIG4gCjAw
MDAyMDE1MDYgMDAwMDAgbiAKMDAwMDIwMTU4NiAwMDAwMCBuIAowMDAwMjAyMDI2IDAwMDAwIG4g
CjAwMDAyMDE3ODkgMDAwMDAgbiAKMDAwMDIwMTg2NCAwMDAwMCBuIAowMDAwMjAxOTQ1IDAwMDAw
IG4gCjAwMDAyMDIzMzIgMDAwMDAgbiAKMDAwMDIwMjI1MSAwMDAwMCBuIAowMDAwMjAyNDk1IDAw
MDAwIG4gCjAwMDAyMDI0MTQgMDAwMDAgbiAKMDAwMDIwMjg4NCAwMDAwMCBuIAowMDAwMjAyNTYx
IDAwMDAwIG4gCjAwMDAyMDI4MDEgMDAwMDAgbiAKMDAwMDIwMjYzOSAwMDAwMCBuIAowMDAwMjAy
NzIwIDAwMDAwIG4gCjAwMDAyMDMyODggMDAwMDAgbiAKMDAwMDIwMjk2NSAwMDAwMCBuIAowMDAw
MjAzMjA1IDAwMDAwIG4gCjAwMDAyMDMwNDMgMDAwMDAgbiAKMDAwMDIwMzEyNCAwMDAwMCBuIAow
MDAwMjAzNjkyIDAwMDAwIG4gCjAwMDAyMDMzNjkgMDAwMDAgbiAKMDAwMDIwMzYwOSAwMDAwMCBu
IAowMDAwMjAzNDQ3IDAwMDAwIG4gCjAwMDAyMDM1MjggMDAwMDAgbiAKMDAwMDIwMzg1NCAwMDAw
MCBuIAowMDAwMjAzNzczIDAwMDAwIG4gCjAwMDAyMDQwMDEgMDAwMDAgbiAKMDAwMDIwMzkyMCAw
MDAwMCBuIAowMDAwMjA0MTY0IDAwMDAwIG4gCjAwMDAyMDQwODMgMDAwMDAgbiAKMDAwMDIyNDMz
NCAwMDAwMCBuIAowMDAwMjA3MTcwIDAwMDAwIG4gCjAwMDAyMDQzMTEgMDAwMDAgbiAKMDAwMDIw
NDIzMCAwMDAwMCBuIAowMDAwMjA0NTc4IDAwMDAwIG4gCjAwMDAyMDQ0OTcgMDAwMDAgbiAKMDAw
MDIwNDg0NSAwMDAwMCBuIAowMDAwMjA0NzY0IDAwMDAwIG4gCjAwMDAyMDUxMTIgMDAwMDAgbiAK
MDAwMDIwNTAzMSAwMDAwMCBuIAowMDAwMjA1Mzc5IDAwMDAwIG4gCjAwMDAyMDUyOTggMDAwMDAg
biAKMDAwMDIwNTY0NiAwMDAwMCBuIAowMDAwMjA1NTY1IDAwMDAwIG4gCjAwMDAyMDU5MTMgMDAw
MDAgbiAKMDAwMDIwNTgzMiAwMDAwMCBuIAowMDAwMjA2MTgwIDAwMDAwIG4gCjAwMDAyMDYwOTkg
MDAwMDAgbiAKMDAwMDIwNjQ0NyAwMDAwMCBuIAowMDAwMjA2MzY2IDAwMDAwIG4gCjAwMDAyMDY3
MTUgMDAwMDAgbiAKMDAwMDIwNjYzNCAwMDAwMCBuIAowMDAwMjA2OTgzIDAwMDAwIG4gCjAwMDAy
MDY5MDIgMDAwMDAgbiAKMDAwMDIxMDAwNCAwMDAwMCBuIAowMDAwMjA3NDAxIDAwMDAwIG4gCjAw
MDAyMDczMjAgMDAwMDAgbiAKMDAwMDIwNzY0NSAwMDAwMCBuIAowMDAwMjA3NTY0IDAwMDAwIG4g
CjAwMDAyMDc4ODkgMDAwMDAgbiAKMDAwMDIwNzgwOCAwMDAwMCBuIAowMDAwMjA4MTMzIDAwMDAw
IG4gCjAwMDAyMDgwNTIgMDAwMDAgbiAKMDAwMDIwODM3NyAwMDAwMCBuIAowMDAwMjA4Mjk2IDAw
MDAwIG4gCjAwMDAyMDg2MjEgMDAwMDAgbiAKMDAwMDIwODU0MCAwMDAwMCBuIAowMDAwMjA4ODY1
IDAwMDAwIG4gCjAwMDAyMDg3ODQgMDAwMDAgbiAKMDAwMDIwOTEwOSAwMDAwMCBuIAowMDAwMjA5
MDI4IDAwMDAwIG4gCjAwMDAyMDkzNTMgMDAwMDAgbiAKMDAwMDIwOTI3MiAwMDAwMCBuIAowMDAw
MjA5NTk3IDAwMDAwIG4gCjAwMDAyMDk1MTYgMDAwMDAgbiAKMDAwMDIwOTg0MSAwMDAwMCBuIAow
MDAwMjA5NzYwIDAwMDAwIG4gCjAwMDAyMTI4MzggMDAwMDAgbiAKMDAwMDIxMDIzNSAwMDAwMCBu
IAowMDAwMjEwMTU0IDAwMDAwIG4gCjAwMDAyMTA0NzkgMDAwMDAgbiAKMDAwMDIxMDM5OCAwMDAw
MCBuIAowMDAwMjEwNzIzIDAwMDAwIG4gCjAwMDAyMTA2NDIgMDAwMDAgbiAKMDAwMDIxMDk2NyAw
MDAwMCBuIAowMDAwMjEwODg2IDAwMDAwIG4gCjAwMDAyMTEyMTEgMDAwMDAgbiAKMDAwMDIxMTEz
MCAwMDAwMCBuIAowMDAwMjExNDU1IDAwMDAwIG4gCjAwMDAyMTEzNzQgMDAwMDAgbiAKMDAwMDIx
MTY5OSAwMDAwMCBuIAowMDAwMjExNjE4IDAwMDAwIG4gCjAwMDAyMTE5NDMgMDAwMDAgbiAKMDAw
MDIxMTg2MiAwMDAwMCBuIAowMDAwMjEyMTg3IDAwMDAwIG4gCjAwMDAyMTIxMDYgMDAwMDAgbiAK
MDAwMDIxMjQzMSAwMDAwMCBuIAowMDAwMjEyMzUwIDAwMDAwIG4gCjAwMDAyMTI2NzUgMDAwMDAg
biAKMDAwMDIxMjU5NCAwMDAwMCBuIAowMDAwMjE1NjcyIDAwMDAwIG4gCjAwMDAyMTMwNjkgMDAw
MDAgbiAKMDAwMDIxMjk4OCAwMDAwMCBuIAowMDAwMjEzMzEzIDAwMDAwIG4gCjAwMDAyMTMyMzIg
MDAwMDAgbiAKMDAwMDIxMzU1NyAwMDAwMCBuIAowMDAwMjEzNDc2IDAwMDAwIG4gCjAwMDAyMTM4
MDEgMDAwMDAgbiAKMDAwMDIxMzcyMCAwMDAwMCBuIAowMDAwMjE0MDQ1IDAwMDAwIG4gCjAwMDAy
MTM5NjQgMDAwMDAgbiAKMDAwMDIxNDI4OSAwMDAwMCBuIAowMDAwMjE0MjA4IDAwMDAwIG4gCjAw
MDAyMTQ1MzMgMDAwMDAgbiAKMDAwMDIxNDQ1MiAwMDAwMCBuIAowMDAwMjE0Nzc3IDAwMDAwIG4g
CjAwMDAyMTQ2OTYgMDAwMDAgbiAKMDAwMDIxNTAyMSAwMDAwMCBuIAowMDAwMjE0OTQwIDAwMDAw
IG4gCjAwMDAyMTUyNjUgMDAwMDAgbiAKMDAwMDIxNTE4NCAwMDAwMCBuIAowMDAwMjE1NTA5IDAw
MDAwIG4gCjAwMDAyMTU0MjggMDAwMDAgbiAKMDAwMDIxODUwNiAwMDAwMCBuIAowMDAwMjE1OTAz
IDAwMDAwIG4gCjAwMDAyMTU4MjIgMDAwMDAgbiAKMDAwMDIxNjE0NyAwMDAwMCBuIAowMDAwMjE2
MDY2IDAwMDAwIG4gCjAwMDAyMTYzOTEgMDAwMDAgbiAKMDAwMDIxNjMxMCAwMDAwMCBuIAowMDAw
MjE2NjM1IDAwMDAwIG4gCjAwMDAyMTY1NTQgMDAwMDAgbiAKMDAwMDIxNjg3OSAwMDAwMCBuIAow
MDAwMjE2Nzk4IDAwMDAwIG4gCjAwMDAyMTcxMjMgMDAwMDAgbiAKMDAwMDIxNzA0MiAwMDAwMCBu
IAowMDAwMjE3MzY3IDAwMDAwIG4gCjAwMDAyMTcyODYgMDAwMDAgbiAKMDAwMDIxNzYxMSAwMDAw
MCBuIAowMDAwMjE3NTMwIDAwMDAwIG4gCjAwMDAyMTc4NTUgMDAwMDAgbiAKMDAwMDIxNzc3NCAw
MDAwMCBuIAowMDAwMjE4MDk5IDAwMDAwIG4gCjAwMDAyMTgwMTggMDAwMDAgbiAKMDAwMDIxODM0
MyAwMDAwMCBuIAowMDAwMjE4MjYyIDAwMDAwIG4gCjAwMDAyMjEzNDAgMDAwMDAgbiAKMDAwMDIx
ODczNyAwMDAwMCBuIAowMDAwMjE4NjU2IDAwMDAwIG4gCjAwMDAyMTg5ODEgMDAwMDAgbiAKMDAw
MDIxODkwMCAwMDAwMCBuIAowMDAwMjE5MjI1IDAwMDAwIG4gCjAwMDAyMTkxNDQgMDAwMDAgbiAK
MDAwMDIxOTQ2OSAwMDAwMCBuIAowMDAwMjE5Mzg4IDAwMDAwIG4gCjAwMDAyMTk3MTMgMDAwMDAg
biAKMDAwMDIxOTYzMiAwMDAwMCBuIAowMDAwMjE5OTU3IDAwMDAwIG4gCjAwMDAyMTk4NzYgMDAw
MDAgbiAKMDAwMDIyMDIwMSAwMDAwMCBuIAowMDAwMjIwMTIwIDAwMDAwIG4gCjAwMDAyMjA0NDUg
MDAwMDAgbiAKMDAwMDIyMDM2NCAwMDAwMCBuIAowMDAwMjIwNjg5IDAwMDAwIG4gCjAwMDAyMjA2
MDggMDAwMDAgbiAKMDAwMDIyMDkzMyAwMDAwMCBuIAowMDAwMjIwODUyIDAwMDAwIG4gCjAwMDAy
MjExNzcgMDAwMDAgbiAKMDAwMDIyMTA5NiAwMDAwMCBuIAowMDAwMjI0MTg0IDAwMDAwIG4gCjAw
MDAyMjE1NzEgMDAwMDAgbiAKMDAwMDIyMTQ5MCAwMDAwMCBuIAowMDAwMjIxODE2IDAwMDAwIG4g
CjAwMDAyMjE3MzQgMDAwMDAgbiAKMDAwMDIyMjA2MSAwMDAwMCBuIAowMDAwMjIxOTc5IDAwMDAw
IG4gCjAwMDAyMjIzMDYgMDAwMDAgbiAKMDAwMDIyMjIyNCAwMDAwMCBuIAowMDAwMjIyNTUxIDAw
MDAwIG4gCjAwMDAyMjI0NjkgMDAwMDAgbiAKMDAwMDIyMjc5NiAwMDAwMCBuIAowMDAwMjIyNzE0
IDAwMDAwIG4gCjAwMDAyMjMwNDEgMDAwMDAgbiAKMDAwMDIyMjk1OSAwMDAwMCBuIAowMDAwMjIz
Mjg2IDAwMDAwIG4gCjAwMDAyMjMyMDQgMDAwMDAgbiAKMDAwMDIyMzUzMSAwMDAwMCBuIAowMDAw
MjIzNDQ5IDAwMDAwIG4gCjAwMDAyMjM3NzYgMDAwMDAgbiAKMDAwMDIyMzY5NCAwMDAwMCBuIAow
MDAwMjI0MDIxIDAwMDAwIG4gCjAwMDAyMjM5MzkgMDAwMDAgbiAKMDAwMDIyNDU1MCAwMDAwMCBu
IAowMDAwMjI0NDY4IDAwMDAwIG4gCjAwMDAyMjQ3MTUgMDAwMDAgbiAKMDAwMDIyNDYzMyAwMDAw
MCBuIAowMDAwMjI0OTQ1IDAwMDAwIG4gCjAwMDAyMjQ3ODEgMDAwMDAgbiAKMDAwMDIyNDg2MyAw
MDAwMCBuIAowMDAwMjI1MTAzIDAwMDAwIG4gCjAwMDAyMjUwMjEgMDAwMDAgbiAKMDAwMDIyNTI1
MSAwMDAwMCBuIAowMDAwMjI1MTY5IDAwMDAwIG4gCjAwMDAyMjU3MjIgMDAwMDAgbiAKMDAwMDIy
NjEyOCAwMDAwMCBuIAowMDAwMjI2NjE4IDAwMDAwIG4gCjAwMDAyMjc1NjUgMDAwMDAgbiAKMDAw
MDIyNzY0MiAwMDAwMCBuIAowMDAwMjI4MDMxIDAwMDAwIG4gCjAwMDAyMjgxNzcgMDAwMDAgbiAK
MDAwMDIyODM3NCAwMDAwMCBuIAowMDAwMjM5ODI2IDAwMDAwIG4gCjAwMDAyNDAwNzggMDAwMDAg
biAKMDAwMDI0MDk1MiAwMDAwMCBuIAowMDAwMjQxNTE3IDAwMDAwIG4gCjAwMDAyNTQ3NTAgMDAw
MDAgbiAKMDAwMDI1NDk5NiAwMDAwMCBuIAowMDAwMjU1OTg0IDAwMDAwIG4gCnRyYWlsZXIKPDwv
U2l6ZSA0MjIKL1Jvb3QgNDEzIDAgUgovSW5mbyAxIDAgUj4+CnN0YXJ0eHJlZgoyNTY1MzEKJSVF
T0YK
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
