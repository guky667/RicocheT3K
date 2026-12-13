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
MTAwOTQ4KzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTMxMDA5NDgrMDAnMDAnKT4+CmVuZG9i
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
2BPtLQbijtSk47xBT2RzvK68AZZT5ZUX4eMy6MUzeV0qeZrpjhzXNhRNvsH5gV1Lk52r1TqVD2dv
HcWb3HjomJDHQu143AK+jYAuMHJe7vCVP+frMncacHBgAtSB3rYbRDs8FeNrcpBiggpz1OU8ponI
VJOLLU2XAggeEcxNk/7golMxac8FWYWq4lCPNChtE/mi3PdUBtzboH3xONpQ3j/mgmXBr1WRR9bf
FqbljVcVT7iFsfR2j5xI2KKNI1v8wlWDA123bSbpphr5OxJEDsur/6yiweTlK+QpwTtSmy7WImp2
/ezIsYWURm7eaHoR8kA574kqwMgzaZ73vc0mZbBk7bdY1Q7lanL9Q5qyQ3A98BUjGC11hppTxhsf
9ars+tv3p+9P3/fSxv8D5KIUWAplbmRzdHJlYW0KZW5kb2JqCjEwIDAgb2JqCjw8L0NBIDEKL2Nh
IDEKL0xDIDAKL0xKIDAKL0xXIDEKL01MIDQKL1NBIHRydWUKL0JNIC9Ob3JtYWw+PgplbmRvYmoK
MTEgMCBvYmoKPDwvQ0EgMQovY2EgMQovTEMgMAovTEogMAovTFcgMi41Ci9NTCA0Ci9TQSB0cnVl
Ci9CTSAvTm9ybWFsPj4KZW5kb2JqCjEyIDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xl
bmd0aCAxNDgxOT4+IHN0cmVhbQp4nO19ba/luI3m9/Mr/HFmgLhFUdQL0Gigq7oru8BmgUwKmM+Z
2nTPLKqzk54MMD9/QdmSKNusY53rureqcYMgqSsfWxKpF/J5KGq2mPJ/JjOZ6Xez+DM6mBOkFKcP
v9z+dgNPs7c0AeEMliYLLs3eJDehBTuTi3H69S+3f/mn6a+3v91wBqDkrM3fbX+Vr/wOjbcz2YD8
dZhgmt30z7+f1n/9+vPtm9/j9PN/3r55/8P07bff/OHt//xhMtN337354e3NTGCDnXwyk/Vc6U+3
OUaP0xyTg2lOJkX+2L7w159vP/7h7e2b93/+149/qd+F9l2DdgLDrcifzf/MZeRLmaWwlDnEUmYm
AIu7N3PZ5k0u27yZwv5NLtu+mcLmTZbC9s1ctnmTyzZvHtRpD+q0uzoR0+7NXLZ5k8vEm3MkmOYQ
o51m7wIs+tmUFfX8D1t1Y5tuMFLW+frF7S+x/TJalL+cwVCaZgAM0wyImCvfFZba//f/++uf/v7r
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
L0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCA0MTkxOD4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAAB
AAEAAP/bAEMABQMEBAQDBQQEBAUFBQYHDAgHBwcHDwsLCQwRDxISEQ8RERMWHBcTFBoVEREYIRga
HR0fHx8TFyIkIh4kHB4fHv/bAEMBBQUFBwYHDggIDh4UERQeHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHv/AABEIAWgCgAMBIgACEQEDEQH/xAAfAAABBQEB
AQEBAQAAAAAAAAAAAQIDBAUGBwgJCgv/xAC1EAACAQMDAgQDBQUEBAAAAX0BAgMABBEFEiExQQYT
UWEHInEUMoGRoQgjQrHBFVLR8CQzYnKCCQoWFxgZGiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZX
WFlaY2RlZmdoaWpzdHV2d3h5eoOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPE
xcbHyMnK0tPU1dbX2Nna4eLj5OXm5+jp6vHy8/T19vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAA
AQIDBAUGBwgJCgv/xAC1EQACAQIEBAMEBwUEBAABAncAAQIDEQQFITEGEkFRB2FxEyIygQgUQpGh
scEJIzNS8BVictEKFiQ04SXxFxgZGiYnKCkqNTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlq
c3R1dnd4eXqCg4SFhoeIiYqSk5SVlpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV
1tfY2dri4+Tl5ufo6ery8/T19vf4+fr/2gAMAwEAAhEDEQA/APjyjFFAqhBilAp2KfFBNKMxQSyD
1SMn+VMCKirX9n6h1/s+8/78N/hT10vU2GV0y+Yeogb/AApBYp0lXjpOqqBnSr4Z6Zt25/SnDRtY
zj+yb/Pp9nagDPpfwrVi8Pa/IcR6FqTH/r3apj4T8TgEnw/qOP8ArjQBiDrS1sr4V8TMpYaBqOB/
0xNEfhbxJJI8aaHfl0ALDy+QDQBjGit8+DPFYXcfDt+BjP3B0/Onw+B/F0wzH4evSPcKP5mgLHO0
CulbwF4yAyfD12B9V/xp6/D7xm0QkGgXBU8j51/xoCxy9GK1NT0DW9Mbbf6TeQe5j3D8xVAQTk8W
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
tNooqCj/2QplbmRzdHJlYW0KZW5kb2JqCjE1IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5
cGUgL0ltYWdlCi9XaWR0aCA2NDAKL0hlaWdodCAzNjAKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3
IDAgUl0KL0JpdHNQZXJDb21wb25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNm
b3JtIDAKL0xlbmd0aCA0MzE2NT4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABQME
BAQDBQQEBAUFBQYHDAgHBwcHDwsLCQwRDxISEQ8RERMWHBcTFBoVEREYIRgaHR0fHx8TFyIkIh4k
HB4fHv/bAEMBBQUFBwYHDggIDh4UERQeHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHv/AABEIAWgCgAMBIgACEQEDEQH/xAAfAAABBQEBAQEBAQAAAAAAAAAA
AQIDBAUGBwgJCgv/xAC1EAACAQMDAgQDBQUEBAAAAX0BAgMABBEFEiExQQYTUWEHInEUMoGRoQgj
QrHBFVLR8CQzYnKCCQoWFxgZGiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpz
dHV2d3h5eoOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX
2Nna4eLj5OXm5+jp6vHy8/T19vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAAAQIDBAUGBwgJCgv/
xAC1EQACAQIEBAMEBwUEBAABAncAAQIDEQQFITEGEkFRB2FxEyIygQgUQpGhscEJIzNS8BVictEK
FiQ04SXxFxgZGiYnKCkqNTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqCg4SF
hoeIiYqSk5SVlpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2dri4+Tl5ufo
6ery8/T19vf4+fr/2gAMAwEAAhEDEQA/APjyiijFWSFAFOxSqpZtqqzH0UE/ypDG4oqb7PcEZFtO
f+2Tf4UqWd2/3LO5b6Qsf6UAQUVb/s/UAM/2feY9fIb/AApV03USAf7OvOeh8huf0oAqUlaCaRqz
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
5smRlj+dFFIdhTI2OGOfrSeY/HzGiigLC+a/qaPNb+8aKKaCwnmt/eNKsr8ncfzoooEBlcfxn86B
O+MbjRRQA4TP13Ggzyf3z+dFFAC+fIf42/OgTyD+NvzoopAL58n/AD0bH1oNxL/z0aiigAFzKP8A
lo1BuJf75NFFAWEFxLx85oNxJ13t+dFFMA+0SdfMb86PtEp53n86KKAAXMuT85o+0SnqxoopAHny
Z++aTz5c/fNFFACieT++350CeT++350UUAHnyf32/Oj7RJ/fP50UUwF+0zf89D+dKLmYDiRvzoop
AH2ycDHmN+dH2ufH+sb86KKYCi7n/wCejUfbJ/8Ano1FFIBBdz95G/Oj7XOP+WrfnRRQAgu58/6x
vzp32uf/AJ6t+dFFACG6n5/eMfxpPtUx/wCWjfnRRTuAfa5/+ep/OkN3P08xqKKAD7ZP/wA9G/Ol
+2T9fMb86KKAD7bPn/Wt+dKbycYPmmiigAF9cf8APVvzpft1x/z1b86KKAD7fcf89W/Oj7fcf89m
oopgA1C5H/LZqUX9z/z2b86KKTAQ39z085qT7fdf89moopoBBfXOf9aaU3tzj/WtRRSY0hpvLjP+
tb86Rryf/nq350UUAIbyc9ZCaheRmPLE0UUCGmm0UVLArSffb602iipKP//ZCmVuZHN0cmVhbQpl
bmRvYmoKMTYgMCBvYmoKPDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRoIDY0
MAovSGVpZ2h0IDM2MAovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBv
bmVudCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDQxODQ5
Pj4gc3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMFBAQEBQUFBgcMCAcHBwcP
CwsJDBEPEhIRDxERExYcFxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e/9sAQwEFBQUHBgcOCAgO
HhQRFB4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e/8AA
EQgBaAKAAwEiAAIRAQMRAf/EAB8AAAEFAQEBAQEBAAAAAAAAAAABAgMEBQYHCAkKC//EALUQAAIB
AwMCBAMFBQQEAAABfQECAwAEEQUSITFBBhNRYQcicRQygZGhCCNCscEVUtHwJDNicoIJChYXGBka
JSYnKCkqNDU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6g4SFhoeIiYqSk5SV
lpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2drh4uPk5ebn6Onq8fLz9PX2
9/j5+v/EAB8BAAMBAQEBAQEBAQEAAAAAAAABAgMEBQYHCAkKC//EALURAAIBAgQEAwQHBQQEAAEC
dwABAgMRBAUhMQYSQVEHYXETIjKBCBRCkaGxwQkjM1LwFWJy0QoWJDThJfEXGBkaJicoKSo1Njc4
OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoKDhIWGh4iJipKTlJWWl5iZmqKjpKWm
p6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uLj5OXm5+jp6vLz9PX29/j5+v/aAAwDAQAC
EQMRAD8A+PKKKKokKMUvWlGBTASilyPUUny/3h+dK4wooyv94fnSgp/eH50wEopSyD+IfnSbk/vL
+dILCilpu5B/EPzp25T3FFgsJRS5H94Uo56ZP0BNFgEpO/SnbW/ut/3yacI5MZ8qUj12HH8qdgGU
GlyM4JwfQ8UflRYBKQCn0AZ7iiwDcd6Kdx6ik49R+dACUU6Mru2kr+dISv8AeX86AsJRRlf7w/Oj
cn94fnQAUUbkH8S/nRuj/vL+dAWCigMn99fzo3J/fX86AsFFKGVjhTuJ7Dk1ow6Frk8Qlh0XUZI+
zLbMQf0oCxm0Vp2ega5eb/sujX83lna+yE/KfQ1OnhbxM7FV8PanuHX9waQWMWitk+FfEwOD4d1T
P/XuaiPh7XkmWF9D1ISMCVX7O2SBTGZlIa1f+Ed8Qbsf2FqZJ7C2al/4RzxCAxOgaoAvXNs3FArG
TRWsPDfiPbuGgamVP/Tu1OXwz4kc7R4e1Qn/AK92oAx6UDNbEnhbxIhw3h/Uwf8Ar3NNHhvxETtT
QNTJ/wCvdqAMkikra/4RXxPjJ8Pan/4Dmkj8J+KJDhPD2pk/9cCKAMYiitefwz4jgwJtA1NP+3dj
UieEvFLxeYnh3Uip6HyTQBiUVtL4U8UMCR4d1PjrmA1Vl0XWoZRFLo2oI56Kbdsn9KAsZ9FXW0vU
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
edTjBslOTw9drTRxdNFDN9whjy1KteqcCi/vIOHWCSeLTuy7dPBmEPcKVe+6W6/YjcSF2oNNr9iE
BDb4w77dUak7OuT+htQrxPOASl9jZOy5HZ8lE122SiPoppy0/niR9cTnH9LE7lPaGiOHi+Bm15gu
0lJjl/vWmBlduKwx8ew6d15LwtnR1gNYNRKDjaHNah+dwvHxIvsVhZORr31T5IHJOQ34CulkD/cA
zQiZg7xx2sk8yT7uU9FuYdCgQB110+LuIfUJ4JQgCOVBmLtUdKwPlUBpB5093gBf1ScXBj61gxGP
oMbFDoLYa78Bg6l50p31cMxYccISuZZEsUssVwYMTgmhpc9/A86jgTA8gZykWnDhbbGRl3SgV70G
qAq02xnsULHugfpGUh58U9+5po/FmIJLI2GRCneojpTmWuqjKql5Evl0cv/ipA8dUpn37+a3FqSZ
ki6v6t/ppGsipKJxDr0FmTK4KBZgciNK/cA9at1z9wqruvXHiWWmc73yCZhT8zW26aeCl/P7xxpL
xpTE8uF4+/uPT796+tWKbfwPauyxigplbmRzdHJlYW0KZW5kb2JqCjIgMCBvYmoKPDwvVHlwZSAv
UGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9J
bWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFI+PgovWE9iamVjdCA8PC9YNiA2IDAgUj4+Ci9G
b250IDw8L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0
MS45MTk5OF0KL0NvbnRlbnRzIDggMCBSCi9TdHJ1Y3RQYXJlbnRzIDAKL1RhYnMgL1MKL1BhcmVu
dCAxOCAwIFI+PgplbmRvYmoKOSAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJv
Y1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9H
MyAzIDAgUgovRzEwIDEwIDAgUgovRzExIDExIDAgUj4+Ci9Gb250IDw8L0Y0IDQgMCBSCi9GNSA1
IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5OF0KL0NvbnRlbnRzIDEy
IDAgUgovU3RydWN0UGFyZW50cyAxCi9UYWJzIC9TCi9QYXJlbnQgMTggMCBSPj4KZW5kb2JqCjEz
IDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9J
bWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSCi9HMTAgMTAgMCBS
Pj4KL1hPYmplY3QgPDwvWDE0IDE0IDAgUgovWDE1IDE1IDAgUgovWDE2IDE2IDAgUj4+Ci9Gb250
IDw8L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45
MTk5OF0KL0NvbnRlbnRzIDE3IDAgUgovU3RydWN0UGFyZW50cyAyCi9UYWJzIC9TCi9QYXJlbnQg
MTggMCBSPj4KZW5kb2JqCjE4IDAgb2JqCjw8L1R5cGUgL1BhZ2VzCi9Db3VudCAzCi9LaWRzIFsy
IDAgUiA5IDAgUiAxMyAwIFJdPj4KZW5kb2JqCjIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyMSAwIFIKL1BnIDIgMCBSCi9LIDg+PgplbmRvYmoKMjEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDEKL1AgMjAgMCBSCi9LIDIyIDAgUj4+CmVuZG9iagoy
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjMgMCBSCi9QZyAy
IDAgUgovSyA5Pj4KZW5kb2JqCjIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMCAwIFIKL0sgMjQgMCBSPj4KZW5kb2JqCjI2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNSAwIFIKL1BnIDIgMCBSCi9LIDEwPj4KZW5kb2JqCjI1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDI2IDAgUj4+CmVu
ZG9iagoyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjggMCBSCi9QZyAy
IDAgUgovSyAxMT4+CmVuZG9iagozMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjggMCBSCi9QZyAyIDAgUgovSyAxMj4+CmVuZG9iagozMSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjggMCBSCi9QZyAyIDAgUgovSyAxMz4+CmVu
ZG9iagoyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyNyAwIFIKL0sgWzI5
IDAgUiAzMCAwIFIgMzEgMCBSXT4+CmVuZG9iagozMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9MYmwKL1AgMzIgMCBSCi9QZyAyIDAgUgovSyAxND4+CmVuZG9iagozNCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAgUgovSyAxNT4+
CmVuZG9iagozNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIg
MCBSCi9QZyAyIDAgUgovSyAxNj4+CmVuZG9iagozNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAgUgovSyAxNz4+CmVuZG9iagozNyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAgUgov
SyAxOD4+CmVuZG9iagozOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzIgMCBSCi9QZyAyIDAgUgovSyAxOT4+CmVuZG9iagozOSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAgUgovSyAyMD4+CmVuZG9iagoz
MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyNyAwIFIKL0sgWzMzIDAgUiAz
NCAwIFIgMzUgMCBSIDM2IDAgUiAzNyAwIFIgMzggMCBSIDM5IDAgUl0+PgplbmRvYmoKMjcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAyMCAwIFIKL0sgWzI4IDAgUiAzMiAwIFJd
Ci9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjQxIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MCAwIFIKL1BnIDIgMCBSCi9L
IDIxPj4KZW5kb2JqCjQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBS
Ci9LIDQxIDAgUj4+CmVuZG9iago0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1
cmUKL0FsdCAoUmljb2NoZVQzSyBwZWRhbCkKL1AgMjAgMCBSCi9QZyAyIDAgUgovSyAyMj4+CmVu
ZG9iago0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDMgMCBS
Ci9QZyAyIDAgUgovSyAyMz4+CmVuZG9iago0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9IMgovUCAyMCAwIFIKL1BnIDIgMCBSCi9LIFswIDQ0IDAgUl0+PgplbmRvYmoKNDggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ3IDAgUgovUGcgMiAwIFIKL0sg
MjQ+PgplbmRvYmoKNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgNDYgMCBS
Ci9QZyAyIDAgUgovSyBbMSA0OCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAo
bm9kZTAwMDAwMDM4KT4+CmVuZG9iago1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNDkgMCBSCi9QZyAyIDAgUgovSyAyNT4+CmVuZG9iago0OSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA0NiAwIFIKL1BnIDIgMCBSCi9LIFsyIDUwIDAgUl0K
L0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwNDApPj4KZW5kb2JqCjUy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MSAwIFIKL1BnIDIg
MCBSCi9LIDI2Pj4KZW5kb2JqCjUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9Q
IDQ2IDAgUgovUGcgMiAwIFIKL0sgWzMgNTIgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9D
b2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XQovSUQgKG5vZGUwMDAwMDA0Mik+PgplbmRvYmoKNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgNDUgMCBSCi9LIFs0NyAwIFIgNDkgMCBSIDUxIDAgUl0+PgplbmRvYmoKNTUg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU0IDAgUgovUGcgMiAw
IFIKL0sgMjc+PgplbmRvYmoKNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
NTMgMCBSCi9QZyAyIDAgUgovSyBbNCA1NSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDM+Pl0+PgplbmRvYmoKNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIK
L1AgNDUgMCBSCi9LIDU0IDAgUj4+CmVuZG9iago1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNTcgMCBSCi9QZyAyIDAgUgovSyAyOD4+CmVuZG9iago1NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1NiAwIFIKL0sgNTggMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU5IDAgUgovUGcgMiAwIFIKL0sgMjk+PgplbmRv
YmoKNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNTYgMCBSCi9LIDYwIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjYyIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2MSAwIFIKL1BnIDIgMCBSCi9L
IDMwPj4KZW5kb2JqCjYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDU2IDAg
UgovSyA2MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzU3IDAg
UiA1OSAwIFIgNjEgMCBSXT4+CmVuZG9iago2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNjQgMCBSCi9QZyAyIDAgUgovSyAzMT4+CmVuZG9iago2NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MyAwIFIKL0sgNjUgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY2IDAgUgovUGcgMiAwIFIKL0sgMzI+PgplbmRvYmoK
NjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjMgMCBSCi9LIDY3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjY5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2OCAwIFIKL1BnIDIgMCBSCi9LIDMz
Pj4KZW5kb2JqCjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDYzIDAgUgov
SyA2OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzY0IDAgUiA2
NiAwIFIgNjggMCBSXT4+CmVuZG9iago3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNzEgMCBSCi9QZyAyIDAgUgovSyAzND4+CmVuZG9iago3MSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3MCAwIFIKL0sgNzIgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDczIDAgUgovUGcgMiAwIFIKL0sgMzU+PgplbmRvYmoKNzMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzAgMCBSCi9LIDc0IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjc2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3NSAwIFIKL1BnIDIgMCBSCi9LIDM2Pj4K
ZW5kb2JqCjc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDcwIDAgUgovSyA3
NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago3MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzcxIDAgUiA3MyAw
IFIgNzUgMCBSXT4+CmVuZG9iago3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNzggMCBSCi9QZyAyIDAgUgovSyAzNz4+CmVuZG9iago3OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NyAwIFIKL1BnIDIgMCBSCi9LIFs1IDc5IDAgUl0KL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iago3NyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgNzggMCBSPj4KZW5kb2JqCjgyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4MSAwIFIKL1BnIDIgMCBS
Ci9LIDM4Pj4KZW5kb2JqCjgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDgw
IDAgUgovSyA4MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODMgMCBS
Ci9QZyAyIDAgUgovSyAzOT4+CmVuZG9iago4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA4MCAwIFIKL0sgODQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDg1IDAgUgovUGcgMiAwIFIKL0sgNDA+PgplbmRvYmoKODUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgODAgMCBSCi9LIDg2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RSCi9QIDQ1IDAgUgovSyBbODEgMCBSIDgzIDAgUiA4NSAwIFJdPj4KZW5kb2JqCjg5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4OCAwIFIKL1BnIDIgMCBSCi9L
IDQxPj4KZW5kb2JqCjg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDg3IDAg
UgovSyA4OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTAgMCBSCi9Q
ZyAyIDAgUgovSyA0Mj4+CmVuZG9iago5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA4NyAwIFIKL0sgOTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDkyIDAgUgovUGcgMiAwIFIKL0sgNDM+PgplbmRvYmoKOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDkzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RS
Ci9QIDQ1IDAgUgovSyBbODggMCBSIDkwIDAgUiA5MiAwIFJdPj4KZW5kb2JqCjk2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5NSAwIFIKL1BnIDIgMCBSCi9LIDQ0
Pj4KZW5kb2JqCjk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDk0IDAgUgov
SyA5NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago5
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTcgMCBSCi9QZyAy
IDAgUgovSyA0NT4+CmVuZG9iago5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA5NCAwIFIKL0sgOTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5
OSAwIFIKL1BnIDIgMCBSCi9LIDQ2Pj4KZW5kb2JqCjk5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDk0IDAgUgovSyAxMDAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIK
L1AgNDUgMCBSCi9LIFs5NSAwIFIgOTcgMCBSIDk5IDAgUl0+PgplbmRvYmoKMTAzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDIgMCBSCi9QZyAyIDAgUgovSyA0
Nz4+CmVuZG9iagoxMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTAxIDAg
UgovUGcgMiAwIFIKL0sgWzYgMTAzIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMz4+XT4+CmVuZG9iagoxMDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1Ag
NDUgMCBSCi9LIDEwMiAwIFI+PgplbmRvYmoKMTA2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxMDUgMCBSCi9QZyAyIDAgUgovSyA0OD4+CmVuZG9iagoxMDUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTA0IDAgUgovSyAxMDYgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTA4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDcgMCBSCi9QZyAyIDAgUgovSyA0OT4+
CmVuZG9iagoxMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTA0IDAgUgov
SyAxMDggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MTEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDkgMCBSCi9Q
ZyAyIDAgUgovSyA1MD4+CmVuZG9iagoxMTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDEwOSAwIFIKL1BnIDIgMCBSCi9LIDUxPj4KZW5kb2JqCjExMiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTA5IDAgUgovUGcgMiAwIFIKL0sg
NTI+PgplbmRvYmoKMTEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxMDkgMCBSCi9QZyAyIDAgUgovSyA1Mz4+CmVuZG9iagoxMDkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMTA0IDAgUgovSyBbMTEwIDAgUiAxMTEgMCBSIDExMiAwIFIgMTEz
IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFsxMDUgMCBSIDEw
NyAwIFIgMTA5IDAgUl0+PgplbmRvYmoKMTE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMTUgMCBSCi9QZyA5IDAgUgovSyA0Pj4KZW5kb2JqCjExNSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTQgMCBSCi9LIDExNiAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExNyAwIFIKL1BnIDkgMCBSCi9LIDU+PgplbmRv
YmoKMTE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDExNCAwIFIKL0sgMTE4
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE5IDAgUgovUGcgOSAw
IFIKL0sgNj4+CmVuZG9iagoxMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MTE0IDAgUgovSyAxMjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTE0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgov
SyBbMTE1IDAgUiAxMTcgMCBSIDExOSAwIFJdPj4KZW5kb2JqCjEyMyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTIyIDAgUgovUGcgOSAwIFIKL0sgNz4+CmVuZG9i
agoxMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTIxIDAgUgovSyAxMjMg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjQgMCBSCi9QZyA5IDAg
UgovSyA4Pj4KZW5kb2JqCjEyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAx
MjEgMCBSCi9LIDEyNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQw
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoxMjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEy
NiAwIFIKL1BnIDkgMCBSCi9LIDk+PgplbmRvYmoKMTI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDEyMSAwIFIKL0sgMTI3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
UgovUCA0NSAwIFIKL0sgWzEyMiAwIFIgMTI0IDAgUiAxMjYgMCBSXT4+CmVuZG9iagoxMzAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEyOSAwIFIKL1BnIDkgMCBS
Ci9LIDEwPj4KZW5kb2JqCjEyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAx
MjggMCBSCi9LIDEzMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoxMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEz
MSAwIFIKL1BnIDkgMCBSCi9LIDExPj4KZW5kb2JqCjEzMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEzMiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDEzMyAwIFIKL1BnIDkgMCBSCi9LIDEyPj4KZW5kb2JqCjEzMyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEzNCAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFsxMjkgMCBSIDEzMSAwIFIgMTMzIDAgUl0+
PgplbmRvYmoKMTM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
MzYgMCBSCi9QZyA5IDAgUgovSyAxMz4+CmVuZG9iagoxMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTM1IDAgUgovUGcgOSAwIFIKL0sgWzAgMTM3IDAgUl0KL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iagoxMzUgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIDEzNiAwIFI+PgplbmRvYmoKMTQwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzkgMCBSCi9QZyA5IDAgUgov
SyAxND4+CmVuZG9iagoxMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTM4
IDAgUgovSyAxNDAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMTQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDEg
MCBSCi9QZyA5IDAgUgovSyAxNT4+CmVuZG9iagoxNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMTM4IDAgUgovSyAxNDIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMTQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxNDMgMCBSCi9QZyA5IDAgUgovSyAxNj4+CmVuZG9iagoxNDMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTM4IDAgUgovSyAxNDQgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTM4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbMTM5IDAgUiAxNDEgMCBSIDE0MyAwIFJdPj4K
ZW5kb2JqCjQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDIwIDAgUgov
UGcgMiAwIFIKL0sgWzQ2IDAgUiA1MyAwIFIgNTYgMCBSIDYzIDAgUiA3MCAwIFIgNzcgMCBSIDgw
IDAgUiA4NyAwIFIgOTQgMCBSIDEwMSAwIFIgNyAxMDQgMCBSIDExNCAwIFIgMTIxIDAgUiAxMjgg
MCBSIDEzNSAwIFIgPDwvVHlwZSAvTUNSCi9QZyA5IDAgUgovTUNJRCAxPj4gMTM4IDAgUl0+Pgpl
bmRvYmoKMTQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDUg
MCBSCi9QZyA5IDAgUgovSyAxNz4+CmVuZG9iagoxNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvSDIKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyBbMiAxNDYgMCBSXT4+CmVuZG9iagoxNDgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0NyAwIFIKL1BnIDkg
MCBSCi9LIDE4Pj4KZW5kb2JqCjE0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9Q
IDIwIDAgUgovSyAxNDggMCBSPj4KZW5kb2JqCjE1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTQ5IDAgUgovUGcgOSAwIFIKL0sgMTk+PgplbmRvYmoKMTQ5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL0sgMTUwIDAg
Uj4+CmVuZG9iagoxNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIwIDAgUgovUGcgOSAwIFIKL0sgMjA+PgplbmRvYmoKMTUyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDIxPj4KZW5kb2JqCjE1
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTUzIDAgUgovUGcg
OSAwIFIKL0sgMjI+PgplbmRvYmoKMTUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyMCAwIFIKL0sgMTU0IDAgUj4+CmVuZG9iagoxNTUgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMjM+PgplbmRv
YmoKMTU2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIK
L1BnIDkgMCBSCi9LIDI0Pj4KZW5kb2JqCjE1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTU3IDAgUgovUGcgOSAwIFIKL0sgMjU+PgplbmRvYmoKMTU3IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL0sgMTU4IDAgUj4+
CmVuZG9iagoxNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIw
IDAgUgovUGcgOSAwIFIKL0sgMjY+PgplbmRvYmoKMTYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDI3Pj4KZW5kb2JqCjE2MiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTYxIDAgUgovUGcgOSAw
IFIKL0sgMjg+PgplbmRvYmoKMTYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMCAwIFIKL0sgMTYyIDAgUj4+CmVuZG9iagoxNjMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAgUgovUGcgOSAwIFIKL0sgMjk+PgplbmRvYmoK
MTY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1Bn
IDkgMCBSCi9LIDMwPj4KZW5kb2JqCjE2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTY1IDAgUgovUGcgOSAwIFIKL0sgMzE+PgplbmRvYmoKMTY1IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL0sgMTY2IDAgUj4+CmVu
ZG9iagoxNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwIDAg
UgovUGcgOSAwIFIKL0sgMzI+PgplbmRvYmoKMTY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDMzPj4KZW5kb2JqCjE3MSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTcwIDAgUgovUGcgOSAwIFIKL0sgMzQ+
PgplbmRvYmoKMTcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
NzAgMCBSCi9QZyA5IDAgUgovSyAzNT4+CmVuZG9iagoxNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3MCAwIFIKL1BnIDkgMCBSCi9LIDM2Pj4KZW5kb2JqCjE3
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNjkgMCBSCi9LIFsxNzEgMCBS
IDE3MiAwIFIgMTczIDAgUl0+PgplbmRvYmoKMTc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0xibAovUCAxNzQgMCBSCi9QZyA5IDAgUgovSyAzNz4+CmVuZG9iagoxNzYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3NCAwIFIKL1BnIDkgMCBSCi9LIDM4
Pj4KZW5kb2JqCjE3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTc0IDAgUgovUGcgOSAwIFIKL0sgMzk+PgplbmRvYmoKMTc0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0xJCi9QIDE2OSAwIFIKL0sgWzE3NSAwIFIgMTc2IDAgUiAxNzcgMCBSXT4+CmVu
ZG9iagoxNzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE3OCAwIFIKL1Bn
IDkgMCBSCi9LIDQwPj4KZW5kb2JqCjE4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTc4IDAgUgovUGcgOSAwIFIKL0sgNDE+PgplbmRvYmoKMTgxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzggMCBSCi9QZyA5IDAgUgovSyA0
Mj4+CmVuZG9iagoxNzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTY5IDAg
UgovSyBbMTc5IDAgUiAxODAgMCBSIDE4MSAwIFJdPj4KZW5kb2JqCjE4MyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTgyIDAgUgovUGcgOSAwIFIKL0sgNDM+PgplbmRvYmoK
MTg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODIgMCBSCi9Q
ZyA5IDAgUgovSyA0ND4+CmVuZG9iagoxODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDE4MiAwIFIKL1BnIDkgMCBSCi9LIDQ1Pj4KZW5kb2JqCjE4MiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNjkgMCBSCi9LIFsxODMgMCBSIDE4NCAwIFIg
MTg1IDAgUl0+PgplbmRvYmoKMTY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1Ag
MjAgMCBSCi9LIFsxNzAgMCBSIDE3NCAwIFIgMTc4IDAgUiAxODIgMCBSXQovQSBbPDwvTyAvTGlz
dAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iagoxODcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4NiAwIFIKL1BnIDkgMCBSCi9LIDQ2Pj4KZW5kb2Jq
CjE4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMCAwIFIKL1BnIDkgMCBS
Ci9LIFszIDE4NyAwIFJdPj4KZW5kb2JqCjE5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MYmwKL1AgMTg5IDAgUgovUGcgOSAwIFIKL0sgNDc+PgplbmRvYmoKMTkxIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODkgMCBSCi9QZyA5IDAgUgovSyA0OD4+
CmVuZG9iagoxOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4
OSAwIFIKL1BnIDkgMCBSCi9LIDQ5Pj4KZW5kb2JqCjE4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MSQovUCAxODggMCBSCi9LIFsxOTAgMCBSIDE5MSAwIFIgMTkyIDAgUl0+PgplbmRv
YmoKMTk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxOTMgMCBSCi9QZyA5
IDAgUgovSyA1MD4+CmVuZG9iagoxOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDE5MyAwIFIKL1BnIDkgMCBSCi9LIDUxPj4KZW5kb2JqCjE5NiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkzIDAgUgovUGcgOSAwIFIKL0sgNTI+
PgplbmRvYmoKMTkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE4OCAwIFIK
L0sgWzE5NCAwIFIgMTk1IDAgUiAxOTYgMCBSXT4+CmVuZG9iagoxOTggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTGJsCi9QIDE5NyAwIFIKL1BnIDkgMCBSCi9LIDUzPj4KZW5kb2JqCjE5
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTk3IDAgUgovUGcg
OSAwIFIKL0sgNTQ+PgplbmRvYmoKMjAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxOTcgMCBSCi9QZyA5IDAgUgovSyA1NT4+CmVuZG9iagoxOTcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTg4IDAgUgovSyBbMTk4IDAgUiAxOTkgMCBSIDIw
MCAwIFJdPj4KZW5kb2JqCjIwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1Ag
MjAxIDAgUgovUGcgOSAwIFIKL0sgNTY+PgplbmRvYmoKMjAzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDEgMCBSCi9QZyA5IDAgUgovSyA1Nz4+CmVuZG9iagoy
MDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwMSAwIFIKL1Bn
IDkgMCBSCi9LIFs1OCA8PC9UeXBlIC9NQ1IKL1BnIDEzIDAgUgovTUNJRCAxNT4+XT4+CmVuZG9i
agoyMDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTg4IDAgUgovSyBbMjAy
IDAgUiAyMDMgMCBSIDIwNCAwIFJdPj4KZW5kb2JqCjIwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MYmwKL1AgMjA1IDAgUgovUGcgMTMgMCBSCi9LIDE2Pj4KZW5kb2JqCjIwNyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjA1IDAgUgovUGcgMTMgMCBS
Ci9LIDE3Pj4KZW5kb2JqCjIwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjA1IDAgUgovUGcgMTMgMCBSCi9LIDE4Pj4KZW5kb2JqCjIwNSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxODggMCBSCi9LIFsyMDYgMCBSIDIwNyAwIFIgMjA4IDAg
Ul0+PgplbmRvYmoKMTg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1AgMjAgMCBS
Ci9LIFsxODkgMCBSIDE5MyAwIFIgMTk3IDAgUiAyMDEgMCBSIDIwNSAwIFJdCi9BIFs8PC9PIC9M
aXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjIxMCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjA5IDAgUgovUGcgMTMgMCBSCi9LIDE5Pj4KZW5k
b2JqCjIwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMCAwIFIKL1BnIDEz
IDAgUgovSyBbMCAyMTAgMCBSXT4+CmVuZG9iagoyMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIxMSAwIFIKL1BnIDEzIDAgUgovSyAyMD4+CmVuZG9iagoyMTEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMjEyIDAgUj4+CmVu
ZG9iagoyMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIxMyAwIFIK
L1BnIDEzIDAgUgovSyAyMT4+CmVuZG9iagoyMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDIxNSAwIFIKL1BnIDEzIDAgUgovSyAyMj4+CmVuZG9iagoyMTcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxNSAwIFIKL1BnIDEzIDAg
UgovSyAyMz4+CmVuZG9iagoyMTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlv
bgovUCAyMTMgMCBSCi9LIFsyMTYgMCBSIDIxNyAwIFJdPj4KZW5kb2JqCjIxMyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjAgMCBSCi9LIFsyMTQgMCBSIDIxNSAwIFJd
Pj4KZW5kb2JqCjIxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjE4
IDAgUgovUGcgMTMgMCBSCi9LIDI0Pj4KZW5kb2JqCjIyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIwIDAgUgovUGcgMTMgMCBSCi9LIDI1Pj4KZW5kb2JqCjIy
MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIwIDAgUgovUGcg
MTMgMCBSCi9LIDI2Pj4KZW5kb2JqCjIyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9D
YXB0aW9uCi9QIDIxOCAwIFIKL0sgWzIyMSAwIFIgMjIyIDAgUl0+PgplbmRvYmoKMjE4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyMCAwIFIKL0sgWzIxOSAwIFIgMjIw
IDAgUl0+PgplbmRvYmoKMjI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQov
UCAyMjMgMCBSCi9QZyAxMyAwIFIKL0sgMjc+PgplbmRvYmoKMjI2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjUgMCBSCi9QZyAxMyAwIFIKL0sgMjg+PgplbmRv
YmoKMjI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjUgMCBS
Ci9QZyAxMyAwIFIKL0sgMjk+PgplbmRvYmoKMjI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0NhcHRpb24KL1AgMjIzIDAgUgovSyBbMjI2IDAgUiAyMjcgMCBSXT4+CmVuZG9iagoyMjMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIwIDAgUgovSyBbMjI0IDAg
UiAyMjUgMCBSXT4+CmVuZG9iagoyMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIyOCAwIFIKL1BnIDEzIDAgUgovSyAzMD4+CmVuZG9iagoyMjggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMjI5IDAgUj4+CmVuZG9iagoyMzEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzMCAwIFIKL1BnIDEz
IDAgUgovSyAzMT4+CmVuZG9iagoyMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIK
L1AgMjAgMCBSCi9QZyAxMyAwIFIKL0sgWzEgMjMxIDAgUl0+PgplbmRvYmoKMjMzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzIgMCBSCi9QZyAxMyAwIFIKL0sg
MzI+PgplbmRvYmoKMjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBS
Ci9LIDIzMyAwIFI+PgplbmRvYmoKMjM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyMzYgMCBSCi9QZyAxMyAwIFIKL0sgMzM+PgplbmRvYmoKMjM2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbMiAyMzcg
MCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4MSk+PgplbmRv
YmoKMjM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzggMCBS
Ci9QZyAxMyAwIFIKL0sgMzQ+PgplbmRvYmoKMjM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbMyAyMzkgMCBSXQovQSBbPDwvTyAvVGFi
bGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4Myk+PgplbmRvYmoKMjQxIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDAgMCBSCi9QZyAxMyAwIFIKL0sgMzU+
PgplbmRvYmoKMjQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAwIFIK
L1BnIDEzIDAgUgovSyBbNCAyNDEgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQg
KG5vZGUwMDAwMDI4NSk+PgplbmRvYmoKMjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyNDIgMCBSCi9QZyAxMyAwIFIKL0sgMzY+PgplbmRvYmoKMjQyIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbNSAy
NDMgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4Nyk+Pgpl
bmRvYmoKMjQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDQg
MCBSCi9QZyAxMyAwIFIKL0sgMzc+PgplbmRvYmoKMjQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbNiAyNDUgMCBSXQovQSBbPDwvTyAv
VGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4OSk+PgplbmRvYmoKMjQ3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDYgMCBSCi9QZyAxMyAwIFIKL0sg
Mzg+PgplbmRvYmoKMjQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAw
IFIKL1BnIDEzIDAgUgovSyBbNyAyNDcgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1
bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQov
SUQgKG5vZGUwMDAwMDI5MSk+PgplbmRvYmoKMjQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyNDggMCBSCi9QZyAxMyAwIFIKL0sgMzk+PgplbmRvYmoKMjQ4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBb
OCAyNDkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI5Myk+
PgplbmRvYmoKMjUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
NTAgMCBSCi9QZyAxMyAwIFIKL0sgNDA+PgplbmRvYmoKMjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbOSAyNTEgMCBSXQovQSBbPDwv
TyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI5NSk+PgplbmRvYmoKMjUzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTIgMCBSCi9QZyAxMyAwIFIK
L0sgNDE+PgplbmRvYmoKMjUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIz
NSAwIFIKL1BnIDEzIDAgUgovSyBbMTAgMjUzIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAv
Q29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0KL0lEIChub2RlMDAwMDAyOTcpPj4KZW5kb2JqCjI1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjU0IDAgUgovUGcgMTMgMCBSCi9LIDQyPj4KZW5kb2JqCjI1
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyMzUgMCBSCi9QZyAxMyAwIFIK
L0sgWzExIDI1NSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAw
Mjk5KT4+CmVuZG9iagoyNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDI1NiAwIFIKL1BnIDEzIDAgUgovSyA0Mz4+CmVuZG9iagoyNTYgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEgKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIFsxMiAyNTcgMCBSXQov
QSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDMwMSk+PgplbmRvYmoKMjM1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIzNCAwIFIKL0sgWzIzNiAwIFIg
MjM4IDAgUiAyNDAgMCBSIDI0MiAwIFIgMjQ0IDAgUiAyNDYgMCBSIDI0OCAwIFIgMjUwIDAgUiAy
NTIgMCBSIDI1NCAwIFIgMjU2IDAgUl0+PgplbmRvYmoKMjYwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTkgMCBSCi9QZyAxMyAwIFIKL0sgNDQ+PgplbmRvYmoK
MjU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OCAwIFIKL0sgMjYwIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODEpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2MiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjYxIDAgUgovUGcgMTMgMCBS
Ci9LIDQ1Pj4KZW5kb2JqCjI2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
NTggMCBSCi9LIDI2MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgz
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoyNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2
MyAwIFIKL1BnIDEzIDAgUgovSyA0Nj4+CmVuZG9iagoyNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjU4IDAgUgovSyAyNjQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI4NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyNjUgMCBSCi9QZyAxMyAwIFIKL0sgNDc+PgplbmRvYmoKMjY1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OCAwIFIKL0sgMjY2IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjY3IDAgUgovUGcgMTMgMCBSCi9LIDQ4Pj4K
ZW5kb2JqCjI2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTggMCBSCi9L
IDI2OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg5KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoy
NzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2OSAwIFIKL1Bn
IDEzIDAgUgovSyA0OT4+CmVuZG9iagoyNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMjU4IDAgUgovSyAyNzAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI5MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMjcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyNzEgMCBSCi9QZyAxMyAwIFIKL0sgNTA+PgplbmRvYmoKMjcxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OCAwIFIKL0sgMjcyIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyOTMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjczIDAgUgovUGcgMTMgMCBSCi9LIDUxPj4KZW5kb2JqCjI3
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTggMCBSCi9LIDI3NCAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk1KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3NSAwIFIKL1BnIDEzIDAgUgov
SyA1Mj4+CmVuZG9iagoyNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU4
IDAgUgovSyAyNzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5Nyld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMjc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzcg
MCBSCi9QZyAxMyAwIFIKL0sgNTM+PgplbmRvYmoKMjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDI1OCAwIFIKL0sgMjc4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAyOTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjc5IDAgUgovUGcgMTMgMCBSCi9LIDU0Pj4KZW5kb2JqCjI3OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTggMCBSCi9LIDI4MCAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzAxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNTggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgMjM0IDAgUgovSyBbMjU5IDAgUiAyNjEgMCBSIDI2MyAwIFIg
MjY1IDAgUiAyNjcgMCBSIDI2OSAwIFIgMjcxIDAgUiAyNzMgMCBSIDI3NSAwIFIgMjc3IDAgUiAy
NzkgMCBSXT4+CmVuZG9iagoyODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI4MiAwIFIKL1BnIDEzIDAgUgovSyA1NT4+CmVuZG9iagoyODIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgxIDAgUgovSyAyODMgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjg1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyODQgMCBSCi9QZyAxMyAwIFIKL0sgNTY+PgplbmRvYmoK
Mjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MSAwIFIKL0sgMjg1IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODMpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjg2IDAgUgovUGcgMTMgMCBS
Ci9LIDU3Pj4KZW5kb2JqCjI4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
ODEgMCBSCi9LIDI4NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg1
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoyODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4
OCAwIFIKL1BnIDEzIDAgUgovSyA1OD4+CmVuZG9iagoyODggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjgxIDAgUgovSyAyODkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI4NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyOTAgMCBSCi9QZyAxMyAwIFIKL0sgNTk+PgplbmRvYmoKMjkwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MSAwIFIKL0sgMjkxIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5MyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkyIDAgUgovUGcgMTMgMCBSCi9LIDYwPj4K
ZW5kb2JqCjI5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODEgMCBSCi9L
IDI5MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkxKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoy
OTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5NCAwIFIKL1Bn
IDEzIDAgUgovSyA2MT4+CmVuZG9iagoyOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMjgxIDAgUgovSyAyOTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI5MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyOTYgMCBSCi9QZyAxMyAwIFIKL0sgNjI+PgplbmRvYmoKMjk2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MSAwIFIKL0sgMjk3IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyOTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk4IDAgUgovUGcgMTMgMCBSCi9LIDYzPj4KZW5kb2JqCjI5
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODEgMCBSCi9LIDI5OSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwMCAwIFIKL1BnIDEzIDAgUgov
SyA2ND4+CmVuZG9iagozMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgx
IDAgUgovSyAzMDEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5OSld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMzAzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDIg
MCBSCi9QZyAxMyAwIFIKL0sgNjU+PgplbmRvYmoKMzAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDI4MSAwIFIKL0sgMzAzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAzMDEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
UgovUCAyMzQgMCBSCi9LIFsyODIgMCBSIDI4NCAwIFIgMjg2IDAgUiAyODggMCBSIDI5MCAwIFIg
MjkyIDAgUiAyOTQgMCBSIDI5NiAwIFIgMjk4IDAgUiAzMDAgMCBSIDMwMiAwIFJdPj4KZW5kb2Jq
CjMwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA1IDAgUgov
UGcgMTMgMCBSCi9LIDY2Pj4KZW5kb2JqCjMwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAzMDQgMCBSCi9LIDMwNiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjgxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagozMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDMwNyAwIFIKL1BnIDEzIDAgUgovSyA2Nz4+CmVuZG9iagozMDcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzA0IDAgUgovSyAzMDggMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzEwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDkgMCBSCi9QZyAxMyAwIFIKL0sgNjg+PgplbmRvYmoK
MzA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwNCAwIFIKL0sgMzEwIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODUpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxMiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzExIDAgUgovUGcgMTMgMCBS
Ci9LIDY5Pj4KZW5kb2JqCjMxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAz
MDQgMCBSCi9LIDMxMiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg3
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMx
MyAwIFIKL1BnIDEzIDAgUgovSyA3MD4+CmVuZG9iagozMTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMzA0IDAgUgovSyAzMTQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI4OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzMTUgMCBSCi9QZyAxMyAwIFIKL0sgNzE+PgplbmRvYmoKMzE1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwNCAwIFIKL0sgMzE2IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxOCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzE3IDAgUgovUGcgMTMgMCBSCi9LIDcyPj4K
ZW5kb2JqCjMxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDQgMCBSCi9L
IDMxOCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkzKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoz
MjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxOSAwIFIKL1Bn
IDEzIDAgUgovSyA3Mz4+CmVuZG9iagozMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMzA0IDAgUgovSyAzMjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI5NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMzIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzMjEgMCBSCi9QZyAxMyAwIFIKL0sgNzQ+PgplbmRvYmoKMzIxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwNCAwIFIKL0sgMzIyIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyOTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIzIDAgUgovUGcgMTMgMCBSCi9LIDc1Pj4KZW5kb2JqCjMy
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDQgMCBSCi9LIDMyNCAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk5KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNSAwIFIKL1BnIDEzIDAgUgov
SyA3Nj4+CmVuZG9iagozMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzA0
IDAgUgovSyAzMjYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwMSld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMzA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIzNCAwIFIKL0sg
WzMwNSAwIFIgMzA3IDAgUiAzMDkgMCBSIDMxMSAwIFIgMzEzIDAgUiAzMTUgMCBSIDMxNyAwIFIg
MzE5IDAgUiAzMjEgMCBSIDMyMyAwIFIgMzI1IDAgUl0+PgplbmRvYmoKMzI5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjggMCBSCi9QZyAxMyAwIFIKL0sgNzc+
PgplbmRvYmoKMzI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIK
L0sgMzI5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODEpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjMzMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzMwIDAgUgov
UGcgMTMgMCBSCi9LIDc4Pj4KZW5kb2JqCjMzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAzMjcgMCBSCi9LIDMzMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjgzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagozMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDMzMiAwIFIKL1BnIDEzIDAgUgovSyA3OT4+CmVuZG9iagozMzIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzI3IDAgUgovSyAzMzMgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzM1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzQgMCBSCi9QZyAxMyAwIFIKL0sgODA+PgplbmRvYmoK
MzM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzM1IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODcpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzNyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzM2IDAgUgovUGcgMTMgMCBS
Ci9LIDgxPj4KZW5kb2JqCjMzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAz
MjcgMCBSCi9LIDMzNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg5
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMz
OCAwIFIKL1BnIDEzIDAgUgovSyA4Mj4+CmVuZG9iagozMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMzI3IDAgUgovSyAzMzkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI5MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzNDAgMCBSCi9QZyAxMyAwIFIKL0sgODM+PgplbmRvYmoKMzQwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzQxIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0MyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQyIDAgUgovUGcgMTMgMCBSCi9LIDg0Pj4K
ZW5kb2JqCjM0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjcgMCBSCi9L
IDM0MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk1KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoz
NDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0NCAwIFIKL1Bn
IDEzIDAgUgovSyA4NT4+CmVuZG9iagozNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMzI3IDAgUgovSyAzNDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI5NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMzQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzNDYgMCBSCi9QZyAxMyAwIFIKL0sgODY+PgplbmRvYmoKMzQ2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzQ3IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyOTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQ4IDAgUgovUGcgMTMgMCBSCi9LIDg3Pj4KZW5kb2JqCjM0
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjcgMCBSCi9LIDM0OSAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzAxKV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjM0IDAgUgovSyBbMzI4IDAgUiAzMzAgMCBS
IDMzMiAwIFIgMzM0IDAgUiAzMzYgMCBSIDMzOCAwIFIgMzQwIDAgUiAzNDIgMCBSIDM0NCAwIFIg
MzQ2IDAgUiAzNDggMCBSXT4+CmVuZG9iagozNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM1MSAwIFIKL1BnIDEzIDAgUgovSyA4OD4+CmVuZG9iagozNTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzUwIDAgUgovSyAzNTIgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4MSldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzU0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTMgMCBSCi9QZyAxMyAwIFIKL0sgODk+
PgplbmRvYmoKMzUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIK
L0sgMzU0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODMpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjM1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU1IDAgUgov
UGcgMTMgMCBSCi9LIDkwPj4KZW5kb2JqCjM1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAzNTAgMCBSCi9LIDM1NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMjg1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagozNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDM1NyAwIFIKL1BnIDEzIDAgUgovSyA5MT4+CmVuZG9iagozNTcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzUwIDAgUgovSyAzNTggMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzYwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTkgMCBSCi9QZyAxMyAwIFIKL0sgOTI+PgplbmRvYmoK
MzU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIKL0sgMzYwIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODkpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM2MiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzYxIDAgUgovUGcgMTMgMCBS
Ci9LIDkzPj4KZW5kb2JqCjM2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAz
NTAgMCBSCi9LIDM2MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkx
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2
MyAwIFIKL1BnIDEzIDAgUgovSyA5ND4+CmVuZG9iagozNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMzUwIDAgUgovSyAzNjQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI5MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzNjUgMCBSCi9QZyAxMyAwIFIKL0sgOTU+PgplbmRvYmoKMzY1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIKL0sgMzY2IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM2OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY3IDAgUgovUGcgMTMgMCBSCi9LIDk2Pj4K
ZW5kb2JqCjM2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNTAgMCBSCi9L
IDM2OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoz
NzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2OSAwIFIKL1Bn
IDEzIDAgUgovSyA5Nz4+CmVuZG9iagozNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMzUwIDAgUgovSyAzNzAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI5OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMzcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzNzEgMCBSCi9QZyAxMyAwIFIKL0sgOTg+PgplbmRvYmoKMzcxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIKL0sgMzcyIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAzMDEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9UUgovUCAyMzQgMCBSCi9LIFszNTEgMCBSIDM1MyAwIFIgMzU1IDAgUiAzNTcgMCBS
IDM1OSAwIFIgMzYxIDAgUiAzNjMgMCBSIDM2NSAwIFIgMzY3IDAgUiAzNjkgMCBSIDM3MSAwIFJd
Pj4KZW5kb2JqCjM3NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
Mzc0IDAgUgovUGcgMTMgMCBSCi9LIDk5Pj4KZW5kb2JqCjM3NCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAzNzMgMCBSCi9LIDM3NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMjgxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM3NiAwIFIKL1BnIDEzIDAgUgovSyAxMDA+PgplbmRvYmoKMzc2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sgMzc3IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODMpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM3OSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzc4IDAgUgovUGcgMTMgMCBSCi9LIDEw
MT4+CmVuZG9iagozNzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzczIDAg
UgovSyAzNzkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI4NSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzODAgMCBS
Ci9QZyAxMyAwIFIKL0sgMTAyPj4KZW5kb2JqCjM4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAzNzMgMCBSCi9LIDM4MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMjg3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagozODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDM4MiAwIFIKL1BnIDEzIDAgUgovSyAxMDM+PgplbmRvYmoKMzgyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sgMzgzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM4NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzg0IDAgUgovUGcgMTMgMCBSCi9LIDEwND4+CmVu
ZG9iagozODQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzczIDAgUgovSyAz
ODUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5MSldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzg3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzODYgMCBSCi9QZyAx
MyAwIFIKL0sgMTA1Pj4KZW5kb2JqCjM4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzNzMgMCBSCi9LIDM4NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMjkzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM4OCAwIFIKL1BnIDEzIDAgUgovSyAxMDY+PgplbmRvYmoKMzg4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sgMzg5IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAyOTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzkwIDAgUgovUGcgMTMgMCBSCi9LIDEwNz4+CmVuZG9iagoz
OTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzczIDAgUgovSyAzOTEgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5NyldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzkzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzOTIgMCBSCi9QZyAxMyAwIFIK
L0sgMTA4Pj4KZW5kb2JqCjM5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAz
NzMgMCBSCi9LIDM5MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk5
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5
NCAwIFIKL1BnIDEzIDAgUgovSyAxMDk+PgplbmRvYmoKMzk0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sgMzk1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAzMDEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9UUgovUCAyMzQgMCBSCi9LIFszNzQgMCBSIDM3NiAwIFIgMzc4IDAgUiAzODAgMCBSIDM4MiAw
IFIgMzg0IDAgUiAzODYgMCBSIDM4OCAwIFIgMzkwIDAgUiAzOTIgMCBSIDM5NCAwIFJdPj4KZW5k
b2JqCjIzNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQovUCAyMCAwIFIKL1Bn
IDEzIDAgUgovSyBbMjM1IDAgUiAxMyAyNTggMCBSIDI4MSAwIFIgMzA0IDAgUiAzMjcgMCBSIDM1
MCAwIFIgMzczIDAgUl0+PgplbmRvYmoKMzk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzOTYgMCBSCi9QZyAxMyAwIFIKL0sgMTEwPj4KZW5kb2JqCjM5NiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMCAwIFIKL1BnIDEzIDAgUgovSyBbMTQg
Mzk3IDAgUl0+PgplbmRvYmoKMzk5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAzOTggMCBSCi9QZyAxMyAwIFIKL0sgMTExPj4KZW5kb2JqCjM5OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIwIDAgUgovSyAzOTkgMCBSPj4KZW5kb2JqCjQwMSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDAwIDAgUgovUGcgMTMg
MCBSCi9LIDExMj4+CmVuZG9iago0MDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDQwMCAwIFIKL1BnIDEzIDAgUgovSyAxMTM+PgplbmRvYmoKNDAwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIFs0MDEgMCBSIDQwMiAwIFJdPj4K
ZW5kb2JqCjQwNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDAz
IDAgUgovUGcgMTMgMCBSCi9LIDExND4+CmVuZG9iago0MDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgNDA0IDAgUj4+CmVuZG9iago0MDYgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwNSAwIFIKL1BnIDEzIDAgUgovSyAxMTU+
PgplbmRvYmoKNDA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9L
IDQwNiAwIFI+PgplbmRvYmoKMjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRG9jdW1l
bnQKL0xhbmcgKGVuKQovUCAxOSAwIFIKL0sgWzIxIDAgUiAyMyAwIFIgMjUgMCBSIDI3IDAgUiA0
MCAwIFIgNDIgMCBSIDQzIDAgUiA0NSAwIFIgMTQ1IDAgUiAxNDcgMCBSIDE0OSAwIFIgMTUxIDAg
UiAxNTIgMCBSIDE1MyAwIFIgMTU1IDAgUiAxNTYgMCBSIDE1NyAwIFIgMTU5IDAgUiAxNjAgMCBS
IDE2MSAwIFIgMTYzIDAgUiAxNjQgMCBSIDE2NSAwIFIgMTY3IDAgUiAxNjggMCBSIDE2OSAwIFIg
MTg2IDAgUiAxODggMCBSIDIwOSAwIFIgMjExIDAgUiAyMTMgMCBSIDIxOCAwIFIgMjIzIDAgUiAy
MjggMCBSIDIzMCAwIFIgMjMyIDAgUiAyMzQgMCBSIDM5NiAwIFIgMzk4IDAgUiA0MDAgMCBSIDQw
MyAwIFIgNDA1IDAgUl0+PgplbmRvYmoKNDA3IDAgb2JqCls0MyAwIFIgNDcgMCBSIDQ5IDAgUiA1
MSAwIFIgNTQgMCBSIDc4IDAgUiAxMDIgMCBSIDQ1IDAgUiAyMiAwIFIgMjQgMCBSIDI2IDAgUiAy
OSAwIFIgMzAgMCBSIDMxIDAgUiAzMyAwIFIgMzQgMCBSIDM1IDAgUiAzNiAwIFIgMzcgMCBSIDM4
IDAgUiAzOSAwIFIgNDEgMCBSIDQyIDAgUiA0NCAwIFIgNDggMCBSIDUwIDAgUiA1MiAwIFIgNTUg
MCBSIDU4IDAgUiA2MCAwIFIgNjIgMCBSIDY1IDAgUiA2NyAwIFIgNjkgMCBSIDcyIDAgUiA3NCAw
IFIgNzYgMCBSIDc5IDAgUiA4MiAwIFIgODQgMCBSIDg2IDAgUiA4OSAwIFIgOTEgMCBSIDkzIDAg
UiA5NiAwIFIgOTggMCBSIDEwMCAwIFIgMTAzIDAgUiAxMDYgMCBSIDEwOCAwIFIgMTEwIDAgUiAx
MTEgMCBSIDExMiAwIFIgMTEzIDAgUl0KZW5kb2JqCjQwOCAwIG9iagpbMTM2IDAgUiA0NSAwIFIg
MTQ1IDAgUiAxODYgMCBSIDExNiAwIFIgMTE4IDAgUiAxMjAgMCBSIDEyMyAwIFIgMTI1IDAgUiAx
MjcgMCBSIDEzMCAwIFIgMTMyIDAgUiAxMzQgMCBSIDEzNyAwIFIgMTQwIDAgUiAxNDIgMCBSIDE0
NCAwIFIgMTQ2IDAgUiAxNDggMCBSIDE1MCAwIFIgMTUxIDAgUiAxNTIgMCBSIDE1NCAwIFIgMTU1
IDAgUiAxNTYgMCBSIDE1OCAwIFIgMTU5IDAgUiAxNjAgMCBSIDE2MiAwIFIgMTYzIDAgUiAxNjQg
MCBSIDE2NiAwIFIgMTY3IDAgUiAxNjggMCBSIDE3MSAwIFIgMTcyIDAgUiAxNzMgMCBSIDE3NSAw
IFIgMTc2IDAgUiAxNzcgMCBSIDE3OSAwIFIgMTgwIDAgUiAxODEgMCBSIDE4MyAwIFIgMTg0IDAg
UiAxODUgMCBSIDE4NyAwIFIgMTkwIDAgUiAxOTEgMCBSIDE5MiAwIFIgMTk0IDAgUiAxOTUgMCBS
IDE5NiAwIFIgMTk4IDAgUiAxOTkgMCBSIDIwMCAwIFIgMjAyIDAgUiAyMDMgMCBSIDIwNCAwIFJd
CmVuZG9iago0MDkgMCBvYmoKWzIwOSAwIFIgMjMwIDAgUiAyMzYgMCBSIDIzOCAwIFIgMjQwIDAg
UiAyNDIgMCBSIDI0NCAwIFIgMjQ2IDAgUiAyNDggMCBSIDI1MCAwIFIgMjUyIDAgUiAyNTQgMCBS
IDI1NiAwIFIgMjM0IDAgUiAzOTYgMCBSIDIwNCAwIFIgMjA2IDAgUiAyMDcgMCBSIDIwOCAwIFIg
MjEwIDAgUiAyMTIgMCBSIDIxNCAwIFIgMjE2IDAgUiAyMTcgMCBSIDIxOSAwIFIgMjIxIDAgUiAy
MjIgMCBSIDIyNCAwIFIgMjI2IDAgUiAyMjcgMCBSIDIyOSAwIFIgMjMxIDAgUiAyMzMgMCBSIDIz
NyAwIFIgMjM5IDAgUiAyNDEgMCBSIDI0MyAwIFIgMjQ1IDAgUiAyNDcgMCBSIDI0OSAwIFIgMjUx
IDAgUiAyNTMgMCBSIDI1NSAwIFIgMjU3IDAgUiAyNjAgMCBSIDI2MiAwIFIgMjY0IDAgUiAyNjYg
MCBSIDI2OCAwIFIgMjcwIDAgUiAyNzIgMCBSIDI3NCAwIFIgMjc2IDAgUiAyNzggMCBSIDI4MCAw
IFIgMjgzIDAgUiAyODUgMCBSIDI4NyAwIFIgMjg5IDAgUiAyOTEgMCBSIDI5MyAwIFIgMjk1IDAg
UiAyOTcgMCBSIDI5OSAwIFIgMzAxIDAgUiAzMDMgMCBSIDMwNiAwIFIgMzA4IDAgUiAzMTAgMCBS
IDMxMiAwIFIgMzE0IDAgUiAzMTYgMCBSIDMxOCAwIFIgMzIwIDAgUiAzMjIgMCBSIDMyNCAwIFIg
MzI2IDAgUiAzMjkgMCBSIDMzMSAwIFIgMzMzIDAgUiAzMzUgMCBSIDMzNyAwIFIgMzM5IDAgUiAz
NDEgMCBSIDM0MyAwIFIgMzQ1IDAgUiAzNDcgMCBSIDM0OSAwIFIgMzUyIDAgUiAzNTQgMCBSIDM1
NiAwIFIgMzU4IDAgUiAzNjAgMCBSIDM2MiAwIFIgMzY0IDAgUiAzNjYgMCBSIDM2OCAwIFIgMzcw
IDAgUiAzNzIgMCBSIDM3NSAwIFIgMzc3IDAgUiAzNzkgMCBSIDM4MSAwIFIgMzgzIDAgUiAzODUg
MCBSIDM4NyAwIFIgMzg5IDAgUiAzOTEgMCBSIDM5MyAwIFIgMzk1IDAgUiAzOTcgMCBSIDM5OSAw
IFIgNDAxIDAgUiA0MDIgMCBSIDQwNCAwIFIgNDA2IDAgUl0KZW5kb2JqCjQxMCAwIG9iago8PC9U
eXBlIC9QYXJlbnRUcmVlCi9OdW1zIFswIDQwNyAwIFIgMSA0MDggMCBSIDIgNDA5IDAgUl0+Pgpl
bmRvYmoKNDExIDAgb2JqCjw8L0xpbWl0cyBbKG5vZGUwMDAwMDAzOCkgKG5vZGUwMDAwMDMwMSld
Ci9OYW1lcyBbKG5vZGUwMDAwMDAzOCkgNDcgMCBSIChub2RlMDAwMDAwNDApIDQ5IDAgUiAobm9k
ZTAwMDAwMDQyKSA1MSAwIFIgKG5vZGUwMDAwMDI4MSkgMjM2IDAgUiAobm9kZTAwMDAwMjgzKSAy
MzggMCBSIChub2RlMDAwMDAyODUpIDI0MCAwIFIgKG5vZGUwMDAwMDI4NykgMjQyIDAgUiAobm9k
ZTAwMDAwMjg5KSAyNDQgMCBSIChub2RlMDAwMDAyOTEpIDI0NiAwIFIgKG5vZGUwMDAwMDI5Mykg
MjQ4IDAgUiAobm9kZTAwMDAwMjk1KSAyNTAgMCBSIChub2RlMDAwMDAyOTcpIDI1MiAwIFIgKG5v
ZGUwMDAwMDI5OSkgMjU0IDAgUiAobm9kZTAwMDAwMzAxKSAyNTYgMCBSXT4+CmVuZG9iago0MTIg
MCBvYmoKPDwvS2lkcyBbNDExIDAgUl0+PgplbmRvYmoKMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
VHJlZVJvb3QKL0sgMjAgMCBSCi9QYXJlbnRUcmVlTmV4dEtleSAzCi9QYXJlbnRUcmVlIDQxMCAw
IFIKL0lEVHJlZSA0MTIgMCBSPj4KZW5kb2JqCjQxMyAwIG9iago8PC9UeXBlIC9DYXRhbG9nCi9Q
YWdlcyAxOCAwIFIKL01hcmtJbmZvIDw8L1R5cGUgL01hcmtJbmZvCi9NYXJrZWQgdHJ1ZT4+Ci9T
dHJ1Y3RUcmVlUm9vdCAxOSAwIFIKL1ZpZXdlclByZWZlcmVuY2VzIDw8L1R5cGUgL1ZpZXdlclBy
ZWZlcmVuY2VzCi9EaXNwbGF5RG9jVGl0bGUgdHJ1ZT4+Ci9MYW5nIChlbik+PgplbmRvYmoKNDE0
IDAgb2JqCjw8L0xlbmd0aDEgNDUyMjQKL0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAxMTM2
Mz4+IHN0cmVhbQp4nO18CXRUVdbuPmefc6eabiVVlVSmqkqohBAgISHBMEiJzEFERGQKhqkYZIgE
VAxI6G4nlAYagYAogzQiIkagVTAoYrSVoYGWaCMi2oDaWiLtQ8SQnLx3byWI/t3r/99a/3tvrbfq
28m9p+5w7jl7n7OnOwABADtUAULZrbfn5s+YaJ0NQJ4EgOETZowrP1dQdhSARABg+4R75/hv3NNJ
AeC9AeiwcPnkGaPp3RcBaLWxf/K4inKQQQYA43jr5Onzwn+q6LwXoGgDQM6gKZPGTWw7bVB3ADIG
AIqmTJk0zv5Ssh+A3AAAbabMmHN/uNq/C2BcBGBw7fRZE8ZRhz0PwBECyCqbMe7+cu8lqQMAXAEA
/8xxMyYFt9/0IAD2BiCifFbFnOZTMAqAJBr7y2dPKp8/btOXAHI1gPwcAFBQgDY3AwIBiH8JB0MO
3A9WoKBDCIyefUsDoAADBBPNfzPq+xcgAPIMkQqgB36c/VO+44ix5XrEv2RuoWNfsyD75i5H9x/A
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
EEMMMcQQQwwxxBBDDDHEEEMrJON7bBcg538C40mAiAplbmRzdHJlYW0KZW5kb2JqCjQxNSAwIG9i
ago8PC9UeXBlIC9Gb250RGVzY3JpcHRvcgovRm9udE5hbWUgL0FBQUFBQStEZWphVnVTYW5zLUJv
bGQKL0ZsYWdzIDQKL0FzY2VudCA5MjguMjIyNjYKL0Rlc2NlbnQgLTIzNS44Mzk4NAovU3RlbVYg
OTEuNzk2ODc1Ci9DYXBIZWlnaHQgMzU4LjM5ODQ0Ci9JdGFsaWNBbmdsZSAwCi9Gb250QkJveCBb
LTEwNjkuMzM1OTQgLTQxNS4wMzkwNiAxOTc1LjA5NzcgMTE3NS4yOTI5N10KL0ZvbnRGaWxlMiA0
MTQgMCBSPj4KZW5kb2JqCjQxNiAwIG9iago8PC9UeXBlIC9Gb250Ci9Gb250RGVzY3JpcHRvciA0
MTUgMCBSCi9CYXNlRm9udCAvQUFBQUFBK0RlamFWdVNhbnMtQm9sZAovU3VidHlwZSAvQ0lERm9u
dFR5cGUyCi9DSURUb0dJRE1hcCAvSWRlbnRpdHkKL0NJRFN5c3RlbUluZm8gPDwvUmVnaXN0cnkg
KEFkb2JlKQovT3JkZXJpbmcgKElkZW50aXR5KQovU3VwcGxlbWVudCAwPj4KL1cgWzAgWzYwMC4w
OTc2NiAwIDAgMzQ4LjE0NDUzXSA4IFsxMDAxLjk1MzEzIDAgMCA0NTcuMDMxMjUgNDU3LjAzMTI1
IDAgODM3Ljg5MDYzIDM3OS44ODI4MSA0MTUuMDM5MDYgMzc5Ljg4MjgxIDM2NS4yMzQzOF0gMTkg
MjcgNjk1LjgwMDc4IDM0IFs1ODAuMDc4MTMgMCA3NzMuOTI1NzggNzYyLjIwNzAzIDczMy44ODY3
MiA4MzAuMDc4MTMgNjgzLjEwNTQ3IDY4My4xMDU0NyA4MjAuODAwNzggMCAzNzIuMDcwMzEgMCA3
NzQuOTAyMzQgNjM3LjIwNzAzIDk5NS4xMTcxOSA4MzYuOTE0MDYgODUwLjA5NzY2IDczMi45MTAx
NiA4NTAuMDk3NjYgNzcwLjAxOTUzIDcyMC4yMTQ4NCA2ODIuMTI4OTEgODEyLjAxMTcyIDAgMTEw
My4wMjczNF0gNjggWzY3NC44MDQ2OSA3MTUuODIwMzEgNTkyLjc3MzQ0IDcxNS44MjAzMSA2Nzgu
MjIyNjYgNDM1LjA1ODU5IDcxNS44MjAzMSA3MTEuOTE0MDYgMzQyLjc3MzQ0IDAgNjY1LjAzOTA2
IDM0Mi43NzM0NCAxMDQxLjk5MjE5IDcxMS45MTQwNiA2ODcuMDExNzIgNzE1LjgyMDMxIDAgNDkz
LjE2NDA2IDU5NS4yMTQ4NCA0NzguMDI3MzQgNzExLjkxNDA2IDY1MS44NTU0NyA5MjMuODI4MTMg
NjQ1LjAxOTUzIDY1MS44NTU0NyA1ODIuMDMxMjVdIDk3IDMyMjkgODM3Ljg5MDYzIDUwMzcgWzgx
MC4wNTg1OSA3NDEuMjEwOTRdXQovRFcgMD4+CmVuZG9iago0MTcgMCBvYmoKPDwvRmlsdGVyIC9G
bGF0ZURlY29kZQovTGVuZ3RoIDM0ND4+IHN0cmVhbQp4nF2Sy26DMBBF9/4KL5tF5AeQh4SQCASJ
RR8qzQcQM1CkYpBxFvn7ihmaSF2AdIY7vtfMiKzMS9t7Lj7caCrwvO1t42Aeb84Av0LXW6Y0b3rj
V8K3GeqJiazMq/vsYShtO7I45lx8QtfP3t35S9qMV9gw8e4acL3t+MslqzZMVLdp+oEBrOeSJQlv
oGUie62nt3oALrBtWzZgfe/v20tWPRVf9wm4RlaUxowNzFNtwNW2AxZLKWXC46IoioSBbf59P1DX
tTXftUN1kPBYSi0TpANRhKROSMEBSWuigihDCo9IQYoU7ZF2Cml/Xig75gmPtVYa86zOjxzP2GQm
6VxNnvKMpNZYJ7IOicgzVFQ8/2XFIilDUoZ05o6UISkjuviOlFFExZyS64TFKkgXUkG6NBQnKdcL
UOTl3y478BicuTkH1uOi4LCWMfUWHrs0jdPStTy/ve2tRwplbmRzdHJlYW0KZW5kb2JqCjQgMCBv
YmoKPDwvVHlwZSAvRm9udAovU3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9BQUFBQUErRGVqYVZ1
U2Fucy1Cb2xkCi9FbmNvZGluZyAvSWRlbnRpdHktSAovRGVzY2VuZGFudEZvbnRzIFs0MTYgMCBS
XQovVG9Vbmljb2RlIDQxNyAwIFI+PgplbmRvYmoKNDE4IDAgb2JqCjw8L0xlbmd0aDEgNDc1OTIK
L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAxMzE0ND4+IHN0cmVhbQp4nO19CXhUVbbu2tOZ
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
zuA1sAOfhwK8Bs7iAwAsFMpYKHzGQqGShUIVC4UCFgo7WCisZ6Gwl4WCcQd8QKyKDUC00/1+bDHY
2VI4xiqhSEqBY8wKx+h2OCZlQJFE4Rj+hXh1VLJhcIwugGPSBTjG/HBMGgdF9JRYrwHA1sMx5oIy
er6jjZ2FA6JN+Wsx1/tfg16AYuaCw7QQHmYueJi2wsP4Y0gVx8wBh3EWvIOzOs7S5wLHchMcFufp
F8b7D4v3kTFwmPaCecQLA5kD9tMGuElaAxNpAwwRxzRDxCz/PhQQ8cG/xo2y7ILon/+d+/3fgnQQ
hf9P3j+IIIIIIogggggiiCCCCCKIIIIIIogggggiiCCCCCKIIIIIIogggggiiCCCCCKIIIIIIogg
gggiiCCC+Pfxr76nEEQQQQTxvwsKUHv9C68T+/9pvoIIIogggggiiCCCCCKIIIIIIogggggiiCCC
CCKIfx9sJaQyLfCSGyD1fwFE+C16CmVuZHN0cmVhbQplbmRvYmoKNDE5IDAgb2JqCjw8L1R5cGUg
L0ZvbnREZXNjcmlwdG9yCi9Gb250TmFtZSAvQkFBQUFBK0RlamFWdVNhbnMKL0ZsYWdzIDQKL0Fz
Y2VudCA5MjguMjIyNjYKL0Rlc2NlbnQgLTIzNS44Mzk4NAovU3RlbVYgNDUuODk4NDM4Ci9DYXBI
ZWlnaHQgMzU4LjM5ODQ0Ci9JdGFsaWNBbmdsZSAwCi9Gb250QkJveCBbLTEwMjAuNTA3ODEgLTQ2
Mi44OTA2MyAxNzkzLjQ1NyAxMjMyLjQyMTg4XQovRm9udEZpbGUyIDQxOCAwIFI+PgplbmRvYmoK
NDIwIDAgb2JqCjw8L1R5cGUgL0ZvbnQKL0ZvbnREZXNjcmlwdG9yIDQxOSAwIFIKL0Jhc2VGb250
IC9CQUFBQUErRGVqYVZ1U2FucwovU3VidHlwZSAvQ0lERm9udFR5cGUyCi9DSURUb0dJRE1hcCAv
SWRlbnRpdHkKL0NJRFN5c3RlbUluZm8gPDwvUmVnaXN0cnkgKEFkb2JlKQovT3JkZXJpbmcgKElk
ZW50aXR5KQovU3VwcGxlbWVudCAwPj4KL1cgWzAgWzYwMC4wOTc2NiAwIDAgMzE3Ljg3MTA5XSA4
IFs5NTAuMTk1MzEgNzc5Ljc4NTE2IDI3NC45MDIzNCAzOTAuMTM2NzIgMzkwLjEzNjcyIDAgODM3
Ljg5MDYzIDMxNy44NzEwOSAzNjAuODM5ODQgMzE3Ljg3MTA5IDMzNi45MTQwNl0gMTkgMjcgNjM2
LjIzMDQ3IDI5IFszMzYuOTE0MDYgMCAwIDgzNy44OTA2MyAwIDAgMCA2ODQuMDgyMDMgNjg2LjAz
NTE2IDY5OC4yNDIxOSA3NzAuMDE5NTMgNjMxLjgzNTk0IDU3NS4xOTUzMSA3NzQuOTAyMzQgNzUx
Ljk1MzEzIDI5NC45MjE4OCAyOTQuOTIxODggNjU1Ljc2MTcyIDU1Ny4xMjg5MSA4NjIuNzkyOTcg
NzQ4LjA0Njg4IDc4Ny4xMDkzOCA2MDMuMDI3MzQgMCA2OTQuODI0MjIgNjM0Ljc2NTYzIDYxMC44
Mzk4NCA3MzEuOTMzNTkgNjg0LjA4MjAzIDk4OC43Njk1M10gNjggWzYxMi43OTI5NyA2MzQuNzY1
NjMgNTQ5LjgwNDY5IDYzNC43NjU2MyA2MTUuMjM0MzggMzUyLjA1MDc4IDYzNC43NjU2MyA2MzMu
Nzg5MDYgMjc3LjgzMjAzIDI3Ny44MzIwMyA1NzkuMTAxNTYgMjc3LjgzMjAzIDk3NC4xMjEwOSA2
MzMuNzg5MDYgNjExLjgxNjQxIDYzNC43NjU2MyA2MzQuNzY1NjMgNDExLjEzMjgxIDUyMC45OTYw
OSAzOTIuMDg5ODQgNjMzLjc4OTA2IDU5MS43OTY4OCA4MTcuODcxMDkgNTkxLjc5Njg4IDU5MS43
OTY4OCA1MjQuOTAyMzRdIDExNSBbODM3Ljg5MDYzXSAxMjEgWzMxNy44NzEwOV0gMTUzIDMyMjkg
ODM3Ljg5MDYzIDUwNDEgWzY4OC45NjQ4NCA2MjkuODgyODEgNjI5Ljg4MjgxIDk2Ni43OTY4OF1d
Ci9EVyAxMDAwPj4KZW5kb2JqCjQyMSAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5n
dGggMzMxPj4gc3RyZWFtCnicXZLLboMwEEX3/govm0XkByEJEkIKUCQWfag0H0BgoEjFIOMs+PvK
M3lIXYB17Ln2wYPIyrw0g+Pi005NBY53g2ktLNPVNsAv0A+GKc3boXE3wncz1jMTWZlX6+JgLE03
sTjmXHxBPyzOrvzl1E4X2DDxYVuwg+n5yzmrNkxU13n+hRGM45IlCW+hYyJ7q+f3egQuMLYtWzBu
cOv2nFXPiu91Bq6RFdk0UwvLXDdga9MDi6WUMuFxURRFwsC0/9aPlLp0zU9tsTpIeCylloknlSMF
JyQtiXKkfYp0ipAOlEsVUUR0QIqIcqQs8ntqrTT63E7e3z2e2kcMyYx8QtxJviIpOlqnpLUjLTLY
kUEQ3s39EGqc3FFlSF+195UqSFXC/eDXilTKmxaJ+BvznX20o7laC8Zh+7EF/vIHA48/ZJ5mn/LP
HxSEpOMKZW5kc3RyZWFtCmVuZG9iago1IDAgb2JqCjw8L1R5cGUgL0ZvbnQKL1N1YnR5cGUgL1R5
cGUwCi9CYXNlRm9udCAvQkFBQUFBK0RlamFWdVNhbnMKL0VuY29kaW5nIC9JZGVudGl0eS1ICi9E
ZXNjZW5kYW50Rm9udHMgWzQyMCAwIFJdCi9Ub1VuaWNvZGUgNDIxIDAgUj4+CmVuZG9iagp4cmVm
CjAgNDIyCjAwMDAwMDAwMDAgNjU1MzUgZiAKMDAwMDAwMDAxNSAwMDAwMCBuIAowMDAwMTgyODM5
IDAwMDAwIG4gCjAwMDAwMDAyODcgMDAwMDAgbiAKMDAwMDI0MTQ0NyAwMDAwMCBuIAowMDAwMjU2
NDY2IDAwMDAwIG4gCjAwMDAwMDA2OTIgMDAwMDAgbiAKMDAwMDAwMDMyNCAwMDAwMCBuIAowMDAw
MDIzMTExIDAwMDAwIG4gCjAwMDAxODMxMDIgMDAwMDAgbiAKMDAwMDAzMDQxOCAwMDAwMCBuIAow
MDAwMDMwNDk1IDAwMDAwIG4gCjAwMDAwMzA1NzQgMDAwMDAgbiAKMDAwMDE4MzM2NyAwMDAwMCBu
IAowMDAwMDQ1NDY2IDAwMDAwIG4gCjAwMDAwODc1NzcgMDAwMDAgbiAKMDAwMDEzMDkzNSAwMDAw
MCBuIAowMDAwMTcyOTc3IDAwMDAwIG4gCjAwMDAxODM2NzAgMDAwMDAgbiAKMDAwMDIyODE0NyAw
MDAwMCBuIAowMDAwMjI1Mzk2IDAwMDAwIG4gCjAwMDAxODM4MTYgMDAwMDAgbiAKMDAwMDE4Mzcz
OSAwMDAwMCBuIAowMDAwMTgzOTU4IDAwMDAwIG4gCjAwMDAxODM4ODEgMDAwMDAgbiAKMDAwMDE4
NDEwOCAwMDAwMCBuIAowMDAwMTg0MDMwIDAwMDAwIG4gCjAwMDAxODUxMzAgMDAwMDAgbiAKMDAw
MDE4NDQwMCAwMDAwMCBuIAowMDAwMTg0MTcyIDAwMDAwIG4gCjAwMDAxODQyNDQgMDAwMDAgbiAK
MDAwMDE4NDMyMiAwMDAwMCBuIAowMDAwMTg1MDIxIDAwMDAwIG4gCjAwMDAxODQ0ODEgMDAwMDAg
biAKMDAwMDE4NDU1MyAwMDAwMCBuIAowMDAwMTg0NjMxIDAwMDAwIG4gCjAwMDAxODQ3MDkgMDAw
MDAgbiAKMDAwMDE4NDc4NyAwMDAwMCBuIAowMDAwMTg0ODY1IDAwMDAwIG4gCjAwMDAxODQ5NDMg
MDAwMDAgbiAKMDAwMDE4NTMyMCAwMDAwMCBuIAowMDAwMTg1MjQyIDAwMDAwIG4gCjAwMDAxODUz
ODQgMDAwMDAgbiAKMDAwMDE4NTU2MSAwMDAwMCBuIAowMDAwMTg1NDgzIDAwMDAwIG4gCjAwMDAx
OTY4ODUgMDAwMDAgbiAKMDAwMDE4NjQyMCAwMDAwMCBuIAowMDAwMTg1NzE4IDAwMDAwIG4gCjAw
MDAxODU2NDAgMDAwMDAgbiAKMDAwMDE4NTk3OCAwMDAwMCBuIAowMDAwMTg1OTAwIDAwMDAwIG4g
CjAwMDAxODYyMzggMDAwMDAgbiAKMDAwMDE4NjE2MCAwMDAwMCBuIAowMDAwMTg2NzUzIDAwMDAw
IG4gCjAwMDAxODY1NzkgMDAwMDAgbiAKMDAwMDE4NjUwMSAwMDAwMCBuIAowMDAwMTg3NTMyIDAw
MDAwIG4gCjAwMDAxODY4OTYgMDAwMDAgbiAKMDAwMDE4NjgxOCAwMDAwMCBuIAowMDAwMTg3MTM0
IDAwMDAwIG4gCjAwMDAxODcwNTYgMDAwMDAgbiAKMDAwMDE4NzM3MiAwMDAwMCBuIAowMDAwMTg3
Mjk0IDAwMDAwIG4gCjAwMDAxODgzMjcgMDAwMDAgbiAKMDAwMDE4NzY5MSAwMDAwMCBuIAowMDAw
MTg3NjEzIDAwMDAwIG4gCjAwMDAxODc5MjkgMDAwMDAgbiAKMDAwMDE4Nzg1MSAwMDAwMCBuIAow
MDAwMTg4MTY3IDAwMDAwIG4gCjAwMDAxODgwODkgMDAwMDAgbiAKMDAwMDE4OTEyMiAwMDAwMCBu
IAowMDAwMTg4NDg2IDAwMDAwIG4gCjAwMDAxODg0MDggMDAwMDAgbiAKMDAwMDE4ODcyNCAwMDAw
MCBuIAowMDAwMTg4NjQ2IDAwMDAwIG4gCjAwMDAxODg5NjIgMDAwMDAgbiAKMDAwMDE4ODg4NCAw
MDAwMCBuIAowMDAwMTg5NDU1IDAwMDAwIG4gCjAwMDAxODkyODEgMDAwMDAgbiAKMDAwMDE4OTIw
MyAwMDAwMCBuIAowMDAwMTkwMjM0IDAwMDAwIG4gCjAwMDAxODk1OTggMDAwMDAgbiAKMDAwMDE4
OTUyMCAwMDAwMCBuIAowMDAwMTg5ODM2IDAwMDAwIG4gCjAwMDAxODk3NTggMDAwMDAgbiAKMDAw
MDE5MDA3NCAwMDAwMCBuIAowMDAwMTg5OTk2IDAwMDAwIG4gCjAwMDAxOTEwMjkgMDAwMDAgbiAK
MDAwMDE5MDM5MyAwMDAwMCBuIAowMDAwMTkwMzE1IDAwMDAwIG4gCjAwMDAxOTA2MzEgMDAwMDAg
biAKMDAwMDE5MDU1MyAwMDAwMCBuIAowMDAwMTkwODY5IDAwMDAwIG4gCjAwMDAxOTA3OTEgMDAw
MDAgbiAKMDAwMDE5MTgyNiAwMDAwMCBuIAowMDAwMTkxMTg4IDAwMDAwIG4gCjAwMDAxOTExMTAg
MDAwMDAgbiAKMDAwMDE5MTQyNiAwMDAwMCBuIAowMDAwMTkxMzQ4IDAwMDAwIG4gCjAwMDAxOTE2
NjUgMDAwMDAgbiAKMDAwMDE5MTU4NiAwMDAwMCBuIAowMDAwMTkyMTY0IDAwMDAwIG4gCjAwMDAx
OTE5ODcgMDAwMDAgbiAKMDAwMDE5MTkwNyAwMDAwMCBuIAowMDAwMTkzMjI2IDAwMDAwIG4gCjAw
MDAxOTIzMTEgMDAwMDAgbiAKMDAwMDE5MjIzMSAwMDAwMCBuIAowMDAwMTkyNTU0IDAwMDAwIG4g
CjAwMDAxOTI0NzQgMDAwMDAgbiAKMDAwMDE5MzAzNyAwMDAwMCBuIAowMDAwMTkyNzE3IDAwMDAw
IG4gCjAwMDAxOTI3OTcgMDAwMDAgbiAKMDAwMDE5Mjg3NyAwMDAwMCBuIAowMDAwMTkyOTU3IDAw
MDAwIG4gCjAwMDAxOTQwMzcgMDAwMDAgbiAKMDAwMDE5MzM5MCAwMDAwMCBuIAowMDAwMTkzMzEx
IDAwMDAwIG4gCjAwMDAxOTM2MzIgMDAwMDAgbiAKMDAwMDE5MzU1MyAwMDAwMCBuIAowMDAwMTkz
ODc0IDAwMDAwIG4gCjAwMDAxOTM3OTUgMDAwMDAgbiAKMDAwMDE5NDg0OCAwMDAwMCBuIAowMDAw
MTk0MjAxIDAwMDAwIG4gCjAwMDAxOTQxMjIgMDAwMDAgbiAKMDAwMDE5NDQ0MyAwMDAwMCBuIAow
MDAwMTk0MzY0IDAwMDAwIG4gCjAwMDAxOTQ2ODUgMDAwMDAgbiAKMDAwMDE5NDYwNiAwMDAwMCBu
IAowMDAwMTk1NjYyIDAwMDAwIG4gCjAwMDAxOTUwMTMgMDAwMDAgbiAKMDAwMDE5NDkzMyAwMDAw
MCBuIAowMDAwMTk1MjU2IDAwMDAwIG4gCjAwMDAxOTUxNzYgMDAwMDAgbiAKMDAwMDE5NTQ5OSAw
MDAwMCBuIAowMDAwMTk1NDE5IDAwMDAwIG4gCjAwMDAxOTYwMDQgMDAwMDAgbiAKMDAwMDE5NTgy
NyAwMDAwMCBuIAowMDAwMTk1NzQ3IDAwMDAwIG4gCjAwMDAxOTY4MDAgMDAwMDAgbiAKMDAwMDE5
NjE1MSAwMDAwMCBuIAowMDAwMTk2MDcxIDAwMDAwIG4gCjAwMDAxOTYzOTQgMDAwMDAgbiAKMDAw
MDE5NjMxNCAwMDAwMCBuIAowMDAwMTk2NjM3IDAwMDAwIG4gCjAwMDAxOTY1NTcgMDAwMDAgbiAK
MDAwMDE5NzE5MiAwMDAwMCBuIAowMDAwMTk3MTEyIDAwMDAwIG4gCjAwMDAxOTczNTMgMDAwMDAg
biAKMDAwMDE5NzI3MyAwMDAwMCBuIAowMDAwMTk3NDk5IDAwMDAwIG4gCjAwMDAxOTc0MTkgMDAw
MDAgbiAKMDAwMDE5NzU3MyAwMDAwMCBuIAowMDAwMTk3NjUyIDAwMDAwIG4gCjAwMDAxOTc4MTEg
MDAwMDAgbiAKMDAwMDE5NzczMSAwMDAwMCBuIAowMDAwMTk3ODg1IDAwMDAwIG4gCjAwMDAxOTc5
NjQgMDAwMDAgbiAKMDAwMDE5ODEyMyAwMDAwMCBuIAowMDAwMTk4MDQzIDAwMDAwIG4gCjAwMDAx
OTgxOTcgMDAwMDAgbiAKMDAwMDE5ODI3NiAwMDAwMCBuIAowMDAwMTk4NDM1IDAwMDAwIG4gCjAw
MDAxOTgzNTUgMDAwMDAgbiAKMDAwMDE5ODUwOSAwMDAwMCBuIAowMDAwMTk4NTg4IDAwMDAwIG4g
CjAwMDAxOTg3NDcgMDAwMDAgbiAKMDAwMDE5ODY2NyAwMDAwMCBuIAowMDAwMTk4ODIxIDAwMDAw
IG4gCjAwMDAxOTg5MDAgMDAwMDAgbiAKMDAwMDIwMDI1OSAwMDAwMCBuIAowMDAwMTk5MjEzIDAw
MDAwIG4gCjAwMDAxOTg5NzkgMDAwMDAgbiAKMDAwMDE5OTA1MyAwMDAwMCBuIAowMDAwMTk5MTMz
IDAwMDAwIG4gCjAwMDAxOTk1MzMgMDAwMDAgbiAKMDAwMDE5OTI5OSAwMDAwMCBuIAowMDAwMTk5
MzczIDAwMDAwIG4gCjAwMDAxOTk0NTMgMDAwMDAgbiAKMDAwMDE5OTg1MyAwMDAwMCBuIAowMDAw
MTk5NjE5IDAwMDAwIG4gCjAwMDAxOTk2OTMgMDAwMDAgbiAKMDAwMDE5OTc3MyAwMDAwMCBuIAow
MDAwMjAwMTczIDAwMDAwIG4gCjAwMDAxOTk5MzkgMDAwMDAgbiAKMDAwMDIwMDAxMyAwMDAwMCBu
IAowMDAwMjAwMDkzIDAwMDAwIG4gCjAwMDAyMDA0NzAgMDAwMDAgbiAKMDAwMDIwMDM5MCAwMDAw
MCBuIAowMDAwMjAyMTkxIDAwMDAwIG4gCjAwMDAyMDA3ODUgMDAwMDAgbiAKMDAwMDIwMDU1MSAw
MDAwMCBuIAowMDAwMjAwNjI1IDAwMDAwIG4gCjAwMDAyMDA3MDUgMDAwMDAgbiAKMDAwMDIwMTEw
NSAwMDAwMCBuIAowMDAwMjAwODcxIDAwMDAwIG4gCjAwMDAyMDA5NDUgMDAwMDAgbiAKMDAwMDIw
MTAyNSAwMDAwMCBuIAowMDAwMjAxNDI1IDAwMDAwIG4gCjAwMDAyMDExOTEgMDAwMDAgbiAKMDAw
MDIwMTI2NSAwMDAwMCBuIAowMDAwMjAxMzQ1IDAwMDAwIG4gCjAwMDAyMDE3ODIgMDAwMDAgbiAK
MDAwMDIwMTUxMSAwMDAwMCBuIAowMDAwMjAxNTg1IDAwMDAwIG4gCjAwMDAyMDE2NjUgMDAwMDAg
biAKMDAwMDIwMjEwNSAwMDAwMCBuIAowMDAwMjAxODY4IDAwMDAwIG4gCjAwMDAyMDE5NDMgMDAw
MDAgbiAKMDAwMDIwMjAyNCAwMDAwMCBuIAowMDAwMjAyNDExIDAwMDAwIG4gCjAwMDAyMDIzMzAg
MDAwMDAgbiAKMDAwMDIwMjU3NCAwMDAwMCBuIAowMDAwMjAyNDkzIDAwMDAwIG4gCjAwMDAyMDI5
NjMgMDAwMDAgbiAKMDAwMDIwMjY0MCAwMDAwMCBuIAowMDAwMjAyODgwIDAwMDAwIG4gCjAwMDAy
MDI3MTggMDAwMDAgbiAKMDAwMDIwMjc5OSAwMDAwMCBuIAowMDAwMjAzMzY3IDAwMDAwIG4gCjAw
MDAyMDMwNDQgMDAwMDAgbiAKMDAwMDIwMzI4NCAwMDAwMCBuIAowMDAwMjAzMTIyIDAwMDAwIG4g
CjAwMDAyMDMyMDMgMDAwMDAgbiAKMDAwMDIwMzc3MSAwMDAwMCBuIAowMDAwMjAzNDQ4IDAwMDAw
IG4gCjAwMDAyMDM2ODggMDAwMDAgbiAKMDAwMDIwMzUyNiAwMDAwMCBuIAowMDAwMjAzNjA3IDAw
MDAwIG4gCjAwMDAyMDM5MzMgMDAwMDAgbiAKMDAwMDIwMzg1MiAwMDAwMCBuIAowMDAwMjA0MDgw
IDAwMDAwIG4gCjAwMDAyMDM5OTkgMDAwMDAgbiAKMDAwMDIwNDI0MyAwMDAwMCBuIAowMDAwMjA0
MTYyIDAwMDAwIG4gCjAwMDAyMjQ0MTMgMDAwMDAgbiAKMDAwMDIwNzI0OSAwMDAwMCBuIAowMDAw
MjA0MzkwIDAwMDAwIG4gCjAwMDAyMDQzMDkgMDAwMDAgbiAKMDAwMDIwNDY1NyAwMDAwMCBuIAow
MDAwMjA0NTc2IDAwMDAwIG4gCjAwMDAyMDQ5MjQgMDAwMDAgbiAKMDAwMDIwNDg0MyAwMDAwMCBu
IAowMDAwMjA1MTkxIDAwMDAwIG4gCjAwMDAyMDUxMTAgMDAwMDAgbiAKMDAwMDIwNTQ1OCAwMDAw
MCBuIAowMDAwMjA1Mzc3IDAwMDAwIG4gCjAwMDAyMDU3MjUgMDAwMDAgbiAKMDAwMDIwNTY0NCAw
MDAwMCBuIAowMDAwMjA1OTkyIDAwMDAwIG4gCjAwMDAyMDU5MTEgMDAwMDAgbiAKMDAwMDIwNjI1
OSAwMDAwMCBuIAowMDAwMjA2MTc4IDAwMDAwIG4gCjAwMDAyMDY1MjYgMDAwMDAgbiAKMDAwMDIw
NjQ0NSAwMDAwMCBuIAowMDAwMjA2Nzk0IDAwMDAwIG4gCjAwMDAyMDY3MTMgMDAwMDAgbiAKMDAw
MDIwNzA2MiAwMDAwMCBuIAowMDAwMjA2OTgxIDAwMDAwIG4gCjAwMDAyMTAwODMgMDAwMDAgbiAK
MDAwMDIwNzQ4MCAwMDAwMCBuIAowMDAwMjA3Mzk5IDAwMDAwIG4gCjAwMDAyMDc3MjQgMDAwMDAg
biAKMDAwMDIwNzY0MyAwMDAwMCBuIAowMDAwMjA3OTY4IDAwMDAwIG4gCjAwMDAyMDc4ODcgMDAw
MDAgbiAKMDAwMDIwODIxMiAwMDAwMCBuIAowMDAwMjA4MTMxIDAwMDAwIG4gCjAwMDAyMDg0NTYg
MDAwMDAgbiAKMDAwMDIwODM3NSAwMDAwMCBuIAowMDAwMjA4NzAwIDAwMDAwIG4gCjAwMDAyMDg2
MTkgMDAwMDAgbiAKMDAwMDIwODk0NCAwMDAwMCBuIAowMDAwMjA4ODYzIDAwMDAwIG4gCjAwMDAy
MDkxODggMDAwMDAgbiAKMDAwMDIwOTEwNyAwMDAwMCBuIAowMDAwMjA5NDMyIDAwMDAwIG4gCjAw
MDAyMDkzNTEgMDAwMDAgbiAKMDAwMDIwOTY3NiAwMDAwMCBuIAowMDAwMjA5NTk1IDAwMDAwIG4g
CjAwMDAyMDk5MjAgMDAwMDAgbiAKMDAwMDIwOTgzOSAwMDAwMCBuIAowMDAwMjEyOTE3IDAwMDAw
IG4gCjAwMDAyMTAzMTQgMDAwMDAgbiAKMDAwMDIxMDIzMyAwMDAwMCBuIAowMDAwMjEwNTU4IDAw
MDAwIG4gCjAwMDAyMTA0NzcgMDAwMDAgbiAKMDAwMDIxMDgwMiAwMDAwMCBuIAowMDAwMjEwNzIx
IDAwMDAwIG4gCjAwMDAyMTEwNDYgMDAwMDAgbiAKMDAwMDIxMDk2NSAwMDAwMCBuIAowMDAwMjEx
MjkwIDAwMDAwIG4gCjAwMDAyMTEyMDkgMDAwMDAgbiAKMDAwMDIxMTUzNCAwMDAwMCBuIAowMDAw
MjExNDUzIDAwMDAwIG4gCjAwMDAyMTE3NzggMDAwMDAgbiAKMDAwMDIxMTY5NyAwMDAwMCBuIAow
MDAwMjEyMDIyIDAwMDAwIG4gCjAwMDAyMTE5NDEgMDAwMDAgbiAKMDAwMDIxMjI2NiAwMDAwMCBu
IAowMDAwMjEyMTg1IDAwMDAwIG4gCjAwMDAyMTI1MTAgMDAwMDAgbiAKMDAwMDIxMjQyOSAwMDAw
MCBuIAowMDAwMjEyNzU0IDAwMDAwIG4gCjAwMDAyMTI2NzMgMDAwMDAgbiAKMDAwMDIxNTc1MSAw
MDAwMCBuIAowMDAwMjEzMTQ4IDAwMDAwIG4gCjAwMDAyMTMwNjcgMDAwMDAgbiAKMDAwMDIxMzM5
MiAwMDAwMCBuIAowMDAwMjEzMzExIDAwMDAwIG4gCjAwMDAyMTM2MzYgMDAwMDAgbiAKMDAwMDIx
MzU1NSAwMDAwMCBuIAowMDAwMjEzODgwIDAwMDAwIG4gCjAwMDAyMTM3OTkgMDAwMDAgbiAKMDAw
MDIxNDEyNCAwMDAwMCBuIAowMDAwMjE0MDQzIDAwMDAwIG4gCjAwMDAyMTQzNjggMDAwMDAgbiAK
MDAwMDIxNDI4NyAwMDAwMCBuIAowMDAwMjE0NjEyIDAwMDAwIG4gCjAwMDAyMTQ1MzEgMDAwMDAg
biAKMDAwMDIxNDg1NiAwMDAwMCBuIAowMDAwMjE0Nzc1IDAwMDAwIG4gCjAwMDAyMTUxMDAgMDAw
MDAgbiAKMDAwMDIxNTAxOSAwMDAwMCBuIAowMDAwMjE1MzQ0IDAwMDAwIG4gCjAwMDAyMTUyNjMg
MDAwMDAgbiAKMDAwMDIxNTU4OCAwMDAwMCBuIAowMDAwMjE1NTA3IDAwMDAwIG4gCjAwMDAyMTg1
ODUgMDAwMDAgbiAKMDAwMDIxNTk4MiAwMDAwMCBuIAowMDAwMjE1OTAxIDAwMDAwIG4gCjAwMDAy
MTYyMjYgMDAwMDAgbiAKMDAwMDIxNjE0NSAwMDAwMCBuIAowMDAwMjE2NDcwIDAwMDAwIG4gCjAw
MDAyMTYzODkgMDAwMDAgbiAKMDAwMDIxNjcxNCAwMDAwMCBuIAowMDAwMjE2NjMzIDAwMDAwIG4g
CjAwMDAyMTY5NTggMDAwMDAgbiAKMDAwMDIxNjg3NyAwMDAwMCBuIAowMDAwMjE3MjAyIDAwMDAw
IG4gCjAwMDAyMTcxMjEgMDAwMDAgbiAKMDAwMDIxNzQ0NiAwMDAwMCBuIAowMDAwMjE3MzY1IDAw
MDAwIG4gCjAwMDAyMTc2OTAgMDAwMDAgbiAKMDAwMDIxNzYwOSAwMDAwMCBuIAowMDAwMjE3OTM0
IDAwMDAwIG4gCjAwMDAyMTc4NTMgMDAwMDAgbiAKMDAwMDIxODE3OCAwMDAwMCBuIAowMDAwMjE4
MDk3IDAwMDAwIG4gCjAwMDAyMTg0MjIgMDAwMDAgbiAKMDAwMDIxODM0MSAwMDAwMCBuIAowMDAw
MjIxNDE5IDAwMDAwIG4gCjAwMDAyMTg4MTYgMDAwMDAgbiAKMDAwMDIxODczNSAwMDAwMCBuIAow
MDAwMjE5MDYwIDAwMDAwIG4gCjAwMDAyMTg5NzkgMDAwMDAgbiAKMDAwMDIxOTMwNCAwMDAwMCBu
IAowMDAwMjE5MjIzIDAwMDAwIG4gCjAwMDAyMTk1NDggMDAwMDAgbiAKMDAwMDIxOTQ2NyAwMDAw
MCBuIAowMDAwMjE5NzkyIDAwMDAwIG4gCjAwMDAyMTk3MTEgMDAwMDAgbiAKMDAwMDIyMDAzNiAw
MDAwMCBuIAowMDAwMjE5OTU1IDAwMDAwIG4gCjAwMDAyMjAyODAgMDAwMDAgbiAKMDAwMDIyMDE5
OSAwMDAwMCBuIAowMDAwMjIwNTI0IDAwMDAwIG4gCjAwMDAyMjA0NDMgMDAwMDAgbiAKMDAwMDIy
MDc2OCAwMDAwMCBuIAowMDAwMjIwNjg3IDAwMDAwIG4gCjAwMDAyMjEwMTIgMDAwMDAgbiAKMDAw
MDIyMDkzMSAwMDAwMCBuIAowMDAwMjIxMjU2IDAwMDAwIG4gCjAwMDAyMjExNzUgMDAwMDAgbiAK
MDAwMDIyNDI2MyAwMDAwMCBuIAowMDAwMjIxNjUwIDAwMDAwIG4gCjAwMDAyMjE1NjkgMDAwMDAg
biAKMDAwMDIyMTg5NSAwMDAwMCBuIAowMDAwMjIxODEzIDAwMDAwIG4gCjAwMDAyMjIxNDAgMDAw
MDAgbiAKMDAwMDIyMjA1OCAwMDAwMCBuIAowMDAwMjIyMzg1IDAwMDAwIG4gCjAwMDAyMjIzMDMg
MDAwMDAgbiAKMDAwMDIyMjYzMCAwMDAwMCBuIAowMDAwMjIyNTQ4IDAwMDAwIG4gCjAwMDAyMjI4
NzUgMDAwMDAgbiAKMDAwMDIyMjc5MyAwMDAwMCBuIAowMDAwMjIzMTIwIDAwMDAwIG4gCjAwMDAy
MjMwMzggMDAwMDAgbiAKMDAwMDIyMzM2NSAwMDAwMCBuIAowMDAwMjIzMjgzIDAwMDAwIG4gCjAw
MDAyMjM2MTAgMDAwMDAgbiAKMDAwMDIyMzUyOCAwMDAwMCBuIAowMDAwMjIzODU1IDAwMDAwIG4g
CjAwMDAyMjM3NzMgMDAwMDAgbiAKMDAwMDIyNDEwMCAwMDAwMCBuIAowMDAwMjI0MDE4IDAwMDAw
IG4gCjAwMDAyMjQ2MjkgMDAwMDAgbiAKMDAwMDIyNDU0NyAwMDAwMCBuIAowMDAwMjI0Nzk0IDAw
MDAwIG4gCjAwMDAyMjQ3MTIgMDAwMDAgbiAKMDAwMDIyNTAyNCAwMDAwMCBuIAowMDAwMjI0ODYw
IDAwMDAwIG4gCjAwMDAyMjQ5NDIgMDAwMDAgbiAKMDAwMDIyNTE4MiAwMDAwMCBuIAowMDAwMjI1
MTAwIDAwMDAwIG4gCjAwMDAyMjUzMzAgMDAwMDAgbiAKMDAwMDIyNTI0OCAwMDAwMCBuIAowMDAw
MjI1ODAxIDAwMDAwIG4gCjAwMDAyMjYyMDcgMDAwMDAgbiAKMDAwMDIyNjY5NyAwMDAwMCBuIAow
MDAwMjI3NjQ0IDAwMDAwIG4gCjAwMDAyMjc3MjEgMDAwMDAgbiAKMDAwMDIyODExMCAwMDAwMCBu
IAowMDAwMjI4MjU2IDAwMDAwIG4gCjAwMDAyMjg0NTMgMDAwMDAgbiAKMDAwMDIzOTkwNSAwMDAw
MCBuIAowMDAwMjQwMTU3IDAwMDAwIG4gCjAwMDAyNDEwMzEgMDAwMDAgbiAKMDAwMDI0MTU5NiAw
MDAwMCBuIAowMDAwMjU0ODI5IDAwMDAwIG4gCjAwMDAyNTUwNzUgMDAwMDAgbiAKMDAwMDI1NjA2
MyAwMDAwMCBuIAp0cmFpbGVyCjw8L1NpemUgNDIyCi9Sb290IDQxMyAwIFIKL0luZm8gMSAwIFI+
PgpzdGFydHhyZWYKMjU2NjEwCiUlRU9GCg==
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
