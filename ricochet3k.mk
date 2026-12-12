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

  // Mix crossfades Pitch 1 (0) to Pitch 2 (1). In Glide mode only the gliding voice sounds.
  float mixTarget() const { return p.glideMode ? 0.0f : clampV(p.mix, 0.0f, 1.0f); }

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
    if (p.glide == Glide::None) return 0.0f;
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
    want[1] = w2on && std::abs(a2) > 1e-3f;
    up[1] = a2 > 0.0f;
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
    if (vo[1].act) { applySt(a2); planVoice(); }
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
  lv2:minorVersion 4 ; lv2:microVersion 1 ;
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
    rdfs:comment "Blend from Pitch 1 (0%) to Pitch 2 (100%). Ignored in Glide mode." ;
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
    <div class="r3k-row r3k-r3"><div class="r3k-c r3k-sw"><span class="t-on st">STEP</span><div class="r3k-rk" mod-role="input-control-port" mod-port-symbol="step" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-off st">FLOAT</span></div><div class="r3k-c r3k-sw"><span class="t-on gl">GLIDE</span><div class="r3k-rk" mod-role="input-control-port" mod-port-symbol="glide" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-off gl">ACTIVE</span></div><div class="r3k-c"><span>TONE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="tone"></div><i mod-role="input-control-value" mod-port-symbol="tone"></i></div><div class="r3k-c"><span>BUFFER</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="buffer"></div><i mod-role="input-control-value" mod-port-symbol="buffer"></i></div></div>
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
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r4>.r3k-f,.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-on .r3k-r1>.r3k-mx{opacity:.35}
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
.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-on .t-on.st,.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-off .t-off.st,.mod-pedal.r3k{{{cns}}} .r3k-r3 .r3k-c.r3k-sw.is-off .t-off.gl{color:#ff6666;text-shadow:0 0 6px rgba(255,102,102,.65)}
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
  var cv = state.cv || (state.cv = { pitch: 0, pitch2: 0, step: 1, rise: 150, fall: 150, curve: 0, glide: 0 });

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
    setClass(box, 'dim', !cv.glide || mag <= 0);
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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAJECAMAAABQNw0TAAADAFBMVEXYxrLQupK2q5mfoqqUkY2C
gYN1c2dpbW7wYWF3Y1BhYl5ZXWVZWk9UVVh2Tj5YTjlQUVRQTUlLTlVLTExJSEg4UV5GSU00TFlG
RklDRklCQ0dDPzk9QERcNTZBPTdBOi9BOi1APDc7PUQ6PUQ8PTw9Ojc4Oj03Nzg4NjI3NTE2My4z
Njo0MzE1Mi8xMjM0MC0tMDMxLikwLiowLSkzLiMvLSkrLTE8KC0wKCksKikrKSUrJycoKjAmKC4n
KSwnJiclKC4lJy4lJy0lKCslJywlJyslJiwkJywkJiwkJiskJiokJSwkJSskJSkhJy0jJSsjJSoj
JSkhJSopIyglIycjJCsjJCojIygiJCoiJCkiJCgiIykiIychJCkhIykhIyghIychIighIicgIygg
IikgIiggIicgIiYeIicjISUgIScgISYgISQgICQfIScfISYfISUfICYfICUfICMfHyIeISUeICYe
ICUeICQeHyUeHyQeHyMeHiMdICQdHyUdHyQdHyMdHiQdHiMdHiIdHSIYICUcHiQcHiMcHiIbHiIc
HiAcHSMcHSIcHSEbHSIbHSEbHSAWHSMdHCEbHCIbHCEbHB8aHCEaHCAaHB8aGyEaGyAaGx8aGx4Z
HCAZGyAZGx8ZGx4YGx8aGh4ZGh8ZGh4ZGh0ZGR0YGh8YGh4YGh0YGR4YGR0YGRwYGBwVGyAXGR4X
GR0XGRwUGR4XGB0XGBwXGBsWGBwWGBsTGB0XFxwWFxwWFxsWFxoVFxsVFxoSFx0WFhoVFhsVFhoV
FhkVFRkUFhoUFhkUFhgUFRoUFRkUFRgUFBgTFRgTFBkTFBgTFBcSFBcTExcSExcSExYSExURExYS
EhUREhURERQQEhUQERUQERQQERMPERQQEBMPEBMPEBIOEBIPDxIODxMODxIODxANDhAMDhAMDRAM
DQ8LDQ8MDA4LDA8LDA0LCw4KCw4KCwwKCgsJCg0JCgsJCQwICQwJCQoICAsICAgHCAkHBwkHBwgH
BwcGBwkGBgcFBgfMoKpYAAC8G0lEQVR42u39D2BUVZ7nDYNJOmLEMGEnKyEqA04U6gGiYmw14CyD
DPjCJD3tA0mHSRnmTTEkNkWiayWlz1RS9Fi1UqR6uispp8qheK3CLlKwTzEpwmOK8EgiaRNogkSI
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
/KMLF/8J5f8X6S7ESKJm3cQAAAAASUVORK5CYII=
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACMAAABACAMAAACnZz6fAAADAFBMVEVgXVpSUE9OTEtHSlJIR0lE
Rk1BQ0lTOjs9PT87Ojg5O0A4NC41Nz4zNDczMzdTMDRDLTE0MS8vMTUvMSwwLzAuLzQuMCssLjQs
LS4qLDEqKzA/KS04JyspKSsoKjAoKionKjAnKS8nKS4nKSsnKC0nJysmKC4mKC0mKCwmJy0mJyol
Jy0lJywlJyslJiwkJiwlJiokJiskJiojJis0JSkpIygmJCgkJSskJSokJSckJCgjJSsjJSojJSkj
JCojJCkjJCgjJCcjIygiJCoiJCkiJCgiIyoiIykiIygiIyciIyYhIykhIyghIycfJCgoIiUjISEi
ISIhIikhIighIichIiYhIiQhHyAgIikgIiggIicgIiYgISggIScgISYgISUgISQgICQfIicfISgf
IScfISYfISUfICYfICUfICQfICMfHyIdIiceICYeICUeICQdICYeHyUeHyQdHyUdHyQeHyMeHyId
HyMdHyIeHiMdHiQdHiMdHiIeHiAdHiAcISccHiUcHiMcHiIYICYZHiMdHSEcHSMcHSIcHSEeHR4f
HRkcHR8cHB8bHSIbHSEbHR4bHCIbHCEbHCAbHB8bHB4aHSIaHCEaHCAaHB4bGyAaGyEaGyAaGx8b
Gx4cGxobGx0aGx4aGx0aGh0aGhwbGRgZHCEZGyAZGx8XHCEVHCAZGiAZGh8ZGh4ZGh0ZGhwYGh4V
Gh8ZGR0YGR4YGR0ZGRwZGRsYGRwYGRsXGR4XGR0XGRwTGR4YGBsZGBYXGB0XGBwXGBsWGBwWFx0W
FxwYFxgWFxsWFxoWFhYVGBwVFxsTGB0VFhsVFhoVFhgTFhoUFRgTFRkRFRkUFBYTFBcUFBQSEhQR
ExYSERMPEhUQEBMQEBIOEBMPDxEODxIODhANDhANDRAMDREMDRANDQ8MDQ8MDQ4MDA4KDRALDBAL
DA8KDA8LDA0LCw4KCw8KCw4LCw0LCg0KCg0KCgwJCw4JCg4JCg0ICg4JCQsICQ0ICQwICAoHCQ0H
CAwHBwgGBgYEBARbxbwtAAAH5klEQVR42m2VfVwTRxrHF3kpB4oKIgYUT5tDEXChp4DdBKxZG5BE
rQG9LE3QKysgspTcUs5usK6oyQcMZ6KQu0sQxJOXS2hKgpzpQQARPIoIgu/g2UPUxioeviJF7Gyg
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
AElFTkSuQmCC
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
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU4KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjEy
MjAxMDMyKzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTIyMDEwMzIrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAz
MDAKL0hlaWdodCA1NDQKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyMjIx
Mj4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABAMDAwMCBAMDAwQEBAUGCgYGBQUG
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
MCBvYmoKPDwvQ0EgMQovY2EgMQovTEMgMAovTEogMAovTFcgMQovTUwgNAovU0EgdHJ1ZQovQk0g
L05vcm1hbD4+CmVuZG9iagoxMSAwIG9iago8PC9DQSAxCi9jYSAxCi9MQyAwCi9MSiAwCi9MVyAy
LjUKL01MIDQKL1NBIHRydWUKL0JNIC9Ob3JtYWw+PgplbmRvYmoKMTIgMCBvYmoKPDwvRmlsdGVy
IC9GbGF0ZURlY29kZQovTGVuZ3RoIDE0NzEwPj4gc3RyZWFtCnic7X1tryU3bub3+yvqY7JAZIkS
JQowDLjb7tkFdgJMxsB+nnjHkyzas4l3BsjPX1BVkqiqYp/SuafvbRs3CBK3zi29UG/k85CUAZ/L
/yx2scs/GfFPCs5klzMtP/789J9PLqKJgItDbxzgAi5kE20OiwcHBgPR8sufn/7Xf1v++vSfT944
hzkAlHr7v2ot/+RtBIOQPNfuFreYsPzL75btv375y9NXv/PLX/7f01c/fLd8/fVXv3//P75b7PLN
N+++e/9kF+fILTHbBSI3+tOTIYp+MZSDW0y2mbiyY+Evf3n6/vfvn7764U//+vHPrV7X67UeFme5
F6Xa8p+lDGMtA0xrWfC+lnGPbDx8Wcp2X3LZ7ktyxy+5bP8lud2XcNImnLQJhzYh0PFLLtt/GUh+
aQjdYhIRLCaG5FYp78qqkP87NAlDlzDkUGZuq3H/l77/ZfIg/9I4i3kxzvm0GOe9L40fCmvr//x/
//rHv/3y9x//1qoOW9Xvfnj66kNYnDMJeK3j8sNPT27dAG6JJmJZ5zbk5Yefn7621qdvlh/+z1M0
wSPZ6Be7/PC/l6+tRSg/kLFos6PYf3DbDz5ACpDbD4HKD9//8GQgxrTI/8vDORTqw0E5HNSG42wy
u+G4UPqQTEAkQGqdc/5hP9j1B28SoEXXBYCrLIPBHMgKyWyyTMbFnMDj7aocfv5xzA8Q3m1TT85l
tKkP8Ls29c9dyfHS1EP0JkdKw+RD3LrnCBBQLFmsExMtQAy3Jwbjti2cxQD+drlaUd4+yB6dy3G/
W5IBm1NKdOwsuZQjxAvrrk2kp4g53e5VeL9VBYgUgttv7mQCJHBShNradk7plb6K1GlShTjdK126
01Wp4wioiF1tPHzQxK6O/NvyQzb89xAv9Go70NG4iM7aK21oIlHHoYtEXVfKvtHXtPJBeKd1Vms6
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
neeyfVB0JlrWWseg6FLeg6LbpyIoujchYqJbV+QSrF2Wi7UPTi7rKgax+qu05DZZ5bp7uqvNgNx4
daaoTuOnYqLTZEx0zjUuxbtqGPmYiehwyJzEBqtvxWsRy1hf47ApZhuutKE8A/YSj3oBDGflibjp
4tvyzqyvZ3Vx66pBjd22PgDgCRz9bLDijnv/JRLzTusW8+GxD0yI/MjsKao7g2pMTD/OML9K7jAN
5h/LuJan/3ko+5efGeASp6e+sP68zAAjRKEm+poM6NQn9pm+MM/MdyU31PMCOeax1WuOLVf2cpsM
ftPKptudfVVIcD6x+h1tTDOvd3h9qHTpA7P5XfG1HN1EXi6x3HVADKyDCojNv9egQvR3QAPz2d0e
6Iv+wBSslyLtn/dA1R1kyjyTowIv6g06fXp0iOMPT38oqvv/BwJi4+gKZW5kc3RyZWFtCmVuZG9i
agoxNCAwIG9iago8PC9UeXBlIC9YT2JqZWN0Ci9TdWJ0eXBlIC9JbWFnZQovV2lkdGggNjQwCi9I
ZWlnaHQgMzYwCi9Db2xvclNwYWNlIFsvSUNDQmFzZWQgNyAwIFJdCi9CaXRzUGVyQ29tcG9uZW50
IDgKL0ZpbHRlciAvRENURGVjb2RlCi9Db2xvclRyYW5zZm9ybSAwCi9MZW5ndGggNDE5MTg+PiBz
dHJlYW0K/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkM
EQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEU
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAFo
AoADASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIE
AwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJico
KSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZ
mqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6
/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAEC
AxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNE
RUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmq
srO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEA
PwD48oxRQKoQYpQKdinxQTSjMUEsg9UjJ/lTAioq1/Z+odf7PvP+/Df4U9dL1NhldMvmHqIG/wAK
QWKdJV46TqqgZ0q+Gembduf0pw0bWM4/sm/z6fZ2oAz6X8K1YvD2vyHEehakx/692qY+E/E4BJ8P
6jj/AK40AYg60tbK+FfEzKWGgajgf9MTRH4W8SSSPGmh35dACw8vkA0AYxorfPgzxWF3Hw7fgYz9
wdPzp8PgfxdMMx+Hr0j3Cj+ZoCxztArpW8BeMgMnw9dgfVf8aevw+8ZtEJBoFwVPI+df8aAscvRi
tTU9A1vTG23+k3kHuY9w/MVQEE5PFvOf+2Tf4UwIsUVL5M3/ADwm/wC/bf4UotpyM/Z7j/v03+FA
ENFTfZbnOBa3JP8A1xb/AAp5sb3AP2C8/wC/Df4UBYrgZpKuRafqGc/2de7T3+zt/hR/ZmpYyNNv
iD0It2/woHYp0Vd/svUu2mX/AP4Dv/hQuk6sxwNJ1A/S3b/CgVilS4rQTRNbZtqaLqJPp9mb/CpW
8PeIFGToWpD/ALd2oHYycc0YrVbw9r6LubQtSC+v2dqYNE1pjtGi6kT/ANezf4UBYzqSti18NeIr
mQRw6FqBYnHzQlR+tdHbfCjxfPCJDFYQk/wSXA3fyoA4SlxxXbad8MfE95NcQ4sYGgbafNkIDfQ4
5q0nwm8TmQxm40pSO5mOP5UXEef4owa9E/4U/wCLCflm0og9/PP+FV5PhV4sjuo7cjT2MgJDCY7R
j14ouBweKMV3yfCfxa7FV/s8kHBzMRj9KU/CTxaM5Om8dMTE5/Si4HAYo2mvQF+EPi8ru3aaCe3n
HP8AKnr8IPF5OC+mgepmP+FF0B55ijFehv8ACDxYrBVk0x8+krf4U1fhF4udiudOXHrMf8KLgef4
pMV6J/wp7xYBnztM/wC/rf4UJ8HvFjNhp9MT3Mrf4UXQHneKSvQ7j4QeLYsbH02bn+GUj+Yp8Xwd
8VvGGa50uNj/AAmVif5Urgec0uOK9E/4U74rAO650tfT963P6VWn+EvjOKUKlvZzA/xJPwPzFFwO
EAoxXcyfCnxsjlRp9vJ3ytwMVEPhj42JH/EoQZ9Z1p3A4qiuxv8A4a+NbSIyvojSKOvlSBz+VZ58
E+Lwu4+G9Rx7R0BY56iugTwX4teRY18N6jubpmLA/Opj4A8Z/N/xT138vXpQFjmaK6GLwP4vlYqv
hy/yPVMUN4I8Xh9n/COX+7/c4pXHY53FB611MXw88aSltvh+5G3k7iBTJPAXjJPveHrv8MUXCxzN
GK62L4b+NHYL/YrLn+9KBVyL4V+NX2g6fbRk9N9yopiOGor0GH4QeM5B8yadFz/Fcj+grQtvgp4i
c/6Tq2kwDH8Ls/8ASlcNDy7FGK9Rk+C+umLdaazpc5BwVfcmDSxfBLxCQpl1nSY89QCxx+lO4Hlp
FFejad8IPEd3FKzX2nW7xzNFskY/MB/EDjoakl+C/ixBlLvSJfYTkfzFIDzWjivQm+DvjMZ+XTD7
/ah/hUUnwi8aqoIt7B/ULdjii49DgaDXeS/CTxtGufsdm3GcLdLk00fCbxsQD/Z9qM+t0tFxaHC4
9qQ13p+EnjcNj7DaH3F2tNX4TeN2kKGwtVx3N0uD9KAOEoxXep8JPGz/APLlZrj+9drVG8+G3jS1
kdG0ZpSq7v3Uqtke3rRcDj6MVa1CxvbCc29/aT2sw/gmQqf1qsRQAmKSnU00wIX+8abTn+8abUDL
QqWCJ5pY4YY2kkkYKiKMliegFRrXqv7Ouhw3niabWLmNXWwTMQYZ+c9D+FUI6bwB8GLK2tI7/wAX
Fp7qRdwskbCxA/3j3Neo2Ol6XY2Mdnb2kawxrtXgZx71Yd2dzkk56k0mc0yXqItrYg8W6fSnLa2m
7iBfzpozg+lCM+PmH0xQRcebezJx5C/maUW1p3gXP1NAPT1pwOeuKLMYfZrQ8+Qo+jGl+zWef9Qv
HuaAKcO9FgHC3tT/AMsF/HNNFrZgki2iB74HWl3UgNFhii2tDybdDTUitRK6GzjGACGx1FSA4HtS
5zRYBBb2nH+jRD/gNOFvabcG2i/75oU5HNGeKQD40tlGBbQ49NgIpwW3wcW1uP8AtmKjFBODQBKi
WwU4tbf/AL9L/hS4g/594B6fuxUIbPFP6inqBKTEGz5MP/fApwdc42R+3yioQO9HejUCYy9QY0x/
uioLKQRs9sUQFTuA2joaXJBFRyx5njlU4ZeCfalqBe80Ffup/wB8ik83kEhfyFVwQScGlyAOnNGo
FjzTnoMfSgS85wPyqAnOCKWnZjJvNPPT8qXzT14/KoOT6UpzilqIl83nkA/hUfyZOY0Of9kUmMjp
Qc9qLDsLhSeY0P1WlOzP+rjH/ARUeTmlOcZFOzBDyYxwEXP+7Sbkx91R+FNPTpzSDJ6ilZhoSFgR
yox9KAwH8K/lTDnHOaTn04oHYlVu+F/KgsNvIH5VESfWjcSKLASCTHHBpryqqgkd8dKYPbNHbB5F
OzESlgTyB1o3D+6D+FRYPBpcd80WGS7uD/hSbhjnH5VHyMnt3oYd80gJN2DyB+VKW44x+VRHpSDP
50WAk3kDnHPtS+Z24x9Kj9jikINOwEwkIPBH5U4zsFPNV1AOSaUjjNAErTHnJJpPNPfvUODRgnGa
LAWPNY4yaBKw/jqAZpT2Gc0WFYlMmeeKQyAnGOajHcGm4yfelYLEhkXrhfypuVI5VfyppBFI2QOD
RZgOyhz8qn8BTSU/ijT/AL5FNwRySOaQ8nOaLAPAj/uJ/wB8ig7DzsX/AL5FM3LnAIz6Uc4FAhxK
HHyoR/uikIXORGvH+zTX3bQMfWl6jFFgHNsIxsX8qRghVson5VFMyRKXd8Y4pUYNGHVtynoRQBIp
Qgfu149qG2MBuRSAfSmDJ6ClIxQFhRs4IROP9kUEoeAi4+lMJ9BSHoKqwrClUxgxoefSlyi87VH4
UzrmmO+3tnNIdjN8X+GtH8V6VJp+q2yMSp8qYD5427EGvlLxr4bvvCviCfSL8ElDmKXHEidmFfYK
tg8mvLv2lNFhvPCNtrewC4s5ghYdSjdqQ4vofOeKQinGkplFd/vn602nSffP1ptQMuLXuH7N4Is9
Sb1kQfpXh617j+zioNhqIbp5qfyqmSevZw3FLzTQABgCnDp6U0SNaaFHCPPEjEZCs4BpFubQEZvL
fB6fvBzXE+NIgfEsBeGSU/ZvvKcY61z8Ma7LELYzH524L16FLBqcFK5xzxDjJqx6sbyxxn7da4Jw
P3opBf6aAS1/a8HH+tHX0rymGFRFAf7PlH+kH+LpQ0A8tgNPcn7Rnl/1rVYCPcn60+x6udU01Qc6
jajBwf3g4o/tXSlZs6lajHX94OK8nmt8Lc/8S93bzhzu60+5gH+m408k5Xgv16UfUY9w+tPserNq
2kgEHUrUYGT+8HApv9s6NnH9p2udu7/WdvWvLJIRuuv+JeP9SoJL9elI8H71z/Zyk/ZRj5+OlJ4K
K6j+sStseqprejcAanakkZHz9qT+3tCLRBdTtyZM7cHrjrXl1vAxaE/YI1xbn+Pp1p1rCxbT/wDQ
oQFV85fpS+px7lKvLsem/wDCQ6CVQ/2rBhjheTyaB4j0HAb+1rfDNtHXk+leYW8LeXZ4sbcfvW/j
pI4XEcLGxtP+Pk/8tP8A69P6lHuP27PTj4n8OqCTqsPDbeh6+lNbxV4fVpN+qRAK2D8p4NeZtG5h
lItLQf6Tn74onSTy70/ZrMkyqB8w5Ge9CwcWHtmemt4q8ORiQnVIwU+98h4z0pD4u8OKG3amoKrv
P7s8CvNLqOYfbQLax5VOrdfrSzK6vdZhsP8Aj3XuDT+pQH7ZnpX/AAl/h3oNSGQm/wD1Z6etIvjD
w62wDUCSylgBEeRWXoOj6C3hi11LUrK23mDM0xJwF9PpTkj8Dq0W1rAHYdhyfu965HCHM0k9DTml
1NFfGfhw+Xi/ciTO390aYfGvhplT/TZcSNtUiI8mqUI8CjycDTznPl4B/GlV/AoEWz+zyA5EY2nr
3pckf5WF33Lv/Cb+GxGCt3Lt37B+6Oc0Dxx4dIf/AEichG2tiI9aNJsfCmpo50+1s5hC/wA21OFa
vNrmSVUuyJ7JQLsjBXoM9K1oUadRtWasEpSR6S3jjw7GJd00/wC7IB/d+tLJ448PxiUmS4YRgFts
frRqNt4e0/T47nUYLSKKQIC7R5BYjNUv7U8Fp53/AB5kKAZMQ847Vnyxe0WVdls+OtBG4Brk7U3n
930FI3jrQcgZuuU358vtXN6/p12Uvtbs5LSPSXgBiO3DAcDpWdoF7awa5aS6ld272qW5MiCPOeK2
jh6co3RLm07M7RPH2hM0Wz7V+8UsuUxwKb/wsDQmMQWO8JlztPl+lW7M+H7vSBqtta2xtFRm3+SM
gDrxXE+JNR0281LTZdGureK2KsGTysZNY0oRnLl5S5SaVzqF+IOhfuisd5iRyg+Qdaj/AOFjaDt3
eVeH955f3R1rmvDWj6nqsMV3bX1s8FvdHziUwcDnArpR4q8G7fuRkLLs/wCPUcNWs6VNO0VciMpN
aiy/ETRVV8W96wRwjEKOtOl+IWjRmfNpfHyCA2FGOaqaktt4utns/DM8NvPazq07vDtBX0461z1j
pGp6rq+r6XZ6rCJ4GG/chwMHFKFKm0+ZWaLv2Oqk+IejK8yfZbwtEoY8DnNA+IekCRoxZ3ZYReZ0
HSmt4i8O6UkunX6CS6s41S5ZYAdx9c96iutW0rxFDLoujEQX1xAWjlaAAKOvWo9mn9nQdyZfiDpj
Mqrp95lojKOnQUyL4i6UTCTpt6BMCV6dq5ptHv7fxRZ6HNq8RuXtiMiM7eQea6KwvrDwnBa6JrE3
2m8ZWkEiQ5BUnpk1U6dJJcqu2EW+o6L4j6VJ5JXTrz96xUZwMEUq/EbTSiOdLvhul8vBxwfWiLxf
4cvFhhgikV7pzDETAPvdK5jxBpGo+Hxp0V7q4laa8yNiHkZHBpwpwbtJWHJvodM3xJ03Y3/ErvQF
m8r6mkf4kWCJOf7IvW8iQIeeue9R/FtUttN05ll+zZu8ZRPvcVwV9OqpqX/E2nGJU6R/dFXRoU6s
eawXaPQbn4jWUX2j/iUXZ8kKTg8HNLJ8RLNHlB0i6zHEJOvUHtR488tPhusolMeYoT5qJ83atOzv
7TTPA1tqt4jTxRWqOxCDcw6VztQ5bpdbDZlj4i2eVH9jXfzQ+aMHt6dKbF8RbaR4FGi3eZY2kHPT
H4VIPH3h5jGgtbvLweaP3Qxt9KhuPHGiX1mLWGC7ia6hcRMYh8pweapUm/sA3YWH4jW7/Zf+JJdr
9oJ/iztx68U1PiPbskbf2Jd4ebyzyePfpWV4I8VaXo+hWdjd/aruaedysnl9PY5rs/Cut2HiC2nn
sYZI0hl8thIgBz14pVYKm/h0HpY58/EqHymf+wbv5Z/Kxk8+/SnzfEeONLg/2DdHyZQn38bs+lOH
xB0NBIxs7weVceUf3YxnNcxo+kS+JtU120sdVuLfEomBeMnALHgVpTpws3ONkJdjpZfiKqfaI20C
7/cBT1OWz6cU6T4ixpJIg0G5ISASlsnv26U6XxppOkmfTLi1u5Z9ORYppFQfPgAZFMu/EGneKo5f
DVkLm0ubu33rM0YwgHNQ4q93HQew5fiGjOg/sG6+aAyg7v06U23+IqvLar/YFwpnRn5Y4XGevFY+
k6e+jfEfSNNk1Ge5dYAD8nyNkHrVj4lyRxeMdMU3M8TPakYjX5TyetWqdLnSS3DQ0LT4iCdbRjoN
wn2iQpy5+XHfpTB8SB5Su3h+6Ja48nGSMf7XSsHwNoMuu2FvqFrrNyqWF4d6OhzJjBxS+NvE+n67
bWbWxvrT7Ne7Gwn3j/hV+zpufKl6gtzduPiLsjnkGgXLCGYRY39c96S6+Igi+148PXL/AGcr/H9/
P4Vwd5PCLfVC9/fgLeJnCfd5PA9qffzRJNrAbUNQOEjY4Tp06Vt9XpvoVod1N8Q9ss6f8I9c/uoR
KPmPzZxxSD4ifvUQ+H7j5rbzs7/b7vTrXDSTwm5u8X2ofNYqy/J0HHI96WKWA3Vrm91DnT242ex5
+tT9XproLQ7eD4hCWS0/4p25X7SjNnd93GeP0oi+IhkW0P8AwjtyonkMZ+c/Jjv0rhdPlhMukZv7
8gpIACnXr196jtJ4/s+mlb/UDm8YDK9ee/tT+r0uw7I7z/hYzfZ1c+HbgZuPJPznI/2unSnSfEBl
W5K6BcEwSiP75w2e/SuAM8Is2LX2onbf4Pyc59PpTr+aIR6qDf6guLhSdq/dPPAoeGp9g5Uzu5/i
Hsa6H/COzyCBQfv8Nn8KRfH2JXRPD067YPNGX4Pt061w93LCJtTU3uoDbChwE6dOlK0kDXD5vL/J
sAfue3X60vq1PsNQR3CfEN3mhUeHrgCSAy53ng46UR/EN3+yf8U9OPtG7q5+XFcNbSQGaxAvtQLN
aP8AwdeD+tR2U0ONKAu79gXdeV6/Wl9Xp9h8qO6j+IsjRwN/wj0+ZZjGRvPy+/Skf4hyCKR/+Een
yk/lY3nkevSuEgmt/s9sBeajkXxAynXpwfai4mgFteAXeo5F2Mnb0PPT2o9hT6oOVHqfhbxQ2u6t
e2DaY9oLVAwkZiQ/OK6BgK89+GcqnxfqUZuLmRvs2cSDAHI6V6GwxzXFiIqMrIykrMRAM9M1xfxz
CN8MdSXH3XjP/j1dquAeDXIfGpAfhhqwA/uH/wAernEtz5Sam09utMNMsryffP1ptOk++frTagZc
Fe4/s5oTp1+QTxMv8q8OXrXuv7OvGlXx5/16j/x2mxHrAJPODThzSCl7etUiDh/GpU+JogfOz9n/
AIOneufhCZssLd4y1b/jVlXxOm6aWP8A0YHCjPrWBayITZAXdweW6r1r3cN/CR5VV++xsSQ+XbDy
7z/XnqaCkZiz5d3k3PPzUsUislsRd3PMx/hpC6CPi4uj/pPPy10IzuEyR7Lr9xeH/SFzhvrTriNC
b3FrdHJT+KiZ4StyfOu+bhe3SluDERe4lvc7l6CgaYTpGGvP9EuT+5Ufe+lK8SbnzZ3J/wBFGPm/
SknEZe8LPeE+Uvb6UriLc/N6f9GGTSaGmOihXzIGFhP/AMexB+fp14pbWIBrHOny/cfGX6UkRi8y
I7L04tSMfgetJbJF/oOYr0ny2wD260loWhLWHC2QGnyYMjYzJ0ojgAhiY6W+BcnjzKS0RMWW63vC
DK20Z6URRxlIF+zXpH2k8bqLDuJJApt3A0onNyCMyc0+4t8x3YOlgkzLx5nWmukTQvizvWAuv71L
cwoftY+w3n+vX+PrSsO4tzCWN8P7NTovV+tE8GJLoDTocm2X+PrSXUMZ+3j+z7rkJj5+tJd2+Td/
8S+5DfZ153dfamkDlY9H0S3tLnwRbW18iR27W+JVL4AGfWqo8PeDSISJLfKxlUH2j+HvVjRrGC98
B2tjcB4oZbba/wA2Coz61Vi8EeHkEZ8+YlIyinzx0NePpzS1e/Q7U3YdFofgtPJ2vagKDs/0j86B
o/gtVi2Gy4cmP98etNh8FeG08orK5EYOwm4H40ieDPDCtHtlbKMWX/SR1p3XdhqbPhu10e0SZNFE
OxpMymN93zV5fdRyFbsC2sWH2wjlh69TXp/hvStK0eOeHTW3rK+6Q+bv+bFeXXVuPKvCNNUf6X/z
068nmt8H8ciKmyPRPG1jfX3h+CCxs47mUOjFCQAABXKTeHPEbfavL0W3DSIAuWGWPvXYeLNTvtI0
GC6sYI5Zi0abH6YIqn4d8TX97q08Opx2lrbJEGEm/HzVnTdWMW4rQp2b1INbuYIfBcujvPapqUVs
okt2PA5rjxv3xsUsMi156f5xWv4usrmbWdWv49K86zeEbbkt8rcDvWOsLCaMnTrfJsz1k9uldeGg
uW/cynJ3sdz4ULH4dH/UZ8mX7n3K4WDzRFYEPp+CWA6dfau58KRkfDgqYY428qX5AeK4S1hfZYBb
O26t/H936VlQXvz9TWT91Hc/C0udCvSxgLfaW/1f3R8tcGXlELETWAP2znKjpn+dd58LVI0O+UxR
Rf6S2AhyOneuEMUrQufsdmf9M7v7/wA6dFfvpin8KLdpquq6Y97LYalZWxedVJUDp6Guk+HMssvi
zVpJLi3lZ4gx2DBJyMk1zMOl6jqD30VlpVrcMk6llDDp610vw4t5YvF2qRzW9vAyw7SEbJyCODV1
+XklbewQbuYni55F8S6/tubNMYIDrkjp1qz4Hlb/AITOzDXFs2bQghBz0qt4wSQ+Kde2wWR6YLnk
8DrVnwOkg8Z2WY7NQbQ8ofm6dqdv3HyHvI2NSJHxW09fOiwYRlCPmPB6VU+Ibv8A8JZZfvoIwLY5
Djk9as6urf8AC2tO2/ZyBCMsT844PSoPiKrf8JXYGMWxBtz/AKzr17VyUvjh6GvQ5OzuZV/s8rqF
qCs7EEJgnHYcVLearqN8tubzWIZzHfYXeucDI4FMsoZnSyYR2JKTuTtwfyqfUdN1Swt7V722sbcX
F2GjJI+YZ/nXc5RTs9ybaHoPj7SNT1mwtIdMkgSWKcSMZTxjFcxL4M8SuLv/AEmwxIwK89PXtXR/
ETVNR0rS7WfTbmCB3nCO0gGCMdBmuPvPFfieJb4LqljiIrs4HAPrXFQjVcfceg3JJ6nU+PY5bb4d
ukk8cLxLEjPjIyCBU8dndat8NobK0uI/tE9mojkcfLnNQeNnmm+GJnkkt3mliidmk+6SSMmpI7q6
tPhhHeWk8MFxHZApKMbFOaxs/Z263KaMJfBniUSQk6hYbUtjG49W9elYuo2GoaLqWm2N9qdss/lM
x2pkMDnGOKvReJ/E7S24OtWbK1szt8o5bnms2fUdS1G80u5vr3T7iYo6s5AyR7V3Uo1VL3noQ2kU
7O4YrpjHV4mDTuDiL73tXefCGVm03Ut10Lg/bOCFxjjpXB2jzmDTz9o0wf6Sw4Uc9OnvXd/CBna1
1bzHt223gA8kcDg9feli1+7ZUTgbu4ZIr8/2vEAL/wD55dOTxU0uo3do+qS2+v8AkOGTJjQgqPSm
37yr/aii4075b/glRwNx6+9XLXTdU1e81az0/wDs6WfajqpAGBnvWia5LvYfU2z4T8Rags1+mr2h
S9tkaPeDkEgcniremaLqXhvUV8QavqFvJY2loVnWJSWJxjIrHvNf8Uadd3mnNrFpD9jtkVY9oOxg
Bnt0q74b1jVdW8S2OmapqdreWN1bFprfaP3hCk5+lc0o1HFu+g+okWrWWq/E3RtQ0+/Jt54wqxsm
C2ARXQ+KtDvrvxHp2qwzwx2lnH/pEbjJdQSTj8KxtWggsfinodpZJaW1uEXEQUBiTn7tX/HOrahp
/irRraLU4rayuB/pETgfOu7n9Kwkm3Hk00GYPiPxXY302k3Hh/U3sYDcMkqJHsEh46gVzTXRFrL/
AMTtQP7Rx/qv0rtNb0u0157GTwRHpzW9pcn7XhNoBOMYz3xmuNleZIboC605dt+B9wYHXr711UJR
5bdRp9BNRuH8rVyNaA23KY/dfc5PFSX92fP1cf2yBtgQ/wCr+50pL+WbbrCi900ESpjcowPrxT7u
SYS6oFu9Nx9lRhlQcdOTx0rfoVcbLdsbt/8AicgH+zQw/dew+akguSZbANrmd1i54i68HmnK8v2r
i807DabkgqM5x16dKLSWYz6X/pmnZa1fonXr046UmK3Uh0+53f2Mf7bByZBjyj83Jpltcr5FkTrg
JF8QR5XXkcVLYTzEaPm800/vnB+QYPPbio0eY20Dte6aD9vIOEHr06VLKC4u2W2uT/beNt+Bnyu3
pTtSugv9sAawRiVDnys7fai7lmS0vwL7TRtvFwNg6Ht0p9/NNv1gm804bdhAKDK/XilzDQt/df6R
qWNYOfsiHHl/d6c00XQa5jxq5BOnZx5R9PvVJcTu1xdn7Xp2z7CpHycjp1oimcT25N3YfNYHA2jP
Tr06U0ykMs7xjLpZOsFi1u4/1WN3Xmo9OnCpprjWNxe4ZSfLxv56VLazSs2lMLzTwGRwQEHPXpxU
VpPKYdNze6ccXbA4TryOnHWh6jsN+0Mtugl1nG2+OG8rr7Ul5dFYNQB1lgRcr/yy+77U555RayO1
9p+RfYyEHA9OnWi+mlzqn+m2A2TJjKDjnvxTBxXQ6n4cTb/G1+n20zn7GTsK4xyK9HPSvN/h9K7e
PJw1xayA2ROI1w3QV6SfTvXnYr4jCasxqYzjFcr8Ykz8MtZ/3FP/AI9XUqOc1zfxYUt8NtbB/wCe
AP61yMlbnyS/U/WmGnv1ppqhlaT75+tNp0n3z9abUFF1fevd/wBndT/Yt2f+ngf+g14QK96/Z6BH
h24PrdYz/wABqmI9TOAeKVcDI5pOmOKfgkYNNEHB+NH2eJ1H2gJi2GF25z1rDtZvms8X/wDez8nW
uq8S6Vqd3r32i2SAxCAJlzyTzWbb+G9cQ2+RaAR53HP/ANavYw+Ipxgk2edVpSc20jFgmYpa5vif
3p/g60CbMQU3r/8AHx/crbj8Na4qwgtZnY5Y4bt+VOXwzrgRf3tkv77f17flW/1ql3IVGfYxJJxs
nxfS/wDHwOidOtLcTANdk303DqMBelbjeGdcKyD7RaAtLuH+7+VSSeF9ccXBW5tAJGBXnsPwpfWq
XcPYz7HPTvl7rF7cfLGvRfpStMgkmBu7kKLUHheldBJ4Y1xnuD9stV8xQF9sUo8K67+9zf2uHi2g
YP8AhS+t0v5hqlPsc/HJGJkxdXGPshIO3GevWltnjY2Tfa7vd5T4+X69a6JPCutFl3ajbACHZ0PW
iPwlrC+Ru1K3+RCpwDgml9ao/wAxXsp9jmraRD9hUXF3w7YyvWmpJGI7c+dfc3B7cmupg8I6uq2+
dVtz5bEnAPNNj8H6sFjB1eIFJSzYU8j0p/XKPcXsZ9jly0RgbEt8Abvkf57Utz5Xl3fzX2fPXOP6
V1I8GaoYyp1mMZm8zIQ8D0qRvBuousoGtAF5A4Ow8D0oWModxqjPqcld+Xm+P+nH7v8AkU65WNje
Erf/APHuvfGfpXVXHgvUZDOBrYAkxgbDxilfwVess+dcP7yMIPkJ24p/XaK6jVGfY2tJsE1DwFbW
JaaJJrYIW/iXms9fAFkjRv8A2nenZGUHI71EPBt8Tzr84XyBFgA4z69aevgu9Bi/4qG4OyMp908+
/WvPdSCbcZ7nQk3o0Oj8A6fGYF/tC8IjBC/MO9Knw+02MQ/6fefu3LDLDnNRJ4JugYGOv3J8vIPH
3s/jSxeB5gIQ+vXbeW5b7v3s9utHtV/z8/Arl8je8M6FbaDFPHbzPKJpN7GRhkHFeW3cCFL0GwvC
32zPB+9yf0rtF8DOAP8Aie3ZxLvzt/TrQ/gNWSQHW7sh5RJwo4PpWlCtSpycpSvciUZOysWPiQEP
hSBTE8x8yM7Ef5hxXCXkKE3x/s24z5a5+brXaS+A1kEwOt3Z81gx+UcY9KdL4Ct3NwW1m8/fKARt
HarpYijTVrilCcifVUU/DIW3lkkWi5hD/N1rk9D0y3vtas7W4tJoYXtCryeZjaMV0r+A7V2dv7Xv
stEIzwOAO9L/AMIHaiRWOrXpKxeX0HSlTxFGCaUtynCTN3TtM07T9CGj29wDbFWX5pgWwevNcR4k
0XT9J1DTbbTbeS5iO5i5m3bT+FbC+ArKPym/tO9by1Kjpg5p0XgKyCwEalfYiYkdOc1jSq0qc+bm
ZbTatYwfDOtX+i2wtLXSo9lzdkSb2yQDxmuj/wCEN8LlSpmPMvmHF0B81RjwDp6xIg1C+ISXzO2c
+lI3w/0xkcG9vTmXzM5Gc1VSvSm7xk0JRkugaklt4Qt5r/w+kV3PdTKksckwfA9eK52y1fUdL1bV
tVttMhNxPt3FnOGz14zXSv4A0tknX7XeDzGDMQRxj0pZPAGlO0xa9v8A96AG+cdqdPEUIp31bBqT
Y4eHfDmrI+qak0cd9eRK10oudoBx6dqbdaToOhxSaxozQzalbW5ECtcbgR9KWX4f6RIZd1xffvIw
h+cdBSD4faMZA4uL0EQ+Vww6Vl7Wnf4nYuzOYfVtTufEOn61NploL1bc4YPwCM9s10ekxab4nsbT
V/Ea20N+heNESbaAufTPNTJ8P9HR4SLm+zDGUX5x0PrSR/D3RIzARNenySSuXHetKmIoSjZaMUYu
+o6Lw34OgCeVLCCrFkAuuC3071yeuanqmrQW6XlhZFba62xbWxgZxnr1rq0+H+hL5WJL3EUhkUeY
Ov5UjeANDZGUyXvM3m58znNZ061KLvJtltMh+J01rd6HaxW7Wt40VwpdTIPl4riLy3mJ1IDT7Mg7
Cv7wc/Xmu8f4faDIkyM18RLIHb953FSS+APD8jTktefv8bx5npWtLF0acbK5Dg2yv4mubaX4b/Y4
3s5btLaLNuZR2Iq5o0ml3Hgu00vUprONWtsSwCUDC1FJ8P8Aw+3mn/TA0kYjb972oTwBoCuH/wBL
3CHyv9b/AA1hKrRcWrve5evUfFoPgb9yyNZlliKoPtP8HeoToPgaOGJ7b7EZY0c23+k5+bHb15p8
fgDw+jQuBd7okMa5l4waW38A+HozbbEucwZKHzO5oVWmteZjauedWsEptrHNhYgi7bID8L7jnrXa
/C+6tdPj1T7dJZWYkuxsAkA39f1q7H8P9BRYVVbsLFKZV/e/xGk/4V54d8t1aO6+abzSPO/i9a6K
uLpVIuOpKizg9SgmaTVlSxsGBvtykuPmGTyau2mo6ro2oavfadbafHN5SKpcg5GRnPNde/gDQJRc
b47sGZw7Hzu46VJL4B0Cb7SXiuf9IVVkxKeQKTxdK1i0RQWPhPUrf7frRsP7RurdXvB52OcD9KS5
svDGl276loTWK6rBasbMibdxjjjPTrU3/CA+HgzuIrnc0XlEmb+GkTwD4ezG5iuQUhMSgS/wmub2
tO+7A5Sw1LUNT8W6BqeqJp/mL/rJVYAqAT0rT+I1xb3+uaNcWDWF5EoZWcuCVOe1bMXgDw2gt8Q3
IMAIQ+ceh60kfw+8NR+QFhuR5Ll1zMeprZ4ii5KS6CVzi9C1jW9Es2j02PT4RNe/vhuByPz61qeP
LDQItMWTQotOkuHvFa5HmZAJBP8AOt//AIV74a8sAQ3JVZvNx5x+9SyeAPDLRzKbe5xNIJH/AHx6
0pYik5KSGnY87voJ3OrH7Fpx5QjMg557065SUzagfsmm4azT+Icnjr7V6FJ4A8NyG43wXB88DzP3
x5x0obwD4ckkkd4bn95EImxKeVFafXaY0efxxTm6jb7Hp/8AyDCPvD06fSiyikzpJ+y6cP3EgPzj
I69PavQl8BeG0kRhDcZWHyBiY/d/xoh8B+HYZLVo4LjdbKyx5lPAPX+dJ4uDK5keb2Mcwg0sfZNN
GLlweRwPb3pixyiyANnpg26hn7wxj1+tekw+AvDkccCrb3B+zymRD5x4Y01/h94bMBjMNxjzvO/1
p+9SeLgHMjzq9gkFvqQFnpn/AB9Iwyw5HPJp94szSax/oWm/NHGQGfrz3r0Cf4f+G5FuA0Fx+/cM
/wC+PJFOl8AeG5jOzQ3OZlCyYmPIHSpeKgxKZwE0U32icx2mmbXsB/EOuB19qjgjmM1kPsumgGxY
Ehh78D2r0RvAHhtZN3lXJZofKJ84/d9KRPAXhtWhdLe43QxmNCZj0PrSWKgiuex51YRT/wDEqP2f
TxguMbhxyelNtUlNtZv9l01Ct6eAw45H616LF4C8NxfZgtvPm3YmM+ceCetNXwD4cVEX7PcELMZQ
POPDU/rUR+0R51Kkwguh9n04n7aDywx9frT76OUNqwFvpxyyHDEc8/xV6G/w/wDDUqyq9tPtkkEj
fvj94Uy68C+G3lnDwTA3RAf96fmxT+twGqkTD+Hquvjwl4rRQ9icGMjd0H6V6YSD1rntG8LaTpes
rqVpHMtwsRi3F8jbjGMV0B9hXNVqKbujOck3oJjnI5FYHxMyfh1ro65tT/OuhX6VifERd3gHXF/6
c2NYslHx6/U001JJ94+tR0xlaT75+tNp0n32+tNqCi6vavf/ANntceGJiR1vMf8AjteADtX0H+z6
P+KUk97s/wDoNNknphHOadjA7U1mOenNP7VRJXcYlyRzigjOM9KbcXMEc/lyTxI2MkM4BxUQvbMs
MXdvg9P3g5o5WyG0WE2kAgYAp4A9KrLe2O0H7ZbHPTEgpy6hYbQft1t1wP3g60ckuwcyLABBzxTg
ByeOKq/2jp4BzfW2M4/1g60jalpoBBv7YFTg/vBxT9nPsLmXctg/NtPcU8YJyCOBVFtS03k/2jbA
qORv6Uf2npg3Z1C2yFyfn6Cn7KfYOddy+ME8gHjpS8Eg4wcdKoDWNKBAOo24+XcPm6j1po1nSt6k
6lbgspK/N1FHsZ9h88e5ogcelA5AAI4rPGuaQQmNStsPnb83WmprukHB/tS2AZioPuKPY1P5WL2k
e5pjAyaXk554+lZZ1/Rgu7+04CN+3I9aWXxDosSkPqUIwcfjR7GfYOePc1BkDigA7cGsqTxHokYd
W1KEFcbjg8UreJdCVW/4mUfyKGbg8A1X1ef8rD2ke5rjp16CnE5Uc4rEbxNoXT+0o9wXeRtPSlHi
fQvkH9oLlkLLhTyKPq9T+Vj9pHubCqVxnkmnEZwcmudsfFmkuMXF+hLOTCVU/MvvUieMPDx8s/b8
+YxVfkPWhYeq/ssPaQ7m+oIT8aQ+lYH/AAmXh/arC9YgyeWMJ3pp8Y+HlLk3j4V9h/d96f1Wr/KL
2kH1OhJwKTqfSsGXxp4cQS5vJB5ZCsPL6U1/Gnh2NpQ93MfKUFv3frT+q1f5R+0j3OiGcED0pRk8
YJ4rm28beHQxX7RLlU3nEfahfG3h4kKLifJjMg/d9qX1St/KHtI9zowBwDmlzjiubj8c+HmaECa4
zKCV/d9hTR448PyLEY5rjEjFVzH1Io+q1v5R88e50q4yRk5zmnk4PWuUTx14f+RhLcENJsA8vnNK
3j7w7saQtdYWTyz+770fVKvYbnFdTqumaTB5rlpfHugRmck3RETBWwg6mhvHugqZR/pOYlBb5R0N
L6pWXQXPE6vt1zSAc8E1yp8d6ErOgW6LKnmHKjoaF8f6FvCbLsEx7/ujpR9Vq9g9ojqzkHuaBjiu
TT4g6FIYQqXY81Sy5QdBTYviBoTNCyw3uJWKqNg7UfVKvYPaR7nWEEd6Q4I75rkx8Q9BdY3EF588
xj+6OCKH+IOhCJ2EN58knlngcmn9Uq9hqaZ1Y3ZOAcetKoOTnPrXKS/EDRYo7hjDdnyWCsAoyc+l
Nk+IOhxmceRe/ulDHKjnPpTWDqvoHOjr2OKbgE9CeK5J/iBo+XC292SIvNPyjpQnj/RWaMG3vfni
MgOB09KPqVbsL2kTrQORlTjtQBjBHArkI/iFozmBBbXv70EgYHGPWiP4haPIIQtpffvnKDIHGKPq
dXsHOjr84XknrR2x79649fiFpBRSLS9wZvKwQOtNk+IWkokpNpffupRGcAck0LB1ew/aI7EADI55
NByCcDiuNk+IOlwfaw9ndlbcrkjHOafL8QtIVpgbK9/dwiU8DnPYU3g6vYXtEdiMkDtxSMOe9cgn
xD0gsqixvf8AUGXt0pIviFpErW4WxvB5qM4z2x2/SpeEqroPmR2GBwOeaMDArjIfiNpEgtcWF8vn
sVHA4xSL8RdJaJJfsN6A8xhAwOvrR9Vqdir3OzIPIxSDjPymuOk+IukCKR/sF8fLmER6dfakm+I2
jxfas2F8fs5APT5s+lH1Wp2Fc7IjjoaMgdCRXHP8RtIR51awvj5UQkzgcg44+vNIfiLoxk2fYL3J
g80cDken1pfVanYdzsSPnBwfY0vOPrXGxfETSGa3H2K9XzYyy9OMev5UyH4j6TMLU/2ffAXDlF6c
Y9aPq1TsB2eSOmaBmuM/4WRo4RWWxvmDTeT0HB/wpJfiRo6Rzt/Z18fJlEZGOpPcUfVp9gsdmcnJ
xxSqSG9sVxtx8RdKi+1g2F9/o23cOOc+lOb4haSJJQbG8HlwiXt82ccfXmj6vPsFjr23Z6U0A+4r
kl+IWlNLGn2C9zJAZgcDp6fWmQ/EXSZTaAWF6puQxXOPlx60fV59h2Z2Bwo75pjgtjA79fSuPT4i
aXLHAyadffvZjEOBwfU0j/EXSo45HbT735JvKIGOT60ewn2Fys7OmMiMVZhkr90+lcdcfEXSoftB
Njev5DAEDHOfSny/EPSVkuE+wXv7mISdByD2pewl2Hys7GLIlH0qVgT7GuV0LxnYanrVlp0Nndo9
1HvV3HCjGea6wipdNx3JsIM4GayfHC7vBOtgjrZv/KtZeeKzvFoLeEtXXHW0k/lUMa3PjSThjUdS
TD5zUdNlFaT77fWm06T/AFjfWm1Iy8vUV9B/ABR/wipJJ/4+m/8AQa+fF619DfAAEeFM8Y+1N/6D
TexJ6SaXnFGPWl5xVIRxGt2aX3joWzxybJIQGdWxjg1Y/wCEY0u2aEPPOFU7Fy3JJpbgKfiREMS7
vLHI+7901u3djHczRTTM22E7wo9fWt6lWUUlFmEYJttmQng/Sl8sBrn92SRl6cPB2lYVd1z8rbx+
8710UZ8wKwxg1IADWar1O5Xs4voc0PB+kEFf9J+Z95/ed6V/B2jMXB+0He24/vO9XfEms/2MtuUt
TcGVypAOMD1pPD+ry6rc3StZNbpDwGbPzfnWyddw5r6GdqadrFV/CGkOJMxznzMBv3npUjeENGYO
THP8ybTiTtV/xBqD6TprXUVo904cKI1zznvxWFJ4vvN0qJorlo4w+MnJPpinT9vUV4sUvZxdmjRX
wjo2Q3kSEiPYD5h4FRv4T0jfCy2zHaCvMh6GtBtSnXwz/av2NvtHk7/s/Oc56etYa+LL8ywxnRSr
vGWwc5/KiCrzbs9vMcnTjui9D4R0UGE/ZnAjzhfMPepU8JaIgTFmSEbco8w8Grnhy/uNR0sXdzZm
0l3MPLOeg781U8Qa1d2V1aR2Nj9sSXPmMuWCflUKVZy5eb8R2glewDwloRUL9iON+/75609vCmgk
MHsA3zbjlz1qTw1ql7qMdw19p5tPLkCxjBG4evNR+F9Xu9VuryK6tkgW3farKfvckc1TVbX3th+5
2FbwtoLCTOnqQ+C3zHrTm8K6CTJu02P5gAfmPIpmg6vd3+u6hZzWiRwWxOxweWwcVvnkHHSs6k6t
N2bHGMJLYxR4W0Atk6bFyu3qelOTwzoIZWGlwDau0dela+Oag1OZ7XSrq5hVWkiiLoG6EioVWpJ2
uVyRS2KKeGtAXZjS7cbAQuM8ZpF8OaCioBpVt8hJHB4p3hLULvVdEivb2NIpmZhtQcYBrV27hgiq
qSqQk4tijGLV0jKXw7oBjG3SrUANuHy96cfDuhnIOlWpycn5ep9a1UTAwB+FKF5yeKz9tPuXyR7G
U3h7RMsP7KtTv5bKdacdA0Ys5bS7Q7xg/J1rTOCeBQfcUe0n3DlXYzDoOigsRpVnkrtP7vtTl0PR
wB/xK7Pdjb/qxwPStDAJ4pwGDgntR7WfcfLEz10XSRtxpdmNg4/dDgUv9jaQoTbploNnT92OK0CB
680YxjBpe0l3DlRnpo+lDAGl2WAcj90ODTjpOl8j+zLPk5P7odavHI6AUpHHbNL2ku4+VFE6TpmG
zptmdxyf3I5pTpemZOdNs+Rz+5WrmOvrWP41vr7TvDVxd6fLFFcKygM4GME+9XBznJRT3E7RVy82
l6buJ+wWZyMEiIdPSlXTtOOD9htQQMf6odK5658RhfCBeDVLQ6yLYORxw2eeOlaGk3GrXfgtbgSx
yao8LFHGNpft7VtOhVpq8n1sSpRlsaC6bp3yldPtBt4X90OBTl0/T9yn7DaDHT90OK4h9U8c29/Y
2N1cWy3EiEsmFyxPSup8Lf28NKmOvtGLwOxTbjG3HHSnVoShFS5riUk+hd+wWGeLG0GDniFetB0+
wKlfsVr1yT5K9axPh1qmo6laX76pdxXDxT7YygGAOai8B6pqWpXesJf3kdwsEuIlUD5Bk0pUKkea
72GpJ2Oh+w2Xz5tLU565iHNBsbFiSbS256/uhzVogEHpTdo3HjHFc3PLuXYgNnZHLfZbfOMcRCoo
obBpWjW3tjIi8jyhwKvEZzTdgyCAM+tHPLuFkV/sdpwDZ23HT92KT7Ha/KBaQcHj92KtcHHtTcgn
rjmhzl3CyK62dqAVFrADnP8AqxQbW3UEfZrfk5P7sc1aHPekPHcEUc8u4WKv2W1+fNtbnOM/uhzU
n2S15zbwHIwf3Q5p5XkkHrUg+vajml3BIgFtbDGLaAcY4jHSkW3tC3FvCccf6scVZyehNMCAPkE5
NLml3CxEltbgA/ZoOOn7scUfZLbqLeEAHP8AqxXK/EDUtWsNW0eLT9QW1S4Yo6H/AJaHIqXSNQ1H
QYJT401OMG4n22jDnj04rq9jJwUr79BLex0htLc5zbwHnP8AqxSi0tstm2h565iFZni+HXbjTIk8
N3KQ3fmhmZjgFMdK5CK+8Z3+sarpdlrMH2q3QFUOBsIIB5xRRouom+a1ht6noDW1uzYNtBkj/nmK
U2tvlT9mgyB/zzFULmLW28I/Z4bhF1n7OoMuePM7nNcYb3xlD4htNEn1iEXklrkx8EF8HBzinSou
pf3thM7/AOy2rYzawDHT90Kd9nt+MWsGB/0zFZ/hhNXtdEH/AAkU6S3aO7vIpyNg5HSsnVL7U9eN
pd+DdTja2gcpd7vlBPBA5HpWapycmk9F1GjpltrfobeHrn/Vika3t8MBBDgnP+rFZHg2DxFDLeL4
huUnDyKYNpBwO4rJ8Gajqd94n1uxu9U8+K2fMUY6x/P0p+zbvZ3sB1r2sLZJt4Du6kxjmj7Pb/8A
PvBnGP8AViuX0bVdSk+JGp6XNqay2caMY7fHKEYrrjxz3qKkXC13uBX+yWygEW8O4DAPljpTfslu
AuLaH5f+mYq03QcdRXOeKYPE0t/ZPoV0kMCKROrMBuOetKHvO17CNkW1tj5YIuTyPLFBtrfH/HtB
/wB+xXnWu3vjTQ7a2bUtZijaa6wpUg7k446V6X1APYgHP4VdSk4JO97lWsQG2t8ki3hz7RikNvAS
cwxHI/uCpz1zRycnjgVkm7knC3Yjh+MGnIlyUDRDEITCn5TXfk5rhNado/ivpCieJQyLmMr8xyD0
Nd2etdVVe5F+QwHJ4GKpeIl3eG9UB72kn/oJq8PWq2sDfoeoDPW2k/8AQTXIwjufFdxnzGqKp7of
vn+tQUyitJ99vrTadJ99vrTakZeXrX0R8Awf+ETj7D7S+f8Avmvnheor6J+A6/8AFIQ5OP8ASJPx
4qpbCPR880HuaBg0GmiDkJ3H/CyUAlfPljKgfL9011Yx2yRXLs2fiTt88AeUP3e3/Z9a6cc+wrSt
09DOO7HoAABjilIyB2pB0H6U9cjg1iizkviIUVdODvKuZTygz2pXlh8VwyWFrJcWItGV3kx9/tR8
RXVV04G4MW6YjgZzxXV20KRx4UKAVHIUDNdzqKFGPc5+W82EEYSFI9xJRAu498cZrltJCn4i6k2Z
ciM8n7o4Fb+s6nb6RYm7vN/lBwnyjnJrkdO1uzg8UX+ovPKYZI8rEB64ow0ZOMmuw6rSsjvvTryK
5G/2n4l2I/ek+UOn3eh611NlMlzaR3CAhZF3AHqK5a/kT/hZlonnOD5SjYBweDWeFdpv0Y6i0R0+
osf7NnwWJ8l+B16Guf8AhmFGgyMBKCZznf1PFdDeRF7SWJWIMiMm70yOtczY3cPg63g02+llu2uX
Miuq429sUqXvQlBbsclaSfQ64AZBPPPevN9C1n+xbjUpodOublp7jaRk4HzHpXa+HNctdbiuJLeK
SJYJAh39z7Vg/DZ42v8AWCkkkhEoyGHA+Y9K3w69nGamianvtWI/AREnijWJxbzxGRdxEh4GT0Fd
xjjiuL8FvGfF+uBJJnO9shh8o+btXacg81jjXeordkXRVohg+lUvEKr/AGBfhwSDA3A4NX81Q8SY
GgagWLAfZ2zjr+Fc9P4kaS2M34cx7PC0CrG6ASPwxyetdEPu5xXN/Dcg+EbcxmX77/6zr1roY8lf
n4rXFfxWTS+FD8/WgHvQAKXjPFcxoIT97ignPbFKQOeetIeFOOtMBAQM8daUdcYoABPNKeCM0gDJ
4AGc07kDOOaB9KVTzk0DGA7hn3pxGR+NMCqpwo6mnY45z1oEOJwK534jIzeEbsCFZfmT5WOB1roD
x2zXP/ENTN4QvEEEs5JX93H9481th3arH1JqaxZwL6XfiGS7bRFFsLP/AFxb5fpmvRvh+h/4Q+w/
dqnysdqnI61QuI3f4U+X9lmLfYgvk4O/r0qbwlJJYfD6KVbOVZYYnYQODuJz0x1r0sXW9tTa7Mwp
Q5HczfFqyf8ACwdDkWFD8gyzHkc12LF2kMTgEEHJ6cV5rf6nqGpa1pOrTeH7pJYQcqFbAwcjNdt4
V1W91fTJrm9057GVZGXy2BBYY6jNY4ii1ShqtCoS95mFcBtCiiTwbaw3IuLnF2FO8L7+3et7QbDR
rK5un0lojNK265Cybju9x25zWN8J7d7aDVFksp7XdcZAlBG7k8jNR/Dy3kt9a195NOmtg82VdwQH
+Y8iirGNpRvt+JUejsdqw7HFJ/EQBxigfMppa802EPNGegHNGDzSKM4wOPWiwAAfQCj0GB1oHAoG
MehosA1hk0hU8+lOA7dTR68UAB79KFPoBikP0pcDj1oAfg8c00duOaVecDFAGSD6U7COE+KIcano
EkUUDssx5kPI5GMe9aGl6fqPiCO4j8aaZEwt5g9ng4GO5479Kp/FKymurrRXttNlvTFPlimf3WSO
Tiu33bj06cE13yq8tCCW+pK+JgmF4xjGAPauF8NK6/FPXBsgCmNvmU/MeR1rpfFt/qOmaWLnTLA3
s/mqpiwTx68VwVvda7Y+JdR1228Nzm4mhGSynaxOMgCjCU7xk290DZ6mw2nOOMda4TWRJH8XNKfb
CUaFQzE/P0PSuu0K5ub7RrW6u7f7Ncyx7pIuRtPpXL69YzP8S9Iv10+V440UNcAEqpwetZ4ZqFRp
9mN3OvugGtZlABBicY/A1xnweDDQ9RSSOBMXnSIgj7tds6iSN1IyrgqfoeK4u5tpfBccFv4Z0p7p
LycvcBiXK9Bn2pUWnGVPqx9bnaIFLgcZ3CvLLJ/ENv4p18+H7SzkuvN5HG4ru712vhHWNX1O9vY9
U0o2McDL5L7SN4zzWJ4Rs7m3+IevSyadNBFKG2XDA7ZPmzxWlBexc07bCepS8Ly3h+I9zLqMFtFc
m1bzvLPzbsDrXoKsxjViOfSuLsrGeP4s3d0dNlW3aFv9JIO1vlHFdv6dKjFyUnFrsAg5rk/G2tat
pGpaVHprwCO5JEgkAyecDGa63bg5rhvihZ3NzeaLNb6ZJeeTISSgJ2cg84qMNy+0XMMyvEdp421m
0VNQ0a3kaG53RgbRhfXrXpEe7yEz97YMj046Vwk3i3xf9mlY+F2Libao8s8r613cTF4Udl2syAsv
oSORWmJcuVJ2t5BfQWggdc0dTwaD0zXIhbnE+Jww+JuhOqQ7cKGLH5x16V3ZGO3euB8Wof8AhYug
SfZg+Nv7zd93k130mMkD1612Vl+7h6AITyBUOpDOlXoxnNtJ/wCgmpvqOaZdqTYXXvA//oJrjBHx
Tef8fMg/2jUFWb8Yu5R/tn+dVqplFWT77fWm06T77fWm1BRfXqM+tfRnwLwPCdr7zy/yr5zUcivo
34GgDwjaE9fNl/lVSEehA81IcEe9RgZOacQc0Ig5IEt8SSN8WNn3T977tdSoPFcsoP8Awsljsi+5
jd/F92uq5AC+orat09DKHUp3mq2Fjcx29zciOWQblGCeKrjxLox2YvgdzYHyHrWB41Vj4gs8LEcQ
nOTjvXPw+dst/ksx+8PcZrsoYOE4KTMJ15RbSO3u9b8OXKqZp4pir7U3xZ2tVg+KdGSM77z7jBDt
Q9a8/USbF+W0J8/2/wA5p0hkKTErZD9+MdK2+owfUyeImd3e694duEkjuZhMkZBZWiyAe1Qzav4T
UyfLDuVQW/0ftXGziQJe5+yD5lx09e9E2/N0Q1mR5S9h14qlgoLqw9vJncx+J9CiAhimZVWPeMR8
BaaniPw956S+ZmYruWTyecfWuIcuHbD2mPs3pSKX3QfvLT/UHOB9aPqFMf1iR3g8XaGxQC4k+fJH
yelQt4o8OTtE0js5JKpvhB/nXEQFw9ofNtTlG4ArrvAWnWV7orzXdvaXMizkI2zOBisq2FpUo8xp
CrKbsWoPFvh+OEeUXRTJswkQGTSJ4u8Pwb9hkQB9rbYwCTWqNE0hQP8AiWWoOc/6sdaf/Yukgc6d
anJzzGOTXH7Sj2f3m3LPuYzeL/D8HnOnmhlYBysYGc/zqR/GuhJ5uWuD5ahj8o71rDRtL5P9nWvJ
yf3Q5px0fSwD/wAS+0weD+6HNL2lD+VjUancx28a6LvK/wCkZEfmE7R0ok8a6G4VWFwwkjLcqOlb
K6XpwJxYWoyMf6oVImnaepz9htjxgfuxwKPaUP5R8s+5gR+NdD2wJHHOokBKgKAOKih8d6ORH+7u
SsshCnA610qafp/BFjajHT90OKb/AGfY7gps7bC9B5YwKftKD+z+IuWa6mAvjrSWRWWC6IeXyxwO
tdXtP4Vw/wARUhtG0dbdobcNc8hUA3ciu69s5orwgqcZxVrjptttNkMT75HTYwCcZI61Jt5JpTn1
pQDzzXIbCY+asDXfFNppOrHTprS4lcQ+aXTGMVvnd65rzzx2+zxew+1mL/QwSuM9jXZgaUatXlls
Y15OMbo0ovHmnM8CmxvMzglSccY9aE+IGmssH+gXf7xyg5HFXfhukU/hWCWVkuHEj4kZBnr0rovs
9vgAQQjH/TMVdd0ac3FQ2FDnkr3OPPxA0/Ab+zbvBl8vqPzpZfiBp6JKw067bZIEOD3rsRDCBjyo
sdf9WKRoYjz5MOM5+4Kx9rR/kL5Zdzjp/H9ionI027/dEdD1zQ3xAso5Jh/Zd0RHGH4PXPauzEcO
T+5j56/IKUxRZP7qPkf3BTVah/J+IuSXc45vH1tkf8Su7/1XmDB/TpTU+INszRqNJusvGXzu6e3S
u08uPAPlxgf7ooSKIH5Y4wP90U/b0f5PxHyS7nGW/wAQI5pbWNNJuwZyQMtjH6U6bx5Es0avo9yW
Mpj4bOMd+ldnsTI+VAB0+UUu1em1P++RQ69L+QXJLucO3xAiCF/7FuyPN8v7369KJPiBEqTn+xbs
+U4XGT82e44rttiAkFE/75FOKqeqr/3yKPb0v5PxDln3OIm+IEcUk6nRLkmIA8E/Nn04pH8foGk2
6JdHZEH6nn26V27Af3Vyf9kUAKATtU/gKft6X8g+WXc4lfHoaRFGiXIEkJlySeMdulMj8eiU22ND
ul80E9T8uPwruVVfRen90Um1eOB+QqfbUv5B8su5wyePt6wH+wrrEjlcEnjHfpTT8QHMYb+wrhd0
/lAsxH49K7sqoxwMD2rhPi5sW20d2llh/wBKPEa9enWt8PKjUmocm5E1JK9zuSmMcc8Go0VssW9e
MelSsDgHJztH8qTHBwDXnzVpNGy2EA5OaVwo5z2pO+DSle3WoA5zXfFB0nV4dPGnvcq8Xmb1OMde
KzIPiAzLag6DMvnuy8sflxVH4hMsfi+wUzTxsbU7VQZB61ytnJG0emn7ZesfPbGV6+x9q+jweCoz
oxlJanLOpJSsjtU+ILmFX/sCf55/K++ePfpSyfECWKO4P9gSkwzCPAfk579K4XfGtqmLy8wL70/T
6U66kg8nUf8AS77P2pckL069Paun+z6HSJPtJHcT/EKeJ7vdoMrrBtIKseQfwp8vj+RHmX+w7g7I
RKP3nXPauGvGh36qftd6CI0JAXp06Us8kZu5iLy9H+gKTx2wP1o+oUf5QVWR20fj8lkT+wbj54DN
nf7dOlNh+IDytaD+wJVWdWJJc/LiuIhlj8y0xeXuTZsACvUev1pllNCH0s/a7xlw4xt69etS8vov
oX7VtHcQePnkFs39gzqJpSh+f7uO9H/CwXEBk/sKcEXHlEFj/wB9Vw8Dw+RYN9svgPtbAcck8dfa
o55YxYzN9rvMC+Gfl/zxSWAo9ilM7258fzRfaT/wj90xhkCgDd82e/SnXHjydXuR/wAI/cnyUDKf
m+fPbpXbxY8lCOmxe3tSMAc5FeJOrTTtyGqucl/wl8rac13/AGXJlEDGLndyOnSqsfjqcyQo3h+4
HmRFyeflxnjpXbFE6hR09KMDgED8qzVWH8o2jhofHsz/AGYt4fuF81yp+98uPwqMfEKfYjf8I9c8
zeWR83A9eld4FHYCmsBjAAz9KpVqf8grHDXHj6VElK+HrwlJAmPm59xxRJ46uENwP+EeuSYsEdfm
z+FdyQOcY/Km7RnJo9tT/kA4l/HUiGVT4fucLCJATnk+ldL4b1D+19Ft9R8hrczA5jJ+7g4qHxoi
N4V1EMXUCLOUHzdR0qn8N2DeDLEqzsFLjL9T8xrSXs50eZKzuSrpmP45jVfHXh+QwzOdy4dTwvzd
67+TBdh9ea4D4hsqeK/D7mSZfnXATofnHWvQnxvIXHJpVf4UCiIg9v1oclrWdWxzE38jT296XbmG
X3Rv5VyMD4o1VcahOP8Apo386pmr+uDbq10vpK3/AKEaoGmWVZP9Y31ptOk++31ptQMvp1H1r6N+
COf+ET08Dp5kpP5V85py3419H/BPC+EbD1LS1UhHfjrUgIAximA/hS44NCIZyMKk/EmVxDyE/wBZ
n/Z9K6vg8t1Hoa5W3VT8SJ28qTOz7+fl+7XVgD0rat09DKHU4vxqpbxBaH7OsmIOSWxjk1zsMTbL
ZvsUf+sJ+/0roPGybvEVqfs80v7nAZAcDrxWDHbHZADp94BvPY8fpXq4aaVJXZx1YtyYnlMY0P2K
PHn9N/60PH+7l/0KP/Xj+KlS2fykH9m3ePPyeD+fSiS0kKSf8Su8wZwRwefetvaR7mXs5CzxELdk
WcLAuvV+tPuInD3Z+xwH92uPn+lJdWczLeEaVdks64wD830p01lcM1zjSbw5Rdp2nmj2ke5Sg+w1
423v/ocGBbf3+9EcL+dCRbW/+oP8fSpGsZ98mNHuyPs4HIPJ9KFsbnfEf7Fu1CwEE7W4PpR7WPcH
GRDbRuJLQi1tgNjD731rt/htlfDzhkjTNy3CHI6Vx0WnXavbAaLd4VWzgNxmtjw/faxpFhFbW2gz
bZJWZ96McVhinGpT5U0aUbxldo9BOAmemKUZcZA4rjR4j8RkKRoDHL4I8puB60P4i8SKjFNC3HzM
Y8o9PWvL+rS7o6/aI7I7SMGlyO1cXJr/AIpCysmhE4YbR5R5H51JJ4g8VAT7dFBCqPL/AHJ5PfvT
+qS7oFWXY7EEGl9OhGK43+3fFO8hdE+URBgTEeW9OtH9u+LC6Z0Tgxkt+66N2HWj6q+6H7Vdjsjx
jpQwUsDxXGprnjEmDdowG4HzB5XQ9u9Ims+NWEWdEUEsQ+YhwO3en9Vf8y+8Pa+QfE8uJNG2NAP3
5z5g9x0rtOcgnvXnGrr4o1k2hv8AQwTBPldqYwuRz1r0cnpzV4i0aUY3uKnrJsUgkk8Uvtio2J3Z
60/cOa4Ta45Dwa8+8dyY8Vsnm26E2gI3jkcGvQNwxjjmuI8YaXql14nN1aaWlxD9l2eYcfeweK7c
DNQqptmVZNx0NX4aHPhOHMkcn71/mjHHWujwfvCvP9EbxhpdtaWFtpsUMfzM67VOD9c1bj1Dx+0c
IaziVvMIk+ReF7d6vEUlOo5KS1CnK0bWO24JAoY8cVxP23x+U5s4d3m4+6v3fzpZbrx+Fl8u0izv
GwkLyv51g8P/AHkVz+R2obsaCex9K4qS6+IBafZbQ4wPK4Xn1oe6+IBeQJbQ48sbOF+93o+rr+ZB
z26HbZzxnmjp0ri1m+IIdcwwEeVz9379EcvxBDQ7ooMFT5n3evamsMn9pAqnkdrjjNKOcVxMU/xC
zArww/ePmcL07U1JPiOY0BWAN5p3/c4Sn9VX86D2nkdxyBjik6Zxz61xDN8RtrjFvu80bTlfuUTy
/ERIroosJwR5X3enemsKv50HtH2O3b659KTdg1xLS+P2lnSNrYfulKAlcg+9Lu+IW8jbb48ng5X7
9P6rH+dC9p5Halu2aXmuJX/hYTNFve3A8s7sFfvdqWE/ENjb+bJBgE+d8y/hip+rL+dFKfkdpg4F
cT8W2K2OlkXIhzdd1znihP8AhYYiiDSQbvNPmfMv3Kz9a0rxtqdqsd5Hay+Xc74yzLwtbYenGnUU
3JaEyk2rWPRv4VOf4R/KkLEDg9aEJ8pA3UKAfrihiM1wzd5M0WwnOcml75z2oGCeo4ozgE4zUDOA
+Ikpi8W6YftohBtz8pXO7k1x9rN+7sD/AGou77Uwzs69OK9B8baNq2o63Y3Wnw28kEUJWTeRuznt
mufg8K+KFitg1nYDZOXblelfS4LFUoUIpvU5Jwk5XOfluM2p26ooC32CfL6+1F1Owt9RH9qqgWdc
fu/u+1b7eFfE/kyJ9jsNxufMBLLjH+NF14U8UOL0Ja2B8x1aPJHIHrXVHF0ErcwvZyfQw7yZlfVM
6oF/coQPL+70pDOftEjf2ooP2DONnt1rfvPC3iZ5rsxW1id8SqMkdcDrR/wi/ibzd32SwwbXy87h
97H06U/rdH+ZC9nI523ndprA/wBqq261bjy+vXmkspiP7MLaqCGdxgR/eroYPCniZJbMtaWOIomR
8EdTnGKbb+E/FCpYh7SxHkyMZMMOh9Kl4uj/ADIahJHPwXJ+z2zHVQP9MIGI+/pUd3K62V3nVgcX
Y/5Z9Paui/4RPxQscY+yWORc7/vD7v8AjS3PhXxQ0FzstbEb7gOnzDke9L63R/mQKMk9j02D5raE
5/5ZofrxUh9q4YQ/EGNbmOOe32bV8jLDj1FPkHj/AHOolgC+UNvzjh68CpQi5NqSOlOyO0JHPXpS
ZO3FcSB8QFliJmhKeSQ3zD7/AGNEKfEIG1Dz2zdfOw459O1T9Wj/ADod7nbAdvWmce/X8q4pF+Iq
xxBp7bcJSZCWHKeg4phT4htBLsntg3nAodw+56UfVo/zoZ20rKikscAdzSrknkVxFxF4/dboeda4
ZlMOWHHr2pSvj9pJyk9vs8oCP5hw/c0vYL+ZCOi8VjPh3UWMvlgQEhsZxz1rK+GUnmeELYmbzD5k
mGxjPNZ09t48nUwzvbSQPblJELDl8VteBrC903w9FZ6isSXCSOSI+VwTxVtRhRcb3dwMT4kuY9e0
A/afKzKMrjO75xXoD43sRjGa4D4mMw1DQyJYEAmGQ45PzjpXfSMBIR0ye9Kp/CgMKCpMbBWx8p/l
QD2p0ZzkdsH+VcrEj4r8QjGtXYPUTOD+ZrPJ7Vq+KhjxDfD/AKeH/wDQjWSafQsqyffb602nS/6x
vrTagZoJ94V9IfBcY8KaYPXzTXzhH98V9I/BoY8L6VnustVIR3o+lOxx1po4GKeRlc96EQchb7R8
R5xul3ben8P3a6r0rl7N8fEW4UzMSV+5jj7tdSDya1rdPQyh1EEa8ECnhQc+lKBwOc07gYArG5pY
jCLu+UnJ96cy8gnPHoacvArP13WLTRoYpbpXZZX2KExnNNJydkJ2SNFAADk5pT3GSK5g+MtLi88m
O4IjYDgjqa6SCVbiCOVQwV1DDPYGqlCUVqJNPYzIdYEviWTRhauNiljKTweM1sbec5PI6ZrkNNwf
iVefvpDtjPyEcfdFdivHX0qqqStYUddxoUgnk4+tJIdsTMoyVQnH0FSHpUU+Bbyn/pm38qyW5bOR
i8ZzvHGU0eQ75Nnykn8elbPhrWJdYe5Q2v2cQOBySc5rM+FoU6TeMjyt/pGMyDpx2pvwyKGfViHl
fEwHz9vmPSvQnCFpJLY5k3dai3njG4he5RdHaUQymMEFjnnGeKv6Br0+q6vNYyWH2cRx792T19Kz
fAjI/iXXNjSsfMOQ/QfN2p3hgp/wsTWcySsdrcHp26VcqdOzVtlcUXJtO+hZ1nxLc2OrXVhFppuR
AgYEEkk49qNG8S3d7q9pYSaV5AnQszEnK4HvVazER+Ktz/rd3kn/AHfu0t2w/wCFrWoPm5EOP9n7
ppKnTsly9LlXd73OwIHAGc96cOD3ozyB+VIfU15lzpDAOMClKjg5oHbg0oPNK4wxz0pSByOlBxk0
cEe9IBpUHtRtbtg47GlFPHIFADNykDKcjtT0AA6CgqCBkUiDFNsBdoz260pANGOcdKOhpDEwM+9K
VAxgUpxyBSEZUjtigB3fPFQ3jtDZXE8IUvHEzrnoSBT2bywMhmHTioNUG7TLxcH/AI934H0NXDWS
Jexxth4o8V3MMMkOkQyqzESuiZCAfjW74G1a+1q1vJr+GGJ45tiCPuPes/4VKF8KTqIZI8yvlWPJ
+WovhKAthqarBJF/pI+8c5616tdQ5JpRtaxjBSunc7YgKcU2QEHAUFT70p6ZpPrXkXOggFpEt+14
NwkZAhHY1PxkZwaCcEk00LuO4igBwC9tv50mAccCkKDjApVyKLgDKMAYA5oIGNuBilPr60hznFAC
Dj3pFXOcgUrdD60DlfegBAoHalxS9+e1B69KAEAHccihenSlHajggigBMDHAzzSNySoH40wszkKg
wo6tT8HqTzRcDM8V3tzpvh+7vbNYjPEqld/Tr3rl08ReLmtPtn9n232T7MZDKFGA31z0rofHyeZ4
O1JfK8z90PlBwT8wrN0dfM+FTp9nYAWUg8stz1PGa9TC8saPM431MpXvZGr4J1G61fw9Be3oiE7O
wby+nB4rZI/KuW+FqgeDoEERh2yuNpOcV0sjbFyTxXLi4qNaSRUNtSVVyfUZ6V58niPxdcXGoW2n
2FtcPbTbVCgE7ckZPNegofukDBJrhPh8vleMPEAW2eLMhyxb73zGtcHy8s5NXsgl2L3hjXdWvvE1
3pmow28ccUO4BANwbIzmq+ua54gh8TXWl6db28yLFuhUgbicZ9ag0CLb8VNXf7I8e6JssT97pSyR
7PjEkht3+eA4k3cfd9K6nCHtL8v2bk3drDdL8Q+Ix4h03S9UtoIVuR++Qgb889OenFXPF2sappGs
afb6fHE0VyNrK+Mls8Yqp4kUL8UdFm+zsx2KPNzwOvamfEdN3iTw9ILd5Ssww4OAvz0lGEpwdt0D
dkQ3viPxXYww/bbKC2eSfbhwMsuR05ruzhlyuAeK434uxhoNMbyGlZbgkEHG3kV2UePKU+qj+Vc2
IUXTjJK25URJF3ZAwKQAdM07+Iim4rhKDGD60gAB5FKODSc0AcR8UkPn6PIsUL4m6ucEfMOld7Jg
nJFcJ8V4t8GkkW5mImOCGxt5Fd1vXytzt8u0ZzXZP+DEQ8DinQKN3B4waYCCoKnIpysFYEj2rlY0
fGnjJdvijUl9LmT/ANCNYpre8eLt8X6oPS6k/nWEafQoqSf6xvrTadJ/rG+tNqBmjF98fWvpH4PD
/imtI9PLmNfN0ed4xX0p8Ixjw1o6gdYZTVSF0O7FO7U1acOR07UIzOQsmY/EW6XzExsPy45+7XVj
865bTwf+Fh3eBHjaf977tdSq1rW3XoRAeMjnijuvNGOBRtyRjtWBY7qeahureOfAljSQKcgMoODU
yjilP4c0LQCp9itA3NrAcnn92OauDgAAADHAFJjNHNDbYJWOR0iZ3+JF0rygfu2zF6cDvXZYz3qr
DYWcV014ttELlxgyhfmP41aHFXUmpWElYz7rWbC01WDS5mkFzOAUAXI5q7cnFrLz0jbn04rMv7jQ
4NWja+aFb1V3IzJllHsat2N7aajaST204lhyQzY44HNPldk0gT6HIeDde0/SdLkS7uJJTPN8m1el
Xfhk+99U/wBIMuJgcYxgZNT/AGnweyRsBaAFsLiH+KtXw/PpEwuE0gQgoR5xjj25PbPrXZUn7rfL
uYqOq1OT8Pa1YaPrWs3N5cSSRtMUCIvIO41b8H3MV1431SeG4dlliLLGy/dHFdQ+j6azOzWFq29t
zExDJPvU9pYWdrM01vawRSMNpZEAJHpUPExcXpq1YapyXU4h9TttP+IN3d3crhYYvniUe3UVJZ6n
a6r8R7G8tp5RHJD8sTjrgGuxl02xlleSWzt5HcYZmjBJ+pp0GnWUEiyw2lukij5WWMAij6zHl21t
YapMtYpODRj1NJXCzYUAZ4JpR0pATQ3T3pDF/nS8etAFB4bAoAQkY60A0vHTHNCDHWgBw6A80Ad6
OlKOlACDr3pTikIA65yTSnO480DAYJpw70hzk0g5OM80AOPWq+pgDTLvk8wPyOo4qfvj2pJ3SK3e
SQ/IiFm47Ac1UXZiPNfBniax0bRBZvBdzGeVsM3BXIxWv8IzGbLVBG0x/wBIH+s/Gug8O6lpeu2r
XVhEPKjfYd8QBzWoqJHkKipk87Vxmu6tiU1KPLZsyhTd73HHoaQ4II6UZxQcdjXAbAcEYzSKQhwc
4PSjPIpTyBxxSACMkcmg54ApiswkIP3akHOKAE4zg0ZoIPajnvQAh680Kec9sUEc9aX2oENA+al7
0vQg5pD160DDGF70hwKUHvngUYOPamAwHbxg8044/OkfPag+p7UAY3joKfCGpq4kKmEZ2deo6Vx2
k+JbaHwqnh42N3+8tHHndwDk/nXpRAIwRkHrmmPFGeNqjjqFANddHEKnHlavrchxu7nMfCgr/wAI
iioJlVZ3AEo+Y1oeKPEEegyWUclnLc/anK5Q/c5AyfzrZjQIAF4HsKWVFdV3gHB4yOlROqp1HNrc
aRIMcEHjIxXlthrUfh/xN4gvGtLq4LTFduDj73au88Q63Z6DbR3F+JSkknlrsGcHFVtG8RaRrOp3
Fjaq/nRLvbegwRW+HcoRlLlumKW9jmPC15Hd/Em6utlwhnty3zD5RkDim+I76HTPib9v8i6maG23
bV+6fl6V0GpeKtF07VLqwnhl8+2XcxRBgjGePzpLDxbol7qdpZRLK010uV3IMAe5ro55uXOoaWsK
y2OWl1mDW/GWh6iLe6hLOFCEfKoBPWtL4nGNNU0OYpcORKSBH04YHmu4EMQIwi5HfaKRo1YAMAwH
TIrneLXNFqOw+XoeXeOPEcGv6bDmxvLZ7W7ACr/EfX6V6dEQ0KMORsX+VOaKJhjy0xn+6KBgZHas
q1dVIqKVrDSsNPU+tH0pDjdjPPpR/FwcDFcwxM4FIDml4zTSBnHegDi/iyqGx05mWdtk+f3fbp1r
u4grQJkZBReD9K4X4tFY9HsWM8kWLjqozn2NdxbHNrC3XManP4CuuX8CPqT1JcYHFPjIMigjvTD0
Bp8GfMH1rmZSPjv4irt8a6sv/T0/865w103xMBXxzq6t1F0/865k0dCirJ/rG+tNp0n+sb602pGa
MfEg+tfTHwlX/imtIPf7PIR+dfM8X31r6b+E4x4a0n2tX/nVSJO0WnE8HmkAJpxHUdKESzkdNQ/8
LAvH8pfukBs8/drql461ymnKB8QrxhE2dp+fPH3RXVgevWta269DOBJ+Hak56jvSjtxTvwrAsTpS
dTx+VDLkYpVXH40ALg0vFGOKO/OKAHdeDVTWrmWz0e7uYNvmxxlkLdM1bC5NV9UtIb3T5rW4JWGV
drkNjj601uDOa09NL1i1g1DXWtTfupUfPt+UHjgVvaLb6XFpjQaX5bWxZg2xiRk9eaw7rwxo9tZm
a3keSWKFhCgnBLHHHHer3w7hmg8OBJ7R7aQzMSjjBx611VOVxun8jKN09TA8X6VZ6bNpkNhbQRrJ
IS4Y9eQOM12mlaVY6X5v2O3WEykGTBJya5r4iIf7R0b/AEdZf3h5LYxyK7N8ZNKrNulEcEuZiHFG
aKWuQ2DFKKQ4zxS4pAJjmg0o96a4JxxQA5FGM5pSM9cUgI24p6jHNACYxzRjJJ707vxQRzk8UAN5
AxjNOHI5o69qXvQA0A55ApRmlxzQ2AOlABnnNZ/iM3I0md7MO04xsVDyTmr/AG4pSMjGKBkNi1w9
lE91H5cxUb1znBqcnJ6Cl9aPQCgBDnPpSMqupVgGVhgg9CKUcY4FNuFkW3kMOGkCEoP9rHFNCM6W
60XQRFaHyrI3THykjjwGbp2qDwjBr8Iu/wC3rlJizjyNrZwtVNG0271q2W58V6cgu7aX/R+2F654
rftL2zvPM+yXMU+w4cIc7TW8vdTS17krUn53HpikJG7bS8k8Y4pdv51zlsaevWhSOlOZeelMA7ji
gBTwetICe1OByKQA0CFHTrSE0MpIGDjmlIHIpjG9D15pwBHfmkwd1K65GOlIQj9OuBTUc71WlRSB
g8jHWn7cjPHSgY3aRyT3pCfTsaeBjr0ppwMjimAhyVJ9KReRljzS9BmlAznpQAg60mOetOGQaaB8
1CAUcDmnR/MwHHWmMccYzTkORkUxHnmj65bJf6qniTUI7y3jm2wo6bvLOTXT6Jf+HrvU5INM8n7S
qZfZFtO361RuLLwQZbh5RYZMmZtzH72e9VPDOl3lr4yvb1bOKLTJoj9nlQjJBxivRm4Ti3toQlZm
t43tIB4f1G7RIIrkRA+eUGRyOpqp4Atrefwxp95IsEtwoYecsYyefWtLxgpbwzqHKj9zyG6Hkdao
/DjI8H2gbZw7/c6dayjN/V36j6nQ54wOTTV6daUk5x6dKTB6j1rjLEfO3jHWk5Bp2ev1pq7m3bht
5457UCIvJAmMmTkinkdKeQelNz047UAMxzR1p3YUwhWII7GkByPxXZl0C2ZZ0hxcdWGc8V1+nk/Y
LbJyfKTn14Fcp8VFZvDcWBFkTj/WdOldVpb7tMtMYyIEz6fdFdr/AIEfUSWpZPSnxcuv1pg9Opp0
f+sB965mhnyL8V12+P8AWB/08tXKGuw+MC7fiFq//Xwa480LYoqS/wCsb602nS/6xvrTagZpQ8Op
96+nPhT/AMi3pP8A16P/ADr5ji5cfWvp74WHHh3SEA62bfhzVSJOy4A607tTMY6U/nb70IhnI6Yq
/wDCwb04kztPX7vQV1YGAK5bSiD4/vgZXJCt8vYcCuqA546VrW3XoRDqOUjGKUCkxntSkH1rAsD1
oGaUjoaUDH50gHD0pCMZ4pR60HmmAyVXKhUfacgk47elQ6rai+0+eyLFFmTaWXqKtDmjByOaL2Cx
zWm+Eba1vrS6+13Dm15UNjDfWunjXaMe+etB5PtTu3WnKcpbsUY2MbXtCh1q5s5Z5pY/srFlCY+b
vz+VbB69KXAxSsBihzbVmUkJ+tLQAetKADUDG/dGcZpV55p2DnoadsYfwH8qdhDdvHNGM44qQI/d
T+VG1/7h/KnZgM24GKXbuyKeqs3IVvyp3lv3Rh+FKzC5CVx0pwGQc1JsYnAQ0bG6FSBTsxjF9BxS
YO4cVJ5bg8K35Uuxwfut+VKzC4wjFJjKnIp22Un5kIH0pSjelFmBEpJbgYFPYY7U8DjGKRkYjBHN
CVwuRp5hB3gDnj6VIBQqtk5XinBGA4UmlysL2E4po/KnBW/umgo2M7SadmFxPUZ68Vk+HNBsdE+1
CzEv+kybn3tnn2rVZZCVCR5BPJz0pxjfHAqk5JWQCMMZoK9xmnKCc8UoVsH5aXKx3RGMsM0p4HIp
wVgOF5pAjnrwaOVhdDfoKVRwOOaVV46dKUDsB+NKzC43H5UmM9qk2HB/xpu05GVx+NPlYmxAOvsK
iWQl9oRj744qba2T8v60BCTwOaOV9guhB0HHNAHIB/ClwW4A6e9Lt46c/WjlfYd0NOemKj2sJd2B
txjrUhXj/wCvS7TjpRysLohdVbr2pwGB7U5VJY/LnFDKScf1o5WAh4980nQ0oBB/+vQQCBSaYCYz
xihFK/MCDjpS9MCgnC0IDmLnwRoVxLcySQzE3Db3xKeT1rZsYltWSzhiYRRRBVZuhA4xVtt+OAKX
p1FaSqSkrNiSK+pWkF/YzWVyC0MybHAODiq2iaZa6PpyWFmjLAhJUMckZrQIzzSd+lTzO1ugWG5y
vTkUDOMHrTgBxSH1qRjTx2zRjr2pzKevNNxgnNMQh+lNx6ipCBimngZpAMPFIcYzgUpyfzpCCAQD
g9j6UAcp8UkZ/CvywCUi4XgnHY10uhEtotixGD9nTj04rnPiPGX8IskivMyzKTtOCetdF4ax/wAI
/p/BB+zpwfpXbf8A2deoupeHHXrTkHzj601uvpQjEOK5WVY+UPjUu34kasMcGXP6CuKNd18cQB8S
NVx/z0H8hXCmmthlST/WN9abT5f9Y31plQM0ofvj619P/C9f+Kd0nnkWZ6fWvmCH/WD619RfC0f8
U9pmf+fI/wA6chHXD+tPB9KYAS3WpO1CIZyOlFv+E7v1EgOd3y46cCusA4xniuV0cH/hPL/5owoV
uP4ugrqea0rboziPBHSlHHemrjtTgOc1kixQADmjAI56UY9KUZoAF6cU4YPFIBzzSnrnpRsA7AxR
getA6Uo6YpDDAAGKWj6UDmkMKcaRSAecUq9cmgBD1pynrmlI5peMetAGP4zma38MXsyTtC4UYdeo
5rgE1W582IHWLk5ty2CTzx1613/jg48KagQVUiMcsMgcivOoWczRE3duf9FP8Pt16dK9PBxTi2zl
rXuTW+q3JNmG1e5IZWOeeevvTYdXufLtv+JtckNKwPXJ/WoYJZN1iDeW+PLbOE+vtTYXkMdmPt1v
gysDhOv6V3KEexjdrqT/ANrT+UoGrXWTcYOM/l1ps2qzLFcf8Te7XE4Gcnj261GHfy48Xtvxc4zs
/wDrVu+FLvSIZdUk1ya3mhEoEamHdg8+1OUYxjewRu3a5kT6o6m9A1m6XYVxgnj9aWbU5g1yDql2
AIFIPPHv1r0fUIfD1hYm+vLS1jtpNuX8jO7PTivPdfuIZNa1SSzvYEtmjHkp5eNowO2KyoVI1W/d
LnFw6jDqMxmVf7VvP+PXdjnn360yHUpGe0zqd2d8THgnnHc80xJnM/N/B/x6Zzs9vpTrSU+ZZYv4
MGB/4Dz19q6eSPYjV9Qg1B2FnnVLw7mbrnn6802DUZNtqDqV4d13tOM8jPTrTLSR8WH/ABMIsF26
J1/Skjnl2WpN9E2L3H3OvPSlyxtsCbR7QBhlx0GK8ytrS61nXNbsrbVJ4Gil3ZbJCjd0HNeoqD5g
+orhfAxL+Mtfj85ZcMcoFxt+avHoNx52jskr2Ebwjqz+cy69/rIwowGAB9etKPCGq78nXWI8nZgB
vvevWu1K5JBOB6UoU42jn3rN4qoV7NHER+D9WVrcnXnOxCpGG+Y/nSReD9XVrcnXXKxMS3ysN3t1
rs75Zmsbhbdgs5jIjb0bHFed38viPSrzS7C+1sie5c4CuSGycAVvQqTqu10iJJLoaQ8G6rtjP9uO
mJCxwG5Hp1psng3Vykg/t6TLS7hhW6enWtLQ9M8Uw3A+36tuhWUswDbiw9KwPEz+JNFtHub3XGSO
a6xEEYkgelVTnOU+VSQSirXLsng7U2Wf/ieuvmEfwtx+tK3gzVGMh/t9wGQKvytx79a1/ClnrsWo
XFxqV8Li0lhBhTeTtJweldHjIrOpiKkHa9xxpxaucOPBmpbg39vSH91swFbr69aZJ4V1G1tftT63
Ky20DllCnLYGfWu6fcu3YAfWq+p/8gm8JO39w/P/AAE1EcVUuU6cTnfhZN5/hl5fNll/0gjdJ16V
U+KMph/shxPNEGuGU+X36dasfCiTPhaQ+b52bk/NtxjjpVX4ruYrfSCbjyf9JIPGd3SuiKX1sj7A
SeC9QdJsa9IBJIJBlTwPTrRP4L1CRrrGvyKJduOGO3H413QH7tR/sj+VAHGDWDxdRN6l8iZwr+DN
SaWVhr0o3QiMAIcDHfrTf+EM1GOWNjrk5AhKfcYAn161J4wg1+0uNU1aPVmgsREPLRWOVPHak8I2
/iC+l0zVpNXM+nlD5iOxyx5HSutTn7Pn50ZuEebYZF4M1EfZv+J9KViBBwh+bPrzQngfUkihA12Y
mOQscofmB7da1fFWn65NqEN3pupC3s4oj50YYgkjJz+Vc14ZHiHXLFLiz14tFBd4m3sQWHpShOc4
c/OvuG0k7WLx8E6gY9v9vzE+bv4U/l1p0vgjUnS4A1+cea4cYU/LjsOa3vFVnquoWtv/AGPfC1aO
TLksRuFcZYHX9Vv9U06x15vPt2ydxYbecGlSlOpFy5loGiexrS+C79nuCNdlUSqFA2n5cfjTf+EM
v3mZjrkoBg8sfKevr1rsrFZo7C3Sd/MmSNVkb1YDk1K5Xr39K5XiZp2ua8qPNYLSXR/HmiaXNf3N
w20EtghW69a9Jbg1xHiVyvxL0QG4Kb1UeVjrye9dywGavFNyjCT6oUVYYSOp7dqaBk7ifoKfjg0Y
riKEIpD1oINGCDzTARiOp6UcYNDjcpFIhJXntRYBMYHApF5p+AelIByRQAEjmmHBp/fFNZlUfMcD
OMmiwCMBmmnkYpzDtUZVw2S7H2pWAXFNbAFPOcVHIOnJHNFhHL/E3Z/wiUzM0igSpyg5rc8KNv8A
DWnNlsG3UjPU8d6yviQceELlvO8kCRPmxnvWl4Pbf4V0xt+/Nuvzetdi/wB3+YupqEDIPWnJ94fW
kJ7UITkfWuVlHyx8dxj4lan7sp/SuDNeg/H9dvxIvz67f5V58apbDKkv+tb60yny/wCsb60yoY0a
UA/eKPevqP4YA/8ACP6Z6Cy/rXy7b581cetfU3w0wPDuljqfsI/nTkI6v+LpTx0zUMiM5ADFRnPF
ShTjk0kyWcVKNUtfEeo39lpzSFyVjfGQ3SrJ1XxNux/Z2Pk/uD71dU0YLDpQqDnGK09r5GfIctHq
nigFCdMGNpLfIOv50Jqvilmi3adgHO/5Bx+tdWI1xkgUpRTzT9quwvZ+Zyceq+K/kB07DFvm/djh
fzp41TxYY8/2b8xkwPkH3fXrXVBB6DPrTxGo4xg0/bL+VC5H3OTfVPFuJSum9HATKDlfzol1XxXm
by9NyBjZ8i8+veutCKD0BoaIY6Ype2X8qD2b7nJvqvi3c23ThjYNvyD73507+0vFu7nTxjy8n5F+
9+ddZ5abeeBS7FxR7Zfyofs33OPXU/FxliMmnEDYS2EXr270sOreLmaMNp4Bz8/7sYxXXhFpQild
pAo9uv5UPkfc5CPUvGREe7TlyXw3yLwv5046l4zIONPXPmYHyL938664IueBzTwgx0FP26/lQvZv
ucc+peNSspXTwSHAT5F6d+9LJf8AjTM2zTwQAPL+VeT3712WxfQClCKB06Ue3X8qD2fmcDr134ql
024iv7SJLPyh5hdVxu//AF1ziI4lizFacWpBwR6fyr0nxwu7wnqH7sP+7Hy5xnkV5vHATLAP7OXB
tTz5h49utduFnzRbsZVVZjYBJusSYrI/u27imwCQraDy7PmVs8jj6U63iIexJsAAEbq/A6+9LbQk
R2Z/s9Mec38fT9a7LmNhoWTykwtkMXOfvCmXHmi2u8LZAeeD1HP1p6258pCdNU/6V/z0P+NbXhXQ
dO1afU4dThFtGkisjCfbuPPvRKpyxuOKuzp/iBvHgaLaINxaHiThelcHP5nnXZ8uxwLdcZI9q9R1
vTtJ1bS10u7uI/ITacLcAEYGBk15tr9nFb61qdtaWaSwJCqxuJc7wMd81zYOpujWtHqVz5vmj5LI
Yte2KdaiXzLLK2QPkvnGPekWCQzKf7PTH2PHEn6daW0hfzLEf2dGMQt1k6dfeu6+hi11IrUS7dOy
LMEyP3FNQXCxwHbYZF5xyPX+dPt4GxYFtOjGJW48zp+tRiA+TDnTo1xeZ+/79etTccdztzdeP9sv
lwR7jINh+TG2oPABmHjDW/tBgExT5xHjO7POa79VGV+UfwmuE8FRsvj/AMQA2yRrk/PnJPNeTGpz
KasdbjZo7bHfH40D1p2CBzzS4rgNhABt964X4gkr4r8PnMQG8ZDjn7w6V2100kdpNJCm+VYyUXHU
44Febaq/iHVr/Sr270B/Nt5e0ZAUZznrXZhLKd2zOptoemvgu31rjPi9n+wLUo0K/wCkjJk6dK2/
CV/q2opdPq1h9kKS7Yhs27h61xviyXxHrVrJaXOgs6Q3OYQqYyOmetFCPLW32CT909FsObG3JIJ8
lOnT7oqYgY4rmvCupa5c6jLaalpv2a2hgHlt5eMkYGM5rp8AjjuKxrR5ZsqOqGVDqWP7MuumfIfk
9OhqzjpUF+udOuhtz+5fj14NRDcb2PNPBsnin+x4xoz2zW3nnzgm0YP40zxc3iL7HbHXWtQftX7n
eAePbFdF8IU/4pu5V4EjIusgKc9qi+LSMdP03ZBHLi5PDnGOOtet7b/aOWxgl7t2drHzDG2eqL/K
nE5psWfIizj/AFa/yFPxxwOa8mfxM3S0MLx0MeEdUI2hhBkbunWo/h4d3gzTy7ozENynTrWb4vuf
EFxc6jpUGk/abB7fCsE5Y46Zz61V8HXHiOyGmaVLowt7HnzW2cx5z3zXdGH+ztXW9zO95HbXePsk
3TmNh7dK434Rbjol6GaFsXP/ACyHHStfxLf65baha2um6cLm0mQid9mSueOv0rk/DMnifQrNraz0
ExrNdbpAyZIX1606MP3Mldajb1PTEXoPeuF8FOw8d6+rPBtyflQDcPm71v8Aiu+1iwsoJNHtPtUr
SgSLt3YXFcZanxLp2tarqNloP764wdxTO/ue9LDQ9yV3uEnqemMvXFRqpD7iB6VHprzzabbS3UYj
meMNIuMYbuKnBB6VwNWdizgPHf2pfHGkmzkgSYx4jDY3bucYqWL/AIWCBB5rRFhITL8y8r2p3jJW
/wCE/wBAkW3jflfnY8j5u1dxImX9ea9Cdbkow0voQlds4b/i4PlEFot/ndiuNlJLJ4+xceX5e4uP
K+ZcBe9dzs5/pUchKOdseR9a5/rD7IvlOKdvHpefa0RGweUdy8N3pWPj8yHDRbfJ9V+/iu1wMbsY
z2pQoFP6y/5UHKcPG3j/AHW5kMO0IRL8y8t2qOL/AIWCBBuaHhz5vzLyO1d3tHXFNOPQU/rL7IXK
cMD8QvKwTCGE2T8y/colPxAK3HltDkyDyvmXhe9dqsgM/leS/wB3JbHFPOA2cfSl9afZBynDv/wn
5M/ltByoEfzLwe9Iw8fFiC0BTyuASv3/AFrueCOmM0jAZ9aPrL7IOU4dP+E/3Q7nh4QiT5l5POKa
g8fFIN8sGQ583DDkV3BAFIAOwFH1l/yoOU4Ynx/sCmW3D+b1yPu+lJMPHv75Vkg5YFDkcD0rtHRu
du38aFGFywGaPrL7IXKcJqVn41vLW4tZxbSxOg2qzDg113haCe18PWVrdqqzxRBXC9M1dI5qWPGz
pSnXc48thpWD37UqgZHpSEZ+U9DRGpjXGScdKxGfMf7Qq7fiJecdVU/pXnBr0v8AaJJPxBuTjqif
yrzM01sMqS/6xvrTadL/AKxvrTakZp2/Eq8d6+p/hlzoOmk9rAfzr5Yt/wDWL9a+p/hiP+JDp3/X
iv8AOnMXQ6zoacuT7ZpoxmngZNSiTnNR8Tx2l/d232JnFucbgx+aoF8XR7iP7PcfJvzmuX8SsF13
VsTyDD8gDp0qkH+d83M3/HvnpXWqMWjmdRpnbDxfGzoPsD4Klj81CeL0by/+Jcw3Z6sa4pXTdEDc
zEmAn7tOtpE/0Q/aJuVbGR1p+xiHtGdvF4wR1Q/2cw3tt+8ePfpSf8JioQN/Z74Mnl/eP59K4iB0
KWmbmfmY9v0p4dHSNftM+ftWBhfen7GAc8jtH8ZoolI02Q+W4Tknn36U+XxoimX/AIlzkR46E/Nn
8K6hbVFwAnygA9O9J5AYndGB/wABrlco32NUpdzlz40jBk/4ljnYgb7x59ulO/4TKPI3adJkxeZ1
P5dK6kwD+5+S0G2Qnd5Y3eu2lzx7D5X3OVTxkjmPGmSfMpY/MeP0qSy8YfaZrOIaY6/aJNmSx+Xn
HpXT+QmMY/HbXGeLQsXjfREZ5F4UhVHDfN3rSHJJ2sJqS6ncbQCR6UcYpzqOeuc0bG/un8q5zQAA
RTvpRtI4IP5Uu1j2b8qBGJ47A/4RK/DK7gqMqnU815tEkXnw5tLz/j1I6Hjjp0r2Ro2ZSME+vFCx
Yz+7P5V0UsQ6atYiVNSdzxm2iiDWJ+yXmNj+vHXrxSW4iEdiBZ3p/fN6/rxXs4hx2b8qcIs9mB+l
a/XX2F7JHiwijKKps73i6yOD+fSkkEaxXZWxvsm4Hrz+le2GLC87uOelKIQRna35VSxz7Euin1PF
7llJvwLG9J+XsefpxSTJGXuAbG9INuOgPPTjpXtPlHOQpx9KcIzk4DflT+vNfZF7DzPEZYSzxeVZ
XisLX5sgkY9OnWn20KK9gwsL0ERNng8devFe1+USfuH8qX7O2Adp/Kj6/LsX7BHh9rEmyxB02+/1
rEZDcfXikES+TEBp96R9s9G4569K9vED5GA35UvkP1IcgHI4oePb6AqHmAVSEOSQAv8AKvLrXU30
bxbr96ml3MzPJtHDYbntxXqZRyT8rflUYt+WOG59q5adXkb0vc0lC9rHFP43ukeULobsFiD8h+Se
3SkHji7LoP7CcZiMhJ38e3Su4MJbna/5U3ycn7rH8KftIfyi5JdziofHF4/kBtCYCUE/x/L+lNh8
a3bLCf7AkHmOV/j49+ldwYmGAAx/ClELnqrflR7WH8o1F9zhk8b3vll/7BkyJtmMP09elLL44ulM
yjQSXjcLtG7nPfpXbCDnPz/TFL9nIYlYsE9TjrR7SP8AKDT7nEP42vUa4ZdAc+WoOcPzn8Kc3ja9
VmH9gSYEQccPyfTpXbNCxzgNg+gpDAdvCtT9pD+UOV9zio/HF+XRToDYeMuTh+D6dKa/jO9ubdYW
0GVBcKyMQr5UYx6V26wsP4X/ACp/lOQMhj+FCqx/lFyvucZ8IYhDoV5Gbae3P2rO2UEE8deaZ8Wo
lk03Th9kmuW+0n5Y88cdeK7YIy5yD16UhTepUA/hTVd+19pYpw0scK/je/ihkxoEjCHai8P83GPS
nyeOL9Wm26A5EcYYfK/zZ7dK7byTydr/AJUuxhjg8+1OVaDd+UEn3OHPja983nQGAMO/O1+vp0pY
fGd6WgT+wZB5ilicP8pGeOldt5LBvuMc+1J5Tf3WyPaj2sP5As+5xEfjW/cWwbw/KvmsQ3D/ACAf
hTP+E11AxKx8PSD99sPyuePWu6aBiBw9IYCQTtfmmq0P5As+5xEvjbUFSYjw9I2yQKvD/MPXpRN4
1vUa4UaDIQgG0gP82fwrtxDgH5WNBhJ6K1P20P5A5H3OKbxpfqXVdBkwsO8Eq3J9OlInjPUWeIf2
BIA8Rdjtbg+nSu2MTY6Mce1IImB+6x/Cl7WH8gcr7nmGoalca14l0DUJtIuYWSYKcK2FGep4r1Bs
hmyO9RmFixVkO36U/axxlW9OlRWq+0skrWHFWENNIzUmwj+FvypCj56Hj2rCwxmOMUnQ4608o3Py
n8qBG2Put+VFhCYpmB6VJtbI+Vvyo2NjofyoGQsgLbuc0uB0xmpDG3ZT+VIyuScKfypgMIGaYeDU
hRgeVNIyN12n8qLMCPqOabwD7U4o390/lTQjA8gmizENIGcU2QZBAp7RkZ+U03a3904oswIyCRjo
alQfKKbtbn5TT0B288UIBenSlBwaTGDmlUZxTA+aP2jhj4hTD1iQ/pXl5r1L9pPK/ECT3gT+VeWm
rWw2VJf9Y31ptOl/1jfWm1AzTg/1q/Wvqf4dZTQtNA/58V/nXyxb8zL9a+q/h0AND04/9OCfzomI
6heoNSA984qPFSDGOaRLPOL+yuNR8U6nZ2s6LIzE4YcDGKn/AOEW1gE/6Tb/AOr29+tX9DBPjnUS
Sh5bgdegrrwoIzW86jjYwjFPc4OPwvrI2Frm2yIyvei38K60rwlrq1PlgggZrq9c1a0sraeETrHe
eUTGuOc9jSeD7m4vtEjuLqUSyl2Balzz5eYfLG9jmIPC2tJ5Ia4t/kcs3XkU6LwvrKiP/SbYlZt4
68D8q78KM8mjaCan28i/Zo5GTT/FMhl26kg3uGU7zwPSll0zxQxl26nH82NuZD8tdcoUHAFRW17Z
XN3JawTrJPFzIgH3aXOxOC7nLtpvijdJjU4xuQKo3twfWg6b4n35/tNdoi2/6xvvetbOu6kzRz2G
kzI+qDGEPG0d+tZOfGW7pHgRdN6434qk5MTSQkeleKQyE6pGQEIPznk1j3MOoWXijRodRvxLO8gI
6nI3e9dlol+8UFtY6xcRrqkuf3fXdnpyOKw/Fm4eN9FAaJQNvDDk/N2qoOXNZjdrXO3cfM3bkmvJ
/wC3rwxOTrEw/wBI29/XpXrLcswI55xXiq+aYWbzbUf6URyB6/TrRh4pt3JrSsaU+uXiR3LHWZgy
yhRyflHpTrnXb1Xu8azOoRV7n5azrppDHd4ks/8AXL1X+fFOnZ91989r91cZUcfXiuz2a7GXMzRO
uXpnkUaxLxbBu/Bx1oTWrzzYv+JzMAYCxzu5461RkMhmmxJaD/RR2Hp9OlLC8vnQgTWbf6Kf4f8A
63Sk6a7DLsOuXjmzH9tTHerE8t83Wmxa5eMlsf7amJaQjkt83tVK3aQGxxLaEhWz8o/Tim27yeVZ
4ms+Zm42jn6cU+Rdguy+ddvGhH/E6nI+0berflRPrl55VwTrk42ygDlvl9utN0vTNW1SF109LKYR
XILnIG38xXaOvghfMEsdgGRgJSYSfn/rUSlGL2uWot9TjrjW7xftxXXJxsC4wW+X9ac+tXYlmxrc
+BbhsZbg+vWuh8QWWkajZXNn4Zism1NirH5NvyjrkmsfRoYbXxXNaa/9iEEVtieMpuIOB6CqhKMl
e2oWae5Uj1u78yNf7cmJNuW6tz79adb6zds9nu1yc7kYn5m+br712lrD4MuryG3tYbKSWVMRgQkE
ipbqz8K2N3DaXlpZQzbSYlMX8P4Vm60duUpQb6nC2+tXWyzY65OS8rKeW+b260w67dfZ1P8Ab9wc
3W3I3fl1rT8TSaSdV0aPRGsVtxNtmAjwGJI6ZFdbrWm+F9MEH2y1sbdZJTtzDnc34U3OMUm47hyt
9Tz6fXbtUvD/AG3cALOo6t8vt1p9zrl0v2/GuTjYqnOW+XntzXYs/gkLNuisSvmDzP3J+92rL8Yv
4cHh+8GltZR3pKFiIsfLn1xVQqRlJLlBxaW5hSaxd+fMP7cuDi2DYy3HA560xdYu2uIR/bVx81sW
Iy3Pv1rt9K0vRE8M22qaha2rbrZTLMY+opqS+B96FVsd3lnbmA/dputG7SjcXI2tziLXV7t/7Pzr
NyfMDk/M3P60W+s3ZW0P9t3TF5ypOW59utdBqukm/vrO/wDDMdkdMhjYSsAFww68EVydtLIYbM/a
bLJuW/h4/DjrW8HCa0Rm00XJNZu0gZhrdycXYQ8tke3Wn3Ws3S/bsa5cKI5VHBb5f1qlLJN9nkP2
mxX/AEwfw8fy60+9aWMali7s+JFx8nT68VSjHsO7LU2s3Ye+U63cjZErDBbjpz1pf7YujOyjW7lR
9k3dW6469aq3TSCS/wD9Ks8C3X+H6e1KryC4GLi0ybH+73x16dKahHsPUsQ6zdeZZj+3Llt8LE/e
5689aZbazdEWJ/tu4YOzA8t83P1qvatJvsd11ZnMLZwvXr04ptrJNt08rdWXMjfwdee3FaRhDsJ3
PQvhXey3ulag817LdFboKC+flGOnNR/Fa8msdGtJoruW1JudpZM5PHTim/CN2fTtUDSwyf6UOYxg
Dg8dKT4xs6+HLXbLFGftXJkGR90+1eZKK+tWNr+4VW8O+J54pJI9eUCdEeMF3yoIzSnw74pLzEa6
gV4gq/M/yn1ruLHJ0+0Jx/x7x5I/3RUmKxnWkpNFRgrHBr4b8UCZW/t8H9zsILP971p0XhvxSrWx
fXwRGCH+dvmzXcMCEOwDdjjNKOQM/lS+sSHyo4KLw34oRId2vhikhLEu3zA9qQ+HPFIj2/8ACQg/
vt+cv930rvsLntVPVtU07Soo5dRnECSvsUlc5PpQq827ILI49/DvihxdFdex5jhk+ZuB6U6Xw74k
P2jGuY3oAvzNwRilu4/HLTXhtbuPymk3W2ZAPkzx244qzp1xr2mX8l54jvEXS0iwTvDYc45wBWzn
K26C6KMegeKJC5k1kR5h2BNzHDf3qWLw74nRrYtrY+SMo43NyfWum1i/3+ErzU9NuNp+zs8U2OmO
9VvAF7caj4Yt7y7uRczM7BpB3qXUqcrl2CyuYMXhzxOot866pMTEsSW+YUn/AAjfikRhT4gHE28n
Lcj0rvGxx3ppHHBrL6xMOU4R/DXihluFXXhh5Ay/M3ygdqWTw54mY3JGuEeagCHc3yEV0niyLWZN
MQaDKsd0JQWJYDK1xyap4qu9Yv8AS7XU4jdwxgiMtjYRjPOK3pynUV7oVki6fDniYOSNfHzQ7MZb
r601PDfifdEW14YSMo3zNyfWuu0UXn9lWn9okNeCPExBzlq5jxZqer23jKz07T74RrcQ/LEe7c81
MJTnLlVinZEEXhnxQPs+7X8mInfy3zZpieGfFIiUHXwWWYv95uR6VKsHj9VgD3ULFXPmjzByO3ar
+i6pe6LFKvi67jUzyf6MQdwx3HAqm5W0aYkkZj+GfFLRyj+38FpA64LfKPSll8NeJ3NxjXQPOwE5
b5cVsfEjUbzS/Dsd5YXQtn85QWPdSOlZAj8czRPPDeRNHLErQHzBxnn0px55R5m0gbEfw14mZmb+
28K0Ij/i4b1qNfDvieMxH+3N+xCjAluSe9T+R49DZ+1wlTFj/WD735V0PhpNRGjxR6w6veqT5jA5
BGeKznOUVdNActH4d8SILfOu7jETu5b5qavhvxJ5Sr/bnKzbz97p6V2sUjvdTRlQIo8BW9T3qUjj
AqPrMwscHJ4c8SFJ1Gu4EkgZeW49qJvDniNjPjXdokAwMt8uK7knPJqG4MivGUjDgthucYHrR9Zm
M4PVdK1vT7C5v5tZkaOK3wwXOSfWuk+Hdy114Rs5pJXlbLDe/Vuas+KR/wAU5qG1lU+SeW6VnfDJ
mPhC2LOrne4yo461tz89Ft9wOnYZoUfSlpo+9XGxnzd+0qu3x59bdK8rPWvWP2mVx43jYd7da8mN
aLYCpJ/rG+tNp0n+sb602oYzTt/9auOua+rPh4MaJp//AF4JXynbZ85frX1Z4A+XQrAD/nxjpzF0
Onz7U8cjFRgjAJp/apRJyXh8N/wm+pPhcYbnPPaut/hzXIeHB/xW+p/u/wC982fpXYDkVrW0a9DK
Bz3iTSrSWG81OWHfcJCQhLHAwKn8ABh4bh+VV+duF6Vc8SL/AMSG9wM/uW49arfD9ceGIBt2fO3B
ppt0mKy5zdAyKkUe1IAeB1rI8Q6xc6cLdbG1F48jlWC87PfisYxcnZGrdhviDVbyC2UaIkd3deZh
1XDFR71b0fSLaylkvliK3lwgMx3ZBJ5P603QdCttKlubiIytLcEF95zjvxWwEGO5q5SSXLElLqzM
s9GsYdUm1QRkXcoIZt3r7ValuLOKQxS3EKOBkqzgECofEN+2naZJcwRrPOhG2Ick8+g5rEi0KPXE
Gs3iz29xdR4eMNgKOnSko31kx36IhuYbi8+IVlfW1sLixVQGuE5CkA55qPxepPjrRSEjYALyxwR8
3aup0LT4NL06Oxty5jjJILnJOTmuW8YJv8daKxgMmAvz7vu/NWtOXNNLsiZKyO2bO9/YmvFAreWR
9nty32o9W9zzXtknWQjqc14kIf3JzZSNm6/ve9XhN2RW6Ek4fy7vNrbHMy9//r0+aOTGof6Na52L
1ce3XmmXMOUuyLJzmYcbqW7jJGobrCRtyr/F16V3oyTJGimMku21teLUZ+cc8dOvSnRRuJYCLW2z
9kbPzjg88dajaHbNOx0+Qk2gUEN7DiiGE74P9AfP2Yj7x96THcdbxybrBjaWq4RujD396bbRyiO0
P2WzBE7D7w49xzRawANYE2EmAr/xnjrTYYQYbL/iXyDFw2TvPFTa4Hb/AAsmt7W31Nrx7O1DXC7f
nA3cH9a5q50nXHbUWi0TzRJc7ozx8y5PPWqMEEzWzJFpNxIPtXKqWP48V1yeMb6GOUDSIyImCKMn
86ylGUZOUdTTmTVpGXZ/27oNzfan/ZUdupRY1klxtOT061nalPdXup317La2bTTW4Z2DAE8D36V1
q3h8YS3GgX9mbe3CCYvEcMSD0/WuV8Q6bFYeINSsbeyllhhtwisXOW4FXSd5NSWomrR02LngoSnx
ho+6C2VfLPKsMg4PTmtX4jiX/hLrLy0hYfZuS7YPU9KyPBEIHjLRD9gkTEZG7d93g8Vr/EqEnxfp
7fZGm/0XqGwByamov3yGtYnLWMchl03daWZP2znDDj5h05613/xQs7+9i04WFgLspOWkB/hGOtef
WMO2TSz/AGZIgF5/z0Py/MOa9S8b6xc6LFbPBaLcefKUIPYY61lXbU48pcLcruedzaLrzRXgGhZL
zqU6fMPXrVPUY5g+pRSWVqHVFUqzjg+/Nda/jC/iadxpMTmJwFAJ5B71yeto91f6xdvpj7plDsA5
w2ccCtKMpSfvESS6HoEttcXHwvS1t7ZZrhrJQkSnIJz0rjIdG18S25OgggW7BsAfKeeOtd1pt2+m
fDq3vI7cloLQMImPv0rFTxrqJ8rGjQrvjLMcng1lTlUTlyrqaSjHqXvBY/s7we9nqccFjdyecywM
QCRjivPLWGZbWzBtLLi6OfmHHuOetbGuapc6zqWmXb6WUO1kO1iABWRbW2be1zpkqhbsnG88e9dN
GDjeT3ZEmnogeOVYJx9ksz/pgPLj/Gn3kcu3UwbSywzqQSw+b681DNCFhuc6bIc3Yx855561LeQZ
GoD+zJGBZM/vD830rdMkfdLL516BZ2RzbLzuHPTrz0pyJIZ4/wDRLLmxI6jrj69KZcwDzb3Gmvk2
q8eYfm6cU7yMzxH+ynXNgRnzD6Hii4xtmjh9O/0Wzz5T9COOvTmmWiTCLT8Wdl/rm/iHHPbmnW1u
2dKxpcgPlvk+Yfl68VFawYh08f2VJxcNn94fl960ixHffCNGSx1ZWigjH2peIjkdD196X4wpu8NW
+2GCT/ShnzTgDg034RR+Vaayv2doB9qU4Jzng81J8Y49/heHFs1xi5BKhsY4PNea/wDekbW9w6vT
hjTLPgD/AEePp/uiphUGmc6VZDGP9Gj49PlFWK4qnxs0WwmKTGelKRzSY44qBiYrivjEGGiaeyxw
uRdH/WngfL1rtV6VxXxji83w7Z/uDNtus4BxjiujCfxYkTdonVCe2t9Mtp7uaKGMxRjc5wMlRVHV
5dD1Gxnsby8tJIWUF0MvYHINO1HSLbW/DdrY3fmCMxxP8jYOQtcv4r8Jafpmg3+o2y3M0ywhQry8
EZFVGMHOzetw1sdBfw2kPgO+h0/yZLZbRxEAcoRVP4VFh4KgDLGh85+E6VFovzfCaQNblT9il/dZ
z3PGaf8ACcFfBsSeQYcTPhCckdK1lHlpTXZkp3aZ1JbPBox2pGIGAetLyK881EP3sY71wegx7Pi5
q6tDAFaM4I+8eAea73H4VwukxbfjFqDrbMgaI5kLdflFdeGWkvQiR3eOcgYHpXBeLww+JegOscJB
C5Zj83U9K76uB8cIB8R/DshgLcL8+7G35jRhfj+THLY71gvPHfmuG+MCMNK01o4omIuv+WnYcdK7
oj5j9a4j4wxh9Esf3BlK3WeuMcUsN/FQPYn+KqvL4IjMccUjeZGcSdOlamiajpy6RaRz31ossUCC
RfMHy8Vl/E2PzPASHyjLgxHaDjtVbSfBelXelxXeLiN7q3XeFk4HFbtRdL3u4up1IvrKa4SGC7t5
JGGQitkkeoqxjnK/jXPaf4TsNO1KC/hedp4E2Jl8jFdEqgHI4z1rjmo/ZKGuoPUc0zBDH0qZueKY
w44rMViJhgmmHPepSOTUTjjNAjN8Rru8P6hwrfuGwG6Vl/DIsPCsSuqKRK/C9Ota2vqToN8uzdmB
vl9ax/hduPhYBo9hE7jGa66f8CXqHU6mkHB9aVsCmjqBXMyj55/acUjxfbv2NuK8iPWvZP2oIwPE
Vk+fvQV42auOwFSX/Wt9aZT5f9a31plSM1bb/XJ9a+rvAQxoNkD1FlHXyjanE6fWvrDwMP8AinrJ
ietpH/KiYnsbynipU6VFx0xT1b5TtqSTk/Dir/wnWpHD5O7nt2rsQAKw9G0ie11281N59yT5Cx4+
7mugVOMHrWlWSk1YiMbI5bxdraQm40n7M7+ZBzIvbIqDwfrMVraWGlpbSyNMxyx/h5711wtUdyxU
Envip4bVUcOAuR3xVKrFQ5bE8j5r3CRWEbBRzggVm+GND/smKYvO87zPvJYY2+1bSp61KqEGslJp
WRpYi29T605QAM1L5ZORS+VgccVJVjzR9RisPG+qXk0U03lZCqOnOK2f+E1tgQn9nycRb/vfp0rr
PsaHOVXJ5J2jmk+xx90UnHXaK6HVjK10ZKnJbM5rT/F0N7fWlmllIpuehz92s/xgiHxxor7pAV2g
ADg/NXbR2yJJuCKCOmAKwNb0K6v/ABNY6hHdpFDa43IVOWwc0qc4qd9hyjKx0Lry/PJzivD8RbGB
F0cXR6fWvcX6MR3zjNedDwTqexwNUjBMxcfIenpWmGqRg3zEVoSdrI5S6EZjugVujmZcYp12IS9+
Ct19xc/p0rqm8F6mwlxq0a+Y4YfI3Ht1p0/gnU2e4I1dMygBcRn5cfjXX9Yp9zL2c+xyriLzZQY7
rP2QfyH60sKRebANl2P9Fbp9D1rqv+EK1ItI39rr80QjGUPB9etOXwRqivGw1iM7Iih/dtyfXrR7
en3H7OfY5G2WICwwl1u2vgH8etFusPl2Z8u8BNw3Xt9a66HwRqitbn+2EPkghv3bc5/Glj8DaoBB
jWYz5cpcnY3I9KPrFPuP2Uyh4P1230OC9k+x3U5muQAGOMfTjpWvP8PknNxIdSuo/tUnmkBAduec
D86gHgXVTHsGtRjM/mk7G6enWrsvhbXHWYHXQDJICOG+UfnWM6kb3hKxcYyt7yJLfSE8GG78QGW5
vdyLF5W0DqevH0rkfEN1b6lr+o3/ANnvI2nt920HI6Djp1rqdQ8Ia5dRTIdd+V9oUAMQuPxqE+A9
XZ3Zdci+aHywPLbr69aulUpxfNKWopRm1ZLQxPBQiHjDQ9iXefLOC33eh61sfFCMf8JdpodJyfsx
wU6dT1qa08D6xBcwSrriBooSnCMMn1609/BOtvPayya4jmFSCWRjnP405VKbqKfMNRly2scPYrDv
0vbHfDF7/F67h14r1jxt4dfX1tImuZrcQTGTKKDu4965iHwHrCLbBtdjPlTeYfkbkenWrcnhPxA0
Rz4gGWm35w/A9OtZVpQm04y2LjFpbEE/w+DrcodSvFE0gc/uxxWb4u8IJpOiajqbXl5PuVF8sKB3
ArXk8J68wuduvY8xwV+98uPxpl94P1u5SdDryhXUKBhzgjv1qITs9ZlOOmxZmU/8KgJZJgv2EAgD
5uv8689tkt/PsMR3xxav17devHWu5fwfrZtjbjXV8v7OIiNrdfXrVWPwNq0bwOdajIjiKMNjfMT3
61tSq04X13M3GT6HH2RhzpmI73hn69vrxTIfIFvb4S//AOPw8H19enSuyg8C6sgtd2uIxhYlv3bY
bPamx+BtYWKNTrceVnMhIRuR6da0+sU+4lCSOSuVgFtdZhvji7HPv7cdKS88ll1Qsl9gMnTj8uK6
6fwNq7pcIutIpkmEgO1uAO1E3gfVpvto/tuMGfbtyjfLj8aFiafcfJI5acW7T3waK9P+hryPw/Wm
qIDPD+7vuLE4wfY/rXWP4G1dpJ2GtxjzIRGPkbg+tOj8CasJEc65HhbcxEbG5OOvWn9Yp9x8kjkL
IW+/SyI78fI+3Pbr14plqluYbACO/wAi6bHP8+K7K18BatE1pv1yNhAGDfI3z5/Gkg8BaxHHbL/b
seYpjITsbkenWn9Zp9x+zZc+EIUw60qJMv8ApK583r36VP8AGJVPhJN6yt/pS4EfXoa0/A+gXmhp
qIur9bs3MokQhSNo545qbx1od3r2hixtLtbWRZRJvYE8DtxXG6kfrCnfQvlfKX9HH/EoseuDbR9e
v3RVojBpun27W+mW0DvvaGFYywHUgYzVjyznOa5qjvJtFJaEGPXik/nU7R9DUfkYYMOtQMjwOlYv
jPw+viPTI7FrqS2CS+YGQZzxjFb3lt0o2HpVRk4O6E1c4aXxvb6eZ7B9OndrACItu+/jjPSs/wAS
+MbTVNDvtM+wTx+bAG3huexx0r0R7VC5fYhJHPA5phtozz5aZxj7orpjXpp35dSHGT6nIeFzG3wi
Y4lCfZJgQ33sZNYHgLxVaaRolvp/2K4k8yVnDE9M/hXp6xBYtm0bDxjHFRm2iDKoRRj0QU1iU+bm
ju7hyM40eP7VhETpsoLy+X97p79K2PDPiKLXJrtIrWSD7MwBLHO7NbDWcbL9xBz/AHRSpAIjlFUZ
64HWsp1KbWkSkn3KPiTVU0XSnv3gMwVwu0HHWvPI9ft7Xx3c699lunD2+7yweOQBXpxlilkktnUg
jn5l4P0pwtYSc7Y+R6CnQrxpp3V7g43K+gaimraRBqCRmJZgSEPUYNcZ8RZIbfxnodzLHPIYk3gJ
904bODXoMcewFVwq9sUs0CyKCyqSOhI6UUqqp1OawNXVjio/iDavDHJ/Zkw8yUoRuPHv0ptw9t4/
tZrDE9j9imDlhyX/ADrtUs4sconXP3RU0drGj70Crn0GKp1YLWMbMfKzj/ibEE8ANE4lby2jX5ev
HGazdE8a29npkVg2mzsba3U7ifvCvRZIQ6FWVWU9iM1H9iiBz5aHj+7RGuuTlkrhY4lvHduXjUab
Ltki8zIJ49ulbnhnVItd0wX8UDwLvKFXPPHetoWMY52J7DaOKI7ZYydihQeoA4qJyg1ZKwJMgKAD
HNRkd6tvG2R6UwxYJArGwyqV5JNMZasvGQCaiZM/WkTYzNeQHRb0fMR5D9OvSue+E5H/AAizbQ4/
0h/vda6u+t3nsp7dX2GSNkDemR1rE8HaRcaDpcllPcC5dpS4cDA57V005pUpRe4W1Ni683yX8naJ
Cp256ZqtpVzcXNqGurcwTodrqehI7j2q43NIBWDGeC/tQKP7ZsG6Hya8WNe1/tQ8avpo5/1B/nXi
Z61cdgKsv+tb60ynS/6xvrTakZqWvMyj3r608Frjw3p/PW0j4/Cvkyz4uE+tfVHge5STSNNwRiS0
VQc9x2omSdKCelTIBgDtUaDnHpUyDuagRIoCnAFTIBUaDNWI1FAxyDAqRBSoucCpkjGehNA7CLHn
ipVX5sY5qRI8D3qVYxnIFAyNExmlKZHbFT+WTSiI460AVdnGRTWXFXPKOBkflSNGKQFPb60wqKtv
GMVCyGlcdiEqDxjpTSo6YqUrjvTSOOaAIGUbiTSRkkHcPpTzyMUn4UXCxD84m3bwI/7uKsYBU4xT
CPalxgZ7UXFYeuFFPUDGfWokUkZzwalQHHsKaAeFHBxSrsMvl5BbGcd8U5FJ5qRIl83ftG7GM0yg
VRxx3qRUznC0qxndgelTKp200BEqAHoKQr2NWRH7UNCDztyRQBWMYzgigqMDAqz5Zxn0pCmOaGBU
2AcYprKMHirTR55xUTrU3Aq7QMjFNCgZFTuB6VGQBk9KGwGbcdqQ8U4gbc0xgdpx1pXEIcU0KAeK
XtijBz1oGKRk04Y4GOKaCCcAg461Jj0p3AAO9P25xQo49jUirxRcAAHQDrS7TT1XgYqZUGc0LUCE
rj8aXZzVgISOlAjOTVAQFRjjrTdnGKs+XntSGPrQIpshPfB9aQrg8VaaP1601oz1oArFOKjZMcDv
VkpzUMq8DHPNIRCQcU3Bqdl4qMjGeaAGEcUAClAox2oAayK2CV6U3y1/uipKci5OcUIYxYlxkCpd
gxilj6YYVNszzTAjVDTwmKegw/INTCPHbrQMhRMineXxnFWVipwi7daoCoEUjimsnNXRF8p4pnlH
vQIpPHntUPyktg5wcGtF0qBoRzx1pBYz1UgYPPvTWTjgc1ceLAxULpjikBTcY7VWmUngDFXXSq06
nGUxu96BECghfm5PrRTzzwKbjBoA8H/ajU/2npZ9YG/nXiRr279qHJutKc8jy3A9ua8QNaR2EyrL
/rG+tMp0v+sb602pGaMD7JVY9jXtnwt8RQzWEelTS7JFO6FientXh+a0dK1GWzlVkYgjkGqauiT6
806/SfEc+I5Rxns1agU189+GviVcWkSpdGO4UDgP1rpYvi+igKLWMKOwc1HIxHs8SnGcVPHGT2rx
lfjGh/5d4x/wM1MnxmjBz5Cf99mjlYXPao4zjp+lWIYWznB/KvFE+NEfGYF49HNTJ8a4h1gH/fw0
crHc9vSE+hqxHbkj7p/KvD4/jbCOPJB/7aGpU+NsA58o8/8ATU0cjHzI9vFu3905+lO8hgB8h5rx
H/hd1sRjyWx/12NOHxuteMwyH/tsaORj5ke1tbsB90/lTGt3z90/lXix+Ndm2cwy/wDf80p+NNhg
DyZuP+ng0nBhzI9keFhwUP5VBLAQfukfhXjv/C57AnmKfr/z3NI/xl09uDFcf9/6Xs2HMj1x4znG
04qFkOSMH6V5K/xh04n/AFVyP+29RH4vab/zyuf+/wDRyMXMeuMhyABTGQg9K8kb4u6aTjy7n/v/
AEL8XNMx/q7rP/XanyMOY9ZwccA0hU4wQa8mb4s6WcfJdf8Af6nj4s6UFB2XWfaWlyMOY9ZhQmMD
BzViNCBjBryGP4taUF6Xo5/56ipo/i9pIIGb3P8A10Bp8jC568i9OP0qwi4xxXkCfF/Ss53Xn/fa
1PH8YtJx9+8H/Alp8rHzI9eji3Z6gfSpVgxzkn8K8hT4x6Up4mvR7blqZfjPpPea9/8AHaOVhzI9
c2Dng/hTxCcZwcV5NH8adII5mux+C0h+NGk7yRd3wGOgC4p8rHzI9aaE+lMkiOOAfyryr/hdGk7c
fa778lqJvjJpJP8Ax/agPwWlysXMj1R4mUEgGothxll5ryqT4waS3B1HUR+C0i/F7SP+gjqH4qtL
kY+ZHqEkfP3ahkjPYcV5e/xa0dv+YnqA+irUf/C19G6f2rqI/wCAilyMOZHp3lsG46HtTSpx0Irz
F/ino7ddX1H/AL4FRn4n6Mf+YzqQ/wCACjkYuY9QIJ/Cmgc9K8uPxN0U/wDMa1D67BTl+Jujcf8A
E81Dj/pmKOVhzHp6KFY/Lgmp16V5WvxM0YNka3ff9+hUq/E7SMY/t+9H/bFf8KORhzHqQUkj0qdE
OOleVx/E/Rxj/ioLw/WFf8KmX4p6R1/4SC6H/bFf8KORhzI9VjTj3qVY/mx2ryuP4p6PjA8QXH/f
hf8ACrCfFXR+3iCX/wABxQosLnqKpxTvLwcEV5mvxX0YYP8Abx/8BhTj8V9GPTxBj/t2FPlY7o9K
MeTzTWi5rzxPixouAG11G+tsOaVvitopYH+24f8AwHp2YXR37RVG6YHNcE/xW0XfzrUGP+vemP8A
FLRcca5bj/t3pcrC6O7ZKhdK4c/E7Rjj/ieW3/fio3+JWjnga5bD/thRysV0duyg84qN156VxJ+I
+jEf8hu1/wC/NMb4iaQemvWef+uNDiwujtmG0jHFNb5NuSMk8VxR+IOkEc65ZH/tlTT4+0lsH+3r
EEdzFRZjud0FzTkG3qelcKvxA03J/wCJ/Yf9+qJPHelSxNHJrtgysMEeXiizFc9ARAePzqRVw4XB
NcHH8QNMVRt13TgQP+edTwfEHTATv1vTmz/sUWY7nepFk9DUyRY9xXCD4i6aOmsaYB7qami+I2mA
Y/tjSz/wE07MLndrHjoKd5R6jr9K4qP4kaYG51XSyD7EVM/xI0nZ8uoaXn6mizHdHZeR6ZzTTCcn
iuSj+I2mnn+0tIA9Mmkf4iaZnI1HSv8Avo07MVzqZIAeSDUTxD0rmZPiJpgAAv8ASsn/AGjUT/ED
TT1vtL/BzSsFzoZ48PtwaryxYrBk8daaeftum+/7w1C3jjTDkG+0/wD7+UrMLm3ImFJxVSaJS4cr
kjp7Vjt4z0wk5vrE59JKhfxdpR/5frP/AL+Uahc2GTnjvVa6lSJhECDK3b09zXOaj4wsY4mb+1rO
FR3RstXnXjL4l2tvaTWujM7SSDEly5+Y/SizYjm/2htah1TX0gt3DRWq+WCO5715Qau6pePeTtI7
E89TVLPNaJWQipL/AKxvrTadJ/rG+tNqRl2iiiqJHBj60bz6miincBfMb+8RSh2/vGiimtR2F8xw
PvH86PNf+8fzoooAUTSY++aUTSD+JvzooouFg86T++350omk7u1FFILAZpP77fnR58n980UUBYQT
y4Pzml8+Q/xn86KKYhGmkA4dvzo8+T++fzoooAUTv/fNHnSZ5kP50UUAIJpOzt+dOWeT/no1FFAA
Z5QMbzigXEnZ2oooAUXMvZz+dKLmbP8ArD+dFFAALmYH/WN+dL9qm5/et+dFFACi7n/56t+dH2uf
P+sb86KKAF+1z4/1jUhu5+8jfnRRRcA+1zf89G/Ok+1zf89WooouAv2ufr5hpPtU+c+Y350UUgD7
XP3cn8aPtcx/jIoopgH2mbr5hoN1P/fNFFAALuYjiQ0v2qfH+sP50UUAL9sn/wCejUfbJ/8Ano35
0UUXHYBe3GP9a35077dcDpK350UUXCwHULnH+tP50fb7n/nq350UUXEH2+56+c350fb7r/nsfzoo
ouFg/tC6/wCezfnR9vuh/wAtm/Oiii4CDULr/nq350v2+5/56miii4CNf3JH+tb86Pt1z/z1YfjR
RRcdgF/cj/lofzpP7Qucf6w/nRRQIDqFz3lP50f2hc/89TRRQA7+0bntK350f2jdA8SmiigBf7Tu
8/6wn8aUand5/wBaR+NFFFwD+1Lv/nsfzpf7Vuxx5xoooABq14Okp/OgareE8zsBRRRcdgOrXhGP
OP50n9rXoH+uaiii4hP7WvD/AMtm/Ok/tS8/57MKKKBiHU7zOPOP50h1O8xzM350UUANbULlhgyt
+dV5JpH+85NFFIRGTSE0UUMCrJ99vrTaKKgo/9kKZW5kc3RyZWFtCmVuZG9iagoxNSAwIG9iago8
PC9UeXBlIC9YT2JqZWN0Ci9TdWJ0eXBlIC9JbWFnZQovV2lkdGggNjQwCi9IZWlnaHQgMzYwCi9D
b2xvclNwYWNlIFsvSUNDQmFzZWQgNyAwIFJdCi9CaXRzUGVyQ29tcG9uZW50IDgKL0ZpbHRlciAv
RENURGVjb2RlCi9Db2xvclRyYW5zZm9ybSAwCi9MZW5ndGggNDMxNjU+PiBzdHJlYW0K/9j/4AAQ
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
xcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwD48oooxVkhQBTs
UqqWbaqsx9FBP8qQxuKKm+z3BGRbTn/tk3+FKlndv9yzuW+kLH+lAEFFW/7P1ADP9n3mPXyG/wAK
VdN1EgH+zrznofIbn9KAKlJWgmkas+NmlX7fS3b/AAqYeHfEBGRoOp4/69m/woCxlUtai+HtfY4X
QtTJ/wCvZqQeH9dMix/2LqG987VMBBOKAsZlFbK+FfErLuXw/qRH/XA06Lwn4mlIEfh/USfeLFOw
WMSjHNdAfBPi7r/wjuoY/wBwf406HwN4wmUtH4dvSAcHIA/maQWOdorW1Lw7r2mruv8ARr2BfUx5
H6VmbGzjy5P++DTAZRTyp/uP/wB8GlWJz/BJj/rmf8KAsR0VJ5b5/wBVL/37P+FL9nmIyLe4x/1y
b/CgLEVFWI7a5yCtpckA9RC3+FK1pdMxK2d0R7Qt/hQMrUVYFleH/lyu/wDvw3+FKLG9JwLG8P0g
b/CgRWoq5/ZmpZwNMvs+n2dv8Kk/sbWMZOj6hjr/AMe7f4UAZ9Lir/8AY+sY3DR9Q2+v2dv8KZ/Z
mpZx/Zd//wCA7f4UDsUqKvx6PrEjhY9I1An0+zt/hXR6d8NPGF9AJU0+CBT0E9wqN+VArHG0oFdh
D8OPFT6odOa3tY5Qm/c042EezVc/4VT4tWQIRpgz3+1D/CgDg8UfjXfN8JPGGflGlt9Lr/61QXXw
t8X2uwvb2L7nCDZcg8n+lFwOIxR1ruT8LfGHmtGLaxZx1Auhx+OKf/wqjxkGwYNPAxnP2of4UXCx
weKCDXdp8J/GTrv8iwX0zcj/AApy/CbxqcA29hg9/tQ4/Si4HA0uK76T4SeMVA+TTmJ9Ln/61N/4
VP4y37Bb2APr9pH+FFx2ODxRiu/Hwi8ZYyU07/wJ/wDrUg+EfjEtt2acPf7T/wDWouFjgKMV39x8
I/GEKFgunS47Jc8/qKW3+EfjCVCzJp0H+y9zk/oKLisef0V6CfhB4wB+b+zQPX7R/wDWqtdfCnxp
AQVs7WcH/nlcA/zpXHocOBRXbS/C7xvGQBpUT5/u3Cmof+Fb+Nf+gG3Bx/rVp3EcfRXXXXw48awQ
mVtDdlHP7uRWP5Vm/wDCJeKdpb/hHdSxjPEJoHYw6K2R4X8S7gv/AAj2p5Y4H7hqn/4QrxduKf8A
CO3+QM/coCxz9GK208JeKXkMa+HtR3D/AKYmlfwh4qR9h8PaiCf+mVILGFijFdHD4H8YSvtTw9fZ
xn5lxTZPBXi5M7vDt/x1wuaA5TnyKTFdPF4B8ZSBSNCnAbpuYCrkPwx8aycHSUjycAvcKKBWOMxR
iu8T4S+Nn4+x2Se7Xa1dtfgz4skYCe50m3U9SZ92PyFAHm2KMV6bJ8GfEQR/s2qaTO6HDIXZf1Ip
sXwX8VuoMl7o8WeoM5OPyFAHmmKAK9BtfhJ4ouLm8gFxpsbWsojy8pxLkZ3Lx0qWT4NeMVGUk0qT
2Fzj+YoA8570ld+3wh8bqf8Aj0sD9LxaY/wl8bqu77BaN7C7QmgNDg6K7qT4T+N0XJ062PGcC6TJ
qNPhZ43ZFf8AsmNc9jcoDRcDiKK7pvhR44DAf2ZAc9xdJimr8K/HBm8o6VEOPvG4QKfxouBw9Fd0
nwo8cOSP7MgXBx810gzVG++HPjOzlMcmhySELu/dSK+R7Yp3A5OkxVq/srywmMF9aT2sv92ZCp/W
qxFADaKdSGgRA/3zTac/3zTahlFoCnAAcnpSCul+GuiJr/jLT9PmGYDJvlHqq8kVQjr/AIW/Cefx
Bax63r8klnpb8wwgYknHr7LXtnh/wv4f0O0a20/T4kiJz8wBYfj1rUJCqscShI0AVFAwFA6Ckzxg
0EtjFsNOA4to6cLKwH3bZB7CgZB4oVn3HjiixFxWtLHp9nXn3NL9jsjwbdQB6E0uRnpTlJJIOOKB
pifY7LGBDj6Mad9ls8Y8kn/gZo7jHIp460WGItrabceRx/vGkNnY7w32ZNw6Nk5FO3HGKUe9MSAW
1qesII+ppphtElRfsikNkbsk4NPBx704HjjFAxDb2hH/AB7x/WlFtZ4/49Y/yoBOcGlOaQAkFmpI
FrF75XNO+z2OciwtM/8AXFf8KbzxS5xQAq2tgTk2FoT/ANcV/wAKX7PZY+WxtB/2xX/CkDUq8ijU
B/k2gwPsdtkf9MV/wp+IB0t4APQRj/Coh7mlHWgCQmNThbaH/v2KgiMcV26GCJRNyvyDqKeSRUdz
H5yLjhlOVPoaNRouK6gcRxA/7gpdyH+BMf7gquTk4yM07OPeizGTFweipz/silEgz91PyFQ5yBS4
wOaNQsSmTH8K49NooEn+yn/fIqEg0vONvWizAl8wHGUX8hUbLGZCxijP/ARTcE8ClzgUWFawbIie
YY+O20UbIc/6mL/vgU1ielKelFmMftiHSKMf8BFN/d4z5aZ/3RTe2DQORgdKLAPBTGPLQ/8AARR8
g/5Zr/3yKY2RSduKLMCQFO6L+VLlQPuJj6Co+3WjJxjFCuA8Mo6qv5UMyAEsqjHtUZ/lRxjB5FOz
AkyhGdq4Iz0pfk/uIf8AgNQgZ6Z4p/J+tKzAf8uD8i/980Db3VfyFR5OetKQaLMB5K5+6uR7CjIx
91R+AqMigEkUAPDAc4A/Cl3j+6uPpUZz+FIR60WCxNvxwAPwFOMpAODVcDn1pSDzzTswsSmZscmg
S9zjp6VBt96UdgelKzCxN5hIAyMUqyMDncMfSq/I6UpyAMd6dhE3mZ5OD+FIZB0xz9KiU84NBGSe
1FmA8uh6qv5U0lD/AAL7fKKaQfrSHqRRZgO/dn+BOn90UwiLvEmO/wAopCG68fWjGSOeKVh2ArFn
Plx8/wCyKUiLtEg/4CKado43AH0peaVgFIjIx5ceP90UhWPr5Uf/AHyKRt23pSjBGKdhWEYRkY8t
P++RSbYjn90n/fIpshCIXdgAPWkjZXQOjB1PQigRIgi6eWvHTihhGwwY0/75pgIJzTiKdmAbYuAI
04/2RQfLzjy0x9KafQCgHvRYLBti2kGNPyozGOQiDH+zSH1qN22gtSCxQ8V+HdH8U6U+nataxyKw
OyULh4z2INfKnjzwtfeEfEEulXuXT70E2OJU7H619eq/r6V5x+0RosOo+BP7U2D7TYSKVbvtJwRS
HF9D5oNIac1JVFFd/vmm06T75+tNqGMtivQ/gKpPjqFu6wyEflXngFejfAMZ8bKe32d8/pTewj6K
J5HNLnPWk2qp+XP40q8c00QxGdEAMkiICcfMwGaPNgB/4+YOOv7wcVynxEXdb2O9JZAZiAqduK5K
6jXbd4tblj5g53da7aWFU4c1zmnW5ZWPWjcWgJ3XdsPXMg4ppubPndeWw4/56jpXlE0SlbwmxuC2
FH3+vSklgQvcH7DO2YVx83WtHg0uovbt9D1o3tkvP2226Z/1o6ULf2BK4v7XkZH70dK8lNuA7FrC
Vs23GGxjjpT4oE8yAHTpAPs5/i+tL6ou4/bvserjUdOJC/b7Ulun7wc00arpR241G1+Y4H7wc15X
bQKHsSNOcMqueX+7SW0AKWROmkDzWP3/ALtUsHHuT7dnqq6vpOAf7TtcFto/eDr6Ura1o6LzqlqM
Nt+/0PpXlEUOYoh/Z2B9qPBf9aV4C0UoGnrn7SODJ+tH1SPcars9TbXdFG7dqtsNpw2W6UHX9DQM
X1e1GzG75un1ryy4hO28I0+PJlXq/WnXMB/00/2fBjCDPmdf1oeDj3H7dnqD+ItCUsH1W2BVdx5P
Apv/AAkehb8f2pb4Cb8gnp615lLE3mXP+gW/NuvV/p70CJ/PYmytcfZOm/26daPqce4e3Z6cnibw
9vX/AImsB3KWHB5FJH4o8PEoDqkX7zOzCnnFeaQROHtsWloALdud/wBentTbaJ82BFrZKdr/AMXT
6U/qcQ9sz00eK/DjBcarGd5wvyHk03/hLfD2Af7TU5bYMIetc74E0bS9Q0ZrnUbG3eSK4bYyscKM
e1XPsXgUBSpsNvm/KfMP3q5pQgpONmzXmla5qt4w8OBWdtS+VW2H92fvUkni/wANqJC2okbThv3R
4NZYtfAq7iwsSvmDPzH71SSx+BB5u46f94eZknr2pckf5WHM+rNBvGPhqISA37/u8b/3R4zSf8Jn
4cDOn2yXcihziI9KgtdP8H391Lb2tvY3E20NIq56e9cZ4kj+zeINXgtxZRRRIAiMvIGBWlKlTqS5
bNClOS1O8HjPw8rY+0yk+X5n+rP3aavjXw8xULczkupdQIj0FUtCsdHHhe21PULW02m3zLLt4xRB
d+ClePyzYlihKHyz92s3CF2knoXFvuXF8b6AwiKz3B8zO3916daaPHGg/IwluMOcD913rC1PTzqM
8Go+H1s102GNhI23BBHXFc3p9x/pNgZbuz8r7RmQ7M5XPOK2p4eE1fqRKbTO/wD+E88P7VZZbnDS
eWP3fVqJPH3h5Vyz3WQ+wgR96l0lPDOrJM+m21rKkMmGPlYw1cn4wv8ARri0hGiT2kEiXWJz5OM+
351lCEZS5bMpyaVzpJfHnh9PMcm7IjYK37vuabN8QfD0bThvtYMON/7v1rj9N07U9Ze/t7C8tGmj
kViCuAo/Kurl1nwnZrLaXqQefbhVuv8AR85b+vNXOlCLsldjjJvUlk+IOgJ5g23bFIxIQE7Up8f6
GWCrBfH9z5v3B92qepXOj6/aXGkeHWtk1R4g6O0O0BevJrnv7K1P/hJhoX9pWxvTaYICfLnHXNEa
VOW6sHMzqh8Q9CJQCG8BaMuAVHSkj+IehsYALa8zNkr8o/WoLC90jw7a2uj660EupRwl3dINwZTk
9fpT08S+GL2OKzsUQXN2GjgY24ADHgH2qHCPSOg7kkfxB0eTyttlfDzXKD5R1FMj+I2i7VZrO+AM
nl8gda5XVNJ1PRZtLtL/AFaDzp5iVKISCM4xXQ2Ag8IweV4guYrhry5JgKRbgMDkc9KuVOmleOo0
2Tv8R9G2uws70hZRERtHWnTfETSYo7hnsL7EDhWwo5z3FI/jPwmqyEwsQkmxv9HH3q5zxhpGp6Tp
l7qU2qRrb3M6tCqp8yKeQKVOEG7SVgk2jpJfiNpEf2gfYb0+SFZ+B3of4i6WjSqdOviYoRKenINM
8aJGnw6S4R0t2aOEmYJyc4/nXCXFxiS5/wCJs6gWSkAR9PetKdGnO7sNs71/iJpfH/Etvfmg878P
ShPiLpzeR/xK7wedGXXkdBn/AAptosR+FIn85XY2TE3Hl/NnPWp/h/Pbp4BhvrhxOsSSuzmMbmCk
+tZOMEm7bMWrK8XxI02QQEaXegTZxk9MUi/EfT3WArpN4POkMYyemO9Pg8d+GZVtitvODOSIx5A7
UR+O/DUkcREFztkkMa/uAMNRyf3B6kf/AAsjTwm86Re487yuD39aG+I9iqzONJuyIpBGeeuawPB/
iPTdEivjqE093592FT91nZ1rtvDuvaXrl1e21jC6vbEeZviAzk44qqkIwfw6AmZNx8SLCI3gGkXj
C2K5IP3s+lLJ8RrRGnUaNeExRCXIPBB7VLqHjXQbO7v7aa2ui9k4WXEQwTntXMCI+JfGeo22n6jJ
bfarQSoHj4QYFVTpwlrKNkLm1Ohb4i2gkZP7Fu8fZ/OyW9unTrRF8RrVmt0XRromaIyD5vugZ4PF
LB4h07w2sfh/UVnubyztN8kyRgq45PfvTh4t0XWhDpFqlzFPqcTRxO0QxHkHk1CjFu6joMbB8Rba
Y2u3RLsCbd/F93FMi+I9rItu39h3i+dOYhz93Hc8Vzs+lTeHfEfh2xudWluJGmDfKhCvlsYNbnxZ
KQahoh+0SQZldf3a8E5HWtuSi5RSW4rk6fEe2KM40K7wJ/J5b9fpTJ/iPbxpcE6FeN5Mgj643Z79
K5rw3oU/iVdRgstcmjNtdqzF0POc8CtDx34l03UdJuNPgku7WaxuVWV1i+8R8px7USpUufligTdz
XuPiLFH9qH9iXZ+zhTw33s02X4iRI0qnQbw+XCJjhvvZ7Vwl3cRl9Wzqd7/qkJ2p93p0p81xH9ou
B/al8f8AQFOfL9hzWyw1LsNandJ8RIHlRP7BvFDWxmGW9O31pLf4h28rWY/sK7X7SjMPm+7jPB/K
uEguY/tNtjUb07rBiMp7Hn60WE8XmaOp1K9O5JAQY+vXrR9VpdijuIfiFBMLWQ+H7wG4laPlvu47
0D4jReQH/sC8wbjycBsn/erhdPuIjBpY/tK+2m8deU+9yOvtTTPGtlIf7TvxjUQAQn6fSj6rT7BY
7yb4jJHDcE+H7siGYRH5uue9Om8fRxtdKuh3Tm3Ck4f72fSuBvp4hHqwbUr/AOS5TPyfd68CnX88
Xm6oF1G+XMKMQE+706VP1an2Ed0/xBj3yxnQbl/LhEv3uvTimw+PYjNEsWgXMZkgMoJbA6ZxXEPN
b/aJv+JlfAfYFIxH7Dn60tvLCZLMnUL4k2TYBTjoefrT+rUuw0juIfiEkslmv/CP3KidWJO77uM9
fypsfxFV0t3/AOEfuVWaYxcsflx3NcNYTwsdJ/4mN9kmQDKfe69ahtpozBYr9vvjm8Ocr1OR19qr
6tS7FqKO8PxGxEX/AOEeuCRP5WA5/PpRL8Rdn2k/8I9ckwuEHznnPccVwcs8ItbjF/f/AC3w5C8/
T6U++miVdV/02/G2VC2Ezt57UnhafYOVHpnhrxZ/bWtz6Y2ly2vlw+YJGbIbpx+tdGwGOK81+Hc4
Pjh42ubiUmyJCyLgDgfrXpZHcV5+IgoSsjOSsNUc9K5f4uhW+G2soRn90D+tdUPYiuc+KihvhzrY
AGfs+f1rnJWjPkZ+p+tNp7/eNMNMsryffP1ptOk++frTagZcFejfARS3jPj/AJ93/pXnIr0j4A5/
4TEn0tn/AKVTEj6FOS2PSnL05pO/p6U7oOKIkM5X4kYEGnkmXmY/c69K5C42Yuvmuz+9Fdb8Rn2x
adulaP8AfNyoz2rkriVdtwft02DMufkr2MLrTR51d/vAn8oG84vf4en4dKJxGTdYW8z5KgY/CnXU
q7r0G7n4K8helNnkUPdYu7lf3K9F6dK6eUz5gdYvMYhLzAtPX2p0SwmSEiG9/wCPVup+tNZ0Mjj7
VdcWgH3fanwvGZYh9puz/orH7vHQ0WEmJarEHsMwXfCN1PT60ltHHtsf9HuwDI3BaltmVmsAZ7sj
y2/h69etJblBFY/vrw/vGwNtFhiJEjRQ4tLrH2o4+bmleJTC+bG5I+1D+PFEBj8uDL3h/wBIJ6YP
/wCqgiPynJF9/wAfXA9fehIY65hTbeE2E5Hnr/GaW5gXN8Tp0xHy5PmdabOF23m6O9Kmdeh680tw
kTPffub0g7ehxSsykLPCjG6I0yUgwLkGTr04pRbqsjf8Sxsiz4zJ+lNuo4y94PIvv9QucHtgUskM
ZlY/ZL0f6GAMt29PrQkCY+3hxNbZ03BFq3/LTp14ptrb7G08/wBmhDtfP7zpRBHF5tvm0vP+PVur
dOtJbQLmwH2G7GFfBLU7FXO4+Gkf/FMzI8CwhriTKhs8EUkXhfwj5KASxMqy71/0kfeo+GkQ/wCE
Ymi8mWLdO4Ic8gEU2DwJoSxIv2q4YLJvH71RzXlzsqstWvQ6VdxQ/wD4RzwfscGSEfvNx/0n+KnT
aB4MPm5a1w7Av/pHeoz4H8Pnd/pE3Mm8nzx96nS+CfDreYWuJBvcM378daV13ZSv2NLRtO0Kzv5Z
tK8g3LJtfZLuO36VxPi2OVvEus4trZ8qv325PA612uh6BpGl3813ZSM88qbXBlDYH0rifF1uG8Ta
04sWkJVfm343cDitMLb2rt26k1dInXQwXNx8OY7aC0jed7UKsKnKk5rlIfD+vrJAf7AiG2EqxyOD
6DnpXXaZczWHw+t7u2gUyw2u5Y2PGc9DWfo3izV7vVbG3urG1t4JkLTSbvu0Q9onLk7jfK7XJtDK
6V4YOmaq1vZ30qylIC3UHpXD2iSGOzBgsAwlYHkfpXVeNbeS+120urPT/t9ukJV542yqnnjNcpaw
FVs2/s2LiZiP3vSt8LFNOXVkTetjtvhcGNjqOVt1P2jpEeOneuMnWXy5hjTsC8zk49T+tdl8LYyt
jqKm3S3JuQcK2c8da4u4gcLOFsICfthOPM68nmppr99IuT91HW/DIM2tatuFsMKvEXXr3rnfEpca
1rxD2ORINu7Geveuh+GqsmvaqGgij+ReVOSee9c/4mgdta14iytnzIPmLYLc96UF+/foNv3ER299
qFhfz3dpc2MEq2ihXUDI4H6Vr+FLq7vfHljc3dzaTTSWp3lQN7HH8qx49Pu7u8nhtNKt5pDaLhFb
Jbgcda1fCNjPaeOdPhutPgtZUtjvw3zLx0raqo2fexMGTfEIuPGibZbRQbMcSAZPBrD8PyS/2toR
eaxI8/B2Lyee1bnxEiZvGkW23tmBs/vOfm6H9KwdAil/tfQibWyVRcc7WHHPaopL9yn5Fv4jqfiQ
zLr2g4khUGbBDjkjcOlS/FQuG0lUeCM/aG5kGeOOlRfE9XbXdBKLbt++PMhwR8w6VN8VUf8A4lO1
IXb7Q2fMPTgdPeuWn/y7+Zeupw000ixXS/bLID7WADs6e3TrVvWtX1O7sb+3utXt5YYnTy1deE/S
q8kMki3Mf2exz9rUgDnj1PvVjVdO1OLTb6/lsbOO2kdRHIzD5vrXe3HRMhHf69p17qngSGxsGga4
eGFkZz8nHJrmD4Q8SmSU7rAK1sI+o+9+XSuk1e9vtO+H0V7YyQR3McEW1mAKc4zXLP4r8UiR1F9p
/wDx6+YBgferjoqq78vcuVjqntLmw+HVxaXTxLPDaOHZeVBqv4ASW7+HQhjnhkklSaNHAwuT0qW1
ury/+Gc15eSwy3E1pIWYY2k5qH4dvLH8PPNRrcSxrMymP7oI5FY2koSvvcHqzBtfBniiNLFWudOJ
hdjJz1B6Y4rN1nSdU0JbBNS1Cyjae6YoVXcCPTp1q3aeKvFLx2DtqtixklZZMKMEdqoajq2sarHZ
vqN5ps7Q3hVCQMAen1rtpqtf3mrE3SKEsri2lc6vagi+AB8vt6V2fwulY6/ram7jmwFICrjb81cd
K0wt7rD6UCL0dQOnv711/wAMmf8A4STWQ72bDy1IEI+b73ejERtTbKi7nO+KpnGu+JE/tKKLEo4M
f3OR19agS+ura+uJodcjglWwBBRMEDA5zVrxc0o8SeJQH0/BcFRIOR0+9UVjaX2oao1la/2dLPLY
YVTgZIA/Sqhb2av2Bo19O0DxHrtvaa4mq2s0VxZld0mdzHkAnireleGNc0y+03Ub+/tGt9PVnuBG
CSyjJ44qgNV8VaHcWuiyX9laiKyLNCoUgNyQR7U7RPEevXmo6JbXmsWk8F45juIwo/eLnoK55Ko0
2noVYdr+u6drXibw9qGl6iBD54jZXj5Yh+g/Oup8daFqOs3Omvp08EItpi0vmfxDIPH5Vz3jqxtd
M1/w7b6bDY2kLXG5kKgEneOR71s/EvVdT0p9LbTb+K0E1yVl8wA7hkcCsdfc5PMDA8YeKNNmtM+H
dQOmzw3gS5aOHZv6jHHXkVzWpXcm/WXOsoreajH930yea7HxNpuna3Zy2/guLTpb2K6V7zjHB7nP
fNcjqYuYrjXIjNpyPE6Bgyjgg85rrw7ilZbha5Hd3DeZfgazGP8ARkbHlfd6c083LtcnOsof+Jfn
/Ve3Wi5kuPtF632nTP8AjzQjKj0HX2oikmM8YFxphDaeTjaPT+VbPYaTG212xn08f2zH81o//LLr
jPNJp10xOkE63G25pAf3X3utLZvP5+m/6VpfzW7g/KOevT2pthLOo0r/AEvS8+bICQo557UJ2GNs
rgm3sM6wh/09lJ8v73I4pJrjFlcbdaQY1Ec+V+lOimn+zW+brSyF1AgkIMdunHWkuGnMF4GutMG2
9UfdGB/9enzF2uP1K52jWG/tlBsmj58r7vJ4pb25YXOpf8ThF/0VGx5f3enNGovKq6wou9NwrIRl
Rx9afdNKbi+zcacP9CRgNoyOByfalzILDDdEz/8AIZHzadkDyupwOaZaXRabTc6wvNq/Hl/e681K
kztNCBPpu37ASfk5zj+VJZMxOlFrrTtrQydF69enFK4rEdjeMV0g/wBsByZXX/Vfe5qK2nIggl/t
gbvtxVj5f3unFTWc0zQ6Y63WnAC4YYCjnntxTBLKbQf6Zpo/0/P3P/rdaq4Bc3DLbXe/VwMXgw3l
/d/2aNRumB1cf2xgAp/yz+4M/rTrqWVV1Fjd6cQlyuPkHGc9eOtJeyyifVf9L08EIjDKDp78U1JF
J6HQeAJi/jwI175ubE4TbjHyjmvTT0ArzDwJK58fWxa4tHDWTHbGPmPyDn6V6e2K83F/ERPcaMZ5
rD+Ja7vh9rgx/wAurGtwDnJJ9qx/Hyl/A2tgj/lzeuJmZ8fSdT9aYafJ96mGqLK0n3z9abTpPvn6
02oGXBXpn7P4/wCKslI7W7/0rzMV6d+z6CPE9yw7WzH9RTYkfQBwO3NKMZBoI79acB7DmmiDkfiK
2F0798sYMrckZzxXKSynZcf6bGv74fwdPau18aaffXxshaJC4jcl956CsGTw7rpEu2Gzy0oYfMOl
epha0IQtJnBWpylK6Mm4nY/bM3w+8vOzpSSzkG7/ANOx+7X+D6VszeHtcf7ThbL52BX5h2/Clbw3
rjmcqLMb0AXLDr+VdX1ml3M/ZS7GM04DSBb5hi2HRP1p6TkyxZvnJ+zMcBPrWw3hrXS7kPZZMQUZ
Pf8AKpU8N67vVjJZjEOwnPf8qTxNLuNUZ9jAglMj2QGoTAmNuQn1oglwbILezHLtn5eprfi8M68p
tybiyAjjKkA9Sfwot/Cuvo8Je9tMISWx3H5UfWqXcfsp9jAjlVhbf6bOQbg5IXmk85DCc3t1kXWB
8tdFF4U1xVize2nyyFj16U7/AIRPXPKKjULTPnb+AelL61S7jVKfY5y5lQC6U3l3/rx0XpS3c0eb
7Nzd8FAcDp9K6FvCOtOkwGpWy75A2cHgU9/COsubn/iaQIZCCuFJxij63R7j9lPsc1O8W68/0m9/
1K54+lKWj8yQ+dek/Y/T/PNdLL4R1dzO39qwgSIFHynj3qT/AIRHVS5Y6vEAYBGAEPX1o+t0e5Ps
p32OXhaIyW+HvifsrHGPrSWzIfsA3X2dj4zXUjwfqavE39sL8kJjbCHk+tEHgzUEMBOtgiIEFShw
SaHi6PcpUp9i/wDDNN/hSVU8/D3Ei5k+9yOtQx/D63VEU6retskL4wOtQ2vg3U4kgUeIHAidmIVS
A2fxp6eDNSVEU+I5ziXeeD09OtccqkOdyjO1zeMXZJokbwBabGB1G9wZfM7daV/h9ZMJS2oXmJGD
HkcVCfBl8UIbxBcZMu/IB/LrSy+Cbt1mH9v3KiRw3Q8Y7dan2i/5+fgO3kbGgeGbXSNQnvYrmeVp
UCFXIwBXFeMI1bxHrmba5clB8yNweB0roJPBEzNKRrtz+8A7dMfjRJ4HZ2ndtbuR5sYQ4TpjvVUa
1OE+aUrinGUlZIsKF/4VgE8p9v2P/V7vm61w0MCb7Q/YLsEW7Yy/T612S+B+f+Q3dEGHygNv60qe
BI1aA/2zdExxlD8g5zWlPEUoN2e4OnN20JvBKKngGWII0RYTHY7/ADHiuH0u0VzpsTWFyubggkv9
0E8muxi8CRIbfOs3jCHI+6Oc0R+AoVEP/E4vD5TlhwOc1MMRSjKTvuOUJPc3PD2j6foMM0Vlcsyz
Sb2MkoPNcf4y8O6dpdnFNYwzXbz3eZB5wO09c8Vp/wDCB24jAOrXpCyeZ0HJ9KF8B2jwsp1S9w0v
mcY49qyhUpxnzczLak1axz2jaldaBdaldWulF5HKr+8c4YV1LeF9C1Qz396zxT3qq88a3IAUnHHt
UcvgGxkS4B1O+PnMC3A4x6UkvgHTnaYtf3371Qp6dqupXpSd07MEpJWJLvSdM8NRz65pJFxewwCN
YpJwwYcdhXOf2vft4mTXjpKfaza5++dgOOmK6AeANOLPuvrwlovL7cD1+tOXwFp25W+333ywmIcj
BH+NOFejH4ndk2k+gWOl6Z4nhttc11Ut79ojH5a3AUBRnHFSQ+FfCtgsN1ayhp7TdJADdZBccjjv
zUcfw/0tGgP2y/zEhUZYc5psPw90mMwFLy+BhJK8jnNZOrT6SdjXU5bVtZ1HXJdNutQ0m2E0Fwdu
1sBec+tdJps8Pi+Gc+J4ra2Nlcj7Nsm2E5696kT4eaSscSG9v/3cpkX5h1pR8PNFZWDXN+waXzTl
x1rSdehKNloTHmuSv4V8HBnZrhQHcF/9Lx81c34o1K9uLPUNFGnWkljayr5GG5YA8E810Mvw/wBF
dZF8++AkkDn5xwR6U6f4f6LJ9p33F7+/27iHHas4VqUXeTbKabI/EckLfDn7Gpt5JxbxFrfzBxgi
uKNrILkkabakNY4/1nf0613D+AdFYzMZb4+bEI2/edhTv+EB0MsHEl6D5Pk/6wcrW1LE0qadr6ku
MmRaJNbJ8NFsHNrHdNaygW5lHPJ460vw5ls4fBMVpeSWts0zyKYfNAyDxxT4vAOhRtE4N4WijMan
zOxpIfh/oMRtWDXmbcnZmT19axlVpNNXepaTQ638OeBxBAqPbYjcmP8A0v8Ai796F8NeA/LUZswB
Nu/4+/4/zpsfgDQAkQ/0z91KZF/edzR/wr/w9t2hbojzvMH7zvUKrD+Zhqef3ttIPt4Gn2RUX3yj
zOCMnBPPWup+HUsFl4g1ae8FnZxNEoWQyAFjnoa1Zvh9oT+cB9sAllEj/ve4pzfD7QJBcGVbz99j
f+964roqYqnODiTGNmcj4rjM3iTxA8NnZTxSqGRzJ98cdeaj0+4vtO1hb+0s7GO4j075GLZ5x069
K7KTwDoLvMWF3+9jEbHzuwxj+VOHgPQdxdhds3keTnzf4aUcVTUeUtIr6Tb6Fr1naar4kNkuryQs
rgTbcJz0APpU8Wj+DLVbW5sDZC4t97WR+0Z+f29eaWHwB4eSSFwt1uhjMafvegPX+dJbeANAU22F
ul+yljGfN7msHUpt6NjOOvtW1fWrjRrjVLeweWC927gwG0bh05rpPipc2t/b6ZJYPZXphuyHDSD5
M/1q7H8PfDiRxR7Lv93KZRmb+I0jfD7w55bLsu8GbzeJv4q0lXpNxa6CTOOsNW1bQn1efS4LCOWS
ZASxBBHPX3ra8Z2OiSaDd31jFp8usTiJ7pTL1z97IzxzWzN8P/DkouQ8d1idw8n748kUN4B8OM1y
zRXRNwgWT98eQOlEsRSbUuo9Tz+aGZ5rofYNP5sVwd45IA469KbDFN9otj9h04ZsGU/P7Hjr0r0L
/hAPD29m8q6+eHyT++P3f8iiPwD4cWaJ/Luf3UJiX99/DitPrlMfMee2cM7NpZOnacB5bjIkHHXp
zTbGOQRabnT9NG24fOHHy89uetehReAPDcLW2yG5HkbhH++PfrRH8PvDcYh2RXX7mXzEzMepqXi6
bFfU86SGcWm0WOm4W/z98Y7c9etF3HIsGoKbLTf+PpWHzdR6n3r0X/hX/hvymT7Pckef53+uPDf4
UXHw+8NyJODFc4ncSPiY9RS+tRuNTPP76GUDVgLPTiGWMjLDJ+tOlSZrq7P2Kww1go5ccnj9K7yb
wB4dk+0kwXRM6qr/AL4jOKcfAXh13ZjFdZaEQt+9PKin9bgNSOChglE1ti007BsGB+cZBwePpUVl
FOG0jNrpy/JIDtccdelehr4B8OxvE6xXW5ITEv748KabH4B8OxG3KQ3INvnyz5x4z1o+twGpI86s
45RDYN9j05cXbcBhgc9vekCytay/6Hp6lb4EAsOa9EX4f+HFjhQQ3J8qUyp++PDGmt4B8OFHV4bj
DzCQ/vj96j63AXMjz+/jl26mBaaaSZlIBcY/GnXqSmXUv9F045t0OCRz06+1egS+AvDkq3KtBPi4
IaT98eSOlJc+BfDjSytJFPmdRGf3x5A6D9KX1qCDmRzPgVXTx1prPBZpusyuYmBb7vb2r1Q49ea5
rSPCWjadq9tqNrDMlxbx+XGTISAuMdK6U4wAKwrVVUaaJbuxv8VZnjIZ8G60o5zZycfhWqtUPFK7
/C+rJjrZyf8AoNYMS3PjKXhzTKln/wBYRUVMorSffP1ptOk++31ptQMuCvVP2eVI8RXbEcC1Y/qK
8rr1j9nYf8T68J/59SP1FPoI94ZeRzTk6cdKRzg9KVT8vIpohkMwyVzjrmkIyexoupYotgkkjj3H
5Q7YzUJvLQHBuoOuD+8HB9KfK2RdEwC5IAFSbQT2qubuzAObu2GDg/vBSi9sRuze2wx1zIOKfs5d
guixtGc96cAMj0qv9vsRnN9ajAyf3g4HrSDULHob22J27h+8HT1o9nLsHMkWXO3B464pw5A6DFUz
qOmsoA1C1yRkfOOaVdS04lP+Jhand9394OaPZT7Apx7lxRk44FOx+HNUU1XS9qn+0rXlsA7+p9Ka
dY0vr/aNvt3bc7u/pVexn2Hzx7mgoyDQQTkdKoHW9JCux1O2wrbW+bvTf7b0oF86lbAJw2W6Zpex
n2Fzx7mlgY7UpyenpWa+t6Mpf/iZ25CKC2G6ClbXtGUZfUYQNu78KfsZ9g513NJR09aADnJ5zWYP
EOicf8TGH5l3Dr0pR4j0QhFXUoTvBKgA84o9hP8AlDnXc1VPI7U7I2ge9Yq+JdCcKRqcR3nC8Hml
XxPoW1W/tJDufYCFJ59KfsKn8rHzp9TYUcnLZ59KdjI5JrnE8V6SLqbzNQjNuCFRgpyH7ippPFug
IXL6iPkIVvkPWhYeo/sh7SPc3QCCT1pD+NYb+MPD6LLu1DaYsFv3Z701/GHh5WfN43yJubCHpQsN
Vf2Q9pHubxGKB161iHxf4dB2m+bPleZjyz09ajHjPw6zRBbyQh0LD92elH1ar/KHtI9zoB6UL6jO
a55fGfh1vK23Uh83OzEfXFNj8b+Hm8vbczESOUX931NH1Wr/ACj9pHudGcdMHrSjAGOma5s+OPD2
0H7TPjzPL/1f8VJJ448O7JMT3BMb7G/d96f1Wr/KHPHudICo6nrTmHHeuWl8baBGJd0048ojdiPn
n0p8njvw8glDSXOYkDNiPsaX1Wr/ACi9pE6b86UjtXMSeOdAVyN9ycRCU4TtTB490AuihrrLxmQf
J2o+q1f5Q549zquw5NKo6CuVj8d6C5hUi6zMpKfKO1JH4+0FhCQbrErFV+QdqX1Wr2KU0dUR0Peg
cVya/EDQGVGVbvDy+WMqOtDfEHQV3ZjvSEk8snYOTT+q1ewc8e51RByTmjORznOOK5Wf4haEizk2
97mFgrfKO9Nm+IOgxmYeVeHylBbCjvR9Vq9gU4nVkNuAAOMUAHd3rlv+FgaGrOBHd5SISn5RyKaP
iFoZlVRDe5aEyjKjpQsLV7Bzo6wnOMikUBsHnPvXKQeP9GlNuFguv36kqSBxikg+IGiyrbYt7wCZ
yqkgcEU/qdXsHtEdcuc4wcUgAzlQRzXID4haKIkb7PfHfN5YGB19aH+Ieiqkh+y3uUlEZBA60LC1
ewKSOwb7p69eRSdQeuK5GX4gaRH9oDWt5mBgrYA5z6U2X4haRG9wPsl4fKUOcAc5x0/Oj6pV7A5x
R1+FBPH4UetcefiBpaTMDZ3hXyPNzxn6UqfELRneICzvf3kJkGQOg7UPB1VrYOdHYDBoYcAVx8Hx
D0eU2yrZXo88HbwOMUlv8RNImW3K2N6POkMYLYGCO5pfVanYOZHYYG3196Xn61xo+IukGAM1jeAf
aPJ4A6+v0om+ImkpFcN9hvSLeYRN05J7ij6tU7Bc7Eg5xg0AYLHB6VyE3xD0iM3aNp98WtgucY5z
6U1/iJo6tMv2G+/dQCXoPmBxx+tCw1TsO6Oxxx3pBxgc81yI+ImkGREFjeKGg88E46Yzj60yL4ja
PK1sosb0faEZh0+XHrR9XqdgujsOeCQce1KBiuNi+ImkvHbH7DeqJ5CgHHBHrTF+I+kmIOdPvgrT
+SOnX1o+rVOwHaN6LSAZB9q464+I2jxRzP8AYr5vJkEbAAdTRP8AEbSYjcg6ffEwAE4A5z6Uvq8+
wHYEHvnFKAcjPTFcZJ8RdJDyp9gvNyQiU9OQe31pyfETSmeNfsF4N8Pmg8enT60ewn2GdeQc9zRz
xkVyEXxE0qR7cCxvAZ1JXpxj/wDVUcXxG0qRLdxYXo86UxgHHBHc+1HsJ9gsdn0Gfeo5fmXoSf5V
yB+IulNEWGn3pIm8rAx+f0om+IelRJck6feEwOEIGPmz3FP6vPsOx2HY8YprIrgB1zjkH0NchP8A
EPSomuF/s+8YwKGOCOc0p+IGl7yv9n3nEHnduRjp9aPq8+wrM7CMHzBUzc+xrkdH8b6fqGqadZx2
F3G1791m6L16/lXYEc0pU3DcVhBwKqa0N2g6kCOtrJ/6Catj3qDVsnR74D/n2k/9BNZMFufFlwMS
t9ahqe7H79/rUNNlFWT77fWm06T/AFjfWm1Iy4K9Z/Z4UHWb4/8ATv2+orycV63+zsP+Jrf4/wCe
A/8AQhTewj3bAzigA46UH72aXnrTRDZx/wAQ1Ml1paiN3bewG04x0pbjwrp0SyM1xcYDeYxZhR8Q
Nn27SgwlPzn7n1HWuh1Gz+3QtbszKhPzY710yqShTjysxUE5u5hDwjpkysyzXJWUh/vCpJPB+muH
+e5w+Nw3gdK37bYIVjiPyINmfTFVvEGpDSNNa78kz4dV2A461nGrVm7JjcIrWxlnwfpbF/muQXQI
f3nanHwdpIYEtc52bP8AWdqm0TxB/aOqmyFhJEPK8zzGJx9K0tZujYafLdrE0rRLuCDq1aSlXg+V
sSjTaukZA8IaShjIFwdilV/e9jTofB2jokWEuP3edv731qoPGEheNf7Ily8ZYgk8H06Vu+H9Qk1T
TFvHtGtiWI8tuuB35qqnt4K7ZKVOWyM+HwdoqrHiKc7GyuZD1ps/hHSQmEgkJV94zKetWPEGuTaZ
d2sEFg92JgS7Lk7cH2qXw3qlzq0M8txYNa+XIFUHPzD15qXKuo83MO0L2sUm8I6RICDbumZA7YkP
NTP4T0RjIDaOfMILZkPOKseJtVuNLtoHsrP7ZJJJsZVOdox14rTgkEsII2hyAWXOcetS51kuZsaj
DaxjHwnohMhNox8wAN+8Pan/APCKaISd1iDldvMh6Vb8QalNpumSz2lut1OrACIHJx3OBzWfoeta
rfawLW50pre3MW8ylT19Kpe2cebmB8qdrEyeF9CUqRYDhNg+c9PSnL4V0NDFtsF+RSFO45GetK+r
3a+LY9HW0Q27JlpT1zjNJqWs3lv4pstIht0eCcAvIeozTUa7a18x3gLH4U0FdmNOj+U/Kdx4p6eF
tAVVVdLhwrbhyevrVfxNreoaZqlnbWNpHMkyEsW65zis6HxB4sk8kNoBTfNsbMZ4XPXrVRp1pR5u
bT1JcoXtY2h4X0AjB0q3wH39+vrRJ4Z0Bg+7SrYlmBbryaXxVe6vYx2o0iw+1vJKVlAXdtX1rnx4
k8UztdR22lwSyQuBtVckD1PNEKdaceZS/EJSinZo6H/hG9AfzCdKtiWwGBB5pzeHNEJYnS7Yllw2
V6itKzDtbxySJskZAXX0OOalIPpxXI6s11NuWLWxlf8ACO6GCCNLtfu7fudvSlHh/RQ6sNMtRtUq
MJ0FagPNB+go9rPuHKuxlp4f0NWjI0uz+TO35OlKmg6Mqr/xK7QbWyv7scGtM89KVfTil7WfcfLE
zf7D0fG3+yrPG7djyh19ac2iaQVIOmWfLbv9UOtaJGRRgAUe1l3DlRnHRdJy+dMszuOTmIc059I0
nLZ0yz+YYJ8kc1fxjpRjjnrS55dw5UUv7I0vOf7Ms/u7f9UOlKNK0zgf2bZ9MD9yOlGuf2h/ZNy2
lgG9CfuQcYz+NcW2seNYtXttNle0W7lgLeUQu4t2rpoUp1tpEzkodDtV0vTFKldOs+OFxEOPpSx6
Xpg2L/Z9muCSP3I4qv4ZfVU0NJPEBSO8UuZTxgKOnSs7U9Q1a+vLCfw1PBPp4b/THGOBn39qlQk5
Wv8AMaasa/8AZemkYXT7Tht3+pHX1p/9m6dyDYWh5z/qR19aLLVtNvkkmsryKeON9jlOcN6Vy3hP
xPI93qg17VLcRRTiODA6cnjinCjVlfyByijqX0+wLMBYWh3HJ/cjmj+zrD5s2VoxYckwrWB4O1bU
r/xPq9teX0M9rEN1uigZUbuM/hWZe6p4qufE+rabo+oQMYsmCI7QVAxmrWGqc/K5W0uTzK17HZmw
sd3/AB52nTB/dDpSmwszgiztR8uAfKHSue0FPGY12A6vNEdPEJEoUr9/Ht711RA4IHasKidN2Urm
kWmtUVfsVn8v+h2w28DEQ4qNYdPEywm1tt+Cyr5Qq6Rk9MU1UGQSBnsaz55dwSRX+x2e3Bs7Y85/
1QpGsrQj/jztuT/zzHWreB0FIcZIz0o5n3HYrfYrUE/6Lb/Nyf3Q5pWtYASRbW+SOf3Q5qxjJ60N
kZORRzy7isir9mticG2t+mOIhSi0tcD/AEeHgY/1YqYjJ3U9QBjmjnl3FYgW2tRtxawKy9CIxxSC
2tNwH2aDjt5Y/wAKtfXGKYEAYHPNLml3HZEItbbac20GAc48oUNZ25Df6PByckeWOan5GQelc38S
L6/07w0t1p98tnMLlFLt0we1aU1KclFPcNjda1tjuzbW5z1zGOaPslvuyIIPmXH+rHSuV0q+1zT7
ibWPEOqRf2K9upjI5KscYOMVr+ItR8zwddappd4sYMHmQz46c9auVGSla9xXNM2ttu/49oc4wP3Y
pv2S3O3NvACP+mY4rE8PX97c/D0ahNfCS7+zSN9o9wTg1H4Ev77UPBT3l5qC3VyGlUTD2HFEqMkm
77aArG8bO2OF+zw4B4HlilNrbjgW0PXp5Y/OvPfD13411qxW4sNZgmEFyY5i2BkcHHSuu8HW/iSC
W8HiCeObfKptyrZwvf8ApTqUXTunLUfQ1BbW/wA2beE5/wCmYoaC3w2LeEZ4P7sc155DfeLtS1XW
bDStaj86CbKK3HlpuIxnFdFodp4tXWZ31e/jewMGI1VgSH45/nTlQcVdyEdD9ngPH2eE8f8APMUG
3h3D/R4c4wD5Yritb1DxEfHVzoulawkQNvmGFh0baDnOKtaVaeOo9T06TUdQhltI/wDj6UOCX6+3
0odFqKbluNHTi1gwD5EWRnGIxxQbSBVGLeHrn/ViuX8e6lqln4g0e30/UhapcrtaM/xsWwKl0zVL
7w9A0XjPU0eW5nxasg3cDjH51PsZcqknuFjojBbbcC3iznkeWKPs0G0gQQ89/LFTsuCf6UmfSsbs
CFreAnJhhzj+4KQ28JODFEeP7gqc0fXHSi7A4TxGIoPidoIS4aPcE/dKnynrXoDfePauC8YO6fEH
w/tniQEplGHLcnoa75uGP1rqq/w4PyBiAVFfKW028Hrbv/6Cal6U24G6zuB6wv8A+gmuViR8UX3F
zJ/vH+dQVa1IAXkw/wBs/wA6qVTLK0n+sb602nSffb602oGXRXrn7PIP27USCAfJX/0IV5GOtev/
ALPQzc6kc4/dpz/wKqewj3N/vEe9GcUp6kcUhwCaEZs5Dx+wXUdJHmOhLHG0ZzyOtdY2NxxXK+OW
/wCJrpCmYRfOeozu5FdVJ/rGHTmtqn8OJK+JgoGST3rB+IOweHm3O8a+amWUc9a3l5H41z3xCfZ4
eYmXygZk+bGamh8aFU+FlS2vYdYtE8OWjTwTLApNxj0wa6bS7P7HYQ27SGVo0wXPesTWXFp4IW4h
m8lzDH+/UYbk/nV/TL6K08KW9/dTSSRpAHd+rNzW9V8yuu5NP3TIvgr/ABJsRvlwI1wo+70NdVqL
bdOuiQeIX6delcNJrdjJ4wt9US4lW3EOTGV5IANddZX0OtaM9xZM6Ryh41LjkHGKK6aUGxQs7oyv
huVbw+7gzMTOeZOvQV1I64yetclp97beE7aHTdRuJLmW4kLq6LgAcDHNbWh6zaa1HNJZrKqwvsbe
OpIrOteUnJbFxVlYwvh2P9L1V8zbvNGN/TG49KTwRz4l1okTbt55boPm7U6HZ4Oimu9RuZLsXs2E
CL9wjnvWj4b0eewvrzUDdmZbz51jK42ZOetbzqRtJ90ZRi9EZvhxEPj7WT5c2QGOWPy9uldiM4yT
2rl7iAeHL7UfEN3cSzwTnaIEXkZNXNI8TWWp6mNPt4JlcxeZubGAPT61nVTqLmjskaQ93cxNcu1s
fiB9sW1uJWhtt21c7SdtV4L86v400a/fTrm2Y/LtJOBjPWtCZ4/+FoxKZJd/kg7cfL92l1t0/wCF
k6QGlmB2D5QPl79a641I8qXkYuLbv5kfjw+X4q0eX7NNMY13jYeOG6Gug8LavNrNrPcXFlJaGOXa
qNnJGOvNc/46uIYPFejySNOfLXdtTocNnmrKePLSV4tunXP72byhk9OetZyg50IpIqLSm7nXRElg
VDA5rjvh7Gg17XmEMiMX5ZmyG+Y12ijEinPQ1xHw62nX9ewJv9YSS/T7x6VzUpWhNG0o3aZ2oIHA
FKTzSbRjIoOBXIzQMc0de1KR3FJwB0pAA4OTQKB2JFKKYAc+lLnjkUYwOc0AZOe1FgAHLGgg4Jpp
VQ5YDk9afjls+lAC9B68VxeqKR8WNNk8hD+4H7wtyOD2rs+MfhXGatGW+KWmTi0uGVYgDMAdi8Gu
rBySm79mRU2Ovv1DadcrgHML8HvxXLfChCPDFyjRJETO42q2RjbXWTxrPDJCchZFKEg84NciUfwa
LXSdI0+e9hvZiZZHJYx54J4p0JJwcOrCW6Yz4TRGKy1RGgiiP2rKhDkHrWX4P0Sw1XUtVg1DT49i
3O4BHPJyeTiu18NeHrDQVuI7JpmE0nmP5jZ59q574bQS2+s660lhPah5QVeQHD/MeldPtk+eUX0R
m47EXgZEtfGeuKII4IkXYpVsk4YDms66uNWtPHmtTaNplvcXW0+Wc/MRgZyK1/Bls8fjrXpmsZ4U
k3YlcHa/zDpWdfTX+k+PNX1Sz0Oe5k8sqjkHY+QOlbQnF1G/7pMk0juNEe8m0e1l1GFYLx0zNGBw
pq2c5GPSuU0DxJreoa1b2d1oLW0EsZZ5irfKcdK63GAPYV5deDhLU6Iu6uMPajjAA60EHI44oA9F
4rEoTB/Gg9eg60vcmg9TRYBG96aRTsYYg0Ec0gEweOnShcjHelxz0oxwM8GgB3bk9aQ/rQOQOM80
YOaAEPPeuV+KyFvCD7UhkIuIziT7veuq4Oa5j4mW8154Rmt7aye8l85D5aZzj1rowzSqxb7ieqM3
T21O6hNr4ltbRPDP2RCjsQATgbeeuK2tbhtE8AXkWlrbvZraHyAG/d4Hv6Vj6WdR1hF8MaxojwaT
9lUGTlSSoBAz9a3NS0yGz8EXmlafBJLGloyRRZyT7V1V5JVF69NiUnYzvB+//hWQVo4Q32aYYU/J
3qL4UI//AAhEgdIgRLN8qHKjIrH8P3niLT9DttFj8NyraSQyCQspJXOePxrd+GcE9p4Vkt5tMktJ
fOkxE4IyCOvNaVklGbvu0JHLeDrjxRDp7JodnatCb7FzsAIC8c/XFerITvBHI3DiuL+Flnd2dhqM
V1YSWZa63KrjG4Y612IYBwCAPmrmxdRSnZFK9jyy3bxBb+JPEA8P2tq94ZOMY3FdxyTmvTNPNw+n
27XYC3JhXzh2DY5rkvCdldW3xA1yeXS5LeKVTsnOcSfNniu0YDp608VUTsl2BHnXiNtRh+Jjy6bH
bPc/ZT5WSN5O33rsPDU+qTaPFJrMSx3m5gygADGeDxXJ+KLfUrb4hjVbHRpLopbfJKASpbbjFXNN
8ReKprvTYrjw4Yop323L7CPKGa0qR56UbNaIaIfiWJh4g8PyRJbMwbgyHBB3cYqSIPeRMPiFb2cL
Lcf6AXYDPqRjvnFP+JdndXGpaHLa6Y94sU3zuoz5fzg5o+LVjc3unWP2XT3vmjuCSEHKdOaUHFwh
Fg9zryDt65wKQZxk0RnMKZXB2LkHtxQa4ZaMAFBo79aMZ96QHEeOSw8ZeH2VbcgMmS/3vv8Aau+f
hm69TXn/AMQYz/wlXh9xarJtkX5y2Cvziu/kI3Nj1NdlX+FAQhI4HrQ/MMox1jYfoaOoGRzTgMq/
+438q5AR8VawNupXA9JGH6mqXetDxANusXQx0mcfqaz6ZRVk++31ptOk++31ptSUXhXsH7PnD6kc
/wAEf/oVePivYv2ewMakTzxH/Oqewj29id5+tKD7UjcufTNLg0IhnJeOCRrGk4aJRuP3x1+YdK6q
XO9vrxXK+OQf7Y0nCxtyfvH/AGh0rq3IDN9a2qr3IkL4mNGfamXNrDdJsuIY5Uzna4yM08qWXAO0
mnDIPHaudOxQya1t54RbywxvEAAIyvy4HtQLaNrb7NJFEYegj2fLj0xUw6Z4p3Oead2BUXS9O72N
t0wP3Y6VZghhgiEUMSRRjoqLgCn0i5PUUnJsCGW1hmkV5YI5WH3S6g4+lS28EcCFYYkjDHJCKBk0
8cc04Hii7CxHNBDPgSxxybTkBlBxUo4GBgD2oByRXP61qFzqEUll4cvUN9DKPNHTavQjJ96qEXJ2
BtI3pEWZSsqq6+hGRSRwxRsWiijRiMbgoBqlpup200z6eblZb6CMeeoHQjrWh2zRKLjoNNMQwx+Y
ZtimTGN2Bn86ciISJGRS3qQCR+NLk9R6UoPPWouwsMeOJ8EhC3YkA05UjACmNOD/AHBSBFGDgZzm
nrnNO7CwvPY1FgQuzKAFb72BUwPJGKbJndgkY70XGKM4yOlGD61GThSqnr2FSjpyaQEfmH7QItjH
K53dhUnejn8KVc560gDB4rH8ReILbQ7i0hntppTckhTH2x61s85Bzx6VxPxLYrqGjj7QYcluAuc8
114SnGpVUZbGVaTjBtEp8eaePmFheEeb5fUdaWXx9ZxpMDpt4fLkCHB65riTOFhJOpN/x94+5Rcz
gx3v/EzcATr0Tp7V7yy6h2OFYip1Z2s3j6zQz/8AEruyIsZ+Yc5pZPH1khl/4ll3+7jDnB6iuIuZ
go1A/wBpSjATonSvWPD6RSeH9PcBX3W65dkGW4rjxeHoUI83KdFKpKfU50+PrIsQNMuh+58z736d
Kanj+0JhH9l3Q8yMueemO3Su0Ecf/PKPpj7goEcQIxGnT+6K85VqK+x+J0OMu5x0Pj+1kW3I0m6U
TEj733cfhTYviBAwjI0i5HmSFPvdPfpXaBEwCI0GP9kUCOMHhE/75FHtqP8AIHLLucU3xAiEZb+x
7o4m8vqeffpU2oeOVtmlik0W4cxMoGxyc579K7DaucYXA/2RShVIPyrz14FL21K/wAovucVJ4+VP
P/4kt0wiAPU85/Ch/HwTzFGiXfyRhx8x59uldqVUE/KDn2FKMdMD8hVKvS/kE4S7nEnx+NygaJdH
dD5nJP5dKanj7e8IGg3Q8xC3fjHbpXcYA/hH5CkUANnA/Km69L+QajJLc4eLx68htf8AiQ3K+cxU
5J+XH4U0ePXeONhoFyN83l9Tx79K7oADHH04puAOv8qn21L+QfK+5w8njuVYpGGgXJ2zCPGW5Hr0
pLjx9LFHdP8A2DOVhIUEkgNn8K7rCn/9Vcj8WNn/AAh7s0kkYFwmTGOa2oTpTmouG5MlJa3OmtH+
0WUFwU2GWNZNvpkZxTtreaT2xxUOjYOh2Dgnm2TBPfirWCe3OK4aqUZtI0Ww309KU4AHNIeDg0EY
x1NZjEjcZKjJ704dcYPWmopD+gp/AzuNACADceKVRjIpoOScZp3bJoAGDHJJzjpSFSDkZHFOpPTn
tTAaMADr+dBwcdqGB4xQegpgxuOMc5pcE54wfUmlQZkwCT0rjdQuYPGr3/h63lutNmsZQzTDndg4
4rWnT535COxIOctnNIw5/rWBoWvQPrsnhcwzmexhAM7dHAA5/Gt9hlj1xUzpuDGRySMsqR4OGBwQ
elPBJ4OaNo2g55oxxUAJg9fQ0h6HBp3HamkdqBMb3PFNIwc040EcjrQAEcdKaowaUkdzgUdu9AHD
fEqMf25oMhglkIlGGU8L846137nLsAOMnmuC+J5Vb7RJC04/eYHl9PvDrXfsQSSMYJrtqfwIfMnq
MIIAx196dCWJYMBgqeQfakPoafCBk49K4xo+MPFK7dfvh/03f/0I1lGtnxgNvibUVx0uZP8A0I1j
Gn0LZVk/1jfWm06T/WN9abUjLwr2L4A7hb6mVOCfKH6146Oeley/s/cW2pH/AGov51T2Ee2vw5Hv
SjvTXyWJx3pQOtCIZyPjhTJrmkAQ+ZgnBzjb8wrrH5Zt3rXJ+Ngra/pAMUj89VOAPmHWutYDefrW
1T4ImcfiYJgLxQwB5A5HSjhRklR9TilJU5+Zcf7wrCzZV0CkHHHX8qfyOMdKiTYpIDpgf7QpxlRf
40I7/MKfJLsF0PJ9Bmg78jgH6U3zosf61B/wIU3MbsGaZPUASAUuRhdEwGKcMYqNJISABNEf+Bil
MkWziaLJ/wBsU+R9gujF13VNQeKEeHDDdzCXE4Uhtg//AF1f07SbHT5Jbq3txFcXGDM2Scnqf1qv
oWl6XpDXBtZ1zM2ZPMmB59q03uLbnNxANp5zIOtayTtyxWglbdsxtX0+WwhutQ0GxQ6rOw3NnO4E
89eK0NLvklSG0uZ4v7REQM0IOGB78VZNxbZO65twV6/vBx9ay4rTSbbxG2piRWvJozvbzhtVeOcU
0pNWkgdk7o2uMFacAAOKgFzaHGLu2zjOPNHSlS8s8gfbLbkZH70Vl7OXYvmROMcClOarLfWJwRe2
vJ4/eij7fYEAm/teTgfvRzR7KXYXMiyPbvSsARzVX+0NPAx/aFoADgnzR1pWv9PwcahaYU8/vRxS
9lPsHMu5YGM5GKCcmqz6lpqb92oWg29f3g4p0V7ZSz+RDdwSy7c7FcE49abpTXQOZFg/MaUcNTWy
V47UobJGRWZQ5frXF/Ep9t9pQ82FMlvvj37V2isMVynjrTtSv73TJLGwW5WIkyE4+Xn3rqwclGtF
szrJuDscK0rCI/6ZaH/Sxzs6fp1pLqSQreH7ZagCdeNnT61py6Br6Id+jQgvdBlBxjHr1p9x4d8Q
sLpF0eDLyhl5HI/Ovo44ql/MjzvZz7GVeyvtvx9uth8q/wAH/wBavWfDx/4p7TirB/8ARl5AwDx1
rz258PeIma7C6RbneFCklfmrbhPju3txb29rCsUcIWMfLwa4cdKnWilGSOigpQeqO1B29TS8Vxnm
+P2dR5EAXyfm+7nfTY5/iBvh3Qw42HzPu9e1eX9VX86On2nkdqCMCg8VxUD/ABDxb+YkH3j5vK9O
1CP8QwiErbhvN+cZX7lP6ov50HtfI7XjPNOGCTz+lcSz/EQxuFWDcZht5X7lErfEX/SVjNuPmHk8
r070fVF/Og9p5HbYx3pB971OK4lh8RMzYkgI2DyzuXr3pxPxEVnIeDb5PHK/fo+qL+dD9p5HaHPY
8UMSAM1w8b+PmlhR57ZS8JyjMoJb1Ap0CfEMNbiWW3IAPmHcvPpT+qr+dC9o+x2hPA/wpVz+Brik
i+IZWDzLi2++fMwy8r2oEPxEMYX7TbhhLyQ642enSl9Wj/OiufyO0wcGuW+KZ2+DpWWfySJk+bbn
vVSSD4h+XOFubcMZQY/nXhO/aq2saV421K0u7WeS0lhfaYldxgEde1aUaMYTUnJaClJvodjoZzoO
n/PvxbId2OvFW845B4qto0M1vo1pb3G0Sxwqr7eRn2q0cCuOs71G0XHYaeu6gjoc0vGcZpccVkMa
p9+aUjJJIqlqWq6dpaw/2hcrB5xwmRnJqofFHh8I7/2pGFjcI2VPBPatoUKk1eKJckjQtoZInnLX
DyrI+5Q38HsParPHJ6VjyeKfD8bSrJqca+Vjedp4zRJ4o8Pgsv8AakeVQO3ynhfWr+q1f5WHOu5r
j9KO3vWM3ifQSVK6ihym8fKfu+tIninQJGixqUf71SU+U8gUvqtX+Vhzo2Bz3oC5OM4rHj8VeHiI
yuqRESkhPlPJoXxV4e2h/wC1IyDJsGFP3vSn9WqL7LHzIx7+8Piy3ls/DupyWc9lPmdmBGRyMcfS
uqs4VjQHCLKFAdwuCx7msO31vwjZG6ntri2gbzAs5SPBJ9/WrUnijw8jTB9SQGIAuNp4z0rWdOo1
yxi7C5kTeI9Omv8ASrmGwnS1vHA2TgYIwe5HNZ+i6vb2N3aeF9Qu3n1VYstJt+V+M9TVo+J/D2ZF
OqxgrH5h+U/dqq+s+FZryO9+1WxuTHuWUxfPtHvThSqKNpRdgudCcU3J21jx+KNBcwqNRRvOBMZC
nnFH/CVaARGV1JB5j7Fyp5PpWH1ep2HdGwODg00gAmsk+KvDwRnOpJhX8tvlPDelNfxT4eTzS+oq
vlkbjtPGaf1eo/ssVzWlKorO7AADJJpAcgenasqXxN4fBljfUEyih2G09KRfFOgE7f7RQEx7wNp+
760vq9X+VhdGq6knnpimoSuAc+1ZcXinQXMQXUEJlUlPlPIFInijQJPJVdRRjNJ5cfynls4xT+r1
F9lhuYPxSkEZ0cm4aE+f2XOfmFd4TycVwnxVMkdtpv7+KPE5++uc8jiu5VxtXtuA6/Stan8CHzEP
6ilQEkAHFIDinwH94Metcg0fGvjdSnirUlPJFzIM/wDAqxDXQ/EPI8ZaqPS6k/nXOmq6FlWT77fW
m06T/WN9abUDLy17N8AeLHUWPeSIfrXjIr2f4CD/AIll/wCnnRfzqpbCPa2++frQOvWhvvt9aUDq
aEZs5HxoFHiLSdxkHps6H5h1rrW4ZvrXJeMmC+JNIzIynHQDOfmFdc33zg962qfDEzj8TOU+Irf6
FYjMgBuMnZ1PFcrcSZW8ybr/AFijg11fxEO21sSJTHmc9BnPFclPIP8ASz9plGJB26V34NL2ZzVv
jFkfLXagXRwi9PwoaTEkoKXWBAMY78UXMig3o+1zDCL0X6V0Fn4VvLy0S9j1UolxAMK0ZyP1ronK
MFdkJSexz8bIZYzsuiPs571PpEK3eo6ba4uo/NBXd6ZzWvqPhm60+ylvZNRZlhgIYKh5qh4XkRvE
GkIJ7hueAw4PWpU4zi3Eai1LUm1vS4tHv9Ps1kupwys+/pjmspAuy3Iiuv8AXnqf/rV0vjvaPEWn
Bp5E/cnhRx1rmYjF5dufPuivnntTw75oJsKmjBtjx/6i5wbj8f5Vr+HdGh1y41C3ka6gWNlcMCCW
OenNY26MRbjcXeDc+ldf8NmT7fqhV5mxjIcdOe1Fe8abaFT96VmVfE/hyHS9Iur1Jbu5mkZFMYx0
z6DmqGh6VHqesy2ciXMO+05cnkdOK6W5t18N3OoeI7qee6SZwqwgY27j2qj4XuYr7x/c3aCdPNti
+xvujgcVhTqTdNv8TaUUpKxcHgrTgy7r26D+V5Z/eKOMVi3uh2dp4rsNHiW6khePHnbxkZzWz4u0
RmN/rzXkyqsGPJVfw61zXhPy/wDhKNH+a5JyT8/TvTw/M4OfNfQJ2UkrHTv4L023QMLm7YwIzorS
D5vbFcZb277bNJdOuIy1zjDErgEjnmvRNb0UX+rW+rPcSItim7y1HEmCTjNcf4j12LXZ9PmFndW4
hkIwpznke1GFqTk9dR1YxSujov8AhBtHwyie6bMm84lB5rH8Y+HrDSNME9mJ7qWa5AdTMDgevFaX
wtKEamQs/wDx8KP3n41xuoLG0mo7ors4uzkg/wC0elXRjN1nFy2M5yXLewl1Dn7ef7OkJwo++ea3
/AkQHjD5rRo8WvD7yew4rn7mOLOoARXnROhrf+H4T/hNCVhuFItTy/3egrtxKXspehlSbc0ej9ul
A9xTiB1x2ppIzjFfLHqCbQQBj6UgDjp+tOA49KcuMUXAYX7PHj+Rp6HIyVANBAYYPSkUbScdKLgK
wz1Apxwe1IfWl6GgCprNzLZaTeXduqvLFEWQN0J96z9A1O9v/Cj6ncRRJdKsjbVHy5HSrXioBvDe
ooI2kLWzDavVvYVxHh7Wryw8PQaNHodwYZo5N7MGyufwrtw9JTpvvcynOzOr8HarfavoUl7exQpO
jsAqDg4GRXPWXibxXeQCS20qCYrPskKLkKvqea0Phkvl+E7hvs0sQEr/ACE5Y/L2qP4Roq6fqC/Z
5LfNznDtktx1ro5YQc3baxmuaSWpp+C9Y1HVrrUY9QjhT7PIFTyxyfXNY0viXxRJqGpW9hp9tctb
S7I1VASRnHPNSfCxdl/rhW3eLNxyzNnd8xpPAihfHHiAC2ePJPzlshvmrRwhGc5cuyQ03Zal3w3r
ms3niafTdRt7aJI4dxCfeDccdag1vXvEEHiS603TLS2nREDRKQC5OM+tRaEgX4r6q4tZFJib94W4
bgdqSGPHxhMjWrgmDmTdx9z0pcsPaXt9m4K9tyGy1bXbjxhottqtpDbsVO9RgMMg9q73pgkDAPFc
RriqPi1pM32Vm/dKPNDcDg9q7VxvfPoeK5cXytQlFWujWmnqmAIJ7fTNHHoKQoD2pcYOK4rmgNna
RRwFx2pe2TSEH0pXAOnpTQCW5AwRS/WhM45FACbcHgU7HT+tBBooA4r4ppIYNLKxQP8A6QQfMOMf
SuIuEl8m/QWtj/x8KeW+vJ5rufivFvstMb7IbgLddA2Mcda4a8gYJqI/ss4adCP3nX3r6jK7ewRx
1vjH3ccjS6mfs1mQVTncPbrzRNHIs04NtZtm0BxuGTwP0pLu3J/tFl05izRryH69KJICZ5CdMZmN
iBu8w88dK9DQgWIS77T/AEWz2/ZCD8w9D+ldN4MsPD1xodnNrC2KXitIEUSY+XP1rlreDE1k39lE
E2rA/vOnB4rpvAvhXS9V0OC+urWeKe3lkVQspAA68/nXJjORUrt29DSC7HQWPhzwjdxeZY2lrOsL
HDI5IVsZ9a574daLYauNQTU7G2fyLoGMI3TOeeD1rr/Dmk6VodpJaWM6iGZy7bpgxyRjg1zXwuC2
c+tebGtoPPX77/fxnmvLpynyVOVvyNHuip4P0ay1PXtas9RsbaSCKQGNVPJ+YjJxWF4gtpINZ12C
K2s/LR9qbm5wDwDXpegaJpWm6jeX9gzGa8OZh5u7vnp25rzrxdA3/CR69t00yBm5O/73Q10YSs6l
b5EzVlcpMJmuJMWtid1iOrDrx+lXPDkH2nW9Gt7m1s2hlQpIqsM4wc4rPW3ZpsjSzn7FtBMnUY6V
d8KwlPEegM2neXhsbt+dnWvRqpcjFGVzpdf8MvFr+jppGjxPpsfE5z9wFue+elU/H2k2elzaWdOs
7aKN5zuDHvkYIzXoss0UbqssqIWPyhmAz9K4r4sx+ZFpG21MxW4J4ONvI5rwcNWnKpFM6JJNFHQt
DtrcXv8AwlGnW1rFJOrW5d8Bz+Bo8Y2GgQ6JdS6RFZSXYlTzlL9veus8Q6bpOuWCQ6jMhjidZFKz
BSrYrlvGnhfTtO8O3l/aW8s88jpkNLwRnrWtOrzVU53WvyJt2OWukkMt1/o1nk2ynO4Z6Dr7UkaS
+fCRb2PNmf4h1x/Kkktybi6P9m53WQxl+vA4ogtyJrbGmHP2U/x+x4r2HFGaG2iz+bYfubEfIwOG
HHXpRZrMG0wmCx+W8/hYYHzDp70lpAd2nEaZnJcEb/u8mo7eBlSy26ZgLfc/vPu8jmonazKTO5+L
Yb+z7JlWFiLg/wCs/DpXaxYa3jJA5RT+lcb8XIvN0W0P2fziLg4BbG3jrXX2rL9gidiABEufyFfP
1f4UfVlrcmAGMin24xIMetRqytGCpyD0p6NtZWxnmuMpHyB8Sxt8cauv/T0/865o11PxUG3x5q4/
6emNcsaroMqS/wCsb602nSf6xvrTagovDrXtHwGB/sy+A/5+If514uvWva/gL8uj3pHU3MQqnsI9
nb/WHHrTgPT0pp++frTs8UIhnH+L2ZfE+kgSqvGcEZz8wrr2IDN9a5LxeGHinSgvlds7uv3h0rri
Mu31rWfwoyjuzk/iGxW2sSJhGTOeSM9q5OeX5LrddocSL/DXa+NLG8vobRLKFJWjlLNvIGBj3rn5
NB15vPxZ22ZJAyZZegrtwtWEadmzCrBuVzMnmbN0TfICFUfc6dKutrF5H5iJqroiW67VXPHA5qzN
4f15vPItLUmQKF+Ze1K+ga4WlK2tqQ0QVeV61u61J7shRl0KFxqd9cFYn1iQxmHJUgkH61Z8Kylv
EOkj7ZuBONu3k8mp18O6+SD9ntAPJ2H5l61NY6J4itbi3nWG0V44z8wZcg9sUnVp2smNQkndknju
WRfEdmjTCFREdo67+f0rnIZz5duPtxx5xGAtdDNo3ii6nt7m+NtNIgIYswzjsOlQReGvEYSH93Z5
WQs3zDp+VFKrThBRcgnCUndIxTKvlbvt5H+k9k/Sut+Gz7tQ1X9+ZuV424xzWWPDfiDbt22QPnb/
ALw5X8quWmj+KrJbhrSW2hklkBDK4Hy/lRVrU5wcVIUISi7tGT4hvJnvdVjfUJQsc33DkheewrU8
COW8VupuWk/0Qnbt46Co7rw34jmlu3drMmYgqSw5PftVm00LxLa3M01tcWsTNCEVlfBB4z2purS9
lyJlKMua9jQ1/QdT1HVZ54NQ8q3kj2rEQ2AcdaxtPsZtK8b6Tp91etNMo3YVOGBzWmbLxm0m46lE
B5WMeb/F69KrLovilr6C8ku7Z5o4yN7Pls/XFYU6ihHlclYuUG3dIn8XXL/8JrpNt50sKuy4Rc4k
G7nNHxMCpqWjRrK8G52UBE6ncBzUH9heKZbu1uZ762klhzyzkn2wcUs+geKrprWW5v7eV4ZSwLOS
QPQcU4SpxcXzbA4yd9DovB+h3eh/bPtN19oM0gcYUjbiuO8VaHPo9rNe3GpSMl1d/KqIcqCScVrN
pfjNk/5DCZ8zdzKfu+nSotQ8PeKb5JI59ThdfMDIGckKPypU6ijU53NDlFuNkjlbmSPF+Dd3IwF4
A6Vv+AmVvGeBPO5+ycqy8dBT5fCWvM1xi9tB5oGOvGPwrW8M6Bquna6b+8uoJIfI2bI85zXVWxVK
VNpMyhSkpJ2Ot5x70neheQOfpQxAxjmvnzvAkd6QEhaXI7ikX8aAHAZHJ6UvX8KQn+dKOpoACBmn
ZHrTWwOTnmlPXknpQAo5I4qDUyP7Lu8kgCB+nXpU/TrSE5+U9+uaqMuV3E0cf8J2j/4RKYxtMVEz
58z733aw/BniSz0KzuVNpd3BnuyAW6j/AOtXpiKkSYVVVRk4UAVl+G9W0zW45jZwFRBJtbfGAc+1
ehDEc3NJxumZOHS5z/wtaAanrWzzxulVv3nTOT0rJ07XLfQfFOvXb211NukK7eg69RXb6Brmnave
XltZxyI9q22QsgUE5x2rOvvGegW11eW88Uxe2bbJiNeTntWkakpVJXjutglFW3Mbwhdw3nxIvL1I
riNp7Yvtf7oyBxTNbv7fS/iZLqDQXcxitslV+4fl6V0mi+JdK1PVvsNnDKs3leZuZABit4xoTuwC
SO4qKmIdOreUelrBGCcbJnmseqW+s/EDQ9RW3u4C4ChW+4MZ616UwCncASO9NKKMEKoI6fL0pxbt
XLXrqrZJWsaQg47gcMOPWhunHJ71GSVkAH3TT85BrmLFJxx60EkZNIeeh5pD6GgBT2oXGQeaTilU
g4yDimAAHOaO/egnpQTx14oA4z4tpGdJ0+SRJ3xdYAiPTjvXB30cOzUw1vfEeYhPPX6V6r4x0WbX
bCC3ivTamGXzNwGc8dK56fwJfSC5I1xl89gT8h+XHpzXu4HG0qVJRkzmqUnKV0cddrEJr8C2viDA
nQ/TpSmOE3Lf6PfDdp+Ovt/Ouwl8C3ryTMNbfEkYT/VnjHfrQ3gW93rIuuMMW/lY2Hr69a7f7Rod
yFRkcZbxxiawU217/wAe7Dk9sHrXoPwrjSTwVJBtmjVppV+f72CMZqhH4FvUNsV1xm8qNkIMZ+bP
frRbeCNRt47ZV1+T9y5Y/IcNn8a58Vi6FaHIpGsYyiWbf4dWaRxxLqd5til8wNxnPpXATxoFvF+y
32Vu8cHqeea7tfBuplAp8Qy/LL5nAP5dagn8B3kiTk684MkofPlngenWpw+Lp02+edxSpt7EfwzC
jxPqoWO4TMAJMh4J3DpWJ40iU+Kde3wXZDLn5DwenSt+XwHeiS4Zdelj88DBVCNuPxp1x4HvZZZJ
H16T95CI/uHgjHPX2qo4nDqt7Tm6EunK1jilVPORTbXmDZEDn26fWrXhxYh4h8PNFb3i7ZAPnOQO
T1rp/wDhA7tTG/8AbshCw+Xjy+p9etNi8BXsf2dv7bk/cg9EPOe/Wt5Y7DtNcwlTkib4lJjxFoch
inf94BlOi/OOtO+LaobPTZGjnci5OBEenTk1GngnUDHbo/iGRjDIXDFDk57daJfA99JbNA3iGZh5
3mAlTx7da8+FShBxalsbNSaJD8PLOa3kU6nfBZ3EjYI4P+TVDxbrSzabqPhubTrrbZhVWZW5fbjB
q2/gvU2S4QeIplErhh8p+XHbrTbjwTezyXDvrbnzkCE+WcjHfrTjXpOd5yuNpnHvFEJ5W+y3pJsg
PvdsdPrTYEi86y/0W8DG1YH5vrXYf8IPdCY51193keUBs9uvWiPwNcI1vu1t/wB1Gyf6v72e/Wux
5hQ7iscbaJF/xLMWt2u13HLdOe9Roka21uBa3gK3u4ZbPccn2rs4vAtykdsn9tSN5Llm/d/ez261
GfAVwIVjGtShhP5u7y+393rUvH0Wtx2L3xYRX0G3DRzSAThv3Zx2711+n4bTrU4wDCnB/wB0Vx/x
TCr4WiLSSrtnAzH/ALtdZo7b9Js29bdDz/uivKqK9FPzGi2AAOOKdGfmUY4zTTnbSx53D61xspHy
V8Xl2fELWBj/AJeDXIGu0+MqlPiJq6t188n9BXFHrR0KZVk++31ptOk++31ptSMvj6V7f8A1B0e7
JHBuoq8QWvcvgGM6Jccf8vcf8qqWwj2A53nPrS8DpSEZYn3pwHFCIZyHipCfFmlMI0cAdWPT5q60
8MSeOa5LxWgPivSsxM+AOQcY+autPU555rWp8MTOO7FABGetAUcmlH0p2PWsDS40KdvQU4he2BSn
kcUirjrz70CF2j0FG1cdAOKXGKPr0oAcCNoHFGAoyPypAN2OlKQMYIoAwdE1HUIo5n8RtDaBpNtt
uwNw/Ct8KMdM5GaztZ0ay1byFvFcrA+9Qr45qvoOqX1zc3i6pbR2dtC2yCRxt34OO/XitbKeqI2d
mal1cWtpEZruZIYgQNzdM1l6bPrFx4hmZljbRzHuhkGPm6Y96qFLvxDe3um6lYGPTI23RSrwZCDx
zXR2sEVtbJbxAiONQqgnPApu0F5jWpLhcdulGAewoBz7UCsDQXAx2pBkUHGaXHvQAdDu4oOM570D
HeiQHGQKAFVRnPanEduKYmMYp4H+NFwuAGKMZIpcjOBQeMZFIBoGCe9OHSg88ilPpQAhXntijHXm
lxRwM+3WgA/pUV8C1rKEzu8s4x1zipAcqaXBxz6UDM/w21+2kRnUYvLmGQATk47E1pHnBxQMYo7Y
FAAc7CAcZU1wHw91vT9Ohvf7S1GPMl1tj2xnjBPFd/yqk8Hg1wPw+0my1Uaguo2lpKYrrKeX2OT1
x3r0MI48k+bbQxne6sWfhxIX1zXx9pSVRJlQq4IBY1v6wNB021lv9Rt7dImYeZIYQxJPrWD8OlkX
xFrqOsGBJtAi64Dd6Hv0vte1bS/EM9o+mQHKRtjg54zitqsOerdbWRKdlqXND0y5/wCEtk12GSA6
XPB/o6qMEAj0rqCQCAMnNUNOvdLIg06yuYMrHmOJM/dHpWjjvnmuHESlKXvG0LW0Gk8+1IrDOKkI
9hUW3J9Peucoc/Qc96aPTNOU8YpAOc0AAOR1oyOhpWGRgcGjHB+lADeAOtOA6HNAGCOc0EcdKAEb
GM5qMPhlHXJ609QV4HIz0p4AIHHSgAAyScg0FuSKFUdaQkc9OaYwzuPWkHI+bgik7E8AU7Oe4P0p
3APoabx60vQ8U0j5s0riHdBSg89sZpjEjtmlU5GaEwOWla+0HVr/AFnWdS8zSnO2KJckoSeOK6Kx
u4L6yhu4NzRSrvQkdjS39pa31ube6gjmiOCUcZGRXOk6tpXiGSSWSCDw1BFwoI+TjjjrjNdSkqqt
1EdFeTR2tvLcTEiKKMu5AzgCuZeW78QXmn6voOpbdNik2TxtlS5B54qW4uNV1HWbW506aC58PSpt
mBI+fqDweTW1p1la2Fv5NnDHBFuLbEXABPendUlruLcs5GTgDk0i460HqB+VIQTyK5rjsEhwCcc0
mcU5jng0wBiWDAAZ+XB6ilcCMwqZ/NOc0/GR/jUmMUztSuA3kUhI/GnZphCt25U0JiOW+KTFfCpb
7R5H79fmxnsa6LQCTodid24/Z0OfXisH4mhv+EUfDRKRMvMgyK3PDblvD+nqMZFsmSOh4rsv+4Xq
CRonpSx4LAe9IPzpyD5h9a5mNI+U/jiu34kar/10H8hXDGu9+O64+JOqf76/+giuCNHQoqSf6xvr
TadL/rG+tNqRl8dRXunwE/5Ak5/6e4/5V4Wte7/AXC+HpDjJN6n8qqWwkeungnHrTh0pjDDH605c
496SIkch4pVT4v0olJDgD7vT73eutYcn61yficj/AITHSlMjrkD5V7/NXWuPmJB71tU+GJnHdijF
O6im4z07UuPSsCxaPqaMcUAc5NIBwzgc0EYH1oU55p1ADCGMZAO0kcH0p6BlRQx3EDk+tA5pxzji
gYijJwayvEOiw6zbLbTSSxKHD5Q8mtXqacMYpqTTuhNXGWyLDCkCZKIoUZ9hT29qUdKdtGPWk3ca
Vhgz+NLSgelGDnFIYAYGcULz2xRg8DFP2HAwrflTAQAc5pcEjgUqxv1KmnbHz908+1FgIyuKdtyM
GnKrN/CaUo/904oswI9gUcUqZPJp+05wAaXYw+XbRZiuMA/Cgg9hTtp4wKUI+M4osxqwhBAxSAcE
HvS7XLkY+UUuCcjj86LMdyLOflC9Kkx7dqdjGeKGU4IwPzpWERpv3kHG3HFPA4oVWz2x9aeqdcc/
jT5WA32I7Gszw5oVjoguBYJIhnk3ybnzk1qqSVzj9aAM9OT9apOSVkKyMrRtCsNJvru8s43WW6bM
hZ85Oc1Ru/Bmh3V7eXU1vKXuzmXbKRk10MxYKdqKTnu2Kf5bAEcAjryKuM6id02FkzE0zwzpWm6k
l/aRSiZI/LUtIWGMVs7Qe1Kp7ZHTJ5FKgPUYI/3hSnzzd3qNWWwwZPFGCB0p4XBzx+Ypm1gckr/3
0KjlfYdxDgjOKAOOnNPVQeARwecHOKCAMg/mTilZ7CuMI5zS9+BTtq5OWXOP7wpDzjJQY/2hVcj7
AmIBk46VGXIkCiNm7E1I2N3DJz0G4UgCkDLLn/eFHJLsF0KBxk4zQRxRgHADLnP94Ucd3U/8CFLk
fYd0BOM4qKRG3o3y4HJqQhRnLLj/AHhSjaByVHH94Ucr7BdEbBWwHFKAAOMY9KU434BTp/eFIdmQ
N6Z/3hRyPsFxT270mOelJlc4Dpz0+Yc07jHI5ocWtwQh9MdaRE6kHj0p2MDpSdFJI60gAjrVHUbW
K93WU9uZLeeMiU54+lXW34wuAaOg560J2YFHStOtdLsUsbSPy7eMkqhJOMmrZxjGKcRmk703Jt3Y
DAc5HpSjODnmlAGTilNIBhHtQevpTyM5wKjKkHnpQANzikx7Zp2OOaQnA70hDCMUDpQQTjnFGMcC
mBzXxKRn8IzhYo5CJUOHOBWt4SJbwzphYBSLdRgdBWV49iZvCNzGytORIpwTjPNangsf8UnpgK4P
kDj0rrX8D5i6mt+FKoO4fWmueBQhYEYrmGfLvx+XHxK1H0O0/wDjorz416L+0GMfEa+I4yEP/jte
dU+hRUk++31ptOl/1jfWm1IzQXk17v8AAZc+HpOcf6av8q8HXrXvfwBwdAbI4+2L/wCg1UthI9Yx
g4py0jdePWnKKkho5HxOSvjHTCJNp2j5cdfmrrcEEg+tcn4kB/4TPTMNGPlH3hz97tXWNnecetb1
X7sTOO7FHpmndD1pgIzjvTh61zljhj8aCMigClHFMAQADApeBxRyD0p1ILCjFGPQ0KOKUcUFWsLg
YopOB3paACndqaCB1p3JPNIA6ClFL/KgcYoAhvSFsLhskERPyO3BrzzwpZalrdgs9trMyCGfDCTd
83APrXol8c2Nxg4Pkv8A+gmuY+E536Fcu0qy/wCkYyBjHy100pWhJozkrySK48La3swdcIzLvyN3
A9OtSP4X1s+cRrjDe4K5Dce3WuzxjtS9qh1pD5EcVN4U1hzMRrhBlwF4b5cfjSHwnrG+TGuN80YQ
D5uD69a7cA1S8QRXs2kzw6dN5V0wHlvnGOeaca8rhyROX/4RLV9ysddbiLZja3J9etEXhPVYzDu1
12EakEbW+bPfrVGSbxBHr8WivrJ+1vB0DnG4jIOa7PwzbahaaPHBqlyLi6DMWcHORnjmumpOdON+
ZERjFvY5pPCOpqkCnXJCYnLNlT82fxoXwfqWxFfXX4lLn5T09OtduCSR0x60qqMcmud4mZp7OJxB
8G6iyyD+3Gw0m4fI3Ht1rN8VaJc6LpVxfz6tPIsjqirGpyP1r0ojsOlcv8U3ZPCZIm8nE6DdjNaU
K8nNJkyppK5taJhtFsWBY5t0PzdeneuB8aTqni+/jM90gFuCAnQfLXoOhbjotg27cWtk+bHXivPv
HLqPGV+pvvKb7MDs2Zx8vWtcIv37Jq/Bcx4LpfMtN11fEtCx/nTbS7U/YCLq9OS3UdfrRbz7mslO
pk5gb/lmfm60y2uAI9PVNVP3m48s8mvZUI9jmuwhuFMFsTdX/N0R9frSNexeRMRdXgAu8HH8vpRB
OfLtGOrM2Lvr5Z55HFeq6Jf6NrMlxHYxKWgYCQPCAMmubEVFRV1G5rCKZ5be3sGy/wBtxeZEi9Pr
2ouryES3+bm+4hQ8fh0rqPHesaRNp91Z2knkXFvcKJXEQHQ9vWtzw1qmi6g0Wlwrvuktw0haEYPH
rWartQ5uQfs09LnnYvIWlZRc3oP2Pccc8Y/nRDMjPZBpr7m3Zsfn1ru/GOq6TDa6ho4JhvfsxIdY
hhR1zmuEt7nc1l/xNZDut2z8n3utdWHmqseblsZSjyO1xLK4Rv7OzPf/ADFxz/Wi3uU8i2P2i/H+
lEfX6+1NtpwItOYarJL87jHl43UlvcKbeAtqshP2sj/Vnn2rfkV9gTO4+FUgkk1kBp22yrky/j0q
x8V2EfhhZCZV23Kcxnnoaq/CuXM2thblrjEy8FcbevFW/iuwj8JEtOYf9IT5gufWvFqpfXF8jpT9
woQeDXvbYXY1e4jF3bodu37uQDUjeBpDJk6zPgweUfk9uvWus0LDaDp7A7s2qc+vFXPTJrCpiqkZ
tJlqmjhl8Cyq8B/ti6YRxlB8nWkXwLNCbcnVrphGTzs65q/4t0zVZNRbVLbVWtrSC2O+IZySAeaw
PCFnrOs2lnqEWuStBb3OJVkJy4GDiuqE5yp8/OYuKUrWNBPAsipGF1m7bbIX4X9KH8BSGORP7Yux
ulEnCdPatzxbpOpapJaPpupGz8pyZRz84P0ri9Ch1nXX1KzstflR7ab5i+7pkjApUpzqRcue1itE
7WNibwNJJ9oU6vdfvmBOEHy4pZfAsjtPnWLoCWMIRt+7jHI/KtzxBp97qOgJZ2N99muEKbpuedo5
rjIYtVufE95oUevSrcrDjJzhSACSKVGc6ifvbFSika3/AAgx80MdYuv9R5WCv60ieByssH/E4uj5
UZQcDnNdPoFrc2ei21rd3HnzxqQ8n97mrzFABnOa5ZYqona5fLc8u1nSR4e1nQbU3d3c+ZPuDngD
5hwa9QkIEh471w/xLcJrPh9nnaLMpG0DO75hXduBuPBFaYmTnShJ+Yo7kZwRn0ppUliT+AqTB5/w
o2nPSuGxY09KbTypznBppBz3/Kiw7DWIUZPSlGMZHNKy5XBB/KmR7h8pByKLCAgAHFJz3xTwB05z
9KMHOMH8qbQDc0h5607B3YwaRzsUswIUd6LANfHWm9uac6HgYP5VGY2Dbtz/AEpWBikelMbipCDw
MH8qZIpxgZH0FFhHO/EFVfwleb1lIBU4Tr1q94EIPhDTD8wHk8buvU9ah8eDHhC+YyPGAF+ZRk9a
f4AcP4N01g5ceUcMRyeTXWv93+Yram2Rk5pV4PNJ7UDriuZjsfMv7RK4+It0fVE/9BrzavUP2j0x
8QJm9Yk/lXl5qlsUVZf9a31plOl/1jfWm1DGX1zmvfPgIrf8I6QOP9NH/oNeCDrXv/wDwPDeT3vQ
P/HaqWwj1RvX3qRfWopAxUoCVJ4yKdHHtULknHc1JLOW8UQXz+JLO8tbPz1hj5b0OaQal4pIQtYg
Zf5/lHArq5I1J6DNJsXGAK1VbRJoycNdzll1DxVt4sQCZMfdH3aVtR8WYcpYjG8BflX7tdUFHcDF
LtTAz0oVZdkHJ5nKSaj4sDS7LLjjy/lXn1px1DxdmTFiOFG35V+9XVeWhH3ef5U4RqozjJp+2X8q
D2b7nKnUPFwY/wChLxHn7q/epRf+LyY91mMbCX+VfvV1YVc9M0uxT1HFHtl2Qezfc5NNQ8Xnyd1o
uOfM+VePSiO+8YkR5tVBLHd8q9K6tY1Ixgf408RqAOKXtr/ZQ+R9zjnvPGbIAbMAGT0X7tKdQ8ZH
eq2ozv8AkO1eBXYbU7jFKFXHQUvbeSBU/M5F7zxn+/K2ycY8rhfxp0l54zDShLdCPLGzhfvd664K
vcfSlEa+gFV7fyQOn5nIC78a7sC3UgRei/epEufGxeMm3T7h3/d+92rsgg4wAKXYM9PyqXX8kHs/
M4p7jxu0CLNDEsZRvO+793n+lT/Cv/kB3QJix9p/5Z9Og/WupvEH2G5GP+WL/wDoJrl/hMhTQLnd
AkRNznCtn+Ec1op81KWgrWktTrwB607aKMDsaVmCoSQT9K5DUQjjrS4B5NLgEVR1+e7tNIuLiwhE
1yijyoyM7iT6U472DY5i6yPi1AoaDHkg8j5vumu0Az+Fedb/ABDJ4mj1ttBb7QlvjdsOA2OmM123
hm7v7zR0n1S1+zXRYgptxx9K68RH3Y67GdOV2zQI4pQKU8AUDiuM1A/SuW+KDY8LsEkiVhOhzL92
uqYZ9q5f4opu8JuDFG/75OHPBrajpUQpbGdYt40ayRrSSHyDbL5G1lH9K5/XG1JNckGp3Fp9rNr+
8DAE9Pp0r0zw8p/4R7Tsoqn7MnA6DiuB8dIx8a3YFrbMPsowztyfl6da9DDVeaq1Y560bRuY1rJM
GslF1YtmJsgKOevTimWpn8uwIubLJkb+AfpxS2UEu6zb7LaY8tsDeOOvTmm2kUu2x/0OzA81ud44
+nNeotzBMIWm8iEi7sf+Pognb+nTrXZ/ClpGvdYWSWCTEikeWORyetcXFFL5US/ZbPH2zklh69ev
WvUNFh8NaLJcyWFzZwNMyib99nJrjxs7Q5V1N6WrPN9beYX2uD7VZL/pJ2hlyR83fit74etK3jKU
Nc2zr9j+6i4bOBz0qTxxp+jR6Ve3eliznvZpwZd0ueCcnqa2fC9r4csfs+o+dZ2+oG2UTETdMjkY
rOVa+HtbyGo2mc342eRfGl+q3Fsi/Yx8rryPl+lYls8hbT8XljloWyNnXr04ruvFVn4eu473Ukaz
n1JrYhMzfeGOOM4xXD2scnmaeotbHiJ1OGGR16c104Opena2xnVjrchtnkMenZvbMnzWBwnUe3FN
R5RDEPt1kR9sOTs/Tp1qS2ilWPT91rYjMzfxDgZ7c00QzCJStpp5H2zn5xx79etdadzFaGz4ZHiC
V9TXQ762DiZTLjC4XnjpVjxanieLSL2XVb21FuXQQ7yGAP5Vp/CtXF7rayQWyfOhHlkEnk9a0fil
GW8ITBEiZhKhxIcCvMq12sQo27HVGPu3Nnw6d3h/TyWDE2ycjoeKunrj0qj4byPDum5Cg/ZUyB06
VfGMY6mvKrfxGdC2KWrj/iVXmCAfs74J/wB01zXwmkMvhaRpJopSLphujGB90cVd8Tz6+NTS20+y
WewlgKykgZ3HORXOeF08XaRbwWkGkxQW73WZgADhcgZ6+ldlGCdCSutTJy949HGN6/WuC+GRf+3d
eRp4ZFV+Ai42/OetdF4tudetltToVss+6QibIHC9utcdYW3i7SrrU7nT9JSOS5kGOFO4ZJPenh4L
2crtahN6o9KAznmuFs5XHxgu0M8RRoj+7C/MPlHeuj1yfWofDiz6ZCsmo7I96EA4J+9XGm38WJ4h
fWItIiFy1vt38ZLY570sLCK5m30sObZ6QyjrjrUYX58+lVPDsuoz6PBJqqLHdnPmKMcc8dKvAjJA
rgkrOxotUcL8UnkS/wBCMdxFCfNb7wzuOR0oex8eBGA1KAuZt2d/8Hp0p3xUEhuNEKR274mPMpGR
yOldy43YJHp0+ld7rOnh4WXcjl95nDSWXjpkulXUYVLOPKw/3R3B4pJLTxzvuNt9CAyAR/vPunue
ldwUBOcVHKGB+VQfxxXP9Zl2RXKcYLLxwXP/ABMIceTtxvPD469Kalj458yAtqUJCxkSDf1bnB6V
2oGRuIx7U4AetH1l9kHKcLHYeOwtv5mpwko5Mnz/AHh27Uz+z/HgAH9pwbhLuJ3/AMPp0rvNuaae
Pr9Kf1mXZC5ThX0/x2VnVdUgBMgZDv6L6dKdNY+OS1xt1GABwPK+f7vr2rs2kcTpF5JZW5L5GBUj
dc03iX2Q+Q4f+z/HDSPjU4APK2gFzw/r0oSw8cB492pQMoiKuCx5b16V2/HpQR7UliZdkHKcPDp/
jlPs4fU4GKk+Z85+Ydu1R/2d43MSKdUgLLKWYhjyvp0ruiMYpMUfWZdkFjhn0/xuY5F/tWAEyhkO
48L6dKJtP8aM1xs1SAB8FMsfl/Su0dSScEDPtSICFO4DPrS+sy7ILI4i60nxfNHNDJqNu8ckW3aW
JAPr0rp/CFpc2Hh60srwo00KkMU6Hmr7e3SpY8bOnWlKvKa5WCQdyacuOMEEe1IRkcikRNi/Lz6C
sRnzj+0mpHjpjjgwpj8q8rNer/tKknxopwR+4T+VeTnNUthlWX/Wt9aZTpf9Y31ptSM0F4Ir6A+A
vPh9f+v3P/jtfP69a+gPgGMaAn/X5n/x2nLYSPVm4Oe9OT1pp64p46dKklmJrmujTdSjtBaedvj3
FtxGKz4/FhPl/wDEvIMjEfePFZvj3jxLaDdIMwdF+prnYGXNqRJOQZCOldMKcXG7MJSadjtT4vOx
SNPbmTZ949PWkPi4jeRpxIV9v3jz71xkboIV/ez5+0EdKViuycebPjzxg4qvZRJc5HbHxcymRRpp
OzvuPNK3i9l8z/iXElFDfePOa4mdkKXX724Dbl6D3p0zpm5UzXA/dr2+lNUYC9pI7UeL2DfNpbH9
3vyN35dKevi6Ryg/slwGQsfvce3StbwxbqfDtgVDMDCCSw5NaLQksMofTpXPJxTtY2Slbc5aLxe7
NFnSZAHBJ+9xj8KI/GEhSJm0lx5jlcHdx79K6sQ+xH4UCAE42E/UUuaPYfLLucp/wmEuBnR2AMm3
GW/PpRJ4xmSKWQaScRyBOdwznvXW+QOm0kn2rkfijEI9GtAxlVTcj7nXpVQcJO1hSUkr3OvhYSRR
vjbvQNjPTIp/rUdoAbSHGf8AVL/KpgjEZCnH0rGS1djTcAARml70qo2eEb8qUo3Qo35UgsV78D7B
cjbnMLjA78GvPPButTaLpH2eHR5n8+4y28NxwBnpXpflvjGD+VIsJHRDWtOpyppq9yZQu7pnGjxp
e7CRobEiXZjDcj16Ur+NL5BN/wASNjsfavD8/pXZCBh1VvypxhOPut+VV7SH8oKL7nHS+MNSQy40
J8IoIO1/mzRL4wvyzL/YbMFTfna/J9K7IQtjkOBR5JIyEbHrij2kf5Q5ZdzjU8X35dF/sJ8GLeTt
fg+lLF4w1J2hU6C6hwc/I/y4rsjbscYVsd6XyGBztb8aftYfyhyy7nDv4x1WS3jCaI0byuVB2Mdv
vzSx+MdYWBS+hSM4k8snYwyP71dv5L5zg5+lHkN33Ue0h/IHLLucS3jLVts5GgOxSTav7t+R61ne
Ldb1HVdKuLGbQpjHGysNsbgsa9HMLHIIaj7Men7zGOmaFVindRBxb6lLw6gXw/p6MjRkWyAo3VeO
lcH45t5H8Z3Mi6XczobYKJUVsHjpxXpio277rUjQktna1KnWlTnz2KlFSVjxu3tJg9iP7DvQRGwY
lW+Xr7VFb2c3l2I/sG7XEzZBVvl969sWJu4f86a0bZGdxFdf9oy/lMfq/meKR2M32dD/AGJdkC7z
jDce9TSW10Y7vGhXjZuAR8rfMPWvZWjYDIBoVH77vzpPHyf2SlRS6njN5Z3bnUlbQrwglCoCt830
p00M6T3MJ0a5DNartHzZY46V7H5JLZIbNK0JLZCHPrR9el/KP2K7njyWt35sf/EhujmzIPytwcHi
mWljcCTTydAu+I2ByG+Xr1r2Zo3I4DAd6YkJXgK/51SzCa+yL2KPGLXTrnbY50C7ASZiQVb5R60H
TrgQEHw7dj/S84w3T1r2gQt3D49jTvLbb0bGfWmsxn/KL2C7nDfC+2mt9R1gyabNaCQrtaQEBxnt
mtP4mRPL4TnSO0ku3MqYiQEk8+1dMEILZzSYJJGDk1yTxDlV9o0aKOljgbLxHrtlZR2Ufh9/Lt7V
fLyjHJHap4vFevtLED4f27oi5/dtwfSu2EJB6N09aDGwIODVOum78gKL7nEReK9fb7L5nh4gSZ3/
ALtvlxTYPFWubYj/AMI+cvIQ2Y2+VfWu5MHzDAOfrSNEc9Dj1p+2j/IHI+5w8nivxCYS/wDwjrEi
bZjy2+760lx4p8QKtzt8PMwRgE/dN8w9a7hoSeTuz9aPK6kqc/Wn7eP8glB9ziJvFWvr5yx+Hy6q
gK/um+bpxSDxT4gLlRoBA8jfny2+9jpXb+UVJ+U/nSeXnGF5+tL28f5A5H3OKh8U+ISY1OgEbkJY
mNuDTYvFPiRhbFvD5HmE+ZmNvlrt/KOfuk/jR5TY6H86Pbx/kHyPueW+JrzVtdjsJLnQJhJb3WBt
RhhTjmvUQTjPbA/lTfLO/wC7wfen7GAAAqatV1EopWsVGPLrcaTxSFc1JtIzxkDvSFT6VzWZQwDA
xScjinbT6UBSQOP1osxBimkDsKdg+lG08/407MZCyA4J6jpShakKn/JpCpye9FmIaR+VMNSkEen5
00pkZz+tFmBH3ppwD04pxUkZGPzpgXHJI/OizEI2M8U1gCuKcVAycj86THB5H50uV9gI8EDb3qSM
fKBmkwPVfzp0f3c5B+lCTAceKAcUmPWnLiqA+dP2mQR4zjJ72615Ga9f/ad48YQEd7Za8hNUthsp
y/6xvrTadL/rG+tNqRl9fevoH4EZHhuMjr9sP/oNfP46ivoT4DD/AIpyE/8AT2f/AEGnPYR6gORz
Uqk49qZjnpT06YqBM4bxujS+KrKKObY7xBQMeppkfhXVlMIa7g/duS3XkVd8Q8+OLABkA2rww681
1+B3HNdEpuKVjHlTbucGvhXVig/0yD5Zd/Q/lSt4U1Vw4+2wjdJuAweK7HUdQsdOVDeSiMOcLxnJ
rK8G39zf3Gom4ufNVHHlj+6MmkpTauHLG9jGk8J6u3nEXsA8wgrweKU+E9WPnYvYcOoAyDxXe4Wl
+XPFR7WRXs4nIjR9fQCOPU0CrEEChmAB9aeNH8Q7kP8AaqnbGVPzN1rrRhT0yTVeS/so9QTT2mX7
U+CseOcGlzyZTSOai0bxCjQsdVUhQd2Wb5qRdG8RAxA6uDtYlvmbkV0Wq6la2b/ZDMFvJY/3CY6k
8D9a56GLxiixLJPGSGzId45H5U43ZMrIRND8R5Q/2sv+s3El26elY3i2x1KwsVnv9TLpLcAIAScf
nXVaTe3WlwSP4ju0UzSYt8fN9elVPigMaVZESRoDcjlhkdK0hKSmiZJcp1dov+hQckny16/SvO/E
GqTx6/qyLqMyJFwFBOE6dK9GtD/osXT/AFa8/gK8u8Us48R62BPAgHZl5HT2pUUnNlTdoiDVrgSs
f7TuMC23AZPp160xNZud9qBqtx80LN1PPXnrVUu4lIFzCD9k5+X2+lNgkcS2uLiAjyG4Cdf0rqUF
2OfmZdttYuH+xAancHcWyMnnn60kesT+Vb51S5Ja4K9Tz7VWt3kJsFFzbjBbOE/+tTbeR/Jtv9Kg
P+kH+Hvx7VaiuwJtlxtYufJYHVboH7RsHJ/xon1acR3R/tS6XZIqjBbj9aqmaTyji8t8/as52f8A
1qLmSQpeZvIAfOXqvT9KfLHsVqXLjVpg93/xM7oeWq9GPH05pH1iVJJF/ta6AFuG+8eOOvWlsbO9
1O9vbOzuLZpjEGAYY4GM54rsLU+HrC2jsdXS1bUIYR9oPk7s/jjms5yjHpdjUW+px8WrS+bCBq9w
3+is3U8n169aS11SZ2sQdUujvVieTz+tdldTeHL23e00xbUX9xAUtv3G3BI45xxXKrY3uka3otnq
txbKcFnVRuDLnntVU5xlo1ZilCS6lWDV5Gisv+JvdHdMw+8efbrSDV3Nvzq9zxdbfvH8utdyNQ8H
EwiOO2+aXbHi2/izV7VYvD+krF9vtbSKOVyExbg5apddJ25S1Tfc85uNUcJeMuqXQKTqowSce3Wn
XmrMn9oodVuflVehPH05rZ8e32iNoxi0iW3hnWdTKwg28emcV1N1Dolj4fiv76C2WN44/Ml8gMWJ
H0pyqJRTcdwUPM88fVyJpQurXQKWgOM/r1pU1VjLCBqt2d1qWIyeuOvWu2bVPCO9xstSREGP+jdV
/Kquq6l4YfSbhbQW8dxJbt5Li3xj9KUaqv8AADjbqcha6o7PYMdVuzvVjgk89evNJDqjGOzB1W7O
+dlzk8/rXZ/D6ysZ/CUV7dpb3TRtJmUxgkAVNFq3g1hC4S3AL4T/AEbvVOslJpRvYOTS9zg11Vjb
kjU7sgXW3gn8uvSluNVkEd4BqV4CswGcnj2HNdbrNnB4jWBfCjWyG2m3XJMWwc9O3NcZfSyKdRVt
RhBjuAOY+mD9K3pzhNba9iHFrqWLrUDGb7/iZ3m6NVOBnjP40smpt5twBqd3xaBsYPHH1qG7nlP9
oL/aMKsI0ONn09qV5m824zqUOTZA4EZ49+lWox7DJ4dScz26HUrz5rUt39Dz1plrqLM+nA6leYkD
c88/Xmo45pDcWy/2nCQbRj9w+/tTbOZt2lk6hGThxjZ1/Snyx7BqTQ6m3k2R/tK8O65Zeh5/Wmvq
f+jyH+0rzi7255z9OtQ208n2e0P9pxbjdMPudR6dKR5pBby51OIf6YOfL4A9OlXGEW9hPU7f4aXZ
n1vWUa5nmCKuA+cDmtb4lSmHwjdyiWWHY6YaPqOaxPhlI7eItYU3STDYvAXG3mtz4nsU8EahiZYS
CnzkZx81ebXivrKS8joh8Bz2meHdS1Owh1CHW5VjubUBVZWyp9etWIPCOrrLCza6xCRFGAVuSc89
a6XwW5fwjpTGUSn7OPmAwDWrjBrGrWkptIaimjhYPCOrxtaE6+W8okt8rfMPzoTwhqyxoP7fc7J/
MJw3I9OtdzwOnU0iZKjfgnvip+szDkRwr+EdW2zBdeYF5d4JDcD060tx4S1VvtBGvP8AvSCPlYbc
fjXdYHeqetapZaRZG9v3ZIAwQlVzyaaxFRuyDkRyLeEtWd5G/t2T54go+VuCO/WgeE9UDAtrcn+p
2H5T19etS31n4kv7+4v9L1RY7G5jDWys5BUEDt2osbfxDpl5DqGr6mkmnW8Ra5VWLE8dQK3dSVvi
Vxcq7FeDwnrPmRl9acLGpXA3HeD3PNJH4P1dEgU65IfLkJOVPIP411dtqNtqegT3+nzN5Zik2ORg
ggGsT4W30+oeH7ia5vWvHW5K72zwMDioVSryuT6Byq5QHg7VCoT+35ARLvB2Hp6daSXwdqzLMP8A
hIJB5jhshTke3Wu8bgUwgY64rL61MbgjiJPB+qyPcAa9LiRQB8rfLj8aP+EQ1XzGf+25cND5eCrc
H1610/iO3v7vRJoNLuRb3ZKlZCccA81wjXGv/wDCSnQv7a/0s2+ACTtDYznNb0pTqLcTSWhpr4Q1
OMwk67KSsZQgqec596bD4O1Rfs4bXZiISScKfmz+NdL4Yt7+30WGDVJluLtGbdICTkZ45rn/AIg3
93Y69o8dtqDWwnBUxjOGO7FTCpOU+VMppWuRJ4M1UJGh12b5Jd+dp5Hp1pr+DtTZJY/7dlG+USD5
Tx7dae+jeM0j2jWIy4m3HLnlfSrFld3vhf7VeeJtQ822uHCQbMtsbrirc5bKSbEVJPB2qSC5xrko
83BGFOVx+NOfwfqbPK/9tSgSRCP7p49+tbPju9eLwbNf2V01uSY3WVeDg1g2Nl4ov7KK/g1lfKuL
YGPcxyD604Sm4c0nYGSp4O1QPG39tTEJCYj8p59+tRJ4P1SHyCNclYw56gjcD681NFpHi9XhLaxH
tWMq4y3J9a2/ClrqVppjW2rXIubgSFhICTkHtzWc6rirqVwObHg/UBHEv9uTExyF/unn260P4Ov3
SRP7bnG+UScL09utdkHlN68eMQoo5x1Y1Ljg1l9aqByo4ebwdfN9oP8Abk6iYg429MfjSSeD78vI
f7dmG+MLgL09+tdx9agufNAUwqp+b5s+lH1qp3DlRwt/4avLKxlvTqs8ogt2+XGC2K2fhbOZ/CMb
FpG/fPzJ97rWvruDot8d2z9w2Gx04rD+FTFvC2fM83/SHG7GK3VR1KMm+4W1OtIpAOeKXNJ3FcTG
fPf7Twx4qtCO9sP5148TXsv7UIx4ksWHe2/rXjJq47DKkv8ArG+tNp0v+sb602pYzQQ4PNfQvwH/
AORbg9ftbf8AoNfPSjmvoX4E8eGYMD/l6b/0GqlsI9RJ5p6niohUgPFZoRyOuAnx3p2ApAVc5+pr
r+pOPWuQ1wH/AITvTj5SsNg+YnpzXXkZJraptEyW7M/U9NtNQeNryHzViyUyehrG+HmfN1QbUUCQ
Y2/U11LL+7J9q5n4doRLqhMYX971z15NEG+RoH8SOsAyacoH0pQOKz9d1CSxsZGs0S4ugQFhByT6
8Vik27Ituwmsagbe3ngsZY31EKPLizkk/T6VFommvObfV9WtwNUAILA42jtx9KTRNKSe7i168heO
+kTLJnAXtjFb4Xn1rSTUVyoSV9TOm0ixutTiv7mBXmhH7tiemKsXNzZ2zILm4jhZ/uhzjP0p95cR
28EhMkayhCyIzcsewArmrKym8SxR3us2kltNbttiQfLkdc1KV9XsF+xD4yR9Xn09NHEV6sExM20/
cBxT/imB/ZNkAqH/AEgcP06Vt+H9FtNHSVbYOTK252dsnNYvxSXfpVkPL8wfaehPtWkJXmkthNWT
bOrtjm3h6f6pOn0FeWeJ93/CR60WjgOSMZPJ6V6pa4FrAMYxGv8AIV5V4mRj4h1pvs2856lselXQ
+Nk1PhKZDmUjy7Uf6L2xRbCQSWp8u0I8hsHj3oMO2Un7EB/omOW74psCMr2zfY1x5LY+autGDFtV
kzY/La5y3UiiHzFhtSUswftJ7j2ptrEwaxzZKeWx89JDC2y2/wBBU/6SeN/0poQ8pKIHIjswPtXZ
hS3KybL5ttmP3ykcj9aQwv8AZ2B08f8AH0M/PRdwMUvgNPQ/vV6v1plI6bwFPHbeKbye8ktYYFtc
FxjgnGKPEOnapqPiHUL7TbWG5tJ4gIpAw+Y4ArBMFw9xfwW2l+bK0a4EZ3E9O2a6Kx8QanpsMenr
p0KfZ7cHZIOc9eea55xkpc0dzVNWs9ilZ6Z4j0+7t786dBCtrbktIWX5Tg1UvtRv9U1HTry6ktJX
KMFbAGBXSWviC+1e5ttHuLWBYL6MpLs4IBBzjmsfxVo1po+uaZaWNoWiEJbLuSQcmqpTbnaS1FOP
u+6ZFg8/maaT9ix9s52keo6V2/xdyItLWMxAm4OfM6dq4WwhYPphFii/6cf4+nI5ru/i/E5g0orA
s3+ktwWxjgVVX+JEKfws4O885o9QyLIgTLjdjH416T4ttL2/8DRW9hBHLcMkJCHG04HPWvNdQgfy
NSP2CPHnL/Hyf1r1LWNQudK8HRX1tBGzpFEArdBkVGJbvGxVK2pwzaH4h82Vjplvt+zBAdy/e9Ko
3EN7Z3lvZ3kFnFOtqdyEgkdcV0b+LNV85ybW2YrAJMY7/nWFrFxc6trUWoXFlB5j2hBKt0wDx1qq
UpuXvbCko9DsfhwJX8AvGqQu7GdVWP7pJHFclb+H/EyxWiNpVtlJiXG5eBXW/DAvD4GLrAsTI8zB
AcjgZrIh8aau8MDixtAZJSh47fnWcZTVSXIjSSjZXL/gRJtBS+fXVtrETzr5PzD5xz6VxGp+YZtW
ZPsLKbvcM45BY9a1PE2tX2rWKCewtyYLrC7Wxx6nmsi5gcjUR/Z8YBlU/f68/WuijFp88tzJtbId
diUT3+BYn90hGce1Ocy+e4/0DBswOg/zio7mFhJfs2nwkmFcfP8AT3pfKfzWb7BCubPH3/b610pi
Q6JrjzrIgafk2zdAOOtJZNNnS8/YD8z9APWlt4SJrItp0I/0duj/AF96LKJv+JUTp0A+d+fM6frR
fUY2EyrbWmfsGReMDgDge3vSStN9nnJNgP8ATQOQP1ohgk+yW3/EuhyL0jPmdPfrTZoZPs11/wAS
2A/6aOsnueetWnqB2fwzLnxPrO423+qHEfXqOtbvxK3HwRqBQQ7gEP737v3h1rn/AIZoy+KtXP2e
OIGAcq2S3IroviOhfwTqKiISHavyscA/MK82u/8AaV8jaPwk3gck+D9LJ2ZMPOzp17VsD3rG8Dce
ENLBQIRD91eQvNbRrkr/AMSXqVHYQ9aSlxxmkxxxWRQn61zHxTLjwZcNGYQwlQgyfd611AFc18UI
zJ4LukWJZD5ifKxwOtbYf+LH1FLZlzQriC28Iafd3csccaWqF3/hFJdaxoNzA1rNfQNFNETtIJDL
3qLRbGDUfAtlp95EDDLaqrorY6e9ZureEtIs9Knu7a0Jlt7VxGGlYjp0rVqm6jUt7k3lbQ2dHTTV
8PzLpBgNpsl2hB8u7bzXPfB53Ph6+DtCT9sP+p4HSp/hcXbwI6vGinfNhVOR92q3weVk0TUFaCOL
/S+FU57VpKHJCpHtYS1O2Y4OD3pKHIHB7miuBmgH0HNcLMCvxlhGbfY8X3eN/wByu7GOa4bUI2Hx
jspRbxBfLH7zd833D2rowr95+jEzuQDmuB+KJddd8PMrwAeYM7xyfnHSu/HXmuA+Kyn+1NAdYY5M
S/ec42/OOlVhf4qCWx6A+CWwOc85rjvi4rN4TXYYVIuV5k6Ywa7IgF2PvXIfFlN3hIqsUcp89Thz
gDg81NH+KvUHsL4qLP8ADIENFv8AIhIL/dp3hXWdLg8PWNtd31uLiKDLqvQD1qPxEm/4WpmJXIt4
flPTrVXwt4X0i+0CzvZrQCeWEiTa5xjOK6Hy+zfN3Ejol1vSbieCGC/haSb/AFaj+Kr5ALcc4rAt
/CWj2lzbzwWzCW3OYzuJ2mugVQMH+LHJrjny/ZGNdQcA0zac5zipjyKYy+lZiaISOTTenpUxXrUT
L9KAKWrD/iVXn3ceQ/3ug4rn/hWX/wCEelDtG3+kNjZ0HFdHqIzpt0CAcwuMHoeK5r4UbhoVyrIi
kXJ4U5HSuul/Bl8g6nX+9Jn0obApOhxXMxng37US/wDE605/+mGP1rxQ17l+1Eg+16ZJ38og14ca
uOwFOX/WN9abT5f9Y31plSM0Ur6I+BKn/hGISR1uGP8A47XzqnWvo34FZbwrCxPSdv5U57CPR881
KnNRKBjPrTlPUDioJOU1xQ3jzTsI7YVeR0HNdlgAnisO60d7rxFb6mZyiwAfuwPvVvqpOCe9aTkm
lYlJpsxvEWrPpaQCO1aczEg4z8tcz4b1RtJjvJEsJpGlmA2kH1Nd+bcO3I6VJHaqCDjke1ONVRja
wnFt3Fi3NGr7cFlBx6cVmaboKQ65cas8sjSzZAQ/dGa29nHWpAhx0rJSavYu1xgXilUDmpVjOad5
QGelIo4Dxk5Txpp0jQSypHEHwoOOCetWk8ZMVi/4lT/O5H8XA9eldgbVWYuTyfaj7Mo4wDj2rb2k
bJNGXs3e6Zxy+MnKAjSpNzS7AMHp60nxQjEmk2QbeMT5IH0rshbIGB2jjtWL4y0OXW7e3to7o24j
l3ltuc0RnHmWlhuLsalmALSDJx+6X+QryvxSif8ACTa1uhnbJHKng9OlesxReXEibt2xQuT3wK4z
VfCE99qt/eDUDEtz91dmdtVRmozbYpwbWhxTInnMRBcf8evc+1MjiXfa5trkfuWxz9a64+CLjduO
qtgReXjy/wBaB4GnV4mOrOwRCoHl9c/jXUq8O5i6cuxyNrEn+hf6LcHcWHWiCJPKtt1rcjNwe/0r
r4fA1xGYB/az/uSTzH1z+NKvgO5RIkGst+7l38x9fbrT9vT7iVKS6HHtFGIXza3P/H2P4qdcxR+X
fk2txuMq9GPP0rrm8B3DKyf2w2Wl8zIj6e3Wnv4BuJBOP7YkHmuGH7v7uPxpe3p9yvZy7GJ4evU0
jW73UFsZ5HS3C7WY4OcV0x8MQeIZTr00lxbS3sI3Qqwwoxjv9Kgk8BzlrkjV5CZlC/6vpj8asr4N
u1z/AMTqQAQiNRs/XrWVSpB6p6mkYySs0Ps/CNros8etRz3M72ELMkbEYbANc34j1T+3Na02+fTp
ImETIArHAHNdE3gy8ZFX+2pCqxlPuHn361DB4AuENuf7akJhzgeV1z+NOlOEXeTuyZwlJWSOMsIo
s6YosrrP23ux45HXiu8+MMQNjpm6GWQC6/gPTiq8Xw+uYvIH9syMY5TJ/quvt1qS68B3c6bZNblG
JfMBMZOPbrWk6lOUlK+wQhOKtY4PUIl8nU1+x3P+uUnk8/SvWNQ0hNZ8H2+nyNJDG8MR+QjcMDpz
XOz/AA9uJEulOtuPPcMf3Z4x+NWpPBl6wmYa3IN6BAPLPAHpzUVqkJpWZUYSj0GHwDYmVj9svPmg
8r769B3qtqHgaysrCS+juLuRra1cKpYfNx7VbHg298xmGsyY8nyx8h6+vWmP4Iu9kaHXZcLGUI8s
8579axVSz+Irl8h/w0Qj4fS/unj5n+Vjz0rzu0ijFnY4srkt9qJxuPFd/aeB7q3hghTW5MIWJ/d9
c/jVSL4ezokS/wBuSHy5jJ/q+vt1raFWEZN33JlGT6HGTRr9nmAsrrP2wHG6luYVI1L/AEK6J81T
wx55+ldmfh/MUkH9tTZebzc+V09utJL4AuJDdA6zKBOwPEfTH41ssVTXUl05HIXMa+df4sbkj7Op
+916Ughja4P+g3X/AB5f3jxxXYzeAZXaY/2u6+bGE/1fTGOetIvgOXzAf7ZlJ8jyv9XwffrTWKp9
x+zkchaRxNPYn7Dcn/Rm53n360tnDEf7LX+z7nAd/wCI8V10Xw+mjeAnW5T5UZT/AFXXP4061+H0
iG1J1yY/Z3LYEX3s/jTeKp9x8kji4Yk8i3/0C6+W9J5Y5+tFxCnkXv8AxLron7YONx5PrXZx/DyV
Y0T+3JSFm83/AFX6dadN8PJpIpx/bkq+bMJOIumO3WhYumuo+SXYj+GSbPF+rYtZYyYBlmPB5HSu
l+IqbvBepBo2k/dj5V6nkVD4V8LPo2t3moHUZLkXMQQIVwF6c/pWx4k0xtY0K50wTmAzqB5gGcc5
rjq1YyrKS2Liny2Zn+AU2+DtM/dtH+6OVPUc1uEVV8NaYdK0K201pnnMCkb2GC3NaAjyATWFZqVR
tFJWRDj1puecHGasGP5RUZg3HdxmsxkeMe9Z3iTSLfXNIl025eRI5CCWQ4IxWt5Z9aQxnoOaabTu
gOGOvT+H5ToNvpE1xBYwARykMTIMZ6gVXu/F15e2bWUmhTIt1buGIVsrkHjpXfPDuIbuKjEWQMnp
XQq8d3HUnlfc434UR+X4Hnie1mgIml+SQEN933rnPBOs3OhWU8MWiXLLcXXO5W47Z6V6rHHtzznP
UUxolGAAfwp/WbuTa3DlOKm8bXyiX/iRyNslCgbWyR61qeHtfuNT1W5tJdOe2SKPeshBG725roDA
pB96TyNpBBqJVYONuUaT7lXXL2TT9JnvYoPPeMDCYPOT7V5zearcy+MbLxANEuTKkBJADbQQCMdK
9OefbceS8bhWHD9jTvLQ8hx0ooV1T1tcGrmd4U1WfWdIF7cWjWkhdl8tgRgDvzXM/FaBnutFkFjN
ciOUsTHnC8g84rukQAkB+DUhTdGVz0ohVUanOkFtDhV8cag0TudBlDLKFxsbketSGceNfteiahYT
2UEYEqyKCCxHGMmu2S345Y81J5Cbgy5GBVuvHdRsyeV9zlPGFgIPhzcafFDLOIYkREXlmAPtXPeG
PEt/pek2ulpoMxjigJVnVsk8nFenmM44OfWmfZwAD6VMK9ouMlcuxwg8Zai/kAaDMBICXARuCK2v
CmqS61ZTT3Fi9nJHLsCMCCwx15roRbqfmzSCAKxbFEqkXGyiKzKxTbUZHerkkR9aj8rk4rnGVWXq
T0pjgDFWnjIzjmoig79aBWKOoLmxuBjOYn49eK5L4TKU0S7Xymjxcn5Sfau1nh8yGSIsVDoVz6ZG
KwfC+hf8I9a3FvHcvcCWTfucYx7V0U5pU5Re7JtqbMoZkYI21iCAfQ+tUtJkvWhaPUI1WaNtodTx
IPWrp5FA96xKPEf2oAN+mN6o1eFGvd/2oxj+ycd0avB2q47AVJf9Y31ptOk++31ptSM0EIzX0f8A
AkD/AIQ6M5wfPbHvxXzenBzX0L8F7pU8JxKQP3Vyd30I6057Enpqkg47VNGBjPvUaAf4VMg9qzES
IAOgqZPU0xBnAqdF5oAcq98VIoOaVV9qmRBigaQInHTrUgXBAqRI+M1KsYJyRzQVYjVMHJFO2ZzU
4jNOEVICr5Y6DFNKce9XDCeuPypGjHTFDHYpbe5FNYc9KttHxUMiHPBpXCxARmmlQDwBU2zn3ppU
g5ouIgK4+lRrnec/dqZhknnikxjr1oux2IZgxZSrbADk8danTawBGDkd6QrmkC8egFFwsPUKD704
c81GgyTUkYPQdKaYh4XIpWaNWRHIy5wvvT0XpUixKzKSPung4oAFXjGMU8ITyBT/ACzkVKiU7jIg
gB5xQy9zj61YEZzyKUwqy8j8KYysUH93INJsGMYq0Iu1I0frSAqFAOoppUHqKtMme2aidKAKrKAe
lN2jJPAqd19qjI74qbiIyopp45qQYOTkUxueM0XAb7nmkwN2aQZAwTk0uO9AABzzTx6Gmhhu255x
mnhcii4xw6daUDcKEBxipUXjihMBEAHOOtP2GnKlSomBTuBEF74NLs7VZVDRs5pgV9uBjFIE7AVZ
8v2pPLxTApsgJxTduOlXGjpjRcUhWKpWo2UAVaZPm46VFKuRgUgK+D+FIQamKnbio2HrQIYRRgDt
S44oxTAaQD1AxRsXpgU7FORSTQMasakZ2ipVQBcUqA85qULmgCNUA6VIEwKeEIfheKmWPIzTAgVc
07y+OlWUi9qcIu1NDKoUEYAprIAau+VwRTPKOeegpgU2jyOlV+PMZVzkdeK03jxioHj745pMDOVM
Z6kE5prKD9auyRbRjtVdkxnikKxTdeTVecdB61dkjqrcD5cBgrds0CK6KVUAkmipOoximkDNDA8T
/alB8nR39Q/9K8FPSve/2oMmz0lvdxj24rwRquOwmVJPvt9abTpf9Y31ptIZfU+telfCrxJFp0xt
52/cSjaw9PevM6sWVw8EgZTiqavoI+utH1FRDHHI3mREZSVeePet2LDqGRgw7EV8zeFPHl9poVTL
ujH8DnIrsYvi9IoAWCADvjIqORiZ7hCpzyOlWY0J5ANeIL8Y5cACGH8zUifGaQEfuouP9o0cjC57
rFEfQ1PHCxOcdK8JX40P3ji/76NTJ8amUf6qL/vo0cjHc96SAnHBqxHbk9RXgcXxsK9Io/fDmpl+
NvOTDH/32aORj5ke+LbNj7pxThA4BJQn8K8EHxuB48iL/v4f8acPjagx/o8f/fw/40cjDmR7wbd8
Z2GmG3b+6a8Jb42RMcm2j/7+t/jSf8LptwuBaJz/ANNT/jS5GHMj3N4XA5U1DJAw52n8q8Pb4z2/
OLRf+/ppD8Z7fGPsg/7/ABpOmw5ke1PEw6KaidCGwQea8Wb4yWjcNZ9On740xvjDZknNp/5GNHs2
HOj2d42xgKfyprIw7H8q8Xb4wWZ/5dT/AN/zSD4vWQH/AB5sB/13NPkYuY9n2n0NIFJGMHmvGG+L
liRg2j5P/Tc05Pi5p4XP2R/p55pcjDmPZoY2G4bT19KsJGwGNprxSP4uafyfsk34XBqWP4v6eDxb
Tg/9fFPkYcx7YiMByD+VWI0IGdp/KvEV+MVhkZt5/wDwJqaP4yWA6Q3H/gRRyMOdHt0URZuAffip
lt8c/NXh4+MtgMYiuQeuftFTD402PTyrr/wIp8jDnPbhGcZ2k/hT1gZuitj6V4pH8bLAD/V3P/f+
iT416eXDbLsfS4o5WPmPa2tmwODTWgYAja35V4snxssAp+W8/G4qNvjPprHpf/hc0ODDnR7Q0D/3
W/KoDFIc5U/lXjT/ABj0xh1v/wDwJqNfjDpYPH9of9/6XIx8yZ7JJE2fuH8qheJyOFP5V4/J8XtK
bqdQ/Ceoj8W9IxjOogn/AKb0vZsOZHrzwPuDKCPw60NE4P3Tn6V4+/xY0cnl9T/7/wD/ANemH4q6
Lj7+pD38/wD+vRyMXMevlGzjaR+FN2t/dP5V48filopP+s1P/v8Af/XpR8UdEx/r9TH/AG2/+vRy
MOY9f2Mr7tme3Tmp41Y9m/KvGx8UNDyD5+qcd/N/+vUg+Keic/6VqmP+utHIw5j2PYxwQCPXip44
29D+VeMR/FTRB/y+ap/39qcfFjRicG91Qf8AbSjkYcx7OiHHQ/lUyxfNgA+9eMx/FrR1BH27U/8A
voVOnxd0jbj+0dTH0Ip8jDmPZFj4PBpfLIAyv6V5Enxg0jaMalqPHstOPxh0g8f2pqH/AHytPlYc
x64YjgZBpDFntXk8fxh0ZRt/tS/I91U09vjDox5/tO8H/bNaOVhc9SaL2xUTxnB715fL8YNHLZ/t
O8x/1yWmN8XdGOf+JreD/tmtHKw5kenMlQumRXmh+LOit11e7/79rTX+K+iEHGr3Y/7ZClysOY9I
deO1MZa82/4WpohH/IWuf+/QpjfFHRG/5jNyP+2QpcjHzHozAAjHFI5CqCSOTxXnP/CztEI51m4/
78imn4l6Gc/8Tuf/AL8ijlYro9LVacAFySQAOSa8zX4m6MD/AMh2f/vyP8KcfiZojKQ2uzEEYIMI
5p8rC56fGFYAgggjIIPUVKFwwAGf6V5fD8TNESNUTXJFCjAxCKsRfFDRlbnXZD9YRRysdz1COPJ6
VMkWOleYf8LU0boNdZf+2IqWL4q6OB/yHvzgFPlYro9QWI56U8Q8Zwa8zT4saQDzrqkdwYBU5+Le
jeXhdZiB/wCuAosx3R6R5AxnvSNBzXnSfFnRyMnX4B7eQKH+LGjHprkI/wC2Ao5Quj0CSEEcg1C8
IHBFcG/xY0fYANatzn/pgKib4p6Qfva1bnH/AExoswudzPGd2FBx3qtJEfSuLf4oaO3P9s22f+uV
RN8TdEOR/a1t/wB+6XKwujsJY+p6VTlj+bdtHH6VyjfEjRCTnVrc/wDAKhk+Iegn/mKQflRZiOrZ
Mnjqap3dxHG/kowabuB/CPeuP1D4gaMEb/icqF9Il5rz7xf8To0tZbPRkMSuMNMx+dvWjlbC5lft
Ba/DqmqJaW8gaK1GwEHqe9eSGrmp3r3c7OxJyc81SNabKwirL/rG+tNp0n+sb602pGXaKKKokXcf
WlDH1NFFFwF3n+8aN5z1NFFFwAO3qaXzG9TRRTuAolf1P50ea3qfzoopgKJW/vH86USv/eP50UUD
sIZX/vH86POfP3j+dFFArB5j/wB80ebJkZY/nRRSHYUyNjhjn60nmPx8xoooCwvmv6mjzW/vGiim
gsJ5rf3jSrK/J3H86KKBAZXH8Z/OgTvjG40UUAOEz9dxoM8n98/nRRQAvnyH+NvzoE8g/jb86KKQ
C+fJ/wA9Gx9aDcS/89GoooABcyj/AJaNQbiX++TRRQFhBcS8fOaDcSdd7fnRRTAPtEnXzG/Oj7RK
ed5/OiigAFzLk/OaPtEp6saKKQB58mfvmk8+XP3zRRQAonk/vt+dAnk/vt+dFFAB58n99vzo+0Sf
3z+dFFMBftM3/PQ/nSi5mA4kb86KKQB9snAx5jfnR9rnx/rG/OiimAou5/8Ano1H2yf/AJ6NRRSA
QXc/eRvzo+1zj/lq350UUAILufP+sb86d9rn/wCerfnRRQAhup+f3jH8aT7VMf8Alo350UU7gH2u
f/nqfzpDdz9PMaiigA+2T/8APRvzpftk/XzG/OiigA+2z5/1rfnSm8nGD5poooABfXH/AD1b86X7
dcf89W/OiigA+33H/PVvzo+33H/PZqKKYANQuR/y2alF/c/89m/OiikwEN/c9POak+33X/PZqKKa
AQX1zn/WmlN7c4/1rUUUmNIaby4z/rW/Oka8n/56t+dFFACG8nPWQmoXkZjyxNFFAhpptFFSwK0n
32+tNooqSj//2QplbmRzdHJlYW0KZW5kb2JqCjE2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1
YnR5cGUgL0ltYWdlCi9XaWR0aCA2NDAKL0hlaWdodCAzNjAKL0NvbG9yU3BhY2UgWy9JQ0NCYXNl
ZCA3IDAgUl0KL0JpdHNQZXJDb21wb25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJh
bnNmb3JtIDAKL0xlbmd0aCA0MTg0OT4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMA
BQMEBAQDBQQEBAUFBQYHDAgHBwcHDwsLCQwRDxISEQ8RERMWHBcTFBoVEREYIRgaHR0fHx8TFyIk
Ih4kHB4fHv/bAEMBBQUFBwYHDggIDh4UERQeHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHv/AABEIAWgCgAMBIgACEQEDEQH/xAAfAAABBQEBAQEBAQAAAAAA
AAAAAQIDBAUGBwgJCgv/xAC1EAACAQMDAgQDBQUEBAAAAX0BAgMABBEFEiExQQYTUWEHInEUMoGR
oQgjQrHBFVLR8CQzYnKCCQoWFxgZGiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdo
aWpzdHV2d3h5eoOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU
1dbX2Nna4eLj5OXm5+jp6vHy8/T19vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAAAQIDBAUGBwgJ
Cgv/xAC1EQACAQIEBAMEBwUEBAABAncAAQIDEQQFITEGEkFRB2FxEyIygQgUQpGhscEJIzNS8BVi
ctEKFiQ04SXxFxgZGiYnKCkqNTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqC
g4SFhoeIiYqSk5SVlpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2dri4+Tl
5ufo6ery8/T19vf4+fr/2gAMAwEAAhEDEQA/APjyiiiqJCjFL1pRgUwEopcj1FJ8v94fnSuMKKMr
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
yoFQUTnSucqb2a0xaRYb4xpnIyvkyImysZ5acuZ62O35ZYbdN0cPJ5GvFoKpnetRkEaVNpGpRN0Q
rYoM1/oQDstsT3C+p2rLUCCApcM6yEC6oZtCWt8IBORBGeddsh03Hj1z6fA3LVHDtqPKcDzVGY/r
dca30kH7oOSGMaAG/DJwbXYRyYks9YRjjZ4aIWqR3fVzELAv+6NPmlwKFm2TpgNLMvmnqNmkOptq
WcgNyaYmaF39w2PrEcNU7WPdrpUMJA9O7lTRAuImSJDebTxj1xWl6rwr3uhCUO5Iru4VtARFT2nU
Ia9O/4qHUfkrO26BgkuiAphqC2XnHngMLKhVEbtx1OMGzQ4PD92sNHU02UNDblfEFqVZNUEFyzNI
uHZCyaIX6y4NvBnEuUI1um7mK/I9eaH2w2pXZEICG/iwbnc06oYPub4h7QrxPKHS5xiZe67bZ52J
PnulHnRTDlo+HmQ9ifm7LLH5lDbHSHIR/Ogc02Raau7yvDlmxBaWOSaeHefOc0k429p6AKt6crA+
tFntozE4Oh5kv2JwMvO1rzZ9YPJeA75COlnDPUAzQucgT5w2Ok+yj+eZaDMxaFCgjrppeXeX+QTw
ShKEciPMs0y0rw+VQekHvT2eAJ/NJ18KfOoHIx5BjcUPglhrvwGDKTXSvWU4Vqw4EYmcS6JYJZYz
AwavpNAy5r8B59FAGBpATkrxvm3/t13LgV6NGqAY0G5lsEHFmh/UN5LywyeNnUv5WIwp+NSTFqlw
hxpIaaGlTtVWmic5TifnL0760CGV8fhufGlBuikZ8qrxnc66pkK3WZxHtiBLBm+GBZh8j1HfcY1a
j9xZEVUz/3gxzTShV94Bc+q++hb9VPByfP1YE0mfkVg6bG9/+/7y7eXbGdv4f77qokgKZW5kc3Ry
ZWFtCmVuZG9iagoyIDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsv
UERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBS
Pj4KL1hPYmplY3QgPDwvWDYgNiAwIFI+PgovRm9udCA8PC9GNCA0IDAgUgovRjUgNSAwIFI+Pj4+
Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250ZW50cyA4IDAgUgovU3Ry
dWN0UGFyZW50cyAwCi9UYWJzIC9TCi9QYXJlbnQgMTggMCBSPj4KZW5kb2JqCjkgMCBvYmoKPDwv
VHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1h
Z2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFIKL0cxMCAxMCAwIFIKL0cxMSAxMSAw
IFI+PgovRm9udCA8PC9GNCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45
NTk5NiA4NDEuOTE5OThdCi9Db250ZW50cyAxMiAwIFIKL1N0cnVjdFBhcmVudHMgMQovVGFicyAv
UwovUGFyZW50IDE4IDAgUj4+CmVuZG9iagoxMyAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJj
ZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdT
dGF0ZSA8PC9HMyAzIDAgUgovRzEwIDEwIDAgUj4+Ci9YT2JqZWN0IDw8L1gxNCAxNCAwIFIKL1gx
NSAxNSAwIFIKL1gxNiAxNiAwIFI+PgovRm9udCA8PC9GNCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9N
ZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250ZW50cyAxNyAwIFIKL1N0cnVj
dFBhcmVudHMgMgovVGFicyAvUwovUGFyZW50IDE4IDAgUj4+CmVuZG9iagoxOCAwIG9iago8PC9U
eXBlIC9QYWdlcwovQ291bnQgMwovS2lkcyBbMiAwIFIgOSAwIFIgMTMgMCBSXT4+CmVuZG9iagoy
MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjEgMCBSCi9QZyAy
IDAgUgovSyA4Pj4KZW5kb2JqCjIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gxCi9Q
IDIwIDAgUgovSyAyMiAwIFI+PgplbmRvYmoKMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDIzIDAgUgovUGcgMiAwIFIKL0sgOT4+CmVuZG9iagoyMyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9LIDI0IDAgUj4+CmVu
ZG9iagoyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUgMCBS
Ci9QZyAyIDAgUgovSyAxMD4+CmVuZG9iagoyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9QCi9QIDIwIDAgUgovSyAyNiAwIFI+PgplbmRvYmoKMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTGJsCi9QIDI4IDAgUgovUGcgMiAwIFIKL0sgMTE+PgplbmRvYmoKMzAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4IDAgUgovUGcgMiAwIFIKL0sg
MTI+PgplbmRvYmoKMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI4IDAgUgovUGcgMiAwIFIKL0sgMTM+PgplbmRvYmoKMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTEkKL1AgMjcgMCBSCi9LIFsyOSAwIFIgMzAgMCBSIDMxIDAgUl0+PgplbmRvYmoK
MzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMyIDAgUgovUGcgMiAwIFIK
L0sgMTQ+PgplbmRvYmoKMzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMTU+PgplbmRvYmoKMzUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMTY+PgplbmRvYmoK
MzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyIDAgUgovUGcg
MiAwIFIKL0sgMTc+PgplbmRvYmoKMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMTg+PgplbmRvYmoKMzggMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMTk+Pgpl
bmRvYmoKMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyIDAg
UgovUGcgMiAwIFIKL0sgMjA+PgplbmRvYmoKMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTEkKL1AgMjcgMCBSCi9LIFszMyAwIFIgMzQgMCBSIDM1IDAgUiAzNiAwIFIgMzcgMCBSIDM4
IDAgUiAzOSAwIFJdPj4KZW5kb2JqCjI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wK
L1AgMjAgMCBSCi9LIFsyOCAwIFIgMzIgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmlu
ZyAvRGlzYz4+XT4+CmVuZG9iago0MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNDAgMCBSCi9QZyAyIDAgUgovSyAyMT4+CmVuZG9iago0MCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIwIDAgUgovSyA0MSAwIFI+PgplbmRvYmoKNDIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9BbHQgKFJpY29jaGVUM0sgcGVkYWwpCi9Q
IDIwIDAgUgovUGcgMiAwIFIKL0sgMjI+PgplbmRvYmoKNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQzIDAgUgovUGcgMiAwIFIKL0sgMjM+PgplbmRvYmoKNDMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjAgMCBSCi9QZyAyIDAgUgovSyBb
MCA0NCAwIFJdPj4KZW5kb2JqCjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA0NyAwIFIKL1BnIDIgMCBSCi9LIDI0Pj4KZW5kb2JqCjQ3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RICi9QIDQ2IDAgUgovUGcgMiAwIFIKL0sgWzEgNDggMCBSXQovQSBb
PDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDAzOCk+PgplbmRvYmoKNTAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5IDAgUgovUGcgMiAwIFIK
L0sgMjU+PgplbmRvYmoKNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgNDYg
MCBSCi9QZyAyIDAgUgovSyBbMiA1MCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVt
bj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9J
RCAobm9kZTAwMDAwMDQwKT4+CmVuZG9iago1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNTEgMCBSCi9QZyAyIDAgUgovSyAyNj4+CmVuZG9iago1MSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA0NiAwIFIKL1BnIDIgMCBSCi9LIFszIDUyIDAg
Ul0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwNDIpPj4KZW5kb2Jq
CjQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbNDcgMCBS
IDQ5IDAgUiA1MSAwIFJdPj4KZW5kb2JqCjU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA1NCAwIFIKL1BnIDIgMCBSCi9LIDI3Pj4KZW5kb2JqCjU0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDUzIDAgUgovUGcgMiAwIFIKL0sgWzQgNTUgMCBS
XQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjUzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyA1NCAwIFI+PgplbmRvYmoK
NTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU3IDAgUgovUGcg
MiAwIFIKL0sgMjg+PgplbmRvYmoKNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNTYgMCBSCi9LIDU4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
MzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1
OSAwIFIKL1BnIDIgMCBSCi9LIDI5Pj4KZW5kb2JqCjU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDU2IDAgUgovSyA2MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago2MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNjEgMCBSCi9QZyAyIDAgUgovSyAzMD4+CmVuZG9iago2MSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA1NiAwIFIKL0sgNjIgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgNDUgMCBSCi9LIFs1NyAwIFIgNTkgMCBSIDYxIDAgUl0+PgplbmRvYmoKNjUg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY0IDAgUgovUGcgMiAw
IFIKL0sgMzE+PgplbmRvYmoKNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
NjMgMCBSCi9LIDY1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjY3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2NiAw
IFIKL1BnIDIgMCBSCi9LIDMyPj4KZW5kb2JqCjY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDYzIDAgUgovSyA2NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNjggMCBSCi9QZyAyIDAgUgovSyAzMz4+CmVuZG9iago2OCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA2MyAwIFIKL0sgNjkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNDUgMCBSCi9LIFs2NCAwIFIgNjYgMCBSIDY4IDAgUl0+PgplbmRvYmoKNzIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDcxIDAgUgovUGcgMiAwIFIK
L0sgMzQ+PgplbmRvYmoKNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzAg
MCBSCi9LIDcyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3MyAwIFIK
L1BnIDIgMCBSCi9LIDM1Pj4KZW5kb2JqCjczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDcwIDAgUgovSyA3NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgNzUgMCBSCi9QZyAyIDAgUgovSyAzNj4+CmVuZG9iago3NSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCA3MCAwIFIKL0sgNzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VFIKL1AgNDUgMCBSCi9LIFs3MSAwIFIgNzMgMCBSIDc1IDAgUl0+PgplbmRvYmoKNzkgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDc4IDAgUgovUGcgMiAwIFIKL0sg
Mzc+PgplbmRvYmoKNzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzcgMCBS
Ci9QZyAyIDAgUgovSyBbNSA3OSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDM+Pl0+PgplbmRvYmoKNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUg
MCBSCi9LIDc4IDAgUj4+CmVuZG9iago4MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgODEgMCBSCi9QZyAyIDAgUgovSyAzOD4+CmVuZG9iago4MSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4MCAwIFIKL0sgODIgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDgzIDAgUgovUGcgMiAwIFIKL0sgMzk+PgplbmRvYmoKODMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODAgMCBSCi9LIDg0IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjg2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4NSAwIFIKL1BnIDIgMCBSCi9LIDQwPj4K
ZW5kb2JqCjg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDgwIDAgUgovSyA4
NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzgxIDAgUiA4MyAw
IFIgODUgMCBSXT4+CmVuZG9iago4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgODggMCBSCi9QZyAyIDAgUgovSyA0MT4+CmVuZG9iago4OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NyAwIFIKL0sgODkgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDkwIDAgUgovUGcgMiAwIFIKL0sgNDI+PgplbmRvYmoKOTAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDkxIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjkzIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5MiAwIFIKL1BnIDIgMCBSCi9LIDQzPj4KZW5k
b2JqCjkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDg3IDAgUgovSyA5MyAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzg4IDAgUiA5MCAwIFIg
OTIgMCBSXT4+CmVuZG9iago5NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgOTUgMCBSCi9QZyAyIDAgUgovSyA0ND4+CmVuZG9iago5NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA5NCAwIFIKL0sgOTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDk3IDAgUgovUGcgMiAwIFIKL0sgNDU+PgplbmRvYmoKOTcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTQgMCBSCi9LIDk4IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEwMCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTkgMCBSCi9QZyAyIDAgUgovSyA0Nj4+CmVuZG9i
ago5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5NCAwIFIKL0sgMTAwIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjk0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyBbOTUgMCBSIDk3IDAgUiA5
OSAwIFJdPj4KZW5kb2JqCjEwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTAyIDAgUgovUGcgMiAwIFIKL0sgNDc+PgplbmRvYmoKMTAyIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDEwMSAwIFIKL1BnIDIgMCBSCi9LIFs2IDEwMyAwIFJdCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAzOCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKMTAxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgovSyAxMDIgMCBSPj4KZW5kb2JqCjEw
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTA1IDAgUgovUGcg
MiAwIFIKL0sgNDg+PgplbmRvYmoKMTA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDEwNCAwIFIKL0sgMTA2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjEwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTA3IDAgUgovUGcgMiAwIFIKL0sgNDk+PgplbmRvYmoKMTA3IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDEwNCAwIFIKL0sgMTA4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjExMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTA5IDAgUgovUGcgMiAwIFIKL0sgNTA+PgplbmRvYmoKMTExIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDkgMCBSCi9QZyAyIDAg
UgovSyA1MT4+CmVuZG9iagoxMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDEwOSAwIFIKL1BnIDIgMCBSCi9LIDUyPj4KZW5kb2JqCjExMyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTA5IDAgUgovUGcgMiAwIFIKL0sgNTM+Pgpl
bmRvYmoKMTA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEwNCAwIFIKL0sg
WzExMCAwIFIgMTExIDAgUiAxMTIgMCBSIDExMyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RSCi9QIDQ1IDAgUgovSyBbMTA1IDAgUiAxMDcgMCBSIDEwOSAwIFJdPj4KZW5kb2JqCjExNiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE1IDAgUgovUGcgMiAw
IFIKL0sgNTQ+PgplbmRvYmoKMTE1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDExNCAwIFIKL0sgMTE2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
MzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjExOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTE3IDAgUgovUGcgMiAwIFIKL0sgNTU+PgplbmRvYmoKMTE3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDExNCAwIFIKL0sgMTE4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTE5IDAgUgovUGcgMiAwIFIKL0sgNTY+PgplbmRvYmoKMTE5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDExNCAwIFIKL0sgMTIwIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjExNCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sgWzExNSAwIFIgMTE3IDAgUiAxMTkgMCBS
XT4+CmVuZG9iagoxMjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDEyMiAwIFIKL1BnIDkgMCBSCi9LIDQ+PgplbmRvYmoKMTIyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDEyMSAwIFIKL0sgMTIzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTI0IDAgUgovUGcgOSAwIFIKL0sgNT4+CmVuZG9iagoxMjQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTIxIDAgUgovSyAxMjUgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjYgMCBSCi9QZyA5IDAgUgovSyA2Pj4KZW5k
b2JqCjEyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjEgMCBSCi9LIDEy
NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNDUgMCBSCi9LIFsxMjIgMCBSIDEy
NCAwIFIgMTI2IDAgUl0+PgplbmRvYmoKMTMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMjkgMCBSCi9QZyA5IDAgUgovSyA3Pj4KZW5kb2JqCjEyOSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEzMCAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDM4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzMSAwIFIKL1BnIDkgMCBSCi9LIDg+PgplbmRv
YmoKMTMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyOCAwIFIKL0sgMTMy
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzNCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTMzIDAgUgovUGcgOSAw
IFIKL0sgOT4+CmVuZG9iagoxMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MTI4IDAgUgovSyAxMzQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgov
SyBbMTI5IDAgUiAxMzEgMCBSIDEzMyAwIFJdPj4KZW5kb2JqCjEzNyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTM2IDAgUgovUGcgOSAwIFIKL0sgMTA+PgplbmRv
YmoKMTM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEzNSAwIFIKL1BnIDkg
MCBSCi9LIFswIDEzNyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDAz
OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+
PgplbmRvYmoKMTM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDQ1IDAgUgov
SyAxMzYgMCBSPj4KZW5kb2JqCjE0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMTM5IDAgUgovUGcgOSAwIFIKL0sgMTE+PgplbmRvYmoKMTM5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEzOCAwIFIKL0sgMTQwIDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwMzgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE0MiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQxIDAgUgovUGcgOSAwIFIKL0sgMTI+PgplbmRvYmoK
MTQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEzOCAwIFIKL0sgMTQyIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDApXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE0NCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQzIDAgUgovUGcgOSAwIFIK
L0sgMTM+PgplbmRvYmoKMTQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEz
OCAwIFIKL0sgMTQ0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjEzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA0NSAwIFIKL0sg
WzEzOSAwIFIgMTQxIDAgUiAxNDMgMCBSXT4+CmVuZG9iago0NSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9UYWJsZQovUCAyMCAwIFIKL1BnIDIgMCBSCi9LIFs0NiAwIFIgNTMgMCBSIDU2
IDAgUiA2MyAwIFIgNzAgMCBSIDc3IDAgUiA4MCAwIFIgODcgMCBSIDk0IDAgUiAxMDEgMCBSIDcg
MTA0IDAgUiAxMTQgMCBSIDEyMSAwIFIgMTI4IDAgUiAxMzUgMCBSIDw8L1R5cGUgL01DUgovUGcg
OSAwIFIKL01DSUQgMT4+IDEzOCAwIFJdPj4KZW5kb2JqCjE0NiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQ1IDAgUgovUGcgOSAwIFIKL0sgMTQ+PgplbmRvYmoK
MTQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgOSAwIFIK
L0sgWzIgMTQ2IDAgUl0+PgplbmRvYmoKMTQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxNDcgMCBSCi9QZyA5IDAgUgovSyAxNT4+CmVuZG9iagoxNDcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMTQ4IDAgUj4+CmVuZG9iagox
NTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0OSAwIFIKL1Bn
IDkgMCBSCi9LIDE2Pj4KZW5kb2JqCjE0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMjAgMCBSCi9LIDE1MCAwIFI+PgplbmRvYmoKMTUxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDE3Pj4KZW5k
b2JqCjE1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBS
Ci9QZyA5IDAgUgovSyAxOD4+CmVuZG9iagoxNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDE1MyAwIFIKL1BnIDkgMCBSCi9LIDE5Pj4KZW5kb2JqCjE1MyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9LIDE1NCAwIFI+
PgplbmRvYmoKMTU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
MCAwIFIKL1BnIDkgMCBSCi9LIDIwPj4KZW5kb2JqCjE1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAyMT4+CmVuZG9iagoxNTgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1NyAwIFIKL1BnIDkg
MCBSCi9LIDIyPj4KZW5kb2JqCjE1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjAgMCBSCi9LIDE1OCAwIFI+PgplbmRvYmoKMTU5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDIzPj4KZW5kb2Jq
CjE2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9Q
ZyA5IDAgUgovSyAyND4+CmVuZG9iagoxNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDE2MSAwIFIKL1BnIDkgMCBSCi9LIDI1Pj4KZW5kb2JqCjE2MSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9LIDE2MiAwIFI+Pgpl
bmRvYmoKMTYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAw
IFIKL1BnIDkgMCBSCi9LIDI2Pj4KZW5kb2JqCjE2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyAyNz4+CmVuZG9iagoxNjYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE2NSAwIFIKL1BnIDkgMCBS
Ci9LIDI4Pj4KZW5kb2JqCjE2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjAgMCBSCi9LIDE2NiAwIFI+PgplbmRvYmoKMTY3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMCAwIFIKL1BnIDkgMCBSCi9LIDI5Pj4KZW5kb2JqCjE2
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAgMCBSCi9QZyA5
IDAgUgovSyAzMD4+CmVuZG9iagoxNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJs
Ci9QIDE3MCAwIFIKL1BnIDkgMCBSCi9LIDMxPj4KZW5kb2JqCjE3MiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcwIDAgUgovUGcgOSAwIFIKL0sgMzI+PgplbmRv
YmoKMTczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzAgMCBS
Ci9QZyA5IDAgUgovSyAzMz4+CmVuZG9iagoxNzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTEkKL1AgMTY5IDAgUgovSyBbMTcxIDAgUiAxNzIgMCBSIDE3MyAwIFJdPj4KZW5kb2JqCjE3
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTc0IDAgUgovUGcgOSAwIFIK
L0sgMzQ+PgplbmRvYmoKMTc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxNzQgMCBSCi9QZyA5IDAgUgovSyAzNT4+CmVuZG9iagoxNzcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3NCAwIFIKL1BnIDkgMCBSCi9LIDM2Pj4KZW5k
b2JqCjE3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxNjkgMCBSCi9LIFsx
NzUgMCBSIDE3NiAwIFIgMTc3IDAgUl0+PgplbmRvYmoKMTc5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0xibAovUCAxNzggMCBSCi9QZyA5IDAgUgovSyAzNz4+CmVuZG9iagoxODAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3OCAwIFIKL1BnIDkgMCBS
Ci9LIDM4Pj4KZW5kb2JqCjE4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTc4IDAgUgovUGcgOSAwIFIKL0sgMzk+PgplbmRvYmoKMTc4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE2OSAwIFIKL0sgWzE3OSAwIFIgMTgwIDAgUiAxODEgMCBS
XT4+CmVuZG9iagoxODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE4MiAw
IFIKL1BnIDkgMCBSCi9LIDQwPj4KZW5kb2JqCjE4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTgyIDAgUgovUGcgOSAwIFIKL0sgNDE+PgplbmRvYmoKMTg1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODIgMCBSCi9QZyA5IDAg
UgovSyA0Mj4+CmVuZG9iagoxODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1Ag
MTY5IDAgUgovSyBbMTgzIDAgUiAxODQgMCBSIDE4NSAwIFJdPj4KZW5kb2JqCjE2OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDIwIDAgUgovSyBbMTcwIDAgUiAxNzQgMCBSIDE3
OCAwIFIgMTgyIDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rpc2M+Pl0+Pgpl
bmRvYmoKMTg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODYg
MCBSCi9QZyA5IDAgUgovSyA0Mz4+CmVuZG9iagoxODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvSDIKL1AgMjAgMCBSCi9QZyA5IDAgUgovSyBbMyAxODcgMCBSXT4+CmVuZG9iagoxOTAg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE4OSAwIFIKL1BnIDkgMCBSCi9L
IDQ0Pj4KZW5kb2JqCjE5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTg5IDAgUgovUGcgOSAwIFIKL0sgNDU+PgplbmRvYmoKMTkyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODkgMCBSCi9QZyA5IDAgUgovSyA0Nj4+CmVuZG9i
agoxODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTg4IDAgUgovSyBbMTkw
IDAgUiAxOTEgMCBSIDE5MiAwIFJdPj4KZW5kb2JqCjE5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MYmwKL1AgMTkzIDAgUgovUGcgOSAwIFIKL0sgNDc+PgplbmRvYmoKMTk1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTMgMCBSCi9QZyA5IDAgUgov
SyA0OD4+CmVuZG9iagoxOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDE5MyAwIFIKL1BnIDkgMCBSCi9LIDQ5Pj4KZW5kb2JqCjE5MyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9MSQovUCAxODggMCBSCi9LIFsxOTQgMCBSIDE5NSAwIFIgMTk2IDAgUl0+
PgplbmRvYmoKMTk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxOTcgMCBS
Ci9QZyA5IDAgUgovSyA1MD4+CmVuZG9iagoxOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDE5NyAwIFIKL1BnIDkgMCBSCi9LIDUxPj4KZW5kb2JqCjIwMCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTk3IDAgUgovUGcgOSAwIFIK
L0sgNTI+PgplbmRvYmoKMTk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE4
OCAwIFIKL0sgWzE5OCAwIFIgMTk5IDAgUiAyMDAgMCBSXT4+CmVuZG9iagoyMDIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDIwMSAwIFIKL1BnIDkgMCBSCi9LIDUzPj4KZW5k
b2JqCjIwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAxIDAg
UgovUGcgOSAwIFIKL0sgNTQ+PgplbmRvYmoKMjA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyMDEgMCBSCi9QZyA5IDAgUgovSyA1NT4+CmVuZG9iagoyMDEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTg4IDAgUgovSyBbMjAyIDAgUiAyMDMg
MCBSIDIwNCAwIFJdPj4KZW5kb2JqCjIwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9M
YmwKL1AgMjA1IDAgUgovUGcgOSAwIFIKL0sgNTY+PgplbmRvYmoKMjA3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDUgMCBSCi9QZyA5IDAgUgovSyA1Nz4+CmVu
ZG9iagoyMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwNSAw
IFIKL1BnIDkgMCBSCi9LIDU4Pj4KZW5kb2JqCjIwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9MSQovUCAxODggMCBSCi9LIFsyMDYgMCBSIDIwNyAwIFIgMjA4IDAgUl0+PgplbmRvYmoK
MTg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1AgMjAgMCBSCi9LIFsxODkgMCBS
IDE5MyAwIFIgMTk3IDAgUiAyMDEgMCBSIDIwNSAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVt
YmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjIxMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjA5IDAgUgovUGcgMTMgMCBSCi9LIDE1Pj4KZW5kb2JqCjIwOSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMCAwIFIKL1BnIDEzIDAgUgovSyBbMCAy
MTAgMCBSXT4+CmVuZG9iagoyMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDIxMSAwIFIKL1BnIDEzIDAgUgovSyAxNj4+CmVuZG9iagoyMTEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMjEyIDAgUj4+CmVuZG9iagoyMTQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIxMyAwIFIKL1BnIDEzIDAgUgov
SyAxNz4+CmVuZG9iagoyMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIxNSAwIFIKL1BnIDEzIDAgUgovSyAxOD4+CmVuZG9iagoyMTcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxNSAwIFIKL1BnIDEzIDAgUgovSyAxOT4+CmVu
ZG9iagoyMTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlvbgovUCAyMTMgMCBS
Ci9LIFsyMTYgMCBSIDIxNyAwIFJdPj4KZW5kb2JqCjIxMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9GaWd1cmUKL1AgMjAgMCBSCi9LIFsyMTQgMCBSIDIxNSAwIFJdPj4KZW5kb2JqCjIx
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjE4IDAgUgovUGcgMTMg
MCBSCi9LIDIwPj4KZW5kb2JqCjIyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjIwIDAgUgovUGcgMTMgMCBSCi9LIDIxPj4KZW5kb2JqCjIyMiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIwIDAgUgovUGcgMTMgMCBSCi9LIDIy
Pj4KZW5kb2JqCjIyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDIx
OCAwIFIKL0sgWzIyMSAwIFIgMjIyIDAgUl0+PgplbmRvYmoKMjE4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyMCAwIFIKL0sgWzIxOSAwIFIgMjIwIDAgUl0+PgplbmRv
YmoKMjI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyMjMgMCBSCi9Q
ZyAxMyAwIFIKL0sgMjM+PgplbmRvYmoKMjI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyMjUgMCBSCi9QZyAxMyAwIFIKL0sgMjQ+PgplbmRvYmoKMjI3IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjUgMCBSCi9QZyAxMyAwIFIK
L0sgMjU+PgplbmRvYmoKMjI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0NhcHRpb24K
L1AgMjIzIDAgUgovSyBbMjI2IDAgUiAyMjcgMCBSXT4+CmVuZG9iagoyMjMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIwIDAgUgovSyBbMjI0IDAgUiAyMjUgMCBSXT4+
CmVuZG9iagoyMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIy
OCAwIFIKL1BnIDEzIDAgUgovSyAyNj4+CmVuZG9iagoyMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgMjI5IDAgUj4+CmVuZG9iagoyMzEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzMCAwIFIKL1BnIDEzIDAgUgovSyAyNz4+
CmVuZG9iagoyMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjAgMCBSCi9Q
ZyAxMyAwIFIKL0sgWzEgMjMxIDAgUl0+PgplbmRvYmoKMjMzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzIgMCBSCi9QZyAxMyAwIFIKL0sgMjg+PgplbmRvYmoK
MjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjAgMCBSCi9LIDIzMyAwIFI+
PgplbmRvYmoKMjM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
MzYgMCBSCi9QZyAxMyAwIFIKL0sgMjk+PgplbmRvYmoKMjM2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbMiAyMzcgMCBSXQovQSBbPDwv
TyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4MSk+PgplbmRvYmoKMjM5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzggMCBSCi9QZyAxMyAwIFIK
L0sgMzA+PgplbmRvYmoKMjM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIz
NSAwIFIKL1BnIDEzIDAgUgovSyBbMyAyMzkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9D
b2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XQovSUQgKG5vZGUwMDAwMDI4Myk+PgplbmRvYmoKMjQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyNDAgMCBSCi9QZyAxMyAwIFIKL0sgMzE+PgplbmRvYmoKMjQw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgov
SyBbNCAyNDEgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4
NSk+PgplbmRvYmoKMjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNDIgMCBSCi9QZyAxMyAwIFIKL0sgMzI+PgplbmRvYmoKMjQyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbNSAyNDMgMCBSXQovQSBb
PDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI4Nyk+PgplbmRvYmoKMjQ1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDQgMCBSCi9QZyAxMyAw
IFIKL0sgMzM+PgplbmRvYmoKMjQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9Q
IDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbNiAyNDUgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3Bl
IC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XQovSUQgKG5vZGUwMDAwMDI4OSk+PgplbmRvYmoKMjQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDYgMCBSCi9QZyAxMyAwIFIKL0sgMzQ+PgplbmRvYmoK
MjQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAg
UgovSyBbNyAyNDcgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAw
MDI5MSk+PgplbmRvYmoKMjQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyNDggMCBSCi9QZyAxMyAwIFIKL0sgMzU+PgplbmRvYmoKMjQ4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbOCAyNDkgMCBSXQov
QSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDI5Myk+PgplbmRvYmoKMjUx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTAgMCBSCi9QZyAx
MyAwIFIKL0sgMzY+PgplbmRvYmoKMjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RI
Ci9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyBbOSAyNTEgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Nj
b3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XQovSUQgKG5vZGUwMDAwMDI5NSk+PgplbmRvYmoKMjUzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTIgMCBSCi9QZyAxMyAwIFIKL0sgMzc+PgplbmRv
YmoKMjUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDIzNSAwIFIKL1BnIDEz
IDAgUgovSyBbMTAgMjUzIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2Rl
MDAwMDAyOTcpPj4KZW5kb2JqCjI1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjU0IDAgUgovUGcgMTMgMCBSCi9LIDM4Pj4KZW5kb2JqCjI1NCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyMzUgMCBSCi9QZyAxMyAwIFIKL0sgWzExIDI1NSAw
IFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjk5KT4+CmVuZG9i
agoyNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1NiAwIFIK
L1BnIDEzIDAgUgovSyAzOT4+CmVuZG9iagoyNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEgKL1AgMjM1IDAgUgovUGcgMTMgMCBSCi9LIFsxMiAyNTcgMCBSXQovQSBbPDwvTyAvVGFi
bGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDMwMSk+PgplbmRvYmoKMjM1IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIzNCAwIFIKL0sgWzIzNiAwIFIgMjM4IDAgUiAyNDAg
MCBSIDI0MiAwIFIgMjQ0IDAgUiAyNDYgMCBSIDI0OCAwIFIgMjUwIDAgUiAyNTIgMCBSIDI1NCAw
IFIgMjU2IDAgUl0+PgplbmRvYmoKMjYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyNTkgMCBSCi9QZyAxMyAwIFIKL0sgNDA+PgplbmRvYmoKMjU5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI1OCAwIFIKL0sgMjYwIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2MiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjYxIDAgUgovUGcgMTMgMCBSCi9LIDQxPj4KZW5k
b2JqCjI2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTggMCBSCi9LIDI2
MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgzKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNjQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2MyAwIFIKL1BnIDEz
IDAgUgovSyA0Mj4+CmVuZG9iagoyNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMjU4IDAgUgovSyAyNjQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI4NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMjY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNjUgMCBSCi9QZyAxMyAwIFIKL0sgNDM+PgplbmRvYmoKMjY1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDI1OCAwIFIKL0sgMjY2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyODcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjY3IDAgUgovUGcgMTMgMCBSCi9LIDQ0Pj4KZW5kb2JqCjI2NyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTggMCBSCi9LIDI2OCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg5KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2OSAwIFIKL1BnIDEzIDAgUgovSyA0
NT4+CmVuZG9iagoyNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU4IDAg
UgovSyAyNzAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5MSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMjcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzEgMCBS
Ci9QZyAxMyAwIFIKL0sgNDY+PgplbmRvYmoKMjcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI1OCAwIFIKL0sgMjcyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyOTMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjI3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjczIDAgUgovUGcgMTMgMCBSCi9LIDQ3Pj4KZW5kb2JqCjI3MyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNTggMCBSCi9LIDI3NCAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3NSAwIFIKL1BnIDEzIDAgUgovSyA0OD4+CmVuZG9i
agoyNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjU4IDAgUgovSyAyNzYg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5NyldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzcgMCBSCi9QZyAxMyAw
IFIKL0sgNDk+PgplbmRvYmoKMjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDI1OCAwIFIKL0sgMjc4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAy
OTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjI4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
Mjc5IDAgUgovUGcgMTMgMCBSCi9LIDUwPj4KZW5kb2JqCjI3OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyNTggMCBSCi9LIDI4MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMzAxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgMjM0IDAgUgovSyBbMjU5IDAgUiAyNjEgMCBSIDI2MyAwIFIgMjY1IDAgUiAyNjcg
MCBSIDI2OSAwIFIgMjcxIDAgUiAyNzMgMCBSIDI3NSAwIFIgMjc3IDAgUiAyNzkgMCBSXT4+CmVu
ZG9iagoyODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4MiAw
IFIKL1BnIDEzIDAgUgovSyA1MT4+CmVuZG9iagoyODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMjgxIDAgUgovSyAyODMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI4MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMjg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyODQgMCBSCi9QZyAxMyAwIFIKL0sgNTI+PgplbmRvYmoKMjg0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4MSAwIFIKL0sgMjg1IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4NyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjg2IDAgUgovUGcgMTMgMCBSCi9LIDUzPj4KZW5k
b2JqCjI4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODEgMCBSCi9LIDI4
NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg1KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4OCAwIFIKL1BnIDEz
IDAgUgovSyA1ND4+CmVuZG9iagoyODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMjgxIDAgUgovSyAyODkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI4NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMjkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyOTAgMCBSCi9QZyAxMyAwIFIKL0sgNTU+PgplbmRvYmoKMjkwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDI4MSAwIFIKL0sgMjkxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyODkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjkyIDAgUgovUGcgMTMgMCBSCi9LIDU2Pj4KZW5kb2JqCjI5MiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODEgMCBSCi9LIDI5MyAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkxKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5NCAwIFIKL1BnIDEzIDAgUgovSyA1
Nz4+CmVuZG9iagoyOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgxIDAg
UgovSyAyOTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5MyldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTYgMCBS
Ci9QZyAxMyAwIFIKL0sgNTg+PgplbmRvYmoKMjk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDI4MSAwIFIKL0sgMjk3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyOTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjI5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMjk4IDAgUgovUGcgMTMgMCBSCi9LIDU5Pj4KZW5kb2JqCjI5OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODEgMCBSCi9LIDI5OSAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDEgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwMCAwIFIKL1BnIDEzIDAgUgovSyA2MD4+CmVuZG9i
agozMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjgxIDAgUgovSyAzMDEg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5OSldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzAzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDIgMCBSCi9QZyAxMyAw
IFIKL0sgNjE+PgplbmRvYmoKMzAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDI4MSAwIFIKL0sgMzAzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAz
MDEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjI4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyMzQgMCBS
Ci9LIFsyODIgMCBSIDI4NCAwIFIgMjg2IDAgUiAyODggMCBSIDI5MCAwIFIgMjkyIDAgUiAyOTQg
MCBSIDI5NiAwIFIgMjk4IDAgUiAzMDAgMCBSIDMwMiAwIFJdPj4KZW5kb2JqCjMwNiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA1IDAgUgovUGcgMTMgMCBSCi9L
IDYyPj4KZW5kb2JqCjMwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDQg
MCBSCi9LIDMwNiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgxKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwNyAw
IFIKL1BnIDEzIDAgUgovSyA2Mz4+CmVuZG9iagozMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzA0IDAgUgovSyAzMDggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI4MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMDkgMCBSCi9QZyAxMyAwIFIKL0sgNjQ+PgplbmRvYmoKMzA5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwNCAwIFIKL0sgMzEwIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxMiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzExIDAgUgovUGcgMTMgMCBSCi9LIDY1Pj4KZW5k
b2JqCjMxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDQgMCBSCi9LIDMx
MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg3KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxMyAwIFIKL1BnIDEz
IDAgUgovSyA2Nj4+CmVuZG9iagozMTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzA0IDAgUgovSyAzMTQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI4OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMTUgMCBSCi9QZyAxMyAwIFIKL0sgNjc+PgplbmRvYmoKMzE1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDMwNCAwIFIKL0sgMzE2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyOTEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzE3IDAgUgovUGcgMTMgMCBSCi9LIDY4Pj4KZW5kb2JqCjMxNyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDQgMCBSCi9LIDMxOCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkzKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxOSAwIFIKL1BnIDEzIDAgUgovSyA2
OT4+CmVuZG9iagozMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzA0IDAg
UgovSyAzMjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5NSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjEgMCBS
Ci9QZyAxMyAwIFIKL0sgNzA+PgplbmRvYmoKMzIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDMwNCAwIFIKL0sgMzIyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyOTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjMyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzIzIDAgUgovUGcgMTMgMCBSCi9LIDcxPj4KZW5kb2JqCjMyMyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDQgMCBSCi9LIDMyNCAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNSAwIFIKL1BnIDEzIDAgUgovSyA3Mj4+CmVuZG9i
agozMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzA0IDAgUgovSyAzMjYg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwMSldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzA0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIzNCAwIFIKL0sgWzMwNSAwIFIgMzA3
IDAgUiAzMDkgMCBSIDMxMSAwIFIgMzEzIDAgUiAzMTUgMCBSIDMxNyAwIFIgMzE5IDAgUiAzMjEg
MCBSIDMyMyAwIFIgMzI1IDAgUl0+PgplbmRvYmoKMzI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMjggMCBSCi9QZyAxMyAwIFIKL0sgNzM+PgplbmRvYmoKMzI4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzI5IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODEpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzMSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzMwIDAgUgovUGcgMTMgMCBSCi9L
IDc0Pj4KZW5kb2JqCjMzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjcg
MCBSCi9LIDMzMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjgzKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzMiAw
IFIKL1BnIDEzIDAgUgovSyA3NT4+CmVuZG9iagozMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzI3IDAgUgovSyAzMzMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI4NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMzQgMCBSCi9QZyAxMyAwIFIKL0sgNzY+PgplbmRvYmoKMzM0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzM1IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMzNyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzM2IDAgUgovUGcgMTMgMCBSCi9LIDc3Pj4KZW5k
b2JqCjMzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjcgMCBSCi9LIDMz
NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg5KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMzkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzOCAwIFIKL1BnIDEz
IDAgUgovSyA3OD4+CmVuZG9iagozMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzI3IDAgUgovSyAzMzkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI5MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzNDAgMCBSCi9QZyAxMyAwIFIKL0sgNzk+PgplbmRvYmoKMzQwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDMyNyAwIFIKL0sgMzQxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyOTMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzQyIDAgUgovUGcgMTMgMCBSCi9LIDgwPj4KZW5kb2JqCjM0MiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjcgMCBSCi9LIDM0MyAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk1KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNDUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0NCAwIFIKL1BnIDEzIDAgUgovSyA4
MT4+CmVuZG9iagozNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzI3IDAg
UgovSyAzNDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5NyldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDYgMCBS
Ci9QZyAxMyAwIFIKL0sgODI+PgplbmRvYmoKMzQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDMyNyAwIFIKL0sgMzQ3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAyOTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjM0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzQ4IDAgUgovUGcgMTMgMCBSCi9LIDgzPj4KZW5kb2JqCjM0OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMjcgMCBSCi9LIDM0OSAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzAxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVFIKL1AgMjM0IDAgUgovSyBbMzI4IDAgUiAzMzAgMCBSIDMzMiAwIFIgMzM0
IDAgUiAzMzYgMCBSIDMzOCAwIFIgMzQwIDAgUiAzNDIgMCBSIDM0NCAwIFIgMzQ2IDAgUiAzNDgg
MCBSXT4+CmVuZG9iagozNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM1MSAwIFIKL1BnIDEzIDAgUgovSyA4ND4+CmVuZG9iagozNTEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzUwIDAgUgovSyAzNTIgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDI4MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNTMgMCBSCi9QZyAxMyAwIFIKL0sgODU+PgplbmRvYmoKMzUz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIKL0sgMzU0IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODMpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM1NiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU1IDAgUgovUGcgMTMgMCBSCi9L
IDg2Pj4KZW5kb2JqCjM1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNTAg
MCBSCi9LIDM1NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg1KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1NyAw
IFIKL1BnIDEzIDAgUgovSyA4Nz4+CmVuZG9iagozNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzUwIDAgUgovSyAzNTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI4NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNTkgMCBSCi9QZyAxMyAwIFIKL0sgODg+PgplbmRvYmoKMzU5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIKL0sgMzYwIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM2MiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzYxIDAgUgovUGcgMTMgMCBSCi9LIDg5Pj4KZW5k
b2JqCjM2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNTAgMCBSCi9LIDM2
MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkxKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNjQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MyAwIFIKL1BnIDEz
IDAgUgovSyA5MD4+CmVuZG9iagozNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzUwIDAgUgovSyAzNjQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDI5MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzNjUgMCBSCi9QZyAxMyAwIFIKL0sgOTE+PgplbmRvYmoKMzY1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDM1MCAwIFIKL0sgMzY2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAyOTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzY3IDAgUgovUGcgMTMgMCBSCi9LIDkyPj4KZW5kb2JqCjM2NyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNTAgMCBSCi9LIDM2OCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozNzAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2OSAwIFIKL1BnIDEzIDAgUgovSyA5
Mz4+CmVuZG9iagozNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzUwIDAg
UgovSyAzNzAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDI5OSldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzEgMCBS
Ci9QZyAxMyAwIFIKL0sgOTQ+PgplbmRvYmoKMzcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDM1MCAwIFIKL0sgMzcyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAzMDEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjM1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgov
UCAyMzQgMCBSCi9LIFszNTEgMCBSIDM1MyAwIFIgMzU1IDAgUiAzNTcgMCBSIDM1OSAwIFIgMzYx
IDAgUiAzNjMgMCBSIDM2NSAwIFIgMzY3IDAgUiAzNjkgMCBSIDM3MSAwIFJdPj4KZW5kb2JqCjM3
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzc0IDAgUgovUGcg
MTMgMCBSCi9LIDk1Pj4KZW5kb2JqCjM3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzNzMgMCBSCi9LIDM3NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMjgxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM3NiAwIFIKL1BnIDEzIDAgUgovSyA5Nj4+CmVuZG9iagozNzYgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzczIDAgUgovSyAzNzcgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDI4MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNzggMCBSCi9QZyAxMyAwIFIKL0sgOTc+PgplbmRvYmoKMzc4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sgMzc5IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyODUpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM4MSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzgwIDAgUgovUGcgMTMgMCBSCi9L
IDk4Pj4KZW5kb2JqCjM4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzMg
MCBSCi9LIDM4MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjg3KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4MiAw
IFIKL1BnIDEzIDAgUgovSyA5OT4+CmVuZG9iagozODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzczIDAgUgovSyAzODMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI4OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMzg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzODQgMCBSCi9QZyAxMyAwIFIKL0sgMTAwPj4KZW5kb2JqCjM4NCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzMgMCBSCi9LIDM4NSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjkxKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozODcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4NiAwIFIKL1BnIDEzIDAgUgovSyAxMDE+Pgpl
bmRvYmoKMzg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sg
Mzg3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTMpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM4
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzg4IDAgUgovUGcg
MTMgMCBSCi9LIDEwMj4+CmVuZG9iagozODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMzczIDAgUgovSyAzODkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDI5NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMzkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzOTAgMCBSCi9QZyAxMyAwIFIKL0sgMTAzPj4KZW5kb2JqCjM5MCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzMgMCBSCi9LIDM5MSAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5MiAwIFIKL1BnIDEzIDAgUgovSyAxMDQ+PgplbmRvYmoK
MzkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MyAwIFIKL0sgMzkzIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTkpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM5NSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzk0IDAgUgovUGcgMTMgMCBS
Ci9LIDEwNT4+CmVuZG9iagozOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MzczIDAgUgovSyAzOTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMw
MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMzczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDIzNCAwIFIK
L0sgWzM3NCAwIFIgMzc2IDAgUiAzNzggMCBSIDM4MCAwIFIgMzgyIDAgUiAzODQgMCBSIDM4NiAw
IFIgMzg4IDAgUiAzOTAgMCBSIDM5MiAwIFIgMzk0IDAgUl0+PgplbmRvYmoKMjM0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDIwIDAgUgovUGcgMTMgMCBSCi9LIFsyMzUg
MCBSIDEzIDI1OCAwIFIgMjgxIDAgUiAzMDQgMCBSIDMyNyAwIFIgMzUwIDAgUiAzNzMgMCBSXT4+
CmVuZG9iagozOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5
NiAwIFIKL1BnIDEzIDAgUgovSyAxMDY+PgplbmRvYmoKMzk2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0gyCi9QIDIwIDAgUgovUGcgMTMgMCBSCi9LIFsxNCAzOTcgMCBSXT4+CmVuZG9i
agozOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5OCAwIFIK
L1BnIDEzIDAgUgovSyAxMDc+PgplbmRvYmoKMzk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1AKL1AgMjAgMCBSCi9LIDM5OSAwIFI+PgplbmRvYmoKNDAxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MDAgMCBSCi9QZyAxMyAwIFIKL0sgMTA4Pj4KZW5k
b2JqCjQwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDAwIDAg
UgovUGcgMTMgMCBSCi9LIDEwOT4+CmVuZG9iago0MDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvUAovUCAyMCAwIFIKL0sgWzQwMSAwIFIgNDAyIDAgUl0+PgplbmRvYmoKNDA0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MDMgMCBSCi9QZyAxMyAwIFIK
L0sgMTEwPj4KZW5kb2JqCjQwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIw
IDAgUgovSyA0MDQgMCBSPj4KZW5kb2JqCjQwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNDA1IDAgUgovUGcgMTMgMCBSCi9LIDExMT4+CmVuZG9iago0MDUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMCAwIFIKL0sgNDA2IDAgUj4+CmVuZG9i
agoyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Eb2N1bWVudAovTGFuZyAoZW4pCi9Q
IDE5IDAgUgovSyBbMjEgMCBSIDIzIDAgUiAyNSAwIFIgMjcgMCBSIDQwIDAgUiA0MiAwIFIgNDMg
MCBSIDQ1IDAgUiAxNDUgMCBSIDE0NyAwIFIgMTQ5IDAgUiAxNTEgMCBSIDE1MiAwIFIgMTUzIDAg
UiAxNTUgMCBSIDE1NiAwIFIgMTU3IDAgUiAxNTkgMCBSIDE2MCAwIFIgMTYxIDAgUiAxNjMgMCBS
IDE2NCAwIFIgMTY1IDAgUiAxNjcgMCBSIDE2OCAwIFIgMTY5IDAgUiAxODYgMCBSIDE4OCAwIFIg
MjA5IDAgUiAyMTEgMCBSIDIxMyAwIFIgMjE4IDAgUiAyMjMgMCBSIDIyOCAwIFIgMjMwIDAgUiAy
MzIgMCBSIDIzNCAwIFIgMzk2IDAgUiAzOTggMCBSIDQwMCAwIFIgNDAzIDAgUiA0MDUgMCBSXT4+
CmVuZG9iago0MDcgMCBvYmoKWzQzIDAgUiA0NyAwIFIgNDkgMCBSIDUxIDAgUiA1NCAwIFIgNzgg
MCBSIDEwMiAwIFIgNDUgMCBSIDIyIDAgUiAyNCAwIFIgMjYgMCBSIDI5IDAgUiAzMCAwIFIgMzEg
MCBSIDMzIDAgUiAzNCAwIFIgMzUgMCBSIDM2IDAgUiAzNyAwIFIgMzggMCBSIDM5IDAgUiA0MSAw
IFIgNDIgMCBSIDQ0IDAgUiA0OCAwIFIgNTAgMCBSIDUyIDAgUiA1NSAwIFIgNTggMCBSIDYwIDAg
UiA2MiAwIFIgNjUgMCBSIDY3IDAgUiA2OSAwIFIgNzIgMCBSIDc0IDAgUiA3NiAwIFIgNzkgMCBS
IDgyIDAgUiA4NCAwIFIgODYgMCBSIDg5IDAgUiA5MSAwIFIgOTMgMCBSIDk2IDAgUiA5OCAwIFIg
MTAwIDAgUiAxMDMgMCBSIDEwNiAwIFIgMTA4IDAgUiAxMTAgMCBSIDExMSAwIFIgMTEyIDAgUiAx
MTMgMCBSIDExNiAwIFIgMTE4IDAgUiAxMjAgMCBSXQplbmRvYmoKNDA4IDAgb2JqClsxMzYgMCBS
IDQ1IDAgUiAxNDUgMCBSIDE4NiAwIFIgMTIzIDAgUiAxMjUgMCBSIDEyNyAwIFIgMTMwIDAgUiAx
MzIgMCBSIDEzNCAwIFIgMTM3IDAgUiAxNDAgMCBSIDE0MiAwIFIgMTQ0IDAgUiAxNDYgMCBSIDE0
OCAwIFIgMTUwIDAgUiAxNTEgMCBSIDE1MiAwIFIgMTU0IDAgUiAxNTUgMCBSIDE1NiAwIFIgMTU4
IDAgUiAxNTkgMCBSIDE2MCAwIFIgMTYyIDAgUiAxNjMgMCBSIDE2NCAwIFIgMTY2IDAgUiAxNjcg
MCBSIDE2OCAwIFIgMTcxIDAgUiAxNzIgMCBSIDE3MyAwIFIgMTc1IDAgUiAxNzYgMCBSIDE3NyAw
IFIgMTc5IDAgUiAxODAgMCBSIDE4MSAwIFIgMTgzIDAgUiAxODQgMCBSIDE4NSAwIFIgMTg3IDAg
UiAxOTAgMCBSIDE5MSAwIFIgMTkyIDAgUiAxOTQgMCBSIDE5NSAwIFIgMTk2IDAgUiAxOTggMCBS
IDE5OSAwIFIgMjAwIDAgUiAyMDIgMCBSIDIwMyAwIFIgMjA0IDAgUiAyMDYgMCBSIDIwNyAwIFIg
MjA4IDAgUl0KZW5kb2JqCjQwOSAwIG9iagpbMjA5IDAgUiAyMzAgMCBSIDIzNiAwIFIgMjM4IDAg
UiAyNDAgMCBSIDI0MiAwIFIgMjQ0IDAgUiAyNDYgMCBSIDI0OCAwIFIgMjUwIDAgUiAyNTIgMCBS
IDI1NCAwIFIgMjU2IDAgUiAyMzQgMCBSIDM5NiAwIFIgMjEwIDAgUiAyMTIgMCBSIDIxNCAwIFIg
MjE2IDAgUiAyMTcgMCBSIDIxOSAwIFIgMjIxIDAgUiAyMjIgMCBSIDIyNCAwIFIgMjI2IDAgUiAy
MjcgMCBSIDIyOSAwIFIgMjMxIDAgUiAyMzMgMCBSIDIzNyAwIFIgMjM5IDAgUiAyNDEgMCBSIDI0
MyAwIFIgMjQ1IDAgUiAyNDcgMCBSIDI0OSAwIFIgMjUxIDAgUiAyNTMgMCBSIDI1NSAwIFIgMjU3
IDAgUiAyNjAgMCBSIDI2MiAwIFIgMjY0IDAgUiAyNjYgMCBSIDI2OCAwIFIgMjcwIDAgUiAyNzIg
MCBSIDI3NCAwIFIgMjc2IDAgUiAyNzggMCBSIDI4MCAwIFIgMjgzIDAgUiAyODUgMCBSIDI4NyAw
IFIgMjg5IDAgUiAyOTEgMCBSIDI5MyAwIFIgMjk1IDAgUiAyOTcgMCBSIDI5OSAwIFIgMzAxIDAg
UiAzMDMgMCBSIDMwNiAwIFIgMzA4IDAgUiAzMTAgMCBSIDMxMiAwIFIgMzE0IDAgUiAzMTYgMCBS
IDMxOCAwIFIgMzIwIDAgUiAzMjIgMCBSIDMyNCAwIFIgMzI2IDAgUiAzMjkgMCBSIDMzMSAwIFIg
MzMzIDAgUiAzMzUgMCBSIDMzNyAwIFIgMzM5IDAgUiAzNDEgMCBSIDM0MyAwIFIgMzQ1IDAgUiAz
NDcgMCBSIDM0OSAwIFIgMzUyIDAgUiAzNTQgMCBSIDM1NiAwIFIgMzU4IDAgUiAzNjAgMCBSIDM2
MiAwIFIgMzY0IDAgUiAzNjYgMCBSIDM2OCAwIFIgMzcwIDAgUiAzNzIgMCBSIDM3NSAwIFIgMzc3
IDAgUiAzNzkgMCBSIDM4MSAwIFIgMzgzIDAgUiAzODUgMCBSIDM4NyAwIFIgMzg5IDAgUiAzOTEg
MCBSIDM5MyAwIFIgMzk1IDAgUiAzOTcgMCBSIDM5OSAwIFIgNDAxIDAgUiA0MDIgMCBSIDQwNCAw
IFIgNDA2IDAgUl0KZW5kb2JqCjQxMCAwIG9iago8PC9UeXBlIC9QYXJlbnRUcmVlCi9OdW1zIFsw
IDQwNyAwIFIgMSA0MDggMCBSIDIgNDA5IDAgUl0+PgplbmRvYmoKNDExIDAgb2JqCjw8L0xpbWl0
cyBbKG5vZGUwMDAwMDAzOCkgKG5vZGUwMDAwMDMwMSldCi9OYW1lcyBbKG5vZGUwMDAwMDAzOCkg
NDcgMCBSIChub2RlMDAwMDAwNDApIDQ5IDAgUiAobm9kZTAwMDAwMDQyKSA1MSAwIFIgKG5vZGUw
MDAwMDI4MSkgMjM2IDAgUiAobm9kZTAwMDAwMjgzKSAyMzggMCBSIChub2RlMDAwMDAyODUpIDI0
MCAwIFIgKG5vZGUwMDAwMDI4NykgMjQyIDAgUiAobm9kZTAwMDAwMjg5KSAyNDQgMCBSIChub2Rl
MDAwMDAyOTEpIDI0NiAwIFIgKG5vZGUwMDAwMDI5MykgMjQ4IDAgUiAobm9kZTAwMDAwMjk1KSAy
NTAgMCBSIChub2RlMDAwMDAyOTcpIDI1MiAwIFIgKG5vZGUwMDAwMDI5OSkgMjU0IDAgUiAobm9k
ZTAwMDAwMzAxKSAyNTYgMCBSXT4+CmVuZG9iago0MTIgMCBvYmoKPDwvS2lkcyBbNDExIDAgUl0+
PgplbmRvYmoKMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0VHJlZVJvb3QKL0sgMjAgMCBSCi9QYXJl
bnRUcmVlTmV4dEtleSAzCi9QYXJlbnRUcmVlIDQxMCAwIFIKL0lEVHJlZSA0MTIgMCBSPj4KZW5k
b2JqCjQxMyAwIG9iago8PC9UeXBlIC9DYXRhbG9nCi9QYWdlcyAxOCAwIFIKL01hcmtJbmZvIDw8
L1R5cGUgL01hcmtJbmZvCi9NYXJrZWQgdHJ1ZT4+Ci9TdHJ1Y3RUcmVlUm9vdCAxOSAwIFIKL1Zp
ZXdlclByZWZlcmVuY2VzIDw8L1R5cGUgL1ZpZXdlclByZWZlcmVuY2VzCi9EaXNwbGF5RG9jVGl0
bGUgdHJ1ZT4+Ci9MYW5nIChlbik+PgplbmRvYmoKNDE0IDAgb2JqCjw8L0xlbmd0aDEgNDUyMjQK
L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAxMTM2Mz4+IHN0cmVhbQp4nO18CXRUVdbuPmef
c6eabiVVlVSmqkqohBAgISHBMEiJzEFERGQKhqkYZIgEVAxI6G4nlAYagYAogzQiIkagVTAoYrSV
oYGWaCMi2oDaWiLtQ8SQnLx3byWI/t3r/99a/3tvrbfq28m9p+5w7jl7n7OnOwABADtUAULZrbfn
5s+YaJ0NQJ4EgOETZowrP1dQdhSARABg+4R75/hv3NNJAeC9AeiwcPnkGaPp3RcBaLWxf/K4inKQ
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
TR6AA+RRWCqNkO8yg9qFeC+7V6qUH8WH2CP8cXk9ruSrpKfkPZjkoR7eVelN+/GBynBaqkymZXQS
v4+W03v5fOUR+ih/XPkDXc2fUty/DG63kzBZRzY0naaDxWBRItZKrsaXyVNNomkT+UB0iPahhStp
r8Kz1Gj2tTs/IXUIL+PlvIq3MMJkguT6KWLMmm0A8m5WCUGYGspOdsepTAa/JCc6TvmPZeDBtF0p
8TK44qyKTervssX19yXbUvXMaOZgxB5INWZPY3fDBYrmjXO7dz9n3JXMdxY7Dec6j4Qcvqy8rCFZ
5VlVWcuyXsqSS4kpd7c5AFqNTsAZ1VTOlsx4voft7f16+VsHRTUhfQeHZ1FRHRo6uVxUkym9Xpg8
ZydumTLjwtmm4bS/LSXpvru3rm/6mPbfe/fzTzedZGWb7yorh9Yxyyr/w5jd9a/H7Ln/fMy6/5Mx
+9Ty1jHLyjYbQ7ZFh2axSjMO7RCKlzbGwUbrQSMO7eUYhL3c3X4Vh77SJb6nt5/hQV6feb8+BKVv
3bdgwX1z58+fSwKkj3hdnBGfij2kH1a+sHHjC8Y/AfGeiIiIeI/cQFzEZXzulMJ2MZyPZZWmnekW
Sv3Zzhy0V5NPcVdqUi9LyLQ211ll/dy5X5ua4DVWtNjj+OsaSuMMnlxnkjcbt4sr5s3b1LRb0jZf
Z5Cxi2GjTUtjygojrBKc0CXkcdpVSQbcb3nSflDdJWuSDRQ9zhh28cawU8wbbuZcN+5H1Zl3xPPI
r8WUgJHc0tzFK4329Nm1IK5dW8z1uF/+Y1MjK3tt5iTkxhiZ1nyWjWeVkAWfhEI2K7VbitJ8aVyS
FZUzrcjnSwtGYy7TU3Addp9IXO9k64MHf467bk8eanfJQ9JvaWvo7hORc7+MvH4wfIe4hF/eDLS3
xJeKxYgvx6qqqqkWi9ViUx08I8maZEuyJzraKx3VjlpHS0drR1u2v1jppnbTulm6WrvaStSB2kDL
QGt/Mwrfq+xV92p7LXute21Bu2SX7YpdtWs2Sxdbz+y7slXDT74uMGOeX9+0iwZmRca0S6j48K7w
hJJxPUn8G+KKaJj17YK7P58zddqAGT2/23+pccLHrIe4mJdXUJjT0aJmbHhh1+6MDKJ37ty1OC/X
pqRt+uPO7WkGX5MBcDN/BuJhRijJzhUHbnSSXcpG0BSLSlUGNj3OPsx1XRKypMZpLOJMu2w37XLd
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
lwCkAqjlXqiVL0OttBNqpSMQ5qejaykbavnbsILPBU1aGD1e+cDI2f/n4GEYwffCdvaGuR7DZ8AI
rIQss7wTttM3jDgIgA+NlpXhsM3YzhdGzzP59D1sZ2/DNPwAkvlO2MC7gE+eCP15Nvh4F/CyrYY2
+RkGL/8rbYshhhhiiCGGGGKIIYYYYoghhhhiiCGGGGKIIYYYYoghhhhiiCGGGGKIIYYYYoghhhhi
iCGGGGKIIYYYYvi/hdj7DjHEEEMMMcQQQwwxxBBDDDHEEEMMMcQQQwwxxBBDDDHEEEMrJON7bBcg
538C40mAiAplbmRzdHJlYW0KZW5kb2JqCjQxNSAwIG9iago8PC9UeXBlIC9Gb250RGVzY3JpcHRv
cgovRm9udE5hbWUgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL0ZsYWdzIDQKL0FzY2VudCA5Mjgu
MjIyNjYKL0Rlc2NlbnQgLTIzNS44Mzk4NAovU3RlbVYgOTEuNzk2ODc1Ci9DYXBIZWlnaHQgMzU4
LjM5ODQ0Ci9JdGFsaWNBbmdsZSAwCi9Gb250QkJveCBbLTEwNjkuMzM1OTQgLTQxNS4wMzkwNiAx
OTc1LjA5NzcgMTE3NS4yOTI5N10KL0ZvbnRGaWxlMiA0MTQgMCBSPj4KZW5kb2JqCjQxNiAwIG9i
ago8PC9UeXBlIC9Gb250Ci9Gb250RGVzY3JpcHRvciA0MTUgMCBSCi9CYXNlRm9udCAvQUFBQUFB
K0RlamFWdVNhbnMtQm9sZAovU3VidHlwZSAvQ0lERm9udFR5cGUyCi9DSURUb0dJRE1hcCAvSWRl
bnRpdHkKL0NJRFN5c3RlbUluZm8gPDwvUmVnaXN0cnkgKEFkb2JlKQovT3JkZXJpbmcgKElkZW50
aXR5KQovU3VwcGxlbWVudCAwPj4KL1cgWzAgWzYwMC4wOTc2NiAwIDAgMzQ4LjE0NDUzXSA4IFsx
MDAxLjk1MzEzIDAgMCA0NTcuMDMxMjUgNDU3LjAzMTI1IDAgODM3Ljg5MDYzIDM3OS44ODI4MSA0
MTUuMDM5MDYgMzc5Ljg4MjgxIDM2NS4yMzQzOF0gMTkgMjcgNjk1LjgwMDc4IDM0IFs1ODAuMDc4
MTMgMCA3NzMuOTI1NzggNzYyLjIwNzAzIDczMy44ODY3MiA4MzAuMDc4MTMgNjgzLjEwNTQ3IDY4
My4xMDU0NyA4MjAuODAwNzggMCAzNzIuMDcwMzEgMCA3NzQuOTAyMzQgNjM3LjIwNzAzIDk5NS4x
MTcxOSA4MzYuOTE0MDYgODUwLjA5NzY2IDczMi45MTAxNiA4NTAuMDk3NjYgNzcwLjAxOTUzIDcy
MC4yMTQ4NCA2ODIuMTI4OTEgODEyLjAxMTcyIDAgMTEwMy4wMjczNF0gNjggWzY3NC44MDQ2OSA3
MTUuODIwMzEgNTkyLjc3MzQ0IDcxNS44MjAzMSA2NzguMjIyNjYgNDM1LjA1ODU5IDcxNS44MjAz
MSA3MTEuOTE0MDYgMzQyLjc3MzQ0IDAgNjY1LjAzOTA2IDM0Mi43NzM0NCAxMDQxLjk5MjE5IDcx
MS45MTQwNiA2ODcuMDExNzIgNzE1LjgyMDMxIDAgNDkzLjE2NDA2IDU5NS4yMTQ4NCA0NzguMDI3
MzQgNzExLjkxNDA2IDY1MS44NTU0NyA5MjMuODI4MTMgNjQ1LjAxOTUzIDY1MS44NTU0NyA1ODIu
MDMxMjVdIDk3IDMyMjkgODM3Ljg5MDYzIDUwMzcgWzgxMC4wNTg1OSA3NDEuMjEwOTRdXQovRFcg
MD4+CmVuZG9iago0MTcgMCBvYmoKPDwvRmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDM0ND4+
IHN0cmVhbQp4nF2Sy26DMBBF9/4KL5tF5AeQh4SQCASJRR8qzQcQM1CkYpBxFvn7ihmaSF2AdIY7
vtfMiKzMS9t7Lj7caCrwvO1t42Aeb84Av0LXW6Y0b3rjV8K3GeqJiazMq/vsYShtO7I45lx8QtfP
3t35S9qMV9gw8e4acL3t+MslqzZMVLdp+oEBrOeSJQlvoGUie62nt3oALrBtWzZgfe/v20tWPRVf
9wm4RlaUxowNzFNtwNW2AxZLKWXC46IoioSBbf59P1DXtTXftUN1kPBYSi0TpANRhKROSMEBSWui
gihDCo9IQYoU7ZF2Cml/Xig75gmPtVYa86zOjxzP2GQm6VxNnvKMpNZYJ7IOicgzVFQ8/2XFIilD
UoZ05o6UISkjuviOlFFExZyS64TFKkgXUkG6NBQnKdcLUOTl3y478BicuTkH1uOi4LCWMfUWHrs0
jdPStTy/ve2tRwplbmRzdHJlYW0KZW5kb2JqCjQgMCBvYmoKPDwvVHlwZSAvRm9udAovU3VidHlw
ZSAvVHlwZTAKL0Jhc2VGb250IC9BQUFBQUErRGVqYVZ1U2Fucy1Cb2xkCi9FbmNvZGluZyAvSWRl
bnRpdHktSAovRGVzY2VuZGFudEZvbnRzIFs0MTYgMCBSXQovVG9Vbmljb2RlIDQxNyAwIFI+Pgpl
bmRvYmoKNDE4IDAgb2JqCjw8L0xlbmd0aDEgNDc1OTIKL0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xl
bmd0aCAxMzE0ND4+IHN0cmVhbQp4nO19CXhUVbbu2tOZajw1ZB4qqQyEKSEhQACljIBMalRAgh0M
EMKgCBoBIdJhkIQINGMCYoSogBgUI9KYQJwjCoFubYjdNPS1lShqR6Rt2iFUdt63TyUQ6O57b7/3
vu9+7331r9Q5J+dU7bPO2muvae9KAAGAFZYBgfw770lNf3DINxYAtAUAJk6fO3X+F9pUHwBqBYCq
6Qsf9cDs6CwApgAgXjh/5tyH+y+cA4BXA8C+mVOL5oMMMgCI95tnPri48O3S/i6AjHMAAwfNmjG1
IDl33J0A6BcAMGDWrBlTLTsj4wHQIABImDX30cd2xvXrD/CAC+CO0w/Omz61um3/YgDzfIDkB+dO
fWx+WLz0MAD8BACeh6bOnRGXd9M3AKQ/ADo9f17Rox1nYTIAChPX5z8yY/4Q+a8AICsAbBYAYFAA
d3QAAQTg/DUZD71gFpgBgx2eAgWAunEIKECBgIGOP4j2/gkQgDyXRwNY+Y+ftN1lzRVnusP5a+MM
nlLXU83deL9t6N8hVjGu/Lnt46yu/Y+f+MdZc9VzAIKzrrapFW0ABsAy2FMAKCawJ7+HQuwAwCaJ
EIViTAGA+AB8XffMKRxRAD7wXCGSi7vQdnkuOp8PqOPTjs43iDuIJ3MFJAAuoCD6LgbsQMAKHkiB
QTAYboIcuBeWwIvwKrwOv493XCEdog0PJEIv4/otcDdM7XYdOjo6zt9A7wbomzVhr94onRvxuiwx
SjCC3h57LU4cXVDru2uS58PcuD69b/jVY5c9tZBTa1nsqevoyJlEI1luLYuqJYlKLU30fvavLn7W
p/fYnEme2vYRwztbHZE/vE/vsfdMqsWJ4rfhuXFxfXqPGG5cEzetZYm1LHF0fq1n+izPk/YnvYOf
tM8Y3EewK8NkIUGqAqA0GNN5jCAE+nceC03r3XlMup2n3Y4ZhAV6gqoggQsAhsMMmANTYSIsgHtg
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
mUY0OYz0YL2knvIAOoANkDLlNPMtxEdHMJ/kk33maSSfzmIz5UVsvnkNWcN+Ja2X15u3k2ekZ+RD
5Nfy++R9+ffkE/kr8jX9in0j/Uh+Yj9LvfMehryHnRk6ihN21ejTHYi2R5II/kN7hujZcryofZT/
PP5te7/OvqVCSgwSfWZjuKAoMhioyBJFr7a0pvnUNDlHXkaWURpQGHfcseP49/77WXMgQzkGIMWy
ZjDDW77+RJcVGesIK2JHsKqpSNc0NVuTMVEIvKKYmKoQjJgmRdGbtSigFjFqhIUWUhdxbLf6zdVi
jIhLDsy3CrlPJMLpqFhzY5fs1JJwkuyRkzSP1l/O1Gbjx3GxvFhbhlfIK7QNOIQiE3GiSOJFvUmy
0kPtj4aSiUquOkOZoy5UFqvL0TpSgZ4mLiOSUZHIrJFXyA71QUtRCerzPi9p4iWNrNmvkJ/aerFY
P1Bo+6xTxzIMe7PYFyPrIq/VJVnKlrF4UCYhGUfRAXKn7fEHigNCs7K6aZahUbHCFPnSBuBB8ih8
mzwbF8rLsCwhVXKjCGkkGi3diyZJM9BsabG0Cj0pVaDt0k6T3eAZ6Rm60dnIjisb+aX2OY2s+Uos
/aytF/3sSixgw4ad6ZY1VzigIpA1h9sySLjbHmaw1y1rFqYpw8iXkwNmytiS5HO8HZFz5xDiHefQ
YPQYX82P8vd5GVrMxvE6/gX/ktehUSgCRaJRu/h9fAffye9Du9A0EZsGvA9dZ3gfJwz2haEKu3BA
DrumYCr8zzBdOCBXwFoFVMLImn0mmzvWPcx9v/sVNzM80VV/Td0u2gvpXrSZr9u+fR0fhD68Ivi7
wo+z1Pbfbior3bTn/Nk/fd6+t9P7jWfN4IQoeNWXqSoy0SSdUMJ0Skm2RMFNqLtCdVVYlpsok4iu
QlSIlWnh4VQf5tKizDTaYK5RcKcHPORQwaIjS1D3QDpQPfTFGMHSEidiwBDDEpGpG9zIhUNIKE2E
RJSIk0iylCQnKUmqJ2YAGoBHopF4FltAF7BFztXSanmbtE2OzTNS0lCnl/RF4nn1OI8IVa6Kgqy7
pfjmk2feGrPmsXPH0YcI/Cvby/mmiopNuCFkwy/5LFRSOa29nDV/8od1h/Gd7RfLVq5cJWyAqKk8
xy5BMvzSN9RixlYTjomNUVQsazg2NiZbM8XEUjcC97OuLWEVOq2ALYkb9bU9YjRTbKQM8ZHh1j5y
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
WDDGDa6MhRpxNxaC8RgM9fz1a7VgUcpixTdUg1MBJL/kghToA5N9YakjQ3spPe2RbiWipwqxkpIQ
o8Ynjet7TVCN6WJrfAnDFxoZ630xQUdl0OfNnq/aYWuInNAQHh0nil3p6SIesLem21s7e7mzNwcO
GHhVVF193q18zTLcXlHCFt17b1TyHSv3106/HR8Q4uzse/Jzfb3k6uzlCVHOZCHMLuF2PRr+GuhJ
43+/BP5h0pp//F9F8nZ4WLoJluMMeJ/EQi2JhV3ivHQQzuA1sAOfhwK8Bs7iAwAsFMpYKHzGQqGS
hUIVC4UCFgo7WCisZ6Gwl4WCcQd8QKyKDUC00/1+bDHY2VI4xiqhSEqBY8wKx+h2OCZlQJFE4Rj+
hXh1VLJhcIwugGPSBTjG/HBMGgdF9JRYrwHA1sMx5oIyer6jjZ2FA6JN+Wsx1/tfg16AYuaCw7QQ
HmYueJi2wsP4Y0gVx8wBh3EWvIOzOs7S5wLHchMcFufpF8b7D4v3kTFwmPaCecQLA5kD9tMGuEla
AxNpAwwRxzRDxCz/PhQQ8cG/xo2y7ILon/+d+/3fgnQQhf9P3j+IIIIIIogggggiiCCCCCKIIIII
IogggggiiCCCCCKIIIIIIogggggiiCCCCCKIIIIIIogggggiiCCC+Pfxr76nEEQQQQTxvwsKUHv9
C68T+/9pvoIIIogggggiiCCCCCKIIIIIIogggggiiCCCCCKIfx9sJaQyLfCSGyD1fwFE+C16CmVu
ZHN0cmVhbQplbmRvYmoKNDE5IDAgb2JqCjw8L1R5cGUgL0ZvbnREZXNjcmlwdG9yCi9Gb250TmFt
ZSAvQkFBQUFBK0RlamFWdVNhbnMKL0ZsYWdzIDQKL0FzY2VudCA5MjguMjIyNjYKL0Rlc2NlbnQg
LTIzNS44Mzk4NAovU3RlbVYgNDUuODk4NDM4Ci9DYXBIZWlnaHQgMzU4LjM5ODQ0Ci9JdGFsaWNB
bmdsZSAwCi9Gb250QkJveCBbLTEwMjAuNTA3ODEgLTQ2Mi44OTA2MyAxNzkzLjQ1NyAxMjMyLjQy
MTg4XQovRm9udEZpbGUyIDQxOCAwIFI+PgplbmRvYmoKNDIwIDAgb2JqCjw8L1R5cGUgL0ZvbnQK
L0ZvbnREZXNjcmlwdG9yIDQxOSAwIFIKL0Jhc2VGb250IC9CQUFBQUErRGVqYVZ1U2FucwovU3Vi
dHlwZSAvQ0lERm9udFR5cGUyCi9DSURUb0dJRE1hcCAvSWRlbnRpdHkKL0NJRFN5c3RlbUluZm8g
PDwvUmVnaXN0cnkgKEFkb2JlKQovT3JkZXJpbmcgKElkZW50aXR5KQovU3VwcGxlbWVudCAwPj4K
L1cgWzAgWzYwMC4wOTc2NiAwIDAgMzE3Ljg3MTA5XSA4IFs5NTAuMTk1MzEgNzc5Ljc4NTE2IDI3
NC45MDIzNCAzOTAuMTM2NzIgMzkwLjEzNjcyIDAgODM3Ljg5MDYzIDMxNy44NzEwOSAzNjAuODM5
ODQgMzE3Ljg3MTA5IDMzNi45MTQwNl0gMTkgMjcgNjM2LjIzMDQ3IDI5IFszMzYuOTE0MDYgMCAw
IDgzNy44OTA2MyAwIDAgMCA2ODQuMDgyMDMgNjg2LjAzNTE2IDY5OC4yNDIxOSA3NzAuMDE5NTMg
NjMxLjgzNTk0IDU3NS4xOTUzMSA3NzQuOTAyMzQgNzUxLjk1MzEzIDI5NC45MjE4OCAyOTQuOTIx
ODggNjU1Ljc2MTcyIDU1Ny4xMjg5MSA4NjIuNzkyOTcgNzQ4LjA0Njg4IDc4Ny4xMDkzOCA2MDMu
MDI3MzQgMCA2OTQuODI0MjIgNjM0Ljc2NTYzIDYxMC44Mzk4NCA3MzEuOTMzNTkgNjg0LjA4MjAz
IDk4OC43Njk1M10gNjggWzYxMi43OTI5NyA2MzQuNzY1NjMgNTQ5LjgwNDY5IDYzNC43NjU2MyA2
MTUuMjM0MzggMzUyLjA1MDc4IDYzNC43NjU2MyA2MzMuNzg5MDYgMjc3LjgzMjAzIDI3Ny44MzIw
MyA1NzkuMTAxNTYgMjc3LjgzMjAzIDk3NC4xMjEwOSA2MzMuNzg5MDYgNjExLjgxNjQxIDYzNC43
NjU2MyA2MzQuNzY1NjMgNDExLjEzMjgxIDUyMC45OTYwOSAzOTIuMDg5ODQgNjMzLjc4OTA2IDU5
MS43OTY4OCA4MTcuODcxMDkgNTkxLjc5Njg4IDU5MS43OTY4OCA1MjQuOTAyMzRdIDExNSBbODM3
Ljg5MDYzXSAxMjEgWzMxNy44NzEwOV0gMTUzIDMyMjkgODM3Ljg5MDYzIDUwNDEgWzY4OC45NjQ4
NCA2MjkuODgyODEgNjI5Ljg4MjgxIDk2Ni43OTY4OF1dCi9EVyAxMDAwPj4KZW5kb2JqCjQyMSAw
IG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMzMxPj4gc3RyZWFtCnicXZLLboMw
EEX3/govm0XkByEJEkIKUCQWfag0H0BgoEjFIOMs+PvKM3lIXYB17Ln2wYPIyrw0g+Pi005NBY53
g2ktLNPVNsAv0A+GKc3boXE3wncz1jMTWZlX6+JgLE03sTjmXHxBPyzOrvzl1E4X2DDxYVuwg+n5
yzmrNkxU13n+hRGM45IlCW+hYyJ7q+f3egQuMLYtWzBucOv2nFXPiu91Bq6RFdk0UwvLXDdga9MD
i6WUMuFxURRFwsC0/9aPlLp0zU9tsTpIeCylloknlSMFJyQtiXKkfYp0ipAOlEsVUUR0QIqIcqQs
8ntqrTT63E7e3z2e2kcMyYx8QtxJviIpOlqnpLUjLTLYkUEQ3s39EGqc3FFlSF+195UqSFXC/eDX
ilTKmxaJ+BvznX20o7laC8Zh+7EF/vIHA48/ZJ5mn/LPHxSEpOMKZW5kc3RyZWFtCmVuZG9iago1
IDAgb2JqCjw8L1R5cGUgL0ZvbnQKL1N1YnR5cGUgL1R5cGUwCi9CYXNlRm9udCAvQkFBQUFBK0Rl
amFWdVNhbnMKL0VuY29kaW5nIC9JZGVudGl0eS1ICi9EZXNjZW5kYW50Rm9udHMgWzQyMCAwIFJd
Ci9Ub1VuaWNvZGUgNDIxIDAgUj4+CmVuZG9iagp4cmVmCjAgNDIyCjAwMDAwMDAwMDAgNjU1MzUg
ZiAKMDAwMDAwMDAxNSAwMDAwMCBuIAowMDAwMTgxMjcxIDAwMDAwIG4gCjAwMDAwMDAyODcgMDAw
MDAgbiAKMDAwMDIzOTgyNyAwMDAwMCBuIAowMDAwMjU0ODQ2IDAwMDAwIG4gCjAwMDAwMDA2OTIg
MDAwMDAgbiAKMDAwMDAwMDMyNCAwMDAwMCBuIAowMDAwMDIzMDk2IDAwMDAwIG4gCjAwMDAxODE1
MzQgMDAwMDAgbiAKMDAwMDAzMDA5MyAwMDAwMCBuIAowMDAwMDMwMTcwIDAwMDAwIG4gCjAwMDAw
MzAyNDkgMDAwMDAgbiAKMDAwMDE4MTc5OSAwMDAwMCBuIAowMDAwMDQ1MDMyIDAwMDAwIG4gCjAw
MDAwODcxNDMgMDAwMDAgbiAKMDAwMDEzMDUwMSAwMDAwMCBuIAowMDAwMTcyNTQzIDAwMDAwIG4g
CjAwMDAxODIxMDIgMDAwMDAgbiAKMDAwMDIyNjUyNyAwMDAwMCBuIAowMDAwMjIzNzg0IDAwMDAw
IG4gCjAwMDAxODIyNDggMDAwMDAgbiAKMDAwMDE4MjE3MSAwMDAwMCBuIAowMDAwMTgyMzkwIDAw
MDAwIG4gCjAwMDAxODIzMTMgMDAwMDAgbiAKMDAwMDE4MjU0MCAwMDAwMCBuIAowMDAwMTgyNDYy
IDAwMDAwIG4gCjAwMDAxODM1NjIgMDAwMDAgbiAKMDAwMDE4MjgzMiAwMDAwMCBuIAowMDAwMTgy
NjA0IDAwMDAwIG4gCjAwMDAxODI2NzYgMDAwMDAgbiAKMDAwMDE4Mjc1NCAwMDAwMCBuIAowMDAw
MTgzNDUzIDAwMDAwIG4gCjAwMDAxODI5MTMgMDAwMDAgbiAKMDAwMDE4Mjk4NSAwMDAwMCBuIAow
MDAwMTgzMDYzIDAwMDAwIG4gCjAwMDAxODMxNDEgMDAwMDAgbiAKMDAwMDE4MzIxOSAwMDAwMCBu
IAowMDAwMTgzMjk3IDAwMDAwIG4gCjAwMDAxODMzNzUgMDAwMDAgbiAKMDAwMDE4Mzc1MiAwMDAw
MCBuIAowMDAwMTgzNjc0IDAwMDAwIG4gCjAwMDAxODM4MTYgMDAwMDAgbiAKMDAwMDE4Mzk5MyAw
MDAwMCBuIAowMDAwMTgzOTE1IDAwMDAwIG4gCjAwMDAxOTUzMTcgMDAwMDAgbiAKMDAwMDE4NDg1
MiAwMDAwMCBuIAowMDAwMTg0MTUwIDAwMDAwIG4gCjAwMDAxODQwNzIgMDAwMDAgbiAKMDAwMDE4
NDQxMCAwMDAwMCBuIAowMDAwMTg0MzMyIDAwMDAwIG4gCjAwMDAxODQ2NzAgMDAwMDAgbiAKMDAw
MDE4NDU5MiAwMDAwMCBuIAowMDAwMTg1MTg1IDAwMDAwIG4gCjAwMDAxODUwMTEgMDAwMDAgbiAK
MDAwMDE4NDkzMyAwMDAwMCBuIAowMDAwMTg1OTY0IDAwMDAwIG4gCjAwMDAxODUzMjggMDAwMDAg
biAKMDAwMDE4NTI1MCAwMDAwMCBuIAowMDAwMTg1NTY2IDAwMDAwIG4gCjAwMDAxODU0ODggMDAw
MDAgbiAKMDAwMDE4NTgwNCAwMDAwMCBuIAowMDAwMTg1NzI2IDAwMDAwIG4gCjAwMDAxODY3NTkg
MDAwMDAgbiAKMDAwMDE4NjEyMyAwMDAwMCBuIAowMDAwMTg2MDQ1IDAwMDAwIG4gCjAwMDAxODYz
NjEgMDAwMDAgbiAKMDAwMDE4NjI4MyAwMDAwMCBuIAowMDAwMTg2NTk5IDAwMDAwIG4gCjAwMDAx
ODY1MjEgMDAwMDAgbiAKMDAwMDE4NzU1NCAwMDAwMCBuIAowMDAwMTg2OTE4IDAwMDAwIG4gCjAw
MDAxODY4NDAgMDAwMDAgbiAKMDAwMDE4NzE1NiAwMDAwMCBuIAowMDAwMTg3MDc4IDAwMDAwIG4g
CjAwMDAxODczOTQgMDAwMDAgbiAKMDAwMDE4NzMxNiAwMDAwMCBuIAowMDAwMTg3ODg3IDAwMDAw
IG4gCjAwMDAxODc3MTMgMDAwMDAgbiAKMDAwMDE4NzYzNSAwMDAwMCBuIAowMDAwMTg4NjY2IDAw
MDAwIG4gCjAwMDAxODgwMzAgMDAwMDAgbiAKMDAwMDE4Nzk1MiAwMDAwMCBuIAowMDAwMTg4MjY4
IDAwMDAwIG4gCjAwMDAxODgxOTAgMDAwMDAgbiAKMDAwMDE4ODUwNiAwMDAwMCBuIAowMDAwMTg4
NDI4IDAwMDAwIG4gCjAwMDAxODk0NjEgMDAwMDAgbiAKMDAwMDE4ODgyNSAwMDAwMCBuIAowMDAw
MTg4NzQ3IDAwMDAwIG4gCjAwMDAxODkwNjMgMDAwMDAgbiAKMDAwMDE4ODk4NSAwMDAwMCBuIAow
MDAwMTg5MzAxIDAwMDAwIG4gCjAwMDAxODkyMjMgMDAwMDAgbiAKMDAwMDE5MDI1OCAwMDAwMCBu
IAowMDAwMTg5NjIwIDAwMDAwIG4gCjAwMDAxODk1NDIgMDAwMDAgbiAKMDAwMDE4OTg1OCAwMDAw
MCBuIAowMDAwMTg5NzgwIDAwMDAwIG4gCjAwMDAxOTAwOTcgMDAwMDAgbiAKMDAwMDE5MDAxOCAw
MDAwMCBuIAowMDAwMTkwNTk2IDAwMDAwIG4gCjAwMDAxOTA0MTkgMDAwMDAgbiAKMDAwMDE5MDMz
OSAwMDAwMCBuIAowMDAwMTkxNjU4IDAwMDAwIG4gCjAwMDAxOTA3NDMgMDAwMDAgbiAKMDAwMDE5
MDY2MyAwMDAwMCBuIAowMDAwMTkwOTg2IDAwMDAwIG4gCjAwMDAxOTA5MDYgMDAwMDAgbiAKMDAw
MDE5MTQ2OSAwMDAwMCBuIAowMDAwMTkxMTQ5IDAwMDAwIG4gCjAwMDAxOTEyMjkgMDAwMDAgbiAK
MDAwMDE5MTMwOSAwMDAwMCBuIAowMDAwMTkxMzg5IDAwMDAwIG4gCjAwMDAxOTI0NzIgMDAwMDAg
biAKMDAwMDE5MTgyMyAwMDAwMCBuIAowMDAwMTkxNzQzIDAwMDAwIG4gCjAwMDAxOTIwNjYgMDAw
MDAgbiAKMDAwMDE5MTk4NiAwMDAwMCBuIAowMDAwMTkyMzA5IDAwMDAwIG4gCjAwMDAxOTIyMjkg
MDAwMDAgbiAKMDAwMDE5MzI4MyAwMDAwMCBuIAowMDAwMTkyNjM2IDAwMDAwIG4gCjAwMDAxOTI1
NTcgMDAwMDAgbiAKMDAwMDE5Mjg3OCAwMDAwMCBuIAowMDAwMTkyNzk5IDAwMDAwIG4gCjAwMDAx
OTMxMjAgMDAwMDAgbiAKMDAwMDE5MzA0MSAwMDAwMCBuIAowMDAwMTk0MDk0IDAwMDAwIG4gCjAw
MDAxOTM0NDcgMDAwMDAgbiAKMDAwMDE5MzM2OCAwMDAwMCBuIAowMDAwMTkzNjg5IDAwMDAwIG4g
CjAwMDAxOTM2MTAgMDAwMDAgbiAKMDAwMDE5MzkzMSAwMDAwMCBuIAowMDAwMTkzODUyIDAwMDAw
IG4gCjAwMDAxOTQ0MzYgMDAwMDAgbiAKMDAwMDE5NDI1OSAwMDAwMCBuIAowMDAwMTk0MTc5IDAw
MDAwIG4gCjAwMDAxOTUyMzIgMDAwMDAgbiAKMDAwMDE5NDU4MyAwMDAwMCBuIAowMDAwMTk0NTAz
IDAwMDAwIG4gCjAwMDAxOTQ4MjYgMDAwMDAgbiAKMDAwMDE5NDc0NiAwMDAwMCBuIAowMDAwMTk1
MDY5IDAwMDAwIG4gCjAwMDAxOTQ5ODkgMDAwMDAgbiAKMDAwMDE5NTYyNCAwMDAwMCBuIAowMDAw
MTk1NTQ0IDAwMDAwIG4gCjAwMDAxOTU3ODUgMDAwMDAgbiAKMDAwMDE5NTcwNSAwMDAwMCBuIAow
MDAwMTk1OTMxIDAwMDAwIG4gCjAwMDAxOTU4NTEgMDAwMDAgbiAKMDAwMDE5NjAwNSAwMDAwMCBu
IAowMDAwMTk2MDg0IDAwMDAwIG4gCjAwMDAxOTYyNDMgMDAwMDAgbiAKMDAwMDE5NjE2MyAwMDAw
MCBuIAowMDAwMTk2MzE3IDAwMDAwIG4gCjAwMDAxOTYzOTYgMDAwMDAgbiAKMDAwMDE5NjU1NSAw
MDAwMCBuIAowMDAwMTk2NDc1IDAwMDAwIG4gCjAwMDAxOTY2MjkgMDAwMDAgbiAKMDAwMDE5Njcw
OCAwMDAwMCBuIAowMDAwMTk2ODY3IDAwMDAwIG4gCjAwMDAxOTY3ODcgMDAwMDAgbiAKMDAwMDE5
Njk0MSAwMDAwMCBuIAowMDAwMTk3MDIwIDAwMDAwIG4gCjAwMDAxOTcxNzkgMDAwMDAgbiAKMDAw
MDE5NzA5OSAwMDAwMCBuIAowMDAwMTk3MjUzIDAwMDAwIG4gCjAwMDAxOTczMzIgMDAwMDAgbiAK
MDAwMDE5ODY5MSAwMDAwMCBuIAowMDAwMTk3NjQ1IDAwMDAwIG4gCjAwMDAxOTc0MTEgMDAwMDAg
biAKMDAwMDE5NzQ4NSAwMDAwMCBuIAowMDAwMTk3NTY1IDAwMDAwIG4gCjAwMDAxOTc5NjUgMDAw
MDAgbiAKMDAwMDE5NzczMSAwMDAwMCBuIAowMDAwMTk3ODA1IDAwMDAwIG4gCjAwMDAxOTc4ODUg
MDAwMDAgbiAKMDAwMDE5ODI4NSAwMDAwMCBuIAowMDAwMTk4MDUxIDAwMDAwIG4gCjAwMDAxOTgx
MjUgMDAwMDAgbiAKMDAwMDE5ODIwNSAwMDAwMCBuIAowMDAwMTk4NjA1IDAwMDAwIG4gCjAwMDAx
OTgzNzEgMDAwMDAgbiAKMDAwMDE5ODQ0NSAwMDAwMCBuIAowMDAwMTk4NTI1IDAwMDAwIG4gCjAw
MDAxOTg5MDIgMDAwMDAgbiAKMDAwMDE5ODgyMiAwMDAwMCBuIAowMDAwMjAwNTgzIDAwMDAwIG4g
CjAwMDAxOTkyMTcgMDAwMDAgbiAKMDAwMDE5ODk4MyAwMDAwMCBuIAowMDAwMTk5MDU3IDAwMDAw
IG4gCjAwMDAxOTkxMzcgMDAwMDAgbiAKMDAwMDE5OTUzNyAwMDAwMCBuIAowMDAwMTk5MzAzIDAw
MDAwIG4gCjAwMDAxOTkzNzcgMDAwMDAgbiAKMDAwMDE5OTQ1NyAwMDAwMCBuIAowMDAwMTk5ODU3
IDAwMDAwIG4gCjAwMDAxOTk2MjMgMDAwMDAgbiAKMDAwMDE5OTY5NyAwMDAwMCBuIAowMDAwMTk5
Nzc3IDAwMDAwIG4gCjAwMDAyMDAxNzcgMDAwMDAgbiAKMDAwMDE5OTk0MyAwMDAwMCBuIAowMDAw
MjAwMDE3IDAwMDAwIG4gCjAwMDAyMDAwOTcgMDAwMDAgbiAKMDAwMDIwMDQ5NyAwMDAwMCBuIAow
MDAwMjAwMjYzIDAwMDAwIG4gCjAwMDAyMDAzMzcgMDAwMDAgbiAKMDAwMDIwMDQxNyAwMDAwMCBu
IAowMDAwMjAwODAzIDAwMDAwIG4gCjAwMDAyMDA3MjIgMDAwMDAgbiAKMDAwMDIwMDk2NiAwMDAw
MCBuIAowMDAwMjAwODg1IDAwMDAwIG4gCjAwMDAyMDEzNTUgMDAwMDAgbiAKMDAwMDIwMTAzMiAw
MDAwMCBuIAowMDAwMjAxMjcyIDAwMDAwIG4gCjAwMDAyMDExMTAgMDAwMDAgbiAKMDAwMDIwMTE5
MSAwMDAwMCBuIAowMDAwMjAxNzU5IDAwMDAwIG4gCjAwMDAyMDE0MzYgMDAwMDAgbiAKMDAwMDIw
MTY3NiAwMDAwMCBuIAowMDAwMjAxNTE0IDAwMDAwIG4gCjAwMDAyMDE1OTUgMDAwMDAgbiAKMDAw
MDIwMjE2MyAwMDAwMCBuIAowMDAwMjAxODQwIDAwMDAwIG4gCjAwMDAyMDIwODAgMDAwMDAgbiAK
MDAwMDIwMTkxOCAwMDAwMCBuIAowMDAwMjAxOTk5IDAwMDAwIG4gCjAwMDAyMDIzMjUgMDAwMDAg
biAKMDAwMDIwMjI0NCAwMDAwMCBuIAowMDAwMjAyNDcyIDAwMDAwIG4gCjAwMDAyMDIzOTEgMDAw
MDAgbiAKMDAwMDIwMjYzNSAwMDAwMCBuIAowMDAwMjAyNTU0IDAwMDAwIG4gCjAwMDAyMjI4MDEg
MDAwMDAgbiAKMDAwMDIwNTY0MSAwMDAwMCBuIAowMDAwMjAyNzgyIDAwMDAwIG4gCjAwMDAyMDI3
MDEgMDAwMDAgbiAKMDAwMDIwMzA0OSAwMDAwMCBuIAowMDAwMjAyOTY4IDAwMDAwIG4gCjAwMDAy
MDMzMTYgMDAwMDAgbiAKMDAwMDIwMzIzNSAwMDAwMCBuIAowMDAwMjAzNTgzIDAwMDAwIG4gCjAw
MDAyMDM1MDIgMDAwMDAgbiAKMDAwMDIwMzg1MCAwMDAwMCBuIAowMDAwMjAzNzY5IDAwMDAwIG4g
CjAwMDAyMDQxMTcgMDAwMDAgbiAKMDAwMDIwNDAzNiAwMDAwMCBuIAowMDAwMjA0Mzg0IDAwMDAw
IG4gCjAwMDAyMDQzMDMgMDAwMDAgbiAKMDAwMDIwNDY1MSAwMDAwMCBuIAowMDAwMjA0NTcwIDAw
MDAwIG4gCjAwMDAyMDQ5MTggMDAwMDAgbiAKMDAwMDIwNDgzNyAwMDAwMCBuIAowMDAwMjA1MTg2
IDAwMDAwIG4gCjAwMDAyMDUxMDUgMDAwMDAgbiAKMDAwMDIwNTQ1NCAwMDAwMCBuIAowMDAwMjA1
MzczIDAwMDAwIG4gCjAwMDAyMDg0NzUgMDAwMDAgbiAKMDAwMDIwNTg3MiAwMDAwMCBuIAowMDAw
MjA1NzkxIDAwMDAwIG4gCjAwMDAyMDYxMTYgMDAwMDAgbiAKMDAwMDIwNjAzNSAwMDAwMCBuIAow
MDAwMjA2MzYwIDAwMDAwIG4gCjAwMDAyMDYyNzkgMDAwMDAgbiAKMDAwMDIwNjYwNCAwMDAwMCBu
IAowMDAwMjA2NTIzIDAwMDAwIG4gCjAwMDAyMDY4NDggMDAwMDAgbiAKMDAwMDIwNjc2NyAwMDAw
MCBuIAowMDAwMjA3MDkyIDAwMDAwIG4gCjAwMDAyMDcwMTEgMDAwMDAgbiAKMDAwMDIwNzMzNiAw
MDAwMCBuIAowMDAwMjA3MjU1IDAwMDAwIG4gCjAwMDAyMDc1ODAgMDAwMDAgbiAKMDAwMDIwNzQ5
OSAwMDAwMCBuIAowMDAwMjA3ODI0IDAwMDAwIG4gCjAwMDAyMDc3NDMgMDAwMDAgbiAKMDAwMDIw
ODA2OCAwMDAwMCBuIAowMDAwMjA3OTg3IDAwMDAwIG4gCjAwMDAyMDgzMTIgMDAwMDAgbiAKMDAw
MDIwODIzMSAwMDAwMCBuIAowMDAwMjExMzA5IDAwMDAwIG4gCjAwMDAyMDg3MDYgMDAwMDAgbiAK
MDAwMDIwODYyNSAwMDAwMCBuIAowMDAwMjA4OTUwIDAwMDAwIG4gCjAwMDAyMDg4NjkgMDAwMDAg
biAKMDAwMDIwOTE5NCAwMDAwMCBuIAowMDAwMjA5MTEzIDAwMDAwIG4gCjAwMDAyMDk0MzggMDAw
MDAgbiAKMDAwMDIwOTM1NyAwMDAwMCBuIAowMDAwMjA5NjgyIDAwMDAwIG4gCjAwMDAyMDk2MDEg
MDAwMDAgbiAKMDAwMDIwOTkyNiAwMDAwMCBuIAowMDAwMjA5ODQ1IDAwMDAwIG4gCjAwMDAyMTAx
NzAgMDAwMDAgbiAKMDAwMDIxMDA4OSAwMDAwMCBuIAowMDAwMjEwNDE0IDAwMDAwIG4gCjAwMDAy
MTAzMzMgMDAwMDAgbiAKMDAwMDIxMDY1OCAwMDAwMCBuIAowMDAwMjEwNTc3IDAwMDAwIG4gCjAw
MDAyMTA5MDIgMDAwMDAgbiAKMDAwMDIxMDgyMSAwMDAwMCBuIAowMDAwMjExMTQ2IDAwMDAwIG4g
CjAwMDAyMTEwNjUgMDAwMDAgbiAKMDAwMDIxNDE0MyAwMDAwMCBuIAowMDAwMjExNTQwIDAwMDAw
IG4gCjAwMDAyMTE0NTkgMDAwMDAgbiAKMDAwMDIxMTc4NCAwMDAwMCBuIAowMDAwMjExNzAzIDAw
MDAwIG4gCjAwMDAyMTIwMjggMDAwMDAgbiAKMDAwMDIxMTk0NyAwMDAwMCBuIAowMDAwMjEyMjcy
IDAwMDAwIG4gCjAwMDAyMTIxOTEgMDAwMDAgbiAKMDAwMDIxMjUxNiAwMDAwMCBuIAowMDAwMjEy
NDM1IDAwMDAwIG4gCjAwMDAyMTI3NjAgMDAwMDAgbiAKMDAwMDIxMjY3OSAwMDAwMCBuIAowMDAw
MjEzMDA0IDAwMDAwIG4gCjAwMDAyMTI5MjMgMDAwMDAgbiAKMDAwMDIxMzI0OCAwMDAwMCBuIAow
MDAwMjEzMTY3IDAwMDAwIG4gCjAwMDAyMTM0OTIgMDAwMDAgbiAKMDAwMDIxMzQxMSAwMDAwMCBu
IAowMDAwMjEzNzM2IDAwMDAwIG4gCjAwMDAyMTM2NTUgMDAwMDAgbiAKMDAwMDIxMzk4MCAwMDAw
MCBuIAowMDAwMjEzODk5IDAwMDAwIG4gCjAwMDAyMTY5NzcgMDAwMDAgbiAKMDAwMDIxNDM3NCAw
MDAwMCBuIAowMDAwMjE0MjkzIDAwMDAwIG4gCjAwMDAyMTQ2MTggMDAwMDAgbiAKMDAwMDIxNDUz
NyAwMDAwMCBuIAowMDAwMjE0ODYyIDAwMDAwIG4gCjAwMDAyMTQ3ODEgMDAwMDAgbiAKMDAwMDIx
NTEwNiAwMDAwMCBuIAowMDAwMjE1MDI1IDAwMDAwIG4gCjAwMDAyMTUzNTAgMDAwMDAgbiAKMDAw
MDIxNTI2OSAwMDAwMCBuIAowMDAwMjE1NTk0IDAwMDAwIG4gCjAwMDAyMTU1MTMgMDAwMDAgbiAK
MDAwMDIxNTgzOCAwMDAwMCBuIAowMDAwMjE1NzU3IDAwMDAwIG4gCjAwMDAyMTYwODIgMDAwMDAg
biAKMDAwMDIxNjAwMSAwMDAwMCBuIAowMDAwMjE2MzI2IDAwMDAwIG4gCjAwMDAyMTYyNDUgMDAw
MDAgbiAKMDAwMDIxNjU3MCAwMDAwMCBuIAowMDAwMjE2NDg5IDAwMDAwIG4gCjAwMDAyMTY4MTQg
MDAwMDAgbiAKMDAwMDIxNjczMyAwMDAwMCBuIAowMDAwMjE5ODExIDAwMDAwIG4gCjAwMDAyMTcy
MDggMDAwMDAgbiAKMDAwMDIxNzEyNyAwMDAwMCBuIAowMDAwMjE3NDUyIDAwMDAwIG4gCjAwMDAy
MTczNzEgMDAwMDAgbiAKMDAwMDIxNzY5NiAwMDAwMCBuIAowMDAwMjE3NjE1IDAwMDAwIG4gCjAw
MDAyMTc5NDAgMDAwMDAgbiAKMDAwMDIxNzg1OSAwMDAwMCBuIAowMDAwMjE4MTg0IDAwMDAwIG4g
CjAwMDAyMTgxMDMgMDAwMDAgbiAKMDAwMDIxODQyOCAwMDAwMCBuIAowMDAwMjE4MzQ3IDAwMDAw
IG4gCjAwMDAyMTg2NzIgMDAwMDAgbiAKMDAwMDIxODU5MSAwMDAwMCBuIAowMDAwMjE4OTE2IDAw
MDAwIG4gCjAwMDAyMTg4MzUgMDAwMDAgbiAKMDAwMDIxOTE2MCAwMDAwMCBuIAowMDAwMjE5MDc5
IDAwMDAwIG4gCjAwMDAyMTk0MDQgMDAwMDAgbiAKMDAwMDIxOTMyMyAwMDAwMCBuIAowMDAwMjE5
NjQ4IDAwMDAwIG4gCjAwMDAyMTk1NjcgMDAwMDAgbiAKMDAwMDIyMjY1MSAwMDAwMCBuIAowMDAw
MjIwMDQyIDAwMDAwIG4gCjAwMDAyMTk5NjEgMDAwMDAgbiAKMDAwMDIyMDI4NiAwMDAwMCBuIAow
MDAwMjIwMjA1IDAwMDAwIG4gCjAwMDAyMjA1MzAgMDAwMDAgbiAKMDAwMDIyMDQ0OSAwMDAwMCBu
IAowMDAwMjIwNzc0IDAwMDAwIG4gCjAwMDAyMjA2OTMgMDAwMDAgbiAKMDAwMDIyMTAxOCAwMDAw
MCBuIAowMDAwMjIwOTM3IDAwMDAwIG4gCjAwMDAyMjEyNjMgMDAwMDAgbiAKMDAwMDIyMTE4MSAw
MDAwMCBuIAowMDAwMjIxNTA4IDAwMDAwIG4gCjAwMDAyMjE0MjYgMDAwMDAgbiAKMDAwMDIyMTc1
MyAwMDAwMCBuIAowMDAwMjIxNjcxIDAwMDAwIG4gCjAwMDAyMjE5OTggMDAwMDAgbiAKMDAwMDIy
MTkxNiAwMDAwMCBuIAowMDAwMjIyMjQzIDAwMDAwIG4gCjAwMDAyMjIxNjEgMDAwMDAgbiAKMDAw
MDIyMjQ4OCAwMDAwMCBuIAowMDAwMjIyNDA2IDAwMDAwIG4gCjAwMDAyMjMwMTcgMDAwMDAgbiAK
MDAwMDIyMjkzNSAwMDAwMCBuIAowMDAwMjIzMTgyIDAwMDAwIG4gCjAwMDAyMjMxMDAgMDAwMDAg
biAKMDAwMDIyMzQxMiAwMDAwMCBuIAowMDAwMjIzMjQ4IDAwMDAwIG4gCjAwMDAyMjMzMzAgMDAw
MDAgbiAKMDAwMDIyMzU3MCAwMDAwMCBuIAowMDAwMjIzNDg4IDAwMDAwIG4gCjAwMDAyMjM3MTgg
MDAwMDAgbiAKMDAwMDIyMzYzNiAwMDAwMCBuIAowMDAwMjI0MTg5IDAwMDAwIG4gCjAwMDAyMjQ2
MTkgMDAwMDAgbiAKMDAwMDIyNTEwOSAwMDAwMCBuIAowMDAwMjI2MDI0IDAwMDAwIG4gCjAwMDAy
MjYxMDEgMDAwMDAgbiAKMDAwMDIyNjQ5MCAwMDAwMCBuIAowMDAwMjI2NjM2IDAwMDAwIG4gCjAw
MDAyMjY4MzMgMDAwMDAgbiAKMDAwMDIzODI4NSAwMDAwMCBuIAowMDAwMjM4NTM3IDAwMDAwIG4g
CjAwMDAyMzk0MTEgMDAwMDAgbiAKMDAwMDIzOTk3NiAwMDAwMCBuIAowMDAwMjUzMjA5IDAwMDAw
IG4gCjAwMDAyNTM0NTUgMDAwMDAgbiAKMDAwMDI1NDQ0MyAwMDAwMCBuIAp0cmFpbGVyCjw8L1Np
emUgNDIyCi9Sb290IDQxMyAwIFIKL0luZm8gMSAwIFI+PgpzdGFydHhyZWYKMjU0OTkwCiUlRU9G
Cg==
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
