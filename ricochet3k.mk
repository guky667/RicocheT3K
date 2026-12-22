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
    case 18: s->rateOut = static_cast<float*>(d); break;
    case 19: s->matchOut = static_cast<float*>(d); break;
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
  lv2:minorVersion 4 ; lv2:microVersion 6 ;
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
                [ lv2:index 11 ; lv2:symbol "glide_down" ; lv2:name "Glide Down" ] ;
  ] .
endef

define RICOCHET3K_MODGUI_HTML
<div class="mod-pedal r3k{{{cns}}}">
  <svg class="r3k-svg" viewBox="0 0 320 575" width="320" height="575" aria-hidden="true">
    <rect x="8" y="8" width="304" height="559" rx="6" fill="none" stroke="#7d6bff" stroke-opacity=".45"/>
  </svg>
  <div mod-role="drag-handle" class="mod-drag-handle"></div>
  <div class="r3k-ui">
    <div class="r3k-hd"><b>RicocheT3K</b><div class="r3k-rm" mod-role="input-control-port" mod-port-symbol="remote" mod-widget="switch" title="Remote: no shifting here, controls go out as MIDI">REMOTE</div><span>guky667</span></div>
    <div class="r3k-row r3k-r1"><div class="r3k-c r3k-p1"><span>PITCH 1</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch"></div><i r-pv="pitch"></i></div><div class="r3k-c r3k-mx"><span>MIX</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="mix"></div><i mod-role="input-control-value" mod-port-symbol="mix"></i></div><div class="r3k-c r3k-p2"><span>PITCH 2</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="pitch2"></div><i r-pv="pitch2"></i></div></div>
    <div class="r3k-row r3k-r2"><div class="r3k-c"><span>RISE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="rise"></div><i mod-role="input-control-value" mod-port-symbol="rise"></i></div><div class="r3k-c"><span>CURVE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="curve"></div><i mod-role="input-control-value" mod-port-symbol="curve"></i></div><div class="r3k-c"><span>FALL</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="fall"></div><i mod-role="input-control-value" mod-port-symbol="fall"></i></div></div>
    <div class="r3k-row r3k-r3"><div class="r3k-c r3k-sw"><span class="t-on st">STEP</span><div class="r3k-rk" mod-role="input-control-port" mod-port-symbol="step" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-off st">FLOAT</span></div><div class="r3k-c r3k-sw"><span class="t-off gl">ACTIVE</span><div class="r3k-rk r3k-inv" mod-role="input-control-port" mod-port-symbol="glide" mod-widget="switch"><div class="r3k-rk-top"></div><div class="r3k-rk-bot"></div></div><span class="t-on gl">GLIDE</span></div><div class="r3k-c"><span>TONE</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="tone"></div><i mod-role="input-control-value" mod-port-symbol="tone"></i></div><div class="r3k-c"><span>BUFFER</span><div class="r3k-k" mod-role="input-control-port" mod-port-symbol="buffer"></div><i mod-role="input-control-value" mod-port-symbol="buffer"></i></div></div>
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
.mod-pedal.r3k{{{cns}}} .r3k-hd .r3k-rm.on{color:#97ff38;border-color:#97ff38;text-shadow:0 0 6px rgba(151,255,56,.6);box-shadow:0 0 8px rgba(151,255,56,.35)}
.mod-pedal.r3k{{{cns}}} .r3k-row{display:flex;justify-content:space-around;align-items:flex-start}
.mod-pedal.r3k{{{cns}}} .r3k-r1{margin:2px 10px 0;padding:0 0 10px;justify-content:space-evenly;border-bottom:1px solid rgba(125,107,255,.28)}
.mod-pedal.r3k{{{cns}}} .r3k-r2{margin:12px 10px 0;padding:0 0 10px;justify-content:space-evenly;border-bottom:1px solid rgba(125,107,255,.28)}
.mod-pedal.r3k{{{cns}}} .r3k-r3{margin:10px 2px 0;align-items:center}
.mod-pedal.r3k{{{cns}}} .r3k-r4{margin:12px 50px 0;justify-content:space-between}
.mod-pedal.r3k{{{cns}}} .r3k-r1>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-r4>.r3k-f{transition:opacity .15s;will-change:opacity;backface-visibility:hidden}
.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r2>.r3k-c,.mod-pedal.r3k{{{cns}}} .r3k-ui.r3k-gl-off .r3k-r4>.r3k-f{opacity:.35}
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
    st: { step: 1, glide: 0, glide_up: 0, glide_down: 0, remote: 0 },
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
    var ui = qa('.r3k-ui');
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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAI/CAMAAAAx0vARAAADAFBMVEWgxoR6gYGBbv1fbVasYaZi
Ym5YW1lEXTRlTmBMTVRISVhHSEc+SDxBRElBQ0U/P1c6PjpIOFQ6OU85N1U4OUQ3M143N0U2M141
Ml01MV82Nz80M1A0MFs0MFkzL1oxL08zNTktNC0vMDYvMDMsLzE5LEYxLVgxLVMwLFYvLUQsLjQs
LTIrKz4rLDAqKzArKC0pKzAoKi8pKi0nKS8oKSwnKC8nKC0nKCsmJy8mJysjKSYlJy4lJy0lJywk
JyslJi4lJiwkJiwlJiskJislJioiJikmJTIkJS8kJSskJCskJSojJC0jJSsjJCsjJSojJCojIyoi
IywiJSoiJCoiIyolJCkjJCkjJCgjIyciJSgiJCkiJCgiIykiIyghJCkhIyohIykhIyggIyggIyYl
IUkhIS8iIighIiggIiggISgkIichIicgIicgIScgICciIiYgIiYgISYgICYfIicfISgfIScfISYe
ISYfHykfICYfHyYeICYhISUgICQfISQfICUfICMfHyMeISUeICUeICMeHyUeHyQeHyIdICUdHyUd
HyQcHyQcHyAdHSocHSUdHiQcHSQeHiMdHiMcHiMbHiMcHSMbHSMbHCMeHiIcHiIcHSIbHiIbHSIa
HSIbHCIdHSEbHiEbHSEcHCEbHCEaHSEaHCEaGyEcHR4aHRwaHRsbHCAaHCAaHBsbGx8aGyAaGx8a
Gx4aGh4ZHSIZGyAZGx8ZGxoZGiEZGh8YGh8ZGh4YGh4YGhoYGR8ZGR4YGR4ZGR0YGR0YGRwXGhgX
GR4XGR0XGRgTGhwYGCQYGB0XGB0XFx0WFx0YGBwXGBwXFxwWGBwWFxwVFxwXGBoWGBsWFxsWGBcV
FxsVFxYTFxQVFh4WFhsVFhsUFhsWFhoVFhoUFhoVFhgUFRkTEx0TFBcSFBIRExEREhQQEhIKFBYP
DxMNDhIMDRAMDQ8LDBAMDA8LDA8KDA8LDA4KCxALCw4KCw4JCg4LCw0KCw0KCwwKCg0JCg0ICQ0J
CQwHCAoEBQYBAgJWVHPJAADcVUlEQVR42uz9C3xT55kvCtshhhhif/zOmDONmosQ/bWNHTsWwqak
FrEtD/V2FWkXBUOFTKQQIhEtAZpEa1BsLKgsMWgCTpbixFIVe7s6hsQOJomdOJdpSMhtcoaednOS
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
nDgAAAAASUVORK5CYII=
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACMAAAA/CAMAAABdE4GLAAADAFBMVEVUW1dITUdDSkRER008RjhE
Pls/PF49Olg3N0kwPydKMT01MlQxMUIxMi4uMTYtLzQtLkIsMSotLyxCKjA1LEEtLEAqLTQrKkAq
Ky4pKzAoKi8oKTQoKywoKSknKDInKS8nKS4mKS4mKDAmKC4iKS4nKismKC0mKCsgKR84JiksJi8n
JzYmJzEmJyslJjAlJy0lJywlJiwlJTQlJiolJSgkJTAkJiwkJSwkJiskJSskJSkjJisjJS0jJSsj
JSojJC4jJCwjJCsjJCojJCgiJSoiJCwiJCogJSwiJCkiJCgaJBcmIiciIy4iIywiIysiIykiIygi
IyUiIiwhIyshIykhIi0hIiwhIishIiohIyghIighIychIichIiQhISwhISggIykgIiogIikgIigg
IicgIiYgISwgISogISkgICsgISggIScgISYgICcfIykfISofIScfISYdIykfICofICgeICgfICYe
ICYfISUfISQfICUfICQeISMeICUeICQeICMaIRonHyAfHykeHyseHykeHygeHyYeHyQeHyMeHige
HiMeHCgdHigdHiYdHiUdHyQdHiQdHyMdHiMdHiIdHSodHSgdHSYdGyQcHyQcHiUcHiMbHiMcHiIc
HSYcHSMcHSIbHSIcHiAcHSEbHSEbHR4cHCcbGyYbHCQbHCMcHCAbHCEbHCAbGyAbHB0aHSIaHCEa
HCAYHCEZHRwVHRIaGyQaGyAaGx4ZGyAZGxwWGx4aGiQZGiQZGiEaGh8ZGh8YGh8ZGh4YGh4YGh0V
GhscGSYZGSMZGSEYGSEYGSAYGR4YGR0YGCAXGR0XGB8XGB0XFyMXFyIXFyEYGBwXGRsXGBwXFxgW
GB4WGBwWGBsUGR4WFyEWFxwWFxsVFxsWGBYVFxoWFxcSGBEWFSYXFiEVFhwTFhUTEx4QExEPEBcO
DhUNDhUNDRYNDhIMDRALDQ8LDBALDA8KDA8LDA4LDA0KDA4LCxALCw8KCw8KCw0KCwwKCg8JCwsJ
CQ4ICQwHCAoHBw37QIsAAAAHsUlEQVR42m2TC1RT5x3AL4bDEVNvQI48Uh4ZjjAK4TFoDAyuNJgQ
UUjKo+QC2iI3BCUr3IIQY0M3pImlQOTZFoUolAah8hgvFZaSzRchZhYZVMGhYkFqgcyJRYxu3w2s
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
2gAAAABJRU5ErkJggg==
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
iVBORw0KGgoAAAANSUhEUgAAAFgAAACwCAYAAACLgqnbAAAABHNCSVQICAgIfAhkiAAAAAlwSFlz
AAAN1wAADdcBQiibeAAAABl0RVh0U29mdHdhcmUAd3d3Lmlua3NjYXBlLm9yZ5vuPBoAACAASURB
VHic7X17dFxnde/vPOb9ntFII81YkmXJdmLXcpQHjU3SQkhIF00hlJKQAoG23D9gNfReWOuWLLgt
9AKrL+DSRQNcAqXchpdJS0JMHNuNIbL8iN+WLVsvy3rMSPN+n3mec/8Y7U9nRiNpJL8Sqm+ts2bm
zJkz5/zO/va3v733t3/Aeltv6229rbf1tt7W21oad6svYL4tdx3KTbuKG9DEW/z/nOqVU31WsDSw
byrA+Vv43wSoAED8i7/4C8uLL774hQ9/+MM2ADqfz6d75JFH9L/4xS/s58+f942MjFjC4XBbLBbr
vHTpkiWZTDZFo1GboiiioihvlJ64qN2qC6sC91Of+lTzk08+ORiJRMzDw8PQarVSS0vLiM1me769
vX3MZDK1aTQaE8/zIgAZQF6W5STHcZFCoXBeUZQSx3Fph8MxBQAcx71hpPxWAKwGV/vZz37W9/jj
j5/SarVGm82GdDqNQqEAjUYDk8kEo9GIbDariKIo8zyv5PP5Is/zPIBSsViMGwwGgef50xzHnZBl
eUCSpEA6nQ6l0+nQXXfdVbwF91fVbjbABK4IQPu5z31uyxNPPDFgMpm0LpcLWq0WxWIRiqJAURTk
cjnIsoxisYh8Pg9FUSDLMgBAEATwPA9BECDLMnK5XEEUxTTHcafK5fJLkiS9kM1mw7/927+dxvI6
/Ybf8M38Lwbu9773vbfed999vzAajUJTUxNkWYaiKMhms2zL5/MoFAooFArgOA7lchmKooDjOMiy
DJ7nodFoql55nkc+n88oijKoKMr/i0QiA8PDw6NPPfUUAQ3cRLCFm/AfBCwPQON0OvVf/epXdz/0
0EMvOZ1OwWazoVgsIpPJIBqNIhKJIB6PIx6PI5/PI5/Po1gsolwuo1QqoVQqoVwuo1wuM8nO5/OQ
JIm9l2VZWy6XfcVi8XcURXEIgjDn8XjCx48fL9W5rhsqZDcaYLp4HoD4yCOPWL7yla88tmvXrudc
Lhev1WohSRKSySTC4TDi8TgymQwKhQLK5TKTalINilIRPFmW2ab+XCqVUCwWkcvl6IFoy+XyDlEU
32az2abvvPPOdCQSyc/NzSmoNhHp9bqDfSOfXhW4DodDv2fPno9t37797ywWCycIAlKpFCKRCCKR
CEql0iIQ6T2BTE39md6rVQfHcWwfSb6iKEilUnO5XO7fPv7xj38eQHl+k+c3BYt19TWrkhsFcBW4
nZ2dhmefffYTt99++98YjUaO53kUCgUEg0GmCtTSCKAKQHqt3bfUfvW+crkMSZJQKBQgyzIymQwU
RVF4no8AOHDixInP/Mu//EsYC2CXsRjsNQN9IwCuAheAft++ff99+/bt/8tkMnE8zyOdTiMcDiOV
SqFYLFZ1d6BaKtWfa7+n9yu95vN5ZDIZ5HI5KIoCg8HAdDsAcByX53n+QiKR+OLTTz/9CoASFiT8
mkC+3gDT+QRUwNXt3bv3czt27PgUANhsNuTzeQQCAcRiMdZ1gcUqgVo9sNX7a49TvydVUSqVkM/n
EY1Gkc1mAQDbtm2D3W5HMBhELBaDJEn0m3KpVJoaHR198hvf+MYxVMCmp79qkK/nIFcLrn7//v1f
uu222z5ZKpVgsVhQLBbZYEZdVg1gPb26nIqod1ztfgDgOA6CULnVVCqFdDqNWCwGu90Oh8MBl8sF
t9sNs9kMWZb50dFRe7lc7jh+/PgeVEBd6F6rbNfLF1ELruHll1/++56eno9LkgSz2QxFUZBIJBCP
x9kEQm0h0Od6lkO9B1FvX+25aj9rNBoYjUaUy2UEg0GMjY0x/a8oCoxGI7xeLyRJQiqV6gNgnL8f
oeY+G27XA+BF4B44cOD/btmy5c9o9iWKIrLZbFVXrAdUI4Aud3w9YNX7RFGE1WoFz/PIZDK4ePEi
MpkMMwlpHOjo6EA0GrUBMAHQzuO0JnV6rSpCDa5mHtxnN23a9N5UKgVFUWA2mwGATR4KhULDXb+R
fav5jj7n83kkEgmk02nkcjm4XC6mQuiajx07xt1zzz2BwcHBQQBFLJhyq2rXIsFqp40GgP7AgQM/
6O7ufjSZTMLpdJJJhGQyiUQiwQa1RtVBPSm8Fmmn6bXFYoFGo0E2m8XQ0BCTYpol6vV6WK1WmEym
9wPQodIz1yTBawW4avo7D+6/dXd3v4sGjyNHjoDjOOTzeaTTaUiSxABeCeR6A1w9sOupiNpzqD9T
M5lMMJlMkGUZqVQKAwMDyGazDGBZluHxeCBJ0uZ5gAUsqIlVAb0WgGvBNezfv/9H3d3dvxeNRmGz
2XDy5EkkEgmIoghJktjF1wNmKVDqPQA12CsNeiv1DqPRCKPRCI1Gg5mZGYyNjaFQKKBYLKJUKqG9
vR3RaNRkNBot8/e5Jj28WoAXgXvw4MEfdXd3PxSNRmGxWDA7O4sf/vCHcLvdbBZFI7V6IFlLl1/K
aljNgKgoCgRBgMPhYCDrdDqcO3cOkUiEOZba29tRLBbx7ne/+zFUBjrhRgNcD9wXu7q6HoxEIjCZ
TCgWi3jmmWdgs9kgyzKT3lrnjVpClwJ7KXOrUXWwnP5WlIrJ5nK54HQ6YTKZUC6XcfLkSeRyORQK
BQiCAJvNBp1O9wiuQQ83CvAicF999dVfdHV17QqHwzAajVAUBS+99BICgQBMJhMEQUAul0M+n2d+
3EaAXEr3rgb4RvQ3AFitVlitVpjNZnAch2QyiZGREaYmWlpakM1mOwHo5+9brYuvG8CLwP3P//zP
vZ2dnfcGg0EYDAYoioJQKIR9+/ZBUSr2ZqlUYupBbWcuZxUsJaEE1LWoDTXYpCaMRiPMZjMcDgfz
MU9MTCCZTKJQKKCtrQ3RaFTf1tZmxxrVxEoA15Pclzs7O98yNzcHvV7PLvhnP/sZisUijEYjBEFA
JpNhEYl6QDXa1ZcDe62DJZ1Hq9XCZrMxXQwAhUIBo6OjDGBZlnHfffd9dK0AL5cXUQuu8dChQ4fa
29u3z87OQq/XswsNBAI4c+YMKrFIsMgD2Z08z1f5aNUg0fva10b2qfcvd66lfq/RaKDT6cDzPIuQ
CIKAcDiMZDIJm80Gm80GQRAeAPCP8yAXUO1lWxPAapcjSe5r7e3ttwUCAeh0OiYVPM9j//79ACqB
yGg0Cp1OB0mSWKyM4mWrAe96PICVziGKInQ6HbRaLURRRDAYRHNzM0qlEqampmAwGOB2uxEMBtuw
WA83FEhdTkXQLE23d+/eIx0dHbf5/X6IoljV3bLZLE6dOsWkNBqNQq/XI5PJMCtiqVG+kX3XevxS
G8dx0Gg00Ov1TBCCwSCbbJDfpKWlBYlEQtvV1dWKBTXR8EBXD+BF0nvw4MGeQ4cOgef5RTdw+vRp
lEol8DwPSZLAcRyKxSKKxSIkSaqyJFaaiV0PQBsFm+M4aLVaGI1GGAwGpNNppNNpxONxpuKi0Sic
TicAoK+v7yNYkOKGzdulDlT7GAxarTY9Oztb94ZJ95L0tre3o1AosOkxheDJVFvOilgNQI08gHrm
HL0vlUowm80wGo2w2WxIJBLQ6/UIhULMLxGNRlEqlUgP78aCPcw3CnIjKkILYDwWiy26kVKphImJ
CTaQRaNR+Hw+5HI5Bm4ymUQ6nV5kBSxl065Getcq0RzHwWKxwGAwwGAwIBaLMYlWB2DJzHS5XEin
083zAJMeJgNgzQAzkP1+/4FcLse8Y3Th4+PjKJfLlOyBQqGApqYmNqeXJAmZTAaxWAzJZHJRKL4W
7EYltN62GrAFQYDZbIbFYoEoishkMohEIiiXyyx+R3ZxJpOB0+lEKpUSu7u727BKc205gClUUv7+
97+/j+d5TE9PV93A1NQUUw+pVApAZXakKArTvZIkIRaLIZVKVamJWjDUYNd269XYt8s9HPoPQRDg
crlgMpnAcRz8fj+i0SgKhQKAiu+aAJYkCRaLBTzPo7e394/nASY1sWJbzg4mgEsAijqdLhcMBvXd
3d2Q5UruQTgcZuqBgokajQaKspCPIEkS0uk0DAYDLBYLuym6WTW49H6p71b6fqnv1K+iKJKPAcVi
EYFAAJFIpMqdms1m2cOhafN84OBeVEswbUuaa/WegjonoIyKNz/Pcdy0Wg8rioJoNAoAzO9LegwA
eJ6HLMsoFArIZrOYm5tDIBBgofPlpHA1/onlBsTaHgIAer0eNpsNHMchnU5jZmYGMzMzyGQyKJUq
mVXqsFahUECpVILVakUul2vBwkBHUrysqlhJRTCAZ2dnX6OEPLrBZDLJVEQulwOAqgwdnU4HQRCQ
z+cRiUQYwKsZqJZ6EPXAXk6lKEplYmE2m9lEKJ1Ow+/3IxAIVB2vDoRSb3Q4HMhkMprW1lYnFuJ0
K7blDqIslyKAwk9/+tPnBUGA3+9nf1wqlcBxHJtqkg1M0muxWGA0GiGKIvOuRSKRKrONgFoOoHoP
Yin/RL3jgUovM5lM0Ov1yOfzSKVSmJ6eRjKZxNzcHDsGqGQDMSmbB9hqtQIA+vr6Hke1BK8ZYGBB
igvZbDar1WoLc3Nz7OYorVR9UdlsFhqNBqVSCaIooqWlBW1tbbDb7dDpdMhkMqw71gJaC3YjA9pK
YAMVdWUwGJj/JJvNIh6PY3Z2FtFoFHNzc1AUhU3na92r9NloNEKv19+P6hndsm2pQY6UFg1yBVT0
cCAajXaoL5wkmJw5iUQCVqsV4XAYkiTB4/HAZDIhmUxCURSmTvR6PXQ6HQCwpD0CRw1S7b7a7+oB
qv6O53lotVpYLBY2VhSLRSQSCaRSKQwNDUGWZQiCAI1Gw35H90W9sVwuw263I51Oe7HYN7zkQNeo
BBcB5KPR6FFJklg+GQ1oAFjYO5PJwOFwoFAoIJlMQqPRoLm5GW63Gw6HA1arFXq9vgoIAnctplc9
laIGSavVMp91oVCAJEnMPpckCSMjI0w4SIIpe57jOPbwFUWB1WpFJpPRGQwGM6otiSVbIwDL8wDn
XnjhhZ9wHAeaNpOrj+d5iGKlM8RiMWYG5XI5BAIB6PV6tLe3w+fzweVywWq1wmAwMC/Woj9dBtDl
VEXtgKbuJTQRKpfL7PXw4cPM+gEqJibHcRBFkS1PIIDL5TKlVuGBBx54H66DFaEGuASgEAwGE1qt
thgKhSDLMrNpOY6DwWBgXVCWZbS2tqJcLiMQCCCdTsNiscDr9aKlpQUWi4XNpCwWC+x2OwwGwyKw
65lby+2jHDRyQ1KXz+fzyGazTKI5jsPExAQuXLjAwFWrOrJ+CGTqFTRQGgyGh1CtJpZsK000gGpr
IsdxXCgWi7XJsgyHw4FwOAygkmsQj8ehKArGxsbQ1dWFsbExcByHkydPMum12WwgNQOgamCRJAmJ
RAKyLDOPXC3Y9J5eCRigMomgjc5RLpchiiI0Gg3MZjNKpRISiQT27NnDfqsolZRWsoPVlg/9D6ki
i8UCSZI65gGmQKh6AWXDAKuBLmN+oEun0yc0Gs0fKIoCu93OLpJSpKLRKGZnZ7F9+3a0tLQgFAoh
m83i4MGDePzxx+F0OuF2u0G+DQKAJKmtra3KdagoCluLQWCUy2W2uoi6NPUkMh9JDWg0GjQ1NcFu
t6NUKmFubg7PPPMMUqlU1f/qdDom5RaLZdGgR0CbzWZEIhEjAAMa8EmslJu2KCYXjUZDPT09f0g2
7sjICBupp6enUSwW4XK5sGHDBng8HibF6XQac3NzuOOOO9DU1ASfz8e6IHVpvV7PdLPBYGC6nLIi
NRoNtFotdDodRFGEVqtlIKiBpaRDnU6H5uZmdHV1QafTIZFI4Itf/CLGx8fZ/5Lj3Ww2IxaLged5
bN68GTabDXq9ntn3JM0ajQazs7PYsmVLYHR09AxWCCE1MhtRD3T58fHxoE6nK4XDYbjdbjYwkOM6
k8lAp9Ph9ddfh8vlwqZNm9gIPT4+jm9961vIZrMQRZHl5TqdzqqRXm3oq8HX6/UsBEWDD0k3+Z3J
SjAYDPB6vdi0aROcTifC4TA+9alP4eLFi1X6lvQqNcpL02g0EEWRXQvpfDrebDb/Aapdl3VbI4Mc
86qh8rRyHMeFyYfa0tLCLrSlpQUAmE81nU7jnnvuYTaoIAi4evUqnn76aQwODkKr1cJsNsNut7OE
vFwux9RHNput8srRewIynU4jmUwiHo8jnU6zLu7xeOB2u2G32yGKIo4dO4aPfOQjGB8fr7JvAbAH
lk6nwfM8WlpaWJxuERjz48B8Xls3qlOq6ppsjYY+quzhRCLxOmXsdHR0sEHH6/UCAEZHR8FxHA4e
PAi9Xo/du3ezUVkURSQSCXz605/GN77xjarRnfIUaNEh2auZTIbp5UQiwZZ9BYNBTE9Pw+/3IxgM
olAoMGmnWeNf//Vf44Mf/CDC4XAVuKS7LRYLtFotstkseJ6Hz+djvUU9U1VbL+VyGel0mmzhZSW4
kfzgRZmUkUhkrqen5w+NRiPcbjfTs3q9HtFoFKlUCj6fDx6PB6lUClu3boVer0cgEKia9V24cAEv
vvgiyuUyNm3axHwaFEKniUEmk0E8HkcymUQ0GmWATk5OYnh4GADY2maLxQJZlvHKK6/gy1/+Ms6d
O8d6GOl86v5GoxFarRaFQgG5XA4OhwO33XYbTCYTdDodc2bRNQMVX/Hx48eh1+v9k5OTzwHIYEEP
rxlgYGHVkC4ej4v33XffB2RZFlwuFzKZDFKpFJvzBwIBxONxuN1uJJNJtLW1ob29HRzHIRQKsYtW
lIpj/ujRo/jZz34Gv98Pg8EAs9nMltCSyiC1QSEoUg3ZbBYGgwFGoxGpVAr9/f347ne/i1OnTjEH
uhpcGhh1Oh1LYw0Gg+B5Hjt27IDb7YbRaGS+bJpscByHeDyOgYEBeL1ef39//58AiK8EcKNmGodq
v0QOwFwqlfKVSiV0d3djZmYGANDc3Ay73c6is1arFT//+c/x5JNPoq+vDzqdDqdPn2YXTrpQkiT8
8pe/xJ49e6DT6dDT04OWlhY4HA7mxFe7EwlgUhWxWIy5TAlUNbhk6dBmsVig0+mYT9vhcMDn87HB
2u/3V0luLBbDsWPH4PV6Z/v7+z8NQAKQxwpJKI1WPFnkgI9EIoctFstjxWIROp0Ora2tzO33W7/1
W+jv78evfvUrfOhDH0J7ezuee+45/Omf/il27twJq9WKo0ePQhCEqhkTgZ3NZnHixAnmmFGvT67n
E64FVd0IYIPBwEw+k8nEkmEymQxEUcQdd9wBs9nM1tCRNxCoDNqvv/46vF7vdH9//18BiAJIzoO8
7PKCRtdoLNLDk5OTs729ve8nu9Rms8Hv9wMA62I06bDZbLj77rvxk5/8BHfffTczzVKpFEqlUl2Q
1RKoBo4+19vqfU8D2byrkTnczWYzpqamAADd3d3YunUrzGYz9Ho9/H4/+30sFsOJEyfg8/mmBgYG
/gbAHIDwPMgZVKSYFpkvAnk1AGMeYAGAVpIk3e7dux+XZVmgmQ8ANjA0NzcjGAwiEomwBYgPPfQQ
fvSjH2Hr1q1wOp1wOp2gZbVk+JOjRQ2S+nO99+qBiN4LgsDigBSeJ5AtFgtmZmZQLBbhcDhw//33
s4cQi8WYyRaPx3Hq1Cl4vd6rAwMD/xvALIAggAgWJFi9UHFRW+0qI6r3oANguOeeex6QZdlhs9mg
KAosFgvTvYIgoKWlBdPT07h69So2btwIv9+Pd77znXjppZcAAO3t7dDr9VWGPtmlaqlWb2RPE5Dq
jY7R6XRMl6pfycHk9/tZIPbBBx+Ey+Via/kmJyfZgHby5El4vd6rR44c+SIqkkvSmwCQxYJ6AK5R
RRC4VdPmjRs3Nul0uj6bzcYOslqtiEajzCvV3NyM6elpXL58GZ2dnchms+jt7WWDWldXF2w2G5vy
UhhK7REjZw1JeS3oaoDJhtXr9Swt1WKxwGazwWw2sxC9VqvFO97xDmzYsIGZZcPDwywv7cyZM/D5
fKNHjhz5WyyWXDW4yyYBrhVgEYBuaGho9i1vecsTZFsqisJuMpFIsCm00+lEIBDA8PAwHA4Hbr/9
doyPj+ORRx7BK6+8gtHRUXg8HpYpT0kr6uUHNMDRK9WGyOfzAFDl/yVQyS4myR0bG2PZnw8++CC6
u7tZ+tTY2BiSySRisRjOnTsHr9c7cvTo0b9HRWqDqC+5K2ZYrhZgqAFWFMVw7733vl9RFA35EhRF
YY70TCYDnudhtVrR2trKVvOMjIzg/e9/Pw4cOICtW7eir68PR44cwdDQEHPskCOGvGdqS0IdMyNn
jdFohNVqhd1uJ58trFYrm4IPDg4ilUrBYDDg93//97F582Z23NWrVzE7O4tYLIbz58/D6/UOHz16
9CuoSO4cKpIbR0XnFhoFd7UAq4GmnDXDnXfe+TuKojSR9NGm0+lY/I0kuaOjA6FQCLOzs9i/fz92
7NiBzs5OHDp0CD09PbjrrruQTCYxMTHBkvDU1oDa+0YqwG63w+12MyA1Gg1be2E0GhEOhzE0NIRy
uQyPx4P3ve99aG9vZxWtrl69iomJCUSjUQwODsLr9V6qA25sLeCuBeBF5prH4zHabLZ7KTSjBlmv
17NwPdmilBkUCoUwODiIM2fOYPfu3Whra8OxY8eQzWbh8/nQ0dHB0vpJUkkXk7uSZoLFYhEmkwlO
pxN2ux1arRbRaBSXL19GNBqFIAjo6+vDe9/7XjQ1NTFr4vLlyxgfH0c4HMaFCxfQ2tp67tixY/9n
HtzZeXBXrRZqAVstwASuBUAzgA1PPfXUXqPRyOn1+rr2aS6XQzqdrhqY4vE4jh07hnA4DEVRYLPZ
8Na3vhXbt29HOp1mOQvkYKGcXdLJtWF2qgmhzvHleR5tbW146KGHsGHDBjaLUxQFJ0+eZD6NS5cu
wePxnH799defqQPumiT3WgDm5gE2AmgC4H3qqad+odFoTBSXqzcBUBSFpSSpR/+ZmRmcO3cOwWCQ
6VyLxYKNGzeiqamJRaBpQMvlcshms0ilUkgkEiwnjvIs6D+9Xi927dqFzZs3s0x2QRCQTqdx9OhR
pNNpBAIBjI6Owu12Hztx4sR3AASwMKCtylpYqq22OGhtnC4PICdJ0mg+n+9NJpOwWq1M/9bOsPR6
PRusqLW3t6OzsxPxeBwjIyMYHx9HOp3G4OBgVbARWDwtJtVBzeFwYMuWLejt7YXH42ETFzLxLl26
hEuXLkGWZczOzmJsbAwul6v/xIkT38WCnRvDdQIXWNsKcvUgZwXQvHPnzrdv3rz5LwuFgjuTyfAG
gwF2u53ZngSIGqjaCYN6YpFMJhEIBBAOh9nMinQtUFl+RZEHp9OJlpYWdHR0wO12L3JJ8jwPv9+P
wcFBpNNpAMDk5CSmpqZgt9tfPn369I9Rkdo5VKa/pBauGdxrAZjUhAmAA0DL/NbU09Ozfdu2bb/H
83x7NpvVUcIGLYkiB4raOqidPNTO0GqnyPRw1FNj9UyOdLPf78fly5cZsIqi4OrVq7Qa9T/Onj37
7/Pg0iQihYrk0vT3msAlsNb6GxEVKbagArJz/tWKCvB6o9Fo3bVr14NWq7W3WCza8vk8R5MASj6h
Rk4jshBqgVYDV/sdAa4oCuLxOAKBAGZmZlgYnjxwV65cQSgUgk6n+8ng4OAvUBnMwlgAl3wLpMOu
CVw1WGv5HUmxDhVAzaiAbUJlADSisirHMP+q7+vr6/P5fLtFUfSm02kNeboIbAKQwFa/qrs8mYFU
5U+SJMTjccRisboJKeVyGePj44jH4wrHcd+/dOnSflSkNoQKuGlUfNzXFVwC6lp+R7M6Alqv2nSo
gEsAG1XfGdra2rw7d+58WK/Xb5IkyVgul9m01mAwMImsTfirt0+dWVkvd21kZASSJCmSJP3zlStX
DmNBLcRQkVxyOV5XcNVAXctvadCjokgEOIFOGwFtQDXwBlEUjbt27XpHU1NTX7lcdmQyGZ58thSq
p1YLsDors14u2+joKPL5vJxMJv9xcnLyJBYkN4aK5N4wcNUgXevv1WFrWkNWC7gWC2CTJFOGDG06
APrW1tbm3t7eh41G4+Z8Pm/M5/McJU+TCQgslurayO/o6CjK5bIci8X+bnp6+hQWbNw4qtXCmgvP
NQrQ9TyPWn0Q4GoJr5VupjZQLeWkZnS9vb19Pp9vt0ajaZUkSUe+Da1Wy/J3a3Xu8PAwRFEs+/3+
zweDwSEsBpck94aBWwvMjThnPbDVgBPYJN1q3a0GnvbrXS6X+4477njQbDZvLRaL1kKhwFEuBK3X
GxkZgV6vL165cuWzsVhsDBWVEMJCFPimgKsG4GadfylVUivdjQCuB6DbtGnT5k2bNt2n1+u78vm8
YX7KXRgdHf3LZDJ5FdWSSyH2mwIu3fDNbI1K91KDZS3gaunWGgwG3e233/7AhQsX/j2Xy4WwYOMm
sABuEQug3lBwgZsP8HL/XU+6yQwk0LWoHiwJbB0WFqaUUZkwJFGR2iSqJfeaZ2erabcSYHWrBzaw
WLoJ8Fp1QhuPStcvoDLlzWDB3aguvHzT2hsF4Nq2nHQvpU7UlUgoE5Sk9paASxf+Zmj1dHct2PSe
0m3V2y0Bly7yzdaWUie1ayXUoN4ScIE3J8C1bbl7uGXArrf1tt7W23pbb+ttva239fZfub1RJhq/
sZOFdV7lG9zesLzKqLgfqSZDbSG4uuuC34jtVl1kFbjEqxwOh80XLlyAVqvNarXaM+l0+ut//ud/
vhfVzIVLsReizudb3m4FwGpwtZ/5zGe8TzzxxGmtVms0m82YmZlhGefzqU+KTqcLi6L42sjIyOe/
9KUvXcGCf1cNOrDYe3bLAb8VMTlaCqZ9+umnNz/xxBMDGo1G19zczPgsKPQei8UwPj7O1k/MLxEo
ALgiCMILZ8+e/dbevXtjwWCwEAqF1AyG9XzAv/H+4Cpw/+Ef/qHv4YcfPigIguj1emEwGKpKdNFq
ImpUypHSWbPZLIrFohIKhSS9Xn8+m81+9Tvf+c6rfr+/MDExoQ4RUcaOFqwPSwAAFStJREFUerHg
b1RMrjaPTftP//RPu97+9re/xPO8sGHDhqqi++q0KKpNTPUu1es9FEVBJpOBRqNBMplEKBRCOBwu
5/P5QLFY/I/vfve7f9/f359EJYpcT7rV7U2fF8GWfj377LMP3HvvvXsA8D6fj4FLGevq9CdJklga
FNWBByrSTGVl1Kv1aW3x1NQU1aZIKYoyMD4+/oWvfOUrFzFfqhfV+hu4garkRgK8CNznnnvu0b6+
vu8Vi0Wuvb2drYWjdc60kIXWYFAlbcpsJwmnwh1UQYVYBChfmBYyzs3NYW5uDtlsFoIgFEVRHC2V
Sj/55Cc/+TVUwKYElDc3rzIA3fPPP/+R7du3fy2Xy3E+n4+tm9BoNKyyCRGaUgEOdQpqba009UJE
AOxBEdDqVaGkQqiWPMdxiiiKEQAHjh079vQPfvCDEN7MvMp79uz5bzt27PhbSZK4DRs2sAXbAFhx
jWQyuYhnuV5ucO1nArvqAlQF59QPQaPRIJ/PIxaLMfrL+ePzgiC8OXmVX3jhhc9s3br1f0qShNbW
VpatzvM8o9+NxWKsSl9tXWF6VYNYD+za76jsF50TAFtxSomCilIhuaJqKfO/u668ytfTF1ELrv7l
l1/+393d3Z9Ip9PweDxVRfJJR6ZSKVZIrl5CNbV6VU6WexDq89FSg3K5jFwuxwreiaIIt9sNl8sF
oFI5NhwOC4ODg50cx/0VgEfn/16dz7aqdkN5lbu7uz+RTCaJl40tbqHa6Wpee7XdWy+heql9K9V6
J3UhyzJyuRxCoRCmpqaQyWRYfXb6ncFggM/ne3PwKvf09PxZKpVCU1MTq8NAtdOj0SjS6TRTC0vV
YAcWLw1YqiJ27SRFrWrIyqDVpnNzc7h06RIjIqFVotTe8LzKXV1d700kEnA6nfj1r3+N5uZmxpEZ
DoeRSCQWFaIHFnf1pXTtanQ0fab1dclkkj3kSCQCt9tdZYkAgMViwdGjR7m3vOUt/vPnz18Tr/K1
6OBFK+8PHDjwg02bNr0rHo/D4XBg7969KJfL6OzshKIoSKVSiMfjbAKxEniN6tql9qn3kxQbDAak
UilwHIcrV64AAO644w5oNBrIssyqAsxTUT4G4EfzOC3U2l1Fu668yps2bXpXNBqF1WrFvn37cOHC
BezevRtarRapVAqxWKyKJqJeN19Kr9bTxyuVJK9VOYIgsJJe2WwWWq0WFy5cwODgINPHpLJaW1uR
yWTeeLzKVqsVR44cwfPPP4+dO3eiqamJlRmg2Vk9yoaVBrGV2AhqvwPqr0KiOj40/eY4DmfPnsXE
xEQVyCpeZTPeCLzKkUgEZrMZgUAA//qv/wqTyYSenh7IssxqTxaLxesqoY1Ir3ofNapERQvMy+Uy
Tpw4gWg0ygrhdXZ2olQq4dFHH30MDZSxvR4A1wO3ile5UCjgmWeeAcdx2LFjB0wmE1vmWkv/uxYJ
rQfaUmAvdS4qq2A2mxmHMhXQP3XqFLtOURSJ++MR3ATi6kXg1vIqy7KMvXv3YmpqCqIoor29ndUD
pupRa9Why0n5WqSdCoNSkQ5BEFAul5FIJDA6OsrUhMfjQSaT2YhqPs9V6eHrwqtMNXj27dvHShTY
7XY2gyK9u9LNr3QMsPZJSK1JaDAY0NTUxCpP0X9PTEwwn4jX60UsFtP7fD4rGqR1WC3A9SS3Lq/y
888/z2hzHQ4HBEFgtc9qde9SQBKA9b6vtQrqqZR6E49651GUShVrqk5lMpmYaiiVShgbG0OpVEJ7
eztkWcbv/u7v/gnWQJi6EsC14BoPHTr0q46OjrtnZ2dZcSFFUap4ldWF50m/1VZNbaRbq8FeTlqX
+672HOpjOI6D1WqFw+Fg1BN0TCgUYuyP8/U1H8QC3eR1kWC1y1HNq7w9EAgwcOmCiVeZPGQej4dJ
71LU68tJ6HJSvpJKaXSwBMCKh1Ixu3A4zL6fnJxEuVxGc3MzMpmMFwsSvCo9fM28yplMBqdOnWLT
zGQyCZfLxYrak9nTiA5dChg1aMudo9EBUVEUVrCZSia43W7GyqUoCpsUtba2IpFIaG+77TbiVV7V
hOO68ipTBWqSWGIRUIOyEqCr0av1ztuIZNNG/BnEFZfJZJBIJNj30WgUzc3N4DgOfX19f4KFTKOb
x6t89uxZVjeHaH9p5kaUOmruuNVI2lrt4nrH1H4HgNVTM5lM4HkeDocDgUAAQCX+RyVqnE4nOI67
D/X5PNcEsBrkhniVKaLb1tbGyEIotlZvBreaycG1HL+cFJPzR21ahkIh9j0JiNvtRiqV8mAhZ45X
YbRmgBnIjfIqF4tFWCwW5sym6DCFb5YCqN7WKKBLmWH19gELVgXpYKqCRS5UIkChMSWTyRDA4rZt
27yoTkZcsV03XmWqTWY2m6tUhCRJSCaTVcHMRkf+1Uhoo3YxAc3zPKN5MBgMrHQjqToKpubzedjt
dgiCgB07dnwYDdKcrQZgNa9y1cWq2VUkSQJQKZRMwBK/UDKZrIoarKXL1wO29ng690rnohA/1XdP
JBIAwPIvSFg4jmPOIIvFAkVRdmOBuLohCa7ncFeHqWt5lbvpRgCwJ81x1bzKkiRV+R7U9dFq61Cq
B51G96k/1+ZIqB9ivXORQDgcDpjNZma7Uy9TlIrpSQBT+MnhcCASiXhUAK/I5wncAF5lKqqcz+er
qNeJ2341Xb8RlbKSh079HQD2wF0uFysZFgwGmd7lOA6SJFWx1ZTLZcwz3mh9Pp8Tq/AP3xBeZY7j
WK3fbDbLql6n0+lFlLrLmVK1A9NSZtlq1I0gCIyCuFQqYXJyEpFIBIVCgeW7kV0PgPUKu90ORVFw
9913/zEWArwrmmrXnVc5l8ux2mayLCOfzyOTyWBubg6zs7N1U6LqSXEjYNeT/KUsDAKLrAYAjBl8
dnYWhUKBUZyRsKgLQAOVAVyr1b4Nq+BVXuoAysuqx6vMLrq2SioApFIpWCwWFAqFqlJbRBRNCSD1
gFmNhbHU98uBTzE5rVaLXC6HZDKJ6elpBINBAJVIR22uG5V4JD1cKpV8WOwbXlKKrzuvsiRJcDqd
kCSJFaKnrpfNZhGNRiFJUl3q9UYsgHoSqj4HvVefA6iYZRQqIs7nmZkZpFIp5kmjSYe6ECkNdLIs
w2azIZVK6ed5la8r7e+yvMrEDACAMYMT2VJzczOjXtfr9Yx8b7XU68tJ8nLqBgAjTSGmhGw2i0Qi
gWAwiEQiwQZoYqQhmgqqUUz/QVx173znOylOd/N5lQuFAqNujEajcDqd2LBhA9xuN2M7VJNIq0f3
pQaxpfT0UuqCzkngEn8RWTtqAsBgMAhZlquofMxmcxWthPo651ljHkY17e+aAFbr4VpeZchyhVeZ
GoENABMTE9i0aRNCoRBEUYTH40FTUxMcDgcsFgsrfE+tlpi0kZnbcjoXWLCDqRy5oijMbCSWRUqd
Vfl9wXEcbDYbA7y2J1mtVhQKhU7U57dfFcBqoKt4lbPZLBSlPq9yLBZDMBhkjuyJiQnodLoq6nWb
zcbofdXdUN2Wm+7WUym1D4LITOhhEsMiZcyXy2XmVCdQZ2dnwXEcmpqaWHSm9n/NZjMkSVLzKi/b
VgNwCUBh3759P1YUBXNzc2hubmYHOZ1OAMDc3BzzovX29mJqagrxeJzR7bjdbuYDMJvNrLY70esQ
aGrwVrIe1JJLwBDRlCzLjM2W53kQ10c4HEYymUShUGDJKESH2dbWxnSw2hMoyzKMRiOKxSLe9a53
PYIG/MPXnVdZkiRGK+lyubBx40YcPXoUpVKpit/ebrczZ7fL5UJzczNcLhcMBgP0en1VMX012PUG
MTITyf1IDDIU1S6VSowJURAEZDIZnD9/HoqiMM4NmqFaLBa4XC6WJF7rpAJA1tG7cat4lclWzmaz
uPPOO8HzPPbv38/USldXFzZs2ACHw8EYs1wuF3w+H2677TZ0dnbC4/GwkuMk3TS68zxfRYVGFgKZ
jbSYhqa8Ho+H0ZoVCgXs37+f0QpTrtrk5CQEQUBXVxdbP1JLc0mv8wsme9AAr/JqaH8ZQdT27du7
FUXZQjzKMzMzLCtxenoaqVQK7e3tuHLlCnp7e+FwOHDx4kUEg0H09vYyRnD1CiHSlwScXq+Hw+Fg
zAS0v/Y9gSrLchVdMPmpPR4Purq6mNfsueeeY94zQRBYggzRA99///2M3y6RSCxa4UQ+mGQyqR0b
G/smqql4FrU1EVe/8sorP5TlSni7ra2NqQmLxQKHw8GSTVpaWjA0NASfz4d77rkHV69exfe+9z1G
1dvU1ITW1la4XC42vVa7NckxQ12fnDOUGqDmsifLgLKIjEYjNm/ejI6ODtjtdkQiEXz961+H3+9n
52hqaoKiVPzaiqKgtbUVHo+HSXAmk6lSD7S89+TJk8jlcn40EGG+YbzKiUQCTU1NSKVS8Hq98Pl8
4HkeY2NjOHnyJLq7u5kUkxTS4EicRWQvE4gUNaH3lJZFXj5KfCG+UNLzQ0ND+MIXvoBUKgWbzQa9
Xg+DwQCn0wmj0Yjjx48DAN72trehubkZWq2WsZCr3aGxWAyHDx+G1+v1v/baaw3xKq+WlZbUhHHX
rl0PF4tFq9vthtVqxdWrV8HzPCwWC8ti7+jogNVqxalTp9Db2wufzwetVoupqSkMDAwgnU5j06ZN
VYsI1fqTACfblfYRUZQkSexhZrNZaDQaWCwWOJ1OWCwWlEolfPOb38S3v/1tyLIMj8fDFsC0tLRA
o9Hg7NmziMfjaGtrw/3338846aamphjRCVCh/h0YGIDP55t97bXX/gcqtDwxLOb2XBPABDLTw1u2
bPEJgrC9ubmZJTQTpZndbsfU1BSmpqZw1113oaenBwcPHsSdd96JtrY22Gw2hEIhjI+Po7+/H4qi
wOfzAUAVrRktUCSHeDqdRjAYRDAYRCgUwujoKK5evcocOUQtqSgKDh06hK997WsYHh6GwWBAT08P
nE4ndDodXC4Xm3icO3cOPM/jPe95DyPJTqVSCIfDACrWSzgcxpEjR+Dz+ab6+/s/iwWCE+I9WpKZ
9obxKheLRcRiMczNzcFms+Guu+7Cnj17cPfdd8Pj8cDtdiOTyUCSJIyOjqK/v5+RmWq12ipue5Ji
SuImCSbQKfSey+Vw+vRp/PSnP2VZ6zabDTt27EBTUxN0Oh3LgTCbzXj11VdRLpfR19eHnTt3QqfT
QRAElmEJAOFwGMeOHYPP55vs7+//PBZqwkdwq3mV51fAw2q1olgs4h3veAd+/OMf4/bbb4fT6WT2
JjnpQ6EQLly4gDNnziAQCCAWi1XpV7Jrs9kscxqRGrly5QpGR0cRCoUAADqdDp2dndi8eTNsNhub
oouiCKvVildffRW0xOw973kPDAYDRFHEzMwMIpEIgIpaOH78OLxe79XDhw8TabWanbaWh2NRu2G8
yuRJm56extTUFDo6OuD3+/Hwww/jpZdegizLjFbSZrMx1yDdKHVTv9+PqakpTE9PY3p6GnNzc4jH
48hmsyiXy8xfQLkNWq2WOZiamppgNptZehQlXvf398Pv98NsNuODH/wgUw25XA6XL19mauH48ePw
+XwTdcCtpUQDlojL3RRe5ampKQwPD6OzsxOSJGHHjh2QJAl79+5FV1cXrFYrG+jIG0fcGGQb00Yq
RE1wTTaqVquFzWaD3W5fRP1LhFQDAwMYHx+HVqvFBz7wATbwchyH06dPo1AoIBQK4eTJk9iwYcPI
4cOHvzwPLundNw6vMjm5XS4X/H4/RkZGYLVasW3bNoyPj+Pd7343Xn75ZYyMjKC1tZX5awuFAjOT
SE+rg6iUCkCOJYqnGQwGlvdLJprZbGaO/wMHDuDKlSsM3C1btjCH07lz5xCNRhEKhXD69Gl4vd7h
w4cP/60K3DXRUN5wXmXKPyBe5fHxcYyMjOCP/uiPsH//fmzbtg133nknXnvtNZw/fx6CIFQ5fmh2
pjbVCHCaZRHVr9vtRktLCwsLEbilUgk///nPEQwGYTQa8dGPfhRbtmxhE46LFy9iamqKgevz+S4N
DAwQaTWBuyYC1dUu6iAdbECFoK/tE5/4xLMajWar2idBWywWY5IsiiKy2SwGBgYQi8UgiiIee+wx
7Ny5E4cPH8bWrVvh9XoxNDSE0dFRZLNZFjGhACtJMS1JoDwMyreQ5UolFLKDRVHE8PAwzpw5w0zB
D33oQ3C5XGxQvnDhAoaGhhAKhXDmzBl4vd6hI0eO/CMW6NajWCNpNXCTeJUpKYV4lcvlMsLhMONV
3rVrF7xeL5t8tLe3Y+PGjTCbzSx2Rw+NdLAoiswUTKfTMBqNcLvdLM2JbOzp6WnmY3jyySfZ9zzP
48yZM7h8+TLm5uZw7tw5tLa2nj169OhXsUCges0cn2uR4DXzKqtLwMTjcRw/fpzxKtvtdtx3331s
ACSnETWK7JJ/lvQ9BSVJjVB1ExosOzo68Oijj6Kzs5PFDguFAgYGBjA5OYnZ2VlcvHgRra2tJ48e
PfrPS4D7xudVJsc3AbMUrzJQWYzd1dWFlpYWxo5IKzPVCYXRaHQRrzJQ8SF3dHTggQcewO23386I
WXmeRyKRwK9+9SsWVR4eHkZzc/PR48ePfxuL7dxrAnctANNvSA/bAbR97GMf+ybP870Us1qKV5k8
YGS/qql+4/E4RkdHGa8y+zPV70lV1O6n93a7Hdu2bcPdd98Nr9e7KOI9ODiICxcuoFwuM6vG5XL9
WsWrTKYYsdO+uXmV69H1iqK4LK8y6WH6D5fLhdbWVnR1daG5ubmKPpjcmtPT0zhz5gzS6TQUpUL9
Ozk5CZvN9st5XuVaOzeHa5TcawWY1MQ18yqTDa0GuJbqV/2eHoxa+tUPiT4rioKZmRkMDQ0hlUox
vT0xMQG/3w+TyfTv87zKc6im/v3N5FWmCAVZHuq8BDWAAKrAJMBp9VM8Hoff78f09PQiXuXx8XHM
r0798blz515ENYGqGtzfTF5lUiHqabGaV5kknUI3pVKJOX8SiQRisdii7E2yPsbGxpBIJBQAtbzK
UVTA/a/Dq0xSDDRWZqY2nE/fUZhnfuKiSJL0jStXrgxgnVe5cV7l5TKAZHkRr/IJLBCorvMqN8Kr
vFTi4Dqv8jqv8nU5Zz2w13mVb+D5l1Il67zKN+D/lpPudV7lG/Df9aR7nVf5OrV6YAPrvMo3rC0n
3Uupk3Ve5Wto9XR3Ldj0ntJt13mV19iWUifqLEcF1aDeEnCBNyfAtW25e7hlwK639fab0f4/eMeF
CKal3UwAAAAASUVORK5CYII=
endef

define RICOCHET3K_MANUAL_B64
JVBERi0xLjQKJdPr6eEKMSAwIG9iago8PC9UaXRsZSAoUmljb2NoZVQzSyBtYW51YWwpCi9DcmVh
dG9yIChNb3ppbGxhLzUuMCBcKFgxMTsgTGludXggeDg2XzY0XCkgQXBwbGVXZWJLaXQvNTM3LjM2
IFwoS0hUTUwsIGxpa2UgR2Vja29cKSBIZWFkbGVzc0Nocm9tZS8xNTguMC4wLjAgU2FmYXJpLzUz
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU4KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjIy
MDY0ODM0KzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMjIwNjQ4MzQrMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAz
MDAKL0hlaWdodCA1MzkKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyNjEw
Nz4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMAAwICAwICAwMDAwQDAwQFCAUFBAQF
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
Lr/wJX/4ijztM/59Lv8A8CV/+IrOBpTR7SXZfcv8gNDztM/59Lv/AMCV/wDiKPO0z/n0u/8AwJX/
AOIqhRij2r7L7kBf8/TP+fS6/wDAlf8A4ijztM/59Lr/AMCV/wDiKoUYo9o+y+5f5AX/AD9M/wCf
S7/8CV/+Io87TP8An0u//Alf/iKoUUe1l2X3L/IC/wCfpn/Ppd/+BK//ABFHn6YP+XS7/wDAlf8A
4iqFFL2j7L7kBf8AP0w/8ul3/wCBK/8AxFHn6YP+XS7/APAlf/iKoUU/ay7L7l/kBf8AP0z/AJ9L
r/wJX/4ijztM/wCfS6/8CV/+IqhRR7V9l9y/yAv+dpn/AD6Xf/gSv/xFHnaZ/wA+l3/4Er/8RVCk
7Ue0l2X3L/IDQ87TP+fS6/8AAlf/AIijztM/59Lv/wACV/8AiKziaX0o9pLsvuX+QF/z9MH/AC6X
X/gSv/xFHnaX/wA+l1/4Er/8RWdS5o9o+y+5f5AX/P0z/n0u/wDwJX/4igz6Z/z6Xf8A4Er/APEV
n0UvaPsvuX+QF/ztL/587v8A8CV/+Io87S/+fO7/APAlf/iKoUUe0fZfcgL/AJ2l/wDPnd/+BK//
ABFBn0sf8ud1/wCBS/8AxFUOlNNP2j7L7kBbu78XEccMUQt7eMkrGDuJJ6sxPU9KpPKEOKSViqEj
g1XBzzWcpOTuwP/ZCmVuZHN0cmVhbQplbmRvYmoKOCAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVj
b2RlCi9MZW5ndGggNzA5Mj4+IHN0cmVhbQp4nO1dW68ct5F+n1/Rj7sBlmKxeAUEA9KR5CywCWBH
QPbVURwlC8lZKzawP3/Bnr6Q0/1pWD19ZkbyCYLkiD3NJovFun4sKsOp/0+nO939hyr+GS2pRCnF
7t3Hw88H8k554zpyrMi4zpBNyutkOzZklLMxdp9+PPz5d91Ph58PrIhcssb0/c7/Ou3l3ceDio46
FWI0nfI2UPf9t92i7dP7w7NvuXv/r8Oz35vu+fNnf3j4z1ed7r755uWrh4PunDadT7qjPIa/HVRy
JnUqceBOJW36Pk/bPr0/vP7Dw+HZ299PHdLcIemONHXGHXs8/aUZfpl/k39rTIS/5eG3bFL/W/Zz
v9Qpm//7/bfd+Oc0rldTD3YeF7t+ovP7NL1O4G03vZ18/baK0XOnYrKUaZLikfinjVOfP/zlw49T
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
GHP93FOZluohLtNi15XGxqJDozTEShriKmqaaOS5g84LHjzOv8QxDSxWiCTRmM/q8+Lj05o4FVIM
MUu5nNIhiZUPVAAGH+c3dOINimzjh6XHyZi4cViJ+vUsK+MFI4aj1tVxujF8N59XhqzxGWQxYepj
iSQXrA8VwdSjFo/lplgBPVCipQbPYvCaGK1pgCzlcUR4O4qjm3B4CjQgd/LNuqDqd5qlJY67xFaq
nK4WM2u4V5BekoMAkF7CnNAspJSSZdNyYPULwYO9gkTvKQG90BxBlk0TPtkIKu7TZCtOsZDqwrOF
5L7YyIaMfOB5Q3M0uq6Q9SxXeqtoQZVT1yRXUqC8FCuHxOpskvW6zE7oj2DpgfHKTexPk0HXhgJq
FLYF8yuv46Sa0kfbThwzF4LwjnzIdKU8sFwekXPAnUU6Bn4K+9LyoKajrInEN2W0DaDAQbPvKr6o
3JxN0t7UBhSGvVOixTFObGfH+JZ20cUN/MPDH55s//8HlU4/WQplbmRzdHJlYW0KZW5kb2JqCjEy
IDAgb2JqCjw8L0NBIDEKL2NhIDEKL0xDIDAKL0xKIDAKL0xXIDEKL01MIDQKL1NBIHRydWUKL0JN
IC9Ob3JtYWw+PgplbmRvYmoKMTMgMCBvYmoKPDwvQ0EgMQovY2EgMQovTEMgMAovTEogMAovTFcg
Mi41Ci9NTCA0Ci9TQSB0cnVlCi9CTSAvTm9ybWFsPj4KZW5kb2JqCjE0IDAgb2JqCjw8L1R5cGUg
L1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCA0ODAKL0hlaWdodCAyNjcKL0NvbG9yU3Bh
Y2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21wb25lbnQgOAovRmlsdGVyIC9EQ1REZWNv
ZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAzODY0MD4+IHN0cmVhbQr/2P/gABBKRklGAAEB
AAABAAEAAP/bAEMABQMEBAQDBQQEBAUFBQYHDAgHBwcHDwsLCQwRDxISEQ8RERMWHBcTFBoVEREY
IRgaHR0fHx8TFyIkIh4kHB4fHv/bAEMBBQUFBwYHDggIDh4UERQeHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHv/AABEIAQsB4AMBIgACEQEDEQH/xAAdAAAA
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
qM/vR5cRkLEMj1DVxW4Xq24h4V/pZj96G7vFPhkTpxBwr/S7H70eYkZBihXPTF7ihw2USBj7C5H/
ABvL/vwxm+J3D1DalN44wu6RsPfLA/0if2R5uRkGKC513xm9oOiy9LmaZg6pt1KrzCFsmcaQpEvI
pOhUgmxWux0ULi4v6RyjNuhbazzM6lG5JVck31MMoyGkkDZ//9kKZW5kc3RyZWFtCmVuZG9iagox
NSAwIG9iago8PC9UeXBlIC9YT2JqZWN0Ci9TdWJ0eXBlIC9JbWFnZQovV2lkdGggNDgwCi9IZWln
aHQgMjY4Ci9Db2xvclNwYWNlIFsvSUNDQmFzZWQgNyAwIFJdCi9CaXRzUGVyQ29tcG9uZW50IDgK
L0ZpbHRlciAvRENURGVjb2RlCi9Db2xvclRyYW5zZm9ybSAwCi9MZW5ndGggNDAyNDM+PiBzdHJl
YW0K/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8S
EhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAEMAeAD
ASIAAhEBAxEB/8QAHQAAAAYDAQAAAAAAAAAAAAAAAQIDBQYHAAQICf/EAGEQAAECBAQDBQMGBwkJ
Cw0BAAECAwAEBREGEiExBxNBFCIyUWEVQnEIFiNSgZEXJDOhwdHSJSY0Q1NicqKxNTZEgpKUs8Lw
JzdGZXWEhZOV4fEYRVVWY2RzdIOjpLK0w//EABoBAAMBAQEBAAAAAAAAAAAAAAABAgMEBQb/xAA3
EQACAQIEAwYEBQMFAQAAAAAAAQIDERIhMVEEE0EUMlJhkaEFInHhFSOBwfAzU7EkQmKC0TT/2gAM
AwEAAhEDEQA/AOTMN0Sdr1TlaXS5YzM7MKCW20pvcnqT0A6mL/wn8mViZZPt/E3LfRYOtyEuFoQe
qc67XI9BCPyXsOhFC9sNqU3PViZ9nMvJ3YaSnO4oetkq+4R05LNNy7DbDAyttICEC+wAsITlbJFq
OVykm/kwYHA71craif5rQ/RBj8mDBNrCt1kfFDX7MXeFEDpBklWYgjT4xLmyrFEq+S5hFWicRVdI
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
G03JypAsBc67CG+tVWXk3maWiZbaqs+24JBK0KUlSwLAkgEAAkbw9BvUW1+MMOJsMv1ipSU+xWV0
1cm26kZJcLKiu1iDmBSRa8KFnL5gd0sjTRhCnVSUTMYqkJWcqzzIamnpd91CFBKyUhICkjTTpEkl
Gm2UMsNJytNoShKbnRIFgL7xGFYQrypflpx/VQSwlrMGFXzBzMVj6XqO78OvSHbD1Dm6ZPTU3O1y
aqpeSlDSXkKSGQN7ArVvpfbaNJ5rvfoKOXQjnBpLXzPe5RlVJVUHVEsZ8t8qL+PW/wCaIjxSRLqx
VWwp+mhXYJfMH+dmAzI3yAjy212iccIZd1nB6kvJm0qM66SJlnlKGielzp6xEeJktNrxXW1S7dTK
HJGXSOTJlaSboJym+p8x8Y6qMv8AUXMKt+WRx1uVNTdSl+ln92JW9kzFweWr+bv5dPONCSblckta
ZpAu3UCFZJjbLY+799/sh+dk55VSWQ3WlJFWlyPxJWUpCDf/ABfMxqSUhVORLr5FdSSzPamRVcd0
267+XnHpKSOazuMc+1KimO2nKPb2TKgKKJjLbmJIv3b28ut99IcHEy4rjhMzTCBiJsjuv30SrTw+
Le3T1hWZkKsZJ8dmxAVez5YJySTgNwsXA8yBv6RvKkquusqKpWuFpdeS4pXZXACixBOx7nrFqSFZ
kWlGZcU6R/HqYb02f1KHra8zbuXsLC/6Yk6JDEeEsMt4xplbo8szPyUnLMvobUtRBSkkFKmjp3DY
76DaNKXp9fMhJJXJYjzCnTdx2Ny+a67DbRXl56WiQUCqVyiuPKn6FiKtsdglG2ZGZad5Tasqcy0g
pUAoa30vqdoirJuOWZcFnmZRMXYinsVydKnMRSj8pMVmYknmhKpSpxkZU8u4aBCrKOoI33hk4sUe
l0bEU9TqWJCnyreHUlLDocWQVTBJVcpVcX8z9kWA9iabdmHZdGAaiysvzEu3NNsLCmylIs8khobk
ixvuN4r92Uxa/TS6/L4vfeVSClS3Wn1uFXaT3bkXzWt629IyoJ47pYV/kubytqSr5PYT7dxElL8q
5ZmnCzKVJI+iVvdI08t/siq2C3z2bT0hbNVCfoVgn6BOn5Pp111GmsWZgCo4hw5U59x3DeIqkZ56
RZAeQ8lLQyKCli7Z0Gl/Xe0RtFNxCG2/3MxXdPb7gsPdWbJ9zz8PrtGsPlqyl0YN3ikSX2xUqD8n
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
P3xmZXmfvgwCxHqf86cMKvlxHSXP6M62f9aBTiChOeGsU+3/AMy2f0x5X3PmYy58zCwDxHqg5W6K
SFCqyZAVsJhGv54Mmt0gg/ujKm3TnI/XHlbc+ZjLnzMGAMR6rt1ilAWRPyzhKtQHk92/2xtN1Omr
Vkbn5cKB1usCPKBLjifC4ofAwYTMwDcPug/0zDwBiPWlE/T9u2sHX64hdM3IqULTrFv6UeSQnp0b
TkwP/qn9cG9o1Af4dNf9ar9cGAMR64pdlSO7Msq+CrwfMydnUfGPI1FVqiDdFSnEn0fUP0wqmu1t
PhrNRHwmV/rh4RYj1ts2RotA084TWEdFJPwjyaGJMRDavVUf88c/XBhijEw2xFVx8J1z9cGEMR6u
uhNtx98abuUHQpjyxGLMVDbE1a/z539qBGLsVjbE9bH/AD939qFhDEeoLxGY2NvhDZU5tMoyXOS6
4eiQLD7VHQD1MeaXzwxd/wCtNc/7Qd/ahCdxLiKeYLE7X6rNNK3Q9OOLSfsJgwBiOp/lHcY6dL0G
cwrhyoytQqVRZUxOPSjwcZkmTotAVstahmSbbDXTQRyZPWGQD12hDOu1s6rfGAUpSvEon4mKikkJ
u5//2QplbmRzdHJlYW0KZW5kb2JqCjE2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUg
L0ltYWdlCi9XaWR0aCA0ODAKL0hlaWdodCAyNzAKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAg
Ul0KL0JpdHNQZXJDb21wb25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3Jt
IDAKL0xlbmd0aCAzOTI4Mz4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABQMEBAQD
BQQEBAUFBQYHDAgHBwcHDwsLCQwRDxISEQ8RERMWHBcTFBoVEREYIRgaHR0fHx8TFyIkIh4kHB4f
Hv/bAEMBBQUFBwYHDggIDh4UERQeHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHv/AABEIAQ4B4AMBIgACEQEDEQH/xAAdAAABAwUBAAAAAAAAAAAAAAAGAgMH
AAEEBQgJ/8QAXRAAAQIEBAMFAwgFBwUMCQUBAQIDAAQFEQYSITEHE0EUIjJRYRVxgQgWIzNCUpHR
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
bv+aD3nxzDgV84HIzDvJLO3OB+obp8ekY8peivxyR1kX4lihz2Hc0J0vPZ+PYvMWkaSHwIboT+hj
JkaqWayHb4194Tb0azeEmdcizidlLuPm44rvbplBvC/9lSBaV649vxiP63lxrOYDQ81PhW9xi+8T
41u9sAZ4/e4lXglnNR8z61L7ujC72jPf/FUK0zfCX9ojvPmdF6/dT+sVsT1dGWGg5m95Ndfv7RRf
8RhKvrB5GOYXHUkeWpA0CZd+7/TiKy40V9G8zvdgcr4Lq8SuLL/5f+hkphAKZW5kc3RyZWFtCmVu
ZG9iagoxOSAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMTA0MzM+PiBzdHJl
YW0KeJztfV2vJLmR3fv9FfVoG9gcBr8JDAR090xrDVgL7O4AftaOJXkNSfbKWsA/32BVkhkk81QG
q7Krb8+qXxqXWZlkkMGI4IlgxKJNuv67qIu6/N3C/oyWlkQpxcvPf3r7tzfybvHaXciZhbS7aLJp
8SrZi9GkF2djvPzld2///b9c/vz2b29mIXLJan397vZX+crfJZvMEo3OH1+io8sSYtSXxdtAl3/6
9WVo+8sf3r77tbn84f++fff3+vL999/95tN//eGiLr/61ccfPr2piyGtLz6pC+Vh/P5tSU6ny5JM
MJclKX39aN/2lz+8/fibT2/f/fT39Yu0fVGrcCFlLtrdPtn/VK8/zb9Zf6zgj836Y11/7DT8sV1/
bJwrXyb4Y7f+2Dq//tjgMfv1xy6m8ctLjN5clpgs5flJ8bYSfWOdtd/+yx9/V78c2MQZfZ24dSlu
83Ntq8uja5vTpe1G7fV3VNpuROU2U793G3v7u9yrC2OvLoy9ujD26sLYqwtjr+3vcq9xh9a4Q2vc
oTXu0Bp3aI09rUbFoddbW9vrta3r9fa7ttdrW9dr97vca/5F3+u1res1t/W9Xn/X9Zrb+l7b30ll
w5UhmWCIGzd6Y84QDGn7YlDqkvCGpCKVEt1+6x3+bZE3lCck/9jizUtV4qR0/OUqcby9/djd+XGV
OFS+fIe+InFMXCfD3xlzkTjWmnUYAf+4CBGnypexkKSyxs7r9ccJ/7gsnzfrorh0jtzTTAcF7TJj
rJx2XX7t8iKVHXNdZO3yIpem61I2v7otmHZ5wcoWovKr+vXb5Oem+q3bFOcXQ91TqvyqbsfbdOWm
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
/vj3819fH7+9+1pub29e739/WaDc3e1e7ofdcbg5aEGoTU+J9HJ8P+BTdqcvQe7l+Gm4BSC9K8eP
g1VG0EYn9Ph3uQXQPgKtmnJHsWdA9iNA1Rs0sbYAhwRQGwGpaJ3A5BkAHgGu3I1PMT2fuB+BXg1V
uPfLzlMfskvyyJ1fbUrmWqk2cOTLPhhGwCu6IIc8mKbMuVtjWUyRTQCBKkHbkAfP4TYhQtrQqLTn
95mptB94ddmvDldkLjsDmAbu7ieAoTFr6KAmPpRmU+it9XYZkIcJQEMIvtP8YDfTSo1d5DIXaD+Z
QiFrIVq2OShwipcWDpnzLKof6OzV1yOnVdYOxCzcNgJau/auLWlgj7R6qi5C5Q7SaEkEaXKiDiSg
S93n1no3t4bna8K0XM6VXqng+bCU+TIw8UqrOYI1u0zqVR6G53lFIdptGsPqiwuYXHRR7OHEtkvb
qJ8lg3WhK5m4MpVpTAyXUK7VmNjZlcY48OV2bNOYa7jwpDEdF4bCPmiJ+eIj3nPynmjlKo+siGJJ
HqmPFeE0NGob4SAUEe7nfpCL8ALoLACq2M39bFRMjmd7jg2Snnv08XMUXQlDrK7o+SKuwl0pHKld
Rx/DMFhW9KEgcD9H0W0+0gTjHBRwO0sfcFzoE+dgXwlZnIPYwt51yJxnUVGb9mARaBhFJi1J1JJO
oYhBGchCrVSnzLkjNmmX6ZMTbpfwaprOD8cNjwDl6RHQdvOMbHp6mFzcGvCZQOadIQwKzoD0hCfA
L92dSSY6UHcT3/IsyuQyX6Sy1TKP6jBpg3NzEN/gY7X9mG05ku532SsnnxRxTMWVN93v8tSzFvLM
OKEGCOFGz8RCctlC6rwicebEe5tHm27uLSnVSn8kyMxq9XLf8NzOH+jZ8px2Nl0O0pJsIwnE3RJn
xXozvBkeXu+H71astP0KZW5kc3RyZWFtCmVuZG9iagoyIDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jl
c291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQov
RXh0R1N0YXRlIDw8L0czIDMgMCBSPj4KL1hPYmplY3QgPDwvWDYgNiAwIFI+PgovRm9udCA8PC9G
NCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThd
Ci9Db250ZW50cyA4IDAgUgovU3RydWN0UGFyZW50cyAwCi9UYWJzIC9TCi9QYXJlbnQgMjIgMCBS
Pj4KZW5kb2JqCjkgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9Q
REYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFI+
PgovRm9udCA8PC9GNCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5
NiA4NDEuOTE5OThdCi9Db250ZW50cyAxMCAwIFIKL1N0cnVjdFBhcmVudHMgMQovVGFicyAvUwov
UGFyZW50IDIyIDAgUj4+CmVuZG9iagoxMSAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMg
PDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0
ZSA8PC9HMyAzIDAgUgovRzEyIDEyIDAgUgovRzEzIDEzIDAgUj4+Ci9YT2JqZWN0IDw8L1gxNCAx
NCAwIFIKL1gxNSAxNSAwIFIKL1gxNiAxNiAwIFI+PgovRm9udCA8PC9GNCA0IDAgUgovRjUgNSAw
IFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThdCi9Db250ZW50cyAxNyAw
IFIKL1N0cnVjdFBhcmVudHMgMgovVGFicyAvUwovUGFyZW50IDIyIDAgUj4+CmVuZG9iagoxOCAw
IG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1h
Z2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+Ci9Gb250IDw8L0Y0
IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5OF0K
L0NvbnRlbnRzIDE5IDAgUgovU3RydWN0UGFyZW50cyAzCi9UYWJzIC9TCi9QYXJlbnQgMjIgMCBS
Pj4KZW5kb2JqCjIwIDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsv
UERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBS
Pj4KL0ZvbnQgPDwvRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5
OThdCi9Db250ZW50cyAyMSAwIFIKL1N0cnVjdFBhcmVudHMgNAovVGFicyAvUwovUGFyZW50IDIy
IDAgUj4+CmVuZG9iagoyMiAwIG9iago8PC9UeXBlIC9QYWdlcwovQ291bnQgNQovS2lkcyBbMiAw
IFIgOSAwIFIgMTEgMCBSIDE4IDAgUiAyMCAwIFJdPj4KZW5kb2JqCjI2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNSAwIFIKL1BnIDIgMCBSCi9LIDc+PgplbmRv
YmoKMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDEKL1AgMjQgMCBSCi9LIDI2IDAg
Uj4+CmVuZG9iagoyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjcgMCBSCi9QZyAyIDAgUgovSyA4Pj4KZW5kb2JqCjI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL0sgMjggMCBSPj4KZW5kb2JqCjMwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOSAwIFIKL1BnIDIgMCBSCi9LIDk+
PgplbmRvYmoKMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sg
MzAgMCBSPj4KZW5kb2JqCjMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAz
MiAwIFIKL1BnIDIgMCBSCi9LIDEwPj4KZW5kb2JqCjM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBSCi9LIDExPj4KZW5kb2JqCjM1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMiAwIFIKL1BnIDIgMCBS
Ci9LIDEyPj4KZW5kb2JqCjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDMx
IDAgUgovSyBbMzMgMCBSIDM0IDAgUiAzNSAwIFJdPj4KZW5kb2JqCjM3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0xibAovUCAzNiAwIFIKL1BnIDIgMCBSCi9LIDEzPj4KZW5kb2JqCjM4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNiAwIFIKL1BnIDIg
MCBSCi9LIDE0Pj4KZW5kb2JqCjM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAzNiAwIFIKL1BnIDIgMCBSCi9LIDE1Pj4KZW5kb2JqCjQwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNiAwIFIKL1BnIDIgMCBSCi9LIDE2Pj4KZW5k
b2JqCjQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNiAwIFIK
L1BnIDIgMCBSCi9LIDE3Pj4KZW5kb2JqCjQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzNiAwIFIKL1BnIDIgMCBSCi9LIDE4Pj4KZW5kb2JqCjQzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNiAwIFIKL1BnIDIgMCBSCi9LIDE5
Pj4KZW5kb2JqCjM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDMxIDAgUgov
SyBbMzcgMCBSIDM4IDAgUiAzOSAwIFIgNDAgMCBSIDQxIDAgUiA0MiAwIFIgNDMgMCBSXT4+CmVu
ZG9iagozMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDI0IDAgUgovSyBbMzIg
MCBSIDM2IDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRv
YmoKNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ0IDAgUgov
UGcgMiAwIFIKL0sgMjA+PgplbmRvYmoKNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDQ0IDAgUgovUGcgMiAwIFIKL0sgMjE+PgplbmRvYmoKNDQgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgWzQ1IDAgUiA0NiAwIFJdPj4KZW5k
b2JqCjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NyAwIFIK
L1BnIDIgMCBSCi9LIDIyPj4KZW5kb2JqCjQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1AKL1AgMjQgMCBSCi9LIDQ4IDAgUj4+CmVuZG9iago0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9GaWd1cmUKL0FsdCAoUmljb2NoZVQzSyBwZWRhbCkKL1AgMjQgMCBSCi9QZyAyIDAg
UgovSyAyMz4+CmVuZG9iago1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNTAgMCBSCi9QZyAyIDAgUgovSyAyND4+CmVuZG9iago1MCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9IMgovUCAyNCAwIFIKL1BnIDIgMCBSCi9LIFswIDUxIDAgUl0+PgplbmRv
YmoKNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU0IDAgUgov
UGcgMiAwIFIKL0sgMjU+PgplbmRvYmoKNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgNTMgMCBSCi9QZyAyIDAgUgovSyBbMSA1NSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2Nv
cGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dCi9JRCAobm9kZTAwMDAwMDQyKT4+CmVuZG9iago1NyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTYgMCBSCi9QZyAyIDAgUgovSyAyNj4+CmVuZG9iago1
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA1MyAwIFIKL1BnIDIgMCBSCi9L
IFsyIDU3IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwNDQp
Pj4KZW5kb2JqCjU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1
OCAwIFIKL1BnIDIgMCBSCi9LIDI3Pj4KZW5kb2JqCjU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RICi9QIDUzIDAgUgovUGcgMiAwIFIKL0sgWzMgNTkgMCBSXQovQSBbPDwvTyAvVGFi
bGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDA0Nik+PgplbmRvYmoKNTMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIFs1NCAwIFIgNTYgMCBSIDU4IDAgUl0+
PgplbmRvYmoKNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDYx
IDAgUgovUGcgMiAwIFIKL0sgMjg+PgplbmRvYmoKNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNjAgMCBSCi9QZyAyIDAgUgovSyBbNCA2MiAwIFJdCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIDYxIDAgUj4+CmVuZG9iago2NSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjQgMCBSCi9QZyAyIDAgUgovSyAyOT4+CmVu
ZG9iago2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MyAwIFIKL0sgNjUg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY2IDAgUgovUGcgMiAwIFIK
L0sgMzA+PgplbmRvYmoKNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjMg
MCBSCi9LIDY3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2OCAwIFIK
L1BnIDIgMCBSCi9LIDMxPj4KZW5kb2JqCjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDYzIDAgUgovSyA2OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAw
IFIKL0sgWzY0IDAgUiA2NiAwIFIgNjggMCBSXT4+CmVuZG9iago3MiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzEgMCBSCi9QZyAyIDAgUgovSyAzMj4+CmVuZG9i
ago3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3MCAwIFIKL0sgNzIgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDczIDAgUgovUGcgMiAwIFIKL0sg
MzM+PgplbmRvYmoKNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzAgMCBS
Ci9LIDc0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
Cjc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3NSAwIFIKL1Bn
IDIgMCBSCi9LIDM0Pj4KZW5kb2JqCjc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDcwIDAgUgovSyA3NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago3MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIK
L0sgWzcxIDAgUiA3MyAwIFIgNzUgMCBSXT4+CmVuZG9iago3OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzggMCBSCi9QZyAyIDAgUgovSyAzNT4+CmVuZG9iago3
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NyAwIFIKL0sgNzkgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDgwIDAgUgovUGcgMiAwIFIKL0sgMzY+
PgplbmRvYmoKODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzcgMCBSCi9L
IDgxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjgz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4MiAwIFIKL1BnIDIg
MCBSCi9LIDM3Pj4KZW5kb2JqCjgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDc3IDAgUgovSyA4MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iago3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIKL0sg
Wzc4IDAgUiA4MCAwIFIgODIgMCBSXT4+CmVuZG9iago4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODUgMCBSCi9QZyAyIDAgUgovSyAzOD4+CmVuZG9iago4NSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NCAwIFIKL1BnIDIgMCBSCi9LIFs1
IDg2IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iago4
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIKL0sgODUgMCBSPj4K
ZW5kb2JqCjg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4OCAw
IFIKL1BnIDkgMCBSCi9LIDQ+PgplbmRvYmoKODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgODcgMCBSCi9LIDg5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA5MCAwIFIKL1BnIDkgMCBSCi9LIDU+PgplbmRvYmoKOTAgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDkxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA5MiAwIFIKL1BnIDkgMCBSCi9LIDY+PgplbmRvYmoKOTIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODcgMCBSCi9LIDkzIDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjg3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbODggMCBSIDkwIDAgUiA5MiAwIFJdPj4KZW5kb2Jq
Cjk2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5NSAwIFIKL1Bn
IDkgMCBSCi9LIDc+PgplbmRvYmoKOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgOTQgMCBSCi9LIDk2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
NDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5
NyAwIFIKL1BnIDkgMCBSCi9LIDg+PgplbmRvYmoKOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgOTQgMCBSCi9LIDk4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjEwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgOTkgMCBSCi9QZyA5IDAgUgovSyA5Pj4KZW5kb2JqCjk5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDk0IDAgUgovSyAxMDAgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgNTIgMCBSCi9LIFs5NSAwIFIgOTcgMCBSIDk5IDAgUl0+PgplbmRvYmoKMTAz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDIgMCBSCi9QZyA5
IDAgUgovSyAxMD4+CmVuZG9iagoxMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMTAxIDAgUgovSyAxMDMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMTA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxMDQgMCBSCi9QZyA5IDAgUgovSyAxMT4+CmVuZG9iagoxMDQgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMTAxIDAgUgovSyAxMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxMDYgMCBSCi9QZyA5IDAgUgovSyAxMj4+CmVuZG9iagoxMDYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTAxIDAgUgovSyAxMDcgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTAxIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbMTAyIDAgUiAxMDQgMCBSIDEwNiAw
IFJdPj4KZW5kb2JqCjExMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTA5IDAgUgovUGcgOSAwIFIKL0sgMTM+PgplbmRvYmoKMTA5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDEwOCAwIFIKL1BnIDkgMCBSCi9LIFswIDExMCAwIFJdCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoKMTA4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyAxMDkgMCBSPj4KZW5kb2JqCjExMyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTEyIDAgUgovUGcgOSAw
IFIKL0sgMTQ+PgplbmRvYmoKMTEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDExMSAwIFIKL0sgMTEzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
NDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjExNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTE0IDAgUgovUGcgOSAwIFIKL0sgMTU+PgplbmRvYmoKMTE0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDExMSAwIFIKL0sgMTE1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjExNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTE2IDAgUgovUGcgOSAwIFIKL0sgMTY+PgplbmRvYmoKMTE4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTYgMCBSCi9QZyA5IDAgUgov
SyAxNz4+CmVuZG9iagoxMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDExNiAwIFIKL1BnIDkgMCBSCi9LIDE4Pj4KZW5kb2JqCjEyMCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE2IDAgUgovUGcgOSAwIFIKL0sgMTk+PgplbmRv
YmoKMTE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDExMSAwIFIKL0sgWzEx
NyAwIFIgMTE4IDAgUiAxMTkgMCBSIDEyMCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMTExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RS
Ci9QIDUyIDAgUgovSyBbMTEyIDAgUiAxMTQgMCBSIDExNiAwIFJdPj4KZW5kb2JqCjEyMyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTIyIDAgUgovUGcgOSAwIFIK
L0sgMjA+PgplbmRvYmoKMTIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEy
MSAwIFIKL0sgMTIzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjEyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI0
IDAgUgovUGcgOSAwIFIKL0sgMjE+PgplbmRvYmoKMTI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDEyMSAwIFIKL0sgMTI1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMTI2IDAgUgovUGcgOSAwIFIKL0sgMjI+PgplbmRvYmoKMTI2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyMSAwIFIKL0sgMTI3IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyMSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIKL0sgWzEyMiAwIFIgMTI0IDAgUiAxMjYgMCBSXT4+
CmVuZG9iagoxMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEy
OSAwIFIKL1BnIDkgMCBSCi9LIDIzPj4KZW5kb2JqCjEyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEzMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDEzMSAwIFIKL1BnIDkgMCBSCi9LIDI0Pj4KZW5kb2JqCjEzMSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEzMiAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzMyAwIFIKL1BnIDkgMCBSCi9LIDI1Pj4KZW5k
b2JqCjEzMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjggMCBSCi9LIDEz
NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIFsxMjkgMCBSIDEz
MSAwIFIgMTMzIDAgUl0+PgplbmRvYmoKMTM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMzYgMCBSCi9QZyA5IDAgUgovSyAyNj4+CmVuZG9iagoxMzYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTM1IDAgUgovSyAxMzcgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTM5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzggMCBSCi9QZyA5IDAgUgovSyAyNz4+CmVu
ZG9iagoxMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTM1IDAgUgovSyAx
MzkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTQx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDAgMCBSCi9QZyA5
IDAgUgovSyAyOD4+CmVuZG9iagoxNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMTM1IDAgUgovSyAxNDEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMTM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAg
UgovSyBbMTM2IDAgUiAxMzggMCBSIDE0MCAwIFJdPj4KZW5kb2JqCjE0NCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQzIDAgUgovUGcgOSAwIFIKL0sgMjk+Pgpl
bmRvYmoKMTQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE0MiAwIFIKL0sg
MTQ0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE0
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQ1IDAgUgovUGcg
OSAwIFIKL0sgMzA+PgplbmRvYmoKMTQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDE0MiAwIFIKL0sgMTQ2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjE0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTQ3IDAgUgovUGcgOSAwIFIKL0sgMzE+PgplbmRvYmoKMTQ3IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDE0MiAwIFIKL0sgMTQ4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCA1MiAwIFIKL0sgWzE0MyAwIFIgMTQ1IDAgUiAxNDcgMCBSXT4+CmVuZG9iagox
NTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1MCAwIFIKL1Bn
IDkgMCBSCi9LIDMyPj4KZW5kb2JqCjE1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxNDkgMCBSCi9QZyA5IDAgUgovSyBbMSAxNTEgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjE0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCA1MiAwIFIKL0sgMTUwIDAgUj4+CmVuZG9iagoxNTQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1MyAwIFIKL1BnIDkgMCBSCi9LIDMzPj4KZW5k
b2JqCjE1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxNTIgMCBSCi9LIDE1
NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxNTYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1NSAwIFIKL1BnIDkg
MCBSCi9LIDM0Pj4KZW5kb2JqCjE1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAxNTIgMCBSCi9LIDE1NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoxNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDE1NyAwIFIKL1BnIDkgMCBSCi9LIDM1Pj4KZW5kb2JqCjE1NyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAxNTIgMCBSCi9LIDE1OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNTIgMCBSCi9LIFsxNTMgMCBSIDE1NSAwIFIgMTU3IDAgUl0+PgplbmRvYmoKNTIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVGFibGUKL1AgMjQgMCBSCi9QZyAyIDAgUgov
SyBbNTMgMCBSIDYwIDAgUiA2MyAwIFIgNzAgMCBSIDc3IDAgUiA4NCAwIFIgNiA4NyAwIFIgOTQg
MCBSIDEwMSAwIFIgMTA4IDAgUiAxMTEgMCBSIDEyMSAwIFIgMTI4IDAgUiAxMzUgMCBSIDE0MiAw
IFIgMTQ5IDAgUiA8PC9UeXBlIC9NQ1IKL1BnIDkgMCBSCi9NQ0lEIDI+PiAxNTIgMCBSXT4+CmVu
ZG9iagoxNjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1OSAw
IFIKL1BnIDkgMCBSCi9LIDM2Pj4KZW5kb2JqCjE2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTU5IDAgUgovUGcgOSAwIFIKL0sgMzc+PgplbmRvYmoKMTYyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTkgMCBSCi9QZyA5IDAg
UgovSyAzOD4+CmVuZG9iagoxNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDE1OSAwIFIKL1BnIDkgMCBSCi9LIDM5Pj4KZW5kb2JqCjE2NCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU5IDAgUgovUGcgOSAwIFIKL0sgNDA+Pgpl
bmRvYmoKMTY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTkg
MCBSCi9QZyA5IDAgUgovSyA0MT4+CmVuZG9iagoxNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvUAovUCAyNCAwIFIKL0sgWzE2MCAwIFIgMTYxIDAgUiAxNjIgMCBSIDE2MyAwIFIgMTY0
IDAgUiAxNjUgMCBSXT4+CmVuZG9iagoxNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDE2NiAwIFIKL1BnIDkgMCBSCi9LIDQyPj4KZW5kb2JqCjE2NiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyNCAwIFIKL1BnIDkgMCBSCi9LIFszIDE2NyAw
IFJdPj4KZW5kb2JqCjE2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTY4IDAgUgovUGcgOSAwIFIKL0sgNDM+PgplbmRvYmoKMTY4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9LIDE2OSAwIFI+PgplbmRvYmoKMTcxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzAgMCBSCi9QZyAxMSAwIFIKL0sg
Mj4+CmVuZG9iagoxNzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI0IDAgUgovSyAxNzEgMCBSPj4KZW5kb2JqCjE3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9QZyAxMSAwIFIKL0sgMz4+CmVuZG9iagoxNzMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBS
Ci9LIDQ+PgplbmRvYmoKMTc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxNzQgMCBSCi9QZyAxMSAwIFIKL0sgNT4+CmVuZG9iagoxNzQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovSyAxNzUgMCBSPj4KZW5kb2JqCjE3
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9QZyAx
MSAwIFIKL0sgNj4+CmVuZG9iagoxNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIDc+PgplbmRvYmoKMTc5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNzggMCBSCi9QZyAxMSAwIFIKL0sgOD4+
CmVuZG9iagoxNzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0
IDAgUgovSyAxNzkgMCBSPj4KZW5kb2JqCjE4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9QZyAxMSAwIFIKL0sgOT4+CmVuZG9iagoxODEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9L
IDEwPj4KZW5kb2JqCjE4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTgyIDAgUgovUGcgMTEgMCBSCi9LIDExPj4KZW5kb2JqCjE4MiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9LIDE4MyAwIFI+PgplbmRvYmoKMTg0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDEx
IDAgUgovSyAxMj4+CmVuZG9iagoxODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIDEzPj4KZW5kb2JqCjE4NyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTg2IDAgUgovUGcgMTEgMCBSCi9LIDE0
Pj4KZW5kb2JqCjE4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjQgMCBSCi9LIDE4NyAwIFI+PgplbmRvYmoKMTg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAgUgovSyAxNT4+CmVuZG9iagoxODkgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBS
Ci9LIDE2Pj4KZW5kb2JqCjE5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1Ag
MTkxIDAgUgovUGcgMTEgMCBSCi9LIDE3Pj4KZW5kb2JqCjE5MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkxIDAgUgovUGcgMTEgMCBSCi9LIDE4Pj4KZW5kb2Jq
CjE5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkxIDAgUgov
UGcgMTEgMCBSCi9LIDE5Pj4KZW5kb2JqCjE5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MSQovUCAxOTAgMCBSCi9LIFsxOTIgMCBSIDE5MyAwIFIgMTk0IDAgUl0+PgplbmRvYmoKMTk2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxOTUgMCBSCi9QZyAxMSAwIFIK
L0sgMjA+PgplbmRvYmoKMTk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxOTUgMCBSCi9QZyAxMSAwIFIKL0sgMjE+PgplbmRvYmoKMTk4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTUgMCBSCi9QZyAxMSAwIFIKL0sgMjI+Pgpl
bmRvYmoKMTk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE5MCAwIFIKL0sg
WzE5NiAwIFIgMTk3IDAgUiAxOTggMCBSXT4+CmVuZG9iagoyMDAgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTGJsCi9QIDE5OSAwIFIKL1BnIDExIDAgUgovSyAyMz4+CmVuZG9iagoyMDEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5OSAwIFIKL1BnIDEx
IDAgUgovSyAyND4+CmVuZG9iagoyMDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDE5OSAwIFIKL1BnIDExIDAgUgovSyAyNT4+CmVuZG9iagoxOTkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTkwIDAgUgovSyBbMjAwIDAgUiAyMDEgMCBSIDIw
MiAwIFJdPj4KZW5kb2JqCjIwNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1Ag
MjAzIDAgUgovUGcgMTEgMCBSCi9LIDI2Pj4KZW5kb2JqCjIwNSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAzIDAgUgovUGcgMTEgMCBSCi9LIDI3Pj4KZW5kb2Jq
CjIwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAzIDAgUgov
UGcgMTEgMCBSCi9LIDI4Pj4KZW5kb2JqCjIwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MSQovUCAxOTAgMCBSCi9LIFsyMDQgMCBSIDIwNSAwIFIgMjA2IDAgUl0+PgplbmRvYmoKMTkw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1AgMjQgMCBSCi9LIFsxOTEgMCBSIDE5
NSAwIFIgMTk5IDAgUiAyMDMgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlz
Yz4+XT4+CmVuZG9iagoyMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDIwNyAwIFIKL1BnIDExIDAgUgovSyAyOT4+CmVuZG9iagoyMDcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvSDIKL1AgMjQgMCBSCi9QZyAxMSAwIFIKL0sgWzAgMjA4IDAgUl0+Pgpl
bmRvYmoKMjExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMTAgMCBSCi9Q
ZyAxMSAwIFIKL0sgMzA+PgplbmRvYmoKMjEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyMTAgMCBSCi9QZyAxMSAwIFIKL0sgMzE+PgplbmRvYmoKMjEzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTAgMCBSCi9QZyAxMSAwIFIK
L0sgMzI+PgplbmRvYmoKMjEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIw
OSAwIFIKL0sgWzIxMSAwIFIgMjEyIDAgUiAyMTMgMCBSXT4+CmVuZG9iagoyMTUgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDIxNCAwIFIKL1BnIDExIDAgUgovSyAzMz4+CmVu
ZG9iagoyMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxNCAw
IFIKL1BnIDExIDAgUgovSyAzND4+CmVuZG9iagoyMTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIxNCAwIFIKL1BnIDExIDAgUgovSyAzNT4+CmVuZG9iagoyMTQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjA5IDAgUgovSyBbMjE1IDAgUiAy
MTYgMCBSIDIxNyAwIFJdPj4KZW5kb2JqCjIxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MYmwKL1AgMjE4IDAgUgovUGcgMTEgMCBSCi9LIDM2Pj4KZW5kb2JqCjIyMCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjE4IDAgUgovUGcgMTEgMCBSCi9LIDM3
Pj4KZW5kb2JqCjIyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjE4IDAgUgovUGcgMTEgMCBSCi9LIDM4Pj4KZW5kb2JqCjIxOCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MSQovUCAyMDkgMCBSCi9LIFsyMTkgMCBSIDIyMCAwIFIgMjIxIDAgUl0+Pgpl
bmRvYmoKMjIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMjIgMCBSCi9Q
ZyAxMSAwIFIKL0sgMzk+PgplbmRvYmoKMjI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyMjIgMCBSCi9QZyAxMSAwIFIKL0sgNDA+PgplbmRvYmoKMjI1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjIgMCBSCi9QZyAxMSAwIFIK
L0sgNDE+PgplbmRvYmoKMjIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIw
OSAwIFIKL0sgWzIyMyAwIFIgMjI0IDAgUiAyMjUgMCBSXT4+CmVuZG9iagoyMjcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDIyNiAwIFIKL1BnIDExIDAgUgovSyA0Mj4+CmVu
ZG9iagoyMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyNiAw
IFIKL1BnIDExIDAgUgovSyA0Mz4+CmVuZG9iagoyMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIyNiAwIFIKL1BnIDExIDAgUgovSyA0ND4+CmVuZG9iagoyMjYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjA5IDAgUgovSyBbMjI3IDAgUiAy
MjggMCBSIDIyOSAwIFJdPj4KZW5kb2JqCjIwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MCi9QIDI0IDAgUgovSyBbMjEwIDAgUiAyMTQgMCBSIDIxOCAwIFIgMjIyIDAgUiAyMjYgMCBS
XQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iagoyMzEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzMCAwIFIKL1BnIDExIDAg
UgovSyA0NT4+CmVuZG9iagoyMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1Ag
MjQgMCBSCi9QZyAxMSAwIFIKL0sgWzEgMjMxIDAgUl0+PgplbmRvYmoKMjMzIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzIgMCBSCi9QZyAxMSAwIFIKL0sgNDY+
PgplbmRvYmoKMjMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9L
IDIzMyAwIFI+PgplbmRvYmoKMjM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3Vy
ZQovUCAyMzQgMCBSCi9QZyAxMSAwIFIKL0sgNDc+PgplbmRvYmoKMjM3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzYgMCBSCi9QZyAxMSAwIFIKL0sgNDg+Pgpl
bmRvYmoKMjM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzYg
MCBSCi9QZyAxMSAwIFIKL0sgNDk+PgplbmRvYmoKMjM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0NhcHRpb24KL1AgMjM0IDAgUgovSyBbMjM3IDAgUiAyMzggMCBSXT4+CmVuZG9iagoy
MzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDI0IDAgUgovSyBbMjM1
IDAgUiAyMzYgMCBSXT4+CmVuZG9iagoyNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
RmlndXJlCi9QIDIzOSAwIFIKL1BnIDExIDAgUgovSyA1MD4+CmVuZG9iagoyNDIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0MSAwIFIKL1BnIDExIDAgUgovSyA1
MT4+CmVuZG9iagoyNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI0MSAwIFIKL1BnIDExIDAgUgovSyA1Mj4+CmVuZG9iagoyNDEgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvQ2FwdGlvbgovUCAyMzkgMCBSCi9LIFsyNDIgMCBSIDI0MyAwIFJdPj4KZW5k
b2JqCjIzOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjQgMCBSCi9L
IFsyNDAgMCBSIDI0MSAwIFJdPj4KZW5kb2JqCjI0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9GaWd1cmUKL1AgMjQ0IDAgUgovUGcgMTEgMCBSCi9LIDUzPj4KZW5kb2JqCjI0NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQ2IDAgUgovUGcgMTEgMCBS
Ci9LIDU0Pj4KZW5kb2JqCjI0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjQ2IDAgUgovUGcgMTEgMCBSCi9LIDU1Pj4KZW5kb2JqCjI0NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDI0NCAwIFIKL0sgWzI0NyAwIFIgMjQ4IDAgUl0+
PgplbmRvYmoKMjQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyNCAw
IFIKL0sgWzI0NSAwIFIgMjQ2IDAgUl0+PgplbmRvYmoKMjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDkgMCBSCi9QZyAxMSAwIFIKL0sgNTY+PgplbmRvYmoK
MjQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9LIDI1MCAwIFI+
PgplbmRvYmoKMjUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
NTEgMCBSCi9QZyAxOCAwIFIKL0sgMjI+PgplbmRvYmoKMjUxIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0gyCi9QIDI0IDAgUgovUGcgMTggMCBSCi9LIFswIDI1MiAwIFJdPj4KZW5kb2Jq
CjI1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUzIDAgUgov
UGcgMTggMCBSCi9LIDIzPj4KZW5kb2JqCjI1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjUzIDAgUgovUGcgMTggMCBSCi9LIDI0Pj4KZW5kb2JqCjI1NiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUzIDAgUgovUGcgMTggMCBS
Ci9LIDI1Pj4KZW5kb2JqCjI1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0
IDAgUgovSyBbMjU0IDAgUiAyNTUgMCBSIDI1NiAwIFJdPj4KZW5kb2JqCjI2MCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjU5IDAgUgovUGcgMTggMCBSCi9LIDI2
Pj4KZW5kb2JqCjI1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyNTggMCBS
Ci9QZyAxOCAwIFIKL0sgWzEgMjYwIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1u
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lE
IChub2RlMDAwMDAzMDUpPj4KZW5kb2JqCjI2MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjYxIDAgUgovUGcgMTggMCBSCi9LIDI3Pj4KZW5kb2JqCjI2MSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyNTggMCBSCi9QZyAxOCAwIFIKL0sgWzIg
MjYyIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAzMDcpPj4K
ZW5kb2JqCjI2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjYz
IDAgUgovUGcgMTggMCBSCi9LIDI4Pj4KZW5kb2JqCjI2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9USAovUCAyNTggMCBSCi9QZyAxOCAwIFIKL0sgWzMgMjY0IDAgUl0KL0EgWzw8L08g
L1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAzMDkpPj4KZW5kb2JqCjI2NiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjY1IDAgUgovUGcgMTggMCBSCi9L
IDI5Pj4KZW5kb2JqCjI2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyNTgg
MCBSCi9QZyAxOCAwIFIKL0sgWzQgMjY2IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29s
dW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0K
L0lEIChub2RlMDAwMDAzMTEpPj4KZW5kb2JqCjI2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjY3IDAgUgovUGcgMTggMCBSCi9LIDMwPj4KZW5kb2JqCjI2NyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAyNTggMCBSCi9QZyAxOCAwIFIKL0sg
WzUgMjY4IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAzMTMp
Pj4KZW5kb2JqCjI3MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjY5IDAgUgovUGcgMTggMCBSCi9LIDMxPj4KZW5kb2JqCjI2OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9USAovUCAyNTggMCBSCi9QZyAxOCAwIFIKL0sgWzYgMjcwIDAgUl0KL0EgWzw8
L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAzMTUpPj4KZW5kb2JqCjI1OCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyNTcgMCBSCi9LIFsyNTkgMCBSIDI2MSAw
IFIgMjYzIDAgUiAyNjUgMCBSIDI2NyAwIFIgMjY5IDAgUl0+PgplbmRvYmoKMjczIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzIgMCBSCi9QZyAxOCAwIFIKL0sg
MzI+PgplbmRvYmoKMjcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3MSAw
IFIKL0sgMjczIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDUpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjI3NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjc0IDAg
UgovUGcgMTggMCBSCi9LIDMzPj4KZW5kb2JqCjI3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAyNzEgMCBSCi9LIDI3NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMzA3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagoyNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI3NiAwIFIKL1BnIDE4IDAgUgovSyAzND4+CmVuZG9iagoyNzYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjcxIDAgUgovSyAyNzcgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwOSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzggMCBSCi9QZyAxOCAwIFIKL0sgMzU+PgplbmRv
YmoKMjc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3MSAwIFIKL0sgMjc5
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMTEpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4MSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjgwIDAgUgovUGcgMTgg
MCBSCi9LIDM2Pj4KZW5kb2JqCjI4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAyNzEgMCBSCi9LIDI4MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MzEzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoyODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI4MiAwIFIKL1BnIDE4IDAgUgovSyAzNz4+CmVuZG9iagoyODIgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMjcxIDAgUgovSyAyODMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDMxNSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RSCi9QIDI1NyAwIFIKL0sgWzI3MiAwIFIgMjc0IDAgUiAyNzYgMCBSIDI3OCAwIFIgMjgw
IDAgUiAyODIgMCBSXT4+CmVuZG9iagoyODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDI4NSAwIFIKL1BnIDE4IDAgUgovSyAzOD4+CmVuZG9iagoyODUgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjg0IDAgUgovSyAyODYgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwNSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjg4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODcgMCBSCi9QZyAxOCAwIFIKL0sgMzk+Pgpl
bmRvYmoKMjg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4NCAwIFIKL0sg
Mjg4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDcpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjg5IDAgUgovUGcg
MTggMCBSCi9LIDQwPj4KZW5kb2JqCjI4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAyODQgMCBSCi9LIDI5MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMzA5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoyOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDI5MSAwIFIKL1BnIDE4IDAgUgovSyA0MT4+CmVuZG9iagoyOTEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMjg0IDAgUgovSyAyOTIgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDMxMSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyOTMgMCBSCi9QZyAxOCAwIFIKL0sgNDI+PgplbmRvYmoKMjkz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4NCAwIFIKL0sgMjk0IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMTMpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5NiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk1IDAgUgovUGcgMTggMCBSCi9L
IDQzPj4KZW5kb2JqCjI5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODQg
MCBSCi9LIDI5NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzE1KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagoyODQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjU3IDAgUgovSyBb
Mjg1IDAgUiAyODcgMCBSIDI4OSAwIFIgMjkxIDAgUiAyOTMgMCBSIDI5NSAwIFJdPj4KZW5kb2Jq
CjI5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk4IDAgUgov
UGcgMTggMCBSCi9LIDQ0Pj4KZW5kb2JqCjI5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyOTcgMCBSCi9LIDI5OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMzA1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagozMDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDMwMCAwIFIKL1BnIDE4IDAgUgovSyA0NT4+CmVuZG9iagozMDAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjk3IDAgUgovSyAzMDEgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwNyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzAzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDIgMCBSCi9QZyAxOCAwIFIKL0sgNDY+PgplbmRvYmoK
MzAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzAzIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDkpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwNSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA0IDAgUgovUGcgMTggMCBS
Ci9LIDQ3Pj4KZW5kb2JqCjMwNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAy
OTcgMCBSCi9LIDMwNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzEx
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMw
NiAwIFIKL1BnIDE4IDAgUgovSyA0OD4+CmVuZG9iagozMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjk3IDAgUgovSyAzMDcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDMxMyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzMDggMCBSCi9QZyAxOCAwIFIKL0sgNDk+PgplbmRvYmoKMzA4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzA5IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5NyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyNTcgMCBSCi9LIFsyOTggMCBSIDMwMCAwIFIgMzAyIDAg
UiAzMDQgMCBSIDMwNiAwIFIgMzA4IDAgUl0+PgplbmRvYmoKMzEyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTEgMCBSCi9QZyAxOCAwIFIKL0sgNTA+PgplbmRv
YmoKMzExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxMCAwIFIKL0sgMzEy
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDUpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxNCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzEzIDAgUgovUGcgMTgg
MCBSCi9LIDUxPj4KZW5kb2JqCjMxMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAzMTAgMCBSCi9LIDMxNCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MzA3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagozMTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDMxNSAwIFIKL1BnIDE4IDAgUgovSyA1Mj4+CmVuZG9iagozMTUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMzEwIDAgUgovSyAzMTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDMwOSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzMTcgMCBSCi9QZyAxOCAwIFIKL0sgNTM+PgplbmRvYmoKMzE3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxMCAwIFIKL0sgMzE4IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMTEpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyMCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzE5IDAgUgovUGcgMTggMCBSCi9LIDU0
Pj4KZW5kb2JqCjMxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTAgMCBS
Ci9LIDMyMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzEzKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agozMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyMSAwIFIK
L1BnIDE4IDAgUgovSyA1NT4+CmVuZG9iagozMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMzEwIDAgUgovSyAzMjIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDMxNSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMzEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9Q
IDI1NyAwIFIKL0sgWzMxMSAwIFIgMzEzIDAgUiAzMTUgMCBSIDMxNyAwIFIgMzE5IDAgUiAzMjEg
MCBSXT4+CmVuZG9iagoyNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVGFibGUKL1Ag
MjQgMCBSCi9QZyAxOCAwIFIKL0sgWzI1OCAwIFIgNyAyNzEgMCBSIDI4NCAwIFIgMjk3IDAgUiAz
MTAgMCBSXT4+CmVuZG9iagozMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9Q
IDMyNCAwIFIKL1BnIDE4IDAgUgovSyA1Nj4+CmVuZG9iagozMjYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNCAwIFIKL1BnIDE4IDAgUgovSyA1Nz4+CmVuZG9i
agozMjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyNCAwIFIK
L1BnIDE4IDAgUgovSyA1OD4+CmVuZG9iagozMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTEkKL1AgMzIzIDAgUgovSyBbMzI1IDAgUiAzMjYgMCBSIDMyNyAwIFJdPj4KZW5kb2JqCjMy
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzI4IDAgUgovUGcgMTggMCBS
Ci9LIDU5Pj4KZW5kb2JqCjMzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMzI4IDAgUgovUGcgMTggMCBSCi9LIDYwPj4KZW5kb2JqCjMzMSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzI4IDAgUgovUGcgMTggMCBSCi9LIDYxPj4K
ZW5kb2JqCjMyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzMjMgMCBSCi9L
IFszMjkgMCBSIDMzMCAwIFIgMzMxIDAgUl0+PgplbmRvYmoKMzMzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0xibAovUCAzMzIgMCBSCi9QZyAxOCAwIFIKL0sgNjI+PgplbmRvYmoKMzM0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzIgMCBSCi9QZyAx
OCAwIFIKL0sgNjM+PgplbmRvYmoKMzM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzMzIgMCBSCi9QZyAxOCAwIFIKL0sgNjQ+PgplbmRvYmoKMzMyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDMyMyAwIFIKL0sgWzMzMyAwIFIgMzM0IDAgUiAz
MzUgMCBSXT4+CmVuZG9iagozMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9Q
IDMzNiAwIFIKL1BnIDE4IDAgUgovSyA2NT4+CmVuZG9iagozMzggMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNiAwIFIKL1BnIDE4IDAgUgovSyA2Nj4+CmVuZG9i
agozMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNiAwIFIK
L1BnIDE4IDAgUgovSyA2Nz4+CmVuZG9iagozNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDMzNiAwIFIKL1BnIDE4IDAgUgovSyA2OD4+CmVuZG9iagozNDEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNiAwIFIKL1BnIDE4IDAg
UgovSyA2OT4+CmVuZG9iagozMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1Ag
MzIzIDAgUgovSyBbMzM3IDAgUiAzMzggMCBSIDMzOSAwIFIgMzQwIDAgUiAzNDEgMCBSXT4+CmVu
ZG9iagozNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDM0MiAwIFIKL1Bn
IDE4IDAgUgovSyA3MD4+CmVuZG9iagozNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDM0MiAwIFIKL1BnIDE4IDAgUgovSyA3MT4+CmVuZG9iagozNDUgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0MiAwIFIKL1BnIDE4IDAgUgov
SyA3Mj4+CmVuZG9iagozNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMzIz
IDAgUgovSyBbMzQzIDAgUiAzNDQgMCBSIDM0NSAwIFJdPj4KZW5kb2JqCjM0NyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzQ2IDAgUgovUGcgMTggMCBSCi9LIDczPj4KZW5k
b2JqCjM0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQ2IDAg
UgovUGcgMTggMCBSCi9LIDc0Pj4KZW5kb2JqCjM0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzQ2IDAgUgovUGcgMTggMCBSCi9LIDc1Pj4KZW5kb2JqCjM1MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQ2IDAgUgovUGcgMTgg
MCBSCi9LIDc2Pj4KZW5kb2JqCjM1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzQ2IDAgUgovUGcgMTggMCBSCi9LIDc3Pj4KZW5kb2JqCjM0NiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzMjMgMCBSCi9LIFszNDcgMCBSIDM0OCAwIFIgMzQ5
IDAgUiAzNTAgMCBSIDM1MSAwIFJdPj4KZW5kb2JqCjMyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MCi9QIDI0IDAgUgovSyBbMzI0IDAgUiAzMjggMCBSIDMzMiAwIFIgMzM2IDAgUiAz
NDIgMCBSIDM0NiAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4K
ZW5kb2JqCjM1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzUy
IDAgUgovUGcgMTggMCBSCi9LIDc4Pj4KZW5kb2JqCjM1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9IMgovUCAyNCAwIFIKL1BnIDE4IDAgUgovSyBbOCAzNTMgMCBSXT4+CmVuZG9iagoz
NTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1NCAwIFIKL1Bn
IDE4IDAgUgovSyA3OT4+CmVuZG9iagozNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
UAovUCAyNCAwIFIKL0sgMzU1IDAgUj4+CmVuZG9iagozNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1OCAwIFIKL1BnIDE4IDAgUgovSyA4MD4+CmVuZG9iagoz
NTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzU3IDAgUgovUGcgMTggMCBS
Ci9LIFs5IDM1OSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAw
NDE0KT4+CmVuZG9iagozNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM2MCAwIFIKL1BnIDE4IDAgUgovSyA4MT4+CmVuZG9iagozNjAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEgKL1AgMzU3IDAgUgovUGcgMTggMCBSCi9LIFsxMCAzNjEgMCBSXQov
QSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDQxNik+PgplbmRvYmoKMzYz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNjIgMCBSCi9QZyAx
OCAwIFIKL0sgODI+PgplbmRvYmoKMzYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RI
Ci9QIDM1NyAwIFIKL1BnIDE4IDAgUgovSyBbMTEgMzYzIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9T
Y29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MTgpPj4KZW5kb2JqCjM2NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY0IDAgUgovUGcgMTggMCBSCi9LIDgzPj4KZW5k
b2JqCjM2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAzNTcgMCBSCi9QZyAx
OCAwIFIKL0sgWzEyIDM2NSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9k
ZTAwMDAwNDIwKT4+CmVuZG9iagozNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDM2NiAwIFIKL1BnIDE4IDAgUgovSyA4ND4+CmVuZG9iagozNjYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzU3IDAgUgovUGcgMTggMCBSCi9LIFsxMyAzNjcg
MCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDQyMik+PgplbmRv
YmoKMzY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNjggMCBS
Ci9QZyAxOCAwIFIKL0sgODU+PgplbmRvYmoKMzY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4IDAgUgovSyBbMTQgMzY5IDAgUl0KL0EgWzw8L08gL1Rh
YmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MjQpPj4KZW5kb2JqCjM3MSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzcwIDAgUgovUGcgMTggMCBSCi9LIDg2
Pj4KZW5kb2JqCjM3MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAzNTcgMCBS
Ci9QZyAxOCAwIFIKL0sgWzE1IDM3MSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVt
bj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9J
RCAobm9kZTAwMDAwNDI2KT4+CmVuZG9iagozNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM3MiAwIFIKL1BnIDE4IDAgUgovSyA4Nz4+CmVuZG9iagozNzIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzU3IDAgUgovUGcgMTggMCBSCi9LIFsx
NiAzNzMgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDQyOCk+
PgplbmRvYmoKMzc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
NzQgMCBSCi9QZyAxOCAwIFIKL0sgODg+PgplbmRvYmoKMzc0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4IDAgUgovSyBbMTcgMzc1IDAgUl0KL0EgWzw8
L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MzApPj4KZW5kb2JqCjM3NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzc2IDAgUgovUGcgMTggMCBS
Ci9LIDg5Pj4KZW5kb2JqCjM3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAz
NTcgMCBSCi9QZyAxOCAwIFIKL0sgWzE4IDM3NyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUg
L0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dCi9JRCAobm9kZTAwMDAwNDMyKT4+CmVuZG9iagozNzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM3OCAwIFIKL1BnIDE4IDAgUgovSyA5MD4+CmVuZG9iagoz
NzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzU3IDAgUgovUGcgMTggMCBS
Ci9LIFsxOSAzNzkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAw
MDQzNCk+PgplbmRvYmoKMzU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM1
NiAwIFIKL0sgWzM1OCAwIFIgMzYwIDAgUiAzNjIgMCBSIDM2NCAwIFIgMzY2IDAgUiAzNjggMCBS
IDM3MCAwIFIgMzcyIDAgUiAzNzQgMCBSIDM3NiAwIFIgMzc4IDAgUl0+PgplbmRvYmoKMzgyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzODEgMCBSCi9QZyAxOCAw
IFIKL0sgOTE+PgplbmRvYmoKMzgxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDM4MCAwIFIKL0sgMzgyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0
MTQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjM4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzgzIDAgUgovUGcgMTggMCBSCi9LIDkyPj4KZW5kb2JqCjM4MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAzODAgMCBSCi9LIDM4NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM4NSAwIFIKL1BnIDE4IDAgUgovSyA5Mz4+CmVuZG9iagozODUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzgwIDAgUgovSyAzODYgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxOCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzg4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzODcgMCBSCi9QZyAxOCAwIFIKL0sgOTQ+
PgplbmRvYmoKMzg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM4MCAwIFIK
L0sgMzg4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjApXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjM5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzg5IDAgUgov
UGcgMTggMCBSCi9LIDk1Pj4KZW5kb2JqCjM4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAzODAgMCBSCi9LIDM5MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwNDIyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagozOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDM5MSAwIFIKL1BnIDE4IDAgUgovSyA5Nj4+CmVuZG9iagozOTEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzgwIDAgUgovSyAzOTIgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzk0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzOTMgMCBSCi9QZyAxOCAwIFIKL0sgOTc+PgplbmRvYmoK
MzkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM4MCAwIFIKL0sgMzk0IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjYpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM5NiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzk1IDAgUgovUGcgMTggMCBS
Ci9LIDk4Pj4KZW5kb2JqCjM5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAz
ODAgMCBSCi9LIDM5NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI4
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozOTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5
NyAwIFIKL1BnIDE4IDAgUgovSyA5OT4+CmVuZG9iagozOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMzgwIDAgUgovSyAzOTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDQzMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzOTkgMCBSCi9QZyAxOCAwIFIKL0sgMTAwPj4KZW5kb2JqCjM5OSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzODAgMCBSCi9LIDQwMCAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDMyKV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MDIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwMSAwIFIKL1BnIDE4IDAgUgovSyAxMDE+
PgplbmRvYmoKNDAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM4MCAwIFIK
L0sgNDAyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MzQpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjM4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzNTYgMCBSCi9LIFszODEg
MCBSIDM4MyAwIFIgMzg1IDAgUiAzODcgMCBSIDM4OSAwIFIgMzkxIDAgUiAzOTMgMCBSIDM5NSAw
IFIgMzk3IDAgUiAzOTkgMCBSIDQwMSAwIFJdPj4KZW5kb2JqCjQwNSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDA0IDAgUgovUGcgMTggMCBSCi9LIDEwMj4+CmVu
ZG9iago0MDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDAzIDAgUgovSyA0
MDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDA3
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MDYgMCBSCi9QZyAx
OCAwIFIKL0sgMTAzPj4KZW5kb2JqCjQwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA0MDMgMCBSCi9LIDQwNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwNDE2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago0MDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDQwOCAwIFIKL1BnIDE4IDAgUgovSyAxMDQ+PgplbmRvYmoKNDA4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwMyAwIFIKL0sgNDA5IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDA0MTgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDEwIDAgUgovUGcgMTggMCBSCi9LIDEwNT4+CmVuZG9iago0
MTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDAzIDAgUgovSyA0MTEgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMCldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDEzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MTIgMCBSCi9QZyAxOCAwIFIK
L0sgMTA2Pj4KZW5kb2JqCjQxMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0
MDMgMCBSCi9LIDQxMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIy
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iago0MTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQx
NCAwIFIKL1BnIDE4IDAgUgovSyAxMDc+PgplbmRvYmoKNDE0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDQwMyAwIFIKL0sgNDE1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDA0MjQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNDE2IDAgUgovUGcgMTggMCBSCi9LIDEwOD4+CmVuZG9iago0MTYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDAzIDAgUgovSyA0MTcgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyNildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDE5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MTggMCBSCi9QZyAxOCAwIFIKL0sgMTA5
Pj4KZW5kb2JqCjQxOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MDMgMCBS
Ci9LIDQxOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI4KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago0MjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyMCAwIFIK
L1BnIDE4IDAgUgovSyAxMTA+PgplbmRvYmoKNDIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDQwMyAwIFIKL0sgNDIxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDA0MzApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjQyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNDIyIDAgUgovUGcgMTggMCBSCi9LIDExMT4+CmVuZG9iago0MjIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDAzIDAgUgovSyA0MjMgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDI1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MjQgMCBSCi9QZyAxOCAwIFIKL0sgMTEyPj4KZW5k
b2JqCjQyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MDMgMCBSCi9LIDQy
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDM0KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MDMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzU2IDAgUgovSyBbNDA0IDAgUiA0
MDYgMCBSIDQwOCAwIFIgNDEwIDAgUiA0MTIgMCBSIDQxNCAwIFIgNDE2IDAgUiA0MTggMCBSIDQy
MCAwIFIgNDIyIDAgUiA0MjQgMCBSXT4+CmVuZG9iago0MjggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyNyAwIFIKL1BnIDE4IDAgUgovSyAxMTM+PgplbmRvYmoK
NDI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQyNiAwIFIKL0sgNDI4IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTQpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQzMCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDI5IDAgUgovUGcgMTggMCBS
Ci9LIDExND4+CmVuZG9iago0MjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
NDI2IDAgUgovSyA0MzAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQx
NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKNDMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0
MzEgMCBSCi9QZyAxOCAwIFIKL0sgMTE1Pj4KZW5kb2JqCjQzMSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCA0MjYgMCBSCi9LIDQzMiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwNDE4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDQzMyAwIFIKL1BnIDE4IDAgUgovSyAxMTY+PgplbmRvYmoKNDMzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQyNiAwIFIKL0sgNDM0IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjApXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQzNiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDM1IDAgUgovUGcgMTggMCBSCi9LIDEx
Nz4+CmVuZG9iago0MzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDI2IDAg
UgovSyA0MzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNDM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MzcgMCBS
Ci9QZyAxOCAwIFIKL0sgMTE4Pj4KZW5kb2JqCjQzNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCA0MjYgMCBSCi9LIDQzOCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwNDI0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago0NDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDQzOSAwIFIKL1BnIDE4IDAgUgovSyAxMTk+PgplbmRvYmoKNDM5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQyNiAwIFIKL0sgNDQwIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ0MiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDQxIDAgUgovUGcgMTggMCBSCi9LIDEyMD4+CmVu
ZG9iago0NDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDI2IDAgUgovSyA0
NDIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyOCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDQ0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NDMgMCBSCi9QZyAx
OCAwIFIKL0sgMTIxPj4KZW5kb2JqCjQ0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA0MjYgMCBSCi9LIDQ0NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwNDMwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago0NDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDQ0NSAwIFIKL1BnIDE4IDAgUgovSyAxMjI+PgplbmRvYmoKNDQ1IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDQyNiAwIFIKL0sgNDQ2IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDA0MzIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDQ3IDAgUgovUGcgMTggMCBSCi9LIDEyMz4+CmVuZG9iago0
NDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDI2IDAgUgovSyA0NDggMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzNCldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDI2IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM1NiAwIFIKL0sgWzQyNyAwIFIgNDI5IDAg
UiA0MzEgMCBSIDQzMyAwIFIgNDM1IDAgUiA0MzcgMCBSIDQzOSAwIFIgNDQxIDAgUiA0NDMgMCBS
IDQ0NSAwIFIgNDQ3IDAgUl0+PgplbmRvYmoKNDUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA0NTAgMCBSCi9QZyAxOCAwIFIKL0sgMTI0Pj4KZW5kb2JqCjQ1MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDkgMCBSCi9LIDQ1MSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NTMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1MiAwIFIKL1BnIDE4IDAgUgovSyAx
MjU+PgplbmRvYmoKNDUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ0OSAw
IFIKL0sgNDUzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTYpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjQ1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDU0IDAg
UgovUGcgMTggMCBSCi9LIDEyNj4+CmVuZG9iago0NTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDQ5IDAgUgovSyA0NTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQxOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0NTYgMCBSCi9QZyAxOCAwIFIKL0sgMTI3Pj4KZW5kb2JqCjQ1NiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDkgMCBSCi9LIDQ1NyAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NTkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1OCAwIFIKL1BnIDE4IDAgUgovSyAxMjg+Pgpl
bmRvYmoKNDU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ0OSAwIFIKL0sg
NDU5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjIpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ2
MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDYwIDAgUgovUGcg
MTggMCBSCi9LIDEyOT4+CmVuZG9iago0NjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNDQ5IDAgUgovSyA0NjEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDQyNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKNDYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA0NjIgMCBSCi9QZyAxOCAwIFIKL0sgMTMwPj4KZW5kb2JqCjQ2MiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDkgMCBSCi9LIDQ2MyAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwNDI2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2NCAwIFIKL1BnIDE4IDAgUgovSyAxMzE+PgplbmRvYmoK
NDY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ0OSAwIFIKL0sgNDY1IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjgpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ2NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDY2IDAgUgovUGcgMTggMCBS
Ci9LIDEzMj4+CmVuZG9iago0NjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
NDQ5IDAgUgovSyA0NjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQz
MCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKNDY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0
NjggMCBSCi9QZyAxOCAwIFIKL0sgMTMzPj4KZW5kb2JqCjQ2OCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCA0NDkgMCBSCi9LIDQ2OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwNDMyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDQ3MCAwIFIKL1BnIDE4IDAgUgovSyAxMzQ+PgplbmRvYmoKNDcwIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ0OSAwIFIKL0sgNDcxIDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MzQpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ0OSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzNTYgMCBSCi9LIFs0NTAgMCBSIDQ1MiAwIFIgNDU0
IDAgUiA0NTYgMCBSIDQ1OCAwIFIgNDYwIDAgUiA0NjIgMCBSIDQ2NCAwIFIgNDY2IDAgUiA0Njgg
MCBSIDQ3MCAwIFJdPj4KZW5kb2JqCjQ3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNDczIDAgUgovUGcgMTggMCBSCi9LIDEzNT4+CmVuZG9iago0NzMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDcyIDAgUgovSyA0NzQgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDc2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NzUgMCBSCi9QZyAxOCAwIFIKL0sgMTM2Pj4K
ZW5kb2JqCjQ3NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NzIgMCBSCi9L
IDQ3NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0
NzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ3NyAwIFIKL1Bn
IDE4IDAgUgovSyAxMzc+PgplbmRvYmoKNDc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDQ3MiAwIFIKL0sgNDc4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDA0MTgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjQ4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNDc5IDAgUgovUGcgMTggMCBSCi9LIDEzOD4+CmVuZG9iago0NzkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDcyIDAgUgovSyA0ODAgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDgyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0ODEgMCBSCi9QZyAxOCAwIFIKL0sgMTM5Pj4KZW5kb2Jq
CjQ4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NzIgMCBSCi9LIDQ4MiAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIyKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0ODQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ4MyAwIFIKL1BnIDE4IDAg
UgovSyAxNDA+PgplbmRvYmoKNDgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDQ3MiAwIFIKL0sgNDg0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0
MjQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjQ4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NDg1IDAgUgovUGcgMTggMCBSCi9LIDE0MT4+CmVuZG9iago0ODUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgNDcyIDAgUgovSyA0ODYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDQyNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA0ODcgMCBSCi9QZyAxOCAwIFIKL0sgMTQyPj4KZW5kb2JqCjQ4NyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NzIgMCBSCi9LIDQ4OCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI4KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ4OSAwIFIKL1BnIDE4IDAgUgovSyAx
NDM+PgplbmRvYmoKNDg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ3MiAw
IFIKL0sgNDkwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MzApXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjQ5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDkxIDAg
UgovUGcgMTggMCBSCi9LIDE0ND4+CmVuZG9iago0OTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDcyIDAgUgovSyA0OTIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQzMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0OTMgMCBSCi9QZyAxOCAwIFIKL0sgMTQ1Pj4KZW5kb2JqCjQ5MyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NzIgMCBSCi9LIDQ5NCAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDM0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NzIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgMzU2IDAgUgovSyBbNDczIDAgUiA0NzUgMCBSIDQ3NyAwIFIg
NDc5IDAgUiA0ODEgMCBSIDQ4MyAwIFIgNDg1IDAgUiA0ODcgMCBSIDQ4OSAwIFIgNDkxIDAgUiA0
OTMgMCBSXT4+CmVuZG9iago0OTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDQ5NiAwIFIKL1BnIDE4IDAgUgovSyAxNDY+PgplbmRvYmoKNDk2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sgNDk3IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ5OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDk4IDAgUgovUGcgMTggMCBSCi9LIDE0Nz4+CmVuZG9i
ago0OTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDk1IDAgUgovSyA0OTkg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTAxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MDAgMCBSCi9QZyAxOCAw
IFIKL0sgMTQ4Pj4KZW5kb2JqCjUwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA0OTUgMCBSCi9LIDUwMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
NDE4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago1MDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDUwMiAwIFIKL1BnIDE4IDAgUgovSyAxNDk+PgplbmRvYmoKNTAyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sgNTAzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0MjApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNTA0IDAgUgovUGcgMTggMCBSCi9LIDE1MD4+CmVuZG9iago1MDQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDk1IDAgUgovSyA1MDUgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMildPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTA3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MDYgMCBSCi9QZyAxOCAwIFIKL0sg
MTUxPj4KZW5kb2JqCjUwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0OTUg
MCBSCi9LIDUwNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI0KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago1MDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUwOCAw
IFIKL1BnIDE4IDAgUgovSyAxNTI+PgplbmRvYmoKNTA4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sgNTA5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDA0MjYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjUxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNTEwIDAgUgovUGcgMTggMCBSCi9LIDE1Mz4+CmVuZG9iago1MTAgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDk1IDAgUgovSyA1MTEgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNTEzIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MTIgMCBSCi9QZyAxOCAwIFIKL0sgMTU0Pj4K
ZW5kb2JqCjUxMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0OTUgMCBSCi9L
IDUxMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDMwKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1
MTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxNCAwIFIKL1Bn
IDE4IDAgUgovSyAxNTU+PgplbmRvYmoKNTE0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDQ5NSAwIFIKL0sgNTE1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDA0MzIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjUxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNTE2IDAgUgovUGcgMTggMCBSCi9LIDE1Nj4+CmVuZG9iago1MTYgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDk1IDAgUgovSyA1MTcgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDk1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RSCi9QIDM1NiAwIFIKL0sgWzQ5NiAwIFIgNDk4IDAgUiA1MDAgMCBSIDUwMiAw
IFIgNTA0IDAgUiA1MDYgMCBSIDUwOCAwIFIgNTEwIDAgUiA1MTIgMCBSIDUxNCAwIFIgNTE2IDAg
Ul0+PgplbmRvYmoKMzU2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDI0
IDAgUgovUGcgMTggMCBSCi9LIFszNTcgMCBSIDIwIDM4MCAwIFIgNDAzIDAgUiA0MjYgMCBSIDQ0
OSAwIFIgNDcyIDAgUiA0OTUgMCBSXT4+CmVuZG9iago1MTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxOCAwIFIKL1BnIDE4IDAgUgovSyAxNTc+PgplbmRvYmoK
NTE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDI0IDAgUgovUGcgMTggMCBS
Ci9LIFsyMSA1MTkgMCBSXT4+CmVuZG9iago1MjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDUyMCAwIFIKL1BnIDE4IDAgUgovSyAxNTg+PgplbmRvYmoKNTIwIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9LIDUyMSAwIFI+PgplbmRv
YmoKNTIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MjIgMCBS
Ci9QZyAxOCAwIFIKL0sgMTU5Pj4KZW5kb2JqCjUyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNTIyIDAgUgovUGcgMTggMCBSCi9LIDE2MD4+CmVuZG9iago1MjIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgWzUyMyAwIFIgNTI0
IDAgUl0+PgplbmRvYmoKNTI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA1MjUgMCBSCi9QZyAxOCAwIFIKL0sgMTYxPj4KZW5kb2JqCjUyNSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0IDAgUgovSyA1MjYgMCBSPj4KZW5kb2JqCjUyOCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTI3IDAgUgovUGcgMjAgMCBS
Ci9LIDA+PgplbmRvYmoKNTI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQg
MCBSCi9LIDUyOCAwIFI+PgplbmRvYmoKMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
RG9jdW1lbnQKL0xhbmcgKGVuKQovUCAyMyAwIFIKL0sgWzI1IDAgUiAyNyAwIFIgMjkgMCBSIDMx
IDAgUiA0NCAwIFIgNDcgMCBSIDQ5IDAgUiA1MCAwIFIgNTIgMCBSIDE1OSAwIFIgMTY2IDAgUiAx
NjggMCBSIDE3MCAwIFIgMTcyIDAgUiAxNzMgMCBSIDE3NCAwIFIgMTc2IDAgUiAxNzcgMCBSIDE3
OCAwIFIgMTgwIDAgUiAxODEgMCBSIDE4MiAwIFIgMTg0IDAgUiAxODUgMCBSIDE4NiAwIFIgMTg4
IDAgUiAxODkgMCBSIDE5MCAwIFIgMjA3IDAgUiAyMDkgMCBSIDIzMCAwIFIgMjMyIDAgUiAyMzQg
MCBSIDIzOSAwIFIgMjQ0IDAgUiAyNDkgMCBSIDI1MSAwIFIgMjUzIDAgUiAyNTcgMCBSIDMyMyAw
IFIgMzUyIDAgUiAzNTQgMCBSIDM1NiAwIFIgNTE4IDAgUiA1MjAgMCBSIDUyMiAwIFIgNTI1IDAg
UiA1MjcgMCBSXT4+CmVuZG9iago1MjkgMCBvYmoKWzUwIDAgUiA1NCAwIFIgNTYgMCBSIDU4IDAg
UiA2MSAwIFIgODUgMCBSIDUyIDAgUiAyNiAwIFIgMjggMCBSIDMwIDAgUiAzMyAwIFIgMzQgMCBS
IDM1IDAgUiAzNyAwIFIgMzggMCBSIDM5IDAgUiA0MCAwIFIgNDEgMCBSIDQyIDAgUiA0MyAwIFIg
NDUgMCBSIDQ2IDAgUiA0OCAwIFIgNDkgMCBSIDUxIDAgUiA1NSAwIFIgNTcgMCBSIDU5IDAgUiA2
MiAwIFIgNjUgMCBSIDY3IDAgUiA2OSAwIFIgNzIgMCBSIDc0IDAgUiA3NiAwIFIgNzkgMCBSIDgx
IDAgUiA4MyAwIFIgODYgMCBSXQplbmRvYmoKNTMwIDAgb2JqClsxMDkgMCBSIDE1MCAwIFIgNTIg
MCBSIDE2NiAwIFIgODkgMCBSIDkxIDAgUiA5MyAwIFIgOTYgMCBSIDk4IDAgUiAxMDAgMCBSIDEw
MyAwIFIgMTA1IDAgUiAxMDcgMCBSIDExMCAwIFIgMTEzIDAgUiAxMTUgMCBSIDExNyAwIFIgMTE4
IDAgUiAxMTkgMCBSIDEyMCAwIFIgMTIzIDAgUiAxMjUgMCBSIDEyNyAwIFIgMTMwIDAgUiAxMzIg
MCBSIDEzNCAwIFIgMTM3IDAgUiAxMzkgMCBSIDE0MSAwIFIgMTQ0IDAgUiAxNDYgMCBSIDE0OCAw
IFIgMTUxIDAgUiAxNTQgMCBSIDE1NiAwIFIgMTU4IDAgUiAxNjAgMCBSIDE2MSAwIFIgMTYyIDAg
UiAxNjMgMCBSIDE2NCAwIFIgMTY1IDAgUiAxNjcgMCBSIDE2OSAwIFJdCmVuZG9iago1MzEgMCBv
YmoKWzIwNyAwIFIgMjMwIDAgUiAxNzEgMCBSIDE3MiAwIFIgMTczIDAgUiAxNzUgMCBSIDE3NiAw
IFIgMTc3IDAgUiAxNzkgMCBSIDE4MCAwIFIgMTgxIDAgUiAxODMgMCBSIDE4NCAwIFIgMTg1IDAg
UiAxODcgMCBSIDE4OCAwIFIgMTg5IDAgUiAxOTIgMCBSIDE5MyAwIFIgMTk0IDAgUiAxOTYgMCBS
IDE5NyAwIFIgMTk4IDAgUiAyMDAgMCBSIDIwMSAwIFIgMjAyIDAgUiAyMDQgMCBSIDIwNSAwIFIg
MjA2IDAgUiAyMDggMCBSIDIxMSAwIFIgMjEyIDAgUiAyMTMgMCBSIDIxNSAwIFIgMjE2IDAgUiAy
MTcgMCBSIDIxOSAwIFIgMjIwIDAgUiAyMjEgMCBSIDIyMyAwIFIgMjI0IDAgUiAyMjUgMCBSIDIy
NyAwIFIgMjI4IDAgUiAyMjkgMCBSIDIzMSAwIFIgMjMzIDAgUiAyMzUgMCBSIDIzNyAwIFIgMjM4
IDAgUiAyNDAgMCBSIDI0MiAwIFIgMjQzIDAgUiAyNDUgMCBSIDI0NyAwIFIgMjQ4IDAgUiAyNTAg
MCBSXQplbmRvYmoKNTMyIDAgb2JqClsyNTEgMCBSIDI1OSAwIFIgMjYxIDAgUiAyNjMgMCBSIDI2
NSAwIFIgMjY3IDAgUiAyNjkgMCBSIDI1NyAwIFIgMzUyIDAgUiAzNTggMCBSIDM2MCAwIFIgMzYy
IDAgUiAzNjQgMCBSIDM2NiAwIFIgMzY4IDAgUiAzNzAgMCBSIDM3MiAwIFIgMzc0IDAgUiAzNzYg
MCBSIDM3OCAwIFIgMzU2IDAgUiA1MTggMCBSIDI1MiAwIFIgMjU0IDAgUiAyNTUgMCBSIDI1NiAw
IFIgMjYwIDAgUiAyNjIgMCBSIDI2NCAwIFIgMjY2IDAgUiAyNjggMCBSIDI3MCAwIFIgMjczIDAg
UiAyNzUgMCBSIDI3NyAwIFIgMjc5IDAgUiAyODEgMCBSIDI4MyAwIFIgMjg2IDAgUiAyODggMCBS
IDI5MCAwIFIgMjkyIDAgUiAyOTQgMCBSIDI5NiAwIFIgMjk5IDAgUiAzMDEgMCBSIDMwMyAwIFIg
MzA1IDAgUiAzMDcgMCBSIDMwOSAwIFIgMzEyIDAgUiAzMTQgMCBSIDMxNiAwIFIgMzE4IDAgUiAz
MjAgMCBSIDMyMiAwIFIgMzI1IDAgUiAzMjYgMCBSIDMyNyAwIFIgMzI5IDAgUiAzMzAgMCBSIDMz
MSAwIFIgMzMzIDAgUiAzMzQgMCBSIDMzNSAwIFIgMzM3IDAgUiAzMzggMCBSIDMzOSAwIFIgMzQw
IDAgUiAzNDEgMCBSIDM0MyAwIFIgMzQ0IDAgUiAzNDUgMCBSIDM0NyAwIFIgMzQ4IDAgUiAzNDkg
MCBSIDM1MCAwIFIgMzUxIDAgUiAzNTMgMCBSIDM1NSAwIFIgMzU5IDAgUiAzNjEgMCBSIDM2MyAw
IFIgMzY1IDAgUiAzNjcgMCBSIDM2OSAwIFIgMzcxIDAgUiAzNzMgMCBSIDM3NSAwIFIgMzc3IDAg
UiAzNzkgMCBSIDM4MiAwIFIgMzg0IDAgUiAzODYgMCBSIDM4OCAwIFIgMzkwIDAgUiAzOTIgMCBS
IDM5NCAwIFIgMzk2IDAgUiAzOTggMCBSIDQwMCAwIFIgNDAyIDAgUiA0MDUgMCBSIDQwNyAwIFIg
NDA5IDAgUiA0MTEgMCBSIDQxMyAwIFIgNDE1IDAgUiA0MTcgMCBSIDQxOSAwIFIgNDIxIDAgUiA0
MjMgMCBSIDQyNSAwIFIgNDI4IDAgUiA0MzAgMCBSIDQzMiAwIFIgNDM0IDAgUiA0MzYgMCBSIDQz
OCAwIFIgNDQwIDAgUiA0NDIgMCBSIDQ0NCAwIFIgNDQ2IDAgUiA0NDggMCBSIDQ1MSAwIFIgNDUz
IDAgUiA0NTUgMCBSIDQ1NyAwIFIgNDU5IDAgUiA0NjEgMCBSIDQ2MyAwIFIgNDY1IDAgUiA0Njcg
MCBSIDQ2OSAwIFIgNDcxIDAgUiA0NzQgMCBSIDQ3NiAwIFIgNDc4IDAgUiA0ODAgMCBSIDQ4MiAw
IFIgNDg0IDAgUiA0ODYgMCBSIDQ4OCAwIFIgNDkwIDAgUiA0OTIgMCBSIDQ5NCAwIFIgNDk3IDAg
UiA0OTkgMCBSIDUwMSAwIFIgNTAzIDAgUiA1MDUgMCBSIDUwNyAwIFIgNTA5IDAgUiA1MTEgMCBS
IDUxMyAwIFIgNTE1IDAgUiA1MTcgMCBSIDUxOSAwIFIgNTIxIDAgUiA1MjMgMCBSIDUyNCAwIFIg
NTI2IDAgUl0KZW5kb2JqCjUzMyAwIG9iagpbNTI4IDAgUl0KZW5kb2JqCjUzNCAwIG9iago8PC9U
eXBlIC9QYXJlbnRUcmVlCi9OdW1zIFswIDUyOSAwIFIgMSA1MzAgMCBSIDIgNTMxIDAgUiAzIDUz
MiAwIFIgNCA1MzMgMCBSXT4+CmVuZG9iago1MzUgMCBvYmoKPDwvTGltaXRzIFsobm9kZTAwMDAw
MDQyKSAobm9kZTAwMDAwNDM0KV0KL05hbWVzIFsobm9kZTAwMDAwMDQyKSA1NCAwIFIgKG5vZGUw
MDAwMDA0NCkgNTYgMCBSIChub2RlMDAwMDAwNDYpIDU4IDAgUiAobm9kZTAwMDAwMzA1KSAyNTkg
MCBSIChub2RlMDAwMDAzMDcpIDI2MSAwIFIgKG5vZGUwMDAwMDMwOSkgMjYzIDAgUiAobm9kZTAw
MDAwMzExKSAyNjUgMCBSIChub2RlMDAwMDAzMTMpIDI2NyAwIFIgKG5vZGUwMDAwMDMxNSkgMjY5
IDAgUiAobm9kZTAwMDAwNDE0KSAzNTggMCBSIChub2RlMDAwMDA0MTYpIDM2MCAwIFIgKG5vZGUw
MDAwMDQxOCkgMzYyIDAgUiAobm9kZTAwMDAwNDIwKSAzNjQgMCBSIChub2RlMDAwMDA0MjIpIDM2
NiAwIFIgKG5vZGUwMDAwMDQyNCkgMzY4IDAgUiAobm9kZTAwMDAwNDI2KSAzNzAgMCBSIChub2Rl
MDAwMDA0MjgpIDM3MiAwIFIgKG5vZGUwMDAwMDQzMCkgMzc0IDAgUiAobm9kZTAwMDAwNDMyKSAz
NzYgMCBSIChub2RlMDAwMDA0MzQpIDM3OCAwIFJdPj4KZW5kb2JqCjUzNiAwIG9iago8PC9LaWRz
IFs1MzUgMCBSXT4+CmVuZG9iagoyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RUcmVlUm9vdAovSyAy
NCAwIFIKL1BhcmVudFRyZWVOZXh0S2V5IDUKL1BhcmVudFRyZWUgNTM0IDAgUgovSURUcmVlIDUz
NiAwIFI+PgplbmRvYmoKNTM3IDAgb2JqCjw8L1R5cGUgL0NhdGFsb2cKL1BhZ2VzIDIyIDAgUgov
TWFya0luZm8gPDwvVHlwZSAvTWFya0luZm8KL01hcmtlZCB0cnVlPj4KL1N0cnVjdFRyZWVSb290
IDIzIDAgUgovVmlld2VyUHJlZmVyZW5jZXMgPDwvVHlwZSAvVmlld2VyUHJlZmVyZW5jZXMKL0Rp
c3BsYXlEb2NUaXRsZSB0cnVlPj4KL0xhbmcgKGVuKT4+CmVuZG9iago1MzggMCBvYmoKPDwvTGVu
Z3RoMSA0NTYxNgovRmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDExNTY3Pj4gc3RyZWFtCnic
7X0JdFRV1u4+Z59zp5puJVWVVKaqSihCCJCQCQNBSmQOIiIiUzBMYZAhElAxIKFtZ2mgEQiIMjYi
IsZAq2BQ1GgrQwMt0UZEtAG17RL5fagYkpP37q2Ewb97/f3W+t97a71V307dOlV169xz9j57vLdu
gACAHaoAofTW27NyZk6yVgCQpwFgxMSZ48vPukpfAyBhANgx8d65/hv3dFUAeB8AOrysfMrMMfTu
CwC02vh8yviKcpBBBgBjf+uUGfPL/nB09/8AKNgC0OnQ1MnjJ3WYPrgIgIwFgIKpUyePt7+c6Acg
NwBAu6kz595fnhbYBDCxHGDImzNmTxy/b/GuGwAcIYD0CTPH31/u/VHqDACXAMA/a/zMycEdNz0I
gH0AiCifXTG35SSMBiDxxuflcyaXLxi/6WsAuRpAfh4AKChAW1oAgQDE1uAQyIT7wQoUdAiBMbPv
aAAUYIBgouWvRn//BARAnimSAfTAz3N+yXEcNt65FrEvm+/Qca9veOyPL93lKPoRfIr5yReNxwrb
nn+e07TTcVidAsQYWVvfbCWtAw7Ac/kaAJISecZPoIzGAFCLgigxSpmxbwgg1HbMoWV9J4Ef/Jep
5BIuslaeSc6UAmlpaWndwTiCMTNXhAPgAgaG7FLBDwwo+CEIGZAPN0B36AX9YSDcCdOgHB6AB1Nj
LlOzH2OfDpDZus9NMBCKYTzcDXPMfaClpeXMv6Zvn4x/6dec+md4TZY4Q0qgk1+vocGBk2pCt430
fzAq0LnTr176ddlfA0NrbPP9r7e0DB3JEvmoGp5Ug0GlhgXTvvxXH37ZuVPx0JH+10mHvn1au+1b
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
cmVhbQplbmRvYmoKNTM5IDAgb2JqCjw8L1R5cGUgL0ZvbnREZXNjcmlwdG9yCi9Gb250TmFtZSAv
QUFBQUFBK0RlamFWdVNhbnMtQm9sZAovRmxhZ3MgNAovQXNjZW50IDkyOC4yMjI2NgovRGVzY2Vu
dCAtMjM1LjgzOTg0Ci9TdGVtViA5MS43OTY4NzUKL0NhcEhlaWdodCAzNTguMzk4NDQKL0l0YWxp
Y0FuZ2xlIDAKL0ZvbnRCQm94IFstMTA2OS4zMzU5NCAtNDE1LjAzOTA2IDE5NzUuMDk3NyAxMTc1
LjI5Mjk3XQovRm9udEZpbGUyIDUzOCAwIFI+PgplbmRvYmoKNTQwIDAgb2JqCjw8L1R5cGUgL0Zv
bnQKL0ZvbnREZXNjcmlwdG9yIDUzOSAwIFIKL0Jhc2VGb250IC9BQUFBQUErRGVqYVZ1U2Fucy1C
b2xkCi9TdWJ0eXBlIC9DSURGb250VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVudGl0eQovQ0lEU3lz
dGVtSW5mbyA8PC9SZWdpc3RyeSAoQWRvYmUpCi9PcmRlcmluZyAoSWRlbnRpdHkpCi9TdXBwbGVt
ZW50IDA+PgovVyBbMCBbNjAwLjA5NzY2IDAgMCAzNDguMTQ0NTNdIDggWzEwMDEuOTUzMTMgMCAw
IDQ1Ny4wMzEyNSA0NTcuMDMxMjUgMCA4MzcuODkwNjMgMzc5Ljg4MjgxIDQxNS4wMzkwNiAzNzku
ODgyODEgMzY1LjIzNDM4XSAxOSAyNyA2OTUuODAwNzggMjkgWzM5OS45MDIzNF0gMzQgWzU4MC4w
NzgxMyAwIDc3My45MjU3OCA3NjIuMjA3MDMgNzMzLjg4NjcyIDgzMC4wNzgxMyA2ODMuMTA1NDcg
NjgzLjEwNTQ3IDgyMC44MDA3OCAwIDM3Mi4wNzAzMSAwIDc3NC45MDIzNCA2MzcuMjA3MDMgOTk1
LjExNzE5IDgzNi45MTQwNiA4NTAuMDk3NjYgNzMyLjkxMDE2IDg1MC4wOTc2NiA3NzAuMDE5NTMg
NzIwLjIxNDg0IDY4Mi4xMjg5MSA4MTIuMDExNzIgNzczLjkyNTc4IDExMDMuMDI3MzRdIDY4IFs2
NzQuODA0NjkgNzE1LjgyMDMxIDU5Mi43NzM0NCA3MTUuODIwMzEgNjc4LjIyMjY2IDQzNS4wNTg1
OSA3MTUuODIwMzEgNzExLjkxNDA2IDM0Mi43NzM0NCAwIDY2NS4wMzkwNiAzNDIuNzczNDQgMTA0
MS45OTIxOSA3MTEuOTE0MDYgNjg3LjAxMTcyIDcxNS44MjAzMSAwIDQ5My4xNjQwNiA1OTUuMjE0
ODQgNDc4LjAyNzM0IDcxMS45MTQwNiA2NTEuODU1NDcgOTIzLjgyODEzIDY0NS4wMTk1MyA2NTEu
ODU1NDcgNTgyLjAzMTI1XSA5NyAzMjI5IDgzNy44OTA2MyA1MDM3IFs4MTAuMDU4NTkgNzQxLjIx
MDk0IDc0MS4yMTA5NF1dCi9EVyAwPj4KZW5kb2JqCjU0MSAwIG9iago8PC9GaWx0ZXIgL0ZsYXRl
RGVjb2RlCi9MZW5ndGggMzQzPj4gc3RyZWFtCnicXZLLboMwEEX3/govm0XkB5CHhJAICRKLPlSa
DyBmoJaKQcZZ8PeVPTSRugDpjO947niGFdW5MtpR9mFHVYOjnTathXm8WwX0Br02REjaauVWCn81
NBNhRXWul9nBUJluJGlKKfuEXs/OLvQlb8cbbAh7ty1YbXr6ci3qDWH1fZp+YADjKCdZRlvoCCte
m+mtGYCykLatWjBOu2V7Leqn4muZgMrAAt2osYV5ahTYxvRAUs45z2halmWZETDtv/MDZt069d3Y
oI4ymnIueRbogJQEEqdA0QHpjJQHkhKpRCoCxcdAOxFof/FUHH2elEIGP2vlh4+nbSzG8SaJNfkl
kFhtnbBYjJRjTYHBy5+7EERljMoY79yhMkZlgo3vUJkkGMQe9zIjqYhyTyLKS/+gJ87XBtCyf1u/
A4/Bqbu1YFxYlDAsPyZt4LFL0zj5LP/9As+KrVoKZW5kc3RyZWFtCmVuZG9iago0IDAgb2JqCjw8
L1R5cGUgL0ZvbnQKL1N1YnR5cGUgL1R5cGUwCi9CYXNlRm9udCAvQUFBQUFBK0RlamFWdVNhbnMt
Qm9sZAovRW5jb2RpbmcgL0lkZW50aXR5LUgKL0Rlc2NlbmRhbnRGb250cyBbNTQwIDAgUl0KL1Rv
VW5pY29kZSA1NDEgMCBSPj4KZW5kb2JqCjU0MiAwIG9iago8PC9MZW5ndGgxIDQ3OTEyCi9GaWx0
ZXIgL0ZsYXRlRGVjb2RlCi9MZW5ndGggMTM0MDg+PiBzdHJlYW0KeJztvQl8VFW2L7z2dKYaTw0Z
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
ttDhSKGaWVHs1GEdEyLkC4gnpLPYTPtUWgpbdLXegoVg3JDKaAaJux5sxqMw1PHXr+LNAi5jRdch
zqkAkl9yQQr0gom+sNThoT2U7vZItxLRXYUYSUmIVuOTxvS+qqiGdPFsfHnFFxoZ492XoKNS6PVm
95ftsCVETqgPj4oTgFp6usg57C3p9paOWe6YzX59+11RVeecd4HIWYbbK2ByMb13e5JvW7G/Zuqt
+IBQZ8fck9/q6iRXxyyP8ziThTI7ldt5afgboCeM/5kT+IdTq//xfzzJ2+Ah6UZYhjPgPRIDNSQG
donj0qtwGq+GHfgcFODVcAYfAGChUMpC4XMWChUsFCpZKBSwUNjBQmEdC4W9LBRWs1BYhg+IztsA
iXG6no8tAjtbAkdZBcyTUuAos8JRug2OShkwT6JwFN8rHu0VbAgcpfPhqHQejjI/HJXGwDx6UvSE
ALB1cJS5oJSea29lZ+CAGFP+RtxP/o+Jnoci5oJDtBAeYi54iLbAQ/hjSBX7zAGHcBa8g7Paz9Bn
AvtyIxwSx+mXxvsPifeRUXCI9oA5xAv9mAP203q4UVoN42k9DBT7NEPkRf91UkDkIP+artdlJ4n5
+Z853/9XJL2Kwv87zx+kIAUpSEEKUpCCFKQgBSlIQQpSkIIUpCAFKUhBClKQghSkIAUpSEEKUpCC
FKQgBSlIQQpSkIL0fwJREH9b+x8Jr4YD//9LE6QgBSlIQQrSv/6eQpCCFKQg/c8SBai59oHXiu1/
t1xBClKQghSkIAUpSEEKUpCCFKQgBSlIQQpSkIIUpCAF6b9ObAWkMi3wkOsh9X8Av5Q1ZAplbmRz
dHJlYW0KZW5kb2JqCjU0MyAwIG9iago8PC9UeXBlIC9Gb250RGVzY3JpcHRvcgovRm9udE5hbWUg
L0JBQUFBQStEZWphVnVTYW5zCi9GbGFncyA0Ci9Bc2NlbnQgOTI4LjIyMjY2Ci9EZXNjZW50IC0y
MzUuODM5ODQKL1N0ZW1WIDQ1Ljg5ODQzOAovQ2FwSGVpZ2h0IDM1OC4zOTg0NAovSXRhbGljQW5n
bGUgMAovRm9udEJCb3ggWy0xMDIwLjUwNzgxIC00NjIuODkwNjMgMTc5My40NTcgMTIzMi40MjE4
OF0KL0ZvbnRGaWxlMiA1NDIgMCBSPj4KZW5kb2JqCjU0NCAwIG9iago8PC9UeXBlIC9Gb250Ci9G
b250RGVzY3JpcHRvciA1NDMgMCBSCi9CYXNlRm9udCAvQkFBQUFBK0RlamFWdVNhbnMKL1N1YnR5
cGUgL0NJREZvbnRUeXBlMgovQ0lEVG9HSURNYXAgL0lkZW50aXR5Ci9DSURTeXN0ZW1JbmZvIDw8
L1JlZ2lzdHJ5IChBZG9iZSkKL09yZGVyaW5nIChJZGVudGl0eSkKL1N1cHBsZW1lbnQgMD4+Ci9X
IFswIFs2MDAuMDk3NjYgMCAwIDMxNy44NzEwOV0gOCBbOTUwLjE5NTMxIDc3OS43ODUxNiAyNzQu
OTAyMzQgMzkwLjEzNjcyIDM5MC4xMzY3MiAwIDgzNy44OTA2MyAzMTcuODcxMDkgMzYwLjgzOTg0
IDMxNy44NzEwOSAzMzYuOTE0MDZdIDE5IDI4IDYzNi4yMzA0NyAyOSBbMzM2LjkxNDA2IDAgMCA4
MzcuODkwNjMgMCAwIDAgNjg0LjA4MjAzIDY4Ni4wMzUxNiA2OTguMjQyMTkgNzcwLjAxOTUzIDYz
MS44MzU5NCA1NzUuMTk1MzEgNzc0LjkwMjM0IDc1MS45NTMxMyAyOTQuOTIxODggMjk0LjkyMTg4
IDY1NS43NjE3MiA1NTcuMTI4OTEgODYyLjc5Mjk3IDc0OC4wNDY4OCA3ODcuMTA5MzggNjAzLjAy
NzM0IDAgNjk0LjgyNDIyIDYzNC43NjU2MyA2MTAuODM5ODQgNzMxLjkzMzU5IDY4NC4wODIwMyA5
ODguNzY5NTNdIDY4IFs2MTIuNzkyOTcgNjM0Ljc2NTYzIDU0OS44MDQ2OSA2MzQuNzY1NjMgNjE1
LjIzNDM4IDM1Mi4wNTA3OCA2MzQuNzY1NjMgNjMzLjc4OTA2IDI3Ny44MzIwMyAyNzcuODMyMDMg
NTc5LjEwMTU2IDI3Ny44MzIwMyA5NzQuMTIxMDkgNjMzLjc4OTA2IDYxMS44MTY0MSA2MzQuNzY1
NjMgNjM0Ljc2NTYzIDQxMS4xMzI4MSA1MjAuOTk2MDkgMzkyLjA4OTg0IDYzMy43ODkwNiA1OTEu
Nzk2ODggODE3Ljg3MTA5IDU5MS43OTY4OCA1OTEuNzk2ODggNTI0LjkwMjM0XSAxMDcgWzEwMDBd
IDExNSBbODM3Ljg5MDYzXSAxMjEgWzMxNy44NzEwOV0gMTUzIFs4MzcuODkwNjNdIDI4MTIgWzMx
Ny44NzEwOV0gMzIyOSBbODM3Ljg5MDYzXSA1MDQxIFs2ODguOTY0ODQgNjI5Ljg4MjgxIDYyOS44
ODI4MSA5NjYuNzk2ODhdXQovRFcgNTAwPj4KZW5kb2JqCjU0NSAwIG9iago8PC9GaWx0ZXIgL0Zs
YXRlRGVjb2RlCi9MZW5ndGggMzM3Pj4gc3RyZWFtCnicXZLNboMwDIDveYoc10NFgNIOCSFBGBKH
/WisD0CJYUgjRCE98PZT7K6VdgDrc+zkAyeQTdXoyfHgwy59C44Pk1YW1uVqe+AXGCfNwoirqXc3
wnc/d4YFsqnabXUwN3pYWJZxHnzCOK3ObvypUMsFdix4twrspEf+dJbtjgXt1ZgfmEE7LliecwUD
C+RrZ966GXiAbftGgXaT2/Zn2T4qvjYDPEIOyaZfFKym68F2egSWCSFEzrO6ruucgVb/1lPqugz9
d2exOs55JkQkckbBU1whHUukIkU6UWUZEqVEJ6SUqEIq6mPOs0iEMZEkwl1kWnmKwgjtbh7HP6vH
RzzjhkKSXYKniBeksKJkScoHUia7A9nFCSULDEmEyQNVJtR+9JVhXIY598Gv1aUQNy0S8f/Pz/k+
nP5qLWiHlwEH4kcxabjfF7MY3+WfX3sxp9QKZW5kc3RyZWFtCmVuZG9iago1IDAgb2JqCjw8L1R5
cGUgL0ZvbnQKL1N1YnR5cGUgL1R5cGUwCi9CYXNlRm9udCAvQkFBQUFBK0RlamFWdVNhbnMKL0Vu
Y29kaW5nIC9JZGVudGl0eS1ICi9EZXNjZW5kYW50Rm9udHMgWzU0NCAwIFJdCi9Ub1VuaWNvZGUg
NTQ1IDAgUj4+CmVuZG9iagp4cmVmCjAgNTQ2CjAwMDAwMDAwMDAgNjU1MzUgZiAKMDAwMDAwMDAx
NSAwMDAwMCBuIAowMDAwMTg2NzY0IDAwMDAwIG4gCjAwMDAwMDAyODcgMDAwMDAgbiAKMDAwMDI1
OTY4MiAwMDAwMCBuIAowMDAwMjc1MDEyIDAwMDAwIG4gCjAwMDAwMDA2OTIgMDAwMDAgbiAKMDAw
MDAwMDMyNCAwMDAwMCBuIAowMDAwMDI2OTkxIDAwMDAwIG4gCjAwMDAxODcwMjcgMDAwMDAgbiAK
MDAwMDAzNDE1NCAwMDAwMCBuIAowMDAwMTg3MjY4IDAwMDAwIG4gCjAwMDAwNDA1MjUgMDAwMDAg
biAKMDAwMDA0MDYwMiAwMDAwMCBuIAowMDAwMDQwNjgxIDAwMDAwIG4gCjAwMDAwNzk1MTQgMDAw
MDAgbiAKMDAwMDExOTk1MCAwMDAwMCBuIAowMDAwMTU5NDI2IDAwMDAwIG4gCjAwMDAxODc1ODMg
MDAwMDAgbiAKMDAwMDE3NTMzNyAwMDAwMCBuIAowMDAwMTg3ODI1IDAwMDAwIG4gCjAwMDAxODU4
NDMgMDAwMDAgbiAKMDAwMDE4ODA1NyAwMDAwMCBuIAowMDAwMjQ2MTQ2IDAwMDAwIG4gCjAwMDAy
NDI1NTkgMDAwMDAgbiAKMDAwMDE4ODIxNyAwMDAwMCBuIAowMDAwMTg4MTQwIDAwMDAwIG4gCjAw
MDAxODgzNTkgMDAwMDAgbiAKMDAwMDE4ODI4MiAwMDAwMCBuIAowMDAwMTg4NTA4IDAwMDAwIG4g
CjAwMDAxODg0MzEgMDAwMDAgbiAKMDAwMDE4OTUzMCAwMDAwMCBuIAowMDAwMTg4ODAwIDAwMDAw
IG4gCjAwMDAxODg1NzIgMDAwMDAgbiAKMDAwMDE4ODY0NCAwMDAwMCBuIAowMDAwMTg4NzIyIDAw
MDAwIG4gCjAwMDAxODk0MjEgMDAwMDAgbiAKMDAwMDE4ODg4MSAwMDAwMCBuIAowMDAwMTg4OTUz
IDAwMDAwIG4gCjAwMDAxODkwMzEgMDAwMDAgbiAKMDAwMDE4OTEwOSAwMDAwMCBuIAowMDAwMTg5
MTg3IDAwMDAwIG4gCjAwMDAxODkyNjUgMDAwMDAgbiAKMDAwMDE4OTM0MyAwMDAwMCBuIAowMDAw
MTg5Nzk4IDAwMDAwIG4gCjAwMDAxODk2NDIgMDAwMDAgbiAKMDAwMDE4OTcyMCAwMDAwMCBuIAow
MDAwMTg5OTQ5IDAwMDAwIG4gCjAwMDAxODk4NzEgMDAwMDAgbiAKMDAwMDE5MDAxMyAwMDAwMCBu
IAowMDAwMTkwMTkwIDAwMDAwIG4gCjAwMDAxOTAxMTIgMDAwMDAgbiAKMDAwMDIwMjM0NyAwMDAw
MCBuIAowMDAwMTkxMDQ5IDAwMDAwIG4gCjAwMDAxOTAzNDcgMDAwMDAgbiAKMDAwMDE5MDI2OSAw
MDAwMCBuIAowMDAwMTkwNjA3IDAwMDAwIG4gCjAwMDAxOTA1MjkgMDAwMDAgbiAKMDAwMDE5MDg2
NyAwMDAwMCBuIAowMDAwMTkwNzg5IDAwMDAwIG4gCjAwMDAxOTEzODIgMDAwMDAgbiAKMDAwMDE5
MTIwOCAwMDAwMCBuIAowMDAwMTkxMTMwIDAwMDAwIG4gCjAwMDAxOTIxNjEgMDAwMDAgbiAKMDAw
MDE5MTUyNSAwMDAwMCBuIAowMDAwMTkxNDQ3IDAwMDAwIG4gCjAwMDAxOTE3NjMgMDAwMDAgbiAK
MDAwMDE5MTY4NSAwMDAwMCBuIAowMDAwMTkyMDAxIDAwMDAwIG4gCjAwMDAxOTE5MjMgMDAwMDAg
biAKMDAwMDE5Mjk1NiAwMDAwMCBuIAowMDAwMTkyMzIwIDAwMDAwIG4gCjAwMDAxOTIyNDIgMDAw
MDAgbiAKMDAwMDE5MjU1OCAwMDAwMCBuIAowMDAwMTkyNDgwIDAwMDAwIG4gCjAwMDAxOTI3OTYg
MDAwMDAgbiAKMDAwMDE5MjcxOCAwMDAwMCBuIAowMDAwMTkzNzUxIDAwMDAwIG4gCjAwMDAxOTMx
MTUgMDAwMDAgbiAKMDAwMDE5MzAzNyAwMDAwMCBuIAowMDAwMTkzMzUzIDAwMDAwIG4gCjAwMDAx
OTMyNzUgMDAwMDAgbiAKMDAwMDE5MzU5MSAwMDAwMCBuIAowMDAwMTkzNTEzIDAwMDAwIG4gCjAw
MDAxOTQwODQgMDAwMDAgbiAKMDAwMDE5MzkxMCAwMDAwMCBuIAowMDAwMTkzODMyIDAwMDAwIG4g
CjAwMDAxOTQ4NjAgMDAwMDAgbiAKMDAwMDE5NDIyNiAwMDAwMCBuIAowMDAwMTk0MTQ5IDAwMDAw
IG4gCjAwMDAxOTQ0NjMgMDAwMDAgbiAKMDAwMDE5NDM4NiAwMDAwMCBuIAowMDAwMTk0NzAwIDAw
MDAwIG4gCjAwMDAxOTQ2MjMgMDAwMDAgbiAKMDAwMDE5NTY1NCAwMDAwMCBuIAowMDAwMTk1MDE4
IDAwMDAwIG4gCjAwMDAxOTQ5NDEgMDAwMDAgbiAKMDAwMDE5NTI1NSAwMDAwMCBuIAowMDAwMTk1
MTc4IDAwMDAwIG4gCjAwMDAxOTU0OTMgMDAwMDAgbiAKMDAwMDE5NTQxNSAwMDAwMCBuIAowMDAw
MTk2NDY0IDAwMDAwIG4gCjAwMDAxOTU4MTUgMDAwMDAgbiAKMDAwMDE5NTczNSAwMDAwMCBuIAow
MDAwMTk2MDU4IDAwMDAwIG4gCjAwMDAxOTU5NzggMDAwMDAgbiAKMDAwMDE5NjMwMSAwMDAwMCBu
IAowMDAwMTk2MjIxIDAwMDAwIG4gCjAwMDAxOTY4MDYgMDAwMDAgbiAKMDAwMDE5NjYyOSAwMDAw
MCBuIAowMDAwMTk2NTQ5IDAwMDAwIG4gCjAwMDAxOTc4NjggMDAwMDAgbiAKMDAwMDE5Njk1MyAw
MDAwMCBuIAowMDAwMTk2ODczIDAwMDAwIG4gCjAwMDAxOTcxOTYgMDAwMDAgbiAKMDAwMDE5NzEx
NiAwMDAwMCBuIAowMDAwMTk3Njc5IDAwMDAwIG4gCjAwMDAxOTczNTkgMDAwMDAgbiAKMDAwMDE5
NzQzOSAwMDAwMCBuIAowMDAwMTk3NTE5IDAwMDAwIG4gCjAwMDAxOTc1OTkgMDAwMDAgbiAKMDAw
MDE5ODY4MiAwMDAwMCBuIAowMDAwMTk4MDMzIDAwMDAwIG4gCjAwMDAxOTc5NTMgMDAwMDAgbiAK
MDAwMDE5ODI3NiAwMDAwMCBuIAowMDAwMTk4MTk2IDAwMDAwIG4gCjAwMDAxOTg1MTkgMDAwMDAg
biAKMDAwMDE5ODQzOSAwMDAwMCBuIAowMDAwMTk5NDk2IDAwMDAwIG4gCjAwMDAxOTg4NDcgMDAw
MDAgbiAKMDAwMDE5ODc2NyAwMDAwMCBuIAowMDAwMTk5MDkwIDAwMDAwIG4gCjAwMDAxOTkwMTAg
MDAwMDAgbiAKMDAwMDE5OTMzMyAwMDAwMCBuIAowMDAwMTk5MjUzIDAwMDAwIG4gCjAwMDAyMDAz
MTAgMDAwMDAgbiAKMDAwMDE5OTY2MSAwMDAwMCBuIAowMDAwMTk5NTgxIDAwMDAwIG4gCjAwMDAx
OTk5MDQgMDAwMDAgbiAKMDAwMDE5OTgyNCAwMDAwMCBuIAowMDAwMjAwMTQ3IDAwMDAwIG4gCjAw
MDAyMDAwNjcgMDAwMDAgbiAKMDAwMDIwMTEyNCAwMDAwMCBuIAowMDAwMjAwNDc1IDAwMDAwIG4g
CjAwMDAyMDAzOTUgMDAwMDAgbiAKMDAwMDIwMDcxOCAwMDAwMCBuIAowMDAwMjAwNjM4IDAwMDAw
IG4gCjAwMDAyMDA5NjEgMDAwMDAgbiAKMDAwMDIwMDg4MSAwMDAwMCBuIAowMDAwMjAxNDY2IDAw
MDAwIG4gCjAwMDAyMDEyODkgMDAwMDAgbiAKMDAwMDIwMTIwOSAwMDAwMCBuIAowMDAwMjAyMjYy
IDAwMDAwIG4gCjAwMDAyMDE2MTMgMDAwMDAgbiAKMDAwMDIwMTUzMyAwMDAwMCBuIAowMDAwMjAx
ODU2IDAwMDAwIG4gCjAwMDAyMDE3NzYgMDAwMDAgbiAKMDAwMDIwMjA5OSAwMDAwMCBuIAowMDAw
MjAyMDE5IDAwMDAwIG4gCjAwMDAyMDMwNjMgMDAwMDAgbiAKMDAwMDIwMjU4MyAwMDAwMCBuIAow
MDAwMjAyNjYzIDAwMDAwIG4gCjAwMDAyMDI3NDMgMDAwMDAgbiAKMDAwMDIwMjgyMyAwMDAwMCBu
IAowMDAwMjAyOTAzIDAwMDAwIG4gCjAwMDAyMDI5ODMgMDAwMDAgbiAKMDAwMDIwMzI1MSAwMDAw
MCBuIAowMDAwMjAzMTcxIDAwMDAwIG4gCjAwMDAyMDM0MTIgMDAwMDAgbiAKMDAwMDIwMzMzMiAw
MDAwMCBuIAowMDAwMjAzNTU4IDAwMDAwIG4gCjAwMDAyMDM0NzggMDAwMDAgbiAKMDAwMDIwMzYz
MiAwMDAwMCBuIAowMDAwMjAzNzExIDAwMDAwIG4gCjAwMDAyMDM4NzAgMDAwMDAgbiAKMDAwMDIw
Mzc5MCAwMDAwMCBuIAowMDAwMjAzOTQ0IDAwMDAwIG4gCjAwMDAyMDQwMjMgMDAwMDAgbiAKMDAw
MDIwNDE4MiAwMDAwMCBuIAowMDAwMjA0MTAyIDAwMDAwIG4gCjAwMDAyMDQyNTYgMDAwMDAgbiAK
MDAwMDIwNDMzNSAwMDAwMCBuIAowMDAwMjA0NDk2IDAwMDAwIG4gCjAwMDAyMDQ0MTUgMDAwMDAg
biAKMDAwMDIwNDU3MCAwMDAwMCBuIAowMDAwMjA0NjUwIDAwMDAwIG4gCjAwMDAyMDQ4MTEgMDAw
MDAgbiAKMDAwMDIwNDczMCAwMDAwMCBuIAowMDAwMjA0ODg1IDAwMDAwIG4gCjAwMDAyMDQ5NjUg
MDAwMDAgbiAKMDAwMDIwNjMzNyAwMDAwMCBuIAowMDAwMjA1MjgyIDAwMDAwIG4gCjAwMDAyMDUw
NDUgMDAwMDAgbiAKMDAwMDIwNTEyMCAwMDAwMCBuIAowMDAwMjA1MjAxIDAwMDAwIG4gCjAwMDAy
MDU2MDUgMDAwMDAgbiAKMDAwMDIwNTM2OCAwMDAwMCBuIAowMDAwMjA1NDQzIDAwMDAwIG4gCjAw
MDAyMDU1MjQgMDAwMDAgbiAKMDAwMDIwNTkyOCAwMDAwMCBuIAowMDAwMjA1NjkxIDAwMDAwIG4g
CjAwMDAyMDU3NjYgMDAwMDAgbiAKMDAwMDIwNTg0NyAwMDAwMCBuIAowMDAwMjA2MjUxIDAwMDAw
IG4gCjAwMDAyMDYwMTQgMDAwMDAgbiAKMDAwMDIwNjA4OSAwMDAwMCBuIAowMDAwMjA2MTcwIDAw
MDAwIG4gCjAwMDAyMDY1NDkgMDAwMDAgbiAKMDAwMDIwNjQ2OCAwMDAwMCBuIAowMDAwMjA4MjQ2
IDAwMDAwIG4gCjAwMDAyMDY4NjggMDAwMDAgbiAKMDAwMDIwNjYzMSAwMDAwMCBuIAowMDAwMjA2
NzA2IDAwMDAwIG4gCjAwMDAyMDY3ODcgMDAwMDAgbiAKMDAwMDIwNzE5MSAwMDAwMCBuIAowMDAw
MjA2OTU0IDAwMDAwIG4gCjAwMDAyMDcwMjkgMDAwMDAgbiAKMDAwMDIwNzExMCAwMDAwMCBuIAow
MDAwMjA3NTE0IDAwMDAwIG4gCjAwMDAyMDcyNzcgMDAwMDAgbiAKMDAwMDIwNzM1MiAwMDAwMCBu
IAowMDAwMjA3NDMzIDAwMDAwIG4gCjAwMDAyMDc4MzcgMDAwMDAgbiAKMDAwMDIwNzYwMCAwMDAw
MCBuIAowMDAwMjA3Njc1IDAwMDAwIG4gCjAwMDAyMDc3NTYgMDAwMDAgbiAKMDAwMDIwODE2MCAw
MDAwMCBuIAowMDAwMjA3OTIzIDAwMDAwIG4gCjAwMDAyMDc5OTggMDAwMDAgbiAKMDAwMDIwODA3
OSAwMDAwMCBuIAowMDAwMjA4NDY2IDAwMDAwIG4gCjAwMDAyMDgzODUgMDAwMDAgbiAKMDAwMDIw
ODYyOSAwMDAwMCBuIAowMDAwMjA4NTQ4IDAwMDAwIG4gCjAwMDAyMDkwMTggMDAwMDAgbiAKMDAw
MDIwODY5NSAwMDAwMCBuIAowMDAwMjA4OTM1IDAwMDAwIG4gCjAwMDAyMDg3NzMgMDAwMDAgbiAK
MDAwMDIwODg1NCAwMDAwMCBuIAowMDAwMjA5NDIyIDAwMDAwIG4gCjAwMDAyMDkwOTkgMDAwMDAg
biAKMDAwMDIwOTMzOSAwMDAwMCBuIAowMDAwMjA5MTc3IDAwMDAwIG4gCjAwMDAyMDkyNTggMDAw
MDAgbiAKMDAwMDIwOTgyNiAwMDAwMCBuIAowMDAwMjA5NTAzIDAwMDAwIG4gCjAwMDAyMDk3NDMg
MDAwMDAgbiAKMDAwMDIwOTU4MSAwMDAwMCBuIAowMDAwMjA5NjYyIDAwMDAwIG4gCjAwMDAyMDk5
ODggMDAwMDAgbiAKMDAwMDIwOTkwNyAwMDAwMCBuIAowMDAwMjEwMTM1IDAwMDAwIG4gCjAwMDAy
MTAwNTQgMDAwMDAgbiAKMDAwMDIxMDQ2MCAwMDAwMCBuIAowMDAwMjEwMjE3IDAwMDAwIG4gCjAw
MDAyMTAyOTggMDAwMDAgbiAKMDAwMDIxMDM3OSAwMDAwMCBuIAowMDAwMjE4NTUyIDAwMDAwIG4g
CjAwMDAyMTIxNDYgMDAwMDAgbiAKMDAwMDIxMDYyNSAwMDAwMCBuIAowMDAwMjEwNTQ0IDAwMDAw
IG4gCjAwMDAyMTA4OTIgMDAwMDAgbiAKMDAwMDIxMDgxMSAwMDAwMCBuIAowMDAwMjExMTU5IDAw
MDAwIG4gCjAwMDAyMTEwNzggMDAwMDAgbiAKMDAwMDIxMTQyNiAwMDAwMCBuIAowMDAwMjExMzQ1
IDAwMDAwIG4gCjAwMDAyMTE2OTMgMDAwMDAgbiAKMDAwMDIxMTYxMiAwMDAwMCBuIAowMDAwMjEx
OTYwIDAwMDAwIG4gCjAwMDAyMTE4NzkgMDAwMDAgbiAKMDAwMDIxMzcyMCAwMDAwMCBuIAowMDAw
MjEyMzM3IDAwMDAwIG4gCjAwMDAyMTIyNTYgMDAwMDAgbiAKMDAwMDIxMjU4MSAwMDAwMCBuIAow
MDAwMjEyNTAwIDAwMDAwIG4gCjAwMDAyMTI4MjUgMDAwMDAgbiAKMDAwMDIxMjc0NCAwMDAwMCBu
IAowMDAwMjEzMDY5IDAwMDAwIG4gCjAwMDAyMTI5ODggMDAwMDAgbiAKMDAwMDIxMzMxMyAwMDAw
MCBuIAowMDAwMjEzMjMyIDAwMDAwIG4gCjAwMDAyMTM1NTcgMDAwMDAgbiAKMDAwMDIxMzQ3NiAw
MDAwMCBuIAowMDAwMjE1Mjk0IDAwMDAwIG4gCjAwMDAyMTM5MTEgMDAwMDAgbiAKMDAwMDIxMzgz
MCAwMDAwMCBuIAowMDAwMjE0MTU1IDAwMDAwIG4gCjAwMDAyMTQwNzQgMDAwMDAgbiAKMDAwMDIx
NDM5OSAwMDAwMCBuIAowMDAwMjE0MzE4IDAwMDAwIG4gCjAwMDAyMTQ2NDMgMDAwMDAgbiAKMDAw
MDIxNDU2MiAwMDAwMCBuIAowMDAwMjE0ODg3IDAwMDAwIG4gCjAwMDAyMTQ4MDYgMDAwMDAgbiAK
MDAwMDIxNTEzMSAwMDAwMCBuIAowMDAwMjE1MDUwIDAwMDAwIG4gCjAwMDAyMTY4NjggMDAwMDAg
biAKMDAwMDIxNTQ4NSAwMDAwMCBuIAowMDAwMjE1NDA0IDAwMDAwIG4gCjAwMDAyMTU3MjkgMDAw
MDAgbiAKMDAwMDIxNTY0OCAwMDAwMCBuIAowMDAwMjE1OTczIDAwMDAwIG4gCjAwMDAyMTU4OTIg
MDAwMDAgbiAKMDAwMDIxNjIxNyAwMDAwMCBuIAowMDAwMjE2MTM2IDAwMDAwIG4gCjAwMDAyMTY0
NjEgMDAwMDAgbiAKMDAwMDIxNjM4MCAwMDAwMCBuIAowMDAwMjE2NzA1IDAwMDAwIG4gCjAwMDAy
MTY2MjQgMDAwMDAgbiAKMDAwMDIxODQ0MiAwMDAwMCBuIAowMDAwMjE3MDU5IDAwMDAwIG4gCjAw
MDAyMTY5NzggMDAwMDAgbiAKMDAwMDIxNzMwMyAwMDAwMCBuIAowMDAwMjE3MjIyIDAwMDAwIG4g
CjAwMDAyMTc1NDcgMDAwMDAgbiAKMDAwMDIxNzQ2NiAwMDAwMCBuIAowMDAwMjE3NzkxIDAwMDAw
IG4gCjAwMDAyMTc3MTAgMDAwMDAgbiAKMDAwMDIxODAzNSAwMDAwMCBuIAowMDAwMjE3OTU0IDAw
MDAwIG4gCjAwMDAyMTgyNzkgMDAwMDAgbiAKMDAwMDIxODE5OCAwMDAwMCBuIAowMDAwMjIwOTYz
IDAwMDAwIG4gCjAwMDAyMTg5MDYgMDAwMDAgbiAKMDAwMDIxODY2OSAwMDAwMCBuIAowMDAwMjE4
NzQ0IDAwMDAwIG4gCjAwMDAyMTg4MjUgMDAwMDAgbiAKMDAwMDIxOTIyOSAwMDAwMCBuIAowMDAw
MjE4OTkyIDAwMDAwIG4gCjAwMDAyMTkwNjcgMDAwMDAgbiAKMDAwMDIxOTE0OCAwMDAwMCBuIAow
MDAwMjE5NTUyIDAwMDAwIG4gCjAwMDAyMTkzMTUgMDAwMDAgbiAKMDAwMDIxOTM5MCAwMDAwMCBu
IAowMDAwMjE5NDcxIDAwMDAwIG4gCjAwMDAyMjAwMzcgMDAwMDAgbiAKMDAwMDIxOTYzOCAwMDAw
MCBuIAowMDAwMjE5NzEzIDAwMDAwIG4gCjAwMDAyMTk3OTQgMDAwMDAgbiAKMDAwMDIxOTg3NSAw
MDAwMCBuIAowMDAwMjE5OTU2IDAwMDAwIG4gCjAwMDAyMjAzNzYgMDAwMDAgbiAKMDAwMDIyMDEz
OSAwMDAwMCBuIAowMDAwMjIwMjE0IDAwMDAwIG4gCjAwMDAyMjAyOTUgMDAwMDAgbiAKMDAwMDIy
MDg2MSAwMDAwMCBuIAowMDAwMjIwNDYyIDAwMDAwIG4gCjAwMDAyMjA1MzcgMDAwMDAgbiAKMDAw
MDIyMDYxOCAwMDAwMCBuIAowMDAwMjIwNjk5IDAwMDAwIG4gCjAwMDAyMjA3ODAgMDAwMDAgbiAK
MDAwMDIyMTE5MSAwMDAwMCBuIAowMDAwMjIxMTEwIDAwMDAwIG4gCjAwMDAyMjEzNTQgMDAwMDAg
biAKMDAwMDIyMTI3MyAwMDAwMCBuIAowMDAwMjQxNTc4IDAwMDAwIG4gCjAwMDAyMjQzNjcgMDAw
MDAgbiAKMDAwMDIyMTUwMSAwMDAwMCBuIAowMDAwMjIxNDIwIDAwMDAwIG4gCjAwMDAyMjE3Njgg
MDAwMDAgbiAKMDAwMDIyMTY4NyAwMDAwMCBuIAowMDAwMjIyMDM2IDAwMDAwIG4gCjAwMDAyMjE5
NTUgMDAwMDAgbiAKMDAwMDIyMjMwNCAwMDAwMCBuIAowMDAwMjIyMjIzIDAwMDAwIG4gCjAwMDAy
MjI1NzIgMDAwMDAgbiAKMDAwMDIyMjQ5MSAwMDAwMCBuIAowMDAwMjIyODQwIDAwMDAwIG4gCjAw
MDAyMjI3NTkgMDAwMDAgbiAKMDAwMDIyMzEwOCAwMDAwMCBuIAowMDAwMjIzMDI3IDAwMDAwIG4g
CjAwMDAyMjMzNzYgMDAwMDAgbiAKMDAwMDIyMzI5NSAwMDAwMCBuIAowMDAwMjIzNjQ0IDAwMDAw
IG4gCjAwMDAyMjM1NjMgMDAwMDAgbiAKMDAwMDIyMzkxMiAwMDAwMCBuIAowMDAwMjIzODMxIDAw
MDAwIG4gCjAwMDAyMjQxODAgMDAwMDAgbiAKMDAwMDIyNDA5OSAwMDAwMCBuIAowMDAwMjI3MjAz
IDAwMDAwIG4gCjAwMDAyMjQ1OTggMDAwMDAgbiAKMDAwMDIyNDUxNyAwMDAwMCBuIAowMDAwMjI0
ODQyIDAwMDAwIG4gCjAwMDAyMjQ3NjEgMDAwMDAgbiAKMDAwMDIyNTA4NiAwMDAwMCBuIAowMDAw
MjI1MDA1IDAwMDAwIG4gCjAwMDAyMjUzMzAgMDAwMDAgbiAKMDAwMDIyNTI0OSAwMDAwMCBuIAow
MDAwMjI1NTc0IDAwMDAwIG4gCjAwMDAyMjU0OTMgMDAwMDAgbiAKMDAwMDIyNTgxOCAwMDAwMCBu
IAowMDAwMjI1NzM3IDAwMDAwIG4gCjAwMDAyMjYwNjIgMDAwMDAgbiAKMDAwMDIyNTk4MSAwMDAw
MCBuIAowMDAwMjI2MzA2IDAwMDAwIG4gCjAwMDAyMjYyMjUgMDAwMDAgbiAKMDAwMDIyNjU1MCAw
MDAwMCBuIAowMDAwMjI2NDY5IDAwMDAwIG4gCjAwMDAyMjY3OTUgMDAwMDAgbiAKMDAwMDIyNjcx
MyAwMDAwMCBuIAowMDAwMjI3MDQwIDAwMDAwIG4gCjAwMDAyMjY5NTggMDAwMDAgbiAKMDAwMDIz
MDA0OCAwMDAwMCBuIAowMDAwMjI3NDM1IDAwMDAwIG4gCjAwMDAyMjczNTMgMDAwMDAgbiAKMDAw
MDIyNzY4MCAwMDAwMCBuIAowMDAwMjI3NTk4IDAwMDAwIG4gCjAwMDAyMjc5MjUgMDAwMDAgbiAK
MDAwMDIyNzg0MyAwMDAwMCBuIAowMDAwMjI4MTcwIDAwMDAwIG4gCjAwMDAyMjgwODggMDAwMDAg
biAKMDAwMDIyODQxNSAwMDAwMCBuIAowMDAwMjI4MzMzIDAwMDAwIG4gCjAwMDAyMjg2NjAgMDAw
MDAgbiAKMDAwMDIyODU3OCAwMDAwMCBuIAowMDAwMjI4OTA1IDAwMDAwIG4gCjAwMDAyMjg4MjMg
MDAwMDAgbiAKMDAwMDIyOTE1MCAwMDAwMCBuIAowMDAwMjI5MDY4IDAwMDAwIG4gCjAwMDAyMjkz
OTUgMDAwMDAgbiAKMDAwMDIyOTMxMyAwMDAwMCBuIAowMDAwMjI5NjQwIDAwMDAwIG4gCjAwMDAy
Mjk1NTggMDAwMDAgbiAKMDAwMDIyOTg4NSAwMDAwMCBuIAowMDAwMjI5ODAzIDAwMDAwIG4gCjAw
MDAyMzI4OTMgMDAwMDAgbiAKMDAwMDIzMDI4MCAwMDAwMCBuIAowMDAwMjMwMTk4IDAwMDAwIG4g
CjAwMDAyMzA1MjUgMDAwMDAgbiAKMDAwMDIzMDQ0MyAwMDAwMCBuIAowMDAwMjMwNzcwIDAwMDAw
IG4gCjAwMDAyMzA2ODggMDAwMDAgbiAKMDAwMDIzMTAxNSAwMDAwMCBuIAowMDAwMjMwOTMzIDAw
MDAwIG4gCjAwMDAyMzEyNjAgMDAwMDAgbiAKMDAwMDIzMTE3OCAwMDAwMCBuIAowMDAwMjMxNTA1
IDAwMDAwIG4gCjAwMDAyMzE0MjMgMDAwMDAgbiAKMDAwMDIzMTc1MCAwMDAwMCBuIAowMDAwMjMx
NjY4IDAwMDAwIG4gCjAwMDAyMzE5OTUgMDAwMDAgbiAKMDAwMDIzMTkxMyAwMDAwMCBuIAowMDAw
MjMyMjQwIDAwMDAwIG4gCjAwMDAyMzIxNTggMDAwMDAgbiAKMDAwMDIzMjQ4NSAwMDAwMCBuIAow
MDAwMjMyNDAzIDAwMDAwIG4gCjAwMDAyMzI3MzAgMDAwMDAgbiAKMDAwMDIzMjY0OCAwMDAwMCBu
IAowMDAwMjM1NzM4IDAwMDAwIG4gCjAwMDAyMzMxMjUgMDAwMDAgbiAKMDAwMDIzMzA0MyAwMDAw
MCBuIAowMDAwMjMzMzcwIDAwMDAwIG4gCjAwMDAyMzMyODggMDAwMDAgbiAKMDAwMDIzMzYxNSAw
MDAwMCBuIAowMDAwMjMzNTMzIDAwMDAwIG4gCjAwMDAyMzM4NjAgMDAwMDAgbiAKMDAwMDIzMzc3
OCAwMDAwMCBuIAowMDAwMjM0MTA1IDAwMDAwIG4gCjAwMDAyMzQwMjMgMDAwMDAgbiAKMDAwMDIz
NDM1MCAwMDAwMCBuIAowMDAwMjM0MjY4IDAwMDAwIG4gCjAwMDAyMzQ1OTUgMDAwMDAgbiAKMDAw
MDIzNDUxMyAwMDAwMCBuIAowMDAwMjM0ODQwIDAwMDAwIG4gCjAwMDAyMzQ3NTggMDAwMDAgbiAK
MDAwMDIzNTA4NSAwMDAwMCBuIAowMDAwMjM1MDAzIDAwMDAwIG4gCjAwMDAyMzUzMzAgMDAwMDAg
biAKMDAwMDIzNTI0OCAwMDAwMCBuIAowMDAwMjM1NTc1IDAwMDAwIG4gCjAwMDAyMzU0OTMgMDAw
MDAgbiAKMDAwMDIzODU4MyAwMDAwMCBuIAowMDAwMjM1OTcwIDAwMDAwIG4gCjAwMDAyMzU4ODgg
MDAwMDAgbiAKMDAwMDIzNjIxNSAwMDAwMCBuIAowMDAwMjM2MTMzIDAwMDAwIG4gCjAwMDAyMzY0
NjAgMDAwMDAgbiAKMDAwMDIzNjM3OCAwMDAwMCBuIAowMDAwMjM2NzA1IDAwMDAwIG4gCjAwMDAy
MzY2MjMgMDAwMDAgbiAKMDAwMDIzNjk1MCAwMDAwMCBuIAowMDAwMjM2ODY4IDAwMDAwIG4gCjAw
MDAyMzcxOTUgMDAwMDAgbiAKMDAwMDIzNzExMyAwMDAwMCBuIAowMDAwMjM3NDQwIDAwMDAwIG4g
CjAwMDAyMzczNTggMDAwMDAgbiAKMDAwMDIzNzY4NSAwMDAwMCBuIAowMDAwMjM3NjAzIDAwMDAw
IG4gCjAwMDAyMzc5MzAgMDAwMDAgbiAKMDAwMDIzNzg0OCAwMDAwMCBuIAowMDAwMjM4MTc1IDAw
MDAwIG4gCjAwMDAyMzgwOTMgMDAwMDAgbiAKMDAwMDIzODQyMCAwMDAwMCBuIAowMDAwMjM4MzM4
IDAwMDAwIG4gCjAwMDAyNDE0MjggMDAwMDAgbiAKMDAwMDIzODgxNSAwMDAwMCBuIAowMDAwMjM4
NzMzIDAwMDAwIG4gCjAwMDAyMzkwNjAgMDAwMDAgbiAKMDAwMDIzODk3OCAwMDAwMCBuIAowMDAw
MjM5MzA1IDAwMDAwIG4gCjAwMDAyMzkyMjMgMDAwMDAgbiAKMDAwMDIzOTU1MCAwMDAwMCBuIAow
MDAwMjM5NDY4IDAwMDAwIG4gCjAwMDAyMzk3OTUgMDAwMDAgbiAKMDAwMDIzOTcxMyAwMDAwMCBu
IAowMDAwMjQwMDQwIDAwMDAwIG4gCjAwMDAyMzk5NTggMDAwMDAgbiAKMDAwMDI0MDI4NSAwMDAw
MCBuIAowMDAwMjQwMjAzIDAwMDAwIG4gCjAwMDAyNDA1MzAgMDAwMDAgbiAKMDAwMDI0MDQ0OCAw
MDAwMCBuIAowMDAwMjQwNzc1IDAwMDAwIG4gCjAwMDAyNDA2OTMgMDAwMDAgbiAKMDAwMDI0MTAy
MCAwMDAwMCBuIAowMDAwMjQwOTM4IDAwMDAwIG4gCjAwMDAyNDEyNjUgMDAwMDAgbiAKMDAwMDI0
MTE4MyAwMDAwMCBuIAowMDAwMjQxNzk0IDAwMDAwIG4gCjAwMDAyNDE3MTIgMDAwMDAgbiAKMDAw
MDI0MTk1OSAwMDAwMCBuIAowMDAwMjQxODc3IDAwMDAwIG4gCjAwMDAyNDIxODkgMDAwMDAgbiAK
MDAwMDI0MjAyNSAwMDAwMCBuIAowMDAwMjQyMTA3IDAwMDAwIG4gCjAwMDAyNDIzNDcgMDAwMDAg
biAKMDAwMDI0MjI2NSAwMDAwMCBuIAowMDAwMjQyNDkzIDAwMDAwIG4gCjAwMDAyNDI0MTMgMDAw
MDAgbiAKMDAwMDI0MzAxMSAwMDAwMCBuIAowMDAwMjQzMzAzIDAwMDAwIG4gCjAwMDAyNDM2Njgg
MDAwMDAgbiAKMDAwMDI0NDE0MyAwMDAwMCBuIAowMDAwMjQ1NDU4IDAwMDAwIG4gCjAwMDAyNDU0
ODUgMDAwMDAgbiAKMDAwMDI0NTU4MiAwMDAwMCBuIAowMDAwMjQ2MTA5IDAwMDAwIG4gCjAwMDAy
NDYyNTUgMDAwMDAgbiAKMDAwMDI0NjQ1MiAwMDAwMCBuIAowMDAwMjU4MTA4IDAwMDAwIG4gCjAw
MDAyNTgzNjAgMDAwMDAgbiAKMDAwMDI1OTI2NyAwMDAwMCBuIAowMDAwMjU5ODMxIDAwMDAwIG4g
CjAwMDAyNzMzMjggMDAwMDAgbiAKMDAwMDI3MzU3NCAwMDAwMCBuIAowMDAwMjc0NjAzIDAwMDAw
IG4gCnRyYWlsZXIKPDwvU2l6ZSA1NDYKL1Jvb3QgNTM3IDAgUgovSW5mbyAxIDAgUj4+CnN0YXJ0
eHJlZgoyNzUxNTYKJSVFT0YK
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
