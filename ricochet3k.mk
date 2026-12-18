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
  lv2:minorVersion 4 ; lv2:microVersion 5 ;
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
  <svg class="r3k-svg" viewBox="0 0 320 600" width="320" height="600" aria-hidden="true">
    <rect x="8" y="8" width="304" height="584" rx="6" fill="none" stroke="#7d6bff" stroke-opacity=".45"/>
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
.mod-pedal.r3k{{{cns}}}{position:relative;width:320px;height:600px;border-radius:10px;background:radial-gradient(circle at 50% 40%,#26282e,#141519);box-shadow:0 8px 22px rgba(0,0,0,.65);user-select:none;-webkit-user-select:none}
.mod-pedal.r3k{{{cns}}} *{box-sizing:border-box}
.mod-pedal.r3k{{{cns}}} .r3k-svg{position:absolute;top:0;left:0;pointer-events:none;z-index:0}
.mod-pedal.r3k{{{cns}}} .mod-drag-handle{position:absolute;top:0;left:0;right:0;bottom:0;z-index:1}
.mod-pedal.r3k{{{cns}}} .mod-pedal-input,.mod-pedal.r3k{{{cns}}} .mod-pedal-output{top:245px}
.mod-pedal.r3k{{{cns}}} .r3k-ui{position:relative;width:320px;height:600px;padding:12px 12px 14px;z-index:2;pointer-events:none;display:flex;flex-direction:column}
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

  // Readouts (monitored output ports): splices per second and their average match.
  function applyOut(sym, val) {
    var el = root.querySelector('[r-out="' + sym + '"]');
    var n = Number(val);
    if (!el || isNaN(n)) return;
    el.textContent = sym === 'match' ? (n > 0 ? Math.round(n) + '%' : '\u2013') : Math.round(n) + '/s';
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
    else if (span <= 0) txt = 'SET PITCH 1 OR 2';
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
iVBORw0KGgoAAAANSUhEUgAAAUAAAAJYCAMAAAAkI8/zAAADAFBMVEWgxoR6gYGBbftebFGmYJtg
YWpXWVhEWzRmTmBMTVRISVhHSEhARkM/QkM/Plk6PjpCOVM5N1Q4OUQ3NF43M183N0U2M101MV82
Nz8zNEk0MFw0MFs0MFkzL1oxL08zNDgtNC0vMDUtLzM8LD0yLlYxLVYwLFYvLUUsLTMrKz4rLDAq
KzArKC0pKzAoKi8pKi0nKS8oKSwnKC8nKC0nKCwmJy8mJysjKSYlJy4lJy0lJywlJyokJyslJi4l
JiwkJiwlJiskJislJioiJikmJTIkJS8kJSskJCskJSojJC0jJSsjJCsjJSojJCoiIysiJSoiJCoi
IyolJSkjJCkjJCgjIyciJSkiJCkiJCgiIykiIyghJCkhIyohIykhIyggIyghIyYlIEkhIS0iIigh
IiggIiggISgkIichIicgIicgIScgICcfIicfISgfIScfICkjIiYhISUgIiYgISYgISUgICQfIiYf
ISYfISQfICYfICUfHyYfHyMeISYeICYeICUdICUeICQeHygeHyUdHyUeHyQdHyQcHyQeICEdHyIb
Hx0dHSocHSUdHiQcHSQeHiMdHiMdHSMcHiMcHSMcHCMbHSMeHiIcHiIcHSIbHiIbHSIbHCIdHSEb
HiEbHSEcHh8bHR0cHCAbHCEbHCAbGx8aHSIaHCMaHCEZHCEaHCAaGyIaGyAZGyAaHRwaHBsaGx8Z
Gx8ZGxsZGiEaGh8ZGh8ZGR8aGh4ZGh4ZGh0ZGR0YHCIYGh8YGh4YGhkYGR8YGR4YGR0YGRwXGhkX
GR4XGR0XGRgTGh0XGCMYGB0XGB0XFx0WFx0YGBwXGBwXFxwWGBwVGBwWFxwVFxwXGBoWGBsWFxsW
GBcVFxsVFxYVFh4WFhsVFhsUFhsWFhoVFhoUFhoUFB0VFhkUFRgTFRQTExYRExEQEhEQERQLFBYO
DxIMDRALDQ8LDBAMDA8LDA8KDA8LDA4KCxALCw4KCw4JCg4LCw0KCw0KCwwKCg0JCg0JCQwICQ0I
CAoHCAkEBQYBAgK5xOP7AADiN0lEQVR42uz9C3hb1b0viloEJxijL3e7uUWnBRyZFhQbK8JKUyTA
trKC6wqpCJxsRU41MUEKnkqrJFbcaYnUuo4ibUziWMhNrCV7m0YJcR0HEmg2JDxOgBJY3JXu3u4c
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
endef

define RICOCHET3K_THUMBNAIL_B64
iVBORw0KGgoAAAANSUhEUgAAACMAAABCCAMAAADqr5+UAAADAFBMVEVcXmVHU0BETEZFRks4RTFG
PVo9PFQ5OksyOjFJM0c5NWI0M0sxMkExMi8uMDouLzQuLywmMCNBKzA1Kz4tLEQsLS8rLTIqLDEq
KjgpKzAoKi8oKTQpKywoKSonKTEnKDEmKDAmKC4lKC4mKSomKC0nKCo3JikrJi4nJjcmJzAmJysm
JjAlJy4lJywlJi8lJiwlJDglJiskJy0kJi4kJiwkJyskJiskJS0kJiokJScjJS8jJisjJSsjJC0j
JCwjJyQjJSojJSkjJCojJCgiJSoiJCwiJCogJSwiJCkiJCgbJRonISYjIy4jIyciIy4iIy0iIywi
IysiIykiIygiIyYiIiwhIyshIykhIi0hIishIiohIikhIyghIighIychIichIiQhISogIyggIisg
IikgIiggIycgIicgIiYgISwgISogISkgICsgISggIScgISYgICQfIicfISgfISYfISUcIikfICof
ICgeICgfICYfICUeICUdICUfISIfICQeICQeICIYIRQfHy0fHyoeHykeHiseHikdHikeHyceHigd
HigfHyYeHyYeHyUeHiUdHyUdHiYdHiUcHiUfHyQeHyQeHyMeHiMdHyQdHyMdHyIdHiQdHiMdHiEc
HiIdHSkdHSccHSQcHSIbHSIcHCceGiYbHCQbHCIbGyQcHSEbHSEcHCEbHCEcHR8bHCAbHR0bGyEa
HSMaHCIaHCAYHCEYHRgaGyQaGyAWGyAaGx8ZGx8ZGx0WGxYaGiQZGiQZGiIZGh8ZGh4YGh8YGh4Y
Gh0UGhwcGSgZGSMZGCEYGSEYGSAYGR8YGCEYGR4YGR0YGB0XGR4XGR0XGB8XGB0XFyAYGBwXGRsX
GBwXGBsWGB4WGBwWGBsVGRwWFx4WFxwWFxsVFxsWGBUVFxoWFxcSGBEWFSMUFCIUFB4TFB4VFhoS
FRQSEh0SERwRERoQERoPEhAPDxUMDRMMDRAMDBALDBALDQ8LDA8LDA4LCxAKCw4KCw0KCwwJCwwK
Cg8JCgwJCQ4ICAs4ioc0AAAH2ElEQVR42mWTD1RSWR7H3xw8RwcLlEOaZCojuquJ1uqS0xKhJdHa
OomGyjxpJnMfSuGMj9ERtqjRHGqnCWcpNPwDlYULugMdGekUOMxsu624EZmrkzrbZk6nsRpXyT/5
Z+9DPTNz9sOBe9/39+HdC+/+oC9bna26Vt0Vna611VhTXV1RXVNbWwsm1dU1p043Nze3uKDWzfjN
gMDN5MBAfH6dUiWOioyMSihSqVpOVVZVKpXVp6ErZPwKgXh8fpfeIKJRKLQtIoOhK5dIpBBDVaeh
2ov3HX+58/XXD+7Y2q5faNJe++Iz+Rm5XH3tC/CyGI02XS1UozIarmWSYmNj32u6oD1vjiVlfq5t
0pp9UeY1Y7uqBqpWWfSfZ5JeJ8VmNmk16msk0i/Mas153XJk1ltU1cBp013fjA/8YFeVVqPRMvgf
7GJoNWdMWHTwDwZ9G3AqlIa2UvxlP7/LNLlam5qWG1PGTr1QL8Y3gyheozcoK6DDyqb7geQ+EOzc
qZHHn2MRaOfjyzsCA7FImHPRoDwMnAvXA9d3UKiNolQNSvubX0BhO03SEUgG0TkpV98EnJIPGzt+
if+PwdRHh6vktB1+x/vOUasaQNTe3peKNDV+WAKVVDaebSIr//VPdbocRQvT7o20cwvR8gayuL9P
m6PRNFZiTr1a3iajUlG5RIIg6K+JHBRBJJIGlEqr0sjV9ZhT3qBWyGREgqxMJBIh0nh/OoqIRGUS
FEQKhbqhPB/KF8vER8Rvl1dm87MBrOzyDBY24WcfqToEKjKfUy4Q8EsPl/BZgK1vvZWVn7EVzDIK
St4t4AsE5eJ8aH/pcZn0bExQ0JsSoRAu3hgUFBRdDAuF5dFBG3PlUtnx0v1QVpECRatigtamFufx
uHnRROLa6DwuL684GnytCkUVRZgjQ1GYc0TM5PC4XC6ZvC0jhcPh8jjMQ4c4MIrKirKgLIEMRdKr
cvbASRyOcP36dwJ2MsCMkyTJ2YOwEVQmwBwpCsPR4UkH0lO4TLIwKYAB09gcRhqIymAeKl12jm1K
Dg5PL0tP4iaTy9hJ7ANU1p4NkSCSHuCWrzjSbeQrn8pkdAZzD3nTMSHKpjK5cWTdpzJ1OiyRFmRB
ewukyPubihWyPAaTmRq3IQfhJaQwmLs2cGRyhIcg0oK90F6BFEGENCqVymAyUhhbwkJC6SlAYlOo
VDrmCHyOCE0Po1DC6JxUBiMhlBhCZzBSOYxQCoXCRkVSPuYUZ7O2ZrBY25MT40D7xUXFRUZFRiUm
bgfPg5WRUbzs8FWfKbcnJyfs3r1t97aIiIjIxO1bExOTkwVF+8XiYmwtvoLrj/Nnw9y8WBKJtPY3
dAYFh8Mxudw0MOD8G7H78DUUCILYXOZB0uuA3bSUBMIaQgonQxhCAM2sAL89q0BajKLyPB4nnb8b
kJSSQKTlMEK2CuPWt+TuoaECnyPHQTiEx+UUgpGblB7y7uXQ36WFHsUT/MJ25tDEvv9ZA2ooj8eW
gBFm/WpD8GsBtHNhiXjTa35J52m+Z6FA6tF6HpzHY4ORzWbggwNi/vTnsAx81+Ut77X7nCIF8vs3
DsKFcB4XeQPhsI7iyS+6+9gUE5787+4+YWpFFjiratAyMIwUwjwYxo5ZemSDXpMHH3g70WC9WKwA
ZzW/tJ4ZERHKeb8QoYeEEhgwB6H4r1lDkRQixwgEwhmfI65XSEVSFHQXkgODww4jdGJICB0VIWVh
YWGKc2Ksd5Q14lKBYD/WVPv2YQ2ULa6srCwqraxUgYf0R8z56MGDZ+PPAOPj49gb496QvefejRu3
7t27OvZRPrTvr78Nfv785cKrBcCruYWlpaWFpfB1a9ZF+1OIG8MDRpr3QUUn5+cnJieWmZ5//ujR
o/H/LnhnZmYWFsDH0vzJIqjk5PSUF2Nqan7++YkTwHk8+t3EnHf1aydLMMdneBdnHp048XxxcX5+
dvLp6OMfXs1OYgXMKcWcqenFKZ8xPzUFbuB99XJ8dPTF3Kx3EjilUAVYa35xAiwysTjjWxU4k965
2Rejo89m54BTAVU0T/u24V30Tvj2hTle7+Tk7NyLx6NPvdPNmDPj28bsy9kVXr5cGeYWwMZ+AI7y
47GB778fA3w39lN8V0/Hxx5/XAPV6i7q6i7U1Z0988mZT34EXJ2tAzmo1kKndNe7LJb2dksbrGgD
GAwGbFDDbe0gtHRdB85pnc1qtZiNepfVYbm4ivFL6z+MRrPFarXpTkPNrc4uq9VqHAzBEdTGFaxW
fxzNAgyrzdnaDLW0Oh02m9WFNR7BtayYzf4QDpfrstpsDmdrC9Ri/srhcNicROCsAzfAcIjWgA7N
ddhA5StzC3Sp0+3sdjg8uf7+MTF6x4pExBHj33Q5HN1Od+cl6JLZ7XI5u136kHXhWpdtGVcaMSze
1e10ulz3zcCx9/f2Asv1rdna61hlyKMf8ACjt7fffgm6ah/0uIF1952jQaY7Th93TDt2BAcFe3p7
3Z5B+1Wo0/5Nv8fjdrtNHSbXKt1dJpOpw+32ePq/sXdCnX8f6Qd4PEMDA72ruD0DQ0NDHpAPfnu7
E7px++HI8OCy9jOwaHB4+OHtG9DNuw9HRkaGhwd93k8YBAKoPLl7E7o18ATw0MfIjywHWGngFmS/
OXAX0HP7/+nBCgM37dCTnls+7DcBN1bBLuzLhZ4n/wN0spe3qcS+VQAAAABJRU5ErkJggg==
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
IFwoS0hUTUwsIGxpa2UgR2Vja29cKSBIZWFkbGVzc0Nocm9tZS8xNTguMC4wLjAgU2FmYXJpLzUz
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU4KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjE4
MDgxNzIwKzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTgwODE3MjArMDAnMDAnKT4+CmVuZG9i
agozIDAgb2JqCjw8L2NhIDEKL0JNIC9Ob3JtYWw+PgplbmRvYmoKNyAwIG9iago8PC9OIDMKL0Zp
bHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAyOTM+PiBzdHJlYW0KeJx9kL1KwwAUhb/UgiiKgw4d
HDI4uGiTpmlScGkiFtdWoalTkqZB7E9IU/QBdHNwdSsuvoDoYygIDuLgI4igs6RBUpB44MLH4cC9
90CuAJCXoD+IwkbdEFtWW5x/R0BgKtsdBWRLgO+XJPu89U8uSwsdb+QCH0AUtqw2CB1gzU/4LGYn
4cuYT6MgAmESc3jQMEG4Azb9GXZm2A3COP8G7PR7Yze9myVvcNgEWsA6dYYM8enhUaTJCcfYFNEw
UdmjRgkZFRmFKhrl6dSQKKNTwcDAxERHQUNBYReVatxnsnJ4A/oXzF2lnnMNDxdQeE29jQmsnMP9
Y+qlHQd2aE+tPJDrduHzFpYtWH2CxaPfYjN+Ff/8KrLPAJdtREpIyFR+AIXNS70KZW5kc3RyZWFt
CmVuZG9iago2IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCAz
MDAKL0hlaWdodCA1NjIKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21w
b25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCAyNjgz
OT4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMAAwICAwICAwMDAwQDAwQFCAUFBAQF
CgcHBggMCgwMCwoLCw0OEhANDhEOCwsQFhARExQVFRUMDxcYFhQYEhQVFP/bAEMBAwQEBQQFCQUF
CRQNCw0UFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFP/A
ABEIAjIBLAMBIgACEQEDEQH/xAAfAAABBQEBAQEBAQAAAAAAAAAAAQIDBAUGBwgJCgv/xAC1EAAC
AQMDAgQDBQUEBAAAAX0BAgMABBEFEiExQQYTUWEHInEUMoGRoQgjQrHBFVLR8CQzYnKCCQoWFxgZ
GiUmJygpKjQ1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpzdHV2d3h5eoOEhYaHiImKkpOU
lZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4eLj5OXm5+jp6vHy8/T1
9vf4+fr/xAAfAQADAQEBAQEBAQEBAAAAAAAAAQIDBAUGBwgJCgv/xAC1EQACAQIEBAMEBwUEBAAB
AncAAQIDEQQFITEGEkFRB2FxEyIygQgUQpGhscEJIzNS8BVictEKFiQ04SXxFxgZGiYnKCkqNTY3
ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqCg4SFhoeIiYqSk5SVlpeYmZqio6Sl
pqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2dri4+Tl5ufo6ery8/T19vf4+fr/2gAMAwEA
AhEDEQA/APzsiiCgEjLGr1vpt3dx74LWaZOm5IyR+dGm263eo2sD/cklVDj0JGafNcTaldlnY4Lb
UQHCoOgUDsBXZCKavIgUaHqP/Phc/wDfpv8ACl/sPUf+fC5/79NXc3fwL8V2rSw/Z7Sa6jUsbWC/
iebGM8JuyeK4qHRWmsb25+1W8BtdmbeaQrLLuOPkXHOOp5GBXfVwNWg+WrSlHffTbfddAGDQtR/5
8Ln/AL9N/hR/YWo/8+Fz/wB+m/wqt9ncBiNxA6nnA+tKlvI7bRvY+gyTXHyx7P7/APgAWRoWo/8A
Phc/9+moOh6j/wA+Fz/36P8AhVXyX67jj61NBYSzXEcXzLJIyqA2RyTgfzoUYv7L+/8A4AEg0PUf
+fC5/wC/R/wpf7D1H/nwuf8Av01XPE3he88La3e6VeFDc2cnlSNCxZN2AeDgZ4NZYtpCpPzEDqRn
j6+lXOkqcnCUWmtHr2+QFj+w9R/58Ln/AL9N/hR/Ymo/8+Fz/wB+m/wrovCXw01nxlAZNL+xyHzD
EIprxI5GYAE4QnJGD1Hv6U26+G2twa9ZaNHHBe6jeAtFHZXSTDAzncynC4wSc9q6lgazhGoqUuV6
J9/TQDAGiah/z4XP/fpv8KT+w9RP/Ljc/wDfpv8ACtrxH4A1bwwLR75IWhu8iC4tbhZonIOGAZTj
IPUVZb4Ya8mv32jNbxrd2MXn3UjTqIYY9obc8h+UDBH48Ungaqk4+yldNL5tXXTqk2vIDnv7D1H/
AJ8Ln/v01INC1H/nwuf+/TVVkUxORuzg4yDwabk+p/OuF+zXR/f/AMAC7/YWo/8APhc/9+mpBoeo
/wDPhc/9+mqpk+p/OkyfU/nSvT7P7/8AgAXToeo/8+Fz/wB+mpBoeo/8+Fz/AN+mqvDFLczJFGC8
jnCrnqat+RZRtse5uJnHU20YK/gScn64ovT7P7/+AA06FqP/AD4XP/fpqQaHqP8Az4XP/fpqeI9P
Y4D35I7CNP8AGkC6f/z0vv8AvhP/AIqi9Ps/v/4ADToeo/8APhc/9+moGhaj/wA+Fz/36an7dPxn
zL7GcZ2JjP8A31R5dgMDffjP/TNP8aL0+z+//gAMOh6j/wA+Fz/36P8AhR/YWo4/48Ln/v03+FOa
KwJ2+fdxN6yxKQPqAc1WubeS0lMbnJwCGU5VgehB9DRen2f3/wDAAm/sPUf+fC5/79N/hR/Yeo/8
+Fz/AN+mqoSfU/nRk+p/Oi9Ps/v/AOABb/sPUf8Anwuf+/Tf4Uf2HqP/AD4XP/fpv8KpEn1P50uT
6n86L0+z+/8A4AFv+wtR/wCfC5/79H/Cj+wtR/58Ln/v01U8n1P50ZPqfzovT7P7/wDgAW/7C1L/
AJ8Ln/v03+FH9hal/wA+Fz/36b/CqeT6mgk46n86L0+z+/8A4AFv+w9S/wCfC5/79N/hQdD1H/nw
uf8Av03+FU8n1P50ZYdz+dH7vs/v/wCAA2SFo2ZJEKsvBVxgj6iqrwsG+UcVtySNeaMXlJeS3mWN
HbltjBjtJ7gFePTJrOxUzila3UC9of8AyGrD/run/oQplkwWdCf74/nUmhf8hqw/67p/6EKp8qxI
9a0T5YJ+b/QD6c1HxH4dk+LeqLa2ljD4iWDdp+tT3Ze3efyRtDLkKOMgHPUc15h4cuUj+HnxDiuZ
I0u5Hs/kd13MwnO7aO+Oc4rzTedu3aMemOKbliQcDI6V9HXzyWIqOo4JfxNtPjVtbLVrvu+orHvG
k3t83g/wwvhvV9L07TIrK4XWY76WPyvOJOTNGfmfIxtwD7Vi/Dy7nXwLrNt4cvIbDxU19C/mGdIJ
XtQvIR3IGA3JGc4ryLfkgkAsOhxTt5P3lBHvWf8AbD54T5XorfF3io+7p7u1+utx2Pdhq3h1/jsl
yZ7HyhbbDdfL9mN/5OPMz93G/v0zzXK+MJtcD+HP+Ek1Sxv79JThUlSW5iTzF/1sicFT1UEnAz0r
zPzWPGOKA5UYVQB6AYqKuburCcHG3NJy0dlq09V1tbR+bA+hfGPihdZuvinptxe28+nQRRTWMQZN
vmh1y8ZH3mPOSMml8FazaWfgfw8dOiguEh+0f2tbyanFaRFiT/x8I6kyKV+7jp2r56DEAYUcdPal
MhJ+ZQT2yK61xBUVZ13HWzW+qvPm0untttt2FY9G+DV5a23xW0aZ3itrdZpSHlcBUXy3wNxx7Cud
8P6euteJEsk1G30lp5JFW6uHKRg84BZem7pnpzXNZLdQCPQ0BmHXkV4yxq9nClKN1GTl2vdRVvL4
fxGex/EoQWnhrwvavHZaVdwTTbtG065WeGJSwPnbgSQzH1J/Cut8e65pfjHWvEXhGKe10y5mMN1b
ahHOBFezLEP3UzZxjHC84BX1r5x8wj7q4B7DigOdu3aMemOK9b+3GudKmuWfKmr9IxcbaJWunukr
W2sKxJexNBO8cg2yIxVlznBBwRxUOOaXkn09qMV8s3d6DCkAp1JipAu6Qpe6kjXiSSGSOP8A3ivA
/HkfjUmhakukXU8zK7FreSJQrFTuYYGSCCPqOazwcHI4NXTqjSHdPb21zJ3kljO4/UgjP1NMDdTx
RbfadTkLTQi6aEoQjEqFUgglXUk89c84yabpXii0sbC1hkilkmt1lRZAo4Ehbf37jb+tYf8AaMf/
AED7P/vhv/iqP7Rj/wCgfZ/98N/8VTFY0hrsA0VbbfPuFp9m+ybR5O/dnzc56/hnPfFPtfE4GoaT
NcS3EkdpAY5NxLHeQ43Dnn7y85B4rKOop/0D7P8A74b/AOKoGop/0D7P/vhv/iqQDdXuUvL1pUke
RSq/M4YHgf7TMf1pdQUx2thG/EqxEkHqAzEqPy5/Gl/tPYcx2dpE46OsRJH5kj9KqSSPNI0jsXdj
lmY5JNAyOilPWjFADcVr+E7WzvPENpDfeWbdt/yzPsjd9jGNWbIwpfaCcjg9RWTRQB3f9gW0OteH
01OCwtpryGdJ7NIvICSbGERcbyoy5ADDaDtyR3LNM0LSbOXTbTXI/ssiaTeTXwi2vPG4djEcbseZ
tA2qT6ZFcMEUDAUAegFG1QMAAD0AoA7K207S5vGF1pt7BbQ6ZdR77e4sZARGiqZEZHY871Uq27nL
dARipPD9hpWu6Nq95Jb21pPJPJ8pUGOyi8kvH1cMAXG3cMnIHrg8PtHTA5oKgkEgEjpmgDsdZ0zT
bTwXpl9bRwiYJbyM8iKzXEjBzKgIfJ2MoBUqABjB5+bM8aSQDUoLaG2soJLa3RZ5LGIRxyysN7HA
OMLuCDH933rBwAScDPrijHHAoAuQ/wDIDu/+viH/ANBkqjWhD/yBLv8A6+If/QZKoYrSe0fT9WBe
0Mf8Tqw/67p/6EKpn7x+tXdD/wCQ1Yf9d0/9CFU2HJ+tD/hr1f6ANp2OKQU6swEFLRSjgigAKkAE
ggHoSOtKInPRWP0U16VrfxMtG8Aab4dtI5rwtpEFpcGaUiC3lWZnZkiKf6zAUeZuxhiMVevvikLb
VfiI+l61dW1pqeJNMWEOgMhmi3MBj5CY1YZOOOO9cntan8n9XS7ef4HuPBYRf8xF9E3p15ZO2sle
1krrrJI8mHT8cfjSlCM8HjrxXoep+J7W88D29pZ+ITp0Eekizm0AWbP9ouQ5LSbsbMPkN5hO9cYA
rT8ceOvDetaR4ot9Ptliu7xtMMd0DKTdeUmJMow2x7T6dfen7WV7cn9XX+fS5DwNBQcvbrRX6a+7
J2Vm+qS97leu17J+Ujp9OtGK7TRdVtF+GXiDSrjVYIbme5t7i2smhkLMYy2871QjLAqBlux6d+Mr
eMnJtNbHn1aUacYSjK/MrvbR3as7N9r6232CilxSYqzmDFFLigUAJigAk8An6U7Fdd8LfE9p4P8A
E8mpXgDRJY3ESxsm4SMyYCEf7XIz2zUTbjFtK7OjD04VasadSXKm9X28zkNpxnBo2nng8deOlewa
x438LqtpZabcM2n6fomqaVbl7dgz+YoEJPHVzuOe2ecVh+KPFWl6l4AstHt70yapaC2N3c+QVGoq
FYLHuxn/AEfcFBbG8En+FawjWnK3uPX+v6/y1PUq4ChTUrV02l0tq7J2Wvm9fJ9WovzoiinEUgFd
R4YlFKRQBxQAlFBFGKAAIW6At9BQql8YBbPoM13Hw08ZWfg218SSzy3cVzc2sMdsLGYwTMwnVmAk
2sE+UHORyOO9WtT+Iy3enG+spBo2sy+IptS8qyUoIYXgRPlbHqGBHfJOOa53UnzNKOnc9WGFw7ox
qSrWk9XG22rW90r9bab9tTzxkKsAQQT0BHJpMbuRyPUV61ffES31fxn40uV16Sxkvv3Wj6xNHI32
WIT7zGAql41dcjKjI6dCabo/jrQLB7z+1JP+Eilk8RWd8t1JE9oWjSMq8+1B2P8AAeW6kZzUe2na
/J/WnkdP9n4Zz5ViFa7V3a2l+ik3rZNWTVmtb6Hk2Ocd+lFdtoOr6efifdajLrMujabJdXUov4Ii
ZfLYuQEG1ijMCBu25XOeorH8c6sNe8XarqIktpRczeYGs1dYug6b1Vj05JAJOT3rZTbly26f0jz5
0IQouop3fNa2m1t97/hbzMDFBFLRWpwjaSnYpCKALsP/ACBLv/r4i/8AQZKo1fh/5Ad3/wBfEX/o
MlUK0mtI+n6sC9of/IZsP+u6f+hCqh6n61d0Mf8AE6sP+u6f+hCqZ+8frQ/4a9X+gCUUCnYrIBBS
kUAV0XgPwVe+PvElvpNn+7DfPPcEZWCIfec/yA7kitqNKdepGlSV5SdkgKnhjwnq/jHUhY6PYy3t
xwW2DCoPVmPCj616I/wr8IeDsL4x8YL9uH39O0dPNdfZmwcH8BTPGnxKtfD1i3hLwITY6RDlLnUo
jie9cfebf1C+/ftgdfLkRWboZiSCW3YUg9SD1P6V7c5YLL37NRVaot22+RPskrOXq3bsg3Oy8WSf
D1oLZfDsGsiUOfOkvWGCuOMDPrXODTrC74trwxueiTrjP411umfCW/1P4Sav48S5skstMvo9Pe0a
N/MdnAIcHOMDI471wskag4KGPJABUlh7kg8gfnXz8sbTxtWcqaS5XZqKsk0lpb0aJjJSuovbQW7s
J7B9kyFc9GHIP0NVyK0rHUxGn2a6/f2jj1zt91PpUOpaebCYANvicbo39RQUVKMUuKSgAop2KWKJ
5pFRBudjgAdzQAkcbzOERS7nooGSa0xosdsoa+ukgJ58tfmapp500SM29uQ92w/eTY+77Csk/M7F
iZZTnIB6EdmPrQBfxpCcYupPfgUottLueIrqS3b/AKarkfnVURMekUYXcDggk47jOajkXYMvFjAJ
Jizn2GD/AI0rjJr3Sp7FQ7ASQnpLGcrVKr1jqMmnuQrCaAnDR/wn1Hsak1KwjSNLu1ObWTt3Q+lM
Rm0UpFAFACEZopTxRjNACKhkdVVSzMQAqjJJPQCvTNF+B13Hpyap4s1S28I6a33ReEG4f6Jng+x5
9q2dNs7D4GeHrXV9RtY77xvqEfmWVnOMpYxn+Nh/e/XPAxgmvLtd8Qah4o1Nr/WL2a+upD1Y5Kg/
3V6Kv0/KvoHh8Nl0U8XHnqvXkvZRvtzNa3/uq1ur6Bud7cW/wh0yCSJbrxBrNwFO2ZFEUZbHHGF4
zXACLSZgAJZ4G9XGRmtz4Z+ALr4m+N9H8MWcltY3Opy+QlxcBpFjbBO4468DpisrxNoEnhzxBqWl
TrFLJY3T2zSQllBKMVYjOepFeJicxpYqsqChGEoq9oq2jdrve+q7k80ebkvruVLnRZYovOgdbqH+
9F1H1FZ3arNtdSWMglt5Cp6lGGDjOPmH9au3lvFqNq17bLskT/XQjt7isijIxzSYp1BpANpDS4op
gXYf+QJdf9fEX/oMlUK0If8AkCXf/XxD/wCgyVQxWk9o+n6sC9of/IasP+u6f+hCqZHJ+tXdD/5D
Nh/13T/0IVUI5P1of8Ner/QBoFOpKWswCvXbKX/hXXwOa8hPl6z4rlMKyA4aO1XIOPTIz/32PSvI
SSFYjsK9X+On+j6f4D09OIIdDjZQOmWxk/pXu5c/Y0MRio/FGKS8nN2b/wDAb/eB5WPvLGpA4DMV
bkeikemOfy9K1LO3BAGOKy1k3XcxOf8AWEcjBwDgCtmzkAxXgFH0N4Utx/wxt41THXxDan/x1a+d
7u3AzXbWXxE1ex8DX3hKK4RdEvblLuaHywWaRRgHd1H0rjr2QHNeVgcLPDTrynb35uS9HGK189Dm
o03Tc2+rv+CMUjZL5ZI2twu5sBT2AHv/AIVq2Z/tDSJ7duZLcebH9O4rGvZCh3KSGU5BAyQa2tB4
1eRB91g649q9ZHQZIFGKUjBI9KKYgrU0cC0trq+IBaMbI8/3jWXitWT5PDkIH8c5J/CgDJkkPXdm
WQnB3YYDuw/Hj86u2cA44rPlf/SEGThY1xkeuSf51qWTjipZRox2gZelV7q2Cg8VfhuAq1Vu5QQa
BGDPiCTcf9X0cZwMf3vqK1NEcPLNYyEGKcEDHTd2IrMvWBzU2mSN9qsZMksdmSRgnnH9KEBDJG0b
sjfeUkGmgVe1lAmqXQHTfVKqEIRXoHwQ8NW+v+N47m/A/s3SYm1C43dMJ90H/gXP/Aa4CvU/hcfs
fww+Jd5HxN9jigBHUK27P869jKIRnjYOauo3lbvyxcrfgDOG8beLJ/GPibUdbuvmaeTMUTtwE6Ro
Pooz+frWXZw5OWJdj1ZuSaq3DbUiUZwXYkY44AA5/E/nV6ycDFeTVqzrVJVKjvJu79WM9p/ZTgC/
H/wU2Ol7/wCyNXHfFa2H/CxvFJ9dUuT/AORWqHwT4x1DwN4isNc0mVYdRspPNhkZAwDYxyDwetUN
e1mbW9Su9QunEl1dStNKwGMsxyTj6mvGjhZrMJYrTlcFHzupSf3anOqb9s6nS1vxZyt3GY23J94d
um72PtUul3gtL2KRSDC/DAHIweCPwP8AKm3rg5qnE263HX5ZGA4xxgHj8c/nXqo6C3qlp9ivpYh9
0HK/Q9KqVr+IPmmtX7vApNZJFUITFIadSGgC5D/yA7v/AK+Iv/QZKo1fhH/Ekuv+viL/ANBkqhit
Z7R9P1YF/Qx/xObD/run8xVM9T9au6H/AMhqw/67p/MVTb7x+tJ/w16v9AEpcUg606swExkYPevV
/imp8QfDPwD4hjG4R2raZOR/C6dM/wDfDV5TXqnwi1Sy8RaNqvgDV5hBb6ofO0+4Y8Q3Q6D8cA++
CO9e5lbjVdXBydvaxsv8Sacfvat8wPIpZPLvJD0En7wZOc56/rkVftrrA61J4o8NX3h3VLnS9ShN
peWzkEEcfge6NwQfx9aw/Pe3bZKNjfofoe9eHOEqcnCas10KR0gveOtVbi7z3rK+2+9Rm5aZwiAu
542rzUATu32i4jizkMctzghRyT+VdFoBxNdXb8CONmP1NYVhaOW2geZNJgELyB/sg9/c10F/t0yw
WxUgzPh5iO3oKaEZFGKWjFUIMVqRj7R4elUctBLux7Gsyr2kXiWlyyy8wSrskHt60AYl4THJFJ2I
8sknuOQMfQ/pXsvwB+CUvxNlu9d1u7Gg+BNI/eanrE3yrgc+VHn7znp7Z9cCvK9Z0prSR4myYnGV
deuOxHuK6jxp8cvEviXwH4d8GzLbaZ4b0eLZHbachjjunB/1svq/PQ+5rycwji6kFSwjUXJ2cv5V
1aXV9F0W77GNZVJJRp6X3fZeXmdT8cPifoPjjxBZ2/hbQ7fQ/DekQfYrFUjCzTIDnzJT3JPPPSvM
J7vIPNYy3vHWo5b3tnJPYck11YbD08JRjQp3su7u/Vt7t7s0p01TioR2RYu7gngcseAM9T2FbOiW
3majaxDkR7QSTn7o55+tY1rbSLKJJBiQfdTrj3Pv7V00Ef8AYumtKw23U67Y1PVV7n/PtXUi2Z+o
yi4v55ByGc4+lV8UUVQhD1r1T4HqNa0/xp4ZziXVNLLwj1kjzgf+PCvLDWz4O8TXHg3xNp+sWwLS
WsoZo848xDwy/iCRXpZbiIYXFwq1Ph2fo00/wbA52+DLDkgq0T7mBOMA8Hj2IFOtrnGOa9N+Mfg2
CC6i8WaGoufDes/vldRlYZWzvjYdsnOPfI7V5JJG9pll3SQ5xu6kex9Pr0rnxmFngq8qM+mz6NdG
vJrUaZ0Ed5gdabNeZHWsNL3IyG4pJL0Y5OK4hlu6uBgkn86W0iaSOGMA73JbGc/ewB+gB/GqcULz
sryArH1VTwX9iOw9/wAq6XSLcWsb6jcD5E/1Y6b29v8AP8qaExniFx9vEQ5EUap+NZhHFPmlaeV5
HOXckk0yqENopQOaCKALkX/IEu/+viL/ANBkqgetaEP/ACA7v/r4i/8AQZKoVrPaPp+rAvaH/wAh
qw/67p/6EKqEcmrmh/8AIZsf+u6f+hCqh6n60n/DXq/0AQCiilxWYAKcrMjBlJVgQQQcEH1pBS0A
WtV1W912+lvdRupb27lxvmmbcxwMCqJj4wMFc52OAwz9DUlXtI0ifW75bW3MasUeVpJW2pGiKXd2
PYBVJqpSc25Sd2wMj7DEf+XaHoR0bH86lSHau0BUU9VRQoP19fxrfbwhqp1aTToLb7bcJEk+bZgy
NE6qySBjgbWDrjOOWAxniq2saDf6C1ot/bm3a6t0uolYgkxtnBIHToeDzU2AoRsYmVkJRlOQR1FK
7tI7MxLMxySepNJRQAUU4CkxQAYpAOadRigB0kryqiu5ZUGFBPQVCY852nG7qOoP1FSUE4BPYc0A
VGsYmOTbwk5zkAjP5GnxW4i/1apF1/1a4P59f1rtv+FYazmQb7ImJjFKBcZ8qYBT5DccSHeuByOv
PBrntV0i60aaKK7jMUkkSTBSDwGGcHjqO4HQ8dQaLAUFjCDAqSWWSdt0js7AAZY54ptFADSKMU4j
NGKAG0UpFGOKALX9sX39k/2WLyYacZfP+y7z5fmYxux61RKc7lJVh3HFPoqpSlK3M72AqSWcb53Q
wvkYzt2n9MU5LZY2ykUUZ45Vcn8zmuh1HwnfaZpKahM0BjIhaSJJcywiVC8Rdccb1UkYJ98ZFPuf
A+u2dje3dxpstvBZxpJO0pVSiu+wcZzndwR1HcCosBz6oASeSx6k9akaV3jWNnJRM7VJ4FNopgNx
zRinYpCOKAG0h6UtFAFyEf8AEku/+viL/wBBkqjV+H/kC3X/AF8Rf+gyVRxWs9o+n6sC7of/ACGb
D/run8xVQ/eP1q5on/IZsP8Arun8xVMjk/Wh/wANer/QAHWlxxQqkngE/QU7Y391vyrIBKKd5bf3
W/Kl8tv7p/KnYBoFaOh6u+h6gLlIknVopIJYZCQskciFHXI5GVY8jkHBqgI2/ut+VL5bf3W/KgDp
rDx3cWPiNtWFpGw8iO2W1WV1RYowiohOTvXCAENnPPQ4IzfEOvN4gntZntILR4LdbfFvkIyqzFcK
fu4DYwOwFZgjb+635Uvlt/dP5UANAoxzTxG391vyo2N/db8qLANop4jb+635Unlt/db8qLAJikqT
Y390/lSCNv7p/KiwDcUhGQR6jtUnlt/dP5UCNs/dP5GiwHXSfE/UxfR3dvDFaSmeS6uBE77bmZ0V
SzjP3fkU7BxnPrisnxB4svPEtrYQ3YUm0QjzNzM0jFUUscnjIjXgYGdx6mscxt/db8qBG391vyNG
oDDQKeY2/ut+VAjb+635UgGEUlPMbf3T+VHlt/db8qdgGUU4xt/db8jR5bf3W/KiwDCKMU/y2/ut
+VHlt/db8qLAbWqeLp9U0dbBraGJ2W3S4uULFpxAhSEEE4XCtzjqQCav6z8Q5ta0y4spdNtwJ4Vi
acyO8xZZBIrFycsBggK2cBjya5Qxt/db8qPLb+635UAR96CKfsb+635UFG/un8qQEdBp3lt/db8q
PLb+635UAR4op+xv7p/KmkUAXIv+QLdf9fEX/oMlUCOavw/8gS7/AOviL/0F6o1rPaPp+rAvaJ/y
GbD/AK7p/wChCqhHJq3of/IZsf8Arun/AKEKqHqfrSf8Ner/AEAdFNJASY5GjJ4JRiM1L9vuf+fm
b/v4agpccVKk1swJxfXP/PzN/wB/D/jS/brn/n4m/wC/hqAClo5pdwJvt1z/AM/E3/fw0pvrn/n5
m/7+GoRWxP4VvoNMN8TbvGtut00aTqZUiYgBynUDJH51MqvLa8twM4X1zj/j4m/7+Gl+3XP/AD8T
f9/DWoPB+pCW7R1gh+zSLDI0s6ovmMu4KCTgkiof+EduRpMeovNaRQyI7xpJcKsjhWKnavU8jFT7
dfzfiOxR+3XP/PxN/wB/DS/brn/n4l/7+GoQKMVpzS7iJxfXP/PxN/38P+NH265/5+Jf+/hqGijm
l3An+3XP/PxN/wB/DR9uuf8An4m/7+GocUAUc0u4E3225/5+Jv8Avs0fbrn/AJ+Jv+/hqXTtNuNV
ufIt1DOFaRizBVVVGWZmPAAHep7nw/d2sd3I3kyRW0cczyRTK6lHOFKkdefxFS6tnZy1CxTN7c/8
/E3/AH8NH265/wCfib/v4a2Y/BWpSzTwk2sLxTR25E1yqbpHXcqqT1JFVR4Z1D5MxKoZJ3JZwNgh
z5gb0Ix075HrUKvF/b/Edih9tuf+fib/AL7NH265/wCfib/v4avah4dudMs4555bVfMRJFhW4Uy7
XGVOzr0NZYFXGo5K8WIm+3XP/PxN/wB/DR9uuf8An4m/7+GoSKSq5pdwJjfXP/PxN/38NH265x/x
8S/99n/GoaKOaXcCQ31zn/j4l/7+Gj7dc/8APxN/38NREVo6doE+p2c12s1rb28UixNJdXCxDcQS
AM9eAaUqjirtgUzfXP8Az8S/9/D/AI0fbrn/AJ+Jf+/hqw+iXkeirqrRj7E0phD7hncPbrjgjPqM
VJ/wj17/AG5/ZPlp9tzt2bxtzt3dfpU+23978e247FD7dc/8/E3/AH8NH265/wCfiX/v4ah64PrR
V80u4iX7dc5/4+Jv+/hoN9c/8/E3/fw1FSHpRzS7gSG9uSCDcSkHgguagPSloNJtvcC5EP8AiSXX
/XxF/wCgyVQrQi/5At1/18Rf+gyVQxWk9o+n6sC9of8AyGbH/run/oQqmep+tXNEH/E5sP8Arun8
xVQ/eP1pP+GvV/oADrS44pB1p1ZgFFFLigAFdDdeM7u80ZtLkRTaG1itlQMRsaM5Dg9891PH5ViR
Qbl3Mdqepp/nRx/cjB92qJQjOzkthnR2nj2S21e81A2KtLcSLIUW4dU+VQuxx0dDjJBH41X/AOEu
d/D6aU9u4jRZFDRXLRod7lvmQDBwT+QrFFzJ/cGPTbQJ0fiSIfVeDWfsKfbt36bBdkNFTPANu+M7
1/UVDitxCgUYpRRQAUYpaKAL2j6q2k3MknkpcRSxPBLC5IDowwRkcg9CD6irkHiC1gkvIxpUQ0+6
hSGS2WZwx2sGDeZ13ZHPGPaqml6NNqjMUxHCn35n+6taButI0r5be3/tGYdZZeEz7CtFhVNc83ZP
119Evz/Edy1b/ETULW7ubiGOKN7i8S6dVJ2lVQoI/wDdx368VnReJZYdH1DTo4VEV1IXEjMWeJWI
3qD3DbVyT/d96LvxJc3cDQiCCONscJH0/Gs/7QGOHjU/hg1hLD0YP3NdulttguzX1jxa+s6XDZyQ
SR+VHFGpF05j+RQAfLxjJH86wKsGBZRmI890PWq+PXiiEIwVooNxDRjiloqxDTxSU4ijHFADa1tN
8S3mkaVcWVowh8+ZZmlGC3yqV24IIxzn8KzEjaRsKMmpCIoeD+9f07VMoxmrSVxmpN4tml0dtLNr
bizNqtuAF+cMH3+ZuxkncScdOTViXxjE3iCDWE0tEvEffJ/pDlJBs2Yxj5fXIrC+0t/CigewzSG5
P8cake4xWXsafbv+O4XYl7LbzTBra1NpGFA8szGTn1yQPyquRVny45vufI/909DUDqUJBGD6VslZ
WEMpDS0UwGUU6kNAFyL/AJAt3/18Rf8AoMlUcZq/D/yBLv8A6+Iv/QZKoVrPaPp+rAvaJ/yGbD/r
un8xVNh8x+tXNE/5DNh/13T+YqoeSfrQ/wCGvV/oAgp1IKWsgACp4Iw5JbhF5NQrViT93bIv975j
QBHNMZDk8KOgpq7m6fL9OtMbl9vYfzqxGtADPK+vp1pG3L3yPQ1bCcVFItADYJijblPPdT/WpZ41
IEifdbt6Gqmdsg64PBq7bfOkkZ7jP40AQUUClxQAAVb0rTn1S+jgQ7QeWb+6o6mqtb2mH+z/AA7e
3a8SzMIEPoO/9fyrehBTn72y1fyAg1zVUcCytMRWEPHH8ZHUmsXcX4XgeveklP3V6A8n/CpIlqKl
SVWXNIDoPB+h2usHVTdK0hgs3mj+YjDjoa5wqyrwx+h5Fdt4AKp/be5gubCQDJxXIunFcNNt1qie
2n5GcW+aRCkvzZB2sP8AOasSATxmQDDj7wH86pyZQhh1HpVq1fEoH8LDH511GhCRSY4qSRNrsvoa
bigBtABYgDkmg1NajDM5/gGaACVhCvlJ97+JhVXfk4XB9+opZWOCeck4yP1oiWgA8ssOSW4xyaQo
V6Ej8atIgNNkWgCoG5weD7dDVlT9pj2n/WL0PrVeUcUsUhUo/fvQA3HNIanukCzHHQ81CaAEprU6
kbpQBci/5Al1/wBfEX/oMlUavRf8gS6/6+Iv/QZKo1rPaPp+rAu6J/yGbH/run/oQqqep+tWtD/5
DNj/ANd0/wDQhVU9T9aT/hr1f6AFHailHSswAdK0NVsZLNLVpCpEsQddpzxVCt+/X+0fDNncLy9q
TDJ7Dsf5fnW9OCnGXdK/+f4AM0Gx8PXFtJJqmpz2twJGHlQw7gR65rYS38FRD/j+1Kb/AHYgK4WT
Kvu7N396ekmK86VBybftGvu/yM3Bt3uzRldBI/lkmPJ27uuO2agkfNRCWmNJmuo0Gyng9PxrQtP9
efxrPj+eQeg5NaFsNkckh9MD60ARCiiigBa3LjnwhaY6C4bP61iAVu6Uv9oaBfWQ5liInjHr6/59
66sPq5R7p/5/oBzUh/e9ugqaJqiuFxhh0HB+lNR65QL6yFRwSPpUbvxUIk96a0maAEkNTWv/ACyx
7dPrVViXYKOpq/ZpmQH+FefyoAS5/wBe/wBaip8h3sW9Tmm0ANIq9ZWUlxY3sqFdsKgtk849qpVt
eFpFe6uLNzhbqIxj69v61vRhGpUUJdf6X4gZWnQ2VxqEEeo3LWlqd26VE3MOBjiumSw8FxddVv5f
92DFcjeQPCzxMCJI2wR7jg1WR64alGU5fG16W/yIlHm6nR64dHSWIaRJcyR7T5huAAc9sVku9VxL
SNJWkI8kVG9/UpKysErUyL7h6feP8hTHfPvU9vESUTqe/wDWrGTXXWP12ioD0qa6cNMcdBxUJ6UA
NpD0paKALkX/ACBLr/rvF/6DJVCr8X/IFuv+viL/ANBkqhWs9o+n6sC9of8AyGbH/run/oQqoep+
tW9D/wCQzY/9d0/9CFVD1P1pP+GvV/oAU6minCswCtXQdTSwmkiuBvs7gbJV9Pesql7VpCbpyUog
WNUs4ra8lhilW4iB+V1/z1FUDEyn5fmH61ZpCoNRJpttKwFXLD+Fs/SniN26jaPf/CrAXjqfzpwU
DtSASCIAhc4BPU/1qzM64EafcX9TUIpaACloHWlFAC1a0y/fTL2O4j52n5l/vDuKq0VUZOLUlugN
HXre0M6zWkivFOu8xd0PcGsR4GUkpyP7p61cxQVB605y55OVrXAoHcvBVgfpShJH6KQPVuBV3Z6E
igIB71AEMUITnqT1NXHZYovLQ5LcsR/KoqTFACEUgFLRQA0inRStBKkiHa6EMpHY01utJRtqgNjX
JLXU7aPUI3WK6YhJoO5P94VzkkPOVIB9O1WmpCMitalT2kuZrX+tQKR3r1Rh+FGHbop/EYq3sHYk
UhQZ7msgII4cHJOW/QVcjZYISwOZDwPaoqD0oAaeaQ9KKKAG0UUUAXYv+QLd/wDXxF/6DJWfitCL
/kC3f/XxF/6DJWfitZ7R9P1YF7Q/+QzY/wDXdP8A0IVUPU/Wreh/8hmx/wCu6f8AoQqoep+tJ/w1
6v8AQAHWnU0dadWYBTu1Npw4FAGnbWdo0VpJK0iq6y+YSeMqBjGASBz71NcaRFDG+QyyGN5VKvuU
BSuB0BOQc9uo4rOW/uUVFW4lVY/uAOcL9KT7XPgjzpMM28jeeT6/WgDUtdIgmjXcZAyxLMxBGGBD
HaOOD8vX61B/Z0b3DASNFEIFuDuG5gCF47Z+9VMXU+FHnSYVtyjceD6/WkM8jO7mRiz8MxJyfrQB
qnQAJCguQzZZVATlmViCACeen156Vk1Kl5cJkrPIC2c4c8561FQA4UCgUtABSigdaFoAdV+Owiex
8wl/NaJ5QwPyjawXbj1Of5VQqSO4lRNiyuqZ3bQxAyO9AGpb6RBLGCxkDJCs7EEYcEMdo44Py9ee
9PTRbaYJslZWbY5VmGVDAHb0688H9Ky/tU2FAmkwrblG48H1HvTTPKzljI5YkMSWOSR0NACXMBtp
mjbBIwcqcggjI/Q1FinyO0jlnYsx5JJyTTaAGnrSUrUlADWpKcaSgCxY28Vw0yyb8rC7ptIxkDPP
txV06ZbNbecm50ii3y4chi2zdtwV4HXkZ4FZsNzLbEmGV4iRglGIyPwpfttxiP8Afyfu/ufOfl+l
AFwaZCl3co3mvHEYwFUgMd5A547Z/Ok1HTYrOCbaztJDsJckbXDbug7Yx/OqS3c6NuWaRW55DnPP
X86Y80jxLG0jNGv3UJJA/CgDRk0EIGAugXXcCDGcfKFJ5+jD8jVLUbL7DMED+ajLuVwMBhkjIwTk
cVF9pmznzXzzzuPfGf5D8qSaeS4bfLI0jYxuc5NAENFFFACdM0lL1pKALsX/ACBbv/r4i/8AQZKo
5q9F/wAgW7/6+Iv/AEGSqGM1rPaPp+rAu6H/AMhmx/67p/6EKqHqfrVvQ/8AkM2P/XdP/QhVQ9T9
aT/hr1f6ASQxeaxHmRx4GcyNgGpvsf8A082//fz/AOtVUdadUprsBZFmM/8AHzb/APfz/wCtS/Yw
f+Xi3/7+f/WqtS07rsBZ+xj/AJ+bf/v5/wDWpfsY/wCfm3/7+f8A1qrUUXXYC2LMY/4+bf8A7+f/
AFqPsY/5+bf/AL+f/WqsKWi67AWRaD/n4t/++/8A61L9j/6eLf8A77/+tVcdKKLx7AWhaf8ATxb/
APfz/wCtS/ZB/wA/Fv8A99//AFqrClovHsBZFoP+fi3/AO/n/wBagWY/5+Lf/v5/9aqwpQaLx7AW
fsg/5+Lf/vv/AOtSi0Gf+Pi3/wC+/wD61V6BRePYC19kH/Pxb/8Aff8A9ak+yD/n4t/+/n/1qr5p
M0Xj2AsG0H/Pxb/9/P8A61J9kH/Pxb/99/8A1qgoovHsBMbQcf6Rb/8Aff8A9ak+yD/n4t/++/8A
61QGkovHsBMbMf8APzb/APfz/wCtR9jH/Pxb/wDfz/61QNkU2i8ewFj7GP8An4t/++//AK1J9jGP
+Pm3/wC/n/1qgJpDRePYCf7GP+fm3/7+f/WpDZ/9PFv/AN/P/rVBQRxRddgJfsY/5+bf/v5/9ag2
fH/Hzb/9/P8A61V6CDRddgJvsY/5+bf/AL+f/WpPsf8A082//fz/AOtUGDRii67ATG02gn7Rbnjo
JOf5VWpaSpbT2Auxf8gW7/6+Iv8A0GSqGavxf8gW7/6+Iv8A0GSqGM1pPaPp+rAu6H/yGbH/AK7p
/wChCqh6n61b0P8A5DNj/wBd0/8AQhVQ9T9aT/hr1f6AA608DJA9aZT1O0g+lZgeg+Evgh4q8Z+G
5td0zTFm0yOSWFZpbqGEzSRxiWRIld1aVlQhiqAkAitw/s0+MU8HWPik2dg2iXzRx206atas8ruU
AjEYk37x5iZXbuUNkgCuh+C/7RWnfDHwbfaLe+H7jXUnlllNpNqC/wBnXJeLy1FxayROCUOGDxNG
5wAWwBjAsPjTHZ+CfDHhz+zVc6Jr82ufa/NwZ/MSBfL27flx5Gd2Tnd045Woy1efsq+OrHxVY+Gn
sLCXXLyaa3jsrfWLSZ0kiQvIJdkp8raqtnft6Edq4f4h/DHXPhnqUFjrtmtrNPbpdwPFPHPDPCxI
WSOWNmR1JVhlSeQR1FfQWu/tlWWofFLTvHNv4evjd2lxf3BsL+/tpYB9phdNibLSNsKXB/eGTIXB
6k18/fEP4l6z8R760udZuYpntLVLK2it7aO2gt4UyVjiijVURcsxwB1YnqaFfqByIpaQdKWmIVel
KOTikFOU7WBoGbVp4Q1K90O51eK2dtOtpFhlnBGFdugx17j6ZHrV0/DzWY9MTUHsylqyJIGaVAwR
jtVym7cEJIAYjFbekfE6PTPDUehnS4ZbNra4huHZv3skkpB8wN/Dt2RcYOdnUZqtrPjfT9asI2n0
pm1hbWG0+2C5IiCxgKriML94qApyxXqcZri563Na2l/w+8+jVDLlTUvaNy5dtV73X7L8l52bulYh
u/hVr1nLaQyWsTS3as8CQ3UUhdQrMWG1jxhW56HFUB4F1QRNKbY+Stml+ZNw2+S5Cq+c9yQMdc54
4rZsfiUtnquh3v2EN/ZmnHT9nmY8z5ZV35xx/rc456deaaPiIx8HW2hG3UPFIN13u+Z4VYukWMdA
7M2c9wO1JSxGl1/Wvn6FullbTcZNb269I2+yt238l5mX4m8Can4TX/iYxwRPv8sxpcxSOrYzhlVi
V/EVzgrvviL8RbfxwxmW1ubWUymXbJPG8agjBChYlb05ZjXAA5Nb0XUcE6iszy8whhqeIccJJyh0
b3/JDqKQmgGtzzANd/4C1jT7PwX4v+16RoV7e2dtDPYyalarJK0j3EcbqCWBYBCxAHTk15+TVi00
24vuYo8qP424A/GgD1a90Pw9/wAIPc3Edpo66OnhxZ4NUFwv9ovq+BmIrv3H59ylNm0IA2e9aviz
QvA8ui6pe6YmmW93ajR7KS1WZTudmieS4i55Do0iSY+6yHON1eOnRreI5mv4Efodo3EfjQNHtpMC
G/gZuwYbadxWPRv2gNL03TdXC6Pp2n2Wmi9uEhksbe1jDoD8mGhnkZ128guqfmSB5JVq60iawyzw
gIf44wCPzFVaGNCGkJpT1pKQBXuXibQfCy/B9LiGz0yDUBoFlcxXimBZHvN481AySmVpWUkbHjCj
BORgV4YaQRBn+VAXPHyjk0wPc9a8LeFrDVNRvPJ0gaTquvaQNH8q5jbNoebr5QxMaYIDbwOeO1MS
98FXXxE1v93on9ladpuptEBoixQrKjjyv3fnEXLAD5eVz6c149H4fm2l5jFaq3UykAn8KcdLsgAD
qUWfZOKLisex+CLTw7reh+Jb6DTdIv706vElsG0y1jK2/wBnOdtvPcoI03gZKsxz9ag0O08HH4a2
dtd2ekT6/Lo2pXLQGBFnkuEndY8XXmjy3RQGEZU71TAOWFeQv4eadd0EtveAdgRn9azpoGgdkkj2
P3Vhii4WI/xzx1ooopDLsX/IFu/+viL/ANBkqhn2q/F/yBbv/r4i/wDQZKocelaz2j6fqwLuh/8A
IZsf+u6f+hCqh6n61a0T/kM2P/XdP/QhVU9T9aT/AIa9X+gBS5pKKzAttM1q1jb22mR6jc3Nv9pY
yuw2jcRgBfpUn/Ez/wChZtv++pa6PwBbfavF1guM40Qn/wAiivUP7I9qpK5Nzw3OqH/mWrb/AL6l
qFZheWVzK9klhcWtwsEkcbkq24ZHXoa94OkHB4rxvxJF5GseKY+m3U4f/RVJqwJ3McU6milzzSKF
FL3pKKALFjClxeJHJnZtZ2CnBIVScfpUNlf3+oWsdxb+HbZ4JBlTvkOR+FWdK/5CC/8AXGb/ANAN
emfDjTPN8BaC+PvWin9TTSuJux5jv1T/AKFq2/76lqC91G906Dzrrw9bxwAgMweQEZOOM17x/ZHt
XKfFPTfI8BarJj7oj/8ARi03Gwrnnd7AtrfXECklY2wM+mAf61DVnV/+Qvef74/9BFVQakodmkoN
T6fbG9vIoegY8n0HegC3Y2MSQfbLzIgB+RB1kP8AhUF/q0typLuLe2B2hQcKPQe9LrN8J7h8ZFvA
CFVfQdce5/wrHhDXMvmP1xhQOMLngf8A16VxlgXCE4WKRuoySF+nr1pDcKB88Mi8D7pDc9/Sr0Fp
kdKWa0AHSlcBtjqstoCYpBNBnayHlT7Y7GrF5ZxXFubyzGEH+si7of8ACsS4RoJPMjwGAxyMgjuM
Vo6TqAtZ45QD5Eowyv12n19xTuBUPWirWqWn2G+kiH3PvJ9D0qrTEWdK0q71zUrewsIHubudtkcS
dWNaF2y+G3e0SPOoISkzyLgxt3XB7iu98Auvw8+HOq+M2VDq1650/S94zs/vuB+B/wC+PevPPDtr
aa74r0yz1jVjpNrfXKi61SaMy+TGzYaQjqT1rvxlCGDw1OrNvnknJpK9o9NtW3Zu3awm7JszJ5/M
mPnyvJLkblHzMM+ueBTNwI/1D4wc/vBn27d69L+K/wAA9a+D+oQfaCmqeH7sbtO1q0O+3uY+o+bs
2Ox/DNcSLP5eleLhsVSxdJVqElKL2a/r710JhOFWKnB3TMlZFRwVdoZOMb+Mk9gw/wDrVqQ6il6o
tdRHI4WfGGQ+9Vbm2Cg8VnxZVxByRj93gdO5BP8AL/69dVzQtX1lJYXBik57hh0YetV61o2/tTSJ
Eb5p7UbkPcp6f59qyDTEXYv+QLdf9fEX/oMlUKvxf8gS6/67xf8AoMlUK1ntH0/VgXdE/wCQzYf9
d0/9CFVCeTVvQ/8AkM2H/XdP5iqh+81D/hr1f6AApaaKWsgPTfgrpk2rePrOGCGSdx4fZisaljjz
l54+te+HwVqP/QOuv+/Lf4V8YeIYPtF1oqbmXNgvKkj+I+lV/wCxgf8AlrL/AN/G/wAaalYm1z7W
/wCEK1HB/wCJddf9+W/wr5k+IVpJYeL/ABnbyxtFJHq0AKOMEfuR2rgzo4AP72X/AL+N/jVzQk8v
QdTXJbF9EMk5P3TQ5XBKxZooFFIocKWkFGaALek/8hFf+uM3/oBr6G+D/hS+vfhb4WnjsbiRJLFG
V1iYgjJ6HFfPGlf8hAf9cZv/AEWa5PStO+0WcbmSQZHQOQKadhNXPuP/AIQvUf8AoHXX/flv8K4P
45+F73T/AIVa7cS2U8MaLFl3iYAfvkHUj3r5k/scf89Jf+/jf41T1PT/ALNBuEkh5HBckdaHJ22F
ynYax/yGLz/fH/oIqrmrOsf8hm8/3x/6CKq0ihc1qaCdj3UveOAkVlV6T8DbK01jWtc0q4gimlvN
LmW381A22Qdxnoee3pXZg8M8ZiIYeLs5af167AeaPZ3Opvb2Vpbvd3VxMqJDEpaRyAThQOSeldnp
PwT+IF5jyfBeuyfSwk/wrlLLX9V8H6lZ6vpV1Lp+q6dOs0U8Q+eNgCpIz6E13f8Aw1T8V7z/AFvj
3WBn/nnME/kBXzuMeYKaWEULdeZyvf0S/Uwqe2v+6t87kfiL4deJ/AUNrL4j0C+0aO5JWFryEoJC
OoGfTIrnLuRSOKteJPib4m8cCD/hIdf1DWvJJMQvbhpAhPXGelc/LeZHWuvD+39kvrNufry3t+Op
pDn5f3lr+RBesDmq1gwMUqcDbJng8/MO/wCVMu7nOaNNz5Dsc/PJwCOwGP5n9K6Ua9DodaPm2+nz
H7zQ4P4VlE4Ga1Nb/dQ2EB+8kOT+NZXXiqJPUPiwx07wH8PNLj+WIac12y+rvt5P5t+deSFg19OR
t4fYCpzwOB/KvW/iop1X4dfD3V4/mQWL2Ln0dMcf+Ot+VeOzOUv5jzhm3gkY4PP/ANavbzr/AHy6
25YW9OSNgR778Fvj9N4L0yXwr4nsh4n8B3h23Gl3HzNBn+OEn7pHXH8jXLeOh4bg8U6knhSe5udA
8zNpJeJtl2kZwR7HIz7V53bXWMc1dF7x1r5GlgKNDETxNK8XL4ktm/5mv5ul+vW+hjGjGE3Ujpff
t6+pPesMGsC+fZ84xlCGGTgZHNXri7yDzWTcuZ3WNc7nYKMDOM16B0I6TQiF1ZoxykiuvHQjrWU4
2kj0OK1NAw+pyT/wIrvn27VlOdxJ9TmrJLkX/IEuv+u8X/oMlUavRf8AIEuv+viL/wBBkqjWs9o+
n6sC7on/ACGbD/run8xVNvvH61b0P/kM2P8A13T/ANCFUz1P1pP+GvV/oAo60p6Ug60p6VmA7Ul3
6jog/wCoeP8A0M1f+z8dKoz+XemwnTUbewuLWD7O8d0jEMNxIIIHPWpfOm/6Dukf9+5P8KBE72/y
HiqOljbpGrD/AKf4v/QTUxkmYY/t3SP+/cn+FRwCKysJ7ZbyK/nubhZ3eBSEQKCAMnqTmgBwNLTQ
aUnmgYtLnmkooAuaUf8AiYD/AK4zf+gGsnw3Du0uE/7NaFndJZ3kcsufK2tG5UZKhlIzjvjNU7G1
fT7dYYtd0sovA3pJnH5UAaX2esfxJFssCf8AaX+dX/Mn/wCg5pH/AH7kqte2Z1CMRz67poiyC3lR
ybse3FAjV1k/8Ti8/wB8f+giqgNPu7pb6+ubhFKpI+VDDBwAAP5VHQMXNbPg7xLL4R8T6dq8ILNa
yhmQfxoeGX8VJrFzRWlKpKjONSDs4tNeqA9A+NHhCHTtYXXdNxceH9cBuYJU+6GYZeM+h5JH1Poa
8ilV7F8NzGfuv2x6H3ru4PG+q2/hG58NCVJNKnlWXZIgZoyDk7CfugnBOPwxk552SIOCMAg9VYZB
+orsx9ShiK3tqCtzatdpPdLy6r1t0BaGYl5x1oe8461LJpUBOQkkfX/Vvx+RBpE0mEYyssnA+++B
n14A/nXm2ZVyonmXsm1DhR95yOB7fX2rqNC05ZpVJGy1gALFj0UdBn3/AMaz0iCADAUDoqjAH4Vb
+3zCz+yhgIi244HJ+tNKwhdSvDfXkk3QE4Ueg7VWoopiPVvhm8PjvwTq/gS4lWO+DG/0p5DgeYOW
T/PZm9K8h1rS57a5kt5omt7y3do2jk4KkH5kPvnp/wDXq7Y6hc6XfQXlpM9vdQOJIpUOGRh0IrQ8
W+Kb3xrrc2qaiIftMqqreTGEXCjA47n3P+FerXxNPE4WnGd/aQ91Po46tX84vRd012A5CK7KnByr
Dqp4I+oqx9t461PPapNjzEEmMc5w35j+tVjpkPH+v75G9f57a8izKuRTXgx96pbKFw/myAq5GEU5
BQHqT7nt/wDqqWGzjhIKRhW4+dzub6jsPwFW4WNvIrrjcp3cjPNCQrmqy/2TpBRvlubrqvdU/wA/
zrHNS3V3JeTtLK25m/T2FQ1Qi7D/AMgS7/6+Iv8A0GSqWauw/wDIFu/+viL/ANBkqjmtZ7R9P1YF
zQ/+QzY/9d0/9CFVD1P1q3of/IZsP+u6f+hCqhPJpP8Ahr1f6AFOQbmA6ZIFNFKCVII6jmswN288
NJb3/wBmEk3CykySRBVOxSflwTnOPas6zsIZrSa6nlMMETKmUTexZs44yOwNMj1K4jvnuxJi4csW
cqDnPB4xjnNSR6tdRSySJIqs4AYCNdpx0+XGOPpTAvWvhaSe9vbbfzb4CsqEh2PKj2yPyqv9gtV0
hbsTSiUv5XleUMbsAnnPTB9KgGqXYZmFxIGaXziwPJf1J71HJeSyxmNnyhkMpXA+8eCaBakdFAop
DHDpS5poNGaALljZrd+e0knlQwR+Y7BdxxkDAH1Iqe50QQLeMWYCCNJF8yPaWDMB0zVO1u5bOTzI
X2NgqeAQQeoIPBFWF1m8WV384FnUIwaNSu0cgYIwAKYak1hokd3HbSPL5aTednamSojUH15zU1t4
dhuJcrOzW7W/2lHWMBiN23BBIAOc96ox6rdQujJLtKM7KAq4BbhuMY59KUaxeCd5fO3O6eWdyKV2
9l2kYxx6UC1IrqJbe4kjQsVQ4BYAH9CR+tRZp00zTyM743N12qFH5AYpgNIYpoBpM0A0AKTWjZeH
dU1GG3ltdPuZ4riSSKGRIztkdFDOAenyqQT6A81mE5Hoa9A/4WPp134Yj0SfSZrSH7PNZtLaz+YI
4pIUQskb4G4um9gTzubnngA5V/CutLDJKdKvBHHN9nc+S3yybguzHXO4gfUgdSKin8Papa6j9gms
J470oZRAyfMUCliw9RhWOR6H0rv0+LtnFrNvq66fcm7tofsUULOvltb+ckm5m6iTCEcDGSDnjBwL
DxpZ6Nr2iXNnbzzWWk2M9pELlIzJKZFnO5l5XAab7vPC++KAOUlsriGC3mkhdIrhDJE5Xh1DFSR7
blI+oNQ16HZ/E6FdKVZftljqUeltpySabDFHb/NNK7uYgVGdkgUHBwS7YzivOxwB29qAAmjNIaSg
AooooA1bfwlrd5a2t1BpN3Nb3ThIJEiJEjHOMfXa3PT5Tzwao6hpt3pd69peW8ltcpjdDIuGGQCP
qCCCCOua6W08QaHb6DY2GzU42d1fUmjWIm4K79gVmb/Vpu4jKgMS248jFi58fwx+JdU1Sxhntjca
YlhC0YWJo3VYl8xVU7Y1xGcIhwoIAoA4nBPY9N3Tt6/T3pD0r1T/AIXDaXN9cy3UF/5MslyWSMoH
aJ53kjiDhlMYUORxleuUYYx5V0AFACUUUh6UAXof+QLdf9fEX/oMlUKvRH/iSXX/AF3i/wDQZKoV
rPaPp+rAu6J/yGbD/run8xVQnk/Wreh/8hmw/wCu6fzFUzyx+tD/AIa9X+gCg0tR3NzZ2Exhur+G
CdfvRYd2X2O1SAfao/7W0r/oKRf9+pf/AIml7OS3t96AsCnZqr/a2lf9BSL/AL9S/wDxNL/a2lf9
BSL/AL9S/wDxNHI+6+9f5gWc0tVRq+lf9BSL/vzL/wDE0v8AbGlf9BSL/vzL/wDE0cj7r71/mBaF
Gaq/2xpX/QUi/wC/Mv8A8TR/bGk/9BSL/v1L/wDE0cj7r71/mBboqqNZ0n/oJxf9+Zf/AImj+2dJ
/wCgnF/36l/+Jo5H3X3r/MC2DRmqv9s6T/0FIv8AvzL/APE0f2zpP/QUi/78y/8AxNHI+6+9f5gX
KTNVf7a0n/oJxf8AfqX/AOJpP7a0n/oKRf8AfmX/AOJo5H3X3r/MC5Rmqn9t6T/0E4v+/Uv/AMTR
/bWk/wDQTi/79S//ABNHI+6+9f5gW6M1U/tvSf8AoJxf9+pf/iaP7b0n/oJxf9+pf/iaOR9196/z
At0A5qp/bekn/mJxf9+pf/iaT+2tJ/6CcX/fmX/4mjkfdfev8wLZoBqoda0k/wDMTi/78y//ABNH
9taT/wBBSL/vzL/8TRyPuvvX+YFo0Zqr/bOk/wDQUi/78y//ABNH9s6T/wBBSL/vzL/8TRyPuvvX
+YFmiqp1nSf+gnF/36l/+Jo/tnSf+gnF/wB+pf8A4mjkfdfev8wLJNJmq39saT/0FIv+/Mv/AMTR
/bGlf9BSL/vzL/8AE0cj7r71/mBZpDVf+2NK/wCgpF/36l/+JpDq+lf9BSL/AL9S/wDxNHI+6+9f
5gT0VX/tbSv+gpF/36l/+Jo/tbSv+gpF/wB+pf8A4mjkfdfev8wLFI1Qf2rpX/QUh/79S/8AxNWC
qvDHNFKk8EmdssRypI6j1B9jzScGlf8A4IFuL/kCXf8A18Rf+gyVRq9F/wAgS7/6+Iv/AEGSqBOD
VT2j6fqwLuh/8hmx/wCu6f8AoQpumjOp22ef3y/zpdD/AOQ1Yf8AXdP/AEIUmmf8hO2/66r/ADrS
n9j1/wAgOe8CeDrn4geJV0yK6hsy0NzeXF5dBjHDDDE800jBQWOERjgAknA711OofAjXbK+1ayil
g1C9tdQ03TbOG0Vj/aMl9G0tv5RbGMxgMQ2CNwHFch4L8WX3gnXoNX04QNcRpLE0VzEJYZopI2jl
ikQ/eV0dlI44PBB5rpNY+MniHXrgy3i2EudVh1cxfZAI/MihWCGPbnHlJGoVU9M8189XWOde9Frk
st9+a+vya03Oeftuf3LWt+N/8jmvFPhDUvBusyaVqsUMV7GAxWC4jnXB6fMjEZ4Ix1GORWdJp88V
21q9vKtyrbGgKHeG9NvXPtXR/ED4hat8Stch1XV/IFxDbR2kYt0YARpnblmZndvmPzOzHoM4AAwb
TUrywv4r62u57a9ifzI7mGVklR/7wcHIPvnNdtF1nSTqpc9tbbXNY83KubcgnspbV9k8EkD4ztlQ
oceuCKj8segrR1nX9U8R3YutW1K81W6CCMT31w87hR0Xc5JxyePeqNbR5rLm3LV7ajPLHoKPLHoK
fRVAM8sego8segp9FADPLHoKPLHoKfRQAzyx6Cjyx6Cn0UAM8sego8segp9FADPLHoKPLHoKfRQA
zyx6Cjyx6Cn0UAWNI0e513VrHTbKLzr29njtoI843yOwVRntkkV3zfA+eXxFoWkWPiLTNRl1TVjo
pnhguUiguA20nc8aiRAQRuQnlTxXn9jez6be295azPb3VvKs0M0ZwyOpDKwPqCAfwr0K5+P3ime8
0u4ii0qxNhqy66IrSxEcU18uf30ibiMnc2VXavzE4oA5LRfBlzrdl4nuYpoY00CxN9OsmcyoJ44d
qY75kB57A12/iD9nq/0bVxp9rr+lavNDqtno+oC3SaNrCe5/1RcOo3oeRuQnkY7iuYu/iNeTLrKW
ml6PpEWr2H9nXkWnWhjWSPzkm3cu2H3Rr83oMYra1348+J9dvobto9KsZl1G31adrGxEX2u6g/1T
znJLhecLkLyTjJzTAzfij8LZvhfqVvZXF819NKZVO7TLqzA2NtJUzovmAnPK5HHuK0L34I3mm+G/
D2tXWsWUVrrLWgjYQXDRRrO2ATOE8pmT+OMMGX0POOf8aeN5/HF4t1daXpdhceZJLJJp0DxGVnO5
i25275Ixjqau3XxS1a48G3HhqK10uxs7pLeK7uLKzENxdrCd0XmMDtJBwdwUM2BuJoA6LWP2cdf0
HR5dSvb2xihgi1SW4X5y0Is3KYbj/lswxH+tMs/gVGdY8Q6ZqXi7TNKutEsI9TuBJaXMoa2aGKQu
pRT93z0Ur1JBI4qn4n+PXi/xfpviCx1G6tWt9citIbwRWwQ7bcYTYc/KW6uR948msi8+J+uX+sa5
qcrWxutZ0waRdlYAFNuEiTCjPytiFPm+vrQBNN8MY7LwzbatfeJdI0+W+tZr7TrC5Ewlu4I3dNwY
IUjLtG4RXILY7ZGdPWfgH4j0Lw1qHiC5j26Pa6TY6st4YJBFcC5MQWJHIwXTzRuGf4WrItfihq1t
4Xj0N7TSryKC3mtLW8vLBJbq0hlJaSOKQ9ASzEZBKlm2lc0uofFTxBqdjqNnPNAbe/0yz0iZBFgC
C2MZi288N+6TLd+fWkAeEvhi/ibRk1W61vTdBsZ9QXSrSS/ErfaLoqG2gRo21QGTc7YA3DrzjXb4
G31j4R1HW9V1KPTpbK9vtPewSwubp/OtQvmBpIkZIwS4AZyBwT0FY3g/4nar4LsTZ21rpmo2i3ia
hDBqtmLhLe6VdqzRgkYbGAQcqdq5BwKh1P4meJNW0E6RcapP9le9u7+cxO0b3E1zt84ylSA4OwcE
YGT60wNPx38I5PAegadqFzq8d1cXkFrcC0i0+5VUSeESr+/ZBExCkAhWJzn0NYnhQkaXqKZ+UTws
B6Eq4P8AIflR4r8ea34y+zDU76SSC3t7e1itY3ZYFWGJYkIjzt3bVGWxyST3o8K/8g/U/wDrrD/K
StKfxfJ/kM6CH/kC3X/XxF/6DJVCr8R/4kl1/wBfEX/oMlUKue0fT9WIu6H/AMhqw/67p/6EKbpn
/IUtv+uy/wA6XQz/AMTmw/67p/MU3S/+Qpa/9dl/nWlP7H+L/IDgYulShQR94CooulSVxgO2j++P
yNG0f3x+RptFADto/vj8jRtH98fkabRQA7aP74/I0bR/fH5Gm0UAO2j++PyNG0f3x+RptFADto/v
j8jRtH98fkabRQA7aP74/I0bR/eH5Gtzw/4I1fxHh7a2MdrkZurg7IgM4zk9fwrZ+x+EvCy5up28
S34HMNudlspweC38WD+PtXNPEQi+SPvS7L9ei+ZDmk7LVnNaN4c1DxDOIdPtpLlu7Ip2rzjJPTvW
9deA7PSykWpeJ9NsrsjLQBHl2ckYLLxniq2tfEPVtWga1haPTLA5xa2S+WuDjgkcnpXMEkkknk8k
+tQo16msnyrstX970/D5itN76HU/8Iron/Q4af8A+A03+FH/AAiuif8AQ4af/wCA03+FctmjNV7K
p/z8f3R/yHyv+b8v8jpJfCljIwjsPENlfz7SdoR4wfQZbvWRqOj3WlSFLqJoj2Yg7T9DVVifJQbw
QGJC9weOf8+lamneKb6wQRMy3dt3guBvXHtnpXoU1T5FGo3fv/mtPw+4taGVtH98fkaNo/vj8jW/
5Wh6yP3bto91j7r/ADQk49e3NUdT8N3+lAvLF5kHaeI7kP49vxqpUZJc0dV3X9afMDO2j++PyNG0
f3x+RptFc4Dto/vj8jRtH98fkabRQA7aP74/I0bR/fH5Gm0UAO2j++PyNG0f3x+RptFADto/vj8j
RtH98fkabRQAOABwQa3/AAr/AMg7U/8ArrD/ACkrnz0rf8Lf8g7U/wDrrB/KStafxfJ/kM6CH/kB
3f8A18Rf+gyVQq9Cf+JJd/8AXxF/6DJVAnBq57R9P1Yi7of/ACGbD/run/oQpNL/AOQpa/8AXZf5
0aH/AMhqw/67p/6EKTSz/wATW1/67L/OtKf2P8X+QHBRdKkqOLpUlcYBRRRQAUUUUAFFFS2trNez
pBbxPPM5AWONSzE/ShtLVgRUqqWZVAJZjgAdSfSuxt/h0bC3W68RahDoluRkQkh53+XIAQdD7GpW
8a6T4d3R+GdIRZeR/aN+PMlPIIIXoOneuN4lS0orm/L7/wDK5nz30irlLSPhzqV9bi7vmi0bT+M3
N82zOc9F6np0OKunV/CvhdSNMsjr99j/AI+74YhU4HKp3wfUA+9crq2t3+u3Jnv7qW6kPQyNkAZz
gDoBzVKj2M6mtaWnZaL793+HoLlcviZteIPGWreJnP227Yw5OLeP5IlGc42jr+OaxaKK6YQjTXLB
WRokoqyCiiirGFFFFAD2B8lDsABY/P3PTj/PrTKcdvlrgNuyck9MU2gAq/pmu32kMPs07KneNuUP
OehqhRVxlKDvF2YHRf2jo2s8X1sdOuD1uLUfITzklfr9ar3vhO7hhNxavHqNr/z1tzkjgdR261i1
PZ39xp8oltpnhf1Q4zW/tYz/AIsfmtH/AJP+tQICCrEEEEHBB6iiuiXxFZ6oAmsWKyN0+1Ww2SDn
JyO9Mk8Ki8iM2k3cd+gGTETtlXjPTv8AhR7Dm1pPm/P7v8rgYFFPngltpWjmjaKRTgq4wRTK5ttG
AUUUUgCiiigBD0rf8Lf8g7U/+usH8pKwD0rf8L/8g7U/+usP8pK1p/F8n+Qzeh/5Al1/18Rf+gyV
QzV6H/kB3f8A18Rf+gyVRq57R9P1Yi7oZ/4nVh/13T/0IU3S/wDkK2v/AF2X+dLof/IZsP8Arun/
AKEKTS/+Qra/9dl/nWlP7Hr/AJAcHF0qSo4ulSVxgFFFbWheDdX8R5aytGMCglriU7IlGM8sfaon
ONNc03ZCbS1Zi1d0nQ7/AF248jT7SW6kzgiMcD6noOneurOl+FPChP8AaF2/iG/Q/wDHrZnZApBB
+Z+/H1FUdV+Iup3kH2SwEejWA4W3sRs4ycZbqev0rl9tOp/Bjp3ei+7d/h6mfM5fCvvLh8GaR4bU
v4k1VftAGRp2nnfLnAIDN0X/ADzTLr4jHT4ntfDenw6HbHI85RvncZyMsen05rjKKf1ZT1rPm/L7
v87j5L/E7klxcy3czTTyvNK3WSRizH8TUdFFdiVtEaBRRRQAUUUUAFFFFABRRRQA8n9yo35wx+T0
6c/j/SmU9s+QnC43HBHXt1plABRRRQAUUUUAFOjkeFw8bsjjoynBH402imBvweLHnjEOq20epQ9N
zjbIoyM4Yf8A1qf/AGDp+sfNpN6EmP8Ay6XXyt3OAe/+ea52iulV3LSqub8/v/zuBZvtNutMk2XU
Dwt23Dg/Q9DVatix8VXtrF5E+2+tSMGG5G7j2PWrX2XRNcP+jTNpN0x/1U3zREk9j2/Sj2UKn8KX
yej+/Z/gBztFaOpeH77SgGngJiPKzR/Mh/EVnVhKMoO0lZgIelb3hf8A5Bup/wDXWD+UlYJ6VveG
P+QbqX/XaD+UlVT+L5P8gN6H/kB3f/XxF/6DJVGrsJ/4kl1/18Rf+gyVQqp7R9P1YF3Q/wDkNWH/
AF3T/wBCFJpZ/wCJra/9dl/nRof/ACGrD/run/oQqG1n+y3kUxG4RyBiPXBq4NJRb7/5AcVF0rqt
C+H+p6zaC9k8vTtN2lvtd221SoxyB1PHfp71nXHhS/jmf7JGLy2JJjlideR2yCQQfUU+XR/EE8EU
MsN1JDEMRxvOCqfQbsD8K5qlDENWpq3na/3EyTex0X2rwr4Tf/RLSXxJqCH/AF9yNlupDdQvfj6i
sPXfGOteIVWO5neO2UALbQL5cSgDH3R7Gqf/AAjes/8APlN/38X/AOKo/wCEb1n/AJ8pv+/i/wDx
VZQwLi+aUXJ92n+HRfISglq9WZ/lOB9xsf7tHlv/AHG/I1of8I3rP/PlN/38X/4qj/hG9Z/58pv+
/i//ABVdPsqn8r+5lmf5b/3G/I0eW/8Acb8jWh/wjes/8+U3/fxf/iqP+Eb1n/nym/7+L/8AFUey
qfyv7mBn+W/9xvyNHlv/AHG/I1of8I3rP/PlN/38X/4qj/hG9Z/58pv+/i//ABVP2VT+V/cwM/y3
/uN+Ro8t/wC435GtD/hGtZ/58pv+/i//ABVH/CN6z/z5Tf8Afxf/AIqj2VT+V/cwM/y3/uN+Ro8t
/wC435GtD/hG9Z/58pv+/i//ABVH/CN6z/z5Tf8Afxf/AIqj2VT+V/cwM/y3/uN+Ro8t/wC435Gt
D/hG9Z/58pv+/i//ABVH/CN6z/z5Tf8Afxf/AIqj2VT+V/cwM/y3/uN+Ro8t/wC435GtD/hGtZ/5
8pv+/i//ABVH/CN6z/z5Tf8Afxf/AIql7Kp/K/uYFExN5SnynByfmwcHpx/n1pvlv/cb8jWj/wAI
5rWAPsc2B28xf/iqT/hG9Z/58pv+/i//ABVP2VT+V/cwM/y3/uN+Ro8t/wC435GtD/hG9Z/58pv+
/i//ABVH/CN6z/z5Tf8Afxf/AIqj2VT+V/cwM/y3/uN+Ro8t/wC435GtD/hGtZ/58pv+/i//ABVH
/CNaz/z5Tf8Afxf/AIqj2VT+V/cwM/y3/uN+Ro8t/wC435GtD/hG9Z/58pv+/i//ABVH/CN6z/z5
Tf8Afxf/AIql7Kp/K/uYGf5b/wBxvyNHlv8A3G/I1of8I3rP/PlN/wB/F/8AiqP+Eb1n/nym/wC/
i/8AxVHsqn8r+5gZ/lv/AHG/I0eW/wDcb8jWh/wjes/8+U3/AH8X/wCKo/4RvWf+fKb/AL+L/wDF
Ueyqfyv7mAabreo6UCsEjmI8GKRdyHjHQ1pGfR9bP+k20mlXLH/WwKWiJJ7r2/Ss3/hG9Z/58pv+
/i//ABVH/CN6z/z5y/8Afxf/AIquiLrxXK4trs0/6XyAfq/hu40uAXIeO5tGICzRNxyeMjrVjwx/
yDdS/wCu0H8pKpnwzrDdbGQ/WRP/AIqtbTtPfR9OlhnZDczyK7IjBvLVQQASOMnceB0xUuDUnLlc
VZ7+gGlD/wAgO7/6+Iv/AEGSqFXof+QHd/8AXxF/6DJVGs57R9P1YFzQj/xOrD/run/oQqoep+tW
tC/5DVh/13T/ANCFU2PJof8ADXq/0AMA8kA0bR6D8qAaWsgAKP7o/Kl2r6D8qSloAAq/3R+VLtX+
6PypAaUmgA2j0H5UbR6D8qUUUAAUf3R+VG1fQflSohkdVXqxAFXBBbtJ5Q37idvm54z9PSgCntX+
6Pyo2j+6PyoYFGKnqDg0lFgF2L/dH5UbV/uj8qM0ZoAXaPQflSbV/uj8qXNIDQAu0eg/Kjao7D8q
DRkUABUeg/Kk2r6D8qUmkBoANi/3R+VG1f7o/KgmjPFACFV9B+VLtX0H5UhqxbxIY2kkyVB2hVOC
T9aAK5Ueg/KjavoPyqxcQp5Ylj3Bd21lY5wcZHNV6LAJtHoPyo2j0H5UZpaAG7V/uj8qCq/3R+VG
aM0AJtX+6PyoKr6D8qKKLAJtX+6PypelGeaQnigC/D/yBLv/AK+If/QZKoZq9Cf+JHd/9fEP/oMl
UK1mtI+n6sC7oX/IbsP+u6f+hCqTfeP1q5oR/wCJ1Yf9d0/9CFU2+8frQ9Ka9X+gAKXPFNpayAUU
tNFLmgBaWkFFACg0ZpKKYD1YqQQcEHINWvtyb/MEI87Oc7vlz64q/wCFvB+p+L7qSHT4QyxLuklk
O1E9AT6n0rbl+EHiCJSf9EZh/AtwMmkBxecnJOSec0Va1LSrzR7k297bvbyj+Fx1+h71TzQA6ijN
IDTAXNFFIDQAuaKQmgGgBc0UhNANAC0UhNANIBalguPKVkZd8bEEjOCD6g1DyTjrXa2nwh8RXVjB
cmKC3WZdwjnm2Oo7ZFAHIT3IkUIibIwc4zkk+pNQ5rpdY+HOu6NCZpLZbiEdXtnEmPqBzXM0wA0Z
pKKACikzS5pAGaQnikzRmgAzRmikNAF+H/kB3f8A18Q/+gyVQq9D/wAgO7/6+If/AEGSqGfetZ7R
9P1YF3Qv+Q1Yf9d0/wDQhVNjyfqat6F/yG7D/run/oQqm33j9aH/AA16v9AAHmlptLmsgFpaaDS5
oAUUpNNpaAFB4roPCHhG48VXu0N9nsoyPPuWHC56KPVj6VhWqxyXUKSkrEzqHK9QM84r1/Xb230K
40XSdOQQ2cK/aWVf4jjgk9z3/GkwOwtoLTQ9Pi03ToxBaRdh1du7Me5qJ56oQX63VukqNlWGeKY8
/vSGQeIYLe+sibm3S6SL5tjjPHfHpXmvjnQbHSXsrjTQwtLlC3LE4PpXpqZupVhHO87a848RXCX1
lqdvGdyWV0xTHpnBpoRyOaSgc0ZqgFzQKSjNIBSfpQKSjNMBSaAaSjOaQCk5oUFiAASScAAZJNIT
iu/+E9rp/n3+oXMfm3Vkm+IN91Rjk49fftQB0Xw68BQ6GBqurIsmoqA0Nq3IhJ6Fv9rHOO1djcXj
zOXdizHqTXG+FvED3gkNw+ZrmR5ck9ecY/St556kZae4xXI6j4Z0fVL64gmthFdOhkhliOzcfQ44
zW69xWJ4ruRp+lQX5IWQXKJGe59aAPJJUMUjo3BVipH0pua0vEkQi1m4ZRhZSJB+NZmaoQUZopKA
FopueaUmgABpCaSigC/Cf+JHd/8AXxD/AOgyVQq9D/yA7v8A6+If/QZKo5rSe0fT9WBc0E/8Tuw/
67p/6EKpt94/U1b0L/kN6f8A9fCf+hCqbHk/Wh6016v9AFzRTQeadmstgAcUuaaDmlpgKDS5ptBN
ADj0PrXe3F2dQn0O8ZuJbYQknoGwRz+IFcCDXZeF0TV/D0tm7Ylt5N0bDqM8/wA6QHo3hnSY7/TW
+xyqrxk+bbOfmibvx6e9Mu4mtWIkdBjvurlvtK3CJ58j2GqxjatxExTzAPQ9/p1+tcj4gl1qWXEl
9PMoPDNj+dIZ6Dr/AIih8M6TJctKv2qVSkEWfnc+oHYD1rhfDFq9xYXzS8+eSCT3OOf1rP0rwzda
rcNI0hnlHMk8jZWMepb+lWdX1eO2iGn6cx8mMbTL3b1P40CMQjYSp6qcUmaQUtUAuTSA0UUAKTQD
SUUAKaAaSigAJro/A12YdTubcHAuraSP8cZFc5VnTLw2GpWtwDjy5AT9O9AHd+FEtyLcXL+SscrR
ecekTZJXPsQa9A1DRZ7RA5kjZCMghuCPUHvXDyQ/2bfvcxRefZXAxNCBnI9QPUVR1SS4itT/AGPq
dwluefJV9yr7YPT8hUjOvHzzbN6lu4DdB6k9q898deIE1/VbbTrKQTW1s+3zIzlWcnBx6getc5Nb
6jdySJcXcixufnDNjd+A61uWmkReGbcX14vlvj/R4G4cn+8R29qAGeLbfb9lmHp5Z/pXPVNf6hNq
U/mSngfdTsBVfNMQZoJpKKYBRRQaLgFBpAeaQ0gNCE/8SK7/AOviH/0GSs/PvV6H/kBXf/XxD/6D
JVCtZ7R9P1YF7Qj/AMTvT/8Ar4T/ANCFUm+8frVvQv8AkN2H/XeP/wBCFU2PJ+tD/hr1f6AFLmmg
0tZAKDS5ptLmmA4UU0GlJpALU1rfXNi5a3maInrtPWoB0ozQBv2/jS7Rdl1DFdIeoZetaNt4l0aU
gvpsEcn/AE1UkfzxXIUhx3oA6PxB4smv4/sluyx246iIBV/ACudHFJkDjI/OlpgOzQDTc0UAOzRS
ZpKAHUCkzSCgBxNANITmkoAcTSdRSUUAadr4l1KywFnMif3ZBmtOLxjbzkfbtNilbu4HP6c1zNIC
D0IP0pAdsvizT7KBpbG3toJB3SPL5+prkr/UZ9VuWnuHLsTwCc4qt8vXijI9R+dCAWik3UuaYBRT
c0E0rAGeaCaSimAUUUGkBfh/5AV3/wBfEP8A6DJVCr0J/wCJHd/9fEP/AKDJVDNaz2j6fqwLuhf8
hvT/APr4T/0IVSY/MfrVzQf+Q3p//XeP/wBCFUm+8frQ/wCGvV/oADrS5pKKyAcDRTRSk0ALRSA0
uaAFozSUU7gdRr2j6LZeGNIuLHVLe61Qgi9gjckgtyuOP4fumo/Dgs7vSry0mubS0uDd206SXZ2q
Y13iQBsHnkHHfFc5k+tFc/snycrlfW/43KvqehHxZotnaX8iwrdLcaldutosMYDwsoEe8sMquckb
eeDXnw4FJmkqqdKNO9uom7j6TNGaTNaiHUZpM0gPNMB1GaQkYpAeaQDqKQmkBoAdXReBr7RLPV3G
v2SXlg8TYLZyjgZXGCOuNv4iubJoBxUThzxcW7XGtCyZ45tRE3lJbxNMH8pfuou7OPoBXea3qmhz
axBJezWF9CNWMkf2KMfJZ8/LJtUZ52kLycA+tedGjJrOdFVGnfYadju/7R0+O70kajdadd3LzzxX
FxZxr5cds6bF3bVAyCSw4yAKt6hq/h/Onm2e1z9tt7WbEY+W3gc/vTx0cFSfXac15zmis/q0W1qw
5jrPGF9pN9pdtNp5hjuJ7yeae2jXBi+VV4/2GKllHbcR2rk80maK3pwVOPKhPUKKTNBNaCFzQelN
BoJoAM0E0UUAXof+QFd/9fEP/oMlUavQ/wDICu/+viH/ANBkqhmtZ7R9P1YF3QT/AMTvT/8Ar4j/
APQhVJjyfrVzQv8AkN6f/wBfCf8AoQqk33j9aH/DXq/0AAadTBSk1kA6imiloAWjNJS0XAUGgmko
oAcKM00GjPNADqM0gNJnmgB1FGaQGgBaKCaQdaAHZpKCeKQUALRSE0A0ALRSE0A0ALmimk80oNAC
k0U0mjNACk0ZpKKACjNFFABRTQeaU9KADNBpuaKANCE/8SK7/wCviH/0GSqGavQ/8gK7/wCviH/0
GSqFaz2j6fqwLugn/id6f/18R/8AoQqkep+tXNB/5Dmn/wDXxH/6EKpE8n60P+GvV/oAuaKaDS5r
IBaM0UUAKDSk02igBwozSA4oJoAWjNIDQTzQA6ikzSZoAdmikoz70ALRSUZouAtFJRQAtFJRQAtF
ITRQAtFITQDQAZpaaTzS54oAM0tMpc0AGeaCaSigAoooNABRSA0hNIDQhP8AxIrv/r4h/wDQZKoZ
q9Cf+JFd/wDXxD/6DJWfW09o+n6sC7okix6zYMxwonjJJ7fMKqyxtFLIjgqysVIPYg81CrbwCK0j
rHnYa5tLe7kAx5sgZXOPUqwz9TQmpR5W7AUKXNXv7Stv+gXaf99S/wDxdH9o2/8A0CrT/vuX/wCL
o5I/zL8f8gKIpSaujUrf/oF2n/fUv/xdH9pW/wD0C7T/AL6l/wDi6XJH+Zfj/kBSBzS1dGpW/wD0
C7X/AL7l/wDi6DqVv/0C7X/vqX/4unyR/mX4/wCQFKiro1K3x/yC7X/vqX/4ul/tK2/6Bdr/AN9S
/wDxdLkj/Mvx/wAgKNFXv7Rt/wDoF2v/AH1L/wDF0f2lb/8AQLtf++pf/i6fJH+Zfj/kBRzRV7+0
bf8A6Bdr/wB9S/8AxdH9o2//AEC7X/vqX/4ujkj/ADL8f8gKWaTNX/7Rt/8AoF2v/fUv/wAXSf2j
b/8AQLtf++pf/i6OSP8AMvx/yApZoBq9/aNv/wBAu1/76l/+Lo/tG3/6Bdr/AN9S/wDxdHJH+Zfj
/kBRJ4oBq9/aVv8A9Au1/wC+pf8A4uj+0bf/AKBdr/31L/8AF0ckf5l+P+QFEmgGr39o2/8A0C7X
/vqX/wCLpP7Rt/8AoF2v/fUv/wAXRyR/mX4/5AUjRmrv9o2//QLtf++pf/i6P7Rt/wDoF2v/AH1L
/wDF0csf5l+P+QFGir39o2//AEC7X/vqX/4uj+0bf/oF2v8A31L/APF0ckf5l+P+QFGir39pW/8A
0C7X/vqX/wCLo/tG3/6Bdr/31L/8XRyR/mX4/wCQFGirv9pW/wD0C7X/AL6l/wDi6X+0rb/oF2v/
AH1L/wDF0ckf5l+P+QFDNLV3+0rf/oF2n/fUv/xdH9pW/wD0CrX/AL7l/wDi6XJH+Zfj/kBQBoJq
9/aNv/0CrT/vqX/4uj+0rf8A6BVp/wB9S/8AxdPkj/Mvx/yAoUVf/tG3/wCgVaf99y//ABdB1K3H
/MKtf++pf/i6XJH+Zfj/AJALECug3JIwHuYwvuQr5/LI/Os/NT3d/JebAwSOOMYSKNdqLnrge/c9
apPNtbAGaU2nZLoBDESJBzVrNFFZgA606iigAooopgFFFFIAooooAXNJRRTQDhS4oooAD0oxRRSA
KMUUUwCiiigAooooAKKKKAENB6/hRRQA2lzRRQAlFFFABRRRSAKKKKADvTaKKYEcxIQ4OKrjpRRS
A//ZCmVuZHN0cmVhbQplbmRvYmoKOCAwIG9iago8PC9GaWx0ZXIgL0ZsYXRlRGVjb2RlCi9MZW5n
dGggNzA4OD4+IHN0cmVhbQp4nO1dW68ct5F+n1/Rj7sBlmKxeAUEA9KR5CywCWBHQPbVURwlC8lZ
KzawP3/Bnr6Q0/1pWD19ZkbyCYLkiD3NJovFun4sKsOp/0+nO939hyr+GS2pRCnF7t3Hw88H8k55
4zpyrMi4zpBNyutkOzZklLMxdp9+PPz5d91Ph58PrIhcssb0/c7/Ou3l3ceDio46FWI0nfI2UPf9
t92i7dP7w7NvuXv/r8Oz35vu+fNnf3j4z1ed7r755uWrh4PunDadT7qjPIa/HVRyJnUqceBOJW36
Pk/bPr0/vP7Dw+HZ299PHdLcIemONHXGHXs8/aUZfpl/k39rTIS/5eG3bFL/W/Zzv9Qpm//7/bfd
+Oc0rldTD3YeF7t+ovP7NL1O4G03vZ18/baK0XOnYrKUaZLikfinjVOfP/zlw49Tt74YlO2JNVC/
pwnbniZDUz91tv3UhybdOa8Xr3m9eM3r+jWvzelruenktdxUvRbNYpC56eS13FS9lvzitdx08lpu
ql9Li7nlptPXUjU3RdqlThFx6BQxc78ci8ZxOf74z5/+9MunX9/9Mi1JGJbk5dvDsze2M0kxd28z
l/TbO/8f6+7tx8Nzrdl90739n4NhZWyKiTvdvf1r91xr+9A/IK0CJedimJ/445OotCOXpnZnjl1p
FclZPvt7+/L4e1LOuuBpfhDHjpwL3s89cRgf+GCM8dMD8mNXOjCl+YF53T94/fag2KZOcfCuU5bd
kainbZimsaSp68ioo4z0J4R1YSSsHunnk3aO4imdgnJRh+Tm6TkaHkTH2hbTg29o7h+wShy9SWZ+
40gpq6KLxrri4y/GYRFzshSWH4mkow/zR0gPfdlAmmPRF49veEfWxFPeYWWtcUbT+WENPOJVJGMN
h1MmWdIET33syjpng13w27IrOFybhuGSteRdwzTi8AlvmDja+Y3jNnNKJ0vJuIZpwIXaQF0xEdmD
pR22YFDOR5/c/HEzTj2aGI8qf3hj5BIbKCZuYF5rx28kE5Nz5zeIDWC4mLzD9jRK+5SCb9me1Sue
3Pqy+5jWB2yKPYWXCs694CCjQzHeh+ENZhM0WlyXZgYyR9bKhhs5Xc7jTcFZ7Ow6y1UPSsKT4fMk
KUflUpyHGxIYLnzDuuLjoeAsOUnsCzAPF4sVdKGQJq8HMROYrUnr3/aFJKM09hSZtY4ND16AB+do
+PrtWT0V7KCnXCrGy2zWV7BJlmHJCyWWWBXCDU0BUZHQG3GyDS61uFKjdUDa1XZXzM4TE9hplS5C
GhLSUK5T4ZJDqU8eUH0wvGL271g7c34Bb6m34bfxaB/AtsEsHcE0NtgG4o1WybdSQWKVihRRpSTK
b+DhwpkjAxJ3BakrJiK0GfA3sO0sFleV7qq+jhhrg7kk52psFUE9WEoZXciMatuWb2B93jIRpwvz
A3ZV7fTgLVhDonVdFLOgljEj8GU4rY+pzeaT62a45G/AJC51QEprsJohlaroZatdQsY8gmEi31NI
yMmdL7zs8BtognJZBrvCH4fM+DBQ13kbXCziA8jAgsM1IxG9s8Z7wEAlrfDMoXGwo1S8IJjSHrG5
ZTDlGvJkigNQSpZNg8l7jWgRjWwSI5vogNSvXMWm6ETp7MujE220ahO9QBtVpCpHCydObiZV7Y4W
vFBp4ZvSsHFzFrsZRVgGVz8oCs5a59d3h7UNNKzWT9uGSBHsCq54PfFgFgZLixrmNKphbAac0RQr
vhGSJvRqHFjvYP/XXz7MybgxvRc78tR9PAR1TE66/G9lvKMUu6CSTcYZ6hud0axTF1S0oVdVuTH4
nDV7dwgqWG9yPscbpUlz8F3IobBgY+objfHe2S4oS9YQm74x/92/nZ/mjEFuzG9xF/pucqIst+Xe
re98/0Hvj415IDZ27w6+HxzHY3MeNNvO52mYnBvpG1NK0XW+I8/du4NTgW2IwzCGh07ZkMbOh16c
Mmw9c/1Bq1JMPrNaMTirQl4Y44tZWOWiCznpV0zXKk7R2ORLwlhlHAe2viShVeSMsbomtlXa6WB7
ak/rwsMKxnIF+1907w7lQ32ceujKbvRx6tUHdT91Sv0Xp8G5lOfuQuyKabjUz72crkvHv48Dnijj
Uv8Wp66goUt9/4YLcrvUD4VDv1rjwrjUD9pRV6ygS13fc88J06Ln1iNfBF++OPCQ8/U3Bn5jXw6n
YMx54AULl5Ms2H0kx7wrZqqV+6egcLnXxsUoN+W0anFY0r+P2fBl4IyozlUCgURRedcjBvwYQDNH
6ZNnlSzTwqy2ythAIdBCLpKy1mezbCnJUkiRygDFUZJFpYNPuhDwbox7cXA60ULlWcXEgRcpvKgc
GUelTKZK9K2QyDQFF2NSmqkiEVSN+uWoOthqW1gRVWaAL3GH5B6JPNq1a4psP5MS60WxdzMweVTG
5f1cpHD88MA78q5gcpyfQz4Xp6ErG7yhIhsEM3r6AbDPoMatomBdaJngjmHUDS4idI5bknBtUcb7
93qgKb+nW/fluipSZ+FcdPOs8T3rujiGwmCwWB5C2jOFDhNPY/qFvSH2LVEcGA2HYkCOdZBHQGGa
BVJXHr/aLw+AEUdY1rwEH5HH9DgOpoP2iYxZmEoCKm7I/kCuln/jPkFNMAS5Lp6wOCunVwE2IPZD
7OZjZocqoSn6IccIlWknJMibBEkVioJon9I6CKFFwsBljeDjcHpy2g454XaFZLQ+HxTaD5y2IZMu
Fr/DklkVDQWmloh405JVo4LCCdIKvoHS+HJX70szTB/f23pIr0au5kgpxrkvCC7aYC/vqKUxGRmN
98ikRDnq44iLJ8ip22A3oUy6XEC2Wb4aWRVNWMwNlu9lCUGILqj9hdKKztG2PTyStnWCmI7bQhgu
swVWllyg+mjE9W9IOE86JnhjdMETGzDIYl2yI52fdEm7YYEl8J1qjAjGu0WVfC3YABhFugID6dfQ
GEF8jccLA7Z18qHKu/KUd83JxTLvatgec1dF2jW35QyWKbJGuW2RdTXs+vRVmXTNbX1usUhY5bZF
zjU3nuZcc1vu2xUp19yWR8FVxjW39rnSIuHat/XpRt8Z9lW+dX42ZfXmLqb0X/mtOVE4j2rOKM6j
n5OPxTTnJOVMjzmbOdNtTnyWBJ5TpPNSzLnUecn651We1TD3U/Zd2Qf3U+bqa5zn7Oosq2HT5wvL
JGtuO0my5qb8d6hyrLk1v2S6knKm75xKEpt+FKZMsObGfrhduWKmX0dT5Vf71im/Or83p1fLD8zZ
1XkkJQeOIy5ZdZ5bydTmJLU6k6rcIz1RfZVXnalfbrpxleKwgp9Lq1pZWtVwHNOqswUbdBagpxb3
Mq9qH9CDo9CLKvpkPS1sks/kPF1TztPZ/vhEKCfwlPT84pOeYD3Mm2G0STMV+FOY2TRh6MhZ6oEn
04MvK7P51R8QwZwrx+re4+lfeYRhz7TQXSZooQ1bJJ7aErTm5bDLmQJxbAi54NjRFBZAeskL9arz
N9CrUVnNnvSCORaopCFpR1ppT5yNvIl4fI4UoUlFh2zq9Bp6IsX+h7s+M8rYtGApk+xLWLBBpZFW
JjqKy5DRCsAMwt7OQ8/azrVSCNk05di0yE2ZzKYjE1Bn3dRyg+gHmGtqrDgQWpAU8jTbueNUgtzY
NRYdx0W+liDSfmdcP5PRuh9iWWsbiPVmFFWtAfvA58BTe2KL5AdqN4APoUt4xnEQ7OANluptxd1N
vSzxRpW7XxswAjse3L9LLNQG7V7WarG2IQl5oTdVnexCR9F3PDnfhudtK6ojBlZtkBkQa1auR2Wq
IiLieZQ7qioO1ICYexToHawxtH/ZJYGeTPosyBgKFLinywOTXHiVG2Cl10h+7gj03YBekOPfYAj4
0sIelR7ZEb26H1J8R/9mA+hIjKrfgEhEgBlMxKaSUZWCERdng1XNEBgJlYvB8hopvc2ndJaAmyqK
71GJl7Y4JYJFtOElbIoNBiaO0MoPniNi4QVBwV4YPRWX74HTwIrPC/Ub63gesyyHdGFxip/I4fI3
jW+JQTy7QoggTcSmPBbayLuR6/D7iaZcBoDbgGEXM1abn03cIFiwtINnNx4LpAkSptUBFLkAuMwQ
gU5a6TFUJnmTh1id9HJo31TiXGxvtOUm207YbcNRC1SMcV+uitnP1MX1FPerIYWlDZSzYvz5nodU
cfQX9vVI6PcLj/qKA5obXGpxWWE6l780uin7qzt2030II210TEGvFI5cSaOizKu8FsiYDo6GtNcL
r9epZFj7opruYMMsM8sbukIlTc6TmZrSxEkrNjGXKJnJjS0qMyiZ4Eyoqrjsd/gPAcrwVoO2mdys
kKcI9jvI8bWYq9cQfddgRFQM/IkRNzKiGJvWlrGX2yvi2NV+09gRkStHCrrGOE2++CievTHnKqH+
C871tWbXN6Q/xg1yenkKDAHheL747PhNkRPyxPeOIKNrFBrZMEEYsNpPFWE4x36V9y/M4ThuSWOj
u2HaDo5fFlORZ90vPDJfVXhBUZiKfdpIIsY04AlCFERTmZVqPXZERcqP5cNkBsYunOGfFiUZxxDT
hRbFhXncu8QDYVzchrgMZLoNob0rAGvl9f3lgZkNVssUK0khaWpSejtiLuXKGxJLftrm2nGLFNdH
1ZTLxWoHXlwHS2qgGP+GYiL7oVOb8KH1zFHlrTYAD0QurNYbbr7k7ys53aVfjIPSnsraPM3uYj6j
NCRbbunJyb1uLGP28zX2vIlFfKPVfR6jlpfY2fHr9xnEFuMN8QrKU36PFAlk3QBc2lGO3RI93cZV
8LbZJnetKSJdIS4g1vCiiHR9DwtyR3eMSO9YDlQOTZc74hX3VF0h2+N8Nq/tvgHdZWY9SZqeFp3f
EZS7pe6FHKqwI+QaWwLysOp+IIar4KflMURxQPlO66PsKYnE9u2Wi0sfSUA2uUH3cFJmRWx/3keR
XEIKQ4VyeCKMvF3DF7isrLJF8TWNzKDquBYKgGNa7cjt5zDtLR6rneCBV7jsZEN5amiHiV1A8aXm
G+4GEOfg4VU58pPAG/SwfLhp+HiKMZ+ea7AnoHsmP/B7N0m++7+rQa7qZ9P7u8N3h58P5J3qL3px
rKgvMmxz9CTZjg0Z5WyM3acfD3/ufjqQT0ZZ9r4j1rlWok2p+1g2+6SCZfbdh6k13wUWlOPkTej6
xujynWy54mQKPt8ImFgFTfmCN1YcOYRcWJB8sspZG/r7+diGkPLFeylXtHTH++Wc076/rjAFxTrf
GpcrFRqO/vh+BiSafOucV5Yt5S8ErZV3Kd+Xlws7MuuQG43ymdHIWcUxJZ+rS1LQVgUm05PGWd9f
qBe0V9ERTfSioPNVeW5ueXcwJiWltY9T24eDYU3KUD/MgdKsWXE+mVp8wLB2ir039WAM66Csztfd
zQM3rFMOVbhyilmlqZBvzqvIYTjrBnKhpFzmGeWoX7mJxoYpG82a6vXIOW9lNNty7frG45V40xqP
baZgh+H1Y+vMOx8Ocwd5ghRjMF3xpTxB1tGGclRMeax27HacQf6Lo+b+t+Ncc1cUQk/YiS5M+eSO
i8dpTTRkisokeyTsSG2mpGyyMZQrw0Yr5miOI5hWkQ0pitQX2ZwWOzd6zZkwM1cMjTzw2chAc/OH
Q8FpcxcFT84fG/n3ZGAjr5tyEsWumKc7b6CSMsVem6lY7MqZ3sUOLtdm3uzzMhZSYV7wVbmSS4tm
ofPzwRvOP7RxMGfI52viIqfqxZmiHw+6/+X333bHPz69Pzz7lrv3/zpGG9784/2vn36cQw1jjeFn
/+27V/8UisXf9UNkReTSsYij7uZ/nfby7uMhbx3fZcpTp7Rhl8e5bDwZ80qE5LS6qs+L3dfSPTH9
0pisGIwQyneoctSllXVUuT2unDUvLywgUrmGLi3BFEElb8iaxQ00UeVmv0z0rXxlMBKcCjrxim32
+u1BkXapU0QcumxTc0+3ReOn95Bg7oRgpII5lrUtCeaHAzXO+Jps2aDsl+ZkOjEX8k0VZWh4wNaE
ijIj7N1rinFJMqdCSLXXg75hp1pEaLqnVQLXp0s6qHq6g/2cMh/6cizzBaU6RB8WaZrlfAcXOiqO
0VFaqxCBRh+aRs+5RnXyMZbjfzFyeTKe9BIksTJOODO0YNOpCp0va42L+I5Vmnz2ZS7pKgDqYaYY
rcFkQzK0CFR9ht6nJQrPbA5HI7XHzWFtvqGmhdiIQnZ0OnSK3LRtIOmGMstOsXORF6jjlQ0I9zKD
RYDflu/lOVYQjSda1sz/zLol2bqF8QYRHuflYgxJNywPpN3ktSTrnV96LUsWgLSj6XpKlUudd+X/
ZnG/aMTinvVJBuGM/BspM5arSypS0rx2s4F1LprCbZsuZjp9MPmMwTjtaAW66JKNesmHQWWbrFQ2
sKuhFOHjDndcYdKuLELqJuzgxdqZT49vnRX4MyuP86GcWEwrEU5rgiG3IieNTiEsES7P/vS/P/z0
/PmzF+9++fWHD29//L9fun/72z/+vfvmmy4P8ZRAxC+Py5bnFnKVQ8urcUgKyZuV0Ow6WZfcgRdo
QuifBrHHGIRxLlq7EoM4/ca0m7ONthqDOKXmFF5asCYaLh4VoW9IWRMu8QjGIGXJ2VjibMS0grsV
zgMPC8wD7/vxJgEXKJFdwQss9j0SCBvWSTraycKiSOTDSk2H9hVHRIeci3kdjiqNKo0dZdfsvOR4
mJcjprSSAsnz8GEl/nn6YEqBWOcpRzHWaEXRtXQ1wqF01EmblahsXlkTwZJXDyatcSpiFtXezoru
ySPFmxGv8plxQKEuYW+xAN5vp2Bm3arNVkbrEA3hhpCK2TtVVXBUD2DDYxEfxd+AM38DZo6XAw13
gwCW87pYlsM9i7/xQkyrkn1cWkm+bxMYObo4vTFdxmGcz9HdhYnnvDZEK7mszD66QEbWki8V2emz
2Cg2Ip/PUzo520rKe3ImLY5Zrzh9L/dzyFjkkM3Dnip33cK9wtYUGhUe7qQoL/eWrNBbmqlpxuhs
vrgu2JUM7mJnQZt1x/0ONRL8OFzj0ebJszB+JZ1/2pV8gnAeQ1jFq6hjSnqlkMEttBtk4g3exRnu
JlLEjnIyaM00rvq6qYa505US+2gb/MCtkuvM2l7o9kyVG/PXy8NQ1bCq47HVsJhaNDi0K5D5IHcF
l6iss9KZp5O1+/nJeHwW0ACatHBUUGdsEPS3VD/Y2ywsPpeQy900QexJiD2+anM1RdzuVNpBvTTC
X40hR8tElsCdRo4r9KbhDixtfFPmReX+N4xUQR7BUcvy6zC6zGsHdE8lMHZWkGAomSTEAJa86RvQ
t4KyfDqCZAynomxvNVrr11kaj7b8hFnc+HNWlE+Z0Scj5re2reWxog2Znv00VdP+uWy0ExabbL6O
cKU4TbMGg8kysUt/jQir3Dttm8cjiWsYmpTL0g3W71R8TR63wfa8OG4gX32Y2JU7ttD6xdEMcWx4
NyGL+QtaKdcI1d02c3IF92WD2b8fNGJP83e/ZFlJQ62BVuDYEBmA5jKmCMznlFtzBeZ5FBhsQKIn
LqFvR56muGAriZiNdrRMEYNhpIo83yTfD+JAC/zGcMUOq2SjobVz0pfDSPZLm31pqdIdkyvyzM5+
kKn9pnGfMa09QVb7ZcfbbKZKMCNRXplGVGJHygmWRiv+RtNOq8LCyP6V77RKrZej2owQEmiFoKm+
a77HCsXyUve2lHv1YD+Mzm0RQnM16AzLdq5h7kPGXKAq99M9cvsJehe3tA+vYshfBjB5JG7fgAQS
KwzEJHKjqQrf2+LeD5ixu04qryRihQTaim08A9eFwfVquOUKurVyIovhioPPgcK5SMqeMa79QhPy
7PaO0Gs8QeSRYNUDZQS0CuCo5BHSa4hNOA+55EKmPFKHYtreqfCHcBjxileQiUuRHJBY42WX7KMx
rsGJkUdM5LnKKvMFznDI7XVX3uVZ7Jo2tP18eq1ZYLO9YrYQR58hE0uNiD2jH1KzeENWfUcEyU11
xY4qYUecuBzTuZsxe5852seKvMDkX5WxQ8FnKM/whhJHdzYcqJJbv9OFftcQpnuq2M8EOcRcud8J
w9+uG469jmuQBAE5sFgRIwuh7Q1duitkHPbjXKwu5GlBJDGwAIYpOzhxaLSiA59w21TOhUmFuGrC
Y1fYt6nuOOWjImun/pslsx+Ls8ijhDtmfK5wxu/LAnjIt+J5GF07FuYVogjUebuxwp3iJiEcWh4L
2s8EvQJMcLo+wpkYnQWnSK6NeMF28UWOTS3IodHSohPqebwQi+U4ncO/S+/10WDyl5nFTyjfdZRv
UMHk0o7FJcby7YtGKz/+9AgnqfJUY1nOGuV6caBzP/tHGia/UCW0wSWg3QDlHEK+wQollTJsOllY
Z/E5rZRoXkjZpix+ld87I7AlcjmlJ0yGPO2IGRzZplNqI0TP1q9Uz768vtEVAuVyEAccLV5Z/ESO
DZWn26E8FQdk9rQ2YGwAhQDkdUIgOmADaqy0sjm1lE4Rp/7a8nXQ49oFYSeQtJmPhyIj8MzajtXt
dsNtybPtcp9FfrYbz+9svsAThaAbjDS5uY7Ek3ziOIYDJQQSzddA7f6GjYfzNZRkxcCjpfuum+vG
+V5epsmLyjRNlHmqmys+rbBLJaggrARVsPIjhcq+YBDHLQ/cyIMlTYVCn3TF1q/vWB70y4X4J27w
XuTuADbudwzTN2ELrl38NroRow3Hh5lbHMSWJ47kEXQ5wvesO9AcHd0AgoTwCvTxDdmG+zlJ15a5
gAEyKOSb6qg1+S87Fhe7zwOz1050V1HpprMwO8Z8qgJNc8ynLj6OxCyGzsyrYVLidZB221HPKsle
HUESAw5juCp6+/HDSvKjF1CFyZNs+901sN9oz0vMyzWV/NzdfRrrfHwjKhcCl9ctQ6l8n6jQ/XCy
OwYlqvB5KFLstz3wUoZKygOg8lOQ8My+FaMNY9J3nT41YRzVyQV78jDyhgMFuzErDvjdKboOxvXk
gZcRLsXG2KYFlKMjxZiTLUldaC+LC5ds8DR3xJqLmeGK6UgBrgYeqMcxDihPpZVZPxO/F8c4kg5P
RVDlt23td/SOXqCPi7fpb9asu2mg6OxuvLekGWS4/fCZbZKhOsJSWlowfSCvKQUFQCWaS/4JBeiw
DQRUjUqLJbDhs2nZGzLSZ0aFGGkDlvjFuOs433PvLwoHPpKF8dvSSiz++BUuU3g6iLntIGZb1aNb
FmnacIAHFmmCREQQYgyeh+BQI5bydox0POWVvtq80p64kCcA6hMA9dzKPhIANRDYgW1ZycuEfyV/
K2fM+4ai4XteIQorfYvvTUjOn4uyYKaUn0PbcG+62JM7V12UVbBEUS+OQXwG6RtFSN8UF/VwPcXg
kjnl3iXSF0KAh/lGxTE6Siv4r2RDMsuql0uk71CaxCl2Lq6EGIwypKN1DcBkPCr4AM5cPI9hQZ0K
IZmVJEhU2ulEsdi3gzunVTQ+H+SbP/Iw8sB3h+96Pvh/a+hfmAplbmRzdHJlYW0KZW5kb2JqCjEw
IDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCA2Mjk5Pj4gc3RyZWFtCnic7V3b
rt04cn0/X6HHJMDQLBavgGHAx5dJHjrAzBjIc6fT3Ugw08l0eoB8fqBzJG1S1DpiadPa2x73g2Fr
t8RbsVi1VlVRGU5P/w160MPvVPbPaEklSikOP/zl4a8P5J3yxg3kWJFxgyGblNfJDmzIKGdjHH79
8eHf/mn45eGvD6yIXLLGPH338q/5K79j7Y1yJvD4dRViNIOKmtOgoglu+OPvh/rhrz8/vPo9Dz//
78OrT++H169ffffuX94Penjz5vH9uwc9ELk4+KQH48au/PRAAw3Kjh+b/vbrzw8fvntXvE6X171z
xesqRs+DisnSoJJO8alb1cPlo9//+59/XL5rLt/VbAbSYxeeezX+dXxmTJyfsUnPz9gv/9/4ZuD6
zcD1m4FXbxK56s3x2frN8dnqTRfqN12o33Rh/Wasxzk+q96M63GajTbNRpumapN9Pc7x2frN8Vn5
pnW+enN8tn5zfFa+6aKu3hyfrd8cn5VvemerN8dn6zfHZ6s3N9r0G236qs3AsXpzfLZ+c3yWvami
o3kPehvoWfZXz2bR/2ezyD1f5D4m/7Sf5i+SdmlQRBwGRcz89Mnq4fzNf/3vX/70269/++G35dN2
+vTjp4dXH+1ApIIZlZUbPo17/UmD0eCVd0+KSts0fPrLw2ut2b0ZPv3XQ1LasPfeDnr49B/Da63t
u6cfrNLkY/Bm+cH5px+8SsFRyF6IT88/fHpQxvsw5H+Oo6ke4tG4fDQOjYZ0UKvRED/1ISjrXDQu
Lp3Tzz+wCsZpR+kymjAN0yUbtcl+MNOnyKdg2O1/iixoHPZK/gMeh376gUhZcjaSX6/XuC7XSplv
Whdmp0zyMeYrY97OchZ1jP4yIvtxGpFxLlpLawHc+CHMk8PRuxTWEhiU0SmEcM3qw8bxPMtbt2lq
nYxzyWWNuLlbXhuTbUoolLhbsHXmaR9HHVPSrmHscLZmlWAta8PZijzOS2WCIdfQK7iJztjBeIBo
HD1Fbh45RSIffC0NnigEnTX+VroRYOO4u/O+HUXB+JYpgfsW7nT5zsnnKqJxsL/0qtA/Id+2ea9c
qg7AjR929M+HTwIF6d2kILEygHse/gB3xLxPSTtruGGRb6kKcONgGPhL4u2LZRUtPhFoHKs68SFv
36MZiWCAL5gFDAYinl0oVVAMZ4UWKSRvsuVAKhDrFKgC0ZIfUIH9TgV4sMM3JrH68AnZZEFo+Sc9
W2TPyxaV17rQHnF6ztYEWy+bUyEkk7sKLk2d9xwTE69H1cMliEKXYB7mu/R+0m2RkmadzWw/c/0M
20R/OGEcl/W61lVIYldhEUz20j2NTSek5A7YbWjF4MF9UzMTK8Yz/K2PSIjlZz2JPYj4snQTKWJH
mj7H0YY1f7fjVj/ObQdKZPe/hI0cuVQ5qShAccPWKzJG9Tsw8ML0yo3+Yhw+XBo3s7hZ55/Q2s2F
pQg2c96G3OAttJXLpSqXdetbrBwobgvo06yASYfZFYG2k3zNbupqQ+1/S7fmBZMcTm+aWk/siFKL
oYm0ilgzQwUsdz/l/llHgTugiNDI4Xa8T2AJu1twG6CNA7Ug1JsQqbEfJgllH41xDWhQIdM6VPof
+0ikZU4SsZmdpNm1YQrR6g0lnnSIPqdBPk4zseZNph96OENEMm/oMp5vBMlnJUjISN2eTNS+MSQC
exMiRfCgnvVNiJ5thl6cIflfC9eCpz1NbyRKVnPLOHYxsvVxhRfqHTCP8NGO8FK5+dCRa4F2xTQO
r5Jnx3QZx5WgM2kgu7mvVIDOJqbtSczdlVIDeJ95OE1ecH62w24Vb3A0m/Me4haP9iLsHJGOy4d+
GHYWOWQLeX6GGtw3olhoRAVbAnpRWas1hY3jKNmQDFV7xymvKeYrAn/A4So0Nb6Gs6c1jIpjdJS4
lqxVgMskilbpkCLFTEYfp06xczFHBh1qwUw/aKcTxUpKBOPGn5o2oVGGdLSu0g31ODDADxt5nkPS
KhpPlKHSE1jzgjgJQ5YopT1xwsIB5YzBCsE5IjP9YKLWSTe8MbkQUY2y+Bz2ueMpwOmGTsdFu1zv
WwiDry7rIreXsBqVo9f9qAvyTZKZa+p92eTZJE+JfcocZBOBeEw24ws7KLQ5Gz4qNpE47ye2peSh
R5B7hvgJck/kxD46GOXg1AEg75bwohz5OyN+ShwshFVDv2AhMS/yggcrXtkD6GK3lcVM0WeCIwu3
IadFQ8rgDGhtXzaBSYnNunGJ7WzIz6cSWv1+mHO/LXdgu8sDPzFbLh7Hfe53yFjIo6TkhCf0MuHs
IlrzAIsOV1Z8FMvbuNNQBIgfYJAil1GO2dJeR8NBWKOgk1HUqVv883YluGDLX8sR2JNBlAZk7GFt
LxjqscmhsCYpTc5zvnLQezQfp/5rm8jzZY7YTErZ26C9zd6w06fIxeBr3+SFAbRFc1mfVAwu7/4Z
eOotj9+/W+cAI485r2t1Q4irPEAabsUD2SPSCK87iBUTnQELiAy9gT3aQZB5cMCckKc9iPkhudWA
dY0c7IBi/83uuwmhjUyhEzrVL7XiQAxZP0SsmKqCEXyeKqeMNz65ynbCFoYRRuiYhVxawiY8xeBS
A7wOqaJpQWs2APIHPWkCO41D+2StyaRpoaOsd54rFEfChZ2QqGGEsUmXlfxa+AMjDgLKpHnWspE0
J3tZoSVbh6JxJtuMC7FALpqQOYwwxpkXl4K8i5nja5bDTVs2NfPZA2GU+2M47HsOTEg2GqJrzjAc
HAoRLnjkwmCUXsr/QOZtv+gcbDjIrRaIrcl9Q7Gdc2CAchIKiQKOE5vOda1GMt25BivEPYJGCicp
R77kOdIT1uCVMzH6rA2oY0yYP2XY5/aJOYDlJ9p1YfrxgAc0F4bg+6muL0wZnLFXvrCYSrl+PMN/
EufddUx+kBPMgSe1sk6CvR9hyDUtuUwYYLBlkUeR2xvW0H7juEwF8tIOcLlWrLT5kk32rbDFF13Y
4kDKWMdZF09uTxOqY0iJ2Nw4QzOfkuiJoSqEpRZbjeN2fymiVPuC5c0HomO2UplW8qSBr9uW4nYd
a1Swv/JwA5gzLA84Z8MzFHNGRoVcd+1UyGIVLFHUVVC7QHdBAEZOCN0pliNX52eUq0BGwoEMB3nj
cut4L5mw/QjnOUmArLEhx2SlVkLHchxQQjH/lbNyIWTSIw6aKboLyzkUwMVzG055z5Gi3ZYeh9ie
Jqt5zzjeKeewAUqJVLPVeyj5GbvxazfZv6zYWzlmgmdEzCB3jIOQF4xEP3QsXHOC7Y8jAG5J9DfZ
uYX1LQcUeE56cSGwz2AOyAJNhOoTYkqRsqg2hDTjMM5cwxBVkyjSy26OMz8AyvWrXfj5azbK+a4D
5tZuBdwqc/dwNqsRZrOOGcZTileYdSi7qOu44Y0sSZiC2pF2tzLa/TKe21bl6FhdxH3+ccgHaB6n
tY9EyenMDni/rP3VAQdtKZu52lpWH1v68kRApFPQ847lruQ1I2CMJQw2EQNyULgPwBJwmcTB9Qfi
UcWfutMCgtAHnyOpyDvS+qraYHJnqxsbcDZHXBiH13HEhZufuU4xJeDNF0UQenraKe5W3fgWn9KD
XGkq5/n3pR0h2CmPb5HDbnIFJR9gP113hmZGaMmBpLKmrVbQTch9PcBcNbE5hYucwbyFqz8ZWhKF
amm+4kKe0nHAd5bTpuKgUPkBLB7GGb3F7nbHfd0PsZCn5cuhy1sm7fWMs5AbfB2jW8QJgJ+paHqh
AptWtiCCriskWbD60G5F1jSsYYcJrby7Lsv6nbor0tg8B9yegjf3uz7mjGBGcTnsjjyuuFNyFd9G
8LZd2tPxROqYxyjXjSfk+Z2RkX4vEeRFUZRcqvKaP/rt3Ph4m3KuycWVQrGR1aRIiiIcSC8fuIKi
JdCoaAMHuR1l7ESHgg2H8/Ta6sk3WXv3eduOXDnKjyR5r2AMwpdJlXhFo/uaV+kUE+inCMN9VsU6
2TdtirY6UAapX6ForB2hT3ACLL7PXLeVJ12YaxvmqF4zhxomNkRcRfW9+tP/fP/L69ev3v7w29++
//OnH//vt+EffvrpH4c3b4axvTV/Tfx24jC/e/eQlE0mhi0RrYruLhjS9ax3WwnUhfW+zAVmvZFu
PIXDDqhXj+JeyUNUxQDEgXI7/QJnv6i72Q7wPOKIaJxPASlUMdCHLQePRGEpBH59nEPbJaC50XrR
fXMKMxvjvWlApeQWWs/awl+Y/duvqI44rP+bs/0Zb1aB2LqcykGwaceqs/3SC+UcdHFrrbV2u43i
mhSUm4ZLyIqhAUwcN5l864khfqTF5ItKBw4pu46mTfJymOdARTsb015msZxpOMD1ycPZ+8X7dtzi
N4X4ocXSMeRArnHF69SRLTiw5OKk8TNQdrn12q8QJ+T6oDUiDm7fK9O8ASogqWqr01NAx7kty7ln
DeM5dmxZif512u8FyPU6XKL2DbpbXnFdvjNQMHQ/y/DGJR072oziyCy8HifE/t5URXesmSbWq/dy
bLTVP4CQbBODX7QBbx86mjC2YdqjN3Cy8LzPPFGI2W1tB0KYndmt+3+CG3q0jv4GMYSqH8jBkK9e
o8idZnnSXb+4+I5F0eRg+xk3wu+dq11KlvTbHreExjAcAu+ZhbZ208HTdpssvCamrUzNpo7vgII4
joejqg94bf0AFbndIffaxOr0pnqo4w1lLcChCEjqop9m2nmMcwq2AS4845TumWsDYyY78mvy1Orr
qFYUYFaGI3e8LxBeKgDPBVgrs8lq2rgzXKSA3ZLWcpf2Xj8CsePNHx0BX7nd2tFgv2ubEo58E4/7
zwWPW4+G+PG50yMeFxRHspyqPdMlS0ieqXNC+t8tSe0DyUAtZnWOauBcmX7lF9rSHqEhnsf3tVlD
kEYtzO0D2j7Q4asUb1n6tV9U1VdP1UHWSHzQ9Et6PFAPVkqj7cebJlm86djNqVKSmwy0sTSX32JN
qtDQyWY1ypCO1lUKf6O4ErwFqV9xJdayMNPLFNzDnUY9MgY6Fus9kE4F7Zp+sYXcdm1VfiRc5HwW
QQ5BU5Z7uZ9MN6L9QTdwKWdEuXUrziCvaSsvtdCxuCcsuwyDWs2H6QcfbdBNLlG/6lEHvBKxBycn
vI/w13KcrmOpDvm8iyuiQc3cdv9PYZRDqhGZvx1N7EJ4i6tEclaQeXsSS8SoX+DM5CNJzHhPfGYZ
ZXmkvrwSuRxulhu6whCCE+4/ldcGgObICeGaHQ/pA2UZobDJnae7vJn4lK3cdL6gkLuyhBIs+pEv
LWUljnEpKJRX2ZYl2VRuCi/Uzi3AAtBnj0wTqXjWu8RoP75GrDMPlNZru2Qx96/hG3LHT6zj5Xvr
tiO/bUXSfjUQoRPTUQtCvw7eNoPXls00J8Zw4gZnTH47cbG0RUoOKsiE7a/rqjIUyg4Z020sSJcr
qUQK1S7x3vcJAskDR+6yIj88lOTFUzrWheuHLX4lZUR38XI2MrzcL9TSdI1RUM6k4GxlnG2A32JU
fJmhFBxlSnSSGdIqGj/q6vVk2/GKsRh8RaNtIO9LG9Y7X0Nz8CKEDUIAdHdaUKt0SJFitikep06x
c7G2+eqm8eUMYf4hRkdpw/QBhS2cCiEZX1cGrHuLp1A8U7ANuBp4StA43CygnmNiapgSPPID8iZe
Kbw9itZNBqddKAW0vYUXh/gLTRBntUwu+BzNYNB/OHvTbThWmah10g1vLBZzMMHmx2rbFOULdLkm
53piTXhryWUyv11RBsC1LmSY+EKRy8LgKl7yIlf9oKADnMkZt693vJlPjgtCwgb7fzxJ681vWb+y
ClE/MdEfJl1wvzfSN8UXy5Gh4g43myXqYodFXq7vutyGzO1+l963LFQLUQWpLViCWXxtNcnL7IeF
2oIrBlGznrXV4RrfJXdw4CoXubfaMVXkqz/fxPnN8jrtN8VW5XfuHAh1hgC1/K5GiJRept1sBdfW
mCSOR4DJ0vLZvU8INSyclJnHqqOO0TeQCmfsurt0dE5A/zregAIXdinW4kyMzjZQVZjcQgzIPia5
rhlrFI8Sm3whsnqg4GdR5flSrWQ4UX5szXBF9Ml6qsBiq0ZyKNSUx8YPc4AdWxuZqzCzqKxmT7pK
lQ2KwwhYVOJiFROHLBJpWuOo2JNxVOmKqKIh7bMmFjhpPT7UBC9Ry8yaDFcCttH4DPwlw9o70zAj
j6C7+4u/LpK7vfjEpFyINOIsFylYBD5x9CZL/1nOROejL3KF5w0dHWtrNrS2N0wcNwi8dRvLNowu
Gusq1CooF3VIroLSgorekTUbum/dxqJ4rTXO6A3Fu/5hOWQ6DBCNY/Hzx9ux2TeMA85Vx/VYlHgk
Y00NJddtLFCyTpaSqe6nC4rZBM7shwOTuCCVxJxsFk15YAkDkB8scbB13OHlLHTOBrvBz1XTKG8d
NoJXN2/dhQ0LdGy9KosjGnmTkJqwwSyM4uDj9jBcyoHrbOBOuw1jvWojFxOdr8eCtllLfgMxHocR
tqKjx97qfAqzfWD0lk1WrQbqFBwfnJFCqANv5AaWC1s0zW4jRreawbdZC4Xa/QiGh8c922QumZhc
hps50EY+ikh6I85r3V0ohgdOojblU0hVrkVzY0Guj9FcHVA9qPGitzpugEbVtEMpQXJ4MWFeNlFG
+zSssm46GiC7+dHlbK7yo6O2vlDA8OhDa3BALNE5hg/kxVbVPqWQe6Bof8FpgyNsU2rFgbxzWr1g
3cYm14YMKTMZt4sIQWfiy3JxcG9hE26abiLd4uHALsEW4LAXwtmNHpHZoPeBP/aCCKQmB8c4rWy0
HHMRmDJxrKJgXWjZcz2NtCscg5dMksKygrsX6Y6buhhy2xjqlI5TJVd070GnDihm6NPKTXy5Q93T
9hD7zV19K7GfD73d6/z8wlYq/HyzxcFXn3o3K9aV43zADM7FOgRgnG+Wkxhn11rgQuUuA/QMsJUI
HYCPoA04VwsTGtlqm/eqxZfYIv0qh++x3XJNS8EotKGxeQRVFpRRsUo+Q5tAacC96nfmYC3+DojJ
whQ2e6+noKLX+XCb2WuVySIGyM60+a1usvmNZhWDK7becsom0onrnJCOUP0L/V8XmwD9t0GZovt3
aq22qey2Q3dh7ZnHqn7X7JMzzFU5LiQ3tfCGh7OIdmlP7X9L7gJLr1g5yqcdn98n2JgHFgpDlDtH
pR198UBbRY8rOD4DegvwGduSwNTKT56chcDwNtI+Bcfk0eQ2wfRYw4ktGrm1ugS4xsiss9DFpShs
8w+6Cl6B9mokUx2aFWYILQ64JhCxlPNVHbUf7BXUTPIdLT4kj+zopr3QxLdCNY5176I1gjcmD/3H
2AZc9bu0yaHzLTeNChXLNaTaI4oAW/G5yBXkYj7AXGXKtS9W/E2HS5M2aaLrPxcn2KbjmgiwbtQt
Pj3fziuuPUXAOYU6Z3GjS4i+hPR60zzlne14qLaZlkXjyDiQo2IHpBBOCZL0Qh9uxryvF9DMnq4N
npIHDkgxwEJ/W9+ythAxk4oPDvTYAeUkkijeBXjNYa9g40jnwjbw3sytEp+XT0UqCa95Pg7K3bud
UJ0m23IJiKZ58M0mbEdD8cCnoHUHXb9+JrLc9FlijL2zRSa33EeXY9P4U/DURjaRPN6zI54hJ0qh
MHSliKHPAhuRE59wFsVxXXteg4BcbaLAcqMoP20RpIBR06ZwxD07f4dku9a7Q40URFduP0IPAJtY
8iWH4Cjq7hnuB/Z95AFtcjpLTLkutyc5rTl5+SW7pdCvLtl17H3cujpnLd/LfVDJuaSzNw4cSnBE
cAHERjy228TIptzSO4BUij+FET4o95/fXX37ccnASo4J6fLCzCyUHRFAZ2JuOMHA2iad1hZEjuak
TUbbvBEY4b2jb5osbLtUSulo/YpDRA9kYMBQ8i8qZGzPXx/LtNgxBVeZZGkYc/3cU5mW6iEu02LX
lcbGokOjNMRKGuIqappo5LmDzgsePM6/xDENLFaIJNGYz+rz4uPTmjgVUgwxS7mc0iGJlQ9UAAYf
5zd04g2KbOOHpcfJmLhxWIn69Swr4wUjhqPW1XG6MXw3n1eGrPEZZDFh6mOJJBesDxXB1KMWj+Wm
WAE9UKKlBs9i8JoYrWmALOVxRHg7iqObcHgKNCB38s26oOp3mqUljrvEVqqcrhYza7hXkF6SgwCQ
XsKc0CyklJJl03Jg9QvBg72CRO8pAb3QHEGWTRM+2Qgq7tNkK06xkOrCs4XkvtjIhox84HlDczS6
rpD1LFd6q2hBlVPXJFdSoLwUK4fE6myS9brMTuiPYOmB8cpN7E+TQdeGAmoUtgXzK6/jpJrSR9tO
HDMXgvCOfMh0pTywXB6Rc8CdRToGfgr70vKgpqOsicQ3ZbQNoMBBs+8qvqjcnE3S3tQGFIa9U6LF
MU5sZ8f4lnbRxQ38w8Mfnmz//weVTj9ZCmVuZHN0cmVhbQplbmRvYmoKMTIgMCBvYmoKPDwvQ0Eg
MQovY2EgMQovTEMgMAovTEogMAovTFcgMQovTUwgNAovU0EgdHJ1ZQovQk0gL05vcm1hbD4+CmVu
ZG9iagoxMyAwIG9iago8PC9DQSAxCi9jYSAxCi9MQyAwCi9MSiAwCi9MVyAyLjUKL01MIDQKL1NB
IHRydWUKL0JNIC9Ob3JtYWw+PgplbmRvYmoKMTQgMCBvYmoKPDwvVHlwZSAvWE9iamVjdAovU3Vi
dHlwZSAvSW1hZ2UKL1dpZHRoIDQ4MAovSGVpZ2h0IDI2NwovQ29sb3JTcGFjZSBbL0lDQ0Jhc2Vk
IDcgMCBSXQovQml0c1BlckNvbXBvbmVudCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFu
c2Zvcm0gMAovTGVuZ3RoIDM4NjQwPj4gc3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAF
AwQEBAMFBAQEBQUFBgcMCAcHBwcPCwsJDBEPEhIRDxERExYcFxMUGhURERghGBodHR8fHxMXIiQi
HiQcHh8e/9sAQwEFBQUHBgcOCAgOHhQRFB4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4e/8AAEQgBCwHgAwEiAAIRAQMRAf/EAB0AAAAGAwEAAAAAAAAAAAAA
AAECAwQGBwAFCAn/xABiEAABAgQEAwUEBQYIBQ8KBwABAgMABAURBhIhMQcTQRQiMlFhCBVCcRYj
M4GRFyRSYqHSJTRDcpWxwdEYNZKiwiY2N0VTVWN1goWys9Ph8ERWZXSDk6Ok4vEnZHOElLTD/8QA
GQEAAwEBAQAAAAAAAAAAAAAAAAECAwQF/8QANxEAAgEDAgMFBgUEAwEBAAAAAAECAxESITEEE1EU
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
cGUgL1hPYmplY3QKL1N1YnR5cGUgL0ltYWdlCi9XaWR0aCA0ODAKL0hlaWdodCAyNjgKL0NvbG9y
U3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0KL0JpdHNQZXJDb21wb25lbnQgOAovRmlsdGVyIC9EQ1RE
ZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAKL0xlbmd0aCA0MDI0Mz4+IHN0cmVhbQr/2P/gABBKRklG
AAEBAAABAAEAAP/bAEMABQMEBAQDBQQEBAUFBQYHDAgHBwcHDwsLCQwRDxISEQ8RERMWHBcTFBoV
EREYIRgaHR0fHx8TFyIkIh4kHB4fHv/bAEMBBQUFBwYHDggIDh4UERQeHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHv/AABEIAQwB4AMBIgACEQEDEQH/xAAd
AAAABgMBAAAAAAAAAAAAAAABAgMFBgcABAgJ/8QAYRAAAQIEBAMFAwYHCQkLDQEAAQIDAAQFEQYS
ITEHE0EUIjJRYRVCcQgWI1KBkRckM6HB0dIlJjRDU2JyorE1NkSCkpSzwvAnN0ZldYSFk5Xh8RhF
VVZjZHN0g6OksrTD/8QAGgEAAwEBAQEAAAAAAAAAAAAAAAECAwQFBv/EADcRAAIBAgQDBgQFAwUB
AAAAAAABAgMREiExUQQTQRQyUmGRoQUiceEVI4HB8DNTsSRCYoLRNP/aAAwDAQACEQMRAD8A5Mw3
RJ2vVOVpdLljMzswoJbbSm9yepPQDqYv/CfyZWJlk+38Tct9Fg63IS4WhB6pzrtcj0EI/Jew6EUL
2w2pTc9WJn2cy8ndhpKc7ih62Sr7hHTks03LsNsMDK20gIQL7ACwhOVskWo5XKSb+TBgcDvVytqJ
/mtD9EGPyYME2sK3WR8UNfsxd4UQOkGSVZiCNPjEubKsUSr5LmEVaJxFV0j/AOE1/baElfJYwye6
jFNUH9KWaP6IvsA5iq5O2hPlCiTbreDGwsc9n5K1B1/fZP8Ap+Ktwl/5KtKN8uL5i585JH646KCj
fzMCL9YWKQrHOJ+SnKX/AL8Dltb+BJveE3PkqtHRvF7d/wCdJCOk8w6dNIFJ1JtDxsMJzOr5KqlC
6MWyuux7JpCS/kqzlzlxXIHy/Flfqjp1ACEhKRYenSBGhgxsMKOVp35KtfS3eRxNRHFDo+y4kH7Q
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
1/1qv1wYAxHril2VI7syyr4KvB8zJ2dR8Y8jUVWqIN0VKcSfR9Q/TCqa7W0+Gs1EfCZX+uHhFiPW
2zZGi0DTzhNYR0Uk/CPJoYkxENq9VR/zxz9cGGKMTDbEVXHwnXP1wYQxHq66E23H3xpu5QdCmPLE
YsxUNsTVr/Pnf2oEYuxWNsT1sf8AP3f2oWEMR6gvEZjY2+ENlTm0yjJc5Lrh6JAsPtUdAPUx5pfP
DF3/AK01z/tB39qEJ3EuIp5gsTtfqs00rdD044tJ+wmDAGI6n+Udxjp0vQZzCuHKjK1CpVFlTE49
KPBxmSZOi0BWy1qGZJtsNdNBHJk9YZAPXaEM67Wzqt8YBSlK8SifiYqKSQm7n//ZCmVuZHN0cmVh
bQplbmRvYmoKMTYgMCBvYmoKPDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRo
IDQ4MAovSGVpZ2h0IDI3MAovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNv
bXBvbmVudCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDM5
MjgzPj4gc3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMFBAQEBQUFBgcMCAcH
BwcPCwsJDBEPEhIRDxERExYcFxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e/9sAQwEFBQUHBgcO
CAgOHhQRFB4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
/8AAEQgBDgHgAwEiAAIRAQMRAf/EAB0AAAEDBQEAAAAAAAAAAAAAAAYCAwcAAQQFCAn/xABdEAAB
AgQEAwUDCAUHBQwJBQEBAgMABAURBhIhMQcTQRQiMlFhFXGBCBYjM0JSkdEXJJKhsTRDYnKCwdIl
c5OiwhgmNkRTVGNllaPw8TVVdIOEhbKz4UVHVld1lP/EABkBAAMBAQEAAAAAAAAAAAAAAAABAgME
Bf/EADQRAAIBAwIDBQYHAAMBAAAAAAABAgMREiExBEFRExRSkaEFIiMyYXEVM0KBscHwQ2LR4f/a
AAwDAQACEQMRAD8A46ZZStsKVYXO5NolHBPAnGuKJFufRKyVKlngCyqovKbW4PNKEgkj4Qj5O+Gp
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
OwOYBu7uJ4ChMWvooCY+lGZT6K31dhmQhwlAQwi+0/xgN9NKjV3kMhdoP5lCIWshWrY5KHCKlxYO
mfMsqh/o7NXXI6dV1g7ELNw2Alq79q4taWCPtHqqLkLlDtJoSQRpcqIOJKBL3efWeje3hudrwrRc
zpVeqeD5sJT5MjDxSqs5gjW7TOpVHobneUUh2m0aw+qLC5hcdFHs4cS2S9uonyWDdaErmbgylWlM
DJdQrtWY2NmVxjjw5XZs05hruPCkMR0XhsI+aIn54iPec/KeaOUqj6yIYkkeqY8V4TQ0ahvhIBQR
7ud+kIvwAugsAKrYzf1sVEyOZ3uODZKee/TxcxRdCUOsruj5Iq7CXSkcqV1HH8MwWFb0oSBwP0fR
bT7SBOMcFHA7Sx9wXOgT52BfCVmcg9jC3nXInGdRUZv2YBFoGEUmLUnUkk6hiEEZyEKtVKfMuSM2
aZfpkxNul/Bqms4Pxw2PAOXpEdB284xsenqYXNwa8JlA5p0hDArOgPSEJ8Av3Z1JJjpQdxPf8izK
5DJfpLLVMo/qMGmDc3MQ3+Bjtf2YbTmS7nfZKyefFHFMxZU33e/y1LMW8sw4oQYI4UbPxEJy2ULq
vCJx5sR7m0ebbu4tKdVKfyTIzGr1ct/w3M4f6NnynHY2XQ7SkmwjCcTdEmfFejO8GR5e74fvVqy0
/QplbmRzdHJlYW0KZW5kb2JqCjIgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1By
b2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwv
RzMgMyAwIFI+PgovWE9iamVjdCA8PC9YNiA2IDAgUj4+Ci9Gb250IDw8L0Y0IDQgMCBSCi9GNSA1
IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5OF0KL0NvbnRlbnRzIDgg
MCBSCi9TdHJ1Y3RQYXJlbnRzIDAKL1RhYnMgL1MKL1BhcmVudCAyMiAwIFI+PgplbmRvYmoKOSAw
IG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1h
Z2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+Ci9Gb250IDw8L0Y0
IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5OF0K
L0NvbnRlbnRzIDEwIDAgUgovU3RydWN0UGFyZW50cyAxCi9UYWJzIC9TCi9QYXJlbnQgMjIgMCBS
Pj4KZW5kb2JqCjExIDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsv
UERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBS
Ci9HMTIgMTIgMCBSCi9HMTMgMTMgMCBSPj4KL1hPYmplY3QgPDwvWDE0IDE0IDAgUgovWDE1IDE1
IDAgUgovWDE2IDE2IDAgUj4+Ci9Gb250IDw8L0Y0IDQgMCBSCi9GNSA1IDAgUj4+Pj4KL01lZGlh
Qm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5OF0KL0NvbnRlbnRzIDE3IDAgUgovU3RydWN0UGFy
ZW50cyAyCi9UYWJzIC9TCi9QYXJlbnQgMjIgMCBSPj4KZW5kb2JqCjE4IDAgb2JqCjw8L1R5cGUg
L1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAv
SW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUg
MCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTkg
MCBSCi9TdHJ1Y3RQYXJlbnRzIDMKL1RhYnMgL1MKL1BhcmVudCAyMiAwIFI+PgplbmRvYmoKMjAg
MCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0lt
YWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFI+PgovRm9udCA8PC9G
NSA1IDAgUj4+Pj4KL01lZGlhQm94IFswIDAgNTk0Ljk1OTk2IDg0MS45MTk5OF0KL0NvbnRlbnRz
IDIxIDAgUgovU3RydWN0UGFyZW50cyA0Ci9UYWJzIC9TCi9QYXJlbnQgMjIgMCBSPj4KZW5kb2Jq
CjIyIDAgb2JqCjw8L1R5cGUgL1BhZ2VzCi9Db3VudCA1Ci9LaWRzIFsyIDAgUiA5IDAgUiAxMSAw
IFIgMTggMCBSIDIwIDAgUl0+PgplbmRvYmoKMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI1IDAgUgovUGcgMiAwIFIKL0sgNz4+CmVuZG9iagoyNSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMQovUCAyNCAwIFIKL0sgMjYgMCBSPj4KZW5kb2JqCjI4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNyAwIFIKL1BnIDIg
MCBSCi9LIDg+PgplbmRvYmoKMjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI0IDAgUgovSyAyOCAwIFI+PgplbmRvYmoKMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5IDAgUgovUGcgMiAwIFIKL0sgOT4+CmVuZG9iagoyOSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0IDAgUgovSyAzMCAwIFI+PgplbmRv
YmoKMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMyIDAgUgovUGcgMiAw
IFIKL0sgMTA+PgplbmRvYmoKMzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMTE+PgplbmRvYmoKMzUgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyIDAgUgovUGcgMiAwIFIKL0sgMTI+PgplbmRv
YmoKMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMzEgMCBSCi9LIFszMyAw
IFIgMzQgMCBSIDM1IDAgUl0+PgplbmRvYmoKMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTGJsCi9QIDM2IDAgUgovUGcgMiAwIFIKL0sgMTM+PgplbmRvYmoKMzggMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2IDAgUgovUGcgMiAwIFIKL0sgMTQ+Pgpl
bmRvYmoKMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2IDAg
UgovUGcgMiAwIFIKL0sgMTU+PgplbmRvYmoKNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDM2IDAgUgovUGcgMiAwIFIKL0sgMTY+PgplbmRvYmoKNDEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2IDAgUgovUGcgMiAwIFIKL0sg
MTc+PgplbmRvYmoKNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDM2IDAgUgovUGcgMiAwIFIKL0sgMTg+PgplbmRvYmoKNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2IDAgUgovUGcgMiAwIFIKL0sgMTk+PgplbmRvYmoKMzYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMzEgMCBSCi9LIFszNyAwIFIgMzgg
MCBSIDM5IDAgUiA0MCAwIFIgNDEgMCBSIDQyIDAgUiA0MyAwIFJdPj4KZW5kb2JqCjMxIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1AgMjQgMCBSCi9LIFszMiAwIFIgMzYgMCBSXQov
QSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iago0NSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDQgMCBSCi9QZyAyIDAgUgovSyAy
MD4+CmVuZG9iago0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NDQgMCBSCi9QZyAyIDAgUgovSyAyMT4+CmVuZG9iago0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9QCi9QIDI0IDAgUgovSyBbNDUgMCBSIDQ2IDAgUl0+PgplbmRvYmoKNDggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ3IDAgUgovUGcgMiAwIFIKL0sg
MjI+PgplbmRvYmoKNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIK
L0sgNDggMCBSPj4KZW5kb2JqCjQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3Vy
ZQovQWx0IChSaWNvY2hlVDNLIHBlZGFsKQovUCAyNCAwIFIKL1BnIDIgMCBSCi9LIDIzPj4KZW5k
b2JqCjUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MCAwIFIK
L1BnIDIgMCBSCi9LIDI0Pj4KZW5kb2JqCjUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0gyCi9QIDI0IDAgUgovUGcgMiAwIFIKL0sgWzAgNTEgMCBSXT4+CmVuZG9iago1NSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTQgMCBSCi9QZyAyIDAgUgovSyAy
NT4+CmVuZG9iago1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA1MyAwIFIK
L1BnIDIgMCBSCi9LIFsxIDU1IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChu
b2RlMDAwMDAwNDIpPj4KZW5kb2JqCjU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA1NiAwIFIKL1BnIDIgMCBSCi9LIDI2Pj4KZW5kb2JqCjU2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDUzIDAgUgovUGcgMiAwIFIKL0sgWzIgNTcgMCBSXQov
QSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDA0NCk+PgplbmRvYmoKNTkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU4IDAgUgovUGcgMiAw
IFIKL0sgMjc+PgplbmRvYmoKNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1Ag
NTMgMCBSCi9QZyAyIDAgUgovSyBbMyA1OSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0Nv
bHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Ci9JRCAobm9kZTAwMDAwMDQ2KT4+CmVuZG9iago1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCA1MiAwIFIKL0sgWzU0IDAgUiA1NiAwIFIgNTggMCBSXT4+CmVuZG9iago2MiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjEgMCBSCi9QZyAyIDAg
UgovSyAyOD4+CmVuZG9iago2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2
MCAwIFIKL1BnIDIgMCBSCi9LIFs0IDYyIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMz4+XT4+CmVuZG9iago2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgov
UCA1MiAwIFIKL0sgNjEgMCBSPj4KZW5kb2JqCjY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA2NCAwIFIKL1BnIDIgMCBSCi9LIDI5Pj4KZW5kb2JqCjY0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDYzIDAgUgovSyA2NSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2NyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjYgMCBSCi9QZyAyIDAgUgovSyAzMD4+CmVuZG9i
ago2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MyAwIFIKL0sgNjcgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjkgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY4IDAgUgovUGcgMiAwIFIKL0sg
MzE+PgplbmRvYmoKNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjMgMCBS
Ci9LIDY5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbNjQgMCBS
IDY2IDAgUiA2OCAwIFJdPj4KZW5kb2JqCjcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA3MSAwIFIKL1BnIDIgMCBSCi9LIDMyPj4KZW5kb2JqCjcxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDcwIDAgUgovSyA3MiAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago3NCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzMgMCBSCi9QZyAyIDAgUgovSyAzMz4+CmVuZG9iago3
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3MCAwIFIKL0sgNzQgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDc1IDAgUgovUGcgMiAwIFIKL0sgMzQ+
PgplbmRvYmoKNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzAgMCBSCi9L
IDc2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjcw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbNzEgMCBSIDcz
IDAgUiA3NSAwIFJdPj4KZW5kb2JqCjc5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA3OCAwIFIKL1BnIDIgMCBSCi9LIDM1Pj4KZW5kb2JqCjc4IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDc3IDAgUgovSyA3OSAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODAgMCBSCi9QZyAyIDAgUgovSyAzNj4+CmVuZG9iago4MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NyAwIFIKL0sgODEgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDgyIDAgUgovUGcgMiAwIFIKL0sgMzc+Pgpl
bmRvYmoKODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzcgMCBSCi9LIDgz
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjc3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbNzggMCBSIDgwIDAg
UiA4MiAwIFJdPj4KZW5kb2JqCjg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA4NSAwIFIKL1BnIDIgMCBSCi9LIDM4Pj4KZW5kb2JqCjg1IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDg0IDAgUgovUGcgMiAwIFIKL0sgWzUgODYgMCBSXQovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjg0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyA4NSAwIFI+PgplbmRvYmoKODkgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg4IDAgUgovUGcgOSAwIFIK
L0sgND4+CmVuZG9iago4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA4NyAw
IFIKL0sgODkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDkwIDAgUgov
UGcgOSAwIFIKL0sgNT4+CmVuZG9iago5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA4NyAwIFIKL0sgOTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKOTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDkyIDAgUgovUGcgOSAwIFIKL0sgNj4+CmVuZG9iago5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA4NyAwIFIKL0sgOTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIK
L1AgNTIgMCBSCi9LIFs4OCAwIFIgOTAgMCBSIDkyIDAgUl0+PgplbmRvYmoKOTYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk1IDAgUgovUGcgOSAwIFIKL0sgNz4+
CmVuZG9iago5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5NCAwIFIKL0sg
OTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTgg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk3IDAgUgovUGcgOSAw
IFIKL0sgOD4+CmVuZG9iago5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5
NCAwIFIKL0sgOTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMTAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA5OSAw
IFIKL1BnIDkgMCBSCi9LIDk+PgplbmRvYmoKOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgOTQgMCBSCi9LIDEwMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1
MiAwIFIKL0sgWzk1IDAgUiA5NyAwIFIgOTkgMCBSXT4+CmVuZG9iagoxMDMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwMiAwIFIKL1BnIDkgMCBSCi9LIDEwPj4K
ZW5kb2JqCjEwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMDEgMCBSCi9L
IDEwMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagox
MDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwNCAwIFIKL1Bn
IDkgMCBSCi9LIDExPj4KZW5kb2JqCjEwNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxMDEgMCBSCi9LIDEwNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoxMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDEwNiAwIFIKL1BnIDkgMCBSCi9LIDEyPj4KZW5kb2JqCjEwNiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAxMDEgMCBSCi9LIDEwNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgNTIgMCBSCi9LIFsxMDIgMCBSIDEwNCAwIFIgMTA2IDAgUl0+PgplbmRvYmoK
MTEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDkgMCBSCi9Q
ZyA5IDAgUgovSyAxMz4+CmVuZG9iagoxMDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMTA4IDAgUgovUGcgOSAwIFIKL0sgWzAgMTEwIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iagoxMDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgNTIgMCBSCi9LIDEwOSAwIFI+PgplbmRvYmoKMTEzIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTIgMCBSCi9QZyA5IDAgUgovSyAxND4+CmVu
ZG9iagoxMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTExIDAgUgovSyAx
MTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTE1
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTQgMCBSCi9QZyA5
IDAgUgovSyAxNT4+CmVuZG9iagoxMTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMTExIDAgUgovSyAxMTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMTE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxMTYgMCBSCi9QZyA5IDAgUgovSyAxNj4+CmVuZG9iagoxMTggMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExNiAwIFIKL1BnIDkgMCBSCi9LIDE3Pj4KZW5kb2Jq
CjExOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE2IDAgUgov
UGcgOSAwIFIKL0sgMTg+PgplbmRvYmoKMTIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMTYgMCBSCi9QZyA5IDAgUgovSyAxOT4+CmVuZG9iagoxMTYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTExIDAgUgovSyBbMTE3IDAgUiAxMTggMCBS
IDExOSAwIFIgMTIwIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoxMTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9L
IFsxMTIgMCBSIDExNCAwIFIgMTE2IDAgUl0+PgplbmRvYmoKMTIzIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjIgMCBSCi9QZyA5IDAgUgovSyAyMD4+CmVuZG9i
agoxMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTIxIDAgUgovSyAxMjMg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjQgMCBSCi9QZyA5IDAg
UgovSyAyMT4+CmVuZG9iagoxMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MTIxIDAgUgovSyAxMjUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
MjYgMCBSCi9QZyA5IDAgUgovSyAyMj4+CmVuZG9iagoxMjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTIxIDAgUgovSyAxMjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RSCi9QIDUyIDAgUgovSyBbMTIyIDAgUiAxMjQgMCBSIDEyNiAwIFJdPj4KZW5kb2JqCjEzMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI5IDAgUgovUGcgOSAw
IFIKL0sgMjM+PgplbmRvYmoKMTI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDEyOCAwIFIKL0sgMTMwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
NDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjEzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTMxIDAgUgovUGcgOSAwIFIKL0sgMjQ+PgplbmRvYmoKMTMxIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDEyOCAwIFIKL0sgMTMyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTMzIDAgUgovUGcgOSAwIFIKL0sgMjU+PgplbmRvYmoKMTMzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyOCAwIFIKL0sgMTM0IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyOCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIKL0sgWzEyOSAwIFIgMTMxIDAgUiAxMzMgMCBS
XT4+CmVuZG9iagoxMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDEzNiAwIFIKL1BnIDkgMCBSCi9LIDI2Pj4KZW5kb2JqCjEzNiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAxMzUgMCBSCi9LIDEzNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDEzOCAwIFIKL1BnIDkgMCBSCi9LIDI3Pj4KZW5kb2JqCjEzOCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMzUgMCBSCi9LIDEzOSAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxNDEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0MCAwIFIKL1BnIDkgMCBSCi9LIDI4Pj4K
ZW5kb2JqCjE0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMzUgMCBSCi9L
IDE0MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagox
MzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIFsxMzYgMCBS
IDEzOCAwIFIgMTQwIDAgUl0+PgplbmRvYmoKMTQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxNDMgMCBSCi9QZyA5IDAgUgovSyAyOT4+CmVuZG9iagoxNDMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTQyIDAgUgovSyAxNDQgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTQ2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDUgMCBSCi9QZyA5IDAgUgovSyAzMD4+
CmVuZG9iagoxNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTQyIDAgUgov
SyAxNDYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MTQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDcgMCBSCi9Q
ZyA5IDAgUgovSyAzMT4+CmVuZG9iagoxNDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMTQyIDAgUgovSyAxNDggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMTQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUy
IDAgUgovSyBbMTQzIDAgUiAxNDUgMCBSIDE0NyAwIFJdPj4KZW5kb2JqCjE1MSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTUwIDAgUgovUGcgOSAwIFIKL0sgMzI+
PgplbmRvYmoKMTUwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE0OSAwIFIK
L1BnIDkgMCBSCi9LIFsxIDE1MSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDM+Pl0+PgplbmRvYmoKMTQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUy
IDAgUgovSyAxNTAgMCBSPj4KZW5kb2JqCjE1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTUzIDAgUgovUGcgOSAwIFIKL0sgMzM+PgplbmRvYmoKMTUzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE1MiAwIFIKL0sgMTU0IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE1NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU1IDAgUgovUGcgOSAwIFIKL0sgMzQ+Pgpl
bmRvYmoKMTU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE1MiAwIFIKL0sg
MTU2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE1
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU3IDAgUgovUGcg
OSAwIFIKL0sgMzU+PgplbmRvYmoKMTU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDE1MiAwIFIKL0sgMTU4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjE1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAw
IFIKL0sgWzE1MyAwIFIgMTU1IDAgUiAxNTcgMCBSXT4+CmVuZG9iago1MiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQovUCAyNCAwIFIKL1BnIDIgMCBSCi9LIFs1MyAwIFIgNjAg
MCBSIDYzIDAgUiA3MCAwIFIgNzcgMCBSIDg0IDAgUiA2IDg3IDAgUiA5NCAwIFIgMTAxIDAgUiAx
MDggMCBSIDExMSAwIFIgMTIxIDAgUiAxMjggMCBSIDEzNSAwIFIgMTQyIDAgUiAxNDkgMCBSIDw8
L1R5cGUgL01DUgovUGcgOSAwIFIKL01DSUQgMj4+IDE1MiAwIFJdPj4KZW5kb2JqCjE2MCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU5IDAgUgovUGcgOSAwIFIK
L0sgMzY+PgplbmRvYmoKMTYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxNTkgMCBSCi9QZyA5IDAgUgovSyAzNz4+CmVuZG9iagoxNjIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1OSAwIFIKL1BnIDkgMCBSCi9LIDM4Pj4KZW5k
b2JqCjE2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU5IDAg
UgovUGcgOSAwIFIKL0sgMzk+PgplbmRvYmoKMTY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxNTkgMCBSCi9QZyA5IDAgUgovSyA0MD4+CmVuZG9iagoxNjUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1OSAwIFIKL1BnIDkgMCBS
Ci9LIDQxPj4KZW5kb2JqCjE1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0
IDAgUgovSyBbMTYwIDAgUiAxNjEgMCBSIDE2MiAwIFIgMTYzIDAgUiAxNjQgMCBSIDE2NSAwIFJd
Pj4KZW5kb2JqCjE2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTY2IDAgUgovUGcgOSAwIFIKL0sgNDI+PgplbmRvYmoKMTY2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0gyCi9QIDI0IDAgUgovUGcgOSAwIFIKL0sgWzMgMTY3IDAgUl0+PgplbmRvYmoK
MTY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNjggMCBSCi9Q
ZyA5IDAgUgovSyA0Mz4+CmVuZG9iagoxNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
UAovUCAyNCAwIFIKL0sgMTY5IDAgUj4+CmVuZG9iagoxNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3MCAwIFIKL1BnIDExIDAgUgovSyAyPj4KZW5kb2JqCjE3
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9LIDE3
MSAwIFI+PgplbmRvYmoKMTcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyNCAwIFIKL1BnIDExIDAgUgovSyAzPj4KZW5kb2JqCjE3MyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9QZyAxMSAwIFIKL0sgND4+CmVuZG9i
agoxNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE3NCAwIFIK
L1BnIDExIDAgUgovSyA1Pj4KZW5kb2JqCjE3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9LIDE3NSAwIFI+PgplbmRvYmoKMTc2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAgUgovSyA2Pj4K
ZW5kb2JqCjE3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQg
MCBSCi9QZyAxMSAwIFIKL0sgNz4+CmVuZG9iagoxNzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDE3OCAwIFIKL1BnIDExIDAgUgovSyA4Pj4KZW5kb2JqCjE3OCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9LIDE3OSAw
IFI+PgplbmRvYmoKMTgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNCAwIFIKL1BnIDExIDAgUgovSyA5Pj4KZW5kb2JqCjE4MSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9QZyAxMSAwIFIKL0sgMTA+PgplbmRvYmoK
MTgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODIgMCBSCi9Q
ZyAxMSAwIFIKL0sgMTE+PgplbmRvYmoKMTgyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyNCAwIFIKL0sgMTgzIDAgUj4+CmVuZG9iagoxODQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIDEyPj4K
ZW5kb2JqCjE4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQg
MCBSCi9QZyAxMSAwIFIKL0sgMTM+PgplbmRvYmoKMTg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxODYgMCBSCi9QZyAxMSAwIFIKL0sgMTQ+PgplbmRvYmoKMTg2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL0sgMTg3
IDAgUj4+CmVuZG9iagoxODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIDE1Pj4KZW5kb2JqCjE4OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9QZyAxMSAwIFIKL0sgMTY+PgplbmRv
YmoKMTkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxOTEgMCBSCi9QZyAx
MSAwIFIKL0sgMTc+PgplbmRvYmoKMTkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxOTEgMCBSCi9QZyAxMSAwIFIKL0sgMTg+PgplbmRvYmoKMTk0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTEgMCBSCi9QZyAxMSAwIFIKL0sg
MTk+PgplbmRvYmoKMTkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE5MCAw
IFIKL0sgWzE5MiAwIFIgMTkzIDAgUiAxOTQgMCBSXT4+CmVuZG9iagoxOTYgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE5NSAwIFIKL1BnIDExIDAgUgovSyAyMD4+CmVuZG9i
agoxOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5NSAwIFIK
L1BnIDExIDAgUgovSyAyMT4+CmVuZG9iagoxOTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDE5NSAwIFIKL1BnIDExIDAgUgovSyAyMj4+CmVuZG9iagoxOTUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTkwIDAgUgovSyBbMTk2IDAgUiAxOTcg
MCBSIDE5OCAwIFJdPj4KZW5kb2JqCjIwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9M
YmwKL1AgMTk5IDAgUgovUGcgMTEgMCBSCi9LIDIzPj4KZW5kb2JqCjIwMSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTk5IDAgUgovUGcgMTEgMCBSCi9LIDI0Pj4K
ZW5kb2JqCjIwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTk5
IDAgUgovUGcgMTEgMCBSCi9LIDI1Pj4KZW5kb2JqCjE5OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MSQovUCAxOTAgMCBSCi9LIFsyMDAgMCBSIDIwMSAwIFIgMjAyIDAgUl0+PgplbmRv
YmoKMjA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMDMgMCBSCi9QZyAx
MSAwIFIKL0sgMjY+PgplbmRvYmoKMjA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyMDMgMCBSCi9QZyAxMSAwIFIKL0sgMjc+PgplbmRvYmoKMjA2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDMgMCBSCi9QZyAxMSAwIFIKL0sg
Mjg+PgplbmRvYmoKMjAzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE5MCAw
IFIKL0sgWzIwNCAwIFIgMjA1IDAgUiAyMDYgMCBSXT4+CmVuZG9iagoxOTAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTAovUCAyNCAwIFIKL0sgWzE5MSAwIFIgMTk1IDAgUiAxOTkgMCBS
IDIwMyAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2Jq
CjIwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjA3IDAgUgov
UGcgMTEgMCBSCi9LIDI5Pj4KZW5kb2JqCjIwNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9IMgovUCAyNCAwIFIKL1BnIDExIDAgUgovSyBbMCAyMDggMCBSXT4+CmVuZG9iagoyMTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDIxMCAwIFIKL1BnIDExIDAgUgovSyAz
MD4+CmVuZG9iagoyMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIxMCAwIFIKL1BnIDExIDAgUgovSyAzMT4+CmVuZG9iagoyMTMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxMCAwIFIKL1BnIDExIDAgUgovSyAzMj4+CmVuZG9i
agoyMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjA5IDAgUgovSyBbMjEx
IDAgUiAyMTIgMCBSIDIxMyAwIFJdPj4KZW5kb2JqCjIxNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MYmwKL1AgMjE0IDAgUgovUGcgMTEgMCBSCi9LIDMzPj4KZW5kb2JqCjIxNiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjE0IDAgUgovUGcgMTEgMCBS
Ci9LIDM0Pj4KZW5kb2JqCjIxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjE0IDAgUgovUGcgMTEgMCBSCi9LIDM1Pj4KZW5kb2JqCjIxNCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyMDkgMCBSCi9LIFsyMTUgMCBSIDIxNiAwIFIgMjE3IDAg
Ul0+PgplbmRvYmoKMjE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMTgg
MCBSCi9QZyAxMSAwIFIKL0sgMzY+PgplbmRvYmoKMjIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyMTggMCBSCi9QZyAxMSAwIFIKL0sgMzc+PgplbmRvYmoKMjIx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTggMCBSCi9QZyAx
MSAwIFIKL0sgMzg+PgplbmRvYmoKMjE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJ
Ci9QIDIwOSAwIFIKL0sgWzIxOSAwIFIgMjIwIDAgUiAyMjEgMCBSXT4+CmVuZG9iagoyMjMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDIyMiAwIFIKL1BnIDExIDAgUgovSyAz
OT4+CmVuZG9iagoyMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIyMiAwIFIKL1BnIDExIDAgUgovSyA0MD4+CmVuZG9iagoyMjUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyMiAwIFIKL1BnIDExIDAgUgovSyA0MT4+CmVuZG9i
agoyMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjA5IDAgUgovSyBbMjIz
IDAgUiAyMjQgMCBSIDIyNSAwIFJdPj4KZW5kb2JqCjIyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9MYmwKL1AgMjI2IDAgUgovUGcgMTEgMCBSCi9LIDQyPj4KZW5kb2JqCjIyOCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjI2IDAgUgovUGcgMTEgMCBS
Ci9LIDQzPj4KZW5kb2JqCjIyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjI2IDAgUgovUGcgMTEgMCBSCi9LIDQ0Pj4KZW5kb2JqCjIyNiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAyMDkgMCBSCi9LIFsyMjcgMCBSIDIyOCAwIFIgMjI5IDAg
Ul0+PgplbmRvYmoKMjA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1AgMjQgMCBS
Ci9LIFsyMTAgMCBSIDIxNCAwIFIgMjE4IDAgUiAyMjIgMCBSIDIyNiAwIFJdCi9BIFs8PC9PIC9M
aXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5kb2JqCjIzMSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjMwIDAgUgovUGcgMTEgMCBSCi9LIDQ1Pj4KZW5k
b2JqCjIzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyNCAwIFIKL1BnIDEx
IDAgUgovSyBbMSAyMzEgMCBSXT4+CmVuZG9iagoyMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDIzMiAwIFIKL1BnIDExIDAgUgovSyA0Nj4+CmVuZG9iagoyMzIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgMjMzIDAgUj4+CmVu
ZG9iagoyMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIzNCAwIFIK
L1BnIDExIDAgUgovSyA0Nz4+CmVuZG9iagoyMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDIzNiAwIFIKL1BnIDExIDAgUgovSyA0OD4+CmVuZG9iagoyMzggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzNiAwIFIKL1BnIDExIDAg
UgovSyA0OT4+CmVuZG9iagoyMzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlv
bgovUCAyMzQgMCBSCi9LIFsyMzcgMCBSIDIzOCAwIFJdPj4KZW5kb2JqCjIzNCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjQgMCBSCi9LIFsyMzUgMCBSIDIzNiAwIFJd
Pj4KZW5kb2JqCjI0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjM5
IDAgUgovUGcgMTEgMCBSCi9LIDUwPj4KZW5kb2JqCjI0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQxIDAgUgovUGcgMTEgMCBSCi9LIDUxPj4KZW5kb2JqCjI0
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQxIDAgUgovUGcg
MTEgMCBSCi9LIDUyPj4KZW5kb2JqCjI0MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9D
YXB0aW9uCi9QIDIzOSAwIFIKL0sgWzI0MiAwIFIgMjQzIDAgUl0+PgplbmRvYmoKMjM5IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyNCAwIFIKL0sgWzI0MCAwIFIgMjQx
IDAgUl0+PgplbmRvYmoKMjQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQov
UCAyNDQgMCBSCi9QZyAxMSAwIFIKL0sgNTM+PgplbmRvYmoKMjQ3IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDYgMCBSCi9QZyAxMSAwIFIKL0sgNTQ+PgplbmRv
YmoKMjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDYgMCBS
Ci9QZyAxMSAwIFIKL0sgNTU+PgplbmRvYmoKMjQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0NhcHRpb24KL1AgMjQ0IDAgUgovSyBbMjQ3IDAgUiAyNDggMCBSXT4+CmVuZG9iagoyNDQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDI0IDAgUgovSyBbMjQ1IDAg
UiAyNDYgMCBSXT4+CmVuZG9iagoyNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDI0OSAwIFIKL1BnIDExIDAgUgovSyA1Nj4+CmVuZG9iagoyNDkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgMjUwIDAgUj4+CmVuZG9iagoyNTIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1MSAwIFIKL1BnIDE4
IDAgUgovSyAyMj4+CmVuZG9iagoyNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIK
L1AgMjQgMCBSCi9QZyAxOCAwIFIKL0sgWzAgMjUyIDAgUl0+PgplbmRvYmoKMjU0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTMgMCBSCi9QZyAxOCAwIFIKL0sg
MjM+PgplbmRvYmoKMjU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNTMgMCBSCi9QZyAxOCAwIFIKL0sgMjQ+PgplbmRvYmoKMjU2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNTMgMCBSCi9QZyAxOCAwIFIKL0sgMjU+PgplbmRv
YmoKMjUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9LIFsyNTQg
MCBSIDI1NSAwIFIgMjU2IDAgUl0+PgplbmRvYmoKMjYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyNTkgMCBSCi9QZyAxOCAwIFIKL0sgMjY+PgplbmRvYmoKMjU5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDI1OCAwIFIKL1BnIDE4IDAgUgov
SyBbMSAyNjAgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDMw
NSk+PgplbmRvYmoKMjYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNjEgMCBSCi9QZyAxOCAwIFIKL0sgMjc+PgplbmRvYmoKMjYxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RICi9QIDI1OCAwIFIKL1BnIDE4IDAgUgovSyBbMiAyNjIgMCBSXQovQSBb
PDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDMwNyk+PgplbmRvYmoKMjY0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjMgMCBSCi9QZyAxOCAw
IFIKL0sgMjg+PgplbmRvYmoKMjYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9Q
IDI1OCAwIFIKL1BnIDE4IDAgUgovSyBbMyAyNjQgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3Bl
IC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XQovSUQgKG5vZGUwMDAwMDMwOSk+PgplbmRvYmoKMjY2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjUgMCBSCi9QZyAxOCAwIFIKL0sgMjk+PgplbmRvYmoK
MjY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDI1OCAwIFIKL1BnIDE4IDAg
UgovSyBbNCAyNjYgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAw
MDMxMSk+PgplbmRvYmoKMjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyNjcgMCBSCi9QZyAxOCAwIFIKL0sgMzA+PgplbmRvYmoKMjY3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RICi9QIDI1OCAwIFIKL1BnIDE4IDAgUgovSyBbNSAyNjggMCBSXQov
QSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDMxMyk+PgplbmRvYmoKMjcw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNjkgMCBSCi9QZyAx
OCAwIFIKL0sgMzE+PgplbmRvYmoKMjY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RI
Ci9QIDI1OCAwIFIKL1BnIDE4IDAgUgovSyBbNiAyNzAgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Nj
b3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XQovSUQgKG5vZGUwMDAwMDMxNSk+PgplbmRvYmoKMjU4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RSCi9QIDI1NyAwIFIKL0sgWzI1OSAwIFIgMjYxIDAgUiAyNjMgMCBSIDI2
NSAwIFIgMjY3IDAgUiAyNjkgMCBSXT4+CmVuZG9iagoyNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3MiAwIFIKL1BnIDE4IDAgUgovSyAzMj4+CmVuZG9iagoy
NzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjcxIDAgUgovSyAyNzMgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwNSldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNzQgMCBSCi9QZyAxOCAwIFIK
L0sgMzM+PgplbmRvYmoKMjc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3
MSAwIFIKL0sgMjc1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDcp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjI3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjc2
IDAgUgovUGcgMTggMCBSCi9LIDM0Pj4KZW5kb2JqCjI3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAyNzEgMCBSCi9LIDI3NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMzA5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyNzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDI3OCAwIFIKL1BnIDE4IDAgUgovSyAzNT4+CmVuZG9iagoyNzggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjcxIDAgUgovSyAyNzkgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMxMSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjgxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODAgMCBSCi9QZyAxOCAwIFIKL0sgMzY+Pgpl
bmRvYmoKMjgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3MSAwIFIKL0sg
MjgxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMTMpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjgyIDAgUgovUGcg
MTggMCBSCi9LIDM3Pj4KZW5kb2JqCjI4MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAyNzEgMCBSCi9LIDI4MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMzE1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoyNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjU3
IDAgUgovSyBbMjcyIDAgUiAyNzQgMCBSIDI3NiAwIFIgMjc4IDAgUiAyODAgMCBSIDI4MiAwIFJd
Pj4KZW5kb2JqCjI4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
Mjg1IDAgUgovUGcgMTggMCBSCi9LIDM4Pj4KZW5kb2JqCjI4NSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAyODQgMCBSCi9LIDI4NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMzA1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI4NyAwIFIKL1BnIDE4IDAgUgovSyAzOT4+CmVuZG9iagoyODcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjg0IDAgUgovSyAyODggMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwNyldPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjkwIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyODkgMCBSCi9QZyAxOCAwIFIKL0sgNDA+
PgplbmRvYmoKMjg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4NCAwIFIK
L0sgMjkwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDkpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjI5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkxIDAgUgov
UGcgMTggMCBSCi9LIDQxPj4KZW5kb2JqCjI5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAyODQgMCBSCi9LIDI5MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMzExKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagoyOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI5MyAwIFIKL1BnIDE4IDAgUgovSyA0Mj4+CmVuZG9iagoyOTMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjg0IDAgUgovSyAyOTQgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDMxMyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjk2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTUgMCBSCi9QZyAxOCAwIFIKL0sgNDM+PgplbmRvYmoK
Mjk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4NCAwIFIKL0sgMjk2IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMTUpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4NCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAyNTcgMCBSCi9LIFsyODUgMCBSIDI4NyAw
IFIgMjg5IDAgUiAyOTEgMCBSIDI5MyAwIFIgMjk1IDAgUl0+PgplbmRvYmoKMjk5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyOTggMCBSCi9QZyAxOCAwIFIKL0sg
NDQ+PgplbmRvYmoKMjk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAw
IFIKL0sgMjk5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDUpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjMwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzAwIDAg
UgovUGcgMTggMCBSCi9LIDQ1Pj4KZW5kb2JqCjMwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAyOTcgMCBSCi9LIDMwMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMzA3KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagozMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDMwMiAwIFIKL1BnIDE4IDAgUgovSyA0Nj4+CmVuZG9iagozMDIgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjk3IDAgUgovSyAzMDMgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwOSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzA1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMDQgMCBSCi9QZyAxOCAwIFIKL0sgNDc+PgplbmRv
YmoKMzA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzA1
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMTEpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwNyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA2IDAgUgovUGcgMTgg
MCBSCi9LIDQ4Pj4KZW5kb2JqCjMwNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAyOTcgMCBSCi9LIDMwNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MzEzKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagozMDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDMwOCAwIFIKL1BnIDE4IDAgUgovSyA0OT4+CmVuZG9iagozMDggMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMjk3IDAgUgovSyAzMDkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDMxNSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RSCi9QIDI1NyAwIFIKL0sgWzI5OCAwIFIgMzAwIDAgUiAzMDIgMCBSIDMwNCAwIFIgMzA2
IDAgUiAzMDggMCBSXT4+CmVuZG9iagozMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDMxMSAwIFIKL1BnIDE4IDAgUgovSyA1MD4+CmVuZG9iagozMTEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzEwIDAgUgovSyAzMTIgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMwNSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzE0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTMgMCBSCi9QZyAxOCAwIFIKL0sgNTE+Pgpl
bmRvYmoKMzEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxMCAwIFIKL0sg
MzE0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDcpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMx
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzE1IDAgUgovUGcg
MTggMCBSCi9LIDUyPj4KZW5kb2JqCjMxNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAzMTAgMCBSCi9LIDMxNiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMzA5KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagozMTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDMxNyAwIFIKL1BnIDE4IDAgUgovSyA1Mz4+CmVuZG9iagozMTcgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgMzEwIDAgUgovSyAzMTggMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDMxMSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMTkgMCBSCi9QZyAxOCAwIFIKL0sgNTQ+PgplbmRvYmoKMzE5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMxMCAwIFIKL0sgMzIwIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMTMpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMyMiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIxIDAgUgovUGcgMTggMCBSCi9L
IDU1Pj4KZW5kb2JqCjMyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTAg
MCBSCi9LIDMyMiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzE1KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagozMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjU3IDAgUgovSyBb
MzExIDAgUiAzMTMgMCBSIDMxNSAwIFIgMzE3IDAgUiAzMTkgMCBSIDMyMSAwIFJdPj4KZW5kb2Jq
CjI1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQovUCAyNCAwIFIKL1BnIDE4
IDAgUgovSyBbMjU4IDAgUiA3IDI3MSAwIFIgMjg0IDAgUiAyOTcgMCBSIDMxMCAwIFJdPj4KZW5k
b2JqCjMyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzI0IDAgUgovUGcg
MTggMCBSCi9LIDU2Pj4KZW5kb2JqCjMyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzI0IDAgUgovUGcgMTggMCBSCi9LIDU3Pj4KZW5kb2JqCjMyNyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzI0IDAgUgovUGcgMTggMCBSCi9L
IDU4Pj4KZW5kb2JqCjMyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzMjMg
MCBSCi9LIFszMjUgMCBSIDMyNiAwIFIgMzI3IDAgUl0+PgplbmRvYmoKMzI5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzMjggMCBSCi9QZyAxOCAwIFIKL0sgNTk+PgplbmRv
YmoKMzMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjggMCBS
Ci9QZyAxOCAwIFIKL0sgNjA+PgplbmRvYmoKMzMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzMjggMCBSCi9QZyAxOCAwIFIKL0sgNjE+PgplbmRvYmoKMzI4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDMyMyAwIFIKL0sgWzMyOSAwIFIgMzMw
IDAgUiAzMzEgMCBSXT4+CmVuZG9iagozMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
TGJsCi9QIDMzMiAwIFIKL1BnIDE4IDAgUgovSyA2Mj4+CmVuZG9iagozMzQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzMiAwIFIKL1BnIDE4IDAgUgovSyA2Mz4+
CmVuZG9iagozMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMz
MiAwIFIKL1BnIDE4IDAgUgovSyA2ND4+CmVuZG9iagozMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTEkKL1AgMzIzIDAgUgovSyBbMzMzIDAgUiAzMzQgMCBSIDMzNSAwIFJdPj4KZW5k
b2JqCjMzNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzM2IDAgUgovUGcg
MTggMCBSCi9LIDY1Pj4KZW5kb2JqCjMzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzM2IDAgUgovUGcgMTggMCBSCi9LIDY2Pj4KZW5kb2JqCjMzOSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzM2IDAgUgovUGcgMTggMCBSCi9L
IDY3Pj4KZW5kb2JqCjM0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzM2IDAgUgovUGcgMTggMCBSCi9LIDY4Pj4KZW5kb2JqCjM0MSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzM2IDAgUgovUGcgMTggMCBSCi9LIDY5Pj4KZW5k
b2JqCjMzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzMjMgMCBSCi9LIFsz
MzcgMCBSIDMzOCAwIFIgMzM5IDAgUiAzNDAgMCBSIDM0MSAwIFJdPj4KZW5kb2JqCjM0MyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzQyIDAgUgovUGcgMTggMCBSCi9LIDcw
Pj4KZW5kb2JqCjM0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzQyIDAgUgovUGcgMTggMCBSCi9LIDcxPj4KZW5kb2JqCjM0NSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzQyIDAgUgovUGcgMTggMCBSCi9LIDcyPj4KZW5kb2Jq
CjM0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzMjMgMCBSCi9LIFszNDMg
MCBSIDM0NCAwIFIgMzQ1IDAgUl0+PgplbmRvYmoKMzQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0xibAovUCAzNDYgMCBSCi9QZyAxOCAwIFIKL0sgNzM+PgplbmRvYmoKMzQ4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDYgMCBSCi9QZyAxOCAwIFIK
L0sgNzQ+PgplbmRvYmoKMzQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzNDYgMCBSCi9QZyAxOCAwIFIKL0sgNzU+PgplbmRvYmoKMzUwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDYgMCBSCi9QZyAxOCAwIFIKL0sgNzY+Pgpl
bmRvYmoKMzUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDYg
MCBSCi9QZyAxOCAwIFIKL0sgNzc+PgplbmRvYmoKMzQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0xJCi9QIDMyMyAwIFIKL0sgWzM0NyAwIFIgMzQ4IDAgUiAzNDkgMCBSIDM1MCAwIFIg
MzUxIDAgUl0+PgplbmRvYmoKMzIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1Ag
MjQgMCBSCi9LIFszMjQgMCBSIDMyOCAwIFIgMzMyIDAgUiAzMzYgMCBSIDM0MiAwIFIgMzQ2IDAg
Ul0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRvYmoKMzUzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTIgMCBSCi9QZyAxOCAw
IFIKL0sgNzg+PgplbmRvYmoKMzUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9Q
IDI0IDAgUgovUGcgMTggMCBSCi9LIFs4IDM1MyAwIFJdPj4KZW5kb2JqCjM1NSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzU0IDAgUgovUGcgMTggMCBSCi9LIDc5
Pj4KZW5kb2JqCjM1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0IDAgUgov
SyAzNTUgMCBSPj4KZW5kb2JqCjM1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzU4IDAgUgovUGcgMTggMCBSCi9LIDgwPj4KZW5kb2JqCjM1OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgWzkgMzU5IDAg
Ul0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MTQpPj4KZW5kb2Jq
CjM2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzYwIDAgUgov
UGcgMTggMCBSCi9LIDgxPj4KZW5kb2JqCjM2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9USAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgWzEwIDM2MSAwIFJdCi9BIFs8PC9PIC9UYWJs
ZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDE2KT4+CmVuZG9iagozNjMgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MiAwIFIKL1BnIDE4IDAgUgovSyA4Mj4+
CmVuZG9iagozNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzU3IDAgUgov
UGcgMTggMCBSCi9LIFsxMSAzNjMgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQg
KG5vZGUwMDAwMDQxOCk+PgplbmRvYmoKMzY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzNjQgMCBSCi9QZyAxOCAwIFIKL0sgODM+PgplbmRvYmoKMzY0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4IDAgUgovSyBbMTIg
MzY1IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MjApPj4K
ZW5kb2JqCjM2NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY2
IDAgUgovUGcgMTggMCBSCi9LIDg0Pj4KZW5kb2JqCjM2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9USAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgWzEzIDM2NyAwIFJdCi9BIFs8PC9P
IC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDIyKT4+CmVuZG9iagozNjkgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2OCAwIFIKL1BnIDE4IDAgUgov
SyA4NT4+CmVuZG9iagozNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzU3
IDAgUgovUGcgMTggMCBSCi9LIFsxNCAzNjkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9D
b2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XQovSUQgKG5vZGUwMDAwMDQyNCk+PgplbmRvYmoKMzcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzNzAgMCBSCi9QZyAxOCAwIFIKL0sgODY+PgplbmRvYmoKMzcw
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4IDAgUgov
SyBbMTUgMzcxIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0
MjYpPj4KZW5kb2JqCjM3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzcyIDAgUgovUGcgMTggMCBSCi9LIDg3Pj4KZW5kb2JqCjM3MiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9USAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgWzE2IDM3MyAwIFJdCi9B
IFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDI4KT4+CmVuZG9iagozNzUg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM3NCAwIFIKL1BnIDE4
IDAgUgovSyA4OD4+CmVuZG9iagozNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgK
L1AgMzU3IDAgUgovUGcgMTggMCBSCi9LIFsxNyAzNzUgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Nj
b3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XQovSUQgKG5vZGUwMDAwMDQzMCk+PgplbmRvYmoKMzc3IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzYgMCBSCi9QZyAxOCAwIFIKL0sgODk+PgplbmRv
YmoKMzc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4
IDAgUgovSyBbMTggMzc3IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2Rl
MDAwMDA0MzIpPj4KZW5kb2JqCjM3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzc4IDAgUgovUGcgMTggMCBSCi9LIDkwPj4KZW5kb2JqCjM3OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgWzE5IDM3OSAw
IFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDM0KT4+CmVuZG9i
agozNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzU2IDAgUgovSyBbMzU4
IDAgUiAzNjAgMCBSIDM2MiAwIFIgMzY0IDAgUiAzNjYgMCBSIDM2OCAwIFIgMzcwIDAgUiAzNzIg
MCBSIDM3NCAwIFIgMzc2IDAgUiAzNzggMCBSXT4+CmVuZG9iagozODIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4MSAwIFIKL1BnIDE4IDAgUgovSyA5MT4+CmVu
ZG9iagozODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzgwIDAgUgovSyAz
ODIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzg0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzODMgMCBSCi9QZyAx
OCAwIFIKL0sgOTI+PgplbmRvYmoKMzgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDM4MCAwIFIKL0sgMzg0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDA0MTYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjM4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMzg1IDAgUgovUGcgMTggMCBSCi9LIDkzPj4KZW5kb2JqCjM4NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAzODAgMCBSCi9LIDM4NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwNDE4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDM4NyAwIFIKL1BnIDE4IDAgUgovSyA5ND4+CmVuZG9iagozODcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzgwIDAgUgovSyAzODggMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzkwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzODkgMCBSCi9QZyAxOCAwIFIKL0sg
OTU+PgplbmRvYmoKMzg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM4MCAw
IFIKL0sgMzkwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjIpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjM5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzkxIDAg
UgovUGcgMTggMCBSCi9LIDk2Pj4KZW5kb2JqCjM5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCAzODAgMCBSCi9LIDM5MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwNDI0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagozOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDM5MyAwIFIKL1BnIDE4IDAgUgovSyA5Nz4+CmVuZG9iagozOTMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzgwIDAgUgovSyAzOTQgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzk2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzOTUgMCBSCi9QZyAxOCAwIFIKL0sgOTg+PgplbmRv
YmoKMzk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM4MCAwIFIKL0sgMzk2
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjgpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM5OCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzk3IDAgUgovUGcgMTgg
MCBSCi9LIDk5Pj4KZW5kb2JqCjM5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAzODAgMCBSCi9LIDM5OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
NDMwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago0MDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDM5OSAwIFIKL1BnIDE4IDAgUgovSyAxMDA+PgplbmRvYmoKMzk5IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDM4MCAwIFIKL0sgNDAwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0MzIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDAxIDAgUgovUGcgMTggMCBSCi9LIDEwMT4+CmVuZG9iago0MDEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzgwIDAgUgovSyA0MDIgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzNCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzgwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM1NiAwIFIKL0sgWzM4MSAwIFIgMzgzIDAgUiAz
ODUgMCBSIDM4NyAwIFIgMzg5IDAgUiAzOTEgMCBSIDM5MyAwIFIgMzk1IDAgUiAzOTcgMCBSIDM5
OSAwIFIgNDAxIDAgUl0+PgplbmRvYmoKNDA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA0MDQgMCBSCi9QZyAxOCAwIFIKL0sgMTAyPj4KZW5kb2JqCjQwNCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MDMgMCBSCi9LIDQwNSAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MDcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwNiAwIFIKL1BnIDE4IDAgUgovSyAxMDM+
PgplbmRvYmoKNDA2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwMyAwIFIK
L0sgNDA3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTYpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjQwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDA4IDAgUgov
UGcgMTggMCBSCi9LIDEwND4+CmVuZG9iago0MDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgNDAzIDAgUgovSyA0MDkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDQxOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKNDExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA0MTAgMCBSCi9QZyAxOCAwIFIKL0sgMTA1Pj4KZW5kb2JqCjQxMCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MDMgMCBSCi9LIDQxMSAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MTMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQxMiAwIFIKL1BnIDE4IDAgUgovSyAxMDY+PgplbmRv
YmoKNDEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwMyAwIFIKL0sgNDEz
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjIpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxNSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDE0IDAgUgovUGcgMTgg
MCBSCi9LIDEwNz4+CmVuZG9iago0MTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDAzIDAgUgovSyA0MTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQyNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNDE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA0MTYgMCBSCi9QZyAxOCAwIFIKL0sgMTA4Pj4KZW5kb2JqCjQxNiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA0MDMgMCBSCi9LIDQxNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwNDI2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDQxOCAwIFIKL1BnIDE4IDAgUgovSyAxMDk+PgplbmRvYmoKNDE4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwMyAwIFIKL0sgNDE5IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjgpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQyMSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDIwIDAgUgovUGcgMTggMCBSCi9L
IDExMD4+CmVuZG9iago0MjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDAz
IDAgUgovSyA0MjEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzMCld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKNDIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MjIg
MCBSCi9QZyAxOCAwIFIKL0sgMTExPj4KZW5kb2JqCjQyMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA0MDMgMCBSCi9LIDQyMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwNDMyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDQyNCAwIFIKL1BnIDE4IDAgUgovSyAxMTI+PgplbmRvYmoKNDI0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwMyAwIFIKL0sgNDI1IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MzQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQwMyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzNTYgMCBSCi9LIFs0MDQgMCBSIDQwNiAwIFIgNDA4IDAg
UiA0MTAgMCBSIDQxMiAwIFIgNDE0IDAgUiA0MTYgMCBSIDQxOCAwIFIgNDIwIDAgUiA0MjIgMCBS
IDQyNCAwIFJdPj4KZW5kb2JqCjQyOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNDI3IDAgUgovUGcgMTggMCBSCi9LIDExMz4+CmVuZG9iago0MjcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDI2IDAgUgovSyA0MjggMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDMwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MjkgMCBSCi9QZyAxOCAwIFIKL0sgMTE0Pj4KZW5k
b2JqCjQyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MjYgMCBSCi9LIDQz
MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MzIg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQzMSAwIFIKL1BnIDE4
IDAgUgovSyAxMTU+PgplbmRvYmoKNDMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDQyNiAwIFIKL0sgNDMyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDA0MTgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjQzNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgNDMzIDAgUgovUGcgMTggMCBSCi9LIDExNj4+CmVuZG9iago0MzMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgNDI2IDAgUgovSyA0MzQgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDQyMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA0MzUgMCBSCi9QZyAxOCAwIFIKL0sgMTE3Pj4KZW5kb2JqCjQz
NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MjYgMCBSCi9LIDQzNiAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIyKV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MzggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQzNyAwIFIKL1BnIDE4IDAgUgov
SyAxMTg+PgplbmRvYmoKNDM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQy
NiAwIFIKL0sgNDM4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjQp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjQ0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDM5
IDAgUgovUGcgMTggMCBSCi9LIDExOT4+CmVuZG9iago0MzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgNDI2IDAgUgovSyA0NDAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDQyNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA0NDEgMCBSCi9QZyAxOCAwIFIKL0sgMTIwPj4KZW5kb2JqCjQ0MSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MjYgMCBSCi9LIDQ0MiAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI4KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ0MyAwIFIKL1BnIDE4IDAgUgovSyAxMjE+
PgplbmRvYmoKNDQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQyNiAwIFIK
L0sgNDQ0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MzApXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjQ0NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDQ1IDAgUgov
UGcgMTggMCBSCi9LIDEyMj4+CmVuZG9iago0NDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgNDI2IDAgUgovSyA0NDYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDQzMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKNDQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA0NDcgMCBSCi9QZyAxOCAwIFIKL0sgMTIzPj4KZW5kb2JqCjQ0NyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MjYgMCBSCi9LIDQ0OCAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDM0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MjYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVFIKL1AgMzU2IDAgUgovSyBbNDI3IDAgUiA0MjkgMCBSIDQzMSAwIFIgNDMz
IDAgUiA0MzUgMCBSIDQzNyAwIFIgNDM5IDAgUiA0NDEgMCBSIDQ0MyAwIFIgNDQ1IDAgUiA0NDcg
MCBSXT4+CmVuZG9iago0NTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDQ1MCAwIFIKL1BnIDE4IDAgUgovSyAxMjQ+PgplbmRvYmoKNDUwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ0OSAwIFIKL0sgNDUxIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDA0MTQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDUyIDAgUgovUGcgMTggMCBSCi9LIDEyNT4+CmVuZG9iago0
NTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQ5IDAgUgovSyA0NTMgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNildPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDU1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NTQgMCBSCi9QZyAxOCAwIFIK
L0sgMTI2Pj4KZW5kb2JqCjQ1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0
NDkgMCBSCi9LIDQ1NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE4
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iago0NTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1
NiAwIFIKL1BnIDE4IDAgUgovSyAxMjc+PgplbmRvYmoKNDU2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDQ0OSAwIFIKL0sgNDU3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDA0MjApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgNDU4IDAgUgovUGcgMTggMCBSCi9LIDEyOD4+CmVuZG9iago0NTggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQ5IDAgUgovSyA0NTkgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDYxIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NjAgMCBSCi9QZyAxOCAwIFIKL0sgMTI5
Pj4KZW5kb2JqCjQ2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDkgMCBS
Ci9LIDQ2MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI0KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago0NjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2MiAwIFIK
L1BnIDE4IDAgUgovSyAxMzA+PgplbmRvYmoKNDYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDQ0OSAwIFIKL0sgNDYzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDA0MjYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjQ2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNDY0IDAgUgovUGcgMTggMCBSCi9LIDEzMT4+CmVuZG9iago0NjQgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQ5IDAgUgovSyA0NjUgMCBSCi9BIFs8PC9PIC9U
YWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDY3IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NjYgMCBSCi9QZyAxOCAwIFIKL0sgMTMyPj4KZW5k
b2JqCjQ2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDkgMCBSCi9LIDQ2
NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDMwKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0Njkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2OCAwIFIKL1BnIDE4
IDAgUgovSyAxMzM+PgplbmRvYmoKNDY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDQ0OSAwIFIKL0sgNDY5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDA0MzIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjQ3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgNDcwIDAgUgovUGcgMTggMCBSCi9LIDEzND4+CmVuZG9iago0NzAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEQKL1AgNDQ5IDAgUgovSyA0NzEgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDQzNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RSCi9QIDM1NiAwIFIKL0sgWzQ1MCAwIFIgNDUyIDAgUiA0NTQgMCBSIDQ1NiAwIFIg
NDU4IDAgUiA0NjAgMCBSIDQ2MiAwIFIgNDY0IDAgUiA0NjYgMCBSIDQ2OCAwIFIgNDcwIDAgUl0+
PgplbmRvYmoKNDc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0
NzMgMCBSCi9QZyAxOCAwIFIKL0sgMTM1Pj4KZW5kb2JqCjQ3MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCA0NzIgMCBSCi9LIDQ3NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDQ3NSAwIFIKL1BnIDE4IDAgUgovSyAxMzY+PgplbmRvYmoKNDc1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ3MiAwIFIKL0sgNDc2IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTYpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ3OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDc3IDAgUgovUGcgMTggMCBSCi9LIDEz
Nz4+CmVuZG9iago0NzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDcyIDAg
UgovSyA0NzggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxOCldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNDgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NzkgMCBS
Ci9QZyAxOCAwIFIKL0sgMTM4Pj4KZW5kb2JqCjQ3OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCA0NzIgMCBSCi9LIDQ4MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwNDIwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago0ODIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDQ4MSAwIFIKL1BnIDE4IDAgUgovSyAxMzk+PgplbmRvYmoKNDgxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ3MiAwIFIKL0sgNDgyIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ4NCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDgzIDAgUgovUGcgMTggMCBSCi9LIDE0MD4+CmVu
ZG9iago0ODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDcyIDAgUgovSyA0
ODQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyNCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDg2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0ODUgMCBSCi9QZyAx
OCAwIFIKL0sgMTQxPj4KZW5kb2JqCjQ4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA0NzIgMCBSCi9LIDQ4NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwNDI2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iago0ODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDQ4NyAwIFIKL1BnIDE4IDAgUgovSyAxNDI+PgplbmRvYmoKNDg3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ3MiAwIFIKL0sgNDg4IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDA0MjgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ5MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDg5IDAgUgovUGcgMTggMCBSCi9LIDE0Mz4+CmVuZG9iago0
ODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDcyIDAgUgovSyA0OTAgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzMCldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDkyIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0OTEgMCBSCi9QZyAxOCAwIFIK
L0sgMTQ0Pj4KZW5kb2JqCjQ5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0
NzIgMCBSCi9LIDQ5MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDMy
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iago0OTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5
MyAwIFIKL1BnIDE4IDAgUgovSyAxNDU+PgplbmRvYmoKNDkzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDQ3MiAwIFIKL0sgNDk0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDA0MzQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9UUgovUCAzNTYgMCBSCi9LIFs0NzMgMCBSIDQ3NSAwIFIgNDc3IDAgUiA0NzkgMCBSIDQ4MSAw
IFIgNDgzIDAgUiA0ODUgMCBSIDQ4NyAwIFIgNDg5IDAgUiA0OTEgMCBSIDQ5MyAwIFJdPj4KZW5k
b2JqCjQ5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDk2IDAg
UgovUGcgMTggMCBSCi9LIDE0Nj4+CmVuZG9iago0OTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDk1IDAgUgovSyA0OTcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQxNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDk5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0OTggMCBSCi9QZyAxOCAwIFIKL0sgMTQ3Pj4KZW5kb2JqCjQ5OCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0OTUgMCBSCi9LIDQ5OSAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1MDEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUwMCAwIFIKL1BnIDE4IDAgUgovSyAxNDg+Pgpl
bmRvYmoKNTAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sg
NTAxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTgpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUw
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTAyIDAgUgovUGcg
MTggMCBSCi9LIDE0OT4+CmVuZG9iago1MDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNDk1IDAgUgovSyA1MDMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDQyMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKNTA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA1MDQgMCBSCi9QZyAxOCAwIFIKL0sgMTUwPj4KZW5kb2JqCjUwNCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0OTUgMCBSCi9LIDUwNSAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwNDIyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1MDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUwNiAwIFIKL1BnIDE4IDAgUgovSyAxNTE+PgplbmRvYmoK
NTA2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sgNTA3IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjQpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUwOSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTA4IDAgUgovUGcgMTggMCBS
Ci9LIDE1Mj4+CmVuZG9iago1MDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
NDk1IDAgUgovSyA1MDkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQy
NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKNTExIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1
MTAgMCBSCi9QZyAxOCAwIFIKL0sgMTUzPj4KZW5kb2JqCjUxMCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCA0OTUgMCBSCi9LIDUxMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwNDI4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1MTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDUxMiAwIFIKL1BnIDE4IDAgUgovSyAxNTQ+PgplbmRvYmoKNTEyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sgNTEzIDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MzApXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUxNSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTE0IDAgUgovUGcgMTggMCBSCi9LIDE1
NT4+CmVuZG9iago1MTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDk1IDAg
UgovSyA1MTUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzMildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNTE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MTYgMCBS
Ci9QZyAxOCAwIFIKL0sgMTU2Pj4KZW5kb2JqCjUxNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCA0OTUgMCBSCi9LIDUxNyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwNDM0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago0OTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIK
L1AgMzU2IDAgUgovSyBbNDk2IDAgUiA0OTggMCBSIDUwMCAwIFIgNTAyIDAgUiA1MDQgMCBSIDUw
NiAwIFIgNTA4IDAgUiA1MTAgMCBSIDUxMiAwIFIgNTE0IDAgUiA1MTYgMCBSXT4+CmVuZG9iagoz
NTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVGFibGUKL1AgMjQgMCBSCi9QZyAxOCAw
IFIKL0sgWzM1NyAwIFIgMjAgMzgwIDAgUiA0MDMgMCBSIDQyNiAwIFIgNDQ5IDAgUiA0NzIgMCBS
IDQ5NSAwIFJdPj4KZW5kb2JqCjUxOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgNTE4IDAgUgovUGcgMTggMCBSCi9LIDE1Nz4+CmVuZG9iago1MTggMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjQgMCBSCi9QZyAxOCAwIFIKL0sgWzIxIDUxOSAw
IFJdPj4KZW5kb2JqCjUyMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgNTIwIDAgUgovUGcgMTggMCBSCi9LIDE1OD4+CmVuZG9iago1MjAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgNTIxIDAgUj4+CmVuZG9iago1MjMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUyMiAwIFIKL1BnIDE4IDAgUgov
SyAxNTk+PgplbmRvYmoKNTI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA1MjIgMCBSCi9QZyAxOCAwIFIKL0sgMTYwPj4KZW5kb2JqCjUyMiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0IDAgUgovSyBbNTIzIDAgUiA1MjQgMCBSXT4+CmVuZG9i
ago1MjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUyNSAwIFIK
L1BnIDE4IDAgUgovSyAxNjE+PgplbmRvYmoKNTI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1AKL1AgMjQgMCBSCi9LIDUyNiAwIFI+PgplbmRvYmoKNTI4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MjcgMCBSCi9QZyAyMCAwIFIKL0sgMD4+CmVuZG9i
ago1MjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgNTI4IDAg
Uj4+CmVuZG9iagoyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Eb2N1bWVudAovTGFu
ZyAoZW4pCi9QIDIzIDAgUgovSyBbMjUgMCBSIDI3IDAgUiAyOSAwIFIgMzEgMCBSIDQ0IDAgUiA0
NyAwIFIgNDkgMCBSIDUwIDAgUiA1MiAwIFIgMTU5IDAgUiAxNjYgMCBSIDE2OCAwIFIgMTcwIDAg
UiAxNzIgMCBSIDE3MyAwIFIgMTc0IDAgUiAxNzYgMCBSIDE3NyAwIFIgMTc4IDAgUiAxODAgMCBS
IDE4MSAwIFIgMTgyIDAgUiAxODQgMCBSIDE4NSAwIFIgMTg2IDAgUiAxODggMCBSIDE4OSAwIFIg
MTkwIDAgUiAyMDcgMCBSIDIwOSAwIFIgMjMwIDAgUiAyMzIgMCBSIDIzNCAwIFIgMjM5IDAgUiAy
NDQgMCBSIDI0OSAwIFIgMjUxIDAgUiAyNTMgMCBSIDI1NyAwIFIgMzIzIDAgUiAzNTIgMCBSIDM1
NCAwIFIgMzU2IDAgUiA1MTggMCBSIDUyMCAwIFIgNTIyIDAgUiA1MjUgMCBSIDUyNyAwIFJdPj4K
ZW5kb2JqCjUyOSAwIG9iagpbNTAgMCBSIDU0IDAgUiA1NiAwIFIgNTggMCBSIDYxIDAgUiA4NSAw
IFIgNTIgMCBSIDI2IDAgUiAyOCAwIFIgMzAgMCBSIDMzIDAgUiAzNCAwIFIgMzUgMCBSIDM3IDAg
UiAzOCAwIFIgMzkgMCBSIDQwIDAgUiA0MSAwIFIgNDIgMCBSIDQzIDAgUiA0NSAwIFIgNDYgMCBS
IDQ4IDAgUiA0OSAwIFIgNTEgMCBSIDU1IDAgUiA1NyAwIFIgNTkgMCBSIDYyIDAgUiA2NSAwIFIg
NjcgMCBSIDY5IDAgUiA3MiAwIFIgNzQgMCBSIDc2IDAgUiA3OSAwIFIgODEgMCBSIDgzIDAgUiA4
NiAwIFJdCmVuZG9iago1MzAgMCBvYmoKWzEwOSAwIFIgMTUwIDAgUiA1MiAwIFIgMTY2IDAgUiA4
OSAwIFIgOTEgMCBSIDkzIDAgUiA5NiAwIFIgOTggMCBSIDEwMCAwIFIgMTAzIDAgUiAxMDUgMCBS
IDEwNyAwIFIgMTEwIDAgUiAxMTMgMCBSIDExNSAwIFIgMTE3IDAgUiAxMTggMCBSIDExOSAwIFIg
MTIwIDAgUiAxMjMgMCBSIDEyNSAwIFIgMTI3IDAgUiAxMzAgMCBSIDEzMiAwIFIgMTM0IDAgUiAx
MzcgMCBSIDEzOSAwIFIgMTQxIDAgUiAxNDQgMCBSIDE0NiAwIFIgMTQ4IDAgUiAxNTEgMCBSIDE1
NCAwIFIgMTU2IDAgUiAxNTggMCBSIDE2MCAwIFIgMTYxIDAgUiAxNjIgMCBSIDE2MyAwIFIgMTY0
IDAgUiAxNjUgMCBSIDE2NyAwIFIgMTY5IDAgUl0KZW5kb2JqCjUzMSAwIG9iagpbMjA3IDAgUiAy
MzAgMCBSIDE3MSAwIFIgMTcyIDAgUiAxNzMgMCBSIDE3NSAwIFIgMTc2IDAgUiAxNzcgMCBSIDE3
OSAwIFIgMTgwIDAgUiAxODEgMCBSIDE4MyAwIFIgMTg0IDAgUiAxODUgMCBSIDE4NyAwIFIgMTg4
IDAgUiAxODkgMCBSIDE5MiAwIFIgMTkzIDAgUiAxOTQgMCBSIDE5NiAwIFIgMTk3IDAgUiAxOTgg
MCBSIDIwMCAwIFIgMjAxIDAgUiAyMDIgMCBSIDIwNCAwIFIgMjA1IDAgUiAyMDYgMCBSIDIwOCAw
IFIgMjExIDAgUiAyMTIgMCBSIDIxMyAwIFIgMjE1IDAgUiAyMTYgMCBSIDIxNyAwIFIgMjE5IDAg
UiAyMjAgMCBSIDIyMSAwIFIgMjIzIDAgUiAyMjQgMCBSIDIyNSAwIFIgMjI3IDAgUiAyMjggMCBS
IDIyOSAwIFIgMjMxIDAgUiAyMzMgMCBSIDIzNSAwIFIgMjM3IDAgUiAyMzggMCBSIDI0MCAwIFIg
MjQyIDAgUiAyNDMgMCBSIDI0NSAwIFIgMjQ3IDAgUiAyNDggMCBSIDI1MCAwIFJdCmVuZG9iago1
MzIgMCBvYmoKWzI1MSAwIFIgMjU5IDAgUiAyNjEgMCBSIDI2MyAwIFIgMjY1IDAgUiAyNjcgMCBS
IDI2OSAwIFIgMjU3IDAgUiAzNTIgMCBSIDM1OCAwIFIgMzYwIDAgUiAzNjIgMCBSIDM2NCAwIFIg
MzY2IDAgUiAzNjggMCBSIDM3MCAwIFIgMzcyIDAgUiAzNzQgMCBSIDM3NiAwIFIgMzc4IDAgUiAz
NTYgMCBSIDUxOCAwIFIgMjUyIDAgUiAyNTQgMCBSIDI1NSAwIFIgMjU2IDAgUiAyNjAgMCBSIDI2
MiAwIFIgMjY0IDAgUiAyNjYgMCBSIDI2OCAwIFIgMjcwIDAgUiAyNzMgMCBSIDI3NSAwIFIgMjc3
IDAgUiAyNzkgMCBSIDI4MSAwIFIgMjgzIDAgUiAyODYgMCBSIDI4OCAwIFIgMjkwIDAgUiAyOTIg
MCBSIDI5NCAwIFIgMjk2IDAgUiAyOTkgMCBSIDMwMSAwIFIgMzAzIDAgUiAzMDUgMCBSIDMwNyAw
IFIgMzA5IDAgUiAzMTIgMCBSIDMxNCAwIFIgMzE2IDAgUiAzMTggMCBSIDMyMCAwIFIgMzIyIDAg
UiAzMjUgMCBSIDMyNiAwIFIgMzI3IDAgUiAzMjkgMCBSIDMzMCAwIFIgMzMxIDAgUiAzMzMgMCBS
IDMzNCAwIFIgMzM1IDAgUiAzMzcgMCBSIDMzOCAwIFIgMzM5IDAgUiAzNDAgMCBSIDM0MSAwIFIg
MzQzIDAgUiAzNDQgMCBSIDM0NSAwIFIgMzQ3IDAgUiAzNDggMCBSIDM0OSAwIFIgMzUwIDAgUiAz
NTEgMCBSIDM1MyAwIFIgMzU1IDAgUiAzNTkgMCBSIDM2MSAwIFIgMzYzIDAgUiAzNjUgMCBSIDM2
NyAwIFIgMzY5IDAgUiAzNzEgMCBSIDM3MyAwIFIgMzc1IDAgUiAzNzcgMCBSIDM3OSAwIFIgMzgy
IDAgUiAzODQgMCBSIDM4NiAwIFIgMzg4IDAgUiAzOTAgMCBSIDM5MiAwIFIgMzk0IDAgUiAzOTYg
MCBSIDM5OCAwIFIgNDAwIDAgUiA0MDIgMCBSIDQwNSAwIFIgNDA3IDAgUiA0MDkgMCBSIDQxMSAw
IFIgNDEzIDAgUiA0MTUgMCBSIDQxNyAwIFIgNDE5IDAgUiA0MjEgMCBSIDQyMyAwIFIgNDI1IDAg
UiA0MjggMCBSIDQzMCAwIFIgNDMyIDAgUiA0MzQgMCBSIDQzNiAwIFIgNDM4IDAgUiA0NDAgMCBS
IDQ0MiAwIFIgNDQ0IDAgUiA0NDYgMCBSIDQ0OCAwIFIgNDUxIDAgUiA0NTMgMCBSIDQ1NSAwIFIg
NDU3IDAgUiA0NTkgMCBSIDQ2MSAwIFIgNDYzIDAgUiA0NjUgMCBSIDQ2NyAwIFIgNDY5IDAgUiA0
NzEgMCBSIDQ3NCAwIFIgNDc2IDAgUiA0NzggMCBSIDQ4MCAwIFIgNDgyIDAgUiA0ODQgMCBSIDQ4
NiAwIFIgNDg4IDAgUiA0OTAgMCBSIDQ5MiAwIFIgNDk0IDAgUiA0OTcgMCBSIDQ5OSAwIFIgNTAx
IDAgUiA1MDMgMCBSIDUwNSAwIFIgNTA3IDAgUiA1MDkgMCBSIDUxMSAwIFIgNTEzIDAgUiA1MTUg
MCBSIDUxNyAwIFIgNTE5IDAgUiA1MjEgMCBSIDUyMyAwIFIgNTI0IDAgUiA1MjYgMCBSXQplbmRv
YmoKNTMzIDAgb2JqCls1MjggMCBSXQplbmRvYmoKNTM0IDAgb2JqCjw8L1R5cGUgL1BhcmVudFRy
ZWUKL051bXMgWzAgNTI5IDAgUiAxIDUzMCAwIFIgMiA1MzEgMCBSIDMgNTMyIDAgUiA0IDUzMyAw
IFJdPj4KZW5kb2JqCjUzNSAwIG9iago8PC9MaW1pdHMgWyhub2RlMDAwMDAwNDIpIChub2RlMDAw
MDA0MzQpXQovTmFtZXMgWyhub2RlMDAwMDAwNDIpIDU0IDAgUiAobm9kZTAwMDAwMDQ0KSA1NiAw
IFIgKG5vZGUwMDAwMDA0NikgNTggMCBSIChub2RlMDAwMDAzMDUpIDI1OSAwIFIgKG5vZGUwMDAw
MDMwNykgMjYxIDAgUiAobm9kZTAwMDAwMzA5KSAyNjMgMCBSIChub2RlMDAwMDAzMTEpIDI2NSAw
IFIgKG5vZGUwMDAwMDMxMykgMjY3IDAgUiAobm9kZTAwMDAwMzE1KSAyNjkgMCBSIChub2RlMDAw
MDA0MTQpIDM1OCAwIFIgKG5vZGUwMDAwMDQxNikgMzYwIDAgUiAobm9kZTAwMDAwNDE4KSAzNjIg
MCBSIChub2RlMDAwMDA0MjApIDM2NCAwIFIgKG5vZGUwMDAwMDQyMikgMzY2IDAgUiAobm9kZTAw
MDAwNDI0KSAzNjggMCBSIChub2RlMDAwMDA0MjYpIDM3MCAwIFIgKG5vZGUwMDAwMDQyOCkgMzcy
IDAgUiAobm9kZTAwMDAwNDMwKSAzNzQgMCBSIChub2RlMDAwMDA0MzIpIDM3NiAwIFIgKG5vZGUw
MDAwMDQzNCkgMzc4IDAgUl0+PgplbmRvYmoKNTM2IDAgb2JqCjw8L0tpZHMgWzUzNSAwIFJdPj4K
ZW5kb2JqCjIzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdFRyZWVSb290Ci9LIDI0IDAgUgovUGFyZW50
VHJlZU5leHRLZXkgNQovUGFyZW50VHJlZSA1MzQgMCBSCi9JRFRyZWUgNTM2IDAgUj4+CmVuZG9i
ago1MzcgMCBvYmoKPDwvVHlwZSAvQ2F0YWxvZwovUGFnZXMgMjIgMCBSCi9NYXJrSW5mbyA8PC9U
eXBlIC9NYXJrSW5mbwovTWFya2VkIHRydWU+PgovU3RydWN0VHJlZVJvb3QgMjMgMCBSCi9WaWV3
ZXJQcmVmZXJlbmNlcyA8PC9UeXBlIC9WaWV3ZXJQcmVmZXJlbmNlcwovRGlzcGxheURvY1RpdGxl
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
7OLQvt0lRKnnLbdfaRabVypSKz9JL0WuDHwetv7qykB34ASnjYJeCkeqBJJRJUiHfqFYSFRtHntG
vGtRkmQL9PWlDe9gpJDhnItFhw4daio61BVCzvgk/8aATtfb0je75cCuhJSsorM5OUYsoodzcrKN
0oBs1Aby87oV5AbaXl05oW5WC7pFygUpKWRtWdnHJMZsmqUDUWaUD8rKjPpBYlKfIUNeu3Ok2YhU
EtqqCXeOBAqZALy3meV5YVwoVvKqzAY2C1nkUG2xfd3O4Qlto28qOmSujlCsR6Ux9o30lMbXM9js
0nbpVmP8TUVh/btIkSPkvJC4P7EmsSqxKrE8sTQxlKgQ83I7vLbocbXsccIoCQ56v7g7FWK1uFus
rqkxqh/iM9LOqIBcvmbUL7fWZcxRuyEUcnJQNLSRRVbFpveNsQ/3tI64qXW8eqzCHJaNKlsPm53q
Lhs1B3ulHmOO5NeVGFpJ/yRWi/ODi4hXfG1WY4zslmf8qh7DDkNZ2/84oB/+5/97oDDo3dbGbVCD
22CL0ZZ2wwnUYCYOg9mowTEaBuDLYQJfDl/z5bCJL4fH+XIYy5fDc23f58thodlPrnnv9evAthhX
XgFIXUGTvFDHT0OZtAXq+H2Rh7Q8Mk7aaJyXA5ByoY57oU7+CeqkWqiTDkMZPxV5ljKgjr8LK/g8
0KRFUGf0qXxknD/4r8HLYCTfCzvYm+bzWD4TRmIlpJvtWthB3zRyMgA+LNJWRsB2432+KPI9c34/
wA72LkzHjyCR18IG3g188iQYwDPAx7uBl20zLNtVGLz8d8YWRRRRRBFFFFFEEUUUUUQRRRRRRBFF
FFFEEUUUUUQRRRRRRBFFFFFEEUUUUUQRRRRRRBFFFFFEEUUUUUTxfwvR3ztEEUUUUUQRRRRRRBFF
FFFEEUUUUUQRRRRRRBFFFFFEEUUUbZCM+7Gdh0zjLnr/E7mM2rYKZW5kc3RyZWFtCmVuZG9iago1
MzkgMCBvYmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1lIC9BQUFBQUErRGVqYVZ1
U2Fucy1Cb2xkCi9GbGFncyA0Ci9Bc2NlbnQgOTI4LjIyMjY2Ci9EZXNjZW50IC0yMzUuODM5ODQK
L1N0ZW1WIDkxLjc5Njg3NQovQ2FwSGVpZ2h0IDM1OC4zOTg0NAovSXRhbGljQW5nbGUgMAovRm9u
dEJCb3ggWy0xMDY5LjMzNTk0IC00MTUuMDM5MDYgMTk3NS4wOTc3IDExNzUuMjkyOTddCi9Gb250
RmlsZTIgNTM4IDAgUj4+CmVuZG9iago1NDAgMCBvYmoKPDwvVHlwZSAvRm9udAovRm9udERlc2Ny
aXB0b3IgNTM5IDAgUgovQmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL1N1YnR5cGUg
L0NJREZvbnRUeXBlMgovQ0lEVG9HSURNYXAgL0lkZW50aXR5Ci9DSURTeXN0ZW1JbmZvIDw8L1Jl
Z2lzdHJ5IChBZG9iZSkKL09yZGVyaW5nIChJZGVudGl0eSkKL1N1cHBsZW1lbnQgMD4+Ci9XIFsw
IFs2MDAuMDk3NjYgMCAwIDM0OC4xNDQ1M10gOCBbMTAwMS45NTMxMyAwIDAgNDU3LjAzMTI1IDQ1
Ny4wMzEyNSAwIDgzNy44OTA2MyAzNzkuODgyODEgNDE1LjAzOTA2IDM3OS44ODI4MSAzNjUuMjM0
MzhdIDE5IDI3IDY5NS44MDA3OCAyOSBbMzk5LjkwMjM0XSAzNCBbNTgwLjA3ODEzIDAgNzczLjky
NTc4IDc2Mi4yMDcwMyA3MzMuODg2NzIgODMwLjA3ODEzIDY4My4xMDU0NyA2ODMuMTA1NDcgODIw
LjgwMDc4IDAgMzcyLjA3MDMxIDAgNzc0LjkwMjM0IDYzNy4yMDcwMyA5OTUuMTE3MTkgODM2Ljkx
NDA2IDg1MC4wOTc2NiA3MzIuOTEwMTYgODUwLjA5NzY2IDc3MC4wMTk1MyA3MjAuMjE0ODQgNjgy
LjEyODkxIDgxMi4wMTE3MiA3NzMuOTI1NzggMTEwMy4wMjczNF0gNjggWzY3NC44MDQ2OSA3MTUu
ODIwMzEgNTkyLjc3MzQ0IDcxNS44MjAzMSA2NzguMjIyNjYgNDM1LjA1ODU5IDcxNS44MjAzMSA3
MTEuOTE0MDYgMzQyLjc3MzQ0IDAgNjY1LjAzOTA2IDM0Mi43NzM0NCAxMDQxLjk5MjE5IDcxMS45
MTQwNiA2ODcuMDExNzIgNzE1LjgyMDMxIDAgNDkzLjE2NDA2IDU5NS4yMTQ4NCA0NzguMDI3MzQg
NzExLjkxNDA2IDY1MS44NTU0NyA5MjMuODI4MTMgNjQ1LjAxOTUzIDY1MS44NTU0NyA1ODIuMDMx
MjVdIDk3IDMyMjkgODM3Ljg5MDYzIDUwMzcgWzgxMC4wNTg1OSA3NDEuMjEwOTQgNzQxLjIxMDk0
XV0KL0RXIDA+PgplbmRvYmoKNTQxIDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0
aCAzNDM+PiBzdHJlYW0KeJxdkstugzAQRff+Ci+bReQHkIeEkAgJEos+VJoPIGaglopBxlnw95U9
NJG6AOmM73jueIYV1bky2lH2YUdVg6OdNq2FebxbBfQGvTZESNpq5VYKfzU0E2FFda6X2cFQmW4k
aUop+4Rez84u9CVvxxtsCHu3LVhtevpyLeoNYfV9mn5gAOMoJ1lGW+gIK16b6a0ZgLKQtq1aME67
ZXst6qfia5mAysAC3aixhXlqFNjG9EBSzjnPaFqWZZkRMO2/8wNm3Tr13digjjKaci55FuiAlAQS
p0DRAemMlAeSEqlEKgLFx0A7EWh/8VQcfZ6UQgY/a+WHj6dtLMbxJok1+SWQWG2dsFiMlGNNgcHL
n7sQRGWMyhjv3KEyRmWCje9QmSQYxB73MiOpiHJPIspL/6AnztcG0LJ/W78Dj8Gpu7VgXFiUMCw/
Jm3gsUvTOPks//0Cz4qtWgplbmRzdHJlYW0KZW5kb2JqCjQgMCBvYmoKPDwvVHlwZSAvRm9udAov
U3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9BQUFBQUErRGVqYVZ1U2Fucy1Cb2xkCi9FbmNvZGlu
ZyAvSWRlbnRpdHktSAovRGVzY2VuZGFudEZvbnRzIFs1NDAgMCBSXQovVG9Vbmljb2RlIDU0MSAw
IFI+PgplbmRvYmoKNTQyIDAgb2JqCjw8L0xlbmd0aDEgNDc5MTIKL0ZpbHRlciAvRmxhdGVEZWNv
ZGUKL0xlbmd0aCAxMzQwOD4+IHN0cmVhbQp4nO29CXxUVbYvvPZ0phpPDRkrY2UgTIkJAQIIZQRk
UqMCEjQYIIRBERQBIdJhkIQINGMCYoCogBAVIyomEEfiAIFubYg2DX1tJYpDRNqLU6jsvG+fSiDQ
3d+9973v99333q/WStU5OVW1zzprr72G/1mVAAIAKywFAvm335Wa/sCgWRYAtBkAxk+dPXluwbP9
fgeAWgBg19QFj8TCzKgsAGYHQLxw7vTZD/VZMAsArweA56dPnjcXZJABQLzfPP2BRYWf1X90ASCj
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
LI/zOJOFMjuV23lp+BugJ4z/mRP4h1Or//F/PMnb4CHpRliGM+A9EgM1JAZ2iePSq3Aar4Yd+BwU
4NVwBh8AYKFQykLhcxYKFSwUKlkoFLBQ2MFCYR0Lhb0sFFazUFiGD4jO2wCJcbqejy0CO1sCR1kF
zJNS4CizwlG6DY5KGTBPonAU3yse7RVsCByl8+GodB6OMj8clcbAPHpS9IQAsHVwlLmglJ5rb2Vn
4IAYU/5G3E/+j4mehyLmgkO0EB5iLniItsBD+GNIFfvMAYdwFryDs9rP0GcC+3IjHBLH6ZfG+w+J
95FRcIj2gDnEC/2YA/bTerhRWg3jaT0MFPs0Q+RF/3VSQOQg/5qu12Unifn5nznf/1ckvYrC/zvP
H6QgBSlIQQpSkIIUpCAFKUhBClKQghSkIAUpSEEKUpCCFKQgBSlIQQpSkIIUpCAFKUhBClKQgvR/
AlEQf1v7HwmvhgP//0sTpCAFKUhBCtK//p5CkIIUpCD9zxIFqLn2gdeK7X+3XEEKUpCCFKQgBSlI
QQpSkIIUpCAFKUhBClKQghSkIAXpv05sBaQyLfCQ6yH1fwC/lDVkCmVuZHN0cmVhbQplbmRvYmoK
NTQzIDAgb2JqCjw8L1R5cGUgL0ZvbnREZXNjcmlwdG9yCi9Gb250TmFtZSAvQkFBQUFBK0RlamFW
dVNhbnMKL0ZsYWdzIDQKL0FzY2VudCA5MjguMjIyNjYKL0Rlc2NlbnQgLTIzNS44Mzk4NAovU3Rl
bVYgNDUuODk4NDM4Ci9DYXBIZWlnaHQgMzU4LjM5ODQ0Ci9JdGFsaWNBbmdsZSAwCi9Gb250QkJv
eCBbLTEwMjAuNTA3ODEgLTQ2Mi44OTA2MyAxNzkzLjQ1NyAxMjMyLjQyMTg4XQovRm9udEZpbGUy
IDU0MiAwIFI+PgplbmRvYmoKNTQ0IDAgb2JqCjw8L1R5cGUgL0ZvbnQKL0ZvbnREZXNjcmlwdG9y
IDU0MyAwIFIKL0Jhc2VGb250IC9CQUFBQUErRGVqYVZ1U2FucwovU3VidHlwZSAvQ0lERm9udFR5
cGUyCi9DSURUb0dJRE1hcCAvSWRlbnRpdHkKL0NJRFN5c3RlbUluZm8gPDwvUmVnaXN0cnkgKEFk
b2JlKQovT3JkZXJpbmcgKElkZW50aXR5KQovU3VwcGxlbWVudCAwPj4KL1cgWzAgWzYwMC4wOTc2
NiAwIDAgMzE3Ljg3MTA5XSA4IFs5NTAuMTk1MzEgNzc5Ljc4NTE2IDI3NC45MDIzNCAzOTAuMTM2
NzIgMzkwLjEzNjcyIDAgODM3Ljg5MDYzIDMxNy44NzEwOSAzNjAuODM5ODQgMzE3Ljg3MTA5IDMz
Ni45MTQwNl0gMTkgMjggNjM2LjIzMDQ3IDI5IFszMzYuOTE0MDYgMCAwIDgzNy44OTA2MyAwIDAg
MCA2ODQuMDgyMDMgNjg2LjAzNTE2IDY5OC4yNDIxOSA3NzAuMDE5NTMgNjMxLjgzNTk0IDU3NS4x
OTUzMSA3NzQuOTAyMzQgNzUxLjk1MzEzIDI5NC45MjE4OCAyOTQuOTIxODggNjU1Ljc2MTcyIDU1
Ny4xMjg5MSA4NjIuNzkyOTcgNzQ4LjA0Njg4IDc4Ny4xMDkzOCA2MDMuMDI3MzQgMCA2OTQuODI0
MjIgNjM0Ljc2NTYzIDYxMC44Mzk4NCA3MzEuOTMzNTkgNjg0LjA4MjAzIDk4OC43Njk1M10gNjgg
WzYxMi43OTI5NyA2MzQuNzY1NjMgNTQ5LjgwNDY5IDYzNC43NjU2MyA2MTUuMjM0MzggMzUyLjA1
MDc4IDYzNC43NjU2MyA2MzMuNzg5MDYgMjc3LjgzMjAzIDI3Ny44MzIwMyA1NzkuMTAxNTYgMjc3
LjgzMjAzIDk3NC4xMjEwOSA2MzMuNzg5MDYgNjExLjgxNjQxIDYzNC43NjU2MyA2MzQuNzY1NjMg
NDExLjEzMjgxIDUyMC45OTYwOSAzOTIuMDg5ODQgNjMzLjc4OTA2IDU5MS43OTY4OCA4MTcuODcx
MDkgNTkxLjc5Njg4IDU5MS43OTY4OCA1MjQuOTAyMzRdIDEwNyBbMTAwMF0gMTE1IFs4MzcuODkw
NjNdIDEyMSBbMzE3Ljg3MTA5XSAxNTMgWzgzNy44OTA2M10gMjgxMiBbMzE3Ljg3MTA5XSAzMjI5
IFs4MzcuODkwNjNdIDUwNDEgWzY4OC45NjQ4NCA2MjkuODgyODEgNjI5Ljg4MjgxIDk2Ni43OTY4
OF1dCi9EVyA1MDA+PgplbmRvYmoKNTQ1IDAgb2JqCjw8L0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xl
bmd0aCAzMzc+PiBzdHJlYW0KeJxdks1ugzAMgO95ihzXQ0WA0g4JIUEYEof9aKwPQIlhSCNEIT3w
9lPsrpV2AOtz7OQDJ5BN1ejJ8eDDLn0Ljg+TVhbW5Wp74BcYJ83CiKupdzfCdz93hgWyqdptdTA3
elhYlnEefMI4rc5u/KlQywV2LHi3CuykR/50lu2OBe3VmB+YQTsuWJ5zBQML5Gtn3roZeIBt+0aB
dpPb9mfZPiq+NgM8Qg7Jpl8UrKbrwXZ6BJYJIUTOs7qu65yBVv/WU+q6DP13Z7E6znkmRCRyRsFT
XCEdS6QiRTpRZRkSpUQnpJSoQirqY86zSIQxkSTCXWRaeYrCCO1uHsc/q8dHPOOGQpJdgqeIF6Sw
omRJygdSJrsD2cUJJQsMSYTJA1Um1H70lWFchjn3wa/VpRA3LRLx/8/P+T6c/motaIeXAQfiRzFp
uN8Xsxjf5Z9fezGn1AplbmRzdHJlYW0KZW5kb2JqCjUgMCBvYmoKPDwvVHlwZSAvRm9udAovU3Vi
dHlwZSAvVHlwZTAKL0Jhc2VGb250IC9CQUFBQUErRGVqYVZ1U2FucwovRW5jb2RpbmcgL0lkZW50
aXR5LUgKL0Rlc2NlbmRhbnRGb250cyBbNTQ0IDAgUl0KL1RvVW5pY29kZSA1NDUgMCBSPj4KZW5k
b2JqCnhyZWYKMCA1NDYKMDAwMDAwMDAwMCA2NTUzNSBmIAowMDAwMDAwMDE1IDAwMDAwIG4gCjAw
MDAxODc0OTIgMDAwMDAgbiAKMDAwMDAwMDI4NyAwMDAwMCBuIAowMDAwMjYwNDEwIDAwMDAwIG4g
CjAwMDAyNzU3NDAgMDAwMDAgbiAKMDAwMDAwMDY5MiAwMDAwMCBuIAowMDAwMDAwMzI0IDAwMDAw
IG4gCjAwMDAwMjc3MjMgMDAwMDAgbiAKMDAwMDE4Nzc1NSAwMDAwMCBuIAowMDAwMDM0ODgyIDAw
MDAwIG4gCjAwMDAxODc5OTYgMDAwMDAgbiAKMDAwMDA0MTI1MyAwMDAwMCBuIAowMDAwMDQxMzMw
IDAwMDAwIG4gCjAwMDAwNDE0MDkgMDAwMDAgbiAKMDAwMDA4MDI0MiAwMDAwMCBuIAowMDAwMTIw
Njc4IDAwMDAwIG4gCjAwMDAxNjAxNTQgMDAwMDAgbiAKMDAwMDE4ODMxMSAwMDAwMCBuIAowMDAw
MTc2MDY1IDAwMDAwIG4gCjAwMDAxODg1NTMgMDAwMDAgbiAKMDAwMDE4NjU3MSAwMDAwMCBuIAow
MDAwMTg4Nzg1IDAwMDAwIG4gCjAwMDAyNDY4NzQgMDAwMDAgbiAKMDAwMDI0MzI4NyAwMDAwMCBu
IAowMDAwMTg4OTQ1IDAwMDAwIG4gCjAwMDAxODg4NjggMDAwMDAgbiAKMDAwMDE4OTA4NyAwMDAw
MCBuIAowMDAwMTg5MDEwIDAwMDAwIG4gCjAwMDAxODkyMzYgMDAwMDAgbiAKMDAwMDE4OTE1OSAw
MDAwMCBuIAowMDAwMTkwMjU4IDAwMDAwIG4gCjAwMDAxODk1MjggMDAwMDAgbiAKMDAwMDE4OTMw
MCAwMDAwMCBuIAowMDAwMTg5MzcyIDAwMDAwIG4gCjAwMDAxODk0NTAgMDAwMDAgbiAKMDAwMDE5
MDE0OSAwMDAwMCBuIAowMDAwMTg5NjA5IDAwMDAwIG4gCjAwMDAxODk2ODEgMDAwMDAgbiAKMDAw
MDE4OTc1OSAwMDAwMCBuIAowMDAwMTg5ODM3IDAwMDAwIG4gCjAwMDAxODk5MTUgMDAwMDAgbiAK
MDAwMDE4OTk5MyAwMDAwMCBuIAowMDAwMTkwMDcxIDAwMDAwIG4gCjAwMDAxOTA1MjYgMDAwMDAg
biAKMDAwMDE5MDM3MCAwMDAwMCBuIAowMDAwMTkwNDQ4IDAwMDAwIG4gCjAwMDAxOTA2NzcgMDAw
MDAgbiAKMDAwMDE5MDU5OSAwMDAwMCBuIAowMDAwMTkwNzQxIDAwMDAwIG4gCjAwMDAxOTA5MTgg
MDAwMDAgbiAKMDAwMDE5MDg0MCAwMDAwMCBuIAowMDAwMjAzMDc1IDAwMDAwIG4gCjAwMDAxOTE3
NzcgMDAwMDAgbiAKMDAwMDE5MTA3NSAwMDAwMCBuIAowMDAwMTkwOTk3IDAwMDAwIG4gCjAwMDAx
OTEzMzUgMDAwMDAgbiAKMDAwMDE5MTI1NyAwMDAwMCBuIAowMDAwMTkxNTk1IDAwMDAwIG4gCjAw
MDAxOTE1MTcgMDAwMDAgbiAKMDAwMDE5MjExMCAwMDAwMCBuIAowMDAwMTkxOTM2IDAwMDAwIG4g
CjAwMDAxOTE4NTggMDAwMDAgbiAKMDAwMDE5Mjg4OSAwMDAwMCBuIAowMDAwMTkyMjUzIDAwMDAw
IG4gCjAwMDAxOTIxNzUgMDAwMDAgbiAKMDAwMDE5MjQ5MSAwMDAwMCBuIAowMDAwMTkyNDEzIDAw
MDAwIG4gCjAwMDAxOTI3MjkgMDAwMDAgbiAKMDAwMDE5MjY1MSAwMDAwMCBuIAowMDAwMTkzNjg0
IDAwMDAwIG4gCjAwMDAxOTMwNDggMDAwMDAgbiAKMDAwMDE5Mjk3MCAwMDAwMCBuIAowMDAwMTkz
Mjg2IDAwMDAwIG4gCjAwMDAxOTMyMDggMDAwMDAgbiAKMDAwMDE5MzUyNCAwMDAwMCBuIAowMDAw
MTkzNDQ2IDAwMDAwIG4gCjAwMDAxOTQ0NzkgMDAwMDAgbiAKMDAwMDE5Mzg0MyAwMDAwMCBuIAow
MDAwMTkzNzY1IDAwMDAwIG4gCjAwMDAxOTQwODEgMDAwMDAgbiAKMDAwMDE5NDAwMyAwMDAwMCBu
IAowMDAwMTk0MzE5IDAwMDAwIG4gCjAwMDAxOTQyNDEgMDAwMDAgbiAKMDAwMDE5NDgxMiAwMDAw
MCBuIAowMDAwMTk0NjM4IDAwMDAwIG4gCjAwMDAxOTQ1NjAgMDAwMDAgbiAKMDAwMDE5NTU4OCAw
MDAwMCBuIAowMDAwMTk0OTU0IDAwMDAwIG4gCjAwMDAxOTQ4NzcgMDAwMDAgbiAKMDAwMDE5NTE5
MSAwMDAwMCBuIAowMDAwMTk1MTE0IDAwMDAwIG4gCjAwMDAxOTU0MjggMDAwMDAgbiAKMDAwMDE5
NTM1MSAwMDAwMCBuIAowMDAwMTk2MzgyIDAwMDAwIG4gCjAwMDAxOTU3NDYgMDAwMDAgbiAKMDAw
MDE5NTY2OSAwMDAwMCBuIAowMDAwMTk1OTgzIDAwMDAwIG4gCjAwMDAxOTU5MDYgMDAwMDAgbiAK
MDAwMDE5NjIyMSAwMDAwMCBuIAowMDAwMTk2MTQzIDAwMDAwIG4gCjAwMDAxOTcxOTIgMDAwMDAg
biAKMDAwMDE5NjU0MyAwMDAwMCBuIAowMDAwMTk2NDYzIDAwMDAwIG4gCjAwMDAxOTY3ODYgMDAw
MDAgbiAKMDAwMDE5NjcwNiAwMDAwMCBuIAowMDAwMTk3MDI5IDAwMDAwIG4gCjAwMDAxOTY5NDkg
MDAwMDAgbiAKMDAwMDE5NzUzNCAwMDAwMCBuIAowMDAwMTk3MzU3IDAwMDAwIG4gCjAwMDAxOTcy
NzcgMDAwMDAgbiAKMDAwMDE5ODU5NiAwMDAwMCBuIAowMDAwMTk3NjgxIDAwMDAwIG4gCjAwMDAx
OTc2MDEgMDAwMDAgbiAKMDAwMDE5NzkyNCAwMDAwMCBuIAowMDAwMTk3ODQ0IDAwMDAwIG4gCjAw
MDAxOTg0MDcgMDAwMDAgbiAKMDAwMDE5ODA4NyAwMDAwMCBuIAowMDAwMTk4MTY3IDAwMDAwIG4g
CjAwMDAxOTgyNDcgMDAwMDAgbiAKMDAwMDE5ODMyNyAwMDAwMCBuIAowMDAwMTk5NDEwIDAwMDAw
IG4gCjAwMDAxOTg3NjEgMDAwMDAgbiAKMDAwMDE5ODY4MSAwMDAwMCBuIAowMDAwMTk5MDA0IDAw
MDAwIG4gCjAwMDAxOTg5MjQgMDAwMDAgbiAKMDAwMDE5OTI0NyAwMDAwMCBuIAowMDAwMTk5MTY3
IDAwMDAwIG4gCjAwMDAyMDAyMjQgMDAwMDAgbiAKMDAwMDE5OTU3NSAwMDAwMCBuIAowMDAwMTk5
NDk1IDAwMDAwIG4gCjAwMDAxOTk4MTggMDAwMDAgbiAKMDAwMDE5OTczOCAwMDAwMCBuIAowMDAw
MjAwMDYxIDAwMDAwIG4gCjAwMDAxOTk5ODEgMDAwMDAgbiAKMDAwMDIwMTAzOCAwMDAwMCBuIAow
MDAwMjAwMzg5IDAwMDAwIG4gCjAwMDAyMDAzMDkgMDAwMDAgbiAKMDAwMDIwMDYzMiAwMDAwMCBu
IAowMDAwMjAwNTUyIDAwMDAwIG4gCjAwMDAyMDA4NzUgMDAwMDAgbiAKMDAwMDIwMDc5NSAwMDAw
MCBuIAowMDAwMjAxODUyIDAwMDAwIG4gCjAwMDAyMDEyMDMgMDAwMDAgbiAKMDAwMDIwMTEyMyAw
MDAwMCBuIAowMDAwMjAxNDQ2IDAwMDAwIG4gCjAwMDAyMDEzNjYgMDAwMDAgbiAKMDAwMDIwMTY4
OSAwMDAwMCBuIAowMDAwMjAxNjA5IDAwMDAwIG4gCjAwMDAyMDIxOTQgMDAwMDAgbiAKMDAwMDIw
MjAxNyAwMDAwMCBuIAowMDAwMjAxOTM3IDAwMDAwIG4gCjAwMDAyMDI5OTAgMDAwMDAgbiAKMDAw
MDIwMjM0MSAwMDAwMCBuIAowMDAwMjAyMjYxIDAwMDAwIG4gCjAwMDAyMDI1ODQgMDAwMDAgbiAK
MDAwMDIwMjUwNCAwMDAwMCBuIAowMDAwMjAyODI3IDAwMDAwIG4gCjAwMDAyMDI3NDcgMDAwMDAg
biAKMDAwMDIwMzc5MSAwMDAwMCBuIAowMDAwMjAzMzExIDAwMDAwIG4gCjAwMDAyMDMzOTEgMDAw
MDAgbiAKMDAwMDIwMzQ3MSAwMDAwMCBuIAowMDAwMjAzNTUxIDAwMDAwIG4gCjAwMDAyMDM2MzEg
MDAwMDAgbiAKMDAwMDIwMzcxMSAwMDAwMCBuIAowMDAwMjAzOTc5IDAwMDAwIG4gCjAwMDAyMDM4
OTkgMDAwMDAgbiAKMDAwMDIwNDE0MCAwMDAwMCBuIAowMDAwMjA0MDYwIDAwMDAwIG4gCjAwMDAy
MDQyODYgMDAwMDAgbiAKMDAwMDIwNDIwNiAwMDAwMCBuIAowMDAwMjA0MzYwIDAwMDAwIG4gCjAw
MDAyMDQ0MzkgMDAwMDAgbiAKMDAwMDIwNDU5OCAwMDAwMCBuIAowMDAwMjA0NTE4IDAwMDAwIG4g
CjAwMDAyMDQ2NzIgMDAwMDAgbiAKMDAwMDIwNDc1MSAwMDAwMCBuIAowMDAwMjA0OTEwIDAwMDAw
IG4gCjAwMDAyMDQ4MzAgMDAwMDAgbiAKMDAwMDIwNDk4NCAwMDAwMCBuIAowMDAwMjA1MDYzIDAw
MDAwIG4gCjAwMDAyMDUyMjQgMDAwMDAgbiAKMDAwMDIwNTE0MyAwMDAwMCBuIAowMDAwMjA1Mjk4
IDAwMDAwIG4gCjAwMDAyMDUzNzggMDAwMDAgbiAKMDAwMDIwNTUzOSAwMDAwMCBuIAowMDAwMjA1
NDU4IDAwMDAwIG4gCjAwMDAyMDU2MTMgMDAwMDAgbiAKMDAwMDIwNTY5MyAwMDAwMCBuIAowMDAw
MjA3MDY1IDAwMDAwIG4gCjAwMDAyMDYwMTAgMDAwMDAgbiAKMDAwMDIwNTc3MyAwMDAwMCBuIAow
MDAwMjA1ODQ4IDAwMDAwIG4gCjAwMDAyMDU5MjkgMDAwMDAgbiAKMDAwMDIwNjMzMyAwMDAwMCBu
IAowMDAwMjA2MDk2IDAwMDAwIG4gCjAwMDAyMDYxNzEgMDAwMDAgbiAKMDAwMDIwNjI1MiAwMDAw
MCBuIAowMDAwMjA2NjU2IDAwMDAwIG4gCjAwMDAyMDY0MTkgMDAwMDAgbiAKMDAwMDIwNjQ5NCAw
MDAwMCBuIAowMDAwMjA2NTc1IDAwMDAwIG4gCjAwMDAyMDY5NzkgMDAwMDAgbiAKMDAwMDIwNjc0
MiAwMDAwMCBuIAowMDAwMjA2ODE3IDAwMDAwIG4gCjAwMDAyMDY4OTggMDAwMDAgbiAKMDAwMDIw
NzI3NyAwMDAwMCBuIAowMDAwMjA3MTk2IDAwMDAwIG4gCjAwMDAyMDg5NzQgMDAwMDAgbiAKMDAw
MDIwNzU5NiAwMDAwMCBuIAowMDAwMjA3MzU5IDAwMDAwIG4gCjAwMDAyMDc0MzQgMDAwMDAgbiAK
MDAwMDIwNzUxNSAwMDAwMCBuIAowMDAwMjA3OTE5IDAwMDAwIG4gCjAwMDAyMDc2ODIgMDAwMDAg
biAKMDAwMDIwNzc1NyAwMDAwMCBuIAowMDAwMjA3ODM4IDAwMDAwIG4gCjAwMDAyMDgyNDIgMDAw
MDAgbiAKMDAwMDIwODAwNSAwMDAwMCBuIAowMDAwMjA4MDgwIDAwMDAwIG4gCjAwMDAyMDgxNjEg
MDAwMDAgbiAKMDAwMDIwODU2NSAwMDAwMCBuIAowMDAwMjA4MzI4IDAwMDAwIG4gCjAwMDAyMDg0
MDMgMDAwMDAgbiAKMDAwMDIwODQ4NCAwMDAwMCBuIAowMDAwMjA4ODg4IDAwMDAwIG4gCjAwMDAy
MDg2NTEgMDAwMDAgbiAKMDAwMDIwODcyNiAwMDAwMCBuIAowMDAwMjA4ODA3IDAwMDAwIG4gCjAw
MDAyMDkxOTQgMDAwMDAgbiAKMDAwMDIwOTExMyAwMDAwMCBuIAowMDAwMjA5MzU3IDAwMDAwIG4g
CjAwMDAyMDkyNzYgMDAwMDAgbiAKMDAwMDIwOTc0NiAwMDAwMCBuIAowMDAwMjA5NDIzIDAwMDAw
IG4gCjAwMDAyMDk2NjMgMDAwMDAgbiAKMDAwMDIwOTUwMSAwMDAwMCBuIAowMDAwMjA5NTgyIDAw
MDAwIG4gCjAwMDAyMTAxNTAgMDAwMDAgbiAKMDAwMDIwOTgyNyAwMDAwMCBuIAowMDAwMjEwMDY3
IDAwMDAwIG4gCjAwMDAyMDk5MDUgMDAwMDAgbiAKMDAwMDIwOTk4NiAwMDAwMCBuIAowMDAwMjEw
NTU0IDAwMDAwIG4gCjAwMDAyMTAyMzEgMDAwMDAgbiAKMDAwMDIxMDQ3MSAwMDAwMCBuIAowMDAw
MjEwMzA5IDAwMDAwIG4gCjAwMDAyMTAzOTAgMDAwMDAgbiAKMDAwMDIxMDcxNiAwMDAwMCBuIAow
MDAwMjEwNjM1IDAwMDAwIG4gCjAwMDAyMTA4NjMgMDAwMDAgbiAKMDAwMDIxMDc4MiAwMDAwMCBu
IAowMDAwMjExMTg4IDAwMDAwIG4gCjAwMDAyMTA5NDUgMDAwMDAgbiAKMDAwMDIxMTAyNiAwMDAw
MCBuIAowMDAwMjExMTA3IDAwMDAwIG4gCjAwMDAyMTkyODAgMDAwMDAgbiAKMDAwMDIxMjg3NCAw
MDAwMCBuIAowMDAwMjExMzUzIDAwMDAwIG4gCjAwMDAyMTEyNzIgMDAwMDAgbiAKMDAwMDIxMTYy
MCAwMDAwMCBuIAowMDAwMjExNTM5IDAwMDAwIG4gCjAwMDAyMTE4ODcgMDAwMDAgbiAKMDAwMDIx
MTgwNiAwMDAwMCBuIAowMDAwMjEyMTU0IDAwMDAwIG4gCjAwMDAyMTIwNzMgMDAwMDAgbiAKMDAw
MDIxMjQyMSAwMDAwMCBuIAowMDAwMjEyMzQwIDAwMDAwIG4gCjAwMDAyMTI2ODggMDAwMDAgbiAK
MDAwMDIxMjYwNyAwMDAwMCBuIAowMDAwMjE0NDQ4IDAwMDAwIG4gCjAwMDAyMTMwNjUgMDAwMDAg
biAKMDAwMDIxMjk4NCAwMDAwMCBuIAowMDAwMjEzMzA5IDAwMDAwIG4gCjAwMDAyMTMyMjggMDAw
MDAgbiAKMDAwMDIxMzU1MyAwMDAwMCBuIAowMDAwMjEzNDcyIDAwMDAwIG4gCjAwMDAyMTM3OTcg
MDAwMDAgbiAKMDAwMDIxMzcxNiAwMDAwMCBuIAowMDAwMjE0MDQxIDAwMDAwIG4gCjAwMDAyMTM5
NjAgMDAwMDAgbiAKMDAwMDIxNDI4NSAwMDAwMCBuIAowMDAwMjE0MjA0IDAwMDAwIG4gCjAwMDAy
MTYwMjIgMDAwMDAgbiAKMDAwMDIxNDYzOSAwMDAwMCBuIAowMDAwMjE0NTU4IDAwMDAwIG4gCjAw
MDAyMTQ4ODMgMDAwMDAgbiAKMDAwMDIxNDgwMiAwMDAwMCBuIAowMDAwMjE1MTI3IDAwMDAwIG4g
CjAwMDAyMTUwNDYgMDAwMDAgbiAKMDAwMDIxNTM3MSAwMDAwMCBuIAowMDAwMjE1MjkwIDAwMDAw
IG4gCjAwMDAyMTU2MTUgMDAwMDAgbiAKMDAwMDIxNTUzNCAwMDAwMCBuIAowMDAwMjE1ODU5IDAw
MDAwIG4gCjAwMDAyMTU3NzggMDAwMDAgbiAKMDAwMDIxNzU5NiAwMDAwMCBuIAowMDAwMjE2MjEz
IDAwMDAwIG4gCjAwMDAyMTYxMzIgMDAwMDAgbiAKMDAwMDIxNjQ1NyAwMDAwMCBuIAowMDAwMjE2
Mzc2IDAwMDAwIG4gCjAwMDAyMTY3MDEgMDAwMDAgbiAKMDAwMDIxNjYyMCAwMDAwMCBuIAowMDAw
MjE2OTQ1IDAwMDAwIG4gCjAwMDAyMTY4NjQgMDAwMDAgbiAKMDAwMDIxNzE4OSAwMDAwMCBuIAow
MDAwMjE3MTA4IDAwMDAwIG4gCjAwMDAyMTc0MzMgMDAwMDAgbiAKMDAwMDIxNzM1MiAwMDAwMCBu
IAowMDAwMjE5MTcwIDAwMDAwIG4gCjAwMDAyMTc3ODcgMDAwMDAgbiAKMDAwMDIxNzcwNiAwMDAw
MCBuIAowMDAwMjE4MDMxIDAwMDAwIG4gCjAwMDAyMTc5NTAgMDAwMDAgbiAKMDAwMDIxODI3NSAw
MDAwMCBuIAowMDAwMjE4MTk0IDAwMDAwIG4gCjAwMDAyMTg1MTkgMDAwMDAgbiAKMDAwMDIxODQz
OCAwMDAwMCBuIAowMDAwMjE4NzYzIDAwMDAwIG4gCjAwMDAyMTg2ODIgMDAwMDAgbiAKMDAwMDIx
OTAwNyAwMDAwMCBuIAowMDAwMjE4OTI2IDAwMDAwIG4gCjAwMDAyMjE2OTEgMDAwMDAgbiAKMDAw
MDIxOTYzNCAwMDAwMCBuIAowMDAwMjE5Mzk3IDAwMDAwIG4gCjAwMDAyMTk0NzIgMDAwMDAgbiAK
MDAwMDIxOTU1MyAwMDAwMCBuIAowMDAwMjE5OTU3IDAwMDAwIG4gCjAwMDAyMTk3MjAgMDAwMDAg
biAKMDAwMDIxOTc5NSAwMDAwMCBuIAowMDAwMjE5ODc2IDAwMDAwIG4gCjAwMDAyMjAyODAgMDAw
MDAgbiAKMDAwMDIyMDA0MyAwMDAwMCBuIAowMDAwMjIwMTE4IDAwMDAwIG4gCjAwMDAyMjAxOTkg
MDAwMDAgbiAKMDAwMDIyMDc2NSAwMDAwMCBuIAowMDAwMjIwMzY2IDAwMDAwIG4gCjAwMDAyMjA0
NDEgMDAwMDAgbiAKMDAwMDIyMDUyMiAwMDAwMCBuIAowMDAwMjIwNjAzIDAwMDAwIG4gCjAwMDAy
MjA2ODQgMDAwMDAgbiAKMDAwMDIyMTEwNCAwMDAwMCBuIAowMDAwMjIwODY3IDAwMDAwIG4gCjAw
MDAyMjA5NDIgMDAwMDAgbiAKMDAwMDIyMTAyMyAwMDAwMCBuIAowMDAwMjIxNTg5IDAwMDAwIG4g
CjAwMDAyMjExOTAgMDAwMDAgbiAKMDAwMDIyMTI2NSAwMDAwMCBuIAowMDAwMjIxMzQ2IDAwMDAw
IG4gCjAwMDAyMjE0MjcgMDAwMDAgbiAKMDAwMDIyMTUwOCAwMDAwMCBuIAowMDAwMjIxOTE5IDAw
MDAwIG4gCjAwMDAyMjE4MzggMDAwMDAgbiAKMDAwMDIyMjA4MiAwMDAwMCBuIAowMDAwMjIyMDAx
IDAwMDAwIG4gCjAwMDAyNDIzMDYgMDAwMDAgbiAKMDAwMDIyNTA5NSAwMDAwMCBuIAowMDAwMjIy
MjI5IDAwMDAwIG4gCjAwMDAyMjIxNDggMDAwMDAgbiAKMDAwMDIyMjQ5NiAwMDAwMCBuIAowMDAw
MjIyNDE1IDAwMDAwIG4gCjAwMDAyMjI3NjQgMDAwMDAgbiAKMDAwMDIyMjY4MyAwMDAwMCBuIAow
MDAwMjIzMDMyIDAwMDAwIG4gCjAwMDAyMjI5NTEgMDAwMDAgbiAKMDAwMDIyMzMwMCAwMDAwMCBu
IAowMDAwMjIzMjE5IDAwMDAwIG4gCjAwMDAyMjM1NjggMDAwMDAgbiAKMDAwMDIyMzQ4NyAwMDAw
MCBuIAowMDAwMjIzODM2IDAwMDAwIG4gCjAwMDAyMjM3NTUgMDAwMDAgbiAKMDAwMDIyNDEwNCAw
MDAwMCBuIAowMDAwMjI0MDIzIDAwMDAwIG4gCjAwMDAyMjQzNzIgMDAwMDAgbiAKMDAwMDIyNDI5
MSAwMDAwMCBuIAowMDAwMjI0NjQwIDAwMDAwIG4gCjAwMDAyMjQ1NTkgMDAwMDAgbiAKMDAwMDIy
NDkwOCAwMDAwMCBuIAowMDAwMjI0ODI3IDAwMDAwIG4gCjAwMDAyMjc5MzEgMDAwMDAgbiAKMDAw
MDIyNTMyNiAwMDAwMCBuIAowMDAwMjI1MjQ1IDAwMDAwIG4gCjAwMDAyMjU1NzAgMDAwMDAgbiAK
MDAwMDIyNTQ4OSAwMDAwMCBuIAowMDAwMjI1ODE0IDAwMDAwIG4gCjAwMDAyMjU3MzMgMDAwMDAg
biAKMDAwMDIyNjA1OCAwMDAwMCBuIAowMDAwMjI1OTc3IDAwMDAwIG4gCjAwMDAyMjYzMDIgMDAw
MDAgbiAKMDAwMDIyNjIyMSAwMDAwMCBuIAowMDAwMjI2NTQ2IDAwMDAwIG4gCjAwMDAyMjY0NjUg
MDAwMDAgbiAKMDAwMDIyNjc5MCAwMDAwMCBuIAowMDAwMjI2NzA5IDAwMDAwIG4gCjAwMDAyMjcw
MzQgMDAwMDAgbiAKMDAwMDIyNjk1MyAwMDAwMCBuIAowMDAwMjI3Mjc4IDAwMDAwIG4gCjAwMDAy
MjcxOTcgMDAwMDAgbiAKMDAwMDIyNzUyMyAwMDAwMCBuIAowMDAwMjI3NDQxIDAwMDAwIG4gCjAw
MDAyMjc3NjggMDAwMDAgbiAKMDAwMDIyNzY4NiAwMDAwMCBuIAowMDAwMjMwNzc2IDAwMDAwIG4g
CjAwMDAyMjgxNjMgMDAwMDAgbiAKMDAwMDIyODA4MSAwMDAwMCBuIAowMDAwMjI4NDA4IDAwMDAw
IG4gCjAwMDAyMjgzMjYgMDAwMDAgbiAKMDAwMDIyODY1MyAwMDAwMCBuIAowMDAwMjI4NTcxIDAw
MDAwIG4gCjAwMDAyMjg4OTggMDAwMDAgbiAKMDAwMDIyODgxNiAwMDAwMCBuIAowMDAwMjI5MTQz
IDAwMDAwIG4gCjAwMDAyMjkwNjEgMDAwMDAgbiAKMDAwMDIyOTM4OCAwMDAwMCBuIAowMDAwMjI5
MzA2IDAwMDAwIG4gCjAwMDAyMjk2MzMgMDAwMDAgbiAKMDAwMDIyOTU1MSAwMDAwMCBuIAowMDAw
MjI5ODc4IDAwMDAwIG4gCjAwMDAyMjk3OTYgMDAwMDAgbiAKMDAwMDIzMDEyMyAwMDAwMCBuIAow
MDAwMjMwMDQxIDAwMDAwIG4gCjAwMDAyMzAzNjggMDAwMDAgbiAKMDAwMDIzMDI4NiAwMDAwMCBu
IAowMDAwMjMwNjEzIDAwMDAwIG4gCjAwMDAyMzA1MzEgMDAwMDAgbiAKMDAwMDIzMzYyMSAwMDAw
MCBuIAowMDAwMjMxMDA4IDAwMDAwIG4gCjAwMDAyMzA5MjYgMDAwMDAgbiAKMDAwMDIzMTI1MyAw
MDAwMCBuIAowMDAwMjMxMTcxIDAwMDAwIG4gCjAwMDAyMzE0OTggMDAwMDAgbiAKMDAwMDIzMTQx
NiAwMDAwMCBuIAowMDAwMjMxNzQzIDAwMDAwIG4gCjAwMDAyMzE2NjEgMDAwMDAgbiAKMDAwMDIz
MTk4OCAwMDAwMCBuIAowMDAwMjMxOTA2IDAwMDAwIG4gCjAwMDAyMzIyMzMgMDAwMDAgbiAKMDAw
MDIzMjE1MSAwMDAwMCBuIAowMDAwMjMyNDc4IDAwMDAwIG4gCjAwMDAyMzIzOTYgMDAwMDAgbiAK
MDAwMDIzMjcyMyAwMDAwMCBuIAowMDAwMjMyNjQxIDAwMDAwIG4gCjAwMDAyMzI5NjggMDAwMDAg
biAKMDAwMDIzMjg4NiAwMDAwMCBuIAowMDAwMjMzMjEzIDAwMDAwIG4gCjAwMDAyMzMxMzEgMDAw
MDAgbiAKMDAwMDIzMzQ1OCAwMDAwMCBuIAowMDAwMjMzMzc2IDAwMDAwIG4gCjAwMDAyMzY0NjYg
MDAwMDAgbiAKMDAwMDIzMzg1MyAwMDAwMCBuIAowMDAwMjMzNzcxIDAwMDAwIG4gCjAwMDAyMzQw
OTggMDAwMDAgbiAKMDAwMDIzNDAxNiAwMDAwMCBuIAowMDAwMjM0MzQzIDAwMDAwIG4gCjAwMDAy
MzQyNjEgMDAwMDAgbiAKMDAwMDIzNDU4OCAwMDAwMCBuIAowMDAwMjM0NTA2IDAwMDAwIG4gCjAw
MDAyMzQ4MzMgMDAwMDAgbiAKMDAwMDIzNDc1MSAwMDAwMCBuIAowMDAwMjM1MDc4IDAwMDAwIG4g
CjAwMDAyMzQ5OTYgMDAwMDAgbiAKMDAwMDIzNTMyMyAwMDAwMCBuIAowMDAwMjM1MjQxIDAwMDAw
IG4gCjAwMDAyMzU1NjggMDAwMDAgbiAKMDAwMDIzNTQ4NiAwMDAwMCBuIAowMDAwMjM1ODEzIDAw
MDAwIG4gCjAwMDAyMzU3MzEgMDAwMDAgbiAKMDAwMDIzNjA1OCAwMDAwMCBuIAowMDAwMjM1OTc2
IDAwMDAwIG4gCjAwMDAyMzYzMDMgMDAwMDAgbiAKMDAwMDIzNjIyMSAwMDAwMCBuIAowMDAwMjM5
MzExIDAwMDAwIG4gCjAwMDAyMzY2OTggMDAwMDAgbiAKMDAwMDIzNjYxNiAwMDAwMCBuIAowMDAw
MjM2OTQzIDAwMDAwIG4gCjAwMDAyMzY4NjEgMDAwMDAgbiAKMDAwMDIzNzE4OCAwMDAwMCBuIAow
MDAwMjM3MTA2IDAwMDAwIG4gCjAwMDAyMzc0MzMgMDAwMDAgbiAKMDAwMDIzNzM1MSAwMDAwMCBu
IAowMDAwMjM3Njc4IDAwMDAwIG4gCjAwMDAyMzc1OTYgMDAwMDAgbiAKMDAwMDIzNzkyMyAwMDAw
MCBuIAowMDAwMjM3ODQxIDAwMDAwIG4gCjAwMDAyMzgxNjggMDAwMDAgbiAKMDAwMDIzODA4NiAw
MDAwMCBuIAowMDAwMjM4NDEzIDAwMDAwIG4gCjAwMDAyMzgzMzEgMDAwMDAgbiAKMDAwMDIzODY1
OCAwMDAwMCBuIAowMDAwMjM4NTc2IDAwMDAwIG4gCjAwMDAyMzg5MDMgMDAwMDAgbiAKMDAwMDIz
ODgyMSAwMDAwMCBuIAowMDAwMjM5MTQ4IDAwMDAwIG4gCjAwMDAyMzkwNjYgMDAwMDAgbiAKMDAw
MDI0MjE1NiAwMDAwMCBuIAowMDAwMjM5NTQzIDAwMDAwIG4gCjAwMDAyMzk0NjEgMDAwMDAgbiAK
MDAwMDIzOTc4OCAwMDAwMCBuIAowMDAwMjM5NzA2IDAwMDAwIG4gCjAwMDAyNDAwMzMgMDAwMDAg
biAKMDAwMDIzOTk1MSAwMDAwMCBuIAowMDAwMjQwMjc4IDAwMDAwIG4gCjAwMDAyNDAxOTYgMDAw
MDAgbiAKMDAwMDI0MDUyMyAwMDAwMCBuIAowMDAwMjQwNDQxIDAwMDAwIG4gCjAwMDAyNDA3Njgg
MDAwMDAgbiAKMDAwMDI0MDY4NiAwMDAwMCBuIAowMDAwMjQxMDEzIDAwMDAwIG4gCjAwMDAyNDA5
MzEgMDAwMDAgbiAKMDAwMDI0MTI1OCAwMDAwMCBuIAowMDAwMjQxMTc2IDAwMDAwIG4gCjAwMDAy
NDE1MDMgMDAwMDAgbiAKMDAwMDI0MTQyMSAwMDAwMCBuIAowMDAwMjQxNzQ4IDAwMDAwIG4gCjAw
MDAyNDE2NjYgMDAwMDAgbiAKMDAwMDI0MTk5MyAwMDAwMCBuIAowMDAwMjQxOTExIDAwMDAwIG4g
CjAwMDAyNDI1MjIgMDAwMDAgbiAKMDAwMDI0MjQ0MCAwMDAwMCBuIAowMDAwMjQyNjg3IDAwMDAw
IG4gCjAwMDAyNDI2MDUgMDAwMDAgbiAKMDAwMDI0MjkxNyAwMDAwMCBuIAowMDAwMjQyNzUzIDAw
MDAwIG4gCjAwMDAyNDI4MzUgMDAwMDAgbiAKMDAwMDI0MzA3NSAwMDAwMCBuIAowMDAwMjQyOTkz
IDAwMDAwIG4gCjAwMDAyNDMyMjEgMDAwMDAgbiAKMDAwMDI0MzE0MSAwMDAwMCBuIAowMDAwMjQz
NzM5IDAwMDAwIG4gCjAwMDAyNDQwMzEgMDAwMDAgbiAKMDAwMDI0NDM5NiAwMDAwMCBuIAowMDAw
MjQ0ODcxIDAwMDAwIG4gCjAwMDAyNDYxODYgMDAwMDAgbiAKMDAwMDI0NjIxMyAwMDAwMCBuIAow
MDAwMjQ2MzEwIDAwMDAwIG4gCjAwMDAyNDY4MzcgMDAwMDAgbiAKMDAwMDI0Njk4MyAwMDAwMCBu
IAowMDAwMjQ3MTgwIDAwMDAwIG4gCjAwMDAyNTg4MzYgMDAwMDAgbiAKMDAwMDI1OTA4OCAwMDAw
MCBuIAowMDAwMjU5OTk1IDAwMDAwIG4gCjAwMDAyNjA1NTkgMDAwMDAgbiAKMDAwMDI3NDA1NiAw
MDAwMCBuIAowMDAwMjc0MzAyIDAwMDAwIG4gCjAwMDAyNzUzMzEgMDAwMDAgbiAKdHJhaWxlcgo8
PC9TaXplIDU0NgovUm9vdCA1MzcgMCBSCi9JbmZvIDEgMCBSPj4Kc3RhcnR4cmVmCjI3NTg4NAol
JUVPRgo=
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
