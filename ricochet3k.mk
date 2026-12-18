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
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
CKal3UwAAAAASUVORK5CYII=
endef

define RICOCHET3K_MANUAL_B64
JVBERi0xLjQKJdPr6eEKMSAwIG9iago8PC9UaXRsZSAoUmljb2NoZVQzSyBtYW51YWwpCi9DcmVh
dG9yIChNb3ppbGxhLzUuMCBcKFgxMTsgTGludXggeDg2XzY0XCkgQXBwbGVXZWJLaXQvNTM3LjM2
IFwoS0hUTUwsIGxpa2UgR2Vja29cKSBIZWFkbGVzc0Nocm9tZS8xNTguMC4wLjAgU2FmYXJpLzUz
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU4KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjE4
MDgyNDE4KzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTgwODI0MTgrMDAnMDAnKT4+CmVuZG9i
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
b2RlCi9MZW5ndGggNzA5Mz4+IHN0cmVhbQp4nO1dW68ct5F+n1/Rj7sBlmKxeAUEA9KR5CywCWBH
QPbVURwlC8lZKzawP3/Bnr6Q0/1pWD19ZkbyCYLkiD3NJovFun4sKsOp/0+nO939hyr+GS2pRCnF
7t3Hw88H8k554zpyrMi4zpBNyutkOzZklLMxdp9+PPz5d91Ph58PrIhcssb0/c7/Ou3l3ceDio46
FWI0nfI2UPf9t92i7dP7w7NvuXv/r8Oz35vu+fNnf3j4z1ed7r755uWrh4PunDadT7qjPIa/HVRy
JnUqceBOJW36Pk/bPr0/vP7Dw+HZ299PHdLcIemONHXGHXs8/aUZfpl/k39rTIS/5eG3bFL/W/Zz
v9Qpm//7/bfd+Oc0rldTD3YeF7t+ovP7NL1O4G03vZ18/baK0XOnYrKUaZLikfinjVOfP/zlw49T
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
aRhz/dxTmZbqIS7TYteVxsaiQ6M0xEoa4ipqmmjkuYPOCx48zr/EMQ0sVogk0ZjP6vPi49OaOBVS
DDFLuZzSIYmVD1QABh/nN3TiDYps44elx8mYuHFYifr1LCvjBSOGo9bVcboxfDefV4as8RlkMWHq
Y4kkF6wPFcHUoxaP5aZYAT1QoqUGz2LwmhitaYAs5XFEeDuKo5tweAo0IHfyzbqg6neapSWOu8RW
qpyuFjNruFeQXpKDAJBewpzQLKSUkmXTcmD1C8GDvYJE7ykBvdAcQZZNEz7ZCCru02QrTrGQ6sKz
heS+2MiGjHzgeUNzNLqukPUsV3qraEGVU9ckV1KgvBQrh8TqbJL1usxO6I9g6YHxyk3sT5NB14YC
ahS2BfMrr+OkmtJH204cMxeC8I58yHSlPLBcHpFzwJ1FOgZ+CvvS8qCmo6yJxDdltA2gwEGz7yq+
qNycTdLe1AYUhr1TosUxTmxnx/iWdtHFDfzDwx+ebP//B5VOP1kKZW5kc3RyZWFtCmVuZG9iagox
MiAwIG9iago8PC9DQSAxCi9jYSAxCi9MQyAwCi9MSiAwCi9MVyAxCi9NTCA0Ci9TQSB0cnVlCi9C
TSAvTm9ybWFsPj4KZW5kb2JqCjEzIDAgb2JqCjw8L0NBIDEKL2NhIDEKL0xDIDAKL0xKIDAKL0xX
IDIuNQovTUwgNAovU0EgdHJ1ZQovQk0gL05vcm1hbD4+CmVuZG9iagoxNCAwIG9iago8PC9UeXBl
IC9YT2JqZWN0Ci9TdWJ0eXBlIC9JbWFnZQovV2lkdGggNDgwCi9IZWlnaHQgMjY3Ci9Db2xvclNw
YWNlIFsvSUNDQmFzZWQgNyAwIFJdCi9CaXRzUGVyQ29tcG9uZW50IDgKL0ZpbHRlciAvRENURGVj
b2RlCi9Db2xvclRyYW5zZm9ybSAwCi9MZW5ndGggMzg2NDA+PiBzdHJlYW0K/9j/4AAQSkZJRgAB
AQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRER
GCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAELAeADASIAAhEBAxEB/8QAHQAA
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
vqjP70eXEZCxDI9Q1cVuF6tuIeFf6WY/ehu7xT4ZE6cQcK/0ux+9HmJGQYoVz0xe4ocNlEgY+wuR
/wAby/78MZvidw9Q2pTeOMLukbD3ywP9In9kebkZBigudd8ZvaDosvS5mmYOqbdSq8whbJnGkKRL
yKToVIJsVrsdFC4uL+kcozboW2s8zOpRuSVXJN9TDKMhpJA2f//ZCmVuZHN0cmVhbQplbmRvYmoK
MTUgMCBvYmoKPDwvVHlwZSAvWE9iamVjdAovU3VidHlwZSAvSW1hZ2UKL1dpZHRoIDQ4MAovSGVp
Z2h0IDI2OAovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVudCA4
Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDQwMjQzPj4gc3Ry
ZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMFBAQEBQUFBgcMCAcHBwcPCwsJDBEP
EhIRDxERExYcFxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e/9sAQwEFBQUHBgcOCAgOHhQRFB4e
Hh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e/8AAEQgBDAHg
AwEiAAIRAQMRAf/EAB0AAAAGAwEAAAAAAAAAAAAAAAECAwUGBwAECAn/xABhEAABAgQEAwUDBgcJ
CQsNAQABAgMABAURBhIhMQcTQRQiMlFhFUJxCBYjUoGRFyQzocHR0iUmNENTYnKisTU2RIKSlLPC
8Cc3RmV1hIWTleHxGEVVVmNkc3SDo6SytMP/xAAaAQADAQEBAQAAAAAAAAAAAAAAAQIDBAUG/8QA
NxEAAgECBAMGBAUDBQEAAAAAAAECAxESITFRBBNBFDJSYZGhBSJx4RUjgcHwM1OxJEJigtE0/9oA
DAMBAAIRAxEAPwDkzDdEna9U5Wl0uWMzOzCglttKb3J6k9AOpi/8J/JlYmWT7fxNy30WDrchLhaE
HqnOu1yPQQj8l7DoRQvbDalNz1YmfZzLyd2GkpzuKHrZKvuEdOSzTcuw2wwMrbSAhAvsALCE5WyR
ajlcpJv5MGBwO9XK2on+a0P0QY/JgwTawrdZHxQ1+zF3hRA6QZJVmII0+MS5sqxRKvkuYRVonEVX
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
AhtNycqQLAXOuwhvrVVl5N5mlomW2qrPtuCQStClJUsCwJIBAAJG8PQb1FtfjDDibDL9YqUlPsVl
dNXJtupGSXCyortYg5gUkWvChZy+YHdLI00YQp1UlEzGKpCVnKs8yGpp6XfdQhQSslISApI006RJ
JRptlDLDScrTaEoSm50SBYC+8RhWEK8qX5acf1UEsJazBhV8wczFY+l6ju/Dr0h2w9Q5umT01Nzt
cmqqXkpQ0l5CkhkDewK1b6X22jSea736Cjl0I5waS18z3uUZVSVVB1RLGfLfKi/j1v8AmiI8UkS6
sVVsKfpoV2CXzB/nZgMyN8gI8ttdonHCGXdZwepLyZtKjOukiZZ5Shonpc6esRHiZLTa8V1tUu3U
yhyRl0jkyZWkm6CcpvqfMfGOqjL/AFFzCrflkcdblTU3UpfpZ/diVvZMxcHlq/m7+XTzjQkm5XJL
WmaQLt1AhWSY2y2Pu/ff7IfnZOeVUlkN1pSRVpcj8SVlKQg3/wAXzMaklIVTkS6+RXUksz2pkVXH
dNuu/l5x6Skjms7jHPtSopjtpyj29kyoCiiYy25iSL929vLrffSHBxMuK44TM0wgYibI7r99Eq08
Pi3t09YVmZCrGSfHZsQFXs+WCckk4DcLFwPMgb+kbypKrrrKiqVrhaXXkuKV2VwAosQTse56xakh
WZFpRmXFOkfx6mG9Nn9Sh62vM27l7Cwv+mJOiQxHhLDLeMaZW6PLMz8lJyzL6G1LUQUpJBSpo6dw
2O+g2jSl6fXzISSVyWI8wp03cdjcvmuuw20V5eelokFAqlcorjyp+hYirbHYJRtmRmWneU2rKnMt
IKVAKGt9L6naIqybjlmXBZ5mUTF2Ip7FcnSpzEUo/KTFZmJJ5oSqUqcZGVPLuGgQqyjqCN94ZOLF
HpdGxFPU6liQp8q3h1JSw6HFkFUwSVXKVXF/M/ZFgPYmm3Zh2XRgGosrL8xLtzTbCwpspSLPJIaG
5Isb7jeK/dlMWv00uvy+L33lUgpUt1p9bhV2k925F81retvSMqCeO6WFf5Lm8rakq+T2E+3cRJS/
KuWZpwsylSSPolb3SNPLf7Iqtgt89m09IWzVQn6FYJ+gTp+T6dddRprFmYAqOIcOVOfcdw3iKpGe
ekWQHkPJS0MigpYu2dBpf13tEbRTcQhtv9zMV3T2+4LD3Vmyfc8/D67RrD5aspdGDd4pEl9sVKg/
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
1j98ZmV5n74MAsR6n/OnDCr5cR0lz+jOtn/WgU4goTnhrFPt/wDMtn9MeV9z5mMufMwsA8R6oOVu
ikhQqsmQFbCYRr+eDJrdIIP7oypt05yP1x5W3PmYy58zBgDEeq7dYpQFkT8s4SrUB5Pdv9sbTdTp
q1ZG5+XCgdbrAjygS44nwuKHwMGEzMA3D7oP9Mw8AYj1pRP0/btrB1+uIXTNyKlC06xb+lHkkJ6d
G05MD/6p/XBvaNQH+HTX/Wq/XBgDEeuKXZUjuzLKvgq8HzMnZ1HxjyNRVaog3RUpxJ9H1D9MKprt
bT4azUR8Jlf64eEWI9bbNkaLQNPOE1hHRST8I8mhiTEQ2r1VH/PHP1wYYoxMNsRVcfCdc/XBhDEe
rroTbcffGm7lB0KY8sRizFQ2xNWv8+d/agRi7FY2xPWx/wA/d/ahYQxHqC8RmNjb4Q2VObTKMlzk
uuHokCw+1R0A9THml88MXf8ArTXP+0Hf2oQncS4inmCxO1+qzTSt0PTji0n7CYMAYjqf5R3GOnS9
BnMK4cqMrUKlUWVMTj0o8HGZJk6LQFbLWoZkm2w100EcmT1hkA9doQzrtbOq3xgFKUrxKJ+JiopJ
Cbuf/9kKZW5kc3RyZWFtCmVuZG9iagoxNiAwIG9iago8PC9UeXBlIC9YT2JqZWN0Ci9TdWJ0eXBl
IC9JbWFnZQovV2lkdGggNDgwCi9IZWlnaHQgMjcwCi9Db2xvclNwYWNlIFsvSUNDQmFzZWQgNyAw
IFJdCi9CaXRzUGVyQ29tcG9uZW50IDgKL0ZpbHRlciAvRENURGVjb2RlCi9Db2xvclRyYW5zZm9y
bSAwCi9MZW5ndGggMzkyODM+PiBzdHJlYW0K/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQE
AwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBwe
Hx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHh4eHh7/wAARCAEOAeADASIAAhEBAxEB/8QAHQAAAQMFAQAAAAAAAAAAAAAABgID
BwABBAUICf/EAF0QAAECBAQDBQMIBQcFDAkFAQECAwAEBREGEiExBxNBFCIyUWEVcYEIFiMzQlKR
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
827/mg958cw4FfOByMw7ySztzgfqG6fHpGPKXor8ckdZF+JYoc9h3NCdLz2fj2LzFpGkh8CG6E/o
YyZGqlmsh2+NfeE29Gs3hJnXIs4nZS7j5uOK726ZQbwv/ZUgWleuPb8Yj+t5cazmA0PNT4VvcYvv
E+NbvbAGeP3uJV4JZzUfM+tS+7owu9oz3/xVCtM3wl/aI7z5nRev3U/rFbE9XRlhoOZveTXX7+0U
X/EYSr6weRjmFx1JHlqQNAmXfu/04isuNFfRvM73YHK+C6vEriy/+X/oZKYQCmVuZHN0cmVhbQpl
bmRvYmoKMTkgMCBvYmoKPDwvRmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDEwNDMzPj4gc3Ry
ZWFtCnic7X1dryS5kd37/RX1aBvYHAa/CQwEdPdMaw1YC+zuAH7WjiV5DUn2ylrAP99gVZIZJPNU
Bquyq2/Pql8al1mZZJDBiOCJYMSiTbr+u6iLuvzdwv6MlpZEKcXLz396+7c38m7x2l3ImYW0u2iy
afEq2YvRpBdnY7z85Xdv//2/XP789m9vZiFyyWp9/e72V/nK3yWbzBKNzh9foqPLEmLUl8XbQJd/
+vVlaPvLH96++7W5/OH/vn339/ry/fff/ebTf/3hoi6/+tXHHz69qYshrS8+qQvlYfz+bUlOp8uS
TDCXJSl9/Wjf9pc/vP34m09v3/309/WLtH1Rq3AhZS7a3T7Z/1SvP82/WX+s4I/N+mNdf+w0/LFd
f2ycK18m+GO3/tg6v/7Y4DH79ccupvHLS4zeXJaYLOX5SfG2En1jnbXf/ssff1e/HNjEGX2duHUp
bvNzbavLo2ub06XtRu31d1TabkTlNlO/dxt7+7vcqwtjry6Mvbow9urC2KsLY6/t73KvcYfWuENr
3KE17tAad2iNPa1GxaHXW1vb67Wt6/X2u7bXa1vXa/e73Gv+Rd/rta3rNbf1vV5/1/Wa2/pe299J
ZcOVIZlgiBs3emPOEAxp+2JQ6pLwhqQilRLdfusd/m2RN5QnJP/Y4s1LVeKkdPzlKnG8vf3Y3flx
lThUvnyHviJxTFwnw98Zc5E41pp1GAH/uAgRp8qXsZCkssbO6/XHCf+4LJ8366K4dI7c00wHBe0y
Y6ycdl1+7fIilR1zXWTt8iKXputSNr+6LZh2ecHKFqLyq/r12+Tnpvqt2xTnF0PdU6r8qm7H23Tl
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
bv749/NfXx+/vftabm9vXu9/f1mg3N3tXu6H3XG4OWhBqE1PifRyfD/gU3anL0Hu5fhpuAUgvSvH
j4NVRtBGJ/T4d7kF0D4CrZpyR7FnQPYjQNUbNLG2AIcEUBsBqWidwOQZAB4BrtyNTzE9n7gfgV4N
Vbj3y85TH7JL8sidX21K5lqpNnDkyz4YRsAruiCHPJimzLlbY1lMkU0AgSpB25AHz+E2IULa0Ki0
5/eZqbQfeHXZrw5XZC47A5gG7u4ngKExa+igJj6UZlPorfV2GZCHCUBDCL7T/GA300qNXeQyF2g/
mUIhayFatjkocIqXFg6Z8yyqH+js1dcjp1XWDsQs3DYCWrv2ri1pYI+0eqouQuUO0mhJBGlyog4k
oEvd59Z6N7eG52vCtFzOlV6p4PmwlPkyMPFKqzmCNbtM6lUehud5RSHabRrD6osLmFx0UezhxLZL
26ifJYN1oSuZuDKVaUwMl1Cu1ZjY2ZXGOPDldmzTmGu48KQxHReGwj5oifniI95z8p5o5SqPrIhi
SR6pjxXhNDRqG+EgFBHu536Qi/AC6CwAqtjN/WxUTI5ne44Nkp579PFzFF0JQ6yu6PkirsJdKRyp
XUcfwzBYVvShIHA/R9FtPtIE4xwUcDtLH3Bc6BPnYF8JWZyD2MLedcicZ1FRm/ZgEWgYRSYtSdSS
TqGIQRnIQq1Up8y5IzZpl+mTE26X8Gqazg/HDY8A5ekR0HbzjGx6ephc3BrwmUDmnSEMCs6A9IQn
wC/dnUkmOlB3E9/yLMrkMl+kstUyj+owaYNzcxDf4GO1/ZhtOZLud9krJ58UcUzFlTfd7/LUsxby
zDihBgjhRs/EQnLZQuq8InHmxHubR5tu7i0p1Up/JMjMavVy3/Dczh/o2fKcdjZdDtKSbCMJxN0S
Z8V6M7wZHl7vh+9WrLT9CmVuZHN0cmVhbQplbmRvYmoKMiAwIG9iago8PC9UeXBlIC9QYWdlCi9S
ZXNvdXJjZXMgPDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0K
L0V4dEdTdGF0ZSA8PC9HMyAzIDAgUj4+Ci9YT2JqZWN0IDw8L1g2IDYgMCBSPj4KL0ZvbnQgPDwv
RjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4
XQovQ29udGVudHMgOCAwIFIKL1N0cnVjdFBhcmVudHMgMAovVGFicyAvUwovUGFyZW50IDIyIDAg
Uj4+CmVuZG9iago5IDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsv
UERGIC9UZXh0IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBS
Pj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5
OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTAgMCBSCi9TdHJ1Y3RQYXJlbnRzIDEKL1RhYnMgL1MK
L1BhcmVudCAyMiAwIFI+PgplbmRvYmoKMTEgMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2Vz
IDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3Rh
dGUgPDwvRzMgMyAwIFIKL0cxMiAxMiAwIFIKL0cxMyAxMyAwIFI+PgovWE9iamVjdCA8PC9YMTQg
MTQgMCBSCi9YMTUgMTUgMCBSCi9YMTYgMTYgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUg
MCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTcg
MCBSCi9TdHJ1Y3RQYXJlbnRzIDIKL1RhYnMgL1MKL1BhcmVudCAyMiAwIFI+PgplbmRvYmoKMTgg
MCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0lt
YWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFI+PgovRm9udCA8PC9G
NCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5OThd
Ci9Db250ZW50cyAxOSAwIFIKL1N0cnVjdFBhcmVudHMgMwovVGFicyAvUwovUGFyZW50IDIyIDAg
Uj4+CmVuZG9iagoyMCAwIG9iago8PC9UeXBlIC9QYWdlCi9SZXNvdXJjZXMgPDwvUHJvY1NldCBb
L1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0ZSA8PC9HMyAzIDAg
Uj4+Ci9Gb250IDw8L0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkx
OTk4XQovQ29udGVudHMgMjEgMCBSCi9TdHJ1Y3RQYXJlbnRzIDQKL1RhYnMgL1MKL1BhcmVudCAy
MiAwIFI+PgplbmRvYmoKMjIgMCBvYmoKPDwvVHlwZSAvUGFnZXMKL0NvdW50IDUKL0tpZHMgWzIg
MCBSIDkgMCBSIDExIDAgUiAxOCAwIFIgMjAgMCBSXT4+CmVuZG9iagoyNiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjUgMCBSCi9QZyAyIDAgUgovSyA3Pj4KZW5k
b2JqCjI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gxCi9QIDI0IDAgUgovSyAyNiAw
IFI+PgplbmRvYmoKMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI3IDAgUgovUGcgMiAwIFIKL0sgOD4+CmVuZG9iagoyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9LIDI4IDAgUj4+CmVuZG9iagozMCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkgMCBSCi9QZyAyIDAgUgovSyA5
Pj4KZW5kb2JqCjI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9L
IDMwIDAgUj4+CmVuZG9iagozMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1Ag
MzIgMCBSCi9QZyAyIDAgUgovSyAxMD4+CmVuZG9iagozNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAgUgovSyAxMT4+CmVuZG9iagozNSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIgMCBSCi9QZyAyIDAg
UgovSyAxMj4+CmVuZG9iagozMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAz
MSAwIFIKL0sgWzMzIDAgUiAzNCAwIFIgMzUgMCBSXT4+CmVuZG9iagozNyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzYgMCBSCi9QZyAyIDAgUgovSyAxMz4+CmVuZG9iagoz
OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzYgMCBSCi9QZyAy
IDAgUgovSyAxND4+CmVuZG9iagozOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25T
dHJ1Y3QKL1AgMzYgMCBSCi9QZyAyIDAgUgovSyAxNT4+CmVuZG9iago0MCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzYgMCBSCi9QZyAyIDAgUgovSyAxNj4+CmVu
ZG9iago0MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzYgMCBS
Ci9QZyAyIDAgUgovSyAxNz4+CmVuZG9iago0MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMzYgMCBSCi9QZyAyIDAgUgovSyAxOD4+CmVuZG9iago0MyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzYgMCBSCi9QZyAyIDAgUgovSyAx
OT4+CmVuZG9iagozNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzMSAwIFIK
L0sgWzM3IDAgUiAzOCAwIFIgMzkgMCBSIDQwIDAgUiA0MSAwIFIgNDIgMCBSIDQzIDAgUl0+Pgpl
bmRvYmoKMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTAovUCAyNCAwIFIKL0sgWzMy
IDAgUiAzNiAwIFJdCi9BIFs8PC9PIC9MaXN0Ci9MaXN0TnVtYmVyaW5nIC9EaXNjPj5dPj4KZW5k
b2JqCjQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NCAwIFIK
L1BnIDIgMCBSCi9LIDIwPj4KZW5kb2JqCjQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA0NCAwIFIKL1BnIDIgMCBSCi9LIDIxPj4KZW5kb2JqCjQ0IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9LIFs0NSAwIFIgNDYgMCBSXT4+CmVu
ZG9iago0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDcgMCBS
Ci9QZyAyIDAgUgovSyAyMj4+CmVuZG9iago0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9QCi9QIDI0IDAgUgovSyA0OCAwIFI+PgplbmRvYmoKNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvRmlndXJlCi9BbHQgKFJpY29jaGVUM0sgcGVkYWwpCi9QIDI0IDAgUgovUGcgMiAw
IFIKL0sgMjM+PgplbmRvYmoKNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDUwIDAgUgovUGcgMiAwIFIKL0sgMjQ+PgplbmRvYmoKNTAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvSDIKL1AgMjQgMCBSCi9QZyAyIDAgUgovSyBbMCA1MSAwIFJdPj4KZW5k
b2JqCjU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1NCAwIFIK
L1BnIDIgMCBSCi9LIDI1Pj4KZW5kb2JqCjU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RICi9QIDUzIDAgUgovUGcgMiAwIFIKL0sgWzEgNTUgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Nj
b3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XQovSUQgKG5vZGUwMDAwMDA0Mik+PgplbmRvYmoKNTcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU2IDAgUgovUGcgMiAwIFIKL0sgMjY+PgplbmRvYmoK
NTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgNTMgMCBSCi9QZyAyIDAgUgov
SyBbMiA1NyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMDQ0
KT4+CmVuZG9iago1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NTggMCBSCi9QZyAyIDAgUgovSyAyNz4+CmVuZG9iago1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9USAovUCA1MyAwIFIKL1BnIDIgMCBSCi9LIFszIDU5IDAgUl0KL0EgWzw8L08gL1Rh
YmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDAwNDYpPj4KZW5kb2JqCjUzIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbNTQgMCBSIDU2IDAgUiA1OCAwIFJd
Pj4KZW5kb2JqCjYyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2
MSAwIFIKL1BnIDIgMCBSCi9LIDI4Pj4KZW5kb2JqCjYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDYwIDAgUgovUGcgMiAwIFIKL0sgWzQgNjIgMCBSXQovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjYwIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyA2MSAwIFI+PgplbmRvYmoKNjUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY0IDAgUgovUGcgMiAwIFIKL0sgMjk+Pgpl
bmRvYmoKNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjMgMCBSCi9LIDY1
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjY3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA2NiAwIFIKL1BnIDIgMCBS
Ci9LIDMwPj4KZW5kb2JqCjY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDYz
IDAgUgovSyA2NyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjggMCBS
Ci9QZyAyIDAgUgovSyAzMT4+CmVuZG9iago2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA2MyAwIFIKL0sgNjkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIg
MCBSCi9LIFs2NCAwIFIgNjYgMCBSIDY4IDAgUl0+PgplbmRvYmoKNzIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDcxIDAgUgovUGcgMiAwIFIKL0sgMzI+PgplbmRv
YmoKNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzAgMCBSCi9LIDcyIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjc0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA3MyAwIFIKL1BnIDIgMCBSCi9L
IDMzPj4KZW5kb2JqCjczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDcwIDAg
UgovSyA3NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
ago3NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzUgMCBSCi9Q
ZyAyIDAgUgovSyAzND4+CmVuZG9iago3NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA3MCAwIFIKL0sgNzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBS
Ci9LIFs3MSAwIFIgNzMgMCBSIDc1IDAgUl0+PgplbmRvYmoKNzkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDc4IDAgUgovUGcgMiAwIFIKL0sgMzU+PgplbmRvYmoK
NzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzcgMCBSCi9LIDc5IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjgxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA4MCAwIFIKL1BnIDIgMCBSCi9LIDM2
Pj4KZW5kb2JqCjgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDc3IDAgUgov
SyA4MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODIgMCBSCi9QZyAy
IDAgUgovSyAzNz4+CmVuZG9iago4MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA3NyAwIFIKL0sgODMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKNzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9L
IFs3OCAwIFIgODAgMCBSIDgyIDAgUl0+PgplbmRvYmoKODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg1IDAgUgovUGcgMiAwIFIKL0sgMzg+PgplbmRvYmoKODUg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgODQgMCBSCi9QZyAyIDAgUgovSyBb
NSA4NiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDM+Pl0+PgplbmRvYmoK
ODQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIDg1IDAgUj4+
CmVuZG9iago4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgODgg
MCBSCi9QZyA5IDAgUgovSyA0Pj4KZW5kb2JqCjg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDg3IDAgUgovSyA4OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgOTAgMCBSCi9QZyA5IDAgUgovSyA1Pj4KZW5kb2JqCjkwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDg3IDAgUgovSyA5MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago5MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgOTIgMCBSCi9QZyA5IDAgUgovSyA2Pj4KZW5kb2JqCjkyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDg3IDAgUgovSyA5MyAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago4NyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIKL0sgWzg4IDAgUiA5MCAwIFIgOTIgMCBSXT4+CmVuZG9i
ago5NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgOTUgMCBSCi9Q
ZyA5IDAgUgovSyA3Pj4KZW5kb2JqCjk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDk0IDAgUgovSyA5NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
OTcgMCBSCi9QZyA5IDAgUgovSyA4Pj4KZW5kb2JqCjk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDk0IDAgUgovSyA5OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iagoxMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDk5IDAgUgovUGcgOSAwIFIKL0sgOT4+CmVuZG9iago5OSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5NCAwIFIKL0sgMTAwIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbOTUgMCBSIDk3IDAgUiA5OSAwIFJdPj4KZW5kb2JqCjEw
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTAyIDAgUgovUGcg
OSAwIFIKL0sgMTA+PgplbmRvYmoKMTAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDEwMSAwIFIKL0sgMTAzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjEwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTA0IDAgUgovUGcgOSAwIFIKL0sgMTE+PgplbmRvYmoKMTA0IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDEwMSAwIFIKL0sgMTA1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEwNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMTA2IDAgUgovUGcgOSAwIFIKL0sgMTI+PgplbmRvYmoKMTA2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEwMSAwIFIKL0sgMTA3IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEwMSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIKL0sgWzEwMiAwIFIgMTA0IDAgUiAxMDYg
MCBSXT4+CmVuZG9iagoxMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDEwOSAwIFIKL1BnIDkgMCBSCi9LIDEzPj4KZW5kb2JqCjEwOSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAxMDggMCBSCi9QZyA5IDAgUgovSyBbMCAxMTAgMCBSXQovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjEwOCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAwIFIKL0sgMTA5IDAgUj4+CmVuZG9iagoxMTMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExMiAwIFIKL1BnIDkg
MCBSCi9LIDE0Pj4KZW5kb2JqCjExMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAxMTEgMCBSCi9LIDExMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
MDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoxMTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDExNCAwIFIKL1BnIDkgMCBSCi9LIDE1Pj4KZW5kb2JqCjExNCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAxMTEgMCBSCi9LIDExNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDExNiAwIFIKL1BnIDkgMCBSCi9LIDE2Pj4KZW5kb2JqCjExOCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE2IDAgUgovUGcgOSAwIFIK
L0sgMTc+PgplbmRvYmoKMTE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAxMTYgMCBSCi9QZyA5IDAgUgovSyAxOD4+CmVuZG9iagoxMjAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExNiAwIFIKL1BnIDkgMCBSCi9LIDE5Pj4KZW5k
b2JqCjExNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMTEgMCBSCi9LIFsx
MTcgMCBSIDExOCAwIFIgMTE5IDAgUiAxMjAgMCBSXQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjExMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
UgovUCA1MiAwIFIKL0sgWzExMiAwIFIgMTE0IDAgUiAxMTYgMCBSXT4+CmVuZG9iagoxMjMgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEyMiAwIFIKL1BnIDkgMCBS
Ci9LIDIwPj4KZW5kb2JqCjEyMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAx
MjEgMCBSCi9LIDEyMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQy
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoxMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEy
NCAwIFIKL1BnIDkgMCBSCi9LIDIxPj4KZW5kb2JqCjEyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCAxMjEgMCBSCi9LIDEyNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDEyNiAwIFIKL1BnIDkgMCBSCi9LIDIyPj4KZW5kb2JqCjEyNiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMjEgMCBSCi9LIDEyNyAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMjEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVFIKL1AgNTIgMCBSCi9LIFsxMjIgMCBSIDEyNCAwIFIgMTI2IDAgUl0+
PgplbmRvYmoKMTMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
MjkgMCBSCi9QZyA5IDAgUgovSyAyMz4+CmVuZG9iagoxMjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTI4IDAgUgovSyAxMzAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMzEgMCBSCi9QZyA5IDAgUgovSyAyND4+CmVuZG9iagoxMzEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTI4IDAgUgovSyAxMzIgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTM0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMzMgMCBSCi9QZyA5IDAgUgovSyAyNT4+CmVu
ZG9iagoxMzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTI4IDAgUgovSyAx
MzQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTI4
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUyIDAgUgovSyBbMTI5IDAgUiAx
MzEgMCBSIDEzMyAwIFJdPj4KZW5kb2JqCjEzNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTM2IDAgUgovUGcgOSAwIFIKL0sgMjY+PgplbmRvYmoKMTM2IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEzNSAwIFIKL0sgMTM3IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzOSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTM4IDAgUgovUGcgOSAwIFIKL0sgMjc+Pgpl
bmRvYmoKMTM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEzNSAwIFIKL0sg
MTM5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE0
MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQwIDAgUgovUGcg
OSAwIFIKL0sgMjg+PgplbmRvYmoKMTQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDEzNSAwIFIKL0sgMTQxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjEzNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MiAw
IFIKL0sgWzEzNiAwIFIgMTM4IDAgUiAxNDAgMCBSXT4+CmVuZG9iagoxNDQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0MyAwIFIKL1BnIDkgMCBSCi9LIDI5Pj4K
ZW5kb2JqCjE0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxNDIgMCBSCi9L
IDE0NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagox
NDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE0NSAwIFIKL1Bn
IDkgMCBSCi9LIDMwPj4KZW5kb2JqCjE0NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCAxNDIgMCBSCi9LIDE0NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAw
MDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XT4+CmVuZG9iagoxNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDE0NyAwIFIKL1BnIDkgMCBSCi9LIDMxPj4KZW5kb2JqCjE0NyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCAxNDIgMCBSCi9LIDE0OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgNTIgMCBSCi9LIFsxNDMgMCBSIDE0NSAwIFIgMTQ3IDAgUl0+PgplbmRvYmoK
MTUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTAgMCBSCi9Q
ZyA5IDAgUgovSyAzMj4+CmVuZG9iagoxNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMTQ5IDAgUgovUGcgOSAwIFIKL0sgWzEgMTUxIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iagoxNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgNTIgMCBSCi9LIDE1MCAwIFI+PgplbmRvYmoKMTU0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTMgMCBSCi9QZyA5IDAgUgovSyAzMz4+CmVu
ZG9iagoxNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTUyIDAgUgovSyAx
NTQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTU2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTUgMCBSCi9QZyA5
IDAgUgovSyAzND4+CmVuZG9iagoxNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMTUyIDAgUgovSyAxNTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMTU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxNTcgMCBSCi9QZyA5IDAgUgovSyAzNT4+CmVuZG9iagoxNTcgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMTUyIDAgUgovSyAxNTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RSCi9QIDUyIDAgUgovSyBbMTUzIDAgUiAxNTUgMCBSIDE1NyAwIFJdPj4KZW5kb2JqCjUy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9QIDI0IDAgUgovUGcgMiAwIFIK
L0sgWzUzIDAgUiA2MCAwIFIgNjMgMCBSIDcwIDAgUiA3NyAwIFIgODQgMCBSIDYgODcgMCBSIDk0
IDAgUiAxMDEgMCBSIDEwOCAwIFIgMTExIDAgUiAxMjEgMCBSIDEyOCAwIFIgMTM1IDAgUiAxNDIg
MCBSIDE0OSAwIFIgPDwvVHlwZSAvTUNSCi9QZyA5IDAgUgovTUNJRCAyPj4gMTUyIDAgUl0+Pgpl
bmRvYmoKMTYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTkg
MCBSCi9QZyA5IDAgUgovSyAzNj4+CmVuZG9iagoxNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDE1OSAwIFIKL1BnIDkgMCBSCi9LIDM3Pj4KZW5kb2JqCjE2MiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU5IDAgUgovUGcgOSAw
IFIKL0sgMzg+PgplbmRvYmoKMTYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAxNTkgMCBSCi9QZyA5IDAgUgovSyAzOT4+CmVuZG9iagoxNjQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1OSAwIFIKL1BnIDkgMCBSCi9LIDQwPj4K
ZW5kb2JqCjE2NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU5
IDAgUgovUGcgOSAwIFIKL0sgNDE+PgplbmRvYmoKMTU5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1AKL1AgMjQgMCBSCi9LIFsxNjAgMCBSIDE2MSAwIFIgMTYyIDAgUiAxNjMgMCBSIDE2
NCAwIFIgMTY1IDAgUl0+PgplbmRvYmoKMTY3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxNjYgMCBSCi9QZyA5IDAgUgovSyA0Mj4+CmVuZG9iagoxNjYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjQgMCBSCi9QZyA5IDAgUgovSyBbMyAxNjcg
MCBSXT4+CmVuZG9iagoxNjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDE2OCAwIFIKL1BnIDkgMCBSCi9LIDQzPj4KZW5kb2JqCjE2OCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9QCi9QIDI0IDAgUgovSyAxNjkgMCBSPj4KZW5kb2JqCjE3MSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTcwIDAgUgovUGcgMTEgMCBSCi9L
IDI+PgplbmRvYmoKMTcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNCAwIFIKL0sgMTcxIDAgUj4+CmVuZG9iagoxNzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIDM+PgplbmRvYmoKMTczIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAg
UgovSyA0Pj4KZW5kb2JqCjE3NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTc0IDAgUgovUGcgMTEgMCBSCi9LIDU+PgplbmRvYmoKMTc0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL0sgMTc1IDAgUj4+CmVuZG9iagox
NzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcg
MTEgMCBSCi9LIDY+PgplbmRvYmoKMTc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAgUgovSyA3Pj4KZW5kb2JqCjE3OSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc4IDAgUgovUGcgMTEgMCBSCi9LIDg+
PgplbmRvYmoKMTc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAy
NCAwIFIKL0sgMTc5IDAgUj4+CmVuZG9iagoxODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIDk+PgplbmRvYmoKMTgxIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAgUgov
SyAxMD4+CmVuZG9iagoxODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDE4MiAwIFIKL1BnIDExIDAgUgovSyAxMT4+CmVuZG9iagoxODIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0IDAgUgovSyAxODMgMCBSPj4KZW5kb2JqCjE4
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9QZyAx
MSAwIFIKL0sgMTI+PgplbmRvYmoKMTg1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAgUgovSyAxMz4+CmVuZG9iagoxODcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE4NiAwIFIKL1BnIDExIDAgUgovSyAx
ND4+CmVuZG9iagoxODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI0IDAgUgovSyAxODcgMCBSPj4KZW5kb2JqCjE4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMjQgMCBSCi9QZyAxMSAwIFIKL0sgMTU+PgplbmRvYmoKMTg5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNCAwIFIKL1BnIDExIDAg
UgovSyAxNj4+CmVuZG9iagoxOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9Q
IDE5MSAwIFIKL1BnIDExIDAgUgovSyAxNz4+CmVuZG9iagoxOTMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5MSAwIFIKL1BnIDExIDAgUgovSyAxOD4+CmVuZG9i
agoxOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5MSAwIFIK
L1BnIDExIDAgUgovSyAxOT4+CmVuZG9iagoxOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTEkKL1AgMTkwIDAgUgovSyBbMTkyIDAgUiAxOTMgMCBSIDE5NCAwIFJdPj4KZW5kb2JqCjE5
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMTk1IDAgUgovUGcgMTEgMCBS
Ci9LIDIwPj4KZW5kb2JqCjE5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTk1IDAgUgovUGcgMTEgMCBSCi9LIDIxPj4KZW5kb2JqCjE5OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTk1IDAgUgovUGcgMTEgMCBSCi9LIDIyPj4K
ZW5kb2JqCjE5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxOTAgMCBSCi9L
IFsxOTYgMCBSIDE5NyAwIFIgMTk4IDAgUl0+PgplbmRvYmoKMjAwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0xibAovUCAxOTkgMCBSCi9QZyAxMSAwIFIKL0sgMjM+PgplbmRvYmoKMjAx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTkgMCBSCi9QZyAx
MSAwIFIKL0sgMjQ+PgplbmRvYmoKMjAyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxOTkgMCBSCi9QZyAxMSAwIFIKL0sgMjU+PgplbmRvYmoKMTk5IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDE5MCAwIFIKL0sgWzIwMCAwIFIgMjAxIDAgUiAy
MDIgMCBSXT4+CmVuZG9iagoyMDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9Q
IDIwMyAwIFIKL1BnIDExIDAgUgovSyAyNj4+CmVuZG9iagoyMDUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwMyAwIFIKL1BnIDExIDAgUgovSyAyNz4+CmVuZG9i
agoyMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwMyAwIFIK
L1BnIDExIDAgUgovSyAyOD4+CmVuZG9iagoyMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTEkKL1AgMTkwIDAgUgovSyBbMjA0IDAgUiAyMDUgMCBSIDIwNiAwIFJdPj4KZW5kb2JqCjE5
MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDI0IDAgUgovSyBbMTkxIDAgUiAx
OTUgMCBSIDE5OSAwIFIgMjAzIDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rp
c2M+Pl0+PgplbmRvYmoKMjA4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyMDcgMCBSCi9QZyAxMSAwIFIKL0sgMjk+PgplbmRvYmoKMjA3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL0gyCi9QIDI0IDAgUgovUGcgMTEgMCBSCi9LIFswIDIwOCAwIFJdPj4K
ZW5kb2JqCjIxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjEwIDAgUgov
UGcgMTEgMCBSCi9LIDMwPj4KZW5kb2JqCjIxMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjEwIDAgUgovUGcgMTEgMCBSCi9LIDMxPj4KZW5kb2JqCjIxMyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjEwIDAgUgovUGcgMTEgMCBS
Ci9LIDMyPj4KZW5kb2JqCjIxMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAy
MDkgMCBSCi9LIFsyMTEgMCBSIDIxMiAwIFIgMjEzIDAgUl0+PgplbmRvYmoKMjE1IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMTQgMCBSCi9QZyAxMSAwIFIKL0sgMzM+Pgpl
bmRvYmoKMjE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTQg
MCBSCi9QZyAxMSAwIFIKL0sgMzQ+PgplbmRvYmoKMjE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyMTQgMCBSCi9QZyAxMSAwIFIKL0sgMzU+PgplbmRvYmoKMjE0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIwOSAwIFIKL0sgWzIxNSAwIFIg
MjE2IDAgUiAyMTcgMCBSXT4+CmVuZG9iagoyMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTGJsCi9QIDIxOCAwIFIKL1BnIDExIDAgUgovSyAzNj4+CmVuZG9iagoyMjAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIxOCAwIFIKL1BnIDExIDAgUgovSyAz
Nz4+CmVuZG9iagoyMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDIxOCAwIFIKL1BnIDExIDAgUgovSyAzOD4+CmVuZG9iagoyMTggMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTEkKL1AgMjA5IDAgUgovSyBbMjE5IDAgUiAyMjAgMCBSIDIyMSAwIFJdPj4K
ZW5kb2JqCjIyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjIyIDAgUgov
UGcgMTEgMCBSCi9LIDM5Pj4KZW5kb2JqCjIyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMjIyIDAgUgovUGcgMTEgMCBSCi9LIDQwPj4KZW5kb2JqCjIyNSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIyIDAgUgovUGcgMTEgMCBS
Ci9LIDQxPj4KZW5kb2JqCjIyMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAy
MDkgMCBSCi9LIFsyMjMgMCBSIDIyNCAwIFIgMjI1IDAgUl0+PgplbmRvYmoKMjI3IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMjYgMCBSCi9QZyAxMSAwIFIKL0sgNDI+Pgpl
bmRvYmoKMjI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjYg
MCBSCi9QZyAxMSAwIFIKL0sgNDM+PgplbmRvYmoKMjI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyMjYgMCBSCi9QZyAxMSAwIFIKL0sgNDQ+PgplbmRvYmoKMjI2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIwOSAwIFIKL0sgWzIyNyAwIFIg
MjI4IDAgUiAyMjkgMCBSXT4+CmVuZG9iagoyMDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTAovUCAyNCAwIFIKL0sgWzIxMCAwIFIgMjE0IDAgUiAyMTggMCBSIDIyMiAwIFIgMjI2IDAg
Ul0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRvYmoKMjMxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzAgMCBSCi9QZyAxMSAw
IFIKL0sgNDU+PgplbmRvYmoKMjMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9Q
IDI0IDAgUgovUGcgMTEgMCBSCi9LIFsxIDIzMSAwIFJdPj4KZW5kb2JqCjIzMyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjMyIDAgUgovUGcgMTEgMCBSCi9LIDQ2
Pj4KZW5kb2JqCjIzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0IDAgUgov
SyAyMzMgMCBSPj4KZW5kb2JqCjIzNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1
cmUKL1AgMjM0IDAgUgovUGcgMTEgMCBSCi9LIDQ3Pj4KZW5kb2JqCjIzNyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjM2IDAgUgovUGcgMTEgMCBSCi9LIDQ4Pj4K
ZW5kb2JqCjIzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjM2
IDAgUgovUGcgMTEgMCBSCi9LIDQ5Pj4KZW5kb2JqCjIzNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9DYXB0aW9uCi9QIDIzNCAwIFIKL0sgWzIzNyAwIFIgMjM4IDAgUl0+PgplbmRvYmoK
MjM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyNCAwIFIKL0sgWzIz
NSAwIFIgMjM2IDAgUl0+PgplbmRvYmoKMjQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0ZpZ3VyZQovUCAyMzkgMCBSCi9QZyAxMSAwIFIKL0sgNTA+PgplbmRvYmoKMjQyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNDEgMCBSCi9QZyAxMSAwIFIKL0sg
NTE+PgplbmRvYmoKMjQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyNDEgMCBSCi9QZyAxMSAwIFIKL0sgNTI+PgplbmRvYmoKMjQxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL0NhcHRpb24KL1AgMjM5IDAgUgovSyBbMjQyIDAgUiAyNDMgMCBSXT4+CmVu
ZG9iagoyMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDI0IDAgUgov
SyBbMjQwIDAgUiAyNDEgMCBSXT4+CmVuZG9iagoyNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvRmlndXJlCi9QIDI0NCAwIFIKL1BnIDExIDAgUgovSyA1Mz4+CmVuZG9iagoyNDcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0NiAwIFIKL1BnIDExIDAg
UgovSyA1ND4+CmVuZG9iagoyNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI0NiAwIFIKL1BnIDExIDAgUgovSyA1NT4+CmVuZG9iagoyNDYgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlvbgovUCAyNDQgMCBSCi9LIFsyNDcgMCBSIDI0OCAwIFJd
Pj4KZW5kb2JqCjI0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUKL1AgMjQg
MCBSCi9LIFsyNDUgMCBSIDI0NiAwIFJdPj4KZW5kb2JqCjI1MCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQ5IDAgUgovUGcgMTEgMCBSCi9LIDU2Pj4KZW5kb2Jq
CjI0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0IDAgUgovSyAyNTAgMCBS
Pj4KZW5kb2JqCjI1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MjUxIDAgUgovUGcgMTggMCBSCi9LIDIyPj4KZW5kb2JqCjI1MSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9IMgovUCAyNCAwIFIKL1BnIDE4IDAgUgovSyBbMCAyNTIgMCBSXT4+CmVuZG9i
agoyNTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1MyAwIFIK
L1BnIDE4IDAgUgovSyAyMz4+CmVuZG9iagoyNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI1MyAwIFIKL1BnIDE4IDAgUgovSyAyND4+CmVuZG9iagoyNTYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1MyAwIFIKL1BnIDE4IDAg
UgovSyAyNT4+CmVuZG9iagoyNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAy
NCAwIFIKL0sgWzI1NCAwIFIgMjU1IDAgUiAyNTYgMCBSXT4+CmVuZG9iagoyNjAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1OSAwIFIKL1BnIDE4IDAgUgovSyAy
Nj4+CmVuZG9iagoyNTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjU4IDAg
UgovUGcgMTggMCBSCi9LIFsxIDI2MCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVt
bj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9J
RCAobm9kZTAwMDAwMzA1KT4+CmVuZG9iagoyNjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDI2MSAwIFIKL1BnIDE4IDAgUgovSyAyNz4+CmVuZG9iagoyNjEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjU4IDAgUgovUGcgMTggMCBSCi9LIFsy
IDI2MiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMzA3KT4+
CmVuZG9iagoyNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2
MyAwIFIKL1BnIDE4IDAgUgovSyAyOD4+CmVuZG9iagoyNjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEgKL1AgMjU4IDAgUgovUGcgMTggMCBSCi9LIFszIDI2NCAwIFJdCi9BIFs8PC9P
IC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMzA5KT4+CmVuZG9iagoyNjYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI2NSAwIFIKL1BnIDE4IDAgUgov
SyAyOT4+CmVuZG9iagoyNjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjU4
IDAgUgovUGcgMTggMCBSCi9LIFs0IDI2NiAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0Nv
bHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Ci9JRCAobm9kZTAwMDAwMzExKT4+CmVuZG9iagoyNjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDI2NyAwIFIKL1BnIDE4IDAgUgovSyAzMD4+CmVuZG9iagoyNjcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjU4IDAgUgovUGcgMTggMCBSCi9L
IFs1IDI2OCAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMzEz
KT4+CmVuZG9iagoyNzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI2OSAwIFIKL1BnIDE4IDAgUgovSyAzMT4+CmVuZG9iagoyNjkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEgKL1AgMjU4IDAgUgovUGcgMTggMCBSCi9LIFs2IDI3MCAwIFJdCi9BIFs8
PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMzE1KT4+CmVuZG9iagoyNTggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjU3IDAgUgovSyBbMjU5IDAgUiAyNjEg
MCBSIDI2MyAwIFIgMjY1IDAgUiAyNjcgMCBSIDI2OSAwIFJdPj4KZW5kb2JqCjI3MyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjcyIDAgUgovUGcgMTggMCBSCi9L
IDMyPj4KZW5kb2JqCjI3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzEg
MCBSCi9LIDI3MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzA1KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagoyNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3NCAw
IFIKL1BnIDE4IDAgUgovSyAzMz4+CmVuZG9iagoyNzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMjcxIDAgUgovSyAyNzUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDMwNyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyNzYgMCBSCi9QZyAxOCAwIFIKL0sgMzQ+PgplbmRvYmoKMjc2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3MSAwIFIKL0sgMjc3IDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjc4IDAgUgovUGcgMTggMCBSCi9LIDM1Pj4KZW5k
b2JqCjI3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzEgMCBSCi9LIDI3
OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzExKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODEg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4MCAwIFIKL1BnIDE4
IDAgUgovSyAzNj4+CmVuZG9iagoyODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMjcxIDAgUgovSyAyODEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDMxMyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMjgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyODIgMCBSCi9QZyAxOCAwIFIKL0sgMzc+PgplbmRvYmoKMjgyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDI3MSAwIFIKL0sgMjgzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAzMTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9UUgovUCAyNTcgMCBSCi9LIFsyNzIgMCBSIDI3NCAwIFIgMjc2IDAgUiAyNzggMCBSIDI4
MCAwIFIgMjgyIDAgUl0+PgplbmRvYmoKMjg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyODUgMCBSCi9QZyAxOCAwIFIKL0sgMzg+PgplbmRvYmoKMjg1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4NCAwIFIKL0sgMjg2IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4OCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjg3IDAgUgovUGcgMTggMCBSCi9LIDM5Pj4K
ZW5kb2JqCjI4NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODQgMCBSCi9L
IDI4OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzA3KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoy
OTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4OSAwIFIKL1Bn
IDE4IDAgUgovSyA0MD4+CmVuZG9iagoyODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMjg0IDAgUgovSyAyOTAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDMwOSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMjkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyOTEgMCBSCi9QZyAxOCAwIFIKL0sgNDE+PgplbmRvYmoKMjkxIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4NCAwIFIKL0sgMjkyIDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAzMTEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkzIDAgUgovUGcgMTggMCBSCi9LIDQyPj4KZW5kb2JqCjI5
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODQgMCBSCi9LIDI5NCAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzEzKV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5NSAwIFIKL1BnIDE4IDAgUgov
SyA0Mz4+CmVuZG9iagoyOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMjg0
IDAgUgovSyAyOTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMxNSld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKMjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDI1NyAwIFIKL0sg
WzI4NSAwIFIgMjg3IDAgUiAyODkgMCBSIDI5MSAwIFIgMjkzIDAgUiAyOTUgMCBSXT4+CmVuZG9i
agoyOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5OCAwIFIK
L1BnIDE4IDAgUgovSyA0ND4+CmVuZG9iagoyOTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMjk3IDAgUgovSyAyOTkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDMwNSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMzAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAzMDAgMCBSCi9QZyAxOCAwIFIKL0sgNDU+PgplbmRvYmoKMzAwIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzAxIDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwMyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzAyIDAgUgovUGcgMTggMCBSCi9LIDQ2Pj4KZW5kb2Jq
CjMwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTcgMCBSCi9LIDMwMyAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzA5KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMDUgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwNCAwIFIKL1BnIDE4IDAg
UgovSyA0Nz4+CmVuZG9iagozMDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
Mjk3IDAgUgovSyAzMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMx
MSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMzA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
MDYgMCBSCi9QZyAxOCAwIFIKL0sgNDg+PgplbmRvYmoKMzA2IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDI5NyAwIFIKL0sgMzA3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAzMTMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMzA4IDAgUgovUGcgMTggMCBSCi9LIDQ5Pj4KZW5kb2JqCjMwOCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyOTcgMCBSCi9LIDMwOSAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzE1KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyOTcgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjU3IDAgUgovSyBbMjk4IDAgUiAzMDAgMCBSIDMwMiAw
IFIgMzA0IDAgUiAzMDYgMCBSIDMwOCAwIFJdPj4KZW5kb2JqCjMxMiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzExIDAgUgovUGcgMTggMCBSCi9LIDUwPj4KZW5k
b2JqCjMxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTAgMCBSCi9LIDMx
MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzA1KV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxMyAwIFIKL1BnIDE4
IDAgUgovSyA1MT4+CmVuZG9iagozMTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMzEwIDAgUgovSyAzMTQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDMwNyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMzE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAzMTUgMCBSCi9QZyAxOCAwIFIKL0sgNTI+PgplbmRvYmoKMzE1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDMxMCAwIFIKL0sgMzE2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDAzMDkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMxOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzE3IDAgUgovUGcgMTggMCBSCi9LIDUzPj4KZW5kb2JqCjMxNyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMTAgMCBSCi9LIDMxOCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzExKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMjAgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxOSAwIFIKL1BnIDE4IDAgUgovSyA1
ND4+CmVuZG9iagozMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzEwIDAg
UgovSyAzMjAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMxMyldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjEgMCBS
Ci9QZyAxOCAwIFIKL0sgNTU+PgplbmRvYmoKMzIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL1RECi9QIDMxMCAwIFIKL0sgMzIyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhu
b2RlMDAwMDAzMTUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dPj4KZW5kb2JqCjMxMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgov
UCAyNTcgMCBSCi9LIFszMTEgMCBSIDMxMyAwIFIgMzE1IDAgUiAzMTcgMCBSIDMxOSAwIFIgMzIx
IDAgUl0+PgplbmRvYmoKMjU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RhYmxlCi9Q
IDI0IDAgUgovUGcgMTggMCBSCi9LIFsyNTggMCBSIDcgMjcxIDAgUiAyODQgMCBSIDI5NyAwIFIg
MzEwIDAgUl0+PgplbmRvYmoKMzI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAov
UCAzMjQgMCBSCi9QZyAxOCAwIFIKL0sgNTY+PgplbmRvYmoKMzI2IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjQgMCBSCi9QZyAxOCAwIFIKL0sgNTc+PgplbmRv
YmoKMzI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjQgMCBS
Ci9QZyAxOCAwIFIKL0sgNTg+PgplbmRvYmoKMzI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL0xJCi9QIDMyMyAwIFIKL0sgWzMyNSAwIFIgMzI2IDAgUiAzMjcgMCBSXT4+CmVuZG9iagoz
MjkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMyOCAwIFIKL1BnIDE4IDAg
UgovSyA1OT4+CmVuZG9iagozMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDMyOCAwIFIKL1BnIDE4IDAgUgovSyA2MD4+CmVuZG9iagozMzEgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMyOCAwIFIKL1BnIDE4IDAgUgovSyA2MT4+
CmVuZG9iagozMjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMzIzIDAgUgov
SyBbMzI5IDAgUiAzMzAgMCBSIDMzMSAwIFJdPj4KZW5kb2JqCjMzMyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzMyIDAgUgovUGcgMTggMCBSCi9LIDYyPj4KZW5kb2JqCjMz
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzMyIDAgUgovUGcg
MTggMCBSCi9LIDYzPj4KZW5kb2JqCjMzNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgMzMyIDAgUgovUGcgMTggMCBSCi9LIDY0Pj4KZW5kb2JqCjMzMiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzMjMgMCBSCi9LIFszMzMgMCBSIDMzNCAwIFIg
MzM1IDAgUl0+PgplbmRvYmoKMzM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAov
UCAzMzYgMCBSCi9QZyAxOCAwIFIKL0sgNjU+PgplbmRvYmoKMzM4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzYgMCBSCi9QZyAxOCAwIFIKL0sgNjY+PgplbmRv
YmoKMzM5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzYgMCBS
Ci9QZyAxOCAwIFIKL0sgNjc+PgplbmRvYmoKMzQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzMzYgMCBSCi9QZyAxOCAwIFIKL0sgNjg+PgplbmRvYmoKMzQxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzYgMCBSCi9QZyAxOCAw
IFIKL0sgNjk+PgplbmRvYmoKMzM2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9Q
IDMyMyAwIFIKL0sgWzMzNyAwIFIgMzM4IDAgUiAzMzkgMCBSIDM0MCAwIFIgMzQxIDAgUl0+Pgpl
bmRvYmoKMzQzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzNDIgMCBSCi9Q
ZyAxOCAwIFIKL0sgNzA+PgplbmRvYmoKMzQ0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzNDIgMCBSCi9QZyAxOCAwIFIKL0sgNzE+PgplbmRvYmoKMzQ1IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDIgMCBSCi9QZyAxOCAwIFIK
L0sgNzI+PgplbmRvYmoKMzQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDMy
MyAwIFIKL0sgWzM0MyAwIFIgMzQ0IDAgUiAzNDUgMCBSXT4+CmVuZG9iagozNDcgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDM0NiAwIFIKL1BnIDE4IDAgUgovSyA3Mz4+CmVu
ZG9iagozNDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0NiAw
IFIKL1BnIDE4IDAgUgovSyA3ND4+CmVuZG9iagozNDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDM0NiAwIFIKL1BnIDE4IDAgUgovSyA3NT4+CmVuZG9iagozNTAg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0NiAwIFIKL1BnIDE4
IDAgUgovSyA3Nj4+CmVuZG9iagozNTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDM0NiAwIFIKL1BnIDE4IDAgUgovSyA3Nz4+CmVuZG9iagozNDYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMzIzIDAgUgovSyBbMzQ3IDAgUiAzNDggMCBSIDM0
OSAwIFIgMzUwIDAgUiAzNTEgMCBSXT4+CmVuZG9iagozMjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTAovUCAyNCAwIFIKL0sgWzMyNCAwIFIgMzI4IDAgUiAzMzIgMCBSIDMzNiAwIFIg
MzQyIDAgUiAzNDYgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+
CmVuZG9iagozNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1
MiAwIFIKL1BnIDE4IDAgUgovSyA3OD4+CmVuZG9iagozNTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvSDIKL1AgMjQgMCBSCi9QZyAxOCAwIFIKL0sgWzggMzUzIDAgUl0+PgplbmRvYmoK
MzU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTQgMCBSCi9Q
ZyAxOCAwIFIKL0sgNzk+PgplbmRvYmoKMzU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1AKL1AgMjQgMCBSCi9LIDM1NSAwIFI+PgplbmRvYmoKMzU5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzNTggMCBSCi9QZyAxOCAwIFIKL0sgODA+PgplbmRvYmoK
MzU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4IDAg
UgovSyBbOSAzNTkgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAw
MDQxNCk+PgplbmRvYmoKMzYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzNjAgMCBSCi9QZyAxOCAwIFIKL0sgODE+PgplbmRvYmoKMzYwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4IDAgUgovSyBbMTAgMzYxIDAgUl0K
L0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+
IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MTYpPj4KZW5kb2JqCjM2
MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzYyIDAgUgovUGcg
MTggMCBSCi9LIDgyPj4KZW5kb2JqCjM2MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
SAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgWzExIDM2MyAwIFJdCi9BIFs8PC9PIC9UYWJsZQov
U2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29s
U3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDE4KT4+CmVuZG9iagozNjUgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2NCAwIFIKL1BnIDE4IDAgUgovSyA4Mz4+CmVu
ZG9iagozNjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzU3IDAgUgovUGcg
MTggMCBSCi9LIFsxMiAzNjUgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5v
ZGUwMDAwMDQyMCk+PgplbmRvYmoKMzY3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNjYgMCBSCi9QZyAxOCAwIFIKL0sgODQ+PgplbmRvYmoKMzY2IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4IDAgUgovSyBbMTMgMzY3
IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MjIpPj4KZW5k
b2JqCjM2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzY4IDAg
UgovUGcgMTggMCBSCi9LIDg1Pj4KZW5kb2JqCjM2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9USAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgWzE0IDM2OSAwIFJdCi9BIFs8PC9PIC9U
YWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDI0KT4+CmVuZG9iagozNzEgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM3MCAwIFIKL1BnIDE4IDAgUgovSyA4
Nj4+CmVuZG9iagozNzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzU3IDAg
UgovUGcgMTggMCBSCi9LIFsxNSAzNzEgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1
bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQov
SUQgKG5vZGUwMDAwMDQyNik+PgplbmRvYmoKMzczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzNzIgMCBSCi9QZyAxOCAwIFIKL0sgODc+PgplbmRvYmoKMzcyIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4IDAgUgovSyBb
MTYgMzczIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0Mjgp
Pj4KZW5kb2JqCjM3NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
Mzc0IDAgUgovUGcgMTggMCBSCi9LIDg4Pj4KZW5kb2JqCjM3NCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9USAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgWzE3IDM3NSAwIFJdCi9BIFs8
PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDMwKT4+CmVuZG9iagozNzcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM3NiAwIFIKL1BnIDE4IDAg
UgovSyA4OT4+CmVuZG9iagozNzYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1Ag
MzU3IDAgUgovUGcgMTggMCBSCi9LIFsxOCAzNzcgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3Bl
IC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XQovSUQgKG5vZGUwMDAwMDQzMik+PgplbmRvYmoKMzc5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzggMCBSCi9QZyAxOCAwIFIKL0sgOTA+PgplbmRvYmoK
Mzc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM1NyAwIFIKL1BnIDE4IDAg
UgovSyBbMTkgMzc5IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAw
MDA0MzQpPj4KZW5kb2JqCjM1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAz
NTYgMCBSCi9LIFszNTggMCBSIDM2MCAwIFIgMzYyIDAgUiAzNjQgMCBSIDM2NiAwIFIgMzY4IDAg
UiAzNzAgMCBSIDM3MiAwIFIgMzc0IDAgUiAzNzYgMCBSIDM3OCAwIFJdPj4KZW5kb2JqCjM4MiAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzgxIDAgUgovUGcgMTgg
MCBSCi9LIDkxPj4KZW5kb2JqCjM4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAzODAgMCBSCi9LIDM4MiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
NDE0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagozODQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDM4MyAwIFIKL1BnIDE4IDAgUgovSyA5Mj4+CmVuZG9iagozODMgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMzgwIDAgUgovSyAzODQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDQxNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzODUgMCBSCi9QZyAxOCAwIFIKL0sgOTM+PgplbmRvYmoKMzg1IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM4MCAwIFIKL0sgMzg2IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTgpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM4OCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzg3IDAgUgovUGcgMTggMCBSCi9LIDk0
Pj4KZW5kb2JqCjM4NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzODAgMCBS
Ci9LIDM4OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIwKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agozOTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4OSAwIFIK
L1BnIDE4IDAgUgovSyA5NT4+CmVuZG9iagozODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMzgwIDAgUgovSyAzOTAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDQyMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMzkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAzOTEgMCBSCi9QZyAxOCAwIFIKL0sgOTY+PgplbmRvYmoKMzkxIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM4MCAwIFIKL0sgMzkyIDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM5NCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzkzIDAgUgovUGcgMTggMCBSCi9LIDk3Pj4KZW5kb2Jq
CjM5MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzODAgMCBSCi9LIDM5NCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI2KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozOTYgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5NSAwIFIKL1BnIDE4IDAg
UgovSyA5OD4+CmVuZG9iagozOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MzgwIDAgUgovSyAzOTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQy
OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMzk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
OTcgMCBSCi9QZyAxOCAwIFIKL0sgOTk+PgplbmRvYmoKMzk3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDM4MCAwIFIKL0sgMzk4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDA0MzApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMzk5IDAgUgovUGcgMTggMCBSCi9LIDEwMD4+CmVuZG9iagozOTkgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzgwIDAgUgovSyA0MDAgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzMildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDAyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MDEgMCBSCi9QZyAxOCAwIFIKL0sgMTAx
Pj4KZW5kb2JqCjQwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzODAgMCBS
Ci9LIDQwMiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDM0KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agozODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzU2IDAgUgovSyBbMzgx
IDAgUiAzODMgMCBSIDM4NSAwIFIgMzg3IDAgUiAzODkgMCBSIDM5MSAwIFIgMzkzIDAgUiAzOTUg
MCBSIDM5NyAwIFIgMzk5IDAgUiA0MDEgMCBSXT4+CmVuZG9iago0MDUgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwNCAwIFIKL1BnIDE4IDAgUgovSyAxMDI+Pgpl
bmRvYmoKNDA0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwMyAwIFIKL0sg
NDA1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTQpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQw
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDA2IDAgUgovUGcg
MTggMCBSCi9LIDEwMz4+CmVuZG9iago0MDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNDAzIDAgUgovSyA0MDcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDQxNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKNDA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA0MDggMCBSCi9QZyAxOCAwIFIKL0sgMTA0Pj4KZW5kb2JqCjQwOCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MDMgMCBSCi9LIDQwOSAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwNDE4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQxMCAwIFIKL1BnIDE4IDAgUgovSyAxMDU+PgplbmRvYmoK
NDEwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwMyAwIFIKL0sgNDExIDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjApXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxMyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDEyIDAgUgovUGcgMTggMCBS
Ci9LIDEwNj4+CmVuZG9iago0MTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
NDAzIDAgUgovSyA0MTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQy
MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKNDE1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0
MTQgMCBSCi9QZyAxOCAwIFIKL0sgMTA3Pj4KZW5kb2JqCjQxNCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCA0MDMgMCBSCi9LIDQxNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwNDI0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDQxNiAwIFIKL1BnIDE4IDAgUgovSyAxMDg+PgplbmRvYmoKNDE2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwMyAwIFIKL0sgNDE3IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjYpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxOSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDE4IDAgUgovUGcgMTggMCBSCi9LIDEw
OT4+CmVuZG9iago0MTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDAzIDAg
UgovSyA0MTkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyOCldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKNDIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MjAgMCBS
Ci9QZyAxOCAwIFIKL0sgMTEwPj4KZW5kb2JqCjQyMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCA0MDMgMCBSCi9LIDQyMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFso
bm9kZTAwMDAwNDMwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XT4+CmVuZG9iago0MjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDQyMiAwIFIKL1BnIDE4IDAgUgovSyAxMTE+PgplbmRvYmoKNDIyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQwMyAwIFIKL0sgNDIzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MzIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQyNSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDI0IDAgUgovUGcgMTggMCBSCi9LIDExMj4+CmVu
ZG9iago0MjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDAzIDAgUgovSyA0
MjUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzNCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDAz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM1NiAwIFIKL0sgWzQwNCAwIFIg
NDA2IDAgUiA0MDggMCBSIDQxMCAwIFIgNDEyIDAgUiA0MTQgMCBSIDQxNiAwIFIgNDE4IDAgUiA0
MjAgMCBSIDQyMiAwIFIgNDI0IDAgUl0+PgplbmRvYmoKNDI4IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0MjcgMCBSCi9QZyAxOCAwIFIKL0sgMTEzPj4KZW5kb2Jq
CjQyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MjYgMCBSCi9LIDQyOCAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MzAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyOSAwIFIKL1BnIDE4IDAg
UgovSyAxMTQ+PgplbmRvYmoKNDI5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDQyNiAwIFIKL0sgNDMwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0
MTYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjQzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NDMxIDAgUgovUGcgMTggMCBSCi9LIDExNT4+CmVuZG9iago0MzEgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgNDI2IDAgUgovSyA0MzIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDQxOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA0MzMgMCBSCi9QZyAxOCAwIFIKL0sgMTE2Pj4KZW5kb2JqCjQzMyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MjYgMCBSCi9LIDQzNCAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIwKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MzYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQzNSAwIFIKL1BnIDE4IDAgUgovSyAx
MTc+PgplbmRvYmoKNDM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQyNiAw
IFIKL0sgNDM2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjIpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjQzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDM3IDAg
UgovUGcgMTggMCBSCi9LIDExOD4+CmVuZG9iago0MzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDI2IDAgUgovSyA0MzggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQyNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0MzkgMCBSCi9QZyAxOCAwIFIKL0sgMTE5Pj4KZW5kb2JqCjQzOSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MjYgMCBSCi9LIDQ0MCAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ0MSAwIFIKL1BnIDE4IDAgUgovSyAxMjA+Pgpl
bmRvYmoKNDQxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQyNiAwIFIKL0sg
NDQyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjgpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ0
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDQzIDAgUgovUGcg
MTggMCBSCi9LIDEyMT4+CmVuZG9iago0NDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgNDI2IDAgUgovSyA0NDQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDQzMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKNDQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA0NDUgMCBSCi9QZyAxOCAwIFIKL0sgMTIyPj4KZW5kb2JqCjQ0NSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MjYgMCBSCi9LIDQ0NiAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwNDMyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ0NyAwIFIKL1BnIDE4IDAgUgovSyAxMjM+PgplbmRvYmoK
NDQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQyNiAwIFIKL0sgNDQ4IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MzQpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQyNiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzNTYgMCBSCi9LIFs0MjcgMCBSIDQyOSAw
IFIgNDMxIDAgUiA0MzMgMCBSIDQzNSAwIFIgNDM3IDAgUiA0MzkgMCBSIDQ0MSAwIFIgNDQzIDAg
UiA0NDUgMCBSIDQ0NyAwIFJdPj4KZW5kb2JqCjQ1MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDUwIDAgUgovUGcgMTggMCBSCi9LIDEyND4+CmVuZG9iago0NTAg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQ5IDAgUgovSyA0NTEgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDUzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NTIgMCBSCi9QZyAxOCAwIFIKL0sg
MTI1Pj4KZW5kb2JqCjQ1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDkg
MCBSCi9LIDQ1MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago0NTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1NCAw
IFIKL1BnIDE4IDAgUgovSyAxMjY+PgplbmRvYmoKNDU0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDQ0OSAwIFIKL0sgNDU1IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDA0MTgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ1NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNDU2IDAgUgovUGcgMTggMCBSCi9LIDEyNz4+CmVuZG9iago0NTYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQ5IDAgUgovSyA0NTcgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDU5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NTggMCBSCi9QZyAxOCAwIFIKL0sgMTI4Pj4K
ZW5kb2JqCjQ1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDkgMCBSCi9L
IDQ1OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIyKV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0
NjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2MCAwIFIKL1Bn
IDE4IDAgUgovSyAxMjk+PgplbmRvYmoKNDYwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDQ0OSAwIFIKL0sgNDYxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDA0MjQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjQ2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNDYyIDAgUgovUGcgMTggMCBSCi9LIDEzMD4+CmVuZG9iago0NjIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQ5IDAgUgovSyA0NjMgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDY1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0NjQgMCBSCi9QZyAxOCAwIFIKL0sgMTMxPj4KZW5kb2Jq
CjQ2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDkgMCBSCi9LIDQ2NSAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI4KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NjcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ2NiAwIFIKL1BnIDE4IDAg
UgovSyAxMzI+PgplbmRvYmoKNDY2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDQ0OSAwIFIKL0sgNDY3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0
MzApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjQ2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NDY4IDAgUgovUGcgMTggMCBSCi9LIDEzMz4+CmVuZG9iago0NjggMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgNDQ5IDAgUgovSyA0NjkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDQzMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDcxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA0NzAgMCBSCi9QZyAxOCAwIFIKL0sgMTM0Pj4KZW5kb2JqCjQ3MCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDkgMCBSCi9LIDQ3MSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDM0KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDkgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzU2IDAgUgovSyBbNDUwIDAgUiA0NTIgMCBSIDQ1
NCAwIFIgNDU2IDAgUiA0NTggMCBSIDQ2MCAwIFIgNDYyIDAgUiA0NjQgMCBSIDQ2NiAwIFIgNDY4
IDAgUiA0NzAgMCBSXT4+CmVuZG9iago0NzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDQ3MyAwIFIKL1BnIDE4IDAgUgovSyAxMzU+PgplbmRvYmoKNDczIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ3MiAwIFIKL0sgNDc0IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ3NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDc1IDAgUgovUGcgMTggMCBSCi9LIDEzNj4+
CmVuZG9iago0NzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDcyIDAgUgov
SyA0NzYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNildPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
NDc4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NzcgMCBSCi9Q
ZyAxOCAwIFIKL0sgMTM3Pj4KZW5kb2JqCjQ3NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA0NzIgMCBSCi9LIDQ3OCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwNDE4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago0ODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDQ3OSAwIFIKL1BnIDE4IDAgUgovSyAxMzg+PgplbmRvYmoKNDc5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ3MiAwIFIKL0sgNDgwIDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ4MiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDgxIDAgUgovUGcgMTggMCBSCi9LIDEzOT4+CmVuZG9i
ago0ODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDcyIDAgUgovSyA0ODIg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDg0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0ODMgMCBSCi9QZyAxOCAw
IFIKL0sgMTQwPj4KZW5kb2JqCjQ4MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA0NzIgMCBSCi9LIDQ4NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
NDI0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago0ODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDQ4NSAwIFIKL1BnIDE4IDAgUgovSyAxNDE+PgplbmRvYmoKNDg1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQ3MiAwIFIKL0sgNDg2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0MjYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDg3IDAgUgovUGcgMTggMCBSCi9LIDE0Mj4+CmVuZG9iago0ODcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDcyIDAgUgovSyA0ODggMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyOCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDkwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0ODkgMCBSCi9QZyAxOCAwIFIKL0sg
MTQzPj4KZW5kb2JqCjQ4OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NzIg
MCBSCi9LIDQ5MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDMwKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago0OTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5MSAw
IFIKL1BnIDE4IDAgUgovSyAxNDQ+PgplbmRvYmoKNDkxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDQ3MiAwIFIKL0sgNDkyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDA0MzIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ5NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNDkzIDAgUgovUGcgMTggMCBSCi9LIDE0NT4+CmVuZG9iago0OTMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDcyIDAgUgovSyA0OTQgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDcyIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM1NiAwIFIKL0sgWzQ3MyAwIFIgNDc1IDAgUiA0NzcgMCBS
IDQ3OSAwIFIgNDgxIDAgUiA0ODMgMCBSIDQ4NSAwIFIgNDg3IDAgUiA0ODkgMCBSIDQ5MSAwIFIg
NDkzIDAgUl0+PgplbmRvYmoKNDk3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA0OTYgMCBSCi9QZyAxOCAwIFIKL0sgMTQ2Pj4KZW5kb2JqCjQ5NiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0OTUgMCBSCi9LIDQ5NyAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5OCAwIFIKL1BnIDE4IDAgUgovSyAxNDc+PgplbmRv
YmoKNDk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sgNDk5
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTYpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUwMSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTAwIDAgUgovUGcgMTgg
MCBSCi9LIDE0OD4+CmVuZG9iago1MDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDk1IDAgUgovSyA1MDEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQxOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNTAzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA1MDIgMCBSCi9QZyAxOCAwIFIKL0sgMTQ5Pj4KZW5kb2JqCjUwMiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA0OTUgMCBSCi9LIDUwMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwNDIwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1MDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDUwNCAwIFIKL1BnIDE4IDAgUgovSyAxNTA+PgplbmRvYmoKNTA0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sgNTA1IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjIpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUwNyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTA2IDAgUgovUGcgMTggMCBSCi9L
IDE1MT4+CmVuZG9iago1MDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDk1
IDAgUgovSyA1MDcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyNCld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKNTA5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MDgg
MCBSCi9QZyAxOCAwIFIKL0sgMTUyPj4KZW5kb2JqCjUwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA0OTUgMCBSCi9LIDUwOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwNDI2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago1MTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDUxMCAwIFIKL1BnIDE4IDAgUgovSyAxNTM+PgplbmRvYmoKNTEwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sgNTExIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUxMyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTEyIDAgUgovUGcgMTggMCBSCi9LIDE1ND4+
CmVuZG9iago1MTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDk1IDAgUgov
SyA1MTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQzMCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
NTE1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MTQgMCBSCi9Q
ZyAxOCAwIFIKL0sgMTU1Pj4KZW5kb2JqCjUxNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA0OTUgMCBSCi9LIDUxNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwNDMyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago1MTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDUxNiAwIFIKL1BnIDE4IDAgUgovSyAxNTY+PgplbmRvYmoKNTE2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ5NSAwIFIKL0sgNTE3IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MzQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ5NSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9UUgovUCAzNTYgMCBSCi9LIFs0OTYgMCBSIDQ5OCAwIFIgNTAwIDAgUiA1MDIg
MCBSIDUwNCAwIFIgNTA2IDAgUiA1MDggMCBSIDUxMCAwIFIgNTEyIDAgUiA1MTQgMCBSIDUxNiAw
IFJdPj4KZW5kb2JqCjM1NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQovUCAy
NCAwIFIKL1BnIDE4IDAgUgovSyBbMzU3IDAgUiAyMCAzODAgMCBSIDQwMyAwIFIgNDI2IDAgUiA0
NDkgMCBSIDQ3MiAwIFIgNDk1IDAgUl0+PgplbmRvYmoKNTE5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA1MTggMCBSCi9QZyAxOCAwIFIKL0sgMTU3Pj4KZW5kb2Jq
CjUxOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyNCAwIFIKL1BnIDE4IDAg
UgovSyBbMjEgNTE5IDAgUl0+PgplbmRvYmoKNTIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA1MjAgMCBSCi9QZyAxOCAwIFIKL0sgMTU4Pj4KZW5kb2JqCjUyMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0IDAgUgovSyA1MjEgMCBSPj4KZW5k
b2JqCjUyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTIyIDAg
UgovUGcgMTggMCBSCi9LIDE1OT4+CmVuZG9iago1MjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDUyMiAwIFIKL1BnIDE4IDAgUgovSyAxNjA+PgplbmRvYmoKNTIy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjQgMCBSCi9LIFs1MjMgMCBSIDUy
NCAwIFJdPj4KZW5kb2JqCjUyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNTI1IDAgUgovUGcgMTggMCBSCi9LIDE2MT4+CmVuZG9iago1MjUgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvUAovUCAyNCAwIFIKL0sgNTI2IDAgUj4+CmVuZG9iago1MjggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUyNyAwIFIKL1BnIDIwIDAg
UgovSyAwPj4KZW5kb2JqCjUyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDI0
IDAgUgovSyA1MjggMCBSPj4KZW5kb2JqCjI0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0RvY3VtZW50Ci9MYW5nIChlbikKL1AgMjMgMCBSCi9LIFsyNSAwIFIgMjcgMCBSIDI5IDAgUiAz
MSAwIFIgNDQgMCBSIDQ3IDAgUiA0OSAwIFIgNTAgMCBSIDUyIDAgUiAxNTkgMCBSIDE2NiAwIFIg
MTY4IDAgUiAxNzAgMCBSIDE3MiAwIFIgMTczIDAgUiAxNzQgMCBSIDE3NiAwIFIgMTc3IDAgUiAx
NzggMCBSIDE4MCAwIFIgMTgxIDAgUiAxODIgMCBSIDE4NCAwIFIgMTg1IDAgUiAxODYgMCBSIDE4
OCAwIFIgMTg5IDAgUiAxOTAgMCBSIDIwNyAwIFIgMjA5IDAgUiAyMzAgMCBSIDIzMiAwIFIgMjM0
IDAgUiAyMzkgMCBSIDI0NCAwIFIgMjQ5IDAgUiAyNTEgMCBSIDI1MyAwIFIgMjU3IDAgUiAzMjMg
MCBSIDM1MiAwIFIgMzU0IDAgUiAzNTYgMCBSIDUxOCAwIFIgNTIwIDAgUiA1MjIgMCBSIDUyNSAw
IFIgNTI3IDAgUl0+PgplbmRvYmoKNTI5IDAgb2JqCls1MCAwIFIgNTQgMCBSIDU2IDAgUiA1OCAw
IFIgNjEgMCBSIDg1IDAgUiA1MiAwIFIgMjYgMCBSIDI4IDAgUiAzMCAwIFIgMzMgMCBSIDM0IDAg
UiAzNSAwIFIgMzcgMCBSIDM4IDAgUiAzOSAwIFIgNDAgMCBSIDQxIDAgUiA0MiAwIFIgNDMgMCBS
IDQ1IDAgUiA0NiAwIFIgNDggMCBSIDQ5IDAgUiA1MSAwIFIgNTUgMCBSIDU3IDAgUiA1OSAwIFIg
NjIgMCBSIDY1IDAgUiA2NyAwIFIgNjkgMCBSIDcyIDAgUiA3NCAwIFIgNzYgMCBSIDc5IDAgUiA4
MSAwIFIgODMgMCBSIDg2IDAgUl0KZW5kb2JqCjUzMCAwIG9iagpbMTA5IDAgUiAxNTAgMCBSIDUy
IDAgUiAxNjYgMCBSIDg5IDAgUiA5MSAwIFIgOTMgMCBSIDk2IDAgUiA5OCAwIFIgMTAwIDAgUiAx
MDMgMCBSIDEwNSAwIFIgMTA3IDAgUiAxMTAgMCBSIDExMyAwIFIgMTE1IDAgUiAxMTcgMCBSIDEx
OCAwIFIgMTE5IDAgUiAxMjAgMCBSIDEyMyAwIFIgMTI1IDAgUiAxMjcgMCBSIDEzMCAwIFIgMTMy
IDAgUiAxMzQgMCBSIDEzNyAwIFIgMTM5IDAgUiAxNDEgMCBSIDE0NCAwIFIgMTQ2IDAgUiAxNDgg
MCBSIDE1MSAwIFIgMTU0IDAgUiAxNTYgMCBSIDE1OCAwIFIgMTYwIDAgUiAxNjEgMCBSIDE2MiAw
IFIgMTYzIDAgUiAxNjQgMCBSIDE2NSAwIFIgMTY3IDAgUiAxNjkgMCBSXQplbmRvYmoKNTMxIDAg
b2JqClsyMDcgMCBSIDIzMCAwIFIgMTcxIDAgUiAxNzIgMCBSIDE3MyAwIFIgMTc1IDAgUiAxNzYg
MCBSIDE3NyAwIFIgMTc5IDAgUiAxODAgMCBSIDE4MSAwIFIgMTgzIDAgUiAxODQgMCBSIDE4NSAw
IFIgMTg3IDAgUiAxODggMCBSIDE4OSAwIFIgMTkyIDAgUiAxOTMgMCBSIDE5NCAwIFIgMTk2IDAg
UiAxOTcgMCBSIDE5OCAwIFIgMjAwIDAgUiAyMDEgMCBSIDIwMiAwIFIgMjA0IDAgUiAyMDUgMCBS
IDIwNiAwIFIgMjA4IDAgUiAyMTEgMCBSIDIxMiAwIFIgMjEzIDAgUiAyMTUgMCBSIDIxNiAwIFIg
MjE3IDAgUiAyMTkgMCBSIDIyMCAwIFIgMjIxIDAgUiAyMjMgMCBSIDIyNCAwIFIgMjI1IDAgUiAy
MjcgMCBSIDIyOCAwIFIgMjI5IDAgUiAyMzEgMCBSIDIzMyAwIFIgMjM1IDAgUiAyMzcgMCBSIDIz
OCAwIFIgMjQwIDAgUiAyNDIgMCBSIDI0MyAwIFIgMjQ1IDAgUiAyNDcgMCBSIDI0OCAwIFIgMjUw
IDAgUl0KZW5kb2JqCjUzMiAwIG9iagpbMjUxIDAgUiAyNTkgMCBSIDI2MSAwIFIgMjYzIDAgUiAy
NjUgMCBSIDI2NyAwIFIgMjY5IDAgUiAyNTcgMCBSIDM1MiAwIFIgMzU4IDAgUiAzNjAgMCBSIDM2
MiAwIFIgMzY0IDAgUiAzNjYgMCBSIDM2OCAwIFIgMzcwIDAgUiAzNzIgMCBSIDM3NCAwIFIgMzc2
IDAgUiAzNzggMCBSIDM1NiAwIFIgNTE4IDAgUiAyNTIgMCBSIDI1NCAwIFIgMjU1IDAgUiAyNTYg
MCBSIDI2MCAwIFIgMjYyIDAgUiAyNjQgMCBSIDI2NiAwIFIgMjY4IDAgUiAyNzAgMCBSIDI3MyAw
IFIgMjc1IDAgUiAyNzcgMCBSIDI3OSAwIFIgMjgxIDAgUiAyODMgMCBSIDI4NiAwIFIgMjg4IDAg
UiAyOTAgMCBSIDI5MiAwIFIgMjk0IDAgUiAyOTYgMCBSIDI5OSAwIFIgMzAxIDAgUiAzMDMgMCBS
IDMwNSAwIFIgMzA3IDAgUiAzMDkgMCBSIDMxMiAwIFIgMzE0IDAgUiAzMTYgMCBSIDMxOCAwIFIg
MzIwIDAgUiAzMjIgMCBSIDMyNSAwIFIgMzI2IDAgUiAzMjcgMCBSIDMyOSAwIFIgMzMwIDAgUiAz
MzEgMCBSIDMzMyAwIFIgMzM0IDAgUiAzMzUgMCBSIDMzNyAwIFIgMzM4IDAgUiAzMzkgMCBSIDM0
MCAwIFIgMzQxIDAgUiAzNDMgMCBSIDM0NCAwIFIgMzQ1IDAgUiAzNDcgMCBSIDM0OCAwIFIgMzQ5
IDAgUiAzNTAgMCBSIDM1MSAwIFIgMzUzIDAgUiAzNTUgMCBSIDM1OSAwIFIgMzYxIDAgUiAzNjMg
MCBSIDM2NSAwIFIgMzY3IDAgUiAzNjkgMCBSIDM3MSAwIFIgMzczIDAgUiAzNzUgMCBSIDM3NyAw
IFIgMzc5IDAgUiAzODIgMCBSIDM4NCAwIFIgMzg2IDAgUiAzODggMCBSIDM5MCAwIFIgMzkyIDAg
UiAzOTQgMCBSIDM5NiAwIFIgMzk4IDAgUiA0MDAgMCBSIDQwMiAwIFIgNDA1IDAgUiA0MDcgMCBS
IDQwOSAwIFIgNDExIDAgUiA0MTMgMCBSIDQxNSAwIFIgNDE3IDAgUiA0MTkgMCBSIDQyMSAwIFIg
NDIzIDAgUiA0MjUgMCBSIDQyOCAwIFIgNDMwIDAgUiA0MzIgMCBSIDQzNCAwIFIgNDM2IDAgUiA0
MzggMCBSIDQ0MCAwIFIgNDQyIDAgUiA0NDQgMCBSIDQ0NiAwIFIgNDQ4IDAgUiA0NTEgMCBSIDQ1
MyAwIFIgNDU1IDAgUiA0NTcgMCBSIDQ1OSAwIFIgNDYxIDAgUiA0NjMgMCBSIDQ2NSAwIFIgNDY3
IDAgUiA0NjkgMCBSIDQ3MSAwIFIgNDc0IDAgUiA0NzYgMCBSIDQ3OCAwIFIgNDgwIDAgUiA0ODIg
MCBSIDQ4NCAwIFIgNDg2IDAgUiA0ODggMCBSIDQ5MCAwIFIgNDkyIDAgUiA0OTQgMCBSIDQ5NyAw
IFIgNDk5IDAgUiA1MDEgMCBSIDUwMyAwIFIgNTA1IDAgUiA1MDcgMCBSIDUwOSAwIFIgNTExIDAg
UiA1MTMgMCBSIDUxNSAwIFIgNTE3IDAgUiA1MTkgMCBSIDUyMSAwIFIgNTIzIDAgUiA1MjQgMCBS
IDUyNiAwIFJdCmVuZG9iago1MzMgMCBvYmoKWzUyOCAwIFJdCmVuZG9iago1MzQgMCBvYmoKPDwv
VHlwZSAvUGFyZW50VHJlZQovTnVtcyBbMCA1MjkgMCBSIDEgNTMwIDAgUiAyIDUzMSAwIFIgMyA1
MzIgMCBSIDQgNTMzIDAgUl0+PgplbmRvYmoKNTM1IDAgb2JqCjw8L0xpbWl0cyBbKG5vZGUwMDAw
MDA0MikgKG5vZGUwMDAwMDQzNCldCi9OYW1lcyBbKG5vZGUwMDAwMDA0MikgNTQgMCBSIChub2Rl
MDAwMDAwNDQpIDU2IDAgUiAobm9kZTAwMDAwMDQ2KSA1OCAwIFIgKG5vZGUwMDAwMDMwNSkgMjU5
IDAgUiAobm9kZTAwMDAwMzA3KSAyNjEgMCBSIChub2RlMDAwMDAzMDkpIDI2MyAwIFIgKG5vZGUw
MDAwMDMxMSkgMjY1IDAgUiAobm9kZTAwMDAwMzEzKSAyNjcgMCBSIChub2RlMDAwMDAzMTUpIDI2
OSAwIFIgKG5vZGUwMDAwMDQxNCkgMzU4IDAgUiAobm9kZTAwMDAwNDE2KSAzNjAgMCBSIChub2Rl
MDAwMDA0MTgpIDM2MiAwIFIgKG5vZGUwMDAwMDQyMCkgMzY0IDAgUiAobm9kZTAwMDAwNDIyKSAz
NjYgMCBSIChub2RlMDAwMDA0MjQpIDM2OCAwIFIgKG5vZGUwMDAwMDQyNikgMzcwIDAgUiAobm9k
ZTAwMDAwNDI4KSAzNzIgMCBSIChub2RlMDAwMDA0MzApIDM3NCAwIFIgKG5vZGUwMDAwMDQzMikg
Mzc2IDAgUiAobm9kZTAwMDAwNDM0KSAzNzggMCBSXT4+CmVuZG9iago1MzYgMCBvYmoKPDwvS2lk
cyBbNTM1IDAgUl0+PgplbmRvYmoKMjMgMCBvYmoKPDwvVHlwZSAvU3RydWN0VHJlZVJvb3QKL0sg
MjQgMCBSCi9QYXJlbnRUcmVlTmV4dEtleSA1Ci9QYXJlbnRUcmVlIDUzNCAwIFIKL0lEVHJlZSA1
MzYgMCBSPj4KZW5kb2JqCjUzNyAwIG9iago8PC9UeXBlIC9DYXRhbG9nCi9QYWdlcyAyMiAwIFIK
L01hcmtJbmZvIDw8L1R5cGUgL01hcmtJbmZvCi9NYXJrZWQgdHJ1ZT4+Ci9TdHJ1Y3RUcmVlUm9v
dCAyMyAwIFIKL1ZpZXdlclByZWZlcmVuY2VzIDw8L1R5cGUgL1ZpZXdlclByZWZlcmVuY2VzCi9E
aXNwbGF5RG9jVGl0bGUgdHJ1ZT4+Ci9MYW5nIChlbik+PgplbmRvYmoKNTM4IDAgb2JqCjw8L0xl
bmd0aDEgNDU2MTYKL0ZpbHRlciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAxMTU2Nz4+IHN0cmVhbQp4
nO19CXRUVdbuPmefc6eabiVVlVSmqkooQgiQkAkDQUpkDiIiIlMwTGGQIRJQMSChbWdpoBEIiDI2
IiLGQKtgUNRoK0MDLdFGRLQBte0S+X2oGJKT9+6thMG/e/391vrfe2u9Vd9O3TpVdevcc/Y+e7y3
boAAgB2qAKH01tuzcmZOslYAkKcBYMTEmePLz7pKXwMgYQDYMfHeuf4b93RVAHgfADq8rHzKzDH0
7gsAtNr4fMr4inKQQQYAY3/rlBnzy/5wdPf/ACjYAtDp0NTJ4yd1mD64CICMBYCCqVMnj7e/nOgH
IDcAQLupM+feX54W2AQwsRxgyJszZk8cv2/xrhsAHCGA9Akzx99f7v1R6gwAlwDAP2v8zMnBHTc9
CIB9AIgon10xt+UkjAYg8cbn5XMmly8Yv+lrALkaQH4eACgoQFtaAIEAxNbgEMiE+8EKFHQIgTGz
72gAFGCAYKLlr0Z//wQEQJ4pkgH0wM9zfslxHDbeuRaxL5vv0HGvb3jsjy/d5Sj6EXyK+ckXjccK
255/ntO003FYnQLEGFlb32wlrQMOwHP5GgCSEnnGT6CMxgBQi4IoMUqZsW8IINR2zKFlfSeBH/yX
qeQSLrJWnknOlAJpaWlp3cE4gjEzV4QD4AIGhuxSwQ8MKPghCBmQDzdAd+gF/WEg3AnToBwegAdT
Yy5Tsx9jnw6Q2brPTTAQimE83A1zzH2gpaXlzL+mb5+Mf+nXnPpneE2WOENKoJNfr6HBgZNqQreN
9H8wKtC5069e+nXZXwNDa2zz/a+3tAwdyRL5qBqeVINBpYYF0778Vx9+2blT8dCR/tdJh759Wrvt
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
dHJlYW0KZW5kb2JqCjUzOSAwIG9iago8PC9UeXBlIC9Gb250RGVzY3JpcHRvcgovRm9udE5hbWUg
L0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL0ZsYWdzIDQKL0FzY2VudCA5MjguMjIyNjYKL0Rlc2Nl
bnQgLTIzNS44Mzk4NAovU3RlbVYgOTEuNzk2ODc1Ci9DYXBIZWlnaHQgMzU4LjM5ODQ0Ci9JdGFs
aWNBbmdsZSAwCi9Gb250QkJveCBbLTEwNjkuMzM1OTQgLTQxNS4wMzkwNiAxOTc1LjA5NzcgMTE3
NS4yOTI5N10KL0ZvbnRGaWxlMiA1MzggMCBSPj4KZW5kb2JqCjU0MCAwIG9iago8PC9UeXBlIC9G
b250Ci9Gb250RGVzY3JpcHRvciA1MzkgMCBSCi9CYXNlRm9udCAvQUFBQUFBK0RlamFWdVNhbnMt
Qm9sZAovU3VidHlwZSAvQ0lERm9udFR5cGUyCi9DSURUb0dJRE1hcCAvSWRlbnRpdHkKL0NJRFN5
c3RlbUluZm8gPDwvUmVnaXN0cnkgKEFkb2JlKQovT3JkZXJpbmcgKElkZW50aXR5KQovU3VwcGxl
bWVudCAwPj4KL1cgWzAgWzYwMC4wOTc2NiAwIDAgMzQ4LjE0NDUzXSA4IFsxMDAxLjk1MzEzIDAg
MCA0NTcuMDMxMjUgNDU3LjAzMTI1IDAgODM3Ljg5MDYzIDM3OS44ODI4MSA0MTUuMDM5MDYgMzc5
Ljg4MjgxIDM2NS4yMzQzOF0gMTkgMjcgNjk1LjgwMDc4IDI5IFszOTkuOTAyMzRdIDM0IFs1ODAu
MDc4MTMgMCA3NzMuOTI1NzggNzYyLjIwNzAzIDczMy44ODY3MiA4MzAuMDc4MTMgNjgzLjEwNTQ3
IDY4My4xMDU0NyA4MjAuODAwNzggMCAzNzIuMDcwMzEgMCA3NzQuOTAyMzQgNjM3LjIwNzAzIDk5
NS4xMTcxOSA4MzYuOTE0MDYgODUwLjA5NzY2IDczMi45MTAxNiA4NTAuMDk3NjYgNzcwLjAxOTUz
IDcyMC4yMTQ4NCA2ODIuMTI4OTEgODEyLjAxMTcyIDc3My45MjU3OCAxMTAzLjAyNzM0XSA2OCBb
Njc0LjgwNDY5IDcxNS44MjAzMSA1OTIuNzczNDQgNzE1LjgyMDMxIDY3OC4yMjI2NiA0MzUuMDU4
NTkgNzE1LjgyMDMxIDcxMS45MTQwNiAzNDIuNzczNDQgMCA2NjUuMDM5MDYgMzQyLjc3MzQ0IDEw
NDEuOTkyMTkgNzExLjkxNDA2IDY4Ny4wMTE3MiA3MTUuODIwMzEgMCA0OTMuMTY0MDYgNTk1LjIx
NDg0IDQ3OC4wMjczNCA3MTEuOTE0MDYgNjUxLjg1NTQ3IDkyMy44MjgxMyA2NDUuMDE5NTMgNjUx
Ljg1NTQ3IDU4Mi4wMzEyNV0gOTcgMzIyOSA4MzcuODkwNjMgNTAzNyBbODEwLjA1ODU5IDc0MS4y
MTA5NCA3NDEuMjEwOTRdXQovRFcgMD4+CmVuZG9iago1NDEgMCBvYmoKPDwvRmlsdGVyIC9GbGF0
ZURlY29kZQovTGVuZ3RoIDM0Mz4+IHN0cmVhbQp4nF2Sy26DMBBF9/4KL5tF5AeQh4SQCAkSiz5U
mg8gZqCWikHGWfD3lT00kboA6YzveO54hhXVuTLaUfZhR1WDo502rYV5vFsF9Aa9NkRI2mrlVgp/
NTQTYUV1rpfZwVCZbiRpSin7hF7Pzi70JW/HG2wIe7ctWG16+nIt6g1h9X2afmAA4ygnWUZb6Agr
XpvprRmAspC2rVowTrtley3qp+JrmYDKwALdqLGFeWoU2Mb0QFLOOc9oWpZlmREw7b/zA2bdOvXd
2KCOMppyLnkW6ICUBBKnQNEB6YyUB5ISqUQqAsXHQDsRaH/xVBx9npRCBj9r5YePp20sxvEmiTX5
JZBYbZ2wWIyUY02BwcufuxBEZYzKGO/coTJGZYKN71CZJBjEHvcyI6mIck8iykv/oCfO1wbQsn9b
vwOPwam7tWBcWJQwLD8mbeCxS9M4+Sz//QLPiq1aCmVuZHN0cmVhbQplbmRvYmoKNCAwIG9iago8
PC9UeXBlIC9Gb250Ci9TdWJ0eXBlIC9UeXBlMAovQmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5z
LUJvbGQKL0VuY29kaW5nIC9JZGVudGl0eS1ICi9EZXNjZW5kYW50Rm9udHMgWzU0MCAwIFJdCi9U
b1VuaWNvZGUgNTQxIDAgUj4+CmVuZG9iago1NDIgMCBvYmoKPDwvTGVuZ3RoMSA0NzkxMgovRmls
dGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDEzNDA4Pj4gc3RyZWFtCnic7b0JfFRVti+89nSmGk8N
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
fLbQ4UihmllR7NRhHRMi5AuIJ6Sz2Ez7VFoKW3S13oKFYNyQymgGibsebMajMNTx16/izQIuY0XX
Ic6pAJJfckEK9IKJvrDU4aE9lO72SLcS0V2FGElJiFbjk8b0vqqohnTxbHx5xRcaGePdl6CjUuj1
ZveX7bAlRE6oD4+KE4BaerrIOewt6faWjlnumM1+fftdUVXnnHeByFmG2ytgcjG9d3uSb1uxv2bq
rfiAUGfH3JPf6uokV8csj/M4k4UyO5XbeWn4G6AnjP+ZE/iHU6v/8X88ydvgIelGWIYz4D0SAzUk
BnaJ49KrcBqvhh34HBTg1XAGHwBgoVDKQuFzFgoVLBQqWSgUsFDYwUJhHQuFvSwUVrNQWIYPiM7b
AIlxup6PLQI7WwJHWQXMk1LgKLPCUboNjkoZME+icBTfKx7tFWwIHKXz4ah0Ho4yPxyVxsA8elL0
hACwdXCUuaCUnmtvZWfggBhT/kbcT/6PiZ6HIuaCQ7QQHmIueIi2wEP4Y0gV+8wBh3AWvIOz2s/Q
ZwL7ciMcEsfpl8b7D4n3kVFwiPaAOcQL/ZgD9tN6uFFaDeNpPQwU+zRD5EX/dVJA5CD/mq7XZSeJ
+fmfOd//VyS9isL/O88fpCAFKUhBClKQghSkIAUpSEEKUpCCFKQgBSlIQQpSkIIUpCAFKUhBClKQ
ghSkIAUpSEEKUpCC9H8CURB/W/sfCa+GA///SxOkIAUpSEEK0r/+nkKQghSkIP3PEgWoufaB14rt
f7dcQQpSkIIUpCAFKUhBClKQghSkIAUpSEEKUpCCFKQgBem/TmwFpDIt8JDrIfV/AL+UNWQKZW5k
c3RyZWFtCmVuZG9iago1NDMgMCBvYmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1l
IC9CQUFBQUErRGVqYVZ1U2FucwovRmxhZ3MgNAovQXNjZW50IDkyOC4yMjI2NgovRGVzY2VudCAt
MjM1LjgzOTg0Ci9TdGVtViA0NS44OTg0MzgKL0NhcEhlaWdodCAzNTguMzk4NDQKL0l0YWxpY0Fu
Z2xlIDAKL0ZvbnRCQm94IFstMTAyMC41MDc4MSAtNDYyLjg5MDYzIDE3OTMuNDU3IDEyMzIuNDIx
ODhdCi9Gb250RmlsZTIgNTQyIDAgUj4+CmVuZG9iago1NDQgMCBvYmoKPDwvVHlwZSAvRm9udAov
Rm9udERlc2NyaXB0b3IgNTQzIDAgUgovQmFzZUZvbnQgL0JBQUFBQStEZWphVnVTYW5zCi9TdWJ0
eXBlIC9DSURGb250VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVudGl0eQovQ0lEU3lzdGVtSW5mbyA8
PC9SZWdpc3RyeSAoQWRvYmUpCi9PcmRlcmluZyAoSWRlbnRpdHkpCi9TdXBwbGVtZW50IDA+Pgov
VyBbMCBbNjAwLjA5NzY2IDAgMCAzMTcuODcxMDldIDggWzk1MC4xOTUzMSA3NzkuNzg1MTYgMjc0
LjkwMjM0IDM5MC4xMzY3MiAzOTAuMTM2NzIgMCA4MzcuODkwNjMgMzE3Ljg3MTA5IDM2MC44Mzk4
NCAzMTcuODcxMDkgMzM2LjkxNDA2XSAxOSAyOCA2MzYuMjMwNDcgMjkgWzMzNi45MTQwNiAwIDAg
ODM3Ljg5MDYzIDAgMCAwIDY4NC4wODIwMyA2ODYuMDM1MTYgNjk4LjI0MjE5IDc3MC4wMTk1MyA2
MzEuODM1OTQgNTc1LjE5NTMxIDc3NC45MDIzNCA3NTEuOTUzMTMgMjk0LjkyMTg4IDI5NC45MjE4
OCA2NTUuNzYxNzIgNTU3LjEyODkxIDg2Mi43OTI5NyA3NDguMDQ2ODggNzg3LjEwOTM4IDYwMy4w
MjczNCAwIDY5NC44MjQyMiA2MzQuNzY1NjMgNjEwLjgzOTg0IDczMS45MzM1OSA2ODQuMDgyMDMg
OTg4Ljc2OTUzXSA2OCBbNjEyLjc5Mjk3IDYzNC43NjU2MyA1NDkuODA0NjkgNjM0Ljc2NTYzIDYx
NS4yMzQzOCAzNTIuMDUwNzggNjM0Ljc2NTYzIDYzMy43ODkwNiAyNzcuODMyMDMgMjc3LjgzMjAz
IDU3OS4xMDE1NiAyNzcuODMyMDMgOTc0LjEyMTA5IDYzMy43ODkwNiA2MTEuODE2NDEgNjM0Ljc2
NTYzIDYzNC43NjU2MyA0MTEuMTMyODEgNTIwLjk5NjA5IDM5Mi4wODk4NCA2MzMuNzg5MDYgNTkx
Ljc5Njg4IDgxNy44NzEwOSA1OTEuNzk2ODggNTkxLjc5Njg4IDUyNC45MDIzNF0gMTA3IFsxMDAw
XSAxMTUgWzgzNy44OTA2M10gMTIxIFszMTcuODcxMDldIDE1MyBbODM3Ljg5MDYzXSAyODEyIFsz
MTcuODcxMDldIDMyMjkgWzgzNy44OTA2M10gNTA0MSBbNjg4Ljk2NDg0IDYyOS44ODI4MSA2Mjku
ODgyODEgOTY2Ljc5Njg4XV0KL0RXIDUwMD4+CmVuZG9iago1NDUgMCBvYmoKPDwvRmlsdGVyIC9G
bGF0ZURlY29kZQovTGVuZ3RoIDMzNz4+IHN0cmVhbQp4nF2SzW6DMAyA73mKHNdDRYDSDgkhQRgS
h/1orA9AiWFII0QhPfD2U+yulXYA63Ps5AMnkE3V6Mnx4MMufQuOD5NWFtblanvgFxgnzcKIq6l3
N8J3P3eGBbKp2m11MDd6WFiWcR58wjitzm78qVDLBXYseLcK7KRH/nSW7Y4F7dWYH5hBOy5YnnMF
Awvka2feuhl4gG37RoF2k9v2Z9k+Kr42AzxCDsmmXxSspuvBdnoElgkhRM6zuq7rnIFW/9ZT6roM
/XdnsTrOeSZEJHJGwVNcIR1LpCJFOlFlGRKlRCeklKhCKupjzrNIhDGRJMJdZFp5isII7W4exz+r
x0c844ZCkl2Cp4gXpLCiZEnKB1ImuwPZxQklCwxJhMkDVSbUfvSVYVyGOffBr9WlEDctEvH/z8/5
Ppz+ai1oh5cBB+JHMWm43xezGN/ln197MafUCmVuZHN0cmVhbQplbmRvYmoKNSAwIG9iago8PC9U
eXBlIC9Gb250Ci9TdWJ0eXBlIC9UeXBlMAovQmFzZUZvbnQgL0JBQUFBQStEZWphVnVTYW5zCi9F
bmNvZGluZyAvSWRlbnRpdHktSAovRGVzY2VuZGFudEZvbnRzIFs1NDQgMCBSXQovVG9Vbmljb2Rl
IDU0NSAwIFI+PgplbmRvYmoKeHJlZgowIDU0NgowMDAwMDAwMDAwIDY1NTM1IGYgCjAwMDAwMDAw
MTUgMDAwMDAgbiAKMDAwMDE4Njc2NSAwMDAwMCBuIAowMDAwMDAwMjg3IDAwMDAwIG4gCjAwMDAy
NTk2ODMgMDAwMDAgbiAKMDAwMDI3NTAxMyAwMDAwMCBuIAowMDAwMDAwNjkyIDAwMDAwIG4gCjAw
MDAwMDAzMjQgMDAwMDAgbiAKMDAwMDAyNjk5MSAwMDAwMCBuIAowMDAwMTg3MDI4IDAwMDAwIG4g
CjAwMDAwMzQxNTUgMDAwMDAgbiAKMDAwMDE4NzI2OSAwMDAwMCBuIAowMDAwMDQwNTI2IDAwMDAw
IG4gCjAwMDAwNDA2MDMgMDAwMDAgbiAKMDAwMDA0MDY4MiAwMDAwMCBuIAowMDAwMDc5NTE1IDAw
MDAwIG4gCjAwMDAxMTk5NTEgMDAwMDAgbiAKMDAwMDE1OTQyNyAwMDAwMCBuIAowMDAwMTg3NTg0
IDAwMDAwIG4gCjAwMDAxNzUzMzggMDAwMDAgbiAKMDAwMDE4NzgyNiAwMDAwMCBuIAowMDAwMTg1
ODQ0IDAwMDAwIG4gCjAwMDAxODgwNTggMDAwMDAgbiAKMDAwMDI0NjE0NyAwMDAwMCBuIAowMDAw
MjQyNTYwIDAwMDAwIG4gCjAwMDAxODgyMTggMDAwMDAgbiAKMDAwMDE4ODE0MSAwMDAwMCBuIAow
MDAwMTg4MzYwIDAwMDAwIG4gCjAwMDAxODgyODMgMDAwMDAgbiAKMDAwMDE4ODUwOSAwMDAwMCBu
IAowMDAwMTg4NDMyIDAwMDAwIG4gCjAwMDAxODk1MzEgMDAwMDAgbiAKMDAwMDE4ODgwMSAwMDAw
MCBuIAowMDAwMTg4NTczIDAwMDAwIG4gCjAwMDAxODg2NDUgMDAwMDAgbiAKMDAwMDE4ODcyMyAw
MDAwMCBuIAowMDAwMTg5NDIyIDAwMDAwIG4gCjAwMDAxODg4ODIgMDAwMDAgbiAKMDAwMDE4ODk1
NCAwMDAwMCBuIAowMDAwMTg5MDMyIDAwMDAwIG4gCjAwMDAxODkxMTAgMDAwMDAgbiAKMDAwMDE4
OTE4OCAwMDAwMCBuIAowMDAwMTg5MjY2IDAwMDAwIG4gCjAwMDAxODkzNDQgMDAwMDAgbiAKMDAw
MDE4OTc5OSAwMDAwMCBuIAowMDAwMTg5NjQzIDAwMDAwIG4gCjAwMDAxODk3MjEgMDAwMDAgbiAK
MDAwMDE4OTk1MCAwMDAwMCBuIAowMDAwMTg5ODcyIDAwMDAwIG4gCjAwMDAxOTAwMTQgMDAwMDAg
biAKMDAwMDE5MDE5MSAwMDAwMCBuIAowMDAwMTkwMTEzIDAwMDAwIG4gCjAwMDAyMDIzNDggMDAw
MDAgbiAKMDAwMDE5MTA1MCAwMDAwMCBuIAowMDAwMTkwMzQ4IDAwMDAwIG4gCjAwMDAxOTAyNzAg
MDAwMDAgbiAKMDAwMDE5MDYwOCAwMDAwMCBuIAowMDAwMTkwNTMwIDAwMDAwIG4gCjAwMDAxOTA4
NjggMDAwMDAgbiAKMDAwMDE5MDc5MCAwMDAwMCBuIAowMDAwMTkxMzgzIDAwMDAwIG4gCjAwMDAx
OTEyMDkgMDAwMDAgbiAKMDAwMDE5MTEzMSAwMDAwMCBuIAowMDAwMTkyMTYyIDAwMDAwIG4gCjAw
MDAxOTE1MjYgMDAwMDAgbiAKMDAwMDE5MTQ0OCAwMDAwMCBuIAowMDAwMTkxNzY0IDAwMDAwIG4g
CjAwMDAxOTE2ODYgMDAwMDAgbiAKMDAwMDE5MjAwMiAwMDAwMCBuIAowMDAwMTkxOTI0IDAwMDAw
IG4gCjAwMDAxOTI5NTcgMDAwMDAgbiAKMDAwMDE5MjMyMSAwMDAwMCBuIAowMDAwMTkyMjQzIDAw
MDAwIG4gCjAwMDAxOTI1NTkgMDAwMDAgbiAKMDAwMDE5MjQ4MSAwMDAwMCBuIAowMDAwMTkyNzk3
IDAwMDAwIG4gCjAwMDAxOTI3MTkgMDAwMDAgbiAKMDAwMDE5Mzc1MiAwMDAwMCBuIAowMDAwMTkz
MTE2IDAwMDAwIG4gCjAwMDAxOTMwMzggMDAwMDAgbiAKMDAwMDE5MzM1NCAwMDAwMCBuIAowMDAw
MTkzMjc2IDAwMDAwIG4gCjAwMDAxOTM1OTIgMDAwMDAgbiAKMDAwMDE5MzUxNCAwMDAwMCBuIAow
MDAwMTk0MDg1IDAwMDAwIG4gCjAwMDAxOTM5MTEgMDAwMDAgbiAKMDAwMDE5MzgzMyAwMDAwMCBu
IAowMDAwMTk0ODYxIDAwMDAwIG4gCjAwMDAxOTQyMjcgMDAwMDAgbiAKMDAwMDE5NDE1MCAwMDAw
MCBuIAowMDAwMTk0NDY0IDAwMDAwIG4gCjAwMDAxOTQzODcgMDAwMDAgbiAKMDAwMDE5NDcwMSAw
MDAwMCBuIAowMDAwMTk0NjI0IDAwMDAwIG4gCjAwMDAxOTU2NTUgMDAwMDAgbiAKMDAwMDE5NTAx
OSAwMDAwMCBuIAowMDAwMTk0OTQyIDAwMDAwIG4gCjAwMDAxOTUyNTYgMDAwMDAgbiAKMDAwMDE5
NTE3OSAwMDAwMCBuIAowMDAwMTk1NDk0IDAwMDAwIG4gCjAwMDAxOTU0MTYgMDAwMDAgbiAKMDAw
MDE5NjQ2NSAwMDAwMCBuIAowMDAwMTk1ODE2IDAwMDAwIG4gCjAwMDAxOTU3MzYgMDAwMDAgbiAK
MDAwMDE5NjA1OSAwMDAwMCBuIAowMDAwMTk1OTc5IDAwMDAwIG4gCjAwMDAxOTYzMDIgMDAwMDAg
biAKMDAwMDE5NjIyMiAwMDAwMCBuIAowMDAwMTk2ODA3IDAwMDAwIG4gCjAwMDAxOTY2MzAgMDAw
MDAgbiAKMDAwMDE5NjU1MCAwMDAwMCBuIAowMDAwMTk3ODY5IDAwMDAwIG4gCjAwMDAxOTY5NTQg
MDAwMDAgbiAKMDAwMDE5Njg3NCAwMDAwMCBuIAowMDAwMTk3MTk3IDAwMDAwIG4gCjAwMDAxOTcx
MTcgMDAwMDAgbiAKMDAwMDE5NzY4MCAwMDAwMCBuIAowMDAwMTk3MzYwIDAwMDAwIG4gCjAwMDAx
OTc0NDAgMDAwMDAgbiAKMDAwMDE5NzUyMCAwMDAwMCBuIAowMDAwMTk3NjAwIDAwMDAwIG4gCjAw
MDAxOTg2ODMgMDAwMDAgbiAKMDAwMDE5ODAzNCAwMDAwMCBuIAowMDAwMTk3OTU0IDAwMDAwIG4g
CjAwMDAxOTgyNzcgMDAwMDAgbiAKMDAwMDE5ODE5NyAwMDAwMCBuIAowMDAwMTk4NTIwIDAwMDAw
IG4gCjAwMDAxOTg0NDAgMDAwMDAgbiAKMDAwMDE5OTQ5NyAwMDAwMCBuIAowMDAwMTk4ODQ4IDAw
MDAwIG4gCjAwMDAxOTg3NjggMDAwMDAgbiAKMDAwMDE5OTA5MSAwMDAwMCBuIAowMDAwMTk5MDEx
IDAwMDAwIG4gCjAwMDAxOTkzMzQgMDAwMDAgbiAKMDAwMDE5OTI1NCAwMDAwMCBuIAowMDAwMjAw
MzExIDAwMDAwIG4gCjAwMDAxOTk2NjIgMDAwMDAgbiAKMDAwMDE5OTU4MiAwMDAwMCBuIAowMDAw
MTk5OTA1IDAwMDAwIG4gCjAwMDAxOTk4MjUgMDAwMDAgbiAKMDAwMDIwMDE0OCAwMDAwMCBuIAow
MDAwMjAwMDY4IDAwMDAwIG4gCjAwMDAyMDExMjUgMDAwMDAgbiAKMDAwMDIwMDQ3NiAwMDAwMCBu
IAowMDAwMjAwMzk2IDAwMDAwIG4gCjAwMDAyMDA3MTkgMDAwMDAgbiAKMDAwMDIwMDYzOSAwMDAw
MCBuIAowMDAwMjAwOTYyIDAwMDAwIG4gCjAwMDAyMDA4ODIgMDAwMDAgbiAKMDAwMDIwMTQ2NyAw
MDAwMCBuIAowMDAwMjAxMjkwIDAwMDAwIG4gCjAwMDAyMDEyMTAgMDAwMDAgbiAKMDAwMDIwMjI2
MyAwMDAwMCBuIAowMDAwMjAxNjE0IDAwMDAwIG4gCjAwMDAyMDE1MzQgMDAwMDAgbiAKMDAwMDIw
MTg1NyAwMDAwMCBuIAowMDAwMjAxNzc3IDAwMDAwIG4gCjAwMDAyMDIxMDAgMDAwMDAgbiAKMDAw
MDIwMjAyMCAwMDAwMCBuIAowMDAwMjAzMDY0IDAwMDAwIG4gCjAwMDAyMDI1ODQgMDAwMDAgbiAK
MDAwMDIwMjY2NCAwMDAwMCBuIAowMDAwMjAyNzQ0IDAwMDAwIG4gCjAwMDAyMDI4MjQgMDAwMDAg
biAKMDAwMDIwMjkwNCAwMDAwMCBuIAowMDAwMjAyOTg0IDAwMDAwIG4gCjAwMDAyMDMyNTIgMDAw
MDAgbiAKMDAwMDIwMzE3MiAwMDAwMCBuIAowMDAwMjAzNDEzIDAwMDAwIG4gCjAwMDAyMDMzMzMg
MDAwMDAgbiAKMDAwMDIwMzU1OSAwMDAwMCBuIAowMDAwMjAzNDc5IDAwMDAwIG4gCjAwMDAyMDM2
MzMgMDAwMDAgbiAKMDAwMDIwMzcxMiAwMDAwMCBuIAowMDAwMjAzODcxIDAwMDAwIG4gCjAwMDAy
MDM3OTEgMDAwMDAgbiAKMDAwMDIwMzk0NSAwMDAwMCBuIAowMDAwMjA0MDI0IDAwMDAwIG4gCjAw
MDAyMDQxODMgMDAwMDAgbiAKMDAwMDIwNDEwMyAwMDAwMCBuIAowMDAwMjA0MjU3IDAwMDAwIG4g
CjAwMDAyMDQzMzYgMDAwMDAgbiAKMDAwMDIwNDQ5NyAwMDAwMCBuIAowMDAwMjA0NDE2IDAwMDAw
IG4gCjAwMDAyMDQ1NzEgMDAwMDAgbiAKMDAwMDIwNDY1MSAwMDAwMCBuIAowMDAwMjA0ODEyIDAw
MDAwIG4gCjAwMDAyMDQ3MzEgMDAwMDAgbiAKMDAwMDIwNDg4NiAwMDAwMCBuIAowMDAwMjA0OTY2
IDAwMDAwIG4gCjAwMDAyMDYzMzggMDAwMDAgbiAKMDAwMDIwNTI4MyAwMDAwMCBuIAowMDAwMjA1
MDQ2IDAwMDAwIG4gCjAwMDAyMDUxMjEgMDAwMDAgbiAKMDAwMDIwNTIwMiAwMDAwMCBuIAowMDAw
MjA1NjA2IDAwMDAwIG4gCjAwMDAyMDUzNjkgMDAwMDAgbiAKMDAwMDIwNTQ0NCAwMDAwMCBuIAow
MDAwMjA1NTI1IDAwMDAwIG4gCjAwMDAyMDU5MjkgMDAwMDAgbiAKMDAwMDIwNTY5MiAwMDAwMCBu
IAowMDAwMjA1NzY3IDAwMDAwIG4gCjAwMDAyMDU4NDggMDAwMDAgbiAKMDAwMDIwNjI1MiAwMDAw
MCBuIAowMDAwMjA2MDE1IDAwMDAwIG4gCjAwMDAyMDYwOTAgMDAwMDAgbiAKMDAwMDIwNjE3MSAw
MDAwMCBuIAowMDAwMjA2NTUwIDAwMDAwIG4gCjAwMDAyMDY0NjkgMDAwMDAgbiAKMDAwMDIwODI0
NyAwMDAwMCBuIAowMDAwMjA2ODY5IDAwMDAwIG4gCjAwMDAyMDY2MzIgMDAwMDAgbiAKMDAwMDIw
NjcwNyAwMDAwMCBuIAowMDAwMjA2Nzg4IDAwMDAwIG4gCjAwMDAyMDcxOTIgMDAwMDAgbiAKMDAw
MDIwNjk1NSAwMDAwMCBuIAowMDAwMjA3MDMwIDAwMDAwIG4gCjAwMDAyMDcxMTEgMDAwMDAgbiAK
MDAwMDIwNzUxNSAwMDAwMCBuIAowMDAwMjA3Mjc4IDAwMDAwIG4gCjAwMDAyMDczNTMgMDAwMDAg
biAKMDAwMDIwNzQzNCAwMDAwMCBuIAowMDAwMjA3ODM4IDAwMDAwIG4gCjAwMDAyMDc2MDEgMDAw
MDAgbiAKMDAwMDIwNzY3NiAwMDAwMCBuIAowMDAwMjA3NzU3IDAwMDAwIG4gCjAwMDAyMDgxNjEg
MDAwMDAgbiAKMDAwMDIwNzkyNCAwMDAwMCBuIAowMDAwMjA3OTk5IDAwMDAwIG4gCjAwMDAyMDgw
ODAgMDAwMDAgbiAKMDAwMDIwODQ2NyAwMDAwMCBuIAowMDAwMjA4Mzg2IDAwMDAwIG4gCjAwMDAy
MDg2MzAgMDAwMDAgbiAKMDAwMDIwODU0OSAwMDAwMCBuIAowMDAwMjA5MDE5IDAwMDAwIG4gCjAw
MDAyMDg2OTYgMDAwMDAgbiAKMDAwMDIwODkzNiAwMDAwMCBuIAowMDAwMjA4Nzc0IDAwMDAwIG4g
CjAwMDAyMDg4NTUgMDAwMDAgbiAKMDAwMDIwOTQyMyAwMDAwMCBuIAowMDAwMjA5MTAwIDAwMDAw
IG4gCjAwMDAyMDkzNDAgMDAwMDAgbiAKMDAwMDIwOTE3OCAwMDAwMCBuIAowMDAwMjA5MjU5IDAw
MDAwIG4gCjAwMDAyMDk4MjcgMDAwMDAgbiAKMDAwMDIwOTUwNCAwMDAwMCBuIAowMDAwMjA5NzQ0
IDAwMDAwIG4gCjAwMDAyMDk1ODIgMDAwMDAgbiAKMDAwMDIwOTY2MyAwMDAwMCBuIAowMDAwMjA5
OTg5IDAwMDAwIG4gCjAwMDAyMDk5MDggMDAwMDAgbiAKMDAwMDIxMDEzNiAwMDAwMCBuIAowMDAw
MjEwMDU1IDAwMDAwIG4gCjAwMDAyMTA0NjEgMDAwMDAgbiAKMDAwMDIxMDIxOCAwMDAwMCBuIAow
MDAwMjEwMjk5IDAwMDAwIG4gCjAwMDAyMTAzODAgMDAwMDAgbiAKMDAwMDIxODU1MyAwMDAwMCBu
IAowMDAwMjEyMTQ3IDAwMDAwIG4gCjAwMDAyMTA2MjYgMDAwMDAgbiAKMDAwMDIxMDU0NSAwMDAw
MCBuIAowMDAwMjEwODkzIDAwMDAwIG4gCjAwMDAyMTA4MTIgMDAwMDAgbiAKMDAwMDIxMTE2MCAw
MDAwMCBuIAowMDAwMjExMDc5IDAwMDAwIG4gCjAwMDAyMTE0MjcgMDAwMDAgbiAKMDAwMDIxMTM0
NiAwMDAwMCBuIAowMDAwMjExNjk0IDAwMDAwIG4gCjAwMDAyMTE2MTMgMDAwMDAgbiAKMDAwMDIx
MTk2MSAwMDAwMCBuIAowMDAwMjExODgwIDAwMDAwIG4gCjAwMDAyMTM3MjEgMDAwMDAgbiAKMDAw
MDIxMjMzOCAwMDAwMCBuIAowMDAwMjEyMjU3IDAwMDAwIG4gCjAwMDAyMTI1ODIgMDAwMDAgbiAK
MDAwMDIxMjUwMSAwMDAwMCBuIAowMDAwMjEyODI2IDAwMDAwIG4gCjAwMDAyMTI3NDUgMDAwMDAg
biAKMDAwMDIxMzA3MCAwMDAwMCBuIAowMDAwMjEyOTg5IDAwMDAwIG4gCjAwMDAyMTMzMTQgMDAw
MDAgbiAKMDAwMDIxMzIzMyAwMDAwMCBuIAowMDAwMjEzNTU4IDAwMDAwIG4gCjAwMDAyMTM0Nzcg
MDAwMDAgbiAKMDAwMDIxNTI5NSAwMDAwMCBuIAowMDAwMjEzOTEyIDAwMDAwIG4gCjAwMDAyMTM4
MzEgMDAwMDAgbiAKMDAwMDIxNDE1NiAwMDAwMCBuIAowMDAwMjE0MDc1IDAwMDAwIG4gCjAwMDAy
MTQ0MDAgMDAwMDAgbiAKMDAwMDIxNDMxOSAwMDAwMCBuIAowMDAwMjE0NjQ0IDAwMDAwIG4gCjAw
MDAyMTQ1NjMgMDAwMDAgbiAKMDAwMDIxNDg4OCAwMDAwMCBuIAowMDAwMjE0ODA3IDAwMDAwIG4g
CjAwMDAyMTUxMzIgMDAwMDAgbiAKMDAwMDIxNTA1MSAwMDAwMCBuIAowMDAwMjE2ODY5IDAwMDAw
IG4gCjAwMDAyMTU0ODYgMDAwMDAgbiAKMDAwMDIxNTQwNSAwMDAwMCBuIAowMDAwMjE1NzMwIDAw
MDAwIG4gCjAwMDAyMTU2NDkgMDAwMDAgbiAKMDAwMDIxNTk3NCAwMDAwMCBuIAowMDAwMjE1ODkz
IDAwMDAwIG4gCjAwMDAyMTYyMTggMDAwMDAgbiAKMDAwMDIxNjEzNyAwMDAwMCBuIAowMDAwMjE2
NDYyIDAwMDAwIG4gCjAwMDAyMTYzODEgMDAwMDAgbiAKMDAwMDIxNjcwNiAwMDAwMCBuIAowMDAw
MjE2NjI1IDAwMDAwIG4gCjAwMDAyMTg0NDMgMDAwMDAgbiAKMDAwMDIxNzA2MCAwMDAwMCBuIAow
MDAwMjE2OTc5IDAwMDAwIG4gCjAwMDAyMTczMDQgMDAwMDAgbiAKMDAwMDIxNzIyMyAwMDAwMCBu
IAowMDAwMjE3NTQ4IDAwMDAwIG4gCjAwMDAyMTc0NjcgMDAwMDAgbiAKMDAwMDIxNzc5MiAwMDAw
MCBuIAowMDAwMjE3NzExIDAwMDAwIG4gCjAwMDAyMTgwMzYgMDAwMDAgbiAKMDAwMDIxNzk1NSAw
MDAwMCBuIAowMDAwMjE4MjgwIDAwMDAwIG4gCjAwMDAyMTgxOTkgMDAwMDAgbiAKMDAwMDIyMDk2
NCAwMDAwMCBuIAowMDAwMjE4OTA3IDAwMDAwIG4gCjAwMDAyMTg2NzAgMDAwMDAgbiAKMDAwMDIx
ODc0NSAwMDAwMCBuIAowMDAwMjE4ODI2IDAwMDAwIG4gCjAwMDAyMTkyMzAgMDAwMDAgbiAKMDAw
MDIxODk5MyAwMDAwMCBuIAowMDAwMjE5MDY4IDAwMDAwIG4gCjAwMDAyMTkxNDkgMDAwMDAgbiAK
MDAwMDIxOTU1MyAwMDAwMCBuIAowMDAwMjE5MzE2IDAwMDAwIG4gCjAwMDAyMTkzOTEgMDAwMDAg
biAKMDAwMDIxOTQ3MiAwMDAwMCBuIAowMDAwMjIwMDM4IDAwMDAwIG4gCjAwMDAyMTk2MzkgMDAw
MDAgbiAKMDAwMDIxOTcxNCAwMDAwMCBuIAowMDAwMjE5Nzk1IDAwMDAwIG4gCjAwMDAyMTk4NzYg
MDAwMDAgbiAKMDAwMDIxOTk1NyAwMDAwMCBuIAowMDAwMjIwMzc3IDAwMDAwIG4gCjAwMDAyMjAx
NDAgMDAwMDAgbiAKMDAwMDIyMDIxNSAwMDAwMCBuIAowMDAwMjIwMjk2IDAwMDAwIG4gCjAwMDAy
MjA4NjIgMDAwMDAgbiAKMDAwMDIyMDQ2MyAwMDAwMCBuIAowMDAwMjIwNTM4IDAwMDAwIG4gCjAw
MDAyMjA2MTkgMDAwMDAgbiAKMDAwMDIyMDcwMCAwMDAwMCBuIAowMDAwMjIwNzgxIDAwMDAwIG4g
CjAwMDAyMjExOTIgMDAwMDAgbiAKMDAwMDIyMTExMSAwMDAwMCBuIAowMDAwMjIxMzU1IDAwMDAw
IG4gCjAwMDAyMjEyNzQgMDAwMDAgbiAKMDAwMDI0MTU3OSAwMDAwMCBuIAowMDAwMjI0MzY4IDAw
MDAwIG4gCjAwMDAyMjE1MDIgMDAwMDAgbiAKMDAwMDIyMTQyMSAwMDAwMCBuIAowMDAwMjIxNzY5
IDAwMDAwIG4gCjAwMDAyMjE2ODggMDAwMDAgbiAKMDAwMDIyMjAzNyAwMDAwMCBuIAowMDAwMjIx
OTU2IDAwMDAwIG4gCjAwMDAyMjIzMDUgMDAwMDAgbiAKMDAwMDIyMjIyNCAwMDAwMCBuIAowMDAw
MjIyNTczIDAwMDAwIG4gCjAwMDAyMjI0OTIgMDAwMDAgbiAKMDAwMDIyMjg0MSAwMDAwMCBuIAow
MDAwMjIyNzYwIDAwMDAwIG4gCjAwMDAyMjMxMDkgMDAwMDAgbiAKMDAwMDIyMzAyOCAwMDAwMCBu
IAowMDAwMjIzMzc3IDAwMDAwIG4gCjAwMDAyMjMyOTYgMDAwMDAgbiAKMDAwMDIyMzY0NSAwMDAw
MCBuIAowMDAwMjIzNTY0IDAwMDAwIG4gCjAwMDAyMjM5MTMgMDAwMDAgbiAKMDAwMDIyMzgzMiAw
MDAwMCBuIAowMDAwMjI0MTgxIDAwMDAwIG4gCjAwMDAyMjQxMDAgMDAwMDAgbiAKMDAwMDIyNzIw
NCAwMDAwMCBuIAowMDAwMjI0NTk5IDAwMDAwIG4gCjAwMDAyMjQ1MTggMDAwMDAgbiAKMDAwMDIy
NDg0MyAwMDAwMCBuIAowMDAwMjI0NzYyIDAwMDAwIG4gCjAwMDAyMjUwODcgMDAwMDAgbiAKMDAw
MDIyNTAwNiAwMDAwMCBuIAowMDAwMjI1MzMxIDAwMDAwIG4gCjAwMDAyMjUyNTAgMDAwMDAgbiAK
MDAwMDIyNTU3NSAwMDAwMCBuIAowMDAwMjI1NDk0IDAwMDAwIG4gCjAwMDAyMjU4MTkgMDAwMDAg
biAKMDAwMDIyNTczOCAwMDAwMCBuIAowMDAwMjI2MDYzIDAwMDAwIG4gCjAwMDAyMjU5ODIgMDAw
MDAgbiAKMDAwMDIyNjMwNyAwMDAwMCBuIAowMDAwMjI2MjI2IDAwMDAwIG4gCjAwMDAyMjY1NTEg
MDAwMDAgbiAKMDAwMDIyNjQ3MCAwMDAwMCBuIAowMDAwMjI2Nzk2IDAwMDAwIG4gCjAwMDAyMjY3
MTQgMDAwMDAgbiAKMDAwMDIyNzA0MSAwMDAwMCBuIAowMDAwMjI2OTU5IDAwMDAwIG4gCjAwMDAy
MzAwNDkgMDAwMDAgbiAKMDAwMDIyNzQzNiAwMDAwMCBuIAowMDAwMjI3MzU0IDAwMDAwIG4gCjAw
MDAyMjc2ODEgMDAwMDAgbiAKMDAwMDIyNzU5OSAwMDAwMCBuIAowMDAwMjI3OTI2IDAwMDAwIG4g
CjAwMDAyMjc4NDQgMDAwMDAgbiAKMDAwMDIyODE3MSAwMDAwMCBuIAowMDAwMjI4MDg5IDAwMDAw
IG4gCjAwMDAyMjg0MTYgMDAwMDAgbiAKMDAwMDIyODMzNCAwMDAwMCBuIAowMDAwMjI4NjYxIDAw
MDAwIG4gCjAwMDAyMjg1NzkgMDAwMDAgbiAKMDAwMDIyODkwNiAwMDAwMCBuIAowMDAwMjI4ODI0
IDAwMDAwIG4gCjAwMDAyMjkxNTEgMDAwMDAgbiAKMDAwMDIyOTA2OSAwMDAwMCBuIAowMDAwMjI5
Mzk2IDAwMDAwIG4gCjAwMDAyMjkzMTQgMDAwMDAgbiAKMDAwMDIyOTY0MSAwMDAwMCBuIAowMDAw
MjI5NTU5IDAwMDAwIG4gCjAwMDAyMjk4ODYgMDAwMDAgbiAKMDAwMDIyOTgwNCAwMDAwMCBuIAow
MDAwMjMyODk0IDAwMDAwIG4gCjAwMDAyMzAyODEgMDAwMDAgbiAKMDAwMDIzMDE5OSAwMDAwMCBu
IAowMDAwMjMwNTI2IDAwMDAwIG4gCjAwMDAyMzA0NDQgMDAwMDAgbiAKMDAwMDIzMDc3MSAwMDAw
MCBuIAowMDAwMjMwNjg5IDAwMDAwIG4gCjAwMDAyMzEwMTYgMDAwMDAgbiAKMDAwMDIzMDkzNCAw
MDAwMCBuIAowMDAwMjMxMjYxIDAwMDAwIG4gCjAwMDAyMzExNzkgMDAwMDAgbiAKMDAwMDIzMTUw
NiAwMDAwMCBuIAowMDAwMjMxNDI0IDAwMDAwIG4gCjAwMDAyMzE3NTEgMDAwMDAgbiAKMDAwMDIz
MTY2OSAwMDAwMCBuIAowMDAwMjMxOTk2IDAwMDAwIG4gCjAwMDAyMzE5MTQgMDAwMDAgbiAKMDAw
MDIzMjI0MSAwMDAwMCBuIAowMDAwMjMyMTU5IDAwMDAwIG4gCjAwMDAyMzI0ODYgMDAwMDAgbiAK
MDAwMDIzMjQwNCAwMDAwMCBuIAowMDAwMjMyNzMxIDAwMDAwIG4gCjAwMDAyMzI2NDkgMDAwMDAg
biAKMDAwMDIzNTczOSAwMDAwMCBuIAowMDAwMjMzMTI2IDAwMDAwIG4gCjAwMDAyMzMwNDQgMDAw
MDAgbiAKMDAwMDIzMzM3MSAwMDAwMCBuIAowMDAwMjMzMjg5IDAwMDAwIG4gCjAwMDAyMzM2MTYg
MDAwMDAgbiAKMDAwMDIzMzUzNCAwMDAwMCBuIAowMDAwMjMzODYxIDAwMDAwIG4gCjAwMDAyMzM3
NzkgMDAwMDAgbiAKMDAwMDIzNDEwNiAwMDAwMCBuIAowMDAwMjM0MDI0IDAwMDAwIG4gCjAwMDAy
MzQzNTEgMDAwMDAgbiAKMDAwMDIzNDI2OSAwMDAwMCBuIAowMDAwMjM0NTk2IDAwMDAwIG4gCjAw
MDAyMzQ1MTQgMDAwMDAgbiAKMDAwMDIzNDg0MSAwMDAwMCBuIAowMDAwMjM0NzU5IDAwMDAwIG4g
CjAwMDAyMzUwODYgMDAwMDAgbiAKMDAwMDIzNTAwNCAwMDAwMCBuIAowMDAwMjM1MzMxIDAwMDAw
IG4gCjAwMDAyMzUyNDkgMDAwMDAgbiAKMDAwMDIzNTU3NiAwMDAwMCBuIAowMDAwMjM1NDk0IDAw
MDAwIG4gCjAwMDAyMzg1ODQgMDAwMDAgbiAKMDAwMDIzNTk3MSAwMDAwMCBuIAowMDAwMjM1ODg5
IDAwMDAwIG4gCjAwMDAyMzYyMTYgMDAwMDAgbiAKMDAwMDIzNjEzNCAwMDAwMCBuIAowMDAwMjM2
NDYxIDAwMDAwIG4gCjAwMDAyMzYzNzkgMDAwMDAgbiAKMDAwMDIzNjcwNiAwMDAwMCBuIAowMDAw
MjM2NjI0IDAwMDAwIG4gCjAwMDAyMzY5NTEgMDAwMDAgbiAKMDAwMDIzNjg2OSAwMDAwMCBuIAow
MDAwMjM3MTk2IDAwMDAwIG4gCjAwMDAyMzcxMTQgMDAwMDAgbiAKMDAwMDIzNzQ0MSAwMDAwMCBu
IAowMDAwMjM3MzU5IDAwMDAwIG4gCjAwMDAyMzc2ODYgMDAwMDAgbiAKMDAwMDIzNzYwNCAwMDAw
MCBuIAowMDAwMjM3OTMxIDAwMDAwIG4gCjAwMDAyMzc4NDkgMDAwMDAgbiAKMDAwMDIzODE3NiAw
MDAwMCBuIAowMDAwMjM4MDk0IDAwMDAwIG4gCjAwMDAyMzg0MjEgMDAwMDAgbiAKMDAwMDIzODMz
OSAwMDAwMCBuIAowMDAwMjQxNDI5IDAwMDAwIG4gCjAwMDAyMzg4MTYgMDAwMDAgbiAKMDAwMDIz
ODczNCAwMDAwMCBuIAowMDAwMjM5MDYxIDAwMDAwIG4gCjAwMDAyMzg5NzkgMDAwMDAgbiAKMDAw
MDIzOTMwNiAwMDAwMCBuIAowMDAwMjM5MjI0IDAwMDAwIG4gCjAwMDAyMzk1NTEgMDAwMDAgbiAK
MDAwMDIzOTQ2OSAwMDAwMCBuIAowMDAwMjM5Nzk2IDAwMDAwIG4gCjAwMDAyMzk3MTQgMDAwMDAg
biAKMDAwMDI0MDA0MSAwMDAwMCBuIAowMDAwMjM5OTU5IDAwMDAwIG4gCjAwMDAyNDAyODYgMDAw
MDAgbiAKMDAwMDI0MDIwNCAwMDAwMCBuIAowMDAwMjQwNTMxIDAwMDAwIG4gCjAwMDAyNDA0NDkg
MDAwMDAgbiAKMDAwMDI0MDc3NiAwMDAwMCBuIAowMDAwMjQwNjk0IDAwMDAwIG4gCjAwMDAyNDEw
MjEgMDAwMDAgbiAKMDAwMDI0MDkzOSAwMDAwMCBuIAowMDAwMjQxMjY2IDAwMDAwIG4gCjAwMDAy
NDExODQgMDAwMDAgbiAKMDAwMDI0MTc5NSAwMDAwMCBuIAowMDAwMjQxNzEzIDAwMDAwIG4gCjAw
MDAyNDE5NjAgMDAwMDAgbiAKMDAwMDI0MTg3OCAwMDAwMCBuIAowMDAwMjQyMTkwIDAwMDAwIG4g
CjAwMDAyNDIwMjYgMDAwMDAgbiAKMDAwMDI0MjEwOCAwMDAwMCBuIAowMDAwMjQyMzQ4IDAwMDAw
IG4gCjAwMDAyNDIyNjYgMDAwMDAgbiAKMDAwMDI0MjQ5NCAwMDAwMCBuIAowMDAwMjQyNDE0IDAw
MDAwIG4gCjAwMDAyNDMwMTIgMDAwMDAgbiAKMDAwMDI0MzMwNCAwMDAwMCBuIAowMDAwMjQzNjY5
IDAwMDAwIG4gCjAwMDAyNDQxNDQgMDAwMDAgbiAKMDAwMDI0NTQ1OSAwMDAwMCBuIAowMDAwMjQ1
NDg2IDAwMDAwIG4gCjAwMDAyNDU1ODMgMDAwMDAgbiAKMDAwMDI0NjExMCAwMDAwMCBuIAowMDAw
MjQ2MjU2IDAwMDAwIG4gCjAwMDAyNDY0NTMgMDAwMDAgbiAKMDAwMDI1ODEwOSAwMDAwMCBuIAow
MDAwMjU4MzYxIDAwMDAwIG4gCjAwMDAyNTkyNjggMDAwMDAgbiAKMDAwMDI1OTgzMiAwMDAwMCBu
IAowMDAwMjczMzI5IDAwMDAwIG4gCjAwMDAyNzM1NzUgMDAwMDAgbiAKMDAwMDI3NDYwNCAwMDAw
MCBuIAp0cmFpbGVyCjw8L1NpemUgNTQ2Ci9Sb290IDUzNyAwIFIKL0luZm8gMSAwIFI+PgpzdGFy
dHhyZWYKMjc1MTU3CiUlRU9GCg==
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
