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
  bool hinted = false; double hP = 0, hTol = 0;  // Tracked search: only jumps near whole periods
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
    bool hint = false, autoBuf = false;  // experimental: Tracked search, Auto buffer (both off = classic)
    int splice = 0;  // experimental: 0 smart (search), 1 blind (fixed jump + crossfade), 2 raw (fixed jump, hard cut)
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
  // Shared pitch tracker (experimental): YIN on a ~3 kHz copy, every ~10 ms. period is in full-rate samples.
  static constexpr int kDetN = 256, kDetW = 100, kDetMaxLag = 100, kDetHop = 45;
  std::array<float, kDetN> det{}; int detPos = 0, detFill = 0, detPhase = 0, detDec = 4, detHop = 0; float detAcc = 0;
  LR4 detLp;  // ~1 kHz low-pass before the tracker's decimation, so upper harmonics don't alias
  float period = 0, conf = 0; bool winPending = false;
  int64_t statSplices = 0; double statNcc = 0.0, blindN = 0.0;  // debug counters (lab readouts), never affect the sound
  int winNow = kDefWin, autoMs = kDefWin, autoWant = 0, autoStable = 0;
  std::array<double, kDetMaxLag + 1> yd{}; std::array<float, kDetW + kDetMaxLag> detLin{};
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
    detDec = std::max(1, int(std::lround(sr / double(coarse) / 3000.0)));
    detLp.prepare(sr / double(coarse), LR4::Type::LP); detLp.set(1000.0f);
    applyWin(); hardReset();
  }

  void applyWin() {
    dMin = minDel(); dMax = winSamp(winNow);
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
    p.hint = np.hint; p.autoBuf = np.autoBuf; p.splice = clampV(np.splice, 0, 2);
    p.win = w;
    int eff = p.autoBuf ? std::min(autoMs, w) : w;
    if (eff != winNow) { winNow = eff; applyWin(); for (Voice& V : vo) V.sc = Search{}; }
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
    detLp.reset(); det.fill(0.0f); detPos = detFill = detPhase = detHop = 0; detAcc = 0; period = conf = 0; autoStable = 0;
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
        if (p.hint || p.autoBuf) feedDetector(decAcc * invCoarse);
        decAcc = 0.0f;
        decPhase = 0;
      }
    }
  }

  void feedDetector(float x) {
    detAcc = detLp.run(x);
    if (++detPhase < detDec) return;
    det[size_t(detPos)] = detAcc; detPos = (detPos + 1) & (kDetN - 1);
    detAcc = 0.0f; detPhase = 0;
    if (detFill < kDetN) ++detFill;
    if (++detHop >= kDetHop) { detHop = 0; runDetector(); }
  }

  // YIN (cumulative mean normalised difference) over the last kDetW + kDetMaxLag samples.
  void runDetector() {
    if (detFill < kDetW + kDetMaxLag) return;
    const int base = detPos - kDetW - kDetMaxLag;
    auto at = [&](int i) { return det[size_t((base + i) & (kDetN - 1))]; };
    // Unwrap the window once so the lag loop below is a plain, vectorisable float loop.
    float* x = detLin.data();
    for (int j = 0; j < kDetW + kDetMaxLag; ++j) x[j] = at(j);
    float e = 0.0f;
    for (int j = 0; j < kDetW; ++j) e += x[j] * x[j];
    const double detRate = sr / double(coarse * detDec);
    const int minLag = std::max(2, int(detRate / 1000.0));
    float newP = 0, newC = 0;
    if (e > kDetW * 1e-7) {
      double run = 0.0; yd[0] = 1.0;
      for (int t = 1; t <= kDetMaxLag; ++t) {
        float d = 0.0f;
        for (int j = 0; j < kDetW; ++j) { float q = x[j] - x[j + t]; d += q * q; }
        run += d;
        yd[size_t(t)] = run > 0.0 ? d * t / run : 1.0;
      }
      int best = -1;
      for (int t = minLag; t < kDetMaxLag; ++t)
        if (yd[size_t(t)] < 0.15) { while (t + 1 < kDetMaxLag && yd[size_t(t + 1)] < yd[size_t(t)]) ++t; best = t; break; }
      if (best < 0) {  // no clear dip: take the deepest one if it is still fairly periodic
        int m = minLag;
        for (int t = minLag; t < kDetMaxLag; ++t) if (yd[size_t(t)] < yd[size_t(m)]) m = t;
        if (yd[size_t(m)] < 0.35) best = m;
      }
      if (best > 0 && best < kDetMaxLag) {
        double a = yd[size_t(best - 1)], b = yd[size_t(best)], c = yd[size_t(best + 1)], den = a - 2.0 * b + c;
        double off = std::abs(den) > 1e-12 ? clampV(0.5 * (a - c) / den, -0.5, 0.5) : 0.0;
        newP = float((best + off) * double(coarse * detDec));
        newC = float(clampV(1.0 - b, 0.0, 1.0));
      }
    }
    period = newP; conf = newC;
    if (!p.autoBuf || period <= 0.0f) { autoStable = 0; return; }
    // Auto buffer: 2 ms floor + two periods + 3 ms, once it holds steady for 3 readings (~30 ms).
    int want = clampV(int(std::lround(kMinDelayMs + 2000.0 * period / sr + 3.0)), kWinMinMs, kWinMaxMs);
    if (std::abs(want - autoWant) <= 1) ++autoStable; else { autoWant = want; autoStable = 0; }
    if (autoStable >= 2 && std::abs(autoWant - autoMs) >= 2) { autoMs = autoWant; winPending = true; }
  }

  bool hintOk(int d) const {
    double j = double((v->sc.now0 - d) - v->sc.a0);
    double k = std::round(j / v->sc.hP);
    return k != 0.0 && std::abs(j - k * v->sc.hP) <= v->sc.hTol;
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
    if (p.splice != 0) {  // Blind / Raw: no search, jump straight to the far end of the window
      v->sc = Search{};
      v->sc.now0 = written - 1; v->sc.a0 = int64_t(std::floor(v->rA));
      v->sc.lo = lo; v->sc.hi = std::max(lo, hi); v->sc.ratio0 = v->ratio;
      v->sc.bestD = v->ratio < 1.0 ? v->sc.lo : v->sc.hi; v->sc.bestN = 0.0;
      v->sc.jump = (v->sc.now0 - v->sc.bestD) - v->sc.a0;
      v->sc.ready = true;
      // For the Match readout only: how well this blind jump happens to line up.
      const float* x = ring.winEnd(v->sc.a0, corrLen);
      std::copy(x, x + corrLen, v->ref.begin());
      v->refXX = 0.0;
      for (int i = 0; i < corrLen; ++i) v->refXX += double(x[i]) * x[i];
      v->enFine.invalidate();
      blindN = available(v->sc.bestD) ? nccAt(v->sc.now0 - v->sc.bestD) : 0.0;
      return;
    }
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
    v->sc.hinted = false;
    if (p.hint && lead > 0 && coarse > 1 && period > 0.0f && conf > 0.6f) {
      v->sc.hP = period; v->sc.hTol = std::max(2.0 * coarse, 0.1 * period); v->sc.hinted = true;
      int n = 0;
      for (int d = v->sc.next; d >= v->sc.lo; d -= coarse) n += hintOk(d) ? 1 : 0;
      if (n > 0) cand = n; else v->sc.hinted = false;  // no whole period fits: full search
    }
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
      if (v->sc.hinted && !hintOk(v->sc.next)) { v->sc.next -= coarse; continue; }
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
      if (v->sc.hinted) {
        for (int evals = 0; v->sc.next >= v->sc.lo && evals < 16 && available(v->sc.next); v->sc.next -= coarse)
          if (hintOk(v->sc.next)) { consider(v->sc.next, true); ++evals; }
        v->sc.next = v->sc.lo - 1;
      } else if (v->sc.next >= v->sc.lo) {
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
    if (p.splice == 2) len = 1;  // Raw: hard cut
    double dest = double(written - 1) - (v->rA + double(jump));
    if (dest < 2.0 || dest > double(ring.sz) - 8.0) return;
    ++statSplices; statNcc += clampV(p.splice ? blindN : v->sc.bestN, 0.0, 1.0);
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
      if (!V.gliding && p.splice == 0 && onset && now - V.lastOnset > refrac && del > V.lLo + oSpan) {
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
    if (winPending) {
      winPending = false;
      int eff = p.autoBuf ? std::min(autoMs, p.win) : p.win;
      if (eff != winNow) { winNow = eff; applyWin(); for (Voice& V : vo) V.sc = Search{}; }
    }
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
  const float *hintP = nullptr, *autoP = nullptr; float *pitchOut = nullptr, *bufOut = nullptr;  // lab ports 18-21
  const float* spliceP = nullptr; float *rateOut = nullptr, *matchOut = nullptr;  // lab ports 22-24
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
    case 18: s->hintP = static_cast<const float*>(d); break;
    case 19: s->autoP = static_cast<const float*>(d); break;
    case 20: s->pitchOut = static_cast<float*>(d); break;
    case 21: s->bufOut = static_cast<float*>(d); break;
    case 22: s->spliceP = static_cast<const float*>(d); break;
    case 23: s->rateOut = static_cast<float*>(d); break;
    case 24: s->matchOut = static_cast<float*>(d); break;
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
  s->p.hint = s->hintP && (*s->hintP >= 0.5f);
  s->p.autoBuf = s->autoP && (*s->autoP >= 0.5f);
  s->p.splice = s->spliceP ? int(std::lround(*s->spliceP)) : 0;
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
  if (s->pitchOut) *s->pitchOut = s->sh.period > 0.0f ? float(s->sh.sr / double(s->sh.period)) : 0.0f;
  if (s->bufOut) *s->bufOut = float(s->sh.winNow);
  // Splices per second and their average match (NCC, %), over the last ~0.5 s.
  s->statClock += n;
  if (s->statClock >= int64_t(s->sh.sr * 0.5)) {
    int64_t k = s->sh.statSplices - s->statLast;
    double sumN = s->sh.statNcc - s->statNccLast;
    if (s->rateOut) *s->rateOut = float(double(k) * s->sh.sr / double(s->statClock));
    if (s->matchOut) *s->matchOut = k > 0 ? float(100.0 * sumN / double(k)) : 0.0f;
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
Ny4zNikKL1Byb2R1Y2VyIChTa2lhL1BERiBtMTU4KQovQ3JlYXRpb25EYXRlIChEOjIwMjYxMjE4
MDAyMTMwKzAwJzAwJykKL01vZERhdGUgKEQ6MjAyNjEyMTgwMDIxMzArMDAnMDAnKT4+CmVuZG9i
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
SGVpZ2h0IDI2NwovQ29sb3JTcGFjZSBbL0lDQ0Jhc2VkIDcgMCBSXQovQml0c1BlckNvbXBvbmVu
dCA4Ci9GaWx0ZXIgL0RDVERlY29kZQovQ29sb3JUcmFuc2Zvcm0gMAovTGVuZ3RoIDM4NjQwPj4g
c3RyZWFtCv/Y/+AAEEpGSUYAAQEAAAEAAQAA/9sAQwAFAwQEBAMFBAQEBQUFBgcMCAcHBwcPCwsJ
DBEPEhIRDxERExYcFxMUGhURERghGBodHR8fHxMXIiQiHiQcHh8e/9sAQwEFBQUHBgcOCAgOHhQR
FB4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e/8AAEQgB
CwHgAwEiAAIRAQMRAf/EAB0AAAAGAwEAAAAAAAAAAAAAAAECAwQGBwAFCAn/xABiEAABAgQEAwUE
BQYIBQ8KBwABAgMABAURBhIhMQcTQRQiMlFhCBVCcRYjM4GRFyRSYqHSJTRDcpWxwdEYNZKiwiY2
N0VTVWN1goWys9Ph8ERWZXSDk6Ok4vEnZHOElLTD/8QAGQEAAwEBAQAAAAAAAAAAAAAAAAECAwQF
/8QANxEAAgEDAgMFBgUEAwEBAAAAAAECAxESITEEE1EUQVJhoSIyQnGRsQUVI1OBM2LB8CTR4XKC
/9oADAMBAAIRAxEAPwDk3B1CqOJKxL0elS5em5lZSgXsE6aqUegEdScP/Z/wU3Tz9IEzdcmQQHXU
vrYYCx4koCCCoA6E6bRAfZUoSpmjVqqSz3KnpmYapjLgTctJcKcyx/lA/dHVcsy1LS7UtLpCWWUB
tsDokCwhZW0LiiCs8EeFCEgDB7Z6d6dmFf1rg/5EeFRBH0SQBe9hOP8A78Ty6uhgyc2a99D6RLky
kivVcDOFKzrha3U2nn/34IrgNwlJ/wBbDw/m1B8f6cWPuq40NrHSDAgH1+ULKXULFaHgBwmv/rdm
vl7xe/ego9n3hQVH+BagD6VF3++LOvrBgT1MGTCxVa/Z34VkginVNNvh7e4R/XBXfZ24Xq0TKVRB
toROrNv2xa5NzAg96DJjsiokezrw0cRdCapYKKf40u4sbbEwmr2b+Hue6HaolPkXlH/Si4ttranW
MB9YMmKyKSnfZmwO82Uy9Wq8qrotBCj94USI1a/ZZoijdGNamP50i2f9KOgr960YD90PNisjndz2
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
yDFBkejP+E3wU/8AO53+jZr/ALKEnfaa4M7t4sV0sDTpr7/5KPOuMgxDI9FD7S/Bc3P0vI/5um/+
ygivaT4Lk/68D/R03/2Med0ZCwDI9Dj7SHBnS2MB/R03/wBjGJ9org8o2GMWdf8A8lND+tqPPGMg
wQZHoev2guD6xkOMpYj/ANWmR/8A5Qq37QHCUk/6spADp9W//wBnHnXGQYBkeizfH3hKCojGdPzE
DdD1v+rhdnj7wnKghWNKWBbxWd3+WSPOKMh4BkelbPHThHlGTHVItbdS1pP7Uw+a42cJlpH+r2gi
9t5sD+sR5jRkGIrnqGjjNwkJ/wBkLDw+c6j++FEcYeFJGnELDQB/9JND/Sjy4jIdh5HqR+V3hST/
ALImGB/zmz+9AK4tcK1eHiJhf76oz+9HlxGQsQyPUNXFbherbiHhX+lmP3obu8U+GROnEHCv9Lsf
vR5iRkGKFc9MXuKHDZRIGPsLkf8AG8v+/DGb4ncPUNqU3jjC7pGw98sD/SJ/ZHm5GQYoLnXfGb2g
6LL0uZpmDqm3UqvMIWyZxpCkS8ik6FSCbFa7HRQuLi/pHKM26FtrPMzqUbklVyTfUwyjIaSQNn//
2QplbmRzdHJlYW0KZW5kb2JqCjE1IDAgb2JqCjw8L1R5cGUgL1hPYmplY3QKL1N1YnR5cGUgL0lt
YWdlCi9XaWR0aCA0ODAKL0hlaWdodCAyNjgKL0NvbG9yU3BhY2UgWy9JQ0NCYXNlZCA3IDAgUl0K
L0JpdHNQZXJDb21wb25lbnQgOAovRmlsdGVyIC9EQ1REZWNvZGUKL0NvbG9yVHJhbnNmb3JtIDAK
L0xlbmd0aCA0MDI0Mz4+IHN0cmVhbQr/2P/gABBKRklGAAEBAAABAAEAAP/bAEMABQMEBAQDBQQE
BAUFBQYHDAgHBwcHDwsLCQwRDxISEQ8RERMWHBcTFBoVEREYIRgaHR0fHx8TFyIkIh4kHB4fHv/b
AEMBBQUFBwYHDggIDh4UERQeHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4e
Hh4eHh4eHh4eHv/AABEIAQwB4AMBIgACEQEDEQH/xAAdAAAABgMBAAAAAAAAAAAAAAABAgMFBgcA
BAgJ/8QAYRAAAQIEBAMFAwYHCQkLDQEAAQIDAAQFEQYSITEHE0EUIjJRYRVCcQgWI1KBkRckM6HB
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
PDwvUHJvY1NldCBbL1BERiAvVGV4dCAvSW1hZ2VCIC9JbWFnZUMgL0ltYWdlSV0KL0V4dEdTdGF0
ZSA8PC9HMyAzIDAgUj4+Ci9YT2JqZWN0IDw8L1g2IDYgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIK
L0Y1IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVu
dHMgOCAwIFIKL1N0cnVjdFBhcmVudHMgMAovVGFicyAvUwovUGFyZW50IDIwIDAgUj4+CmVuZG9i
ago5IDAgb2JqCjw8L1R5cGUgL1BhZ2UKL1Jlc291cmNlcyA8PC9Qcm9jU2V0IFsvUERGIC9UZXh0
IC9JbWFnZUIgL0ltYWdlQyAvSW1hZ2VJXQovRXh0R1N0YXRlIDw8L0czIDMgMCBSCi9HMTAgMTAg
MCBSCi9HMTEgMTEgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1IDUgMCBSPj4+PgovTWVkaWFC
b3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMgMTIgMCBSCi9TdHJ1Y3RQYXJl
bnRzIDEKL1RhYnMgL1MKL1BhcmVudCAyMCAwIFI+PgplbmRvYmoKMTMgMCBvYmoKPDwvVHlwZSAv
UGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQgL0ltYWdlQiAvSW1hZ2VDIC9J
bWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFIKL0cxMCAxMCAwIFI+PgovWE9iamVjdCA8PC9Y
MTQgMTQgMCBSCi9YMTUgMTUgMCBSCi9YMTYgMTYgMCBSPj4KL0ZvbnQgPDwvRjQgNCAwIFIKL0Y1
IDUgMCBSPj4+PgovTWVkaWFCb3ggWzAgMCA1OTQuOTU5OTYgODQxLjkxOTk4XQovQ29udGVudHMg
MTcgMCBSCi9TdHJ1Y3RQYXJlbnRzIDIKL1RhYnMgL1MKL1BhcmVudCAyMCAwIFI+PgplbmRvYmoK
MTggMCBvYmoKPDwvVHlwZSAvUGFnZQovUmVzb3VyY2VzIDw8L1Byb2NTZXQgWy9QREYgL1RleHQg
L0ltYWdlQiAvSW1hZ2VDIC9JbWFnZUldCi9FeHRHU3RhdGUgPDwvRzMgMyAwIFI+PgovRm9udCA8
PC9GNCA0IDAgUgovRjUgNSAwIFI+Pj4+Ci9NZWRpYUJveCBbMCAwIDU5NC45NTk5NiA4NDEuOTE5
OThdCi9Db250ZW50cyAxOSAwIFIKL1N0cnVjdFBhcmVudHMgMwovVGFicyAvUwovUGFyZW50IDIw
IDAgUj4+CmVuZG9iagoyMCAwIG9iago8PC9UeXBlIC9QYWdlcwovQ291bnQgNAovS2lkcyBbMiAw
IFIgOSAwIFIgMTMgMCBSIDE4IDAgUl0+PgplbmRvYmoKMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzIDAgUgovUGcgMiAwIFIKL0sgNz4+CmVuZG9iagoyMyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMQovUCAyMiAwIFIKL0sgMjQgMCBSPj4KZW5k
b2JqCjI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyNSAwIFIK
L1BnIDIgMCBSCi9LIDg+PgplbmRvYmoKMjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDIyIDAgUgovSyAyNiAwIFI+PgplbmRvYmoKMjggMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3IDAgUgovUGcgMiAwIFIKL0sgOT4+CmVuZG9i
agoyNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyAyOCAwIFI+
PgplbmRvYmoKMzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMwIDAgUgov
UGcgMiAwIFIKL0sgMTA+PgplbmRvYmoKMzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDMwIDAgUgovUGcgMiAwIFIKL0sgMTE+PgplbmRvYmoKMzMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwIDAgUgovUGcgMiAwIFIKL0sgMTI+
PgplbmRvYmoKMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjkgMCBSCi9L
IFszMSAwIFIgMzIgMCBSIDMzIDAgUl0+PgplbmRvYmoKMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTGJsCi9QIDM0IDAgUgovUGcgMiAwIFIKL0sgMTM+PgplbmRvYmoKMzYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0IDAgUgovUGcgMiAwIFIKL0sg
MTQ+PgplbmRvYmoKMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDM0IDAgUgovUGcgMiAwIFIKL0sgMTU+PgplbmRvYmoKMzggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0IDAgUgovUGcgMiAwIFIKL0sgMTY+PgplbmRvYmoKMzkg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0IDAgUgovUGcgMiAw
IFIKL0sgMTc+PgplbmRvYmoKNDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDM0IDAgUgovUGcgMiAwIFIKL0sgMTg+PgplbmRvYmoKNDEgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM0IDAgUgovUGcgMiAwIFIKL0sgMTk+PgplbmRv
YmoKMzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjkgMCBSCi9LIFszNSAw
IFIgMzYgMCBSIDM3IDAgUiAzOCAwIFIgMzkgMCBSIDQwIDAgUiA0MSAwIFJdPj4KZW5kb2JqCjI5
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0wKL1AgMjIgMCBSCi9LIFszMCAwIFIgMzQg
MCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlzYz4+XT4+CmVuZG9iago0MyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDIgMCBSCi9QZyAyIDAg
UgovSyAyMD4+CmVuZG9iago0NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNDIgMCBSCi9QZyAyIDAgUgovSyAyMT4+CmVuZG9iago0MiAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyBbNDMgMCBSIDQ0IDAgUl0+PgplbmRvYmoKNDYg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1IDAgUgovUGcgMiAw
IFIKL0sgMjI+PgplbmRvYmoKNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAy
MiAwIFIKL0sgNDYgMCBSPj4KZW5kb2JqCjQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0ZpZ3VyZQovQWx0IChSaWNvY2hlVDNLIHBlZGFsKQovUCAyMiAwIFIKL1BnIDIgMCBSCi9LIDIz
Pj4KZW5kb2JqCjQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0
OCAwIFIKL1BnIDIgMCBSCi9LIDI0Pj4KZW5kb2JqCjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0gyCi9QIDIyIDAgUgovUGcgMiAwIFIKL0sgWzAgNDkgMCBSXT4+CmVuZG9iago1MyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTIgMCBSCi9QZyAyIDAg
UgovSyAyNT4+CmVuZG9iago1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9USAovUCA1
MSAwIFIKL1BnIDIgMCBSCi9LIFsxIDUzIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29s
dW1uPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0K
L0lEIChub2RlMDAwMDAwNDIpPj4KZW5kb2JqCjU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA1NCAwIFIKL1BnIDIgMCBSCi9LIDI2Pj4KZW5kb2JqCjU0IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDUxIDAgUgovUGcgMiAwIFIKL0sgWzIgNTUg
MCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDA0NCk+PgplbmRv
YmoKNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDU2IDAgUgov
UGcgMiAwIFIKL0sgMjc+PgplbmRvYmoKNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgNTEgMCBSCi9QZyAyIDAgUgovSyBbMyA1NyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2Nv
cGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dCi9JRCAobm9kZTAwMDAwMDQ2KT4+CmVuZG9iago1MSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9UUgovUCA1MCAwIFIKL0sgWzUyIDAgUiA1NCAwIFIgNTYgMCBSXT4+CmVuZG9i
ago2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTkgMCBSCi9Q
ZyAyIDAgUgovSyAyOD4+CmVuZG9iago1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA1OCAwIFIKL1BnIDIgMCBSCi9LIFs0IDYwIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iago1OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9UUgovUCA1MCAwIFIKL0sgNTkgMCBSPj4KZW5kb2JqCjYzIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA2MiAwIFIKL1BnIDIgMCBSCi9LIDI5Pj4KZW5kb2JqCjYy
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDYxIDAgUgovSyA2MyAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago2NSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNjQgMCBSCi9QZyAyIDAgUgovSyAzMD4+
CmVuZG9iago2NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2MSAwIFIKL0sg
NjUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNjcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDY2IDAgUgovUGcgMiAw
IFIKL0sgMzE+PgplbmRvYmoKNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
NjEgMCBSCi9LIDY3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYp
XT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4K
ZW5kb2JqCjYxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBb
NjIgMCBSIDY0IDAgUiA2NiAwIFJdPj4KZW5kb2JqCjcwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCA2OSAwIFIKL1BnIDIgMCBSCi9LIDMyPj4KZW5kb2JqCjY5IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDY4IDAgUgovSyA3MCAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago3MiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzEgMCBSCi9QZyAyIDAgUgovSyAzMz4+CmVu
ZG9iago3MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA2OCAwIFIKL0sgNzIg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNzQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDczIDAgUgovUGcgMiAwIFIK
L0sgMzQ+PgplbmRvYmoKNzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNjgg
MCBSCi9LIDc0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBbNjkg
MCBSIDcxIDAgUiA3MyAwIFJdPj4KZW5kb2JqCjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA3NiAwIFIKL1BnIDIgMCBSCi9LIDM1Pj4KZW5kb2JqCjc2IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDc1IDAgUgovSyA3NyAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago3OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNzggMCBSCi9QZyAyIDAgUgovSyAzNj4+CmVuZG9i
ago3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA3NSAwIFIKL0sgNzkgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDgwIDAgUgovUGcgMiAwIFIKL0sg
Mzc+PgplbmRvYmoKODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNzUgMCBS
Ci9LIDgxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
Cjc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyBbNzYgMCBS
IDc4IDAgUiA4MCAwIFJdPj4KZW5kb2JqCjg0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA4MyAwIFIKL1BnIDIgMCBSCi9LIDM4Pj4KZW5kb2JqCjgzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDgyIDAgUgovUGcgMiAwIFIKL0sgWzUgODQgMCBS
XQovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAzPj5dPj4KZW5kb2JqCjgyIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUwIDAgUgovSyA4MyAwIFI+PgplbmRvYmoK
ODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg2IDAgUgovUGcg
OSAwIFIKL0sgND4+CmVuZG9iago4NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA4NSAwIFIKL0sgODcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDg4
IDAgUgovUGcgOSAwIFIKL0sgNT4+CmVuZG9iago4OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9URAovUCA4NSAwIFIKL0sgODkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKOTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDkwIDAgUgovUGcgOSAwIFIKL0sgNj4+CmVuZG9iago5MCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA4NSAwIFIKL0sgOTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVFIKL1AgNTAgMCBSCi9LIFs4NiAwIFIgODggMCBSIDkwIDAgUl0+PgplbmRvYmoKOTQgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDkzIDAgUgovUGcgOSAwIFIK
L0sgNz4+CmVuZG9iago5MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA5MiAw
IFIKL0sgOTQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKOTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDk1IDAgUgov
UGcgOSAwIFIKL0sgOD4+CmVuZG9iago5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
RAovUCA5MiAwIFIKL0sgOTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKOTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDk3IDAgUgovUGcgOSAwIFIKL0sgOT4+CmVuZG9iago5NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA5MiAwIFIKL0sgOTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKOTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIK
L1AgNTAgMCBSCi9LIFs5MyAwIFIgOTUgMCBSIDk3IDAgUl0+PgplbmRvYmoKMTAxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDAgMCBSCi9QZyA5IDAgUgovSyAx
MD4+CmVuZG9iagoxMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgOTkgMCBS
Ci9LIDEwMSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agoxMDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEwMiAwIFIK
L1BnIDkgMCBSCi9LIDExPj4KZW5kb2JqCjEwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA5OSAwIFIKL0sgMTAzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjEwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMTA0IDAgUgovUGcgOSAwIFIKL0sgMTI+PgplbmRvYmoKMTA0IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDk5IDAgUgovSyAxMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQov
SGVhZGVycyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08g
L1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKOTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgNTAgMCBSCi9LIFsxMDAgMCBSIDEwMiAwIFIgMTA0IDAgUl0+PgplbmRvYmoK
MTA4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMDcgMCBSCi9Q
ZyA5IDAgUgovSyAxMz4+CmVuZG9iagoxMDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMTA2IDAgUgovUGcgOSAwIFIKL0sgWzAgMTA4IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMz4+XT4+CmVuZG9iagoxMDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVFIKL1AgNTAgMCBSCi9LIDEwNyAwIFI+PgplbmRvYmoKMTExIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTAgMCBSCi9QZyA5IDAgUgovSyAxND4+CmVu
ZG9iagoxMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTA5IDAgUgovSyAx
MTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTEz
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMTIgMCBSCi9QZyA5
IDAgUgovSyAxNT4+CmVuZG9iagoxMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMTA5IDAgUgovSyAxMTMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDA0NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMTE1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAxMTQgMCBSCi9QZyA5IDAgUgovSyAxNj4+CmVuZG9iagoxMTYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDExNCAwIFIKL1BnIDkgMCBSCi9LIDE3Pj4KZW5kb2Jq
CjExNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTE0IDAgUgov
UGcgOSAwIFIKL0sgMTg+PgplbmRvYmoKMTE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAxMTQgMCBSCi9QZyA5IDAgUgovSyAxOT4+CmVuZG9iagoxMTQgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTA5IDAgUgovSyBbMTE1IDAgUiAxMTYgMCBS
IDExNyAwIFIgMTE4IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagoxMDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9L
IFsxMTAgMCBSIDExMiAwIFIgMTE0IDAgUl0+PgplbmRvYmoKMTIxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjAgMCBSCi9QZyA5IDAgUgovSyAyMD4+CmVuZG9i
agoxMjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTE5IDAgUgovSyAxMjEg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTIzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxMjIgMCBSCi9QZyA5IDAg
UgovSyAyMT4+CmVuZG9iagoxMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MTE5IDAgUgovSyAxMjMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0
NCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMTI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAx
MjQgMCBSCi9QZyA5IDAgUgovSyAyMj4+CmVuZG9iagoxMjQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMTE5IDAgUgovSyAxMjUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RSCi9QIDUwIDAgUgovSyBbMTIwIDAgUiAxMjIgMCBSIDEyNCAwIFJdPj4KZW5kb2JqCjEyOCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTI3IDAgUgovUGcgOSAw
IFIKL0sgMjM+PgplbmRvYmoKMTI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDEyNiAwIFIKL0sgMTI4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAw
NDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjEzMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTI5IDAgUgovUGcgOSAwIFIKL0sgMjQ+PgplbmRvYmoKMTI5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDEyNiAwIFIKL0sgMTMwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEzMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTMxIDAgUgovUGcgOSAwIFIKL0sgMjU+PgplbmRvYmoKMTMxIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDEyNiAwIFIKL0sgMTMyIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjEyNiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MCAwIFIKL0sgWzEyNyAwIFIgMTI5IDAgUiAxMzEgMCBS
XT4+CmVuZG9iagoxMzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDEzNCAwIFIKL1BnIDkgMCBSCi9LIDI2Pj4KZW5kb2JqCjEzNCAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAxMzMgMCBSCi9LIDEzNSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwMDQyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDEzNiAwIFIKL1BnIDkgMCBSCi9LIDI3Pj4KZW5kb2JqCjEzNiAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMzMgMCBSCi9LIDEzNyAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ0KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoxMzkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDEzOCAwIFIKL1BnIDkgMCBSCi9LIDI4Pj4K
ZW5kb2JqCjEzOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAxMzMgMCBSCi9L
IDEzOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMDQ2KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagox
MzMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgNTAgMCBSCi9LIFsxMzQgMCBS
IDEzNiAwIFIgMTM4IDAgUl0+PgplbmRvYmoKMTQyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAxNDEgMCBSCi9QZyA5IDAgUgovSyAyOT4+CmVuZG9iagoxNDEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTQwIDAgUgovSyAxNDIgMCBSCi9BIFs8
PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMTQ0IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDMgMCBSCi9QZyA5IDAgUgovSyAzMD4+
CmVuZG9iagoxNDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMTQwIDAgUgov
SyAxNDQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDA0NCldPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
MTQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNDUgMCBSCi9Q
ZyA5IDAgUgovSyAzMT4+CmVuZG9iagoxNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMTQwIDAgUgovSyAxNDYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0NildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMTQwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUw
IDAgUgovSyBbMTQxIDAgUiAxNDMgMCBSIDE0NSAwIFJdPj4KZW5kb2JqCjE0OSAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTQ4IDAgUgovUGcgOSAwIFIKL0sgMzI+
PgplbmRvYmoKMTQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE0NyAwIFIK
L1BnIDkgMCBSCi9LIFsxIDE0OSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDA0MildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDM+Pl0+PgplbmRvYmoKMTQ3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDUw
IDAgUgovSyAxNDggMCBSPj4KZW5kb2JqCjE1MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9Ob25TdHJ1Y3QKL1AgMTUxIDAgUgovUGcgOSAwIFIKL0sgMzM+PgplbmRvYmoKMTUxIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE1MCAwIFIKL0sgMTUyIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE1NCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTUzIDAgUgovUGcgOSAwIFIKL0sgMzQ+Pgpl
bmRvYmoKMTUzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDE1MCAwIFIKL0sg
MTU0IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAwNDQpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjE1
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTU1IDAgUgovUGcg
OSAwIFIKL0sgMzU+PgplbmRvYmoKMTU1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RE
Ci9QIDE1MCAwIFIKL0sgMTU2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAw
MDAwNDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dPj4KZW5kb2JqCjE1MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCA1MCAw
IFIKL0sgWzE1MSAwIFIgMTUzIDAgUiAxNTUgMCBSXT4+CmVuZG9iago1MCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UYWJsZQovUCAyMiAwIFIKL1BnIDIgMCBSCi9LIFs1MSAwIFIgNTgg
MCBSIDYxIDAgUiA2OCAwIFIgNzUgMCBSIDgyIDAgUiA2IDg1IDAgUiA5MiAwIFIgOTkgMCBSIDEw
NiAwIFIgMTA5IDAgUiAxMTkgMCBSIDEyNiAwIFIgMTMzIDAgUiAxNDAgMCBSIDE0NyAwIFIgPDwv
VHlwZSAvTUNSCi9QZyA5IDAgUgovTUNJRCAyPj4gMTUwIDAgUl0+PgplbmRvYmoKMTU4IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxNTcgMCBSCi9QZyA5IDAgUgov
SyAzNj4+CmVuZG9iagoxNTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvSDIKL1AgMjIg
MCBSCi9QZyA5IDAgUgovSyBbMyAxNTggMCBSXT4+CmVuZG9iagoxNjAgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE1OSAwIFIKL1BnIDkgMCBSCi9LIDM3Pj4KZW5k
b2JqCjE1OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyAxNjAg
MCBSPj4KZW5kb2JqCjE2MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMTYxIDAgUgovUGcgOSAwIFIKL0sgMzg+PgplbmRvYmoKMTYxIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL0sgMTYyIDAgUj4+CmVuZG9iagoxNjMg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovUGcgOSAw
IFIKL0sgMzk+PgplbmRvYmoKMTY0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMiAwIFIKL1BnIDkgMCBSCi9LIDQwPj4KZW5kb2JqCjE2NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTY1IDAgUgovUGcgOSAwIFIKL0sgNDE+Pgpl
bmRvYmoKMTY1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAw
IFIKL0sgMTY2IDAgUj4+CmVuZG9iagoxNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sgNDI+PgplbmRvYmoKMTY4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL1BnIDkgMCBSCi9LIDQz
Pj4KZW5kb2JqCjE3MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MTY5IDAgUgovUGcgOSAwIFIKL0sgNDQ+PgplbmRvYmoKMTY5IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL0sgMTcwIDAgUj4+CmVuZG9iagoxNzEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIK
L0sgNDU+PgplbmRvYmoKMTcyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyMiAwIFIKL1BnIDkgMCBSCi9LIDQ2Pj4KZW5kb2JqCjE3NCAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTczIDAgUgovUGcgOSAwIFIKL0sgNDc+PgplbmRv
YmoKMTczIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIK
L0sgMTc0IDAgUj4+CmVuZG9iagoxNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9u
U3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sgNDg+PgplbmRvYmoKMTc2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL1BnIDkgMCBSCi9LIDQ5Pj4K
ZW5kb2JqCjE3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTc3
IDAgUgovUGcgOSAwIFIKL0sgNTA+PgplbmRvYmoKMTc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyMiAwIFIKL0sgMTc4IDAgUj4+CmVuZG9iagoxNzkgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIyIDAgUgovUGcgOSAwIFIKL0sg
NTE+PgplbmRvYmoKMTgwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyMiAwIFIKL1BnIDkgMCBSCi9LIDUyPj4KZW5kb2JqCjE4MyAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9MYmwKL1AgMTgyIDAgUgovUGcgOSAwIFIKL0sgNTM+PgplbmRvYmoKMTg0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxODIgMCBSCi9QZyA5IDAg
UgovSyA1ND4+CmVuZG9iagoxODUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDE4MiAwIFIKL1BnIDkgMCBSCi9LIDU1Pj4KZW5kb2JqCjE4MiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAxODEgMCBSCi9LIFsxODMgMCBSIDE4NCAwIFIgMTg1IDAg
Ul0+PgplbmRvYmoKMTg3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAxODYg
MCBSCi9QZyAxMyAwIFIKL0sgMj4+CmVuZG9iagoxODggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDE4NiAwIFIKL1BnIDEzIDAgUgovSyAzPj4KZW5kb2JqCjE4OSAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTg2IDAgUgovUGcgMTMg
MCBSCi9LIDQ+PgplbmRvYmoKMTg2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9Q
IDE4MSAwIFIKL0sgWzE4NyAwIFIgMTg4IDAgUiAxODkgMCBSXT4+CmVuZG9iagoxOTEgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDE5MCAwIFIKL1BnIDEzIDAgUgovSyA1Pj4K
ZW5kb2JqCjE5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMTkw
IDAgUgovUGcgMTMgMCBSCi9LIDY+PgplbmRvYmoKMTkzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAxOTAgMCBSCi9QZyAxMyAwIFIKL0sgNz4+CmVuZG9iagoxOTAg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMTgxIDAgUgovSyBbMTkxIDAgUiAx
OTIgMCBSIDE5MyAwIFJdPj4KZW5kb2JqCjE5NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9MYmwKL1AgMTk0IDAgUgovUGcgMTMgMCBSCi9LIDg+PgplbmRvYmoKMTk2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAxOTQgMCBSCi9QZyAxMyAwIFIKL0sgOT4+
CmVuZG9iagoxOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDE5
NCAwIFIKL1BnIDEzIDAgUgovSyAxMD4+CmVuZG9iagoxOTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTEkKL1AgMTgxIDAgUgovSyBbMTk1IDAgUiAxOTYgMCBSIDE5NyAwIFJdPj4KZW5k
b2JqCjE4MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MCi9QIDIyIDAgUgovSyBbMTgy
IDAgUiAxODYgMCBSIDE5MCAwIFIgMTk0IDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJp
bmcgL0Rpc2M+Pl0+PgplbmRvYmoKMTk5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAxOTggMCBSCi9QZyAxMyAwIFIKL0sgMTE+PgplbmRvYmoKMTk4IDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0gyCi9QIDIyIDAgUgovUGcgMTMgMCBSCi9LIFswIDE5OSAw
IFJdPj4KZW5kb2JqCjIwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjAx
IDAgUgovUGcgMTMgMCBSCi9LIDEyPj4KZW5kb2JqCjIwMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAxIDAgUgovUGcgMTMgMCBSCi9LIDEzPj4KZW5kb2JqCjIw
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjAxIDAgUgovUGcg
MTMgMCBSCi9LIDE0Pj4KZW5kb2JqCjIwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9M
SQovUCAyMDAgMCBSCi9LIFsyMDIgMCBSIDIwMyAwIFIgMjA0IDAgUl0+PgplbmRvYmoKMjA2IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMDUgMCBSCi9QZyAxMyAwIFIKL0sg
MTU+PgplbmRvYmoKMjA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyMDUgMCBSCi9QZyAxMyAwIFIKL0sgMTY+PgplbmRvYmoKMjA4IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMDUgMCBSCi9QZyAxMyAwIFIKL0sgMTc+PgplbmRv
YmoKMjA1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIwMCAwIFIKL0sgWzIw
NiAwIFIgMjA3IDAgUiAyMDggMCBSXT4+CmVuZG9iagoyMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTGJsCi9QIDIwOSAwIFIKL1BnIDEzIDAgUgovSyAxOD4+CmVuZG9iagoyMTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIwOSAwIFIKL1BnIDEzIDAg
UgovSyAxOT4+CmVuZG9iagoyMTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDIwOSAwIFIKL1BnIDEzIDAgUgovSyAyMD4+CmVuZG9iagoyMDkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMjAwIDAgUgovSyBbMjEwIDAgUiAyMTEgMCBSIDIxMiAw
IFJdPj4KZW5kb2JqCjIxNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMjEz
IDAgUgovUGcgMTMgMCBSCi9LIDIxPj4KZW5kb2JqCjIxNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjEzIDAgUgovUGcgMTMgMCBSCi9LIDIyPj4KZW5kb2JqCjIx
NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjEzIDAgUgovUGcg
MTMgMCBSCi9LIDIzPj4KZW5kb2JqCjIxMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9M
SQovUCAyMDAgMCBSCi9LIFsyMTQgMCBSIDIxNSAwIFIgMjE2IDAgUl0+PgplbmRvYmoKMjE4IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAyMTcgMCBSCi9QZyAxMyAwIFIKL0sg
MjQ+PgplbmRvYmoKMjE5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCAyMTcgMCBSCi9QZyAxMyAwIFIKL0sgMjU+PgplbmRvYmoKMjIwIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMTcgMCBSCi9QZyAxMyAwIFIKL0sgMjY+PgplbmRv
YmoKMjE3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJCi9QIDIwMCAwIFIKL0sgWzIx
OCAwIFIgMjE5IDAgUiAyMjAgMCBSXT4+CmVuZG9iagoyMDAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTAovUCAyMiAwIFIKL0sgWzIwMSAwIFIgMjA1IDAgUiAyMDkgMCBSIDIxMyAwIFIg
MjE3IDAgUl0KL0EgWzw8L08gL0xpc3QKL0xpc3ROdW1iZXJpbmcgL0Rpc2M+Pl0+PgplbmRvYmoK
MjIyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMjEgMCBSCi9Q
ZyAxMyAwIFIKL0sgMjc+PgplbmRvYmoKMjIxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0gyCi9QIDIyIDAgUgovUGcgMTMgMCBSCi9LIFsxIDIyMiAwIFJdPj4KZW5kb2JqCjIyNCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjIzIDAgUgovUGcgMTMgMCBS
Ci9LIDI4Pj4KZW5kb2JqCjIyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIy
IDAgUgovSyAyMjQgMCBSPj4KZW5kb2JqCjIyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9GaWd1cmUKL1AgMjI1IDAgUgovUGcgMTMgMCBSCi9LIDI5Pj4KZW5kb2JqCjIyOCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjI3IDAgUgovUGcgMTMgMCBSCi9L
IDMwPj4KZW5kb2JqCjIyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QK
L1AgMjI3IDAgUgovUGcgMTMgMCBSCi9LIDMxPj4KZW5kb2JqCjIyNyAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9DYXB0aW9uCi9QIDIyNSAwIFIKL0sgWzIyOCAwIFIgMjI5IDAgUl0+Pgpl
bmRvYmoKMjI1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0ZpZ3VyZQovUCAyMiAwIFIK
L0sgWzIyNiAwIFIgMjI3IDAgUl0+PgplbmRvYmoKMjMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL0ZpZ3VyZQovUCAyMzAgMCBSCi9QZyAxMyAwIFIKL0sgMzI+PgplbmRvYmoKMjMzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAyMzIgMCBSCi9QZyAxMyAw
IFIKL0sgMzM+PgplbmRvYmoKMjM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyMzIgMCBSCi9QZyAxMyAwIFIKL0sgMzQ+PgplbmRvYmoKMjMyIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL0NhcHRpb24KL1AgMjMwIDAgUgovSyBbMjMzIDAgUiAyMzQgMCBS
XT4+CmVuZG9iagoyMzAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvRmlndXJlCi9QIDIy
IDAgUgovSyBbMjMxIDAgUiAyMzIgMCBSXT4+CmVuZG9iagoyMzYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvRmlndXJlCi9QIDIzNSAwIFIKL1BnIDEzIDAgUgovSyAzNT4+CmVuZG9iagoy
MzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDIzNyAwIFIKL1Bn
IDEzIDAgUgovSyAzNj4+CmVuZG9iagoyMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDIzNyAwIFIKL1BnIDEzIDAgUgovSyAzNz4+CmVuZG9iagoyMzcgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvQ2FwdGlvbgovUCAyMzUgMCBSCi9LIFsyMzggMCBSIDIz
OSAwIFJdPj4KZW5kb2JqCjIzNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9GaWd1cmUK
L1AgMjIgMCBSCi9LIFsyMzYgMCBSIDIzNyAwIFJdPj4KZW5kb2JqCjI0MSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjQwIDAgUgovUGcgMTMgMCBSCi9LIDM4Pj4K
ZW5kb2JqCjI0MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyAy
NDEgMCBSPj4KZW5kb2JqCjI0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMjQyIDAgUgovUGcgMTggMCBSCi9LIDIyPj4KZW5kb2JqCjI0MiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMiAwIFIKL1BnIDE4IDAgUgovSyBbMCAyNDMgMCBSXT4+
CmVuZG9iagoyNDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0
NCAwIFIKL1BnIDE4IDAgUgovSyAyMz4+CmVuZG9iagoyNDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0NCAwIFIKL1BnIDE4IDAgUgovSyAyND4+CmVuZG9iagoy
NDcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI0NCAwIFIKL1Bn
IDE4IDAgUgovSyAyNT4+CmVuZG9iagoyNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
UAovUCAyMiAwIFIKL0sgWzI0NSAwIFIgMjQ2IDAgUiAyNDcgMCBSXT4+CmVuZG9iagoyNTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1MCAwIFIKL1BnIDE4IDAg
UgovSyAyNj4+CmVuZG9iagoyNTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1Ag
MjQ5IDAgUgovUGcgMTggMCBSCi9LIFsxIDI1MSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUg
L0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAx
Pj5dCi9JRCAobm9kZTAwMDAwMjk1KT4+CmVuZG9iagoyNTMgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1MiAwIFIKL1BnIDE4IDAgUgovSyAyNz4+CmVuZG9iagoy
NTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjQ5IDAgUgovUGcgMTggMCBS
Ci9LIFsyIDI1MyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAw
Mjk3KT4+CmVuZG9iagoyNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDI1NCAwIFIKL1BnIDE4IDAgUgovSyAyOD4+CmVuZG9iagoyNTQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvVEgKL1AgMjQ5IDAgUgovUGcgMTggMCBSCi9LIFszIDI1NSAwIFJdCi9B
IFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMjk5KT4+CmVuZG9iagoyNTcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1NiAwIFIKL1BnIDE4
IDAgUgovSyAyOT4+CmVuZG9iagoyNTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgK
L1AgMjQ5IDAgUgovUGcgMTggMCBSCi9LIFs0IDI1NyAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2Nv
cGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dCi9JRCAobm9kZTAwMDAwMzAxKT4+CmVuZG9iagoyNTkgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI1OCAwIFIKL1BnIDE4IDAgUgovSyAzMD4+CmVuZG9i
agoyNTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjQ5IDAgUgovUGcgMTgg
MCBSCi9LIFs1IDI1OSAwIFJdCi9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAw
MDAwMzAzKT4+CmVuZG9iagoyNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDI2MCAwIFIKL1BnIDE4IDAgUgovSyAzMT4+CmVuZG9iagoyNjAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMjQ5IDAgUgovUGcgMTggMCBSCi9LIFs2IDI2MSAwIFJd
Ci9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwMzA1KT4+CmVuZG9iagoy
NDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjQ4IDAgUgovSyBbMjUwIDAg
UiAyNTIgMCBSIDI1NCAwIFIgMjU2IDAgUiAyNTggMCBSIDI2MCAwIFJdPj4KZW5kb2JqCjI2NCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjYzIDAgUgovUGcgMTgg
MCBSCi9LIDMyPj4KZW5kb2JqCjI2MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCAyNjIgMCBSCi9LIDI2NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
Mjk1KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iagoyNjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDI2NSAwIFIKL1BnIDE4IDAgUgovSyAzMz4+CmVuZG9iagoyNjUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgMjYyIDAgUgovSyAyNjYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDI5NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjY4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAyNjcgMCBSCi9QZyAxOCAwIFIKL0sgMzQ+PgplbmRvYmoKMjY3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI2MiAwIFIKL0sgMjY4IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3MCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjY5IDAgUgovUGcgMTggMCBSCi9LIDM1
Pj4KZW5kb2JqCjI2OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNjIgMCBS
Ci9LIDI3MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzAxKV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agoyNzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI3MSAwIFIK
L1BnIDE4IDAgUgovSyAzNj4+CmVuZG9iagoyNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMjYyIDAgUgovSyAyNzIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDMwMyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMjc0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAyNzMgMCBSCi9QZyAxOCAwIFIKL0sgMzc+PgplbmRvYmoKMjczIDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI2MiAwIFIKL0sgMjc0IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI2MiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9UUgovUCAyNDggMCBSCi9LIFsyNjMgMCBSIDI2NSAwIFIgMjY3IDAgUiAyNjkg
MCBSIDI3MSAwIFIgMjczIDAgUl0+PgplbmRvYmoKMjc3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAyNzYgMCBSCi9QZyAxOCAwIFIKL0sgMzg+PgplbmRvYmoKMjc2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3NSAwIFIKL0sgMjc3IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTUpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI3OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjc4IDAgUgovUGcgMTggMCBSCi9L
IDM5Pj4KZW5kb2JqCjI3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzUg
MCBSCi9LIDI3OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk3KV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iagoyODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4MCAw
IFIKL1BnIDE4IDAgUgovSyA0MD4+CmVuZG9iagoyODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMjc1IDAgUgovSyAyODEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDI5OSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKMjgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAyODIgMCBSCi9QZyAxOCAwIFIKL0sgNDE+PgplbmRvYmoKMjgyIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI3NSAwIFIKL0sgMjgzIDAgUgovQSBbPDwvTyAv
VGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAzMDEpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI4NSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjg0IDAgUgovUGcgMTggMCBSCi9LIDQyPj4KZW5k
b2JqCjI4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyNzUgMCBSCi9LIDI4
NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzAzKV0+PiA8PC9PIC9U
YWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4NiAwIFIKL1BnIDE4
IDAgUgovSyA0Mz4+CmVuZG9iagoyODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgMjc1IDAgUgovSyAyODcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDMwNSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKMjc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDI0OCAw
IFIKL0sgWzI3NiAwIFIgMjc4IDAgUiAyODAgMCBSIDI4MiAwIFIgMjg0IDAgUiAyODYgMCBSXT4+
CmVuZG9iagoyOTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI4
OSAwIFIKL1BnIDE4IDAgUgovSyA0ND4+CmVuZG9iagoyODkgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMjg4IDAgUgovSyAyOTAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDI5NSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMjkyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAyOTEgMCBSCi9QZyAxOCAwIFIKL0sgNDU+PgplbmRvYmoKMjkxIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4OCAwIFIKL0sgMjkyIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTcpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjI5NCAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjkzIDAgUgovUGcgMTggMCBSCi9LIDQ2Pj4K
ZW5kb2JqCjI5MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODggMCBSCi9L
IDI5NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk5KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoy
OTYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDI5NSAwIFIKL1Bn
IDE4IDAgUgovSyA0Nz4+CmVuZG9iagoyOTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMjg4IDAgUgovSyAyOTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDMwMSldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMjk4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAyOTcgMCBSCi9QZyAxOCAwIFIKL0sgNDg+PgplbmRvYmoKMjk3IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDI4OCAwIFIKL0sgMjk4IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDAzMDMpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwMCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMjk5IDAgUgovUGcgMTggMCBSCi9LIDQ5Pj4KZW5kb2JqCjI5
OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAyODggMCBSCi9LIDMwMCAwIFIK
L0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzA1KV0+PiA8PC9PIC9UYWJsZQov
Um93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoyODggMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMjQ4IDAgUgovSyBbMjg5IDAgUiAyOTEgMCBS
IDI5MyAwIFIgMjk1IDAgUiAyOTcgMCBSIDI5OSAwIFJdPj4KZW5kb2JqCjMwMyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzAyIDAgUgovUGcgMTggMCBSCi9LIDUw
Pj4KZW5kb2JqCjMwMiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDEgMCBS
Ci9LIDMwMyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMjk1KV0+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9i
agozMDUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMwNCAwIFIK
L1BnIDE4IDAgUgovSyA1MT4+CmVuZG9iagozMDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgMzAxIDAgUgovSyAzMDUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDI5NyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKMzA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCAzMDYgMCBSCi9QZyAxOCAwIFIKL0sgNTI+PgplbmRvYmoKMzA2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDMwMSAwIFIKL0sgMzA3IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDAyOTkpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwOSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzA4IDAgUgovUGcgMTggMCBSCi9LIDUzPj4KZW5kb2Jq
CjMwOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzMDEgMCBSCi9LIDMwOSAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwMzAxKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagozMTEgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxMCAwIFIKL1BnIDE4IDAg
UgovSyA1ND4+CmVuZG9iagozMTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
MzAxIDAgUgovSyAzMTEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDMw
MyldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKMzEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
MTIgMCBSCi9QZyAxOCAwIFIKL0sgNTU+PgplbmRvYmoKMzEyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL1RECi9QIDMwMSAwIFIKL0sgMzEzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRl
cnMgWyhub2RlMDAwMDAzMDUpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjMwMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9UUgovUCAyNDggMCBSCi9LIFszMDIgMCBSIDMwNCAwIFIgMzA2IDAgUiAzMDggMCBSIDMxMCAw
IFIgMzEyIDAgUl0+PgplbmRvYmoKMjQ4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1Rh
YmxlCi9QIDIyIDAgUgovUGcgMTggMCBSCi9LIFsyNDkgMCBSIDcgMjYyIDAgUiAyNzUgMCBSIDI4
OCAwIFIgMzAxIDAgUl0+PgplbmRvYmoKMzE2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0xibAovUCAzMTUgMCBSCi9QZyAxOCAwIFIKL0sgNTY+PgplbmRvYmoKMzE3IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMTUgMCBSCi9QZyAxOCAwIFIKL0sgNTc+
PgplbmRvYmoKMzE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
MTUgMCBSCi9QZyAxOCAwIFIKL0sgNTg+PgplbmRvYmoKMzE1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL0xJCi9QIDMxNCAwIFIKL0sgWzMxNiAwIFIgMzE3IDAgUiAzMTggMCBSXT4+CmVu
ZG9iagozMjAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMxOSAwIFIKL1Bn
IDE4IDAgUgovSyA1OT4+CmVuZG9iagozMjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDMxOSAwIFIKL1BnIDE4IDAgUgovSyA2MD4+CmVuZG9iagozMjIgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMxOSAwIFIKL1BnIDE4IDAgUgov
SyA2MT4+CmVuZG9iagozMTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMzE0
IDAgUgovSyBbMzIwIDAgUiAzMjEgMCBSIDMyMiAwIFJdPj4KZW5kb2JqCjMyNCAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9MYmwKL1AgMzIzIDAgUgovUGcgMTggMCBSCi9LIDYyPj4KZW5k
b2JqCjMyNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzIzIDAg
UgovUGcgMTggMCBSCi9LIDYzPj4KZW5kb2JqCjMyNiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgMzIzIDAgUgovUGcgMTggMCBSCi9LIDY0Pj4KZW5kb2JqCjMyMyAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9MSQovUCAzMTQgMCBSCi9LIFszMjQgMCBSIDMy
NSAwIFIgMzI2IDAgUl0+PgplbmRvYmoKMzI4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0xibAovUCAzMjcgMCBSCi9QZyAxOCAwIFIKL0sgNjU+PgplbmRvYmoKMzI5IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjcgMCBSCi9QZyAxOCAwIFIKL0sgNjY+
PgplbmRvYmoKMzMwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAz
MjcgMCBSCi9QZyAxOCAwIFIKL0sgNjc+PgplbmRvYmoKMzMxIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjcgMCBSCi9QZyAxOCAwIFIKL0sgNjg+PgplbmRvYmoK
MzMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMjcgMCBSCi9Q
ZyAxOCAwIFIKL0sgNjk+PgplbmRvYmoKMzI3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L0xJCi9QIDMxNCAwIFIKL0sgWzMyOCAwIFIgMzI5IDAgUiAzMzAgMCBSIDMzMSAwIFIgMzMyIDAg
Ul0+PgplbmRvYmoKMzM0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xibAovUCAzMzMg
MCBSCi9QZyAxOCAwIFIKL0sgNzA+PgplbmRvYmoKMzM1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL05vblN0cnVjdAovUCAzMzMgMCBSCi9QZyAxOCAwIFIKL0sgNzE+PgplbmRvYmoKMzM2
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzMzMgMCBSCi9QZyAx
OCAwIFIKL0sgNzI+PgplbmRvYmoKMzMzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL0xJ
Ci9QIDMxNCAwIFIKL0sgWzMzNCAwIFIgMzM1IDAgUiAzMzYgMCBSXT4+CmVuZG9iagozMzggMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTGJsCi9QIDMzNyAwIFIKL1BnIDE4IDAgUgovSyA3
Mz4+CmVuZG9iagozMzkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDMzNyAwIFIKL1BnIDE4IDAgUgovSyA3ND4+CmVuZG9iagozNDAgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNyAwIFIKL1BnIDE4IDAgUgovSyA3NT4+CmVuZG9i
agozNDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDMzNyAwIFIK
L1BnIDE4IDAgUgovSyA3Nj4+CmVuZG9iagozNDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDMzNyAwIFIKL1BnIDE4IDAgUgovSyA3Nz4+CmVuZG9iagozMzcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTEkKL1AgMzE0IDAgUgovSyBbMzM4IDAgUiAzMzkg
MCBSIDM0MCAwIFIgMzQxIDAgUiAzNDIgMCBSXT4+CmVuZG9iagozMTQgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTAovUCAyMiAwIFIKL0sgWzMxNSAwIFIgMzE5IDAgUiAzMjMgMCBSIDMy
NyAwIFIgMzMzIDAgUiAzMzcgMCBSXQovQSBbPDwvTyAvTGlzdAovTGlzdE51bWJlcmluZyAvRGlz
Yz4+XT4+CmVuZG9iagozNDQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0
Ci9QIDM0MyAwIFIKL1BnIDE4IDAgUgovSyA3OD4+CmVuZG9iagozNDMgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvSDIKL1AgMjIgMCBSCi9QZyAxOCAwIFIKL0sgWzggMzQ0IDAgUl0+Pgpl
bmRvYmoKMzQ2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDUg
MCBSCi9QZyAxOCAwIFIKL0sgNzk+PgplbmRvYmoKMzQ1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1AKL1AgMjIgMCBSCi9LIDM0NiAwIFI+PgplbmRvYmoKMzUwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNDkgMCBSCi9QZyAxOCAwIFIKL0sgODA+Pgpl
bmRvYmoKMzQ5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0OCAwIFIKL1Bn
IDE4IDAgUgovSyBbOSAzNTAgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1bW4+PiA8
PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQovSUQgKG5v
ZGUwMDAwMDQwNCk+PgplbmRvYmoKMzUyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzNTEgMCBSCi9QZyAxOCAwIFIKL0sgODE+PgplbmRvYmoKMzUxIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0OCAwIFIKL1BnIDE4IDAgUgovSyBbMTAgMzUy
IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUKL1Jvd1Nw
YW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MDYpPj4KZW5k
b2JqCjM1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzUzIDAg
UgovUGcgMTggMCBSCi9LIDgyPj4KZW5kb2JqCjM1MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9USAovUCAzNDggMCBSCi9QZyAxOCAwIFIKL0sgWzExIDM1NCAwIFJdCi9BIFs8PC9PIC9U
YWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJs
ZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDA4KT4+CmVuZG9iagozNTYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM1NSAwIFIKL1BnIDE4IDAgUgovSyA4
Mz4+CmVuZG9iagozNTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1AgMzQ4IDAg
UgovUGcgMTggMCBSCi9LIFsxMiAzNTYgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3BlIC9Db2x1
bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XQov
SUQgKG5vZGUwMDAwMDQxMCk+PgplbmRvYmoKMzU4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCAzNTcgMCBSCi9QZyAxOCAwIFIKL0sgODQ+PgplbmRvYmoKMzU3IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0OCAwIFIKL1BnIDE4IDAgUgovSyBb
MTMgMzU4IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAwMDA0MTIp
Pj4KZW5kb2JqCjM2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
MzU5IDAgUgovUGcgMTggMCBSCi9LIDg1Pj4KZW5kb2JqCjM1OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9USAovUCAzNDggMCBSCi9QZyAxOCAwIFIKL0sgWzE0IDM2MCAwIFJdCi9BIFs8
PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDE0KT4+CmVuZG9iagozNjIgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2MSAwIFIKL1BnIDE4IDAg
UgovSyA4Nj4+CmVuZG9iagozNjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEgKL1Ag
MzQ4IDAgUgovUGcgMTggMCBSCi9LIFsxNSAzNjIgMCBSXQovQSBbPDwvTyAvVGFibGUKL1Njb3Bl
IC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4g
MT4+XQovSUQgKG5vZGUwMDAwMDQxNik+PgplbmRvYmoKMzY0IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzNjMgMCBSCi9QZyAxOCAwIFIKL0sgODc+PgplbmRvYmoK
MzYzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0OCAwIFIKL1BnIDE4IDAg
UgovSyBbMTYgMzY0IDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4gPDwvTyAv
VGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChub2RlMDAw
MDA0MTgpPj4KZW5kb2JqCjM2NiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgMzY1IDAgUgovUGcgMTggMCBSCi9LIDg4Pj4KZW5kb2JqCjM2NSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9USAovUCAzNDggMCBSCi9QZyAxOCAwIFIKL0sgWzE3IDM2NiAwIFJd
Ci9BIFs8PC9PIC9UYWJsZQovU2NvcGUgL0NvbHVtbj4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+
PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dCi9JRCAobm9kZTAwMDAwNDIwKT4+CmVuZG9iagoz
NjggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM2NyAwIFIKL1Bn
IDE4IDAgUgovSyA4OT4+CmVuZG9iagozNjcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEgKL1AgMzQ4IDAgUgovUGcgMTggMCBSCi9LIFsxOCAzNjggMCBSXQovQSBbPDwvTyAvVGFibGUK
L1Njb3BlIC9Db2x1bW4+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0Nv
bFNwYW4gMT4+XQovSUQgKG5vZGUwMDAwMDQyMik+PgplbmRvYmoKMzcwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzNjkgMCBSCi9QZyAxOCAwIFIKL0sgOTA+Pgpl
bmRvYmoKMzY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RICi9QIDM0OCAwIFIKL1Bn
IDE4IDAgUgovSyBbMTkgMzcwIDAgUl0KL0EgWzw8L08gL1RhYmxlCi9TY29wZSAvQ29sdW1uPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0KL0lEIChu
b2RlMDAwMDA0MjQpPj4KZW5kb2JqCjM0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9U
UgovUCAzNDcgMCBSCi9LIFszNDkgMCBSIDM1MSAwIFIgMzUzIDAgUiAzNTUgMCBSIDM1NyAwIFIg
MzU5IDAgUiAzNjEgMCBSIDM2MyAwIFIgMzY1IDAgUiAzNjcgMCBSIDM2OSAwIFJdPj4KZW5kb2Jq
CjM3MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzcyIDAgUgov
UGcgMTggMCBSCi9LIDkxPj4KZW5kb2JqCjM3MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCAzNzEgMCBSCi9LIDM3MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwNDA0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iagozNzUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDM3NCAwIFIKL1BnIDE4IDAgUgovSyA5Mj4+CmVuZG9iagozNzQgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzcxIDAgUgovSyAzNzUgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzc3IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCAzNzYgMCBSCi9QZyAxOCAwIFIKL0sgOTM+PgplbmRvYmoK
Mzc2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MSAwIFIKL0sgMzc3IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDgpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM3OSAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzc4IDAgUgovUGcgMTggMCBS
Ci9LIDk0Pj4KZW5kb2JqCjM3OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAz
NzEgMCBSCi9LIDM3OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDEw
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozODEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4
MCAwIFIKL1BnIDE4IDAgUgovSyA5NT4+CmVuZG9iagozODAgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvVEQKL1AgMzcxIDAgUgovSyAzODEgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVy
cyBbKG5vZGUwMDAwMDQxMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxl
Ci9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzgzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCAzODIgMCBSCi9QZyAxOCAwIFIKL0sgOTY+PgplbmRvYmoKMzgyIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MSAwIFIKL0sgMzgzIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM4NSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzg0IDAgUgovUGcgMTggMCBSCi9LIDk3Pj4K
ZW5kb2JqCjM4NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzNzEgMCBSCi9L
IDM4NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iagoz
ODcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM4NiAwIFIKL1Bn
IDE4IDAgUgovSyA5OD4+CmVuZG9iagozODYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMzcxIDAgUgovSyAzODcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDQxOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKMzg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCAzODggMCBSCi9QZyAxOCAwIFIKL0sgOTk+PgplbmRvYmoKMzg4IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL1RECi9QIDM3MSAwIFIKL0sgMzg5IDAgUgovQSBbPDwvTyAvVGFibGUK
L0hlYWRlcnMgWyhub2RlMDAwMDA0MjApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9P
IC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjM5MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzkwIDAgUgovUGcgMTggMCBSCi9LIDEwMD4+CmVuZG9iagoz
OTAgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzcxIDAgUgovSyAzOTEgMCBS
Ci9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMildPj4gPDwvTyAvVGFibGUK
L1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKMzkzIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCAzOTIgMCBSCi9QZyAxOCAwIFIK
L0sgMTAxPj4KZW5kb2JqCjM5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAz
NzEgMCBSCi9LIDM5MyAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI0
KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+
CmVuZG9iagozNzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzQ3IDAgUgov
SyBbMzcyIDAgUiAzNzQgMCBSIDM3NiAwIFIgMzc4IDAgUiAzODAgMCBSIDM4MiAwIFIgMzg0IDAg
UiAzODYgMCBSIDM4OCAwIFIgMzkwIDAgUiAzOTIgMCBSXT4+CmVuZG9iagozOTYgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDM5NSAwIFIKL1BnIDE4IDAgUgovSyAx
MDI+PgplbmRvYmoKMzk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM5NCAw
IFIKL0sgMzk2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDQpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjM5OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgMzk3IDAg
UgovUGcgMTggMCBSCi9LIDEwMz4+CmVuZG9iagozOTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgMzk0IDAgUgovSyAzOTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQwNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCAzOTkgMCBSCi9QZyAxOCAwIFIKL0sgMTA0Pj4KZW5kb2JqCjM5OSAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzOTQgMCBSCi9LIDQwMCAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MDIgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwMSAwIFIKL1BnIDE4IDAgUgovSyAxMDU+Pgpl
bmRvYmoKNDAxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM5NCAwIFIKL0sg
NDAyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTApXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQw
NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDAzIDAgUgovUGcg
MTggMCBSCi9LIDEwNj4+CmVuZG9iago0MDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
VEQKL1AgMzk0IDAgUgovSyA0MDQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUw
MDAwMDQxMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFu
IDE+Pl0+PgplbmRvYmoKNDA2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVj
dAovUCA0MDUgMCBSCi9QZyAxOCAwIFIKL0sgMTA3Pj4KZW5kb2JqCjQwNSAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9URAovUCAzOTQgMCBSCi9LIDQwNiAwIFIKL0EgWzw8L08gL1RhYmxl
Ci9IZWFkZXJzIFsobm9kZTAwMDAwNDE0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwv
TyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MDggMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQwNyAwIFIKL1BnIDE4IDAgUgovSyAxMDg+PgplbmRvYmoK
NDA3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM5NCAwIFIKL0sgNDA4IDAg
UgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTYpXT4+IDw8L08gL1RhYmxl
Ci9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxMCAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDA5IDAgUgovUGcgMTggMCBS
Ci9LIDEwOT4+CmVuZG9iago0MDkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1Ag
Mzk0IDAgUgovSyA0MTAgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQx
OCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+
PgplbmRvYmoKNDEyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0
MTEgMCBSCi9QZyAxOCAwIFIKL0sgMTEwPj4KZW5kb2JqCjQxMSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9URAovUCAzOTQgMCBSCi9LIDQxMiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFk
ZXJzIFsobm9kZTAwMDAwNDIwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFi
bGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MTQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvTm9uU3RydWN0Ci9QIDQxMyAwIFIKL1BnIDE4IDAgUgovSyAxMTE+PgplbmRvYmoKNDEzIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDM5NCAwIFIKL0sgNDE0IDAgUgovQSBb
PDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjIpXT4+IDw8L08gL1RhYmxlCi9Sb3dT
cGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQxNiAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDE1IDAgUgovUGcgMTggMCBSCi9LIDEx
Mj4+CmVuZG9iago0MTUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgMzk0IDAg
UgovSyA0MTYgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyNCldPj4g
PDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRv
YmoKMzk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM0NyAwIFIKL0sgWzM5
NSAwIFIgMzk3IDAgUiAzOTkgMCBSIDQwMSAwIFIgNDAzIDAgUiA0MDUgMCBSIDQwNyAwIFIgNDA5
IDAgUiA0MTEgMCBSIDQxMyAwIFIgNDE1IDAgUl0+PgplbmRvYmoKNDE5IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0MTggMCBSCi9QZyAxOCAwIFIKL0sgMTEzPj4K
ZW5kb2JqCjQxOCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MTcgMCBSCi9L
IDQxOSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA0KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0
MjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyMCAwIFIKL1Bn
IDE4IDAgUgovSyAxMTQ+PgplbmRvYmoKNDIwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDQxNyAwIFIKL0sgNDIxIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDA0MDYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjQyMyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNDIyIDAgUgovUGcgMTggMCBSCi9LIDExNT4+CmVuZG9iago0MjIgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDE3IDAgUgovSyA0MjMgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDI1IDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0MjQgMCBSCi9QZyAxOCAwIFIKL0sgMTE2Pj4KZW5kb2Jq
CjQyNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MTcgMCBSCi9LIDQyNSAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDEwKV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MjcgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQyNiAwIFIKL1BnIDE4IDAg
UgovSyAxMTc+PgplbmRvYmoKNDI2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9Q
IDQxNyAwIFIKL0sgNDI3IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0
MTIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5d
Pj4KZW5kb2JqCjQyOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NDI4IDAgUgovUGcgMTggMCBSCi9LIDExOD4+CmVuZG9iago0MjggMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvVEQKL1AgNDE3IDAgUgovSyA0MjkgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVh
ZGVycyBbKG5vZGUwMDAwMDQxNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1Rh
YmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDMxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0K
L1MgL05vblN0cnVjdAovUCA0MzAgMCBSCi9QZyAxOCAwIFIKL0sgMTE5Pj4KZW5kb2JqCjQzMCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MTcgMCBSCi9LIDQzMSAwIFIKL0Eg
Wzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9PIC9UYWJsZQovUm93
U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MzMgMCBvYmoKPDwv
VHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQzMiAwIFIKL1BnIDE4IDAgUgovSyAx
MjA+PgplbmRvYmoKNDMyIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQxNyAw
IFIKL0sgNDMzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTgpXT4+
IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5k
b2JqCjQzNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDM0IDAg
UgovUGcgMTggMCBSCi9LIDEyMT4+CmVuZG9iago0MzQgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvVEQKL1AgNDE3IDAgUgovSyA0MzUgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBb
KG5vZGUwMDAwMDQyMCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9D
b2xTcGFuIDE+Pl0+PgplbmRvYmoKNDM3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05v
blN0cnVjdAovUCA0MzYgMCBSCi9QZyAxOCAwIFIKL0sgMTIyPj4KZW5kb2JqCjQzNiAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0MTcgMCBSCi9LIDQzNyAwIFIKL0EgWzw8L08g
L1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDIyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAx
Pj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0MzkgMCBvYmoKPDwvVHlwZSAv
U3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQzOCAwIFIKL1BnIDE4IDAgUgovSyAxMjM+Pgpl
bmRvYmoKNDM4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQxNyAwIFIKL0sg
NDM5IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjQpXT4+IDw8L08g
L1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQx
NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzNDcgMCBSCi9LIFs0MTggMCBS
IDQyMCAwIFIgNDIyIDAgUiA0MjQgMCBSIDQyNiAwIFIgNDI4IDAgUiA0MzAgMCBSIDQzMiAwIFIg
NDM0IDAgUiA0MzYgMCBSIDQzOCAwIFJdPj4KZW5kb2JqCjQ0MiAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDQxIDAgUgovUGcgMTggMCBSCi9LIDEyND4+CmVuZG9i
ago0NDEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQwIDAgUgovSyA0NDIg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwNCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDQ0IDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NDMgMCBSCi9QZyAxOCAw
IFIKL0sgMTI1Pj4KZW5kb2JqCjQ0MyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA0NDAgMCBSCi9LIDQ0NCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
NDA2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago0NDYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDQ0NSAwIFIKL1BnIDE4IDAgUgovSyAxMjY+PgplbmRvYmoKNDQ1IDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQ0MCAwIFIKL0sgNDQ2IDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0MDgpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ0OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDQ3IDAgUgovUGcgMTggMCBSCi9LIDEyNz4+CmVuZG9iago0NDcg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQwIDAgUgovSyA0NDggMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxMCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDUwIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NDkgMCBSCi9QZyAxOCAwIFIKL0sg
MTI4Pj4KZW5kb2JqCjQ0OSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDAg
MCBSCi9LIDQ1MCAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDEyKV0+
PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVu
ZG9iago0NTIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1MSAw
IFIKL1BnIDE4IDAgUgovSyAxMjk+PgplbmRvYmoKNDUxIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVs
ZW0KL1MgL1RECi9QIDQ0MCAwIFIKL0sgNDUyIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMg
Wyhub2RlMDAwMDA0MTQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQov
Q29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ1NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNDUzIDAgUgovUGcgMTggMCBSCi9LIDEzMD4+CmVuZG9iago0NTMgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQwIDAgUgovSyA0NTQgMCBSCi9BIFs8PC9P
IC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxNildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4g
MT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDU2IDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NTUgMCBSCi9QZyAxOCAwIFIKL0sgMTMxPj4K
ZW5kb2JqCjQ1NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDAgMCBSCi9L
IDQ1NiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDE4KV0+PiA8PC9P
IC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0
NTggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ1NyAwIFIKL1Bn
IDE4IDAgUgovSyAxMzI+PgplbmRvYmoKNDU3IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1RECi9QIDQ0MCAwIFIKL0sgNDU4IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2Rl
MDAwMDA0MjApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3Bh
biAxPj5dPj4KZW5kb2JqCjQ2MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1
Y3QKL1AgNDU5IDAgUgovUGcgMTggMCBSCi9LIDEzMz4+CmVuZG9iago0NTkgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDQwIDAgUgovSyA0NjAgMCBSCi9BIFs8PC9PIC9UYWJs
ZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMildPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8
L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDYyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA0NjEgMCBSCi9QZyAxOCAwIFIKL0sgMTM0Pj4KZW5kb2Jq
CjQ2MSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0NDAgMCBSCi9LIDQ2MiAw
IFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDI0KV0+PiA8PC9PIC9UYWJs
ZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NDAgMCBv
YmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVFIKL1AgMzQ3IDAgUgovSyBbNDQxIDAgUiA0NDMg
MCBSIDQ0NSAwIFIgNDQ3IDAgUiA0NDkgMCBSIDQ1MSAwIFIgNDUzIDAgUiA0NTUgMCBSIDQ1NyAw
IFIgNDU5IDAgUiA0NjEgMCBSXT4+CmVuZG9iago0NjUgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDQ2NCAwIFIKL1BnIDE4IDAgUgovSyAxMzU+PgplbmRvYmoKNDY0
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ2MyAwIFIKL0sgNDY1IDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDQpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ2NyAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDY2IDAgUgovUGcgMTggMCBSCi9L
IDEzNj4+CmVuZG9iago0NjYgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDYz
IDAgUgovSyA0NjcgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQwNild
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKNDY5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0Njgg
MCBSCi9QZyAxOCAwIFIKL0sgMTM3Pj4KZW5kb2JqCjQ2OCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA0NjMgMCBSCi9LIDQ2OSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwNDA4KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago0NzEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDQ3MCAwIFIKL1BnIDE4IDAgUgovSyAxMzg+PgplbmRvYmoKNDcwIDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ2MyAwIFIKL0sgNDcxIDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTApXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ3MyAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDcyIDAgUgovUGcgMTggMCBSCi9LIDEzOT4+
CmVuZG9iago0NzIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDYzIDAgUgov
SyA0NzMgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxMildPj4gPDwv
TyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoK
NDc1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0NzQgMCBSCi9Q
ZyAxOCAwIFIKL0sgMTQwPj4KZW5kb2JqCjQ3NCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9T
IC9URAovUCA0NjMgMCBSCi9LIDQ3NSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9k
ZTAwMDAwNDE0KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNw
YW4gMT4+XT4+CmVuZG9iago0NzcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3Ry
dWN0Ci9QIDQ3NiAwIFIKL1BnIDE4IDAgUgovSyAxNDE+PgplbmRvYmoKNDc2IDAgb2JqCjw8L1R5
cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ2MyAwIFIKL0sgNDc3IDAgUgovQSBbPDwvTyAvVGFi
bGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTYpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8
PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ3OSAwIG9iago8PC9UeXBlIC9TdHJ1
Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDc4IDAgUgovUGcgMTggMCBSCi9LIDE0Mj4+CmVuZG9i
ago0NzggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDYzIDAgUgovSyA0Nzkg
MCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQxOCldPj4gPDwvTyAvVGFi
bGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDgxIDAg
b2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA0ODAgMCBSCi9QZyAxOCAw
IFIKL0sgMTQzPj4KZW5kb2JqCjQ4MCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAov
UCA0NjMgMCBSCi9LIDQ4MSAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAw
NDIwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+
XT4+CmVuZG9iago0ODMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9Q
IDQ4MiAwIFIKL1BnIDE4IDAgUgovSyAxNDQ+PgplbmRvYmoKNDgyIDAgb2JqCjw8L1R5cGUgL1N0
cnVjdEVsZW0KL1MgL1RECi9QIDQ2MyAwIFIKL0sgNDgzIDAgUgovQSBbPDwvTyAvVGFibGUKL0hl
YWRlcnMgWyhub2RlMDAwMDA0MjIpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9U
YWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ4NSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVt
Ci9TIC9Ob25TdHJ1Y3QKL1AgNDg0IDAgUgovUGcgMTggMCBSCi9LIDE0NT4+CmVuZG9iago0ODQg
MCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDYzIDAgUgovSyA0ODUgMCBSCi9B
IFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyNCldPj4gPDwvTyAvVGFibGUKL1Jv
d1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+PgplbmRvYmoKNDYzIDAgb2JqCjw8
L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RSCi9QIDM0NyAwIFIKL0sgWzQ2NCAwIFIgNDY2IDAgUiA0
NjggMCBSIDQ3MCAwIFIgNDcyIDAgUiA0NzQgMCBSIDQ3NiAwIFIgNDc4IDAgUiA0ODAgMCBSIDQ4
MiAwIFIgNDg0IDAgUl0+PgplbmRvYmoKNDg4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L05vblN0cnVjdAovUCA0ODcgMCBSCi9QZyAxOCAwIFIKL0sgMTQ2Pj4KZW5kb2JqCjQ4NyAwIG9i
ago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0ODYgMCBSCi9LIDQ4OCAwIFIKL0EgWzw8
L08gL1RhYmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDA0KV0+PiA8PC9PIC9UYWJsZQovUm93U3Bh
biAxPj4gPDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTAgMCBvYmoKPDwvVHlw
ZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ4OSAwIFIKL1BnIDE4IDAgUgovSyAxNDc+
PgplbmRvYmoKNDg5IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ4NiAwIFIK
L0sgNDkwIDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MDYpXT4+IDw8
L08gL1RhYmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2Jq
CjQ5MiAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDkxIDAgUgov
UGcgMTggMCBSCi9LIDE0OD4+CmVuZG9iago0OTEgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQov
UyAvVEQKL1AgNDg2IDAgUgovSyA0OTIgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5v
ZGUwMDAwMDQwOCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xT
cGFuIDE+Pl0+PgplbmRvYmoKNDk0IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0
cnVjdAovUCA0OTMgMCBSCi9QZyAxOCAwIFIKL0sgMTQ5Pj4KZW5kb2JqCjQ5MyAwIG9iago8PC9U
eXBlIC9TdHJ1Y3RFbGVtCi9TIC9URAovUCA0ODYgMCBSCi9LIDQ5NCAwIFIKL0EgWzw8L08gL1Rh
YmxlCi9IZWFkZXJzIFsobm9kZTAwMDAwNDEwKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4g
PDwvTyAvVGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago0OTYgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDQ5NSAwIFIKL1BnIDE4IDAgUgovSyAxNTA+PgplbmRv
YmoKNDk1IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ4NiAwIFIKL0sgNDk2
IDAgUgovQSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTIpXT4+IDw8L08gL1Rh
YmxlCi9Sb3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ5OCAw
IG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNDk3IDAgUgovUGcgMTgg
MCBSCi9LIDE1MT4+CmVuZG9iago0OTcgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQK
L1AgNDg2IDAgUgovSyA0OTggMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAw
MDQxNCldPj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+
Pl0+PgplbmRvYmoKNTAwIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAov
UCA0OTkgMCBSCi9QZyAxOCAwIFIKL0sgMTUyPj4KZW5kb2JqCjQ5OSAwIG9iago8PC9UeXBlIC9T
dHJ1Y3RFbGVtCi9TIC9URAovUCA0ODYgMCBSCi9LIDUwMCAwIFIKL0EgWzw8L08gL1RhYmxlCi9I
ZWFkZXJzIFsobm9kZTAwMDAwNDE2KV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAv
VGFibGUKL0NvbFNwYW4gMT4+XT4+CmVuZG9iago1MDIgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxl
bQovUyAvTm9uU3RydWN0Ci9QIDUwMSAwIFIKL1BnIDE4IDAgUgovSyAxNTM+PgplbmRvYmoKNTAx
IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ4NiAwIFIKL0sgNTAyIDAgUgov
QSBbPDwvTyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MTgpXT4+IDw8L08gL1RhYmxlCi9S
b3dTcGFuIDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjUwNCAwIG9iago8
PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1AgNTAzIDAgUgovUGcgMTggMCBSCi9L
IDE1ND4+CmVuZG9iago1MDMgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvVEQKL1AgNDg2
IDAgUgovSyA1MDQgMCBSCi9BIFs8PC9PIC9UYWJsZQovSGVhZGVycyBbKG5vZGUwMDAwMDQyMCld
Pj4gPDwvTyAvVGFibGUKL1Jvd1NwYW4gMT4+IDw8L08gL1RhYmxlCi9Db2xTcGFuIDE+Pl0+Pgpl
bmRvYmoKNTA2IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MDUg
MCBSCi9QZyAxOCAwIFIKL0sgMTU1Pj4KZW5kb2JqCjUwNSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RF
bGVtCi9TIC9URAovUCA0ODYgMCBSCi9LIDUwNiAwIFIKL0EgWzw8L08gL1RhYmxlCi9IZWFkZXJz
IFsobm9kZTAwMDAwNDIyKV0+PiA8PC9PIC9UYWJsZQovUm93U3BhbiAxPj4gPDwvTyAvVGFibGUK
L0NvbFNwYW4gMT4+XT4+CmVuZG9iago1MDggMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAv
Tm9uU3RydWN0Ci9QIDUwNyAwIFIKL1BnIDE4IDAgUgovSyAxNTY+PgplbmRvYmoKNTA3IDAgb2Jq
Cjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1RECi9QIDQ4NiAwIFIKL0sgNTA4IDAgUgovQSBbPDwv
TyAvVGFibGUKL0hlYWRlcnMgWyhub2RlMDAwMDA0MjQpXT4+IDw8L08gL1RhYmxlCi9Sb3dTcGFu
IDE+PiA8PC9PIC9UYWJsZQovQ29sU3BhbiAxPj5dPj4KZW5kb2JqCjQ4NiAwIG9iago8PC9UeXBl
IC9TdHJ1Y3RFbGVtCi9TIC9UUgovUCAzNDcgMCBSCi9LIFs0ODcgMCBSIDQ4OSAwIFIgNDkxIDAg
UiA0OTMgMCBSIDQ5NSAwIFIgNDk3IDAgUiA0OTkgMCBSIDUwMSAwIFIgNTAzIDAgUiA1MDUgMCBS
IDUwNyAwIFJdPj4KZW5kb2JqCjM0NyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9UYWJs
ZQovUCAyMiAwIFIKL1BnIDE4IDAgUgovSyBbMzQ4IDAgUiAyMCAzNzEgMCBSIDM5NCAwIFIgNDE3
IDAgUiA0NDAgMCBSIDQ2MyAwIFIgNDg2IDAgUl0+PgplbmRvYmoKNTEwIDAgb2JqCjw8L1R5cGUg
L1N0cnVjdEVsZW0KL1MgL05vblN0cnVjdAovUCA1MDkgMCBSCi9QZyAxOCAwIFIKL0sgMTU3Pj4K
ZW5kb2JqCjUwOSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9IMgovUCAyMiAwIFIKL1Bn
IDE4IDAgUgovSyBbMjEgNTEwIDAgUl0+PgplbmRvYmoKNTEyIDAgb2JqCjw8L1R5cGUgL1N0cnVj
dEVsZW0KL1MgL05vblN0cnVjdAovUCA1MTEgMCBSCi9QZyAxOCAwIFIKL0sgMTU4Pj4KZW5kb2Jq
CjUxMSAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9QCi9QIDIyIDAgUgovSyA1MTIgMCBS
Pj4KZW5kb2JqCjUxNCAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9Ob25TdHJ1Y3QKL1Ag
NTEzIDAgUgovUGcgMTggMCBSCi9LIDE1OT4+CmVuZG9iago1MTUgMCBvYmoKPDwvVHlwZSAvU3Ry
dWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxMyAwIFIKL1BnIDE4IDAgUgovSyAxNjA+PgplbmRv
YmoKNTEzIDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1MgL1AKL1AgMjIgMCBSCi9LIFs1MTQg
MCBSIDUxNSAwIFJdPj4KZW5kb2JqCjUxNyAwIG9iago8PC9UeXBlIC9TdHJ1Y3RFbGVtCi9TIC9O
b25TdHJ1Y3QKL1AgNTE2IDAgUgovUGcgMTggMCBSCi9LIDE2MT4+CmVuZG9iago1MTYgMCBvYmoK
PDwvVHlwZSAvU3RydWN0RWxlbQovUyAvUAovUCAyMiAwIFIKL0sgNTE3IDAgUj4+CmVuZG9iago1
MTkgMCBvYmoKPDwvVHlwZSAvU3RydWN0RWxlbQovUyAvTm9uU3RydWN0Ci9QIDUxOCAwIFIKL1Bn
IDE4IDAgUgovSyAxNjI+PgplbmRvYmoKNTE4IDAgb2JqCjw8L1R5cGUgL1N0cnVjdEVsZW0KL1Mg
L1AKL1AgMjIgMCBSCi9LIDUxOSAwIFI+PgplbmRvYmoKMjIgMCBvYmoKPDwvVHlwZSAvU3RydWN0
RWxlbQovUyAvRG9jdW1lbnQKL0xhbmcgKGVuKQovUCAyMSAwIFIKL0sgWzIzIDAgUiAyNSAwIFIg
MjcgMCBSIDI5IDAgUiA0MiAwIFIgNDUgMCBSIDQ3IDAgUiA0OCAwIFIgNTAgMCBSIDE1NyAwIFIg
MTU5IDAgUiAxNjEgMCBSIDE2MyAwIFIgMTY0IDAgUiAxNjUgMCBSIDE2NyAwIFIgMTY4IDAgUiAx
NjkgMCBSIDE3MSAwIFIgMTcyIDAgUiAxNzMgMCBSIDE3NSAwIFIgMTc2IDAgUiAxNzcgMCBSIDE3
OSAwIFIgMTgwIDAgUiAxODEgMCBSIDE5OCAwIFIgMjAwIDAgUiAyMjEgMCBSIDIyMyAwIFIgMjI1
IDAgUiAyMzAgMCBSIDIzNSAwIFIgMjQwIDAgUiAyNDIgMCBSIDI0NCAwIFIgMjQ4IDAgUiAzMTQg
MCBSIDM0MyAwIFIgMzQ1IDAgUiAzNDcgMCBSIDUwOSAwIFIgNTExIDAgUiA1MTMgMCBSIDUxNiAw
IFIgNTE4IDAgUl0+PgplbmRvYmoKNTIwIDAgb2JqCls0OCAwIFIgNTIgMCBSIDU0IDAgUiA1NiAw
IFIgNTkgMCBSIDgzIDAgUiA1MCAwIFIgMjQgMCBSIDI2IDAgUiAyOCAwIFIgMzEgMCBSIDMyIDAg
UiAzMyAwIFIgMzUgMCBSIDM2IDAgUiAzNyAwIFIgMzggMCBSIDM5IDAgUiA0MCAwIFIgNDEgMCBS
IDQzIDAgUiA0NCAwIFIgNDYgMCBSIDQ3IDAgUiA0OSAwIFIgNTMgMCBSIDU1IDAgUiA1NyAwIFIg
NjAgMCBSIDYzIDAgUiA2NSAwIFIgNjcgMCBSIDcwIDAgUiA3MiAwIFIgNzQgMCBSIDc3IDAgUiA3
OSAwIFIgODEgMCBSIDg0IDAgUl0KZW5kb2JqCjUyMSAwIG9iagpbMTA3IDAgUiAxNDggMCBSIDUw
IDAgUiAxNTcgMCBSIDg3IDAgUiA4OSAwIFIgOTEgMCBSIDk0IDAgUiA5NiAwIFIgOTggMCBSIDEw
MSAwIFIgMTAzIDAgUiAxMDUgMCBSIDEwOCAwIFIgMTExIDAgUiAxMTMgMCBSIDExNSAwIFIgMTE2
IDAgUiAxMTcgMCBSIDExOCAwIFIgMTIxIDAgUiAxMjMgMCBSIDEyNSAwIFIgMTI4IDAgUiAxMzAg
MCBSIDEzMiAwIFIgMTM1IDAgUiAxMzcgMCBSIDEzOSAwIFIgMTQyIDAgUiAxNDQgMCBSIDE0NiAw
IFIgMTQ5IDAgUiAxNTIgMCBSIDE1NCAwIFIgMTU2IDAgUiAxNTggMCBSIDE2MCAwIFIgMTYyIDAg
UiAxNjMgMCBSIDE2NCAwIFIgMTY2IDAgUiAxNjcgMCBSIDE2OCAwIFIgMTcwIDAgUiAxNzEgMCBS
IDE3MiAwIFIgMTc0IDAgUiAxNzUgMCBSIDE3NiAwIFIgMTc4IDAgUiAxNzkgMCBSIDE4MCAwIFIg
MTgzIDAgUiAxODQgMCBSIDE4NSAwIFJdCmVuZG9iago1MjIgMCBvYmoKWzE5OCAwIFIgMjIxIDAg
UiAxODcgMCBSIDE4OCAwIFIgMTg5IDAgUiAxOTEgMCBSIDE5MiAwIFIgMTkzIDAgUiAxOTUgMCBS
IDE5NiAwIFIgMTk3IDAgUiAxOTkgMCBSIDIwMiAwIFIgMjAzIDAgUiAyMDQgMCBSIDIwNiAwIFIg
MjA3IDAgUiAyMDggMCBSIDIxMCAwIFIgMjExIDAgUiAyMTIgMCBSIDIxNCAwIFIgMjE1IDAgUiAy
MTYgMCBSIDIxOCAwIFIgMjE5IDAgUiAyMjAgMCBSIDIyMiAwIFIgMjI0IDAgUiAyMjYgMCBSIDIy
OCAwIFIgMjI5IDAgUiAyMzEgMCBSIDIzMyAwIFIgMjM0IDAgUiAyMzYgMCBSIDIzOCAwIFIgMjM5
IDAgUiAyNDEgMCBSXQplbmRvYmoKNTIzIDAgb2JqClsyNDIgMCBSIDI1MCAwIFIgMjUyIDAgUiAy
NTQgMCBSIDI1NiAwIFIgMjU4IDAgUiAyNjAgMCBSIDI0OCAwIFIgMzQzIDAgUiAzNDkgMCBSIDM1
MSAwIFIgMzUzIDAgUiAzNTUgMCBSIDM1NyAwIFIgMzU5IDAgUiAzNjEgMCBSIDM2MyAwIFIgMzY1
IDAgUiAzNjcgMCBSIDM2OSAwIFIgMzQ3IDAgUiA1MDkgMCBSIDI0MyAwIFIgMjQ1IDAgUiAyNDYg
MCBSIDI0NyAwIFIgMjUxIDAgUiAyNTMgMCBSIDI1NSAwIFIgMjU3IDAgUiAyNTkgMCBSIDI2MSAw
IFIgMjY0IDAgUiAyNjYgMCBSIDI2OCAwIFIgMjcwIDAgUiAyNzIgMCBSIDI3NCAwIFIgMjc3IDAg
UiAyNzkgMCBSIDI4MSAwIFIgMjgzIDAgUiAyODUgMCBSIDI4NyAwIFIgMjkwIDAgUiAyOTIgMCBS
IDI5NCAwIFIgMjk2IDAgUiAyOTggMCBSIDMwMCAwIFIgMzAzIDAgUiAzMDUgMCBSIDMwNyAwIFIg
MzA5IDAgUiAzMTEgMCBSIDMxMyAwIFIgMzE2IDAgUiAzMTcgMCBSIDMxOCAwIFIgMzIwIDAgUiAz
MjEgMCBSIDMyMiAwIFIgMzI0IDAgUiAzMjUgMCBSIDMyNiAwIFIgMzI4IDAgUiAzMjkgMCBSIDMz
MCAwIFIgMzMxIDAgUiAzMzIgMCBSIDMzNCAwIFIgMzM1IDAgUiAzMzYgMCBSIDMzOCAwIFIgMzM5
IDAgUiAzNDAgMCBSIDM0MSAwIFIgMzQyIDAgUiAzNDQgMCBSIDM0NiAwIFIgMzUwIDAgUiAzNTIg
MCBSIDM1NCAwIFIgMzU2IDAgUiAzNTggMCBSIDM2MCAwIFIgMzYyIDAgUiAzNjQgMCBSIDM2NiAw
IFIgMzY4IDAgUiAzNzAgMCBSIDM3MyAwIFIgMzc1IDAgUiAzNzcgMCBSIDM3OSAwIFIgMzgxIDAg
UiAzODMgMCBSIDM4NSAwIFIgMzg3IDAgUiAzODkgMCBSIDM5MSAwIFIgMzkzIDAgUiAzOTYgMCBS
IDM5OCAwIFIgNDAwIDAgUiA0MDIgMCBSIDQwNCAwIFIgNDA2IDAgUiA0MDggMCBSIDQxMCAwIFIg
NDEyIDAgUiA0MTQgMCBSIDQxNiAwIFIgNDE5IDAgUiA0MjEgMCBSIDQyMyAwIFIgNDI1IDAgUiA0
MjcgMCBSIDQyOSAwIFIgNDMxIDAgUiA0MzMgMCBSIDQzNSAwIFIgNDM3IDAgUiA0MzkgMCBSIDQ0
MiAwIFIgNDQ0IDAgUiA0NDYgMCBSIDQ0OCAwIFIgNDUwIDAgUiA0NTIgMCBSIDQ1NCAwIFIgNDU2
IDAgUiA0NTggMCBSIDQ2MCAwIFIgNDYyIDAgUiA0NjUgMCBSIDQ2NyAwIFIgNDY5IDAgUiA0NzEg
MCBSIDQ3MyAwIFIgNDc1IDAgUiA0NzcgMCBSIDQ3OSAwIFIgNDgxIDAgUiA0ODMgMCBSIDQ4NSAw
IFIgNDg4IDAgUiA0OTAgMCBSIDQ5MiAwIFIgNDk0IDAgUiA0OTYgMCBSIDQ5OCAwIFIgNTAwIDAg
UiA1MDIgMCBSIDUwNCAwIFIgNTA2IDAgUiA1MDggMCBSIDUxMCAwIFIgNTEyIDAgUiA1MTQgMCBS
IDUxNSAwIFIgNTE3IDAgUiA1MTkgMCBSXQplbmRvYmoKNTI0IDAgb2JqCjw8L1R5cGUgL1BhcmVu
dFRyZWUKL051bXMgWzAgNTIwIDAgUiAxIDUyMSAwIFIgMiA1MjIgMCBSIDMgNTIzIDAgUl0+Pgpl
bmRvYmoKNTI1IDAgb2JqCjw8L0xpbWl0cyBbKG5vZGUwMDAwMDA0MikgKG5vZGUwMDAwMDQyNCld
Ci9OYW1lcyBbKG5vZGUwMDAwMDA0MikgNTIgMCBSIChub2RlMDAwMDAwNDQpIDU0IDAgUiAobm9k
ZTAwMDAwMDQ2KSA1NiAwIFIgKG5vZGUwMDAwMDI5NSkgMjUwIDAgUiAobm9kZTAwMDAwMjk3KSAy
NTIgMCBSIChub2RlMDAwMDAyOTkpIDI1NCAwIFIgKG5vZGUwMDAwMDMwMSkgMjU2IDAgUiAobm9k
ZTAwMDAwMzAzKSAyNTggMCBSIChub2RlMDAwMDAzMDUpIDI2MCAwIFIgKG5vZGUwMDAwMDQwNCkg
MzQ5IDAgUiAobm9kZTAwMDAwNDA2KSAzNTEgMCBSIChub2RlMDAwMDA0MDgpIDM1MyAwIFIgKG5v
ZGUwMDAwMDQxMCkgMzU1IDAgUiAobm9kZTAwMDAwNDEyKSAzNTcgMCBSIChub2RlMDAwMDA0MTQp
IDM1OSAwIFIgKG5vZGUwMDAwMDQxNikgMzYxIDAgUiAobm9kZTAwMDAwNDE4KSAzNjMgMCBSIChu
b2RlMDAwMDA0MjApIDM2NSAwIFIgKG5vZGUwMDAwMDQyMikgMzY3IDAgUiAobm9kZTAwMDAwNDI0
KSAzNjkgMCBSXT4+CmVuZG9iago1MjYgMCBvYmoKPDwvS2lkcyBbNTI1IDAgUl0+PgplbmRvYmoK
MjEgMCBvYmoKPDwvVHlwZSAvU3RydWN0VHJlZVJvb3QKL0sgMjIgMCBSCi9QYXJlbnRUcmVlTmV4
dEtleSA0Ci9QYXJlbnRUcmVlIDUyNCAwIFIKL0lEVHJlZSA1MjYgMCBSPj4KZW5kb2JqCjUyNyAw
IG9iago8PC9UeXBlIC9DYXRhbG9nCi9QYWdlcyAyMCAwIFIKL01hcmtJbmZvIDw8L1R5cGUgL01h
cmtJbmZvCi9NYXJrZWQgdHJ1ZT4+Ci9TdHJ1Y3RUcmVlUm9vdCAyMSAwIFIKL1ZpZXdlclByZWZl
cmVuY2VzIDw8L1R5cGUgL1ZpZXdlclByZWZlcmVuY2VzCi9EaXNwbGF5RG9jVGl0bGUgdHJ1ZT4+
Ci9MYW5nIChlbik+PgplbmRvYmoKNTI4IDAgb2JqCjw8L0xlbmd0aDEgNDU2MTYKL0ZpbHRlciAv
RmxhdGVEZWNvZGUKL0xlbmd0aCAxMTU2Nz4+IHN0cmVhbQp4nO19CXRUVdbuPmefc6eabiVVlVSm
qkooQgiQkAkDQUpkDiIiIlMwTGGQIRJQMSChbWdpoBEIiDI2IiLGQKtgUNRoK0MDLdFGRLQBte0S
+X2oGJKT9+6thMG/e/391vrfe2u9Vd9O3TpVdevcc/Y+e7y3boAAgB2qAKH01tuzcmZOslYAkKcB
YMTEmePLz7pKXwMgYQDYMfHeuf4b93RVAHgfADq8rHzKzDH07gsAtNr4fMr4inKQQQYAY3/rlBnz
y/5wdPf/ACjYAtDp0NTJ4yd1mD64CICMBYCCqVMnj7e/nOgHIDcAQLupM+feX54W2AQwsRxgyJsz
Zk8cv2/xrhsAHCGA9Akzx99f7v1R6gwAlwDAP2v8zMnBHTc9CIB9AIgon10xt+UkjAYg8cbn5XMm
ly8Yv+lrALkaQH4eACgoQFtaAIEAxNbgEMiE+8EKFHQIgTGz72gAFGCAYKLlr0Z//wQEQJ4pkgH0
wM9zfslxHDbeuRaxL5vv0HGvb3jsjy/d5Sj6EXyK+ckXjccK255/ntO003FYnQLEGFlb32wlrQMO
wHP5GgCSEnnGT6CMxgBQi4IoMUqZsW8IINR2zKFlfSeBH/yXqeQSLrJWnknOlAJpaWlp3cE4gjEz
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
IJHXwgbeDXzyJBjAM8DHu4GXbTMs21UYvPx3xhZFFFFEEUUUUUQRRRRRRBFFFFFEEUUUUUQRRRRR
RBFFFFFEEUUUUUQRRRRRRBFFFFFEEUUUUUQRRRRRRPF/C9HfO0QRRRRRRBFFFFFEEUUUUUQRRRRR
RBFFFFFEEUUUUUQRRRRtkIz7sZ2HTOMuev8TuYzatgplbmRzdHJlYW0KZW5kb2JqCjUyOSAwIG9i
ago8PC9UeXBlIC9Gb250RGVzY3JpcHRvcgovRm9udE5hbWUgL0FBQUFBQStEZWphVnVTYW5zLUJv
bGQKL0ZsYWdzIDQKL0FzY2VudCA5MjguMjIyNjYKL0Rlc2NlbnQgLTIzNS44Mzk4NAovU3RlbVYg
OTEuNzk2ODc1Ci9DYXBIZWlnaHQgMzU4LjM5ODQ0Ci9JdGFsaWNBbmdsZSAwCi9Gb250QkJveCBb
LTEwNjkuMzM1OTQgLTQxNS4wMzkwNiAxOTc1LjA5NzcgMTE3NS4yOTI5N10KL0ZvbnRGaWxlMiA1
MjggMCBSPj4KZW5kb2JqCjUzMCAwIG9iago8PC9UeXBlIC9Gb250Ci9Gb250RGVzY3JpcHRvciA1
MjkgMCBSCi9CYXNlRm9udCAvQUFBQUFBK0RlamFWdVNhbnMtQm9sZAovU3VidHlwZSAvQ0lERm9u
dFR5cGUyCi9DSURUb0dJRE1hcCAvSWRlbnRpdHkKL0NJRFN5c3RlbUluZm8gPDwvUmVnaXN0cnkg
KEFkb2JlKQovT3JkZXJpbmcgKElkZW50aXR5KQovU3VwcGxlbWVudCAwPj4KL1cgWzAgWzYwMC4w
OTc2NiAwIDAgMzQ4LjE0NDUzXSA4IFsxMDAxLjk1MzEzIDAgMCA0NTcuMDMxMjUgNDU3LjAzMTI1
IDAgODM3Ljg5MDYzIDM3OS44ODI4MSA0MTUuMDM5MDYgMzc5Ljg4MjgxIDM2NS4yMzQzOF0gMTkg
MjcgNjk1LjgwMDc4IDI5IFszOTkuOTAyMzRdIDM0IFs1ODAuMDc4MTMgMCA3NzMuOTI1NzggNzYy
LjIwNzAzIDczMy44ODY3MiA4MzAuMDc4MTMgNjgzLjEwNTQ3IDY4My4xMDU0NyA4MjAuODAwNzgg
MCAzNzIuMDcwMzEgMCA3NzQuOTAyMzQgNjM3LjIwNzAzIDk5NS4xMTcxOSA4MzYuOTE0MDYgODUw
LjA5NzY2IDczMi45MTAxNiA4NTAuMDk3NjYgNzcwLjAxOTUzIDcyMC4yMTQ4NCA2ODIuMTI4OTEg
ODEyLjAxMTcyIDc3My45MjU3OCAxMTAzLjAyNzM0XSA2OCBbNjc0LjgwNDY5IDcxNS44MjAzMSA1
OTIuNzczNDQgNzE1LjgyMDMxIDY3OC4yMjI2NiA0MzUuMDU4NTkgNzE1LjgyMDMxIDcxMS45MTQw
NiAzNDIuNzczNDQgMCA2NjUuMDM5MDYgMzQyLjc3MzQ0IDEwNDEuOTkyMTkgNzExLjkxNDA2IDY4
Ny4wMTE3MiA3MTUuODIwMzEgMCA0OTMuMTY0MDYgNTk1LjIxNDg0IDQ3OC4wMjczNCA3MTEuOTE0
MDYgNjUxLjg1NTQ3IDkyMy44MjgxMyA2NDUuMDE5NTMgNjUxLjg1NTQ3IDU4Mi4wMzEyNV0gOTcg
MzIyOSA4MzcuODkwNjMgNTAzNyBbODEwLjA1ODU5IDc0MS4yMTA5NCA3NDEuMjEwOTRdXQovRFcg
MD4+CmVuZG9iago1MzEgMCBvYmoKPDwvRmlsdGVyIC9GbGF0ZURlY29kZQovTGVuZ3RoIDM0Mz4+
IHN0cmVhbQp4nF2Sy26DMBBF9/4KL5tF5AeQh4SQCAkSiz5Umg8gZqCWikHGWfD3lT00kboA6Yzv
eO54hhXVuTLaUfZhR1WDo502rYV5vFsF9Aa9NkRI2mrlVgp/NTQTYUV1rpfZwVCZbiRpSin7hF7P
zi70JW/HG2wIe7ctWG16+nIt6g1h9X2afmAA4ygnWUZb6AgrXpvprRmAspC2rVowTrtley3qp+Jr
mYDKwALdqLGFeWoU2Mb0QFLOOc9oWpZlmREw7b/zA2bdOvXd2KCOMppyLnkW6ICUBBKnQNEB6YyU
B5ISqUQqAsXHQDsRaH/xVBx9npRCBj9r5YePp20sxvEmiTX5JZBYbZ2wWIyUY02BwcufuxBEZYzK
GO/coTJGZYKN71CZJBjEHvcyI6mIck8iykv/oCfO1wbQsn9bvwOPwam7tWBcWJQwLD8mbeCxS9M4
+Sz//QLPiq1aCmVuZHN0cmVhbQplbmRvYmoKNCAwIG9iago8PC9UeXBlIC9Gb250Ci9TdWJ0eXBl
IC9UeXBlMAovQmFzZUZvbnQgL0FBQUFBQStEZWphVnVTYW5zLUJvbGQKL0VuY29kaW5nIC9JZGVu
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
Aje6ddPTfKb2yKrIDZHLIu0GNP+PIktRCGW4vXR0QNIXX6kTkv9aVycQv04ZX39JCI0OfN2h0w4Z
+/tsoSOQQjWzotipwzo2RMgXEE9IZ7GZnlNpKWzV1XoLFoJxQyqjUSPueiAYj8ZQx1+/igULKIsV
XYcGpwJIfskFKdALJvnCUkeE9lC62yPdSkR3FWIkJSFajU8a2/uqohrSxbPxxRJfaGSM97kEHZVC
rze7v2yHrSFyQn14VJwAu9LTRT5gb0m3t3TMcsds9u/X/4qqOue8C3zNMtxeAWGL6b3Lk3zryv01
027BB4Q6O+ae/FpXJ7k6Znm8x5kslNmp3M5Lw18DPWH8P5vAP39a84//f0neDg9KN8BynAHvkxio
ITGwWxyXXoXTeA3sxOegAK+BM/gAAAuFUhYKn7FQqGChUMlCoYCFwk4WCutZKOxjobCGhcJyfEB0
xQZIjNP1fGwx2NlSOMoqYL6UAkeZFY7S7XBUyoD5EoWj+B7xaK9gQ+EoXQBHpfNwlPnhqDQW5tOT
ol8DgK2Ho8wFpfRceys7AwfEmPLX4l7vf070PBQxFxyihfAgc8GDtAUexB9DqthnDjiEs+AdnNV+
hj4d2Jcb4ZA4Tr8w3n9IvI+MhkO0B8wlXujPHLCf1sMN0hqYQOthkNinGSJn+fdJAZEf/Gu6Xped
JObnf+d8/7dIehWF/3eeP0hBClKQghSkIAUpSEEKUpCCFKQgBSlIQQpSkIIUpCAFKUhBClKQghSk
IAUpSEEKUpCCFKQgBSlIQQpSkIIUpCD9+/SvvqcQpCAFKUj/u0QBaq594HVi+98tV5CCFKQgBSlI
QQpSkIIUpCAFKUhBClKQghSkIAUpSEH694mthFSmBR5yPaT+DypGWhoKZW5kc3RyZWFtCmVuZG9i
ago1MzMgMCBvYmoKPDwvVHlwZSAvRm9udERlc2NyaXB0b3IKL0ZvbnROYW1lIC9CQUFBQUErRGVq
YVZ1U2FucwovRmxhZ3MgNAovQXNjZW50IDkyOC4yMjI2NgovRGVzY2VudCAtMjM1LjgzOTg0Ci9T
dGVtViA0NS44OTg0MzgKL0NhcEhlaWdodCAzNTguMzk4NDQKL0l0YWxpY0FuZ2xlIDAKL0ZvbnRC
Qm94IFstMTAyMC41MDc4MSAtNDYyLjg5MDYzIDE3OTMuNDU3IDEyMzIuNDIxODhdCi9Gb250Rmls
ZTIgNTMyIDAgUj4+CmVuZG9iago1MzQgMCBvYmoKPDwvVHlwZSAvRm9udAovRm9udERlc2NyaXB0
b3IgNTMzIDAgUgovQmFzZUZvbnQgL0JBQUFBQStEZWphVnVTYW5zCi9TdWJ0eXBlIC9DSURGb250
VHlwZTIKL0NJRFRvR0lETWFwIC9JZGVudGl0eQovQ0lEU3lzdGVtSW5mbyA8PC9SZWdpc3RyeSAo
QWRvYmUpCi9PcmRlcmluZyAoSWRlbnRpdHkpCi9TdXBwbGVtZW50IDA+PgovVyBbMCBbNjAwLjA5
NzY2IDAgMCAzMTcuODcxMDldIDggWzk1MC4xOTUzMSA3NzkuNzg1MTYgMjc0LjkwMjM0IDM5MC4x
MzY3MiAzOTAuMTM2NzIgMCA4MzcuODkwNjMgMzE3Ljg3MTA5IDM2MC44Mzk4NCAzMTcuODcxMDkg
MzM2LjkxNDA2XSAxOSAyOCA2MzYuMjMwNDcgMjkgWzMzNi45MTQwNiAwIDAgODM3Ljg5MDYzIDAg
MCAwIDY4NC4wODIwMyA2ODYuMDM1MTYgNjk4LjI0MjE5IDc3MC4wMTk1MyA2MzEuODM1OTQgNTc1
LjE5NTMxIDc3NC45MDIzNCA3NTEuOTUzMTMgMjk0LjkyMTg4IDI5NC45MjE4OCA2NTUuNzYxNzIg
NTU3LjEyODkxIDg2Mi43OTI5NyA3NDguMDQ2ODggNzg3LjEwOTM4IDYwMy4wMjczNCAwIDY5NC44
MjQyMiA2MzQuNzY1NjMgNjEwLjgzOTg0IDczMS45MzM1OSA2ODQuMDgyMDMgOTg4Ljc2OTUzXSA2
OCBbNjEyLjc5Mjk3IDYzNC43NjU2MyA1NDkuODA0NjkgNjM0Ljc2NTYzIDYxNS4yMzQzOCAzNTIu
MDUwNzggNjM0Ljc2NTYzIDYzMy43ODkwNiAyNzcuODMyMDMgMjc3LjgzMjAzIDU3OS4xMDE1NiAy
NzcuODMyMDMgOTc0LjEyMTA5IDYzMy43ODkwNiA2MTEuODE2NDEgNjM0Ljc2NTYzIDYzNC43NjU2
MyA0MTEuMTMyODEgNTIwLjk5NjA5IDM5Mi4wODk4NCA2MzMuNzg5MDYgNTkxLjc5Njg4IDgxNy44
NzEwOSA1OTEuNzk2ODggNTkxLjc5Njg4IDUyNC45MDIzNF0gMTE1IFs4MzcuODkwNjNdIDEyMSBb
MzE3Ljg3MTA5XSAxNTMgMzIyOSA4MzcuODkwNjMgNTA0MSBbNjg4Ljk2NDg0IDYyOS44ODI4MSA2
MjkuODgyODEgOTY2Ljc5Njg4XV0KL0RXIDEwMDA+PgplbmRvYmoKNTM1IDAgb2JqCjw8L0ZpbHRl
ciAvRmxhdGVEZWNvZGUKL0xlbmd0aCAzMjg+PiBzdHJlYW0KeJxdkk1ugzAQhfc+hZfNIrKBkBQJ
WQpQJBb9UWkOQOyBIhWDjLPI7SvPpInUBYy+8Xv4aQZRNlVjR8/Fh5t1C573ozUO1vniNPAzDKNl
UczNqP2N8K2nbmGibKr2unqYGtvPLM85F58wjKt3V/50NPMZNky8OwNutAN/OpXthon2siw/MIH1
XDKluIGeifK1W966CbhA27YxYP3or9tT2T4UX9cFeIwcURo9G1iXToPr7AAsl1JKxfO6rmvFwJp/
5wdynXv93TlUJ4rnUsZSMSqBkgppXyAdM6QDKYuIKCM6IGVEFVKZVYrncRzFmOB21/7v5kfQZzTJ
khKk+CX5ghRV1Cwo1o5iUYIdJUhSah6xpDE2d6RMyb4PyigpIsVDCWd1IeUtFgUJMwq7vC9AX5wD
63HhOPQw7tHC/Z9Y5iW4wvML/PeiHQplbmRzdHJlYW0KZW5kb2JqCjUgMCBvYmoKPDwvVHlwZSAv
Rm9udAovU3VidHlwZSAvVHlwZTAKL0Jhc2VGb250IC9CQUFBQUErRGVqYVZ1U2FucwovRW5jb2Rp
bmcgL0lkZW50aXR5LUgKL0Rlc2NlbmRhbnRGb250cyBbNTM0IDAgUl0KL1RvVW5pY29kZSA1MzUg
MCBSPj4KZW5kb2JqCnhyZWYKMCA1MzYKMDAwMDAwMDAwMCA2NTUzNSBmIAowMDAwMDAwMDE1IDAw
MDAwIG4gCjAwMDAxODQxOTEgMDAwMDAgbiAKMDAwMDAwMDI4NyAwMDAwMCBuIAowMDAwMjU2MTg1
IDAwMDAwIG4gCjAwMDAyNzEzNjAgMDAwMDAgbiAKMDAwMDAwMDY5MiAwMDAwMCBuIAowMDAwMDAw
MzI0IDAwMDAwIG4gCjAwMDAwMjU2NjIgMDAwMDAgbiAKMDAwMDE4NDQ1NCAwMDAwMCBuIAowMDAw
MDMyODMxIDAwMDAwIG4gCjAwMDAwMzI5MDggMDAwMDAgbiAKMDAwMDAzMjk4NyAwMDAwMCBuIAow
MDAwMTg0NzE5IDAwMDAwIG4gCjAwMDAwNDQ2MzQgMDAwMDAgbiAKMDAwMDA4MzQ2NyAwMDAwMCBu
IAowMDAwMTIzOTAzIDAwMDAwIG4gCjAwMDAxNjMzNzkgMDAwMDAgbiAKMDAwMDE4NTAyMiAwMDAw
MCBuIAowMDAwMTczNDA5IDAwMDAwIG4gCjAwMDAxODUyNjQgMDAwMDAgbiAKMDAwMDI0MjY0OSAw
MDAwMCBuIAowMDAwMjM5MTQ4IDAwMDAwIG4gCjAwMDAxODU0MTcgMDAwMDAgbiAKMDAwMDE4NTM0
MCAwMDAwMCBuIAowMDAwMTg1NTU5IDAwMDAwIG4gCjAwMDAxODU0ODIgMDAwMDAgbiAKMDAwMDE4
NTcwOCAwMDAwMCBuIAowMDAwMTg1NjMxIDAwMDAwIG4gCjAwMDAxODY3MzAgMDAwMDAgbiAKMDAw
MDE4NjAwMCAwMDAwMCBuIAowMDAwMTg1NzcyIDAwMDAwIG4gCjAwMDAxODU4NDQgMDAwMDAgbiAK
MDAwMDE4NTkyMiAwMDAwMCBuIAowMDAwMTg2NjIxIDAwMDAwIG4gCjAwMDAxODYwODEgMDAwMDAg
biAKMDAwMDE4NjE1MyAwMDAwMCBuIAowMDAwMTg2MjMxIDAwMDAwIG4gCjAwMDAxODYzMDkgMDAw
MDAgbiAKMDAwMDE4NjM4NyAwMDAwMCBuIAowMDAwMTg2NDY1IDAwMDAwIG4gCjAwMDAxODY1NDMg
MDAwMDAgbiAKMDAwMDE4Njk5OCAwMDAwMCBuIAowMDAwMTg2ODQyIDAwMDAwIG4gCjAwMDAxODY5
MjAgMDAwMDAgbiAKMDAwMDE4NzE0OSAwMDAwMCBuIAowMDAwMTg3MDcxIDAwMDAwIG4gCjAwMDAx
ODcyMTMgMDAwMDAgbiAKMDAwMDE4NzM5MCAwMDAwMCBuIAowMDAwMTg3MzEyIDAwMDAwIG4gCjAw
MDAxOTk1NDEgMDAwMDAgbiAKMDAwMDE4ODI0OSAwMDAwMCBuIAowMDAwMTg3NTQ3IDAwMDAwIG4g
CjAwMDAxODc0NjkgMDAwMDAgbiAKMDAwMDE4NzgwNyAwMDAwMCBuIAowMDAwMTg3NzI5IDAwMDAw
IG4gCjAwMDAxODgwNjcgMDAwMDAgbiAKMDAwMDE4Nzk4OSAwMDAwMCBuIAowMDAwMTg4NTgyIDAw
MDAwIG4gCjAwMDAxODg0MDggMDAwMDAgbiAKMDAwMDE4ODMzMCAwMDAwMCBuIAowMDAwMTg5MzYx
IDAwMDAwIG4gCjAwMDAxODg3MjUgMDAwMDAgbiAKMDAwMDE4ODY0NyAwMDAwMCBuIAowMDAwMTg4
OTYzIDAwMDAwIG4gCjAwMDAxODg4ODUgMDAwMDAgbiAKMDAwMDE4OTIwMSAwMDAwMCBuIAowMDAw
MTg5MTIzIDAwMDAwIG4gCjAwMDAxOTAxNTYgMDAwMDAgbiAKMDAwMDE4OTUyMCAwMDAwMCBuIAow
MDAwMTg5NDQyIDAwMDAwIG4gCjAwMDAxODk3NTggMDAwMDAgbiAKMDAwMDE4OTY4MCAwMDAwMCBu
IAowMDAwMTg5OTk2IDAwMDAwIG4gCjAwMDAxODk5MTggMDAwMDAgbiAKMDAwMDE5MDk1MSAwMDAw
MCBuIAowMDAwMTkwMzE1IDAwMDAwIG4gCjAwMDAxOTAyMzcgMDAwMDAgbiAKMDAwMDE5MDU1MyAw
MDAwMCBuIAowMDAwMTkwNDc1IDAwMDAwIG4gCjAwMDAxOTA3OTEgMDAwMDAgbiAKMDAwMDE5MDcx
MyAwMDAwMCBuIAowMDAwMTkxMjg0IDAwMDAwIG4gCjAwMDAxOTExMTAgMDAwMDAgbiAKMDAwMDE5
MTAzMiAwMDAwMCBuIAowMDAwMTkyMDYwIDAwMDAwIG4gCjAwMDAxOTE0MjYgMDAwMDAgbiAKMDAw
MDE5MTM0OSAwMDAwMCBuIAowMDAwMTkxNjYzIDAwMDAwIG4gCjAwMDAxOTE1ODYgMDAwMDAgbiAK
MDAwMDE5MTkwMCAwMDAwMCBuIAowMDAwMTkxODIzIDAwMDAwIG4gCjAwMDAxOTI4NTIgMDAwMDAg
biAKMDAwMDE5MjIxOCAwMDAwMCBuIAowMDAwMTkyMTQxIDAwMDAwIG4gCjAwMDAxOTI0NTUgMDAw
MDAgbiAKMDAwMDE5MjM3OCAwMDAwMCBuIAowMDAwMTkyNjkyIDAwMDAwIG4gCjAwMDAxOTI2MTUg
MDAwMDAgbiAKMDAwMDE5MzY1OSAwMDAwMCBuIAowMDAwMTkzMDEzIDAwMDAwIG4gCjAwMDAxOTI5
MzMgMDAwMDAgbiAKMDAwMDE5MzI1NSAwMDAwMCBuIAowMDAwMTkzMTc1IDAwMDAwIG4gCjAwMDAx
OTM0OTcgMDAwMDAgbiAKMDAwMDE5MzQxNyAwMDAwMCBuIAowMDAwMTk0MDAwIDAwMDAwIG4gCjAw
MDAxOTM4MjMgMDAwMDAgbiAKMDAwMDE5Mzc0MyAwMDAwMCBuIAowMDAwMTk1MDYyIDAwMDAwIG4g
CjAwMDAxOTQxNDcgMDAwMDAgbiAKMDAwMDE5NDA2NyAwMDAwMCBuIAowMDAwMTk0MzkwIDAwMDAw
IG4gCjAwMDAxOTQzMTAgMDAwMDAgbiAKMDAwMDE5NDg3MyAwMDAwMCBuIAowMDAwMTk0NTUzIDAw
MDAwIG4gCjAwMDAxOTQ2MzMgMDAwMDAgbiAKMDAwMDE5NDcxMyAwMDAwMCBuIAowMDAwMTk0Nzkz
IDAwMDAwIG4gCjAwMDAxOTU4NzYgMDAwMDAgbiAKMDAwMDE5NTIyNyAwMDAwMCBuIAowMDAwMTk1
MTQ3IDAwMDAwIG4gCjAwMDAxOTU0NzAgMDAwMDAgbiAKMDAwMDE5NTM5MCAwMDAwMCBuIAowMDAw
MTk1NzEzIDAwMDAwIG4gCjAwMDAxOTU2MzMgMDAwMDAgbiAKMDAwMDE5NjY5MCAwMDAwMCBuIAow
MDAwMTk2MDQxIDAwMDAwIG4gCjAwMDAxOTU5NjEgMDAwMDAgbiAKMDAwMDE5NjI4NCAwMDAwMCBu
IAowMDAwMTk2MjA0IDAwMDAwIG4gCjAwMDAxOTY1MjcgMDAwMDAgbiAKMDAwMDE5NjQ0NyAwMDAw
MCBuIAowMDAwMTk3NTA0IDAwMDAwIG4gCjAwMDAxOTY4NTUgMDAwMDAgbiAKMDAwMDE5Njc3NSAw
MDAwMCBuIAowMDAwMTk3MDk4IDAwMDAwIG4gCjAwMDAxOTcwMTggMDAwMDAgbiAKMDAwMDE5NzM0
MSAwMDAwMCBuIAowMDAwMTk3MjYxIDAwMDAwIG4gCjAwMDAxOTgzMTggMDAwMDAgbiAKMDAwMDE5
NzY2OSAwMDAwMCBuIAowMDAwMTk3NTg5IDAwMDAwIG4gCjAwMDAxOTc5MTIgMDAwMDAgbiAKMDAw
MDE5NzgzMiAwMDAwMCBuIAowMDAwMTk4MTU1IDAwMDAwIG4gCjAwMDAxOTgwNzUgMDAwMDAgbiAK
MDAwMDE5ODY2MCAwMDAwMCBuIAowMDAwMTk4NDgzIDAwMDAwIG4gCjAwMDAxOTg0MDMgMDAwMDAg
biAKMDAwMDE5OTQ1NiAwMDAwMCBuIAowMDAwMTk4ODA3IDAwMDAwIG4gCjAwMDAxOTg3MjcgMDAw
MDAgbiAKMDAwMDE5OTA1MCAwMDAwMCBuIAowMDAwMTk4OTcwIDAwMDAwIG4gCjAwMDAxOTkyOTMg
MDAwMDAgbiAKMDAwMDE5OTIxMyAwMDAwMCBuIAowMDAwMTk5ODU2IDAwMDAwIG4gCjAwMDAxOTk3
NzYgMDAwMDAgbiAKMDAwMDIwMDAxNyAwMDAwMCBuIAowMDAwMTk5OTM3IDAwMDAwIG4gCjAwMDAy
MDAxNjMgMDAwMDAgbiAKMDAwMDIwMDA4MyAwMDAwMCBuIAowMDAwMjAwMjM3IDAwMDAwIG4gCjAw
MDAyMDAzMTYgMDAwMDAgbiAKMDAwMDIwMDQ3NSAwMDAwMCBuIAowMDAwMjAwMzk1IDAwMDAwIG4g
CjAwMDAyMDA1NDkgMDAwMDAgbiAKMDAwMDIwMDYyOCAwMDAwMCBuIAowMDAwMjAwNzg3IDAwMDAw
IG4gCjAwMDAyMDA3MDcgMDAwMDAgbiAKMDAwMDIwMDg2MSAwMDAwMCBuIAowMDAwMjAwOTQwIDAw
MDAwIG4gCjAwMDAyMDEwOTkgMDAwMDAgbiAKMDAwMDIwMTAxOSAwMDAwMCBuIAowMDAwMjAxMTcz
IDAwMDAwIG4gCjAwMDAyMDEyNTIgMDAwMDAgbiAKMDAwMDIwMTQxMSAwMDAwMCBuIAowMDAwMjAx
MzMxIDAwMDAwIG4gCjAwMDAyMDE0ODUgMDAwMDAgbiAKMDAwMDIwMTU2NCAwMDAwMCBuIAowMDAw
MjAyOTI0IDAwMDAwIG4gCjAwMDAyMDE4NzcgMDAwMDAgbiAKMDAwMDIwMTY0MyAwMDAwMCBuIAow
MDAwMjAxNzE3IDAwMDAwIG4gCjAwMDAyMDE3OTcgMDAwMDAgbiAKMDAwMDIwMjE5NyAwMDAwMCBu
IAowMDAwMjAxOTYzIDAwMDAwIG4gCjAwMDAyMDIwMzcgMDAwMDAgbiAKMDAwMDIwMjExNyAwMDAw
MCBuIAowMDAwMjAyNTE3IDAwMDAwIG4gCjAwMDAyMDIyODMgMDAwMDAgbiAKMDAwMDIwMjM1NyAw
MDAwMCBuIAowMDAwMjAyNDM3IDAwMDAwIG4gCjAwMDAyMDI4MzggMDAwMDAgbiAKMDAwMDIwMjYw
MyAwMDAwMCBuIAowMDAwMjAyNjc3IDAwMDAwIG4gCjAwMDAyMDI3NTcgMDAwMDAgbiAKMDAwMDIw
MzEzNiAwMDAwMCBuIAowMDAwMjAzMDU1IDAwMDAwIG4gCjAwMDAyMDQ4MzMgMDAwMDAgbiAKMDAw
MDIwMzQ1NSAwMDAwMCBuIAowMDAwMjAzMjE4IDAwMDAwIG4gCjAwMDAyMDMyOTMgMDAwMDAgbiAK
MDAwMDIwMzM3NCAwMDAwMCBuIAowMDAwMjAzNzc4IDAwMDAwIG4gCjAwMDAyMDM1NDEgMDAwMDAg
biAKMDAwMDIwMzYxNiAwMDAwMCBuIAowMDAwMjAzNjk3IDAwMDAwIG4gCjAwMDAyMDQxMDEgMDAw
MDAgbiAKMDAwMDIwMzg2NCAwMDAwMCBuIAowMDAwMjAzOTM5IDAwMDAwIG4gCjAwMDAyMDQwMjAg
MDAwMDAgbiAKMDAwMDIwNDQyNCAwMDAwMCBuIAowMDAwMjA0MTg3IDAwMDAwIG4gCjAwMDAyMDQy
NjIgMDAwMDAgbiAKMDAwMDIwNDM0MyAwMDAwMCBuIAowMDAwMjA0NzQ3IDAwMDAwIG4gCjAwMDAy
MDQ1MTAgMDAwMDAgbiAKMDAwMDIwNDU4NSAwMDAwMCBuIAowMDAwMjA0NjY2IDAwMDAwIG4gCjAw
MDAyMDUwNTMgMDAwMDAgbiAKMDAwMDIwNDk3MiAwMDAwMCBuIAowMDAwMjA1MjE2IDAwMDAwIG4g
CjAwMDAyMDUxMzUgMDAwMDAgbiAKMDAwMDIwNTYwNSAwMDAwMCBuIAowMDAwMjA1MjgyIDAwMDAw
IG4gCjAwMDAyMDU1MjIgMDAwMDAgbiAKMDAwMDIwNTM2MCAwMDAwMCBuIAowMDAwMjA1NDQxIDAw
MDAwIG4gCjAwMDAyMDYwMDkgMDAwMDAgbiAKMDAwMDIwNTY4NiAwMDAwMCBuIAowMDAwMjA1OTI2
IDAwMDAwIG4gCjAwMDAyMDU3NjQgMDAwMDAgbiAKMDAwMDIwNTg0NSAwMDAwMCBuIAowMDAwMjA2
NDEzIDAwMDAwIG4gCjAwMDAyMDYwOTAgMDAwMDAgbiAKMDAwMDIwNjMzMCAwMDAwMCBuIAowMDAw
MjA2MTY4IDAwMDAwIG4gCjAwMDAyMDYyNDkgMDAwMDAgbiAKMDAwMDIwNjU3NSAwMDAwMCBuIAow
MDAwMjA2NDk0IDAwMDAwIG4gCjAwMDAyMDY3MjIgMDAwMDAgbiAKMDAwMDIwNjY0MSAwMDAwMCBu
IAowMDAwMjA3MDQ3IDAwMDAwIG4gCjAwMDAyMDY4MDQgMDAwMDAgbiAKMDAwMDIwNjg4NSAwMDAw
MCBuIAowMDAwMjA2OTY2IDAwMDAwIG4gCjAwMDAyMTUxMzkgMDAwMDAgbiAKMDAwMDIwODczMyAw
MDAwMCBuIAowMDAwMjA3MjEyIDAwMDAwIG4gCjAwMDAyMDcxMzEgMDAwMDAgbiAKMDAwMDIwNzQ3
OSAwMDAwMCBuIAowMDAwMjA3Mzk4IDAwMDAwIG4gCjAwMDAyMDc3NDYgMDAwMDAgbiAKMDAwMDIw
NzY2NSAwMDAwMCBuIAowMDAwMjA4MDEzIDAwMDAwIG4gCjAwMDAyMDc5MzIgMDAwMDAgbiAKMDAw
MDIwODI4MCAwMDAwMCBuIAowMDAwMjA4MTk5IDAwMDAwIG4gCjAwMDAyMDg1NDcgMDAwMDAgbiAK
MDAwMDIwODQ2NiAwMDAwMCBuIAowMDAwMjEwMzA3IDAwMDAwIG4gCjAwMDAyMDg5MjQgMDAwMDAg
biAKMDAwMDIwODg0MyAwMDAwMCBuIAowMDAwMjA5MTY4IDAwMDAwIG4gCjAwMDAyMDkwODcgMDAw
MDAgbiAKMDAwMDIwOTQxMiAwMDAwMCBuIAowMDAwMjA5MzMxIDAwMDAwIG4gCjAwMDAyMDk2NTYg
MDAwMDAgbiAKMDAwMDIwOTU3NSAwMDAwMCBuIAowMDAwMjA5OTAwIDAwMDAwIG4gCjAwMDAyMDk4
MTkgMDAwMDAgbiAKMDAwMDIxMDE0NCAwMDAwMCBuIAowMDAwMjEwMDYzIDAwMDAwIG4gCjAwMDAy
MTE4ODEgMDAwMDAgbiAKMDAwMDIxMDQ5OCAwMDAwMCBuIAowMDAwMjEwNDE3IDAwMDAwIG4gCjAw
MDAyMTA3NDIgMDAwMDAgbiAKMDAwMDIxMDY2MSAwMDAwMCBuIAowMDAwMjEwOTg2IDAwMDAwIG4g
CjAwMDAyMTA5MDUgMDAwMDAgbiAKMDAwMDIxMTIzMCAwMDAwMCBuIAowMDAwMjExMTQ5IDAwMDAw
IG4gCjAwMDAyMTE0NzQgMDAwMDAgbiAKMDAwMDIxMTM5MyAwMDAwMCBuIAowMDAwMjExNzE4IDAw
MDAwIG4gCjAwMDAyMTE2MzcgMDAwMDAgbiAKMDAwMDIxMzQ1NSAwMDAwMCBuIAowMDAwMjEyMDcy
IDAwMDAwIG4gCjAwMDAyMTE5OTEgMDAwMDAgbiAKMDAwMDIxMjMxNiAwMDAwMCBuIAowMDAwMjEy
MjM1IDAwMDAwIG4gCjAwMDAyMTI1NjAgMDAwMDAgbiAKMDAwMDIxMjQ3OSAwMDAwMCBuIAowMDAw
MjEyODA0IDAwMDAwIG4gCjAwMDAyMTI3MjMgMDAwMDAgbiAKMDAwMDIxMzA0OCAwMDAwMCBuIAow
MDAwMjEyOTY3IDAwMDAwIG4gCjAwMDAyMTMyOTIgMDAwMDAgbiAKMDAwMDIxMzIxMSAwMDAwMCBu
IAowMDAwMjE1MDI5IDAwMDAwIG4gCjAwMDAyMTM2NDYgMDAwMDAgbiAKMDAwMDIxMzU2NSAwMDAw
MCBuIAowMDAwMjEzODkwIDAwMDAwIG4gCjAwMDAyMTM4MDkgMDAwMDAgbiAKMDAwMDIxNDEzNCAw
MDAwMCBuIAowMDAwMjE0MDUzIDAwMDAwIG4gCjAwMDAyMTQzNzggMDAwMDAgbiAKMDAwMDIxNDI5
NyAwMDAwMCBuIAowMDAwMjE0NjIyIDAwMDAwIG4gCjAwMDAyMTQ1NDEgMDAwMDAgbiAKMDAwMDIx
NDg2NiAwMDAwMCBuIAowMDAwMjE0Nzg1IDAwMDAwIG4gCjAwMDAyMTc1NTAgMDAwMDAgbiAKMDAw
MDIxNTQ5MyAwMDAwMCBuIAowMDAwMjE1MjU2IDAwMDAwIG4gCjAwMDAyMTUzMzEgMDAwMDAgbiAK
MDAwMDIxNTQxMiAwMDAwMCBuIAowMDAwMjE1ODE2IDAwMDAwIG4gCjAwMDAyMTU1NzkgMDAwMDAg
biAKMDAwMDIxNTY1NCAwMDAwMCBuIAowMDAwMjE1NzM1IDAwMDAwIG4gCjAwMDAyMTYxMzkgMDAw
MDAgbiAKMDAwMDIxNTkwMiAwMDAwMCBuIAowMDAwMjE1OTc3IDAwMDAwIG4gCjAwMDAyMTYwNTgg
MDAwMDAgbiAKMDAwMDIxNjYyNCAwMDAwMCBuIAowMDAwMjE2MjI1IDAwMDAwIG4gCjAwMDAyMTYz
MDAgMDAwMDAgbiAKMDAwMDIxNjM4MSAwMDAwMCBuIAowMDAwMjE2NDYyIDAwMDAwIG4gCjAwMDAy
MTY1NDMgMDAwMDAgbiAKMDAwMDIxNjk2MyAwMDAwMCBuIAowMDAwMjE2NzI2IDAwMDAwIG4gCjAw
MDAyMTY4MDEgMDAwMDAgbiAKMDAwMDIxNjg4MiAwMDAwMCBuIAowMDAwMjE3NDQ4IDAwMDAwIG4g
CjAwMDAyMTcwNDkgMDAwMDAgbiAKMDAwMDIxNzEyNCAwMDAwMCBuIAowMDAwMjE3MjA1IDAwMDAw
IG4gCjAwMDAyMTcyODYgMDAwMDAgbiAKMDAwMDIxNzM2NyAwMDAwMCBuIAowMDAwMjE3Nzc4IDAw
MDAwIG4gCjAwMDAyMTc2OTcgMDAwMDAgbiAKMDAwMDIxNzk0MSAwMDAwMCBuIAowMDAwMjE3ODYw
IDAwMDAwIG4gCjAwMDAyMzgxNjUgMDAwMDAgbiAKMDAwMDIyMDk1NCAwMDAwMCBuIAowMDAwMjE4
MDg4IDAwMDAwIG4gCjAwMDAyMTgwMDcgMDAwMDAgbiAKMDAwMDIxODM1NSAwMDAwMCBuIAowMDAw
MjE4Mjc0IDAwMDAwIG4gCjAwMDAyMTg2MjMgMDAwMDAgbiAKMDAwMDIxODU0MiAwMDAwMCBuIAow
MDAwMjE4ODkxIDAwMDAwIG4gCjAwMDAyMTg4MTAgMDAwMDAgbiAKMDAwMDIxOTE1OSAwMDAwMCBu
IAowMDAwMjE5MDc4IDAwMDAwIG4gCjAwMDAyMTk0MjcgMDAwMDAgbiAKMDAwMDIxOTM0NiAwMDAw
MCBuIAowMDAwMjE5Njk1IDAwMDAwIG4gCjAwMDAyMTk2MTQgMDAwMDAgbiAKMDAwMDIxOTk2MyAw
MDAwMCBuIAowMDAwMjE5ODgyIDAwMDAwIG4gCjAwMDAyMjAyMzEgMDAwMDAgbiAKMDAwMDIyMDE1
MCAwMDAwMCBuIAowMDAwMjIwNDk5IDAwMDAwIG4gCjAwMDAyMjA0MTggMDAwMDAgbiAKMDAwMDIy
MDc2NyAwMDAwMCBuIAowMDAwMjIwNjg2IDAwMDAwIG4gCjAwMDAyMjM3OTAgMDAwMDAgbiAKMDAw
MDIyMTE4NSAwMDAwMCBuIAowMDAwMjIxMTA0IDAwMDAwIG4gCjAwMDAyMjE0MjkgMDAwMDAgbiAK
MDAwMDIyMTM0OCAwMDAwMCBuIAowMDAwMjIxNjczIDAwMDAwIG4gCjAwMDAyMjE1OTIgMDAwMDAg
biAKMDAwMDIyMTkxNyAwMDAwMCBuIAowMDAwMjIxODM2IDAwMDAwIG4gCjAwMDAyMjIxNjEgMDAw
MDAgbiAKMDAwMDIyMjA4MCAwMDAwMCBuIAowMDAwMjIyNDA1IDAwMDAwIG4gCjAwMDAyMjIzMjQg
MDAwMDAgbiAKMDAwMDIyMjY0OSAwMDAwMCBuIAowMDAwMjIyNTY4IDAwMDAwIG4gCjAwMDAyMjI4
OTMgMDAwMDAgbiAKMDAwMDIyMjgxMiAwMDAwMCBuIAowMDAwMjIzMTM3IDAwMDAwIG4gCjAwMDAy
MjMwNTYgMDAwMDAgbiAKMDAwMDIyMzM4MiAwMDAwMCBuIAowMDAwMjIzMzAwIDAwMDAwIG4gCjAw
MDAyMjM2MjcgMDAwMDAgbiAKMDAwMDIyMzU0NSAwMDAwMCBuIAowMDAwMjI2NjM1IDAwMDAwIG4g
CjAwMDAyMjQwMjIgMDAwMDAgbiAKMDAwMDIyMzk0MCAwMDAwMCBuIAowMDAwMjI0MjY3IDAwMDAw
IG4gCjAwMDAyMjQxODUgMDAwMDAgbiAKMDAwMDIyNDUxMiAwMDAwMCBuIAowMDAwMjI0NDMwIDAw
MDAwIG4gCjAwMDAyMjQ3NTcgMDAwMDAgbiAKMDAwMDIyNDY3NSAwMDAwMCBuIAowMDAwMjI1MDAy
IDAwMDAwIG4gCjAwMDAyMjQ5MjAgMDAwMDAgbiAKMDAwMDIyNTI0NyAwMDAwMCBuIAowMDAwMjI1
MTY1IDAwMDAwIG4gCjAwMDAyMjU0OTIgMDAwMDAgbiAKMDAwMDIyNTQxMCAwMDAwMCBuIAowMDAw
MjI1NzM3IDAwMDAwIG4gCjAwMDAyMjU2NTUgMDAwMDAgbiAKMDAwMDIyNTk4MiAwMDAwMCBuIAow
MDAwMjI1OTAwIDAwMDAwIG4gCjAwMDAyMjYyMjcgMDAwMDAgbiAKMDAwMDIyNjE0NSAwMDAwMCBu
IAowMDAwMjI2NDcyIDAwMDAwIG4gCjAwMDAyMjYzOTAgMDAwMDAgbiAKMDAwMDIyOTQ4MCAwMDAw
MCBuIAowMDAwMjI2ODY3IDAwMDAwIG4gCjAwMDAyMjY3ODUgMDAwMDAgbiAKMDAwMDIyNzExMiAw
MDAwMCBuIAowMDAwMjI3MDMwIDAwMDAwIG4gCjAwMDAyMjczNTcgMDAwMDAgbiAKMDAwMDIyNzI3
NSAwMDAwMCBuIAowMDAwMjI3NjAyIDAwMDAwIG4gCjAwMDAyMjc1MjAgMDAwMDAgbiAKMDAwMDIy
Nzg0NyAwMDAwMCBuIAowMDAwMjI3NzY1IDAwMDAwIG4gCjAwMDAyMjgwOTIgMDAwMDAgbiAKMDAw
MDIyODAxMCAwMDAwMCBuIAowMDAwMjI4MzM3IDAwMDAwIG4gCjAwMDAyMjgyNTUgMDAwMDAgbiAK
MDAwMDIyODU4MiAwMDAwMCBuIAowMDAwMjI4NTAwIDAwMDAwIG4gCjAwMDAyMjg4MjcgMDAwMDAg
biAKMDAwMDIyODc0NSAwMDAwMCBuIAowMDAwMjI5MDcyIDAwMDAwIG4gCjAwMDAyMjg5OTAgMDAw
MDAgbiAKMDAwMDIyOTMxNyAwMDAwMCBuIAowMDAwMjI5MjM1IDAwMDAwIG4gCjAwMDAyMzIzMjUg
MDAwMDAgbiAKMDAwMDIyOTcxMiAwMDAwMCBuIAowMDAwMjI5NjMwIDAwMDAwIG4gCjAwMDAyMjk5
NTcgMDAwMDAgbiAKMDAwMDIyOTg3NSAwMDAwMCBuIAowMDAwMjMwMjAyIDAwMDAwIG4gCjAwMDAy
MzAxMjAgMDAwMDAgbiAKMDAwMDIzMDQ0NyAwMDAwMCBuIAowMDAwMjMwMzY1IDAwMDAwIG4gCjAw
MDAyMzA2OTIgMDAwMDAgbiAKMDAwMDIzMDYxMCAwMDAwMCBuIAowMDAwMjMwOTM3IDAwMDAwIG4g
CjAwMDAyMzA4NTUgMDAwMDAgbiAKMDAwMDIzMTE4MiAwMDAwMCBuIAowMDAwMjMxMTAwIDAwMDAw
IG4gCjAwMDAyMzE0MjcgMDAwMDAgbiAKMDAwMDIzMTM0NSAwMDAwMCBuIAowMDAwMjMxNjcyIDAw
MDAwIG4gCjAwMDAyMzE1OTAgMDAwMDAgbiAKMDAwMDIzMTkxNyAwMDAwMCBuIAowMDAwMjMxODM1
IDAwMDAwIG4gCjAwMDAyMzIxNjIgMDAwMDAgbiAKMDAwMDIzMjA4MCAwMDAwMCBuIAowMDAwMjM1
MTcwIDAwMDAwIG4gCjAwMDAyMzI1NTcgMDAwMDAgbiAKMDAwMDIzMjQ3NSAwMDAwMCBuIAowMDAw
MjMyODAyIDAwMDAwIG4gCjAwMDAyMzI3MjAgMDAwMDAgbiAKMDAwMDIzMzA0NyAwMDAwMCBuIAow
MDAwMjMyOTY1IDAwMDAwIG4gCjAwMDAyMzMyOTIgMDAwMDAgbiAKMDAwMDIzMzIxMCAwMDAwMCBu
IAowMDAwMjMzNTM3IDAwMDAwIG4gCjAwMDAyMzM0NTUgMDAwMDAgbiAKMDAwMDIzMzc4MiAwMDAw
MCBuIAowMDAwMjMzNzAwIDAwMDAwIG4gCjAwMDAyMzQwMjcgMDAwMDAgbiAKMDAwMDIzMzk0NSAw
MDAwMCBuIAowMDAwMjM0MjcyIDAwMDAwIG4gCjAwMDAyMzQxOTAgMDAwMDAgbiAKMDAwMDIzNDUx
NyAwMDAwMCBuIAowMDAwMjM0NDM1IDAwMDAwIG4gCjAwMDAyMzQ3NjIgMDAwMDAgbiAKMDAwMDIz
NDY4MCAwMDAwMCBuIAowMDAwMjM1MDA3IDAwMDAwIG4gCjAwMDAyMzQ5MjUgMDAwMDAgbiAKMDAw
MDIzODAxNSAwMDAwMCBuIAowMDAwMjM1NDAyIDAwMDAwIG4gCjAwMDAyMzUzMjAgMDAwMDAgbiAK
MDAwMDIzNTY0NyAwMDAwMCBuIAowMDAwMjM1NTY1IDAwMDAwIG4gCjAwMDAyMzU4OTIgMDAwMDAg
biAKMDAwMDIzNTgxMCAwMDAwMCBuIAowMDAwMjM2MTM3IDAwMDAwIG4gCjAwMDAyMzYwNTUgMDAw
MDAgbiAKMDAwMDIzNjM4MiAwMDAwMCBuIAowMDAwMjM2MzAwIDAwMDAwIG4gCjAwMDAyMzY2Mjcg
MDAwMDAgbiAKMDAwMDIzNjU0NSAwMDAwMCBuIAowMDAwMjM2ODcyIDAwMDAwIG4gCjAwMDAyMzY3
OTAgMDAwMDAgbiAKMDAwMDIzNzExNyAwMDAwMCBuIAowMDAwMjM3MDM1IDAwMDAwIG4gCjAwMDAy
MzczNjIgMDAwMDAgbiAKMDAwMDIzNzI4MCAwMDAwMCBuIAowMDAwMjM3NjA3IDAwMDAwIG4gCjAw
MDAyMzc1MjUgMDAwMDAgbiAKMDAwMDIzNzg1MiAwMDAwMCBuIAowMDAwMjM3NzcwIDAwMDAwIG4g
CjAwMDAyMzgzODEgMDAwMDAgbiAKMDAwMDIzODI5OSAwMDAwMCBuIAowMDAwMjM4NTQ2IDAwMDAw
IG4gCjAwMDAyMzg0NjQgMDAwMDAgbiAKMDAwMDIzODc3NiAwMDAwMCBuIAowMDAwMjM4NjEyIDAw
MDAwIG4gCjAwMDAyMzg2OTQgMDAwMDAgbiAKMDAwMDIzODkzNCAwMDAwMCBuIAowMDAwMjM4ODUy
IDAwMDAwIG4gCjAwMDAyMzkwODIgMDAwMDAgbiAKMDAwMDIzOTAwMCAwMDAwMCBuIAowMDAwMjM5
NTkyIDAwMDAwIG4gCjAwMDAyMzk4ODQgMDAwMDAgbiAKMDAwMDI0MDM0NCAwMDAwMCBuIAowMDAw
MjQwNjc1IDAwMDAwIG4gCjAwMDAyNDE5OTggMDAwMDAgbiAKMDAwMDI0MjA4NSAwMDAwMCBuIAow
MDAwMjQyNjEyIDAwMDAwIG4gCjAwMDAyNDI3NTggMDAwMDAgbiAKMDAwMDI0Mjk1NSAwMDAwMCBu
IAowMDAwMjU0NjExIDAwMDAwIG4gCjAwMDAyNTQ4NjMgMDAwMDAgbiAKMDAwMDI1NTc3MCAwMDAw
MCBuIAowMDAwMjU2MzM0IDAwMDAwIG4gCjAwMDAyNjk3MjYgMDAwMDAgbiAKMDAwMDI2OTk3MiAw
MDAwMCBuIAowMDAwMjcwOTYwIDAwMDAwIG4gCnRyYWlsZXIKPDwvU2l6ZSA1MzYKL1Jvb3QgNTI3
IDAgUgovSW5mbyAxIDAgUj4+CnN0YXJ0eHJlZgoyNzE1MDQKJSVFT0YK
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
