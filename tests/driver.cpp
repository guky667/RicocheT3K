// RicocheT3K null-test driver: runs one case through the plugin and logs every splice.
// Build: g++ -O3 -ffast-math -fno-finite-math-only -std=c++17 -DBS=64 -DSRC='"plugin.cpp"' driver.cpp
// Usage: driver sr p1 mix p2 rise curve fall step glide tone buffer pattern signal out.raw splices.log
// buffer is in ms. -DBUF_MS=0 builds against a recipe older than 4.4, whose Buffer port is an index
// (0..10 = 20..60 ms in 4 ms steps): ms values are converted, so keep them on that grid.
// -DCLASSIC=0 runs the new engine (4.7+) instead of the classic one.
// -DSTEREO=1 also connects the right output (4.4+): out.raw gets L+R, out.raw.lr interleaved L/R.
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <algorithm>
#include <random>
#include <string>
static FILE* g_log = nullptr;
#define R3K_LOG(a, b) do { if (g_log) fprintf(g_log, "%lld %d\n", (long long)(a), (int)(b)); } while (0)
#include SRC
#ifndef BUF_MS
#define BUF_MS 1
#endif
#ifndef STEREO
#define STEREO 0
#endif
#ifndef CLASSIC
#define CLASSIC 1
#endif
static float bufPort(double ms) { return BUF_MS ? float(ms) : float(std::lround((ms - 20.0) / 4.0)); }

int main(int argc, char** argv) {
  if (argc != 16) { fprintf(stderr, "usage: driver sr p1 mix p2 rise curve fall step glide tone buffer pattern signal out.raw splices.log\n"); return 2; }
  const double sr = atof(argv[1]);
  // Port order: 2 pitch, 3 mix, 4 pitch2, 5 rise, 6 curve, 7 fall, 8 step, 9 glide, 10 tone, 11 buffer, 12 up, 13 down
  float ctl[14] = {};
  for (int p = 2; p <= 11; ++p) ctl[p] = float(atof(argv[p]));
  ctl[11] = bufPort(ctl[11]);
  const int pattern = atoi(argv[12]), sig = atoi(argv[13]);
  g_log = fopen(argv[15], "w");

  const LV2_Descriptor* D = lv2_descriptor(0);
  LV2_Handle h = D->instantiate(D, sr, "", nullptr);
  float in[BS], out[BS], outR[BS] = {};
  D->connect_port(h, 0, in); D->connect_port(h, 1, out);
  if (STEREO) D->connect_port(h, 17, outR);
  for (int p = 2; p < 14; ++p) D->connect_port(h, p, &ctl[p]);
  float classic = CLASSIC;
  D->connect_port(h, 20, &classic);  // ignored by versions before 4.7
  if (D->activate) D->activate(h);

  // 12 s of input: 19 Karplus-Strong plucks (chords on every third note with signal 1),
  // a quiet noise floor unless signal 2, then 15% silence. Signal 3 = steady two-sine tone.
  const int N = int(sr * 12);
  std::vector<float> x(N), y(N), lr(STEREO ? 2 * N : 0);
  std::mt19937 rng(1234); std::normal_distribution<float> nd(0, 1);
  const double freqs[] = {82.4,110,146.8,196,246.9,329.6,164.8,220,293.7,392,123.5,185,98,130.8,174.6,261.6,349.2,440,659.3};
  const int nn = 19, noteLen = int(N * 0.85 / nn);
  for (int k = 0; k < nn; ++k) {
    const int voices = (sig == 1 && k % 3 == 0) ? 3 : 1;
    for (int v = 0; v < voices; ++v) {
      const double f = freqs[k] * (v == 0 ? 1.0 : (v == 1 ? 1.2599 : 1.4983));
      const int L = std::max(2, int(sr / f));
      std::vector<float> dl(L); for (auto& s : dl) s = nd(rng) * 0.3f;
      int pos = 0; const double amp = (k % 4 == 3) ? 1.0 : 0.3;
      for (int i = k * noteLen; i < (k + 1) * noteLen && i < N; ++i) {
        const float s = dl[pos]; const int nx = (pos + 1) % L;
        dl[pos] = 0.4985f * (dl[pos] + dl[nx]); pos = nx;
        x[i] += float(amp * s);
      }
    }
  }
  if (sig == 3) for (int i = 0; i < N; ++i) x[i] = float(0.4 * std::sin(2 * M_PI * 110.0 * i / sr) + 0.2 * std::sin(2 * M_PI * 220.0 * i / sr + 0.3));
  if (sig != 2) for (int i = 0; i < int(N * 0.85); ++i) x[i] += 1e-4f * nd(rng);

  const bool glide = ctl[9] >= 0.5f;
  for (int b = 0; b + BS <= N; b += BS) {
    // Time from the middle of the block: with -ffast-math, b/sr can round a pattern edge into the wrong block.
    const double t = (double(b) + 0.5) / sr;
    if (pattern == 1) { int ph = int(t * 2) % 4; ctl[12] = ph == 1; ctl[13] = ph == 3; }        // footswitch taps
    if (pattern == 2) { ctl[glide ? 4 : 2] = float(std::round(std::fmod(t * 2, 49.0)) - 24); } // pitch staircase -24..+24
    if (pattern == 3) { ctl[11] = bufPort(20 + 4 * (int(t * 1.5) % 8)); }                      // Buffer 20..48 ms
    if (pattern == 4) { ctl[3] = float(50.0 + 50.0 * std::sin(t * 2.1)); }                    // Mix sweep
    if (pattern == 5) { ctl[9] = float(int(t) % 2); int ph = int(t * 2) % 4; ctl[12] = ph == 1; } // mode flips + Up taps
    if (pattern == 6) { ctl[4] = float(int(t * 1.3) % 3 == 0 ? 0 : 7); ctl[2] = float(int(t * 0.7) % 2 ? -5 : 0); ctl[3] = float(int(t * 0.9) % 3 * 50); } // P1/P2/Mix jumps
    std::copy(x.begin() + b, x.begin() + b + BS, in);
    D->run(h, BS);
    for (int i = 0; i < BS; ++i) {
      y[size_t(b + i)] = STEREO ? out[i] + outR[i] : out[i];
      if (STEREO) { lr[size_t(2 * (b + i))] = out[i]; lr[size_t(2 * (b + i) + 1)] = outR[i]; }
    }
  }
  FILE* o = fopen(argv[14], "wb"); fwrite(y.data(), 4, N, o); fclose(o);
  if (STEREO) { std::string p = std::string(argv[14]) + ".lr"; o = fopen(p.c_str(), "wb"); fwrite(lr.data(), 4, lr.size(), o); fclose(o); }
  fclose(g_log); D->cleanup(h);
  return 0;
}
