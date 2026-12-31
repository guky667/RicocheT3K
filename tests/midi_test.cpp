// MIDI out / resync / Remote checks for RicocheT3K. Build and run with tests/midi_test.sh.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <cmath>
#include SRC

static std::vector<std::string> uris;
static uint32_t mapUri(void*, const char* u) {
  for (size_t i = 0; i < uris.size(); ++i) if (uris[i] == u) return uint32_t(i + 1);
  uris.push_back(u); return uint32_t(uris.size());
}
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

struct Ev { int cc, val; };
struct Rig {
  const LV2_Descriptor* D = lv2_descriptor(0); LV2_Handle h;
  float in[64] = {}, out[64] = {}, ctl[21] = {};
  alignas(8) uint8_t midiIn[256] = {}; alignas(8) uint8_t midiOut[4096] = {};
  uint32_t uMidi, uSeq;
  Rig() {
    r3k_lv2::UridMap map = {nullptr, mapUri};
    LV2_Feature f = {r3k_lv2::kUridMapUri, &map}; const LV2_Feature* fs[] = {&f, nullptr};
    h = D->instantiate(D, 48000, "", fs);
    uMidi = mapUri(nullptr, r3k_lv2::kMidiEventUri); uSeq = mapUri(nullptr, r3k_lv2::kSequenceUri);
    // defaults from the TTL
    ctl[2] = 0; ctl[3] = 0; ctl[4] = 0; ctl[5] = 150; ctl[6] = 0; ctl[7] = 150; ctl[8] = 1; ctl[9] = 0;
    ctl[10] = 4000; ctl[11] = 24; ctl[12] = 0; ctl[13] = 0; ctl[14] = 0;
    D->connect_port(h, 0, in); D->connect_port(h, 1, out);
    for (int p = 2; p <= 14; ++p) D->connect_port(h, uint32_t(p), &ctl[p]);
    D->connect_port(h, 20, &ctl[20]); D->connect_port(h, 15, midiIn); D->connect_port(h, 16, midiOut);
    D->activate(h);
    clearIn();
  }
  void clearIn() {
    auto* s = reinterpret_cast<r3k_lv2::AtomSequence*>(midiIn);
    s->atom.type = uSeq; s->atom.size = sizeof(r3k_lv2::AtomSequenceBody);
  }
  void sendCc(int cc, int val) {
    auto* s = reinterpret_cast<r3k_lv2::AtomSequence*>(midiIn);
    auto* ev = reinterpret_cast<r3k_lv2::AtomEvent*>(midiIn + sizeof(r3k_lv2::Atom) + s->atom.size);
    ev->frames = 0; ev->body.size = 3; ev->body.type = uMidi;
    uint8_t* d = reinterpret_cast<uint8_t*>(ev + 1); d[0] = 0xB0; d[1] = uint8_t(cc); d[2] = uint8_t(val);
    s->atom.size += r3k_lv2::pad8(sizeof(r3k_lv2::AtomEvent) + 3);
  }
  std::vector<Ev> block(float sig = 0.0f) {
    auto* o = reinterpret_cast<r3k_lv2::AtomSequence*>(midiOut);
    o->atom.size = sizeof(midiOut) - sizeof(r3k_lv2::Atom);
    for (float& x : in) x = sig;
    D->run(h, 64); clearIn();
    std::vector<Ev> evs;
    const uint8_t* p = midiOut + sizeof(r3k_lv2::AtomSequence);
    const uint8_t* end = midiOut + sizeof(r3k_lv2::Atom) + o->atom.size;
    CHECK(o->atom.type == uSeq, "output is not an atom:Sequence");
    while (p < end) {
      auto* ev = reinterpret_cast<const r3k_lv2::AtomEvent*>(p); auto* d = reinterpret_cast<const uint8_t*>(ev + 1);
      CHECK(ev->body.type == uMidi && ev->body.size == 3 && d[0] == 0xB0, "bad event");
      evs.push_back({d[1], d[2]});
      p += sizeof(r3k_lv2::AtomEvent) + r3k_lv2::pad8(ev->body.size);
    }
    return evs;
  }
  std::vector<Ev> blocks(int n) { std::vector<Ev> all; for (int i = 0; i < n; ++i) for (auto e : block()) all.push_back(e); return all; }
};
static int find(const std::vector<Ev>& e, int cc) { for (auto x : e) if (x.cc == cc) return x.val; return -1; }
static int fine(const std::vector<Ev>& e, int cc) { int a = find(e, cc), b = find(e, cc + 32); return a < 0 || b < 0 ? -1 : (a << 7) | b; }

int main() {
  Rig r;
  auto e = r.block();
  CHECK(e.size() == 18, "dump on load: expected 18 messages (13 controls, 5 of them 14-bit), got %zu", e.size());
  CHECK(fine(e, 14) == 8192, "Pitch 1 = 0 st should be 8192 (centre of 14-bit), got %d", fine(e, 14));
  CHECK(find(e, 20) == 127 && find(e, 21) == 0, "STEP on / GLIDE off");
  CHECK(find(e, 27) == 0, "Classic engine off");
  CHECK(fine(e, 22) == int(std::lround(3000.0 / 19000.0 * 16383)), "Tone 4000 Hz");
  CHECK(find(e, 23) == int(std::lround((24.0 - 12.0) / 36.0 * 127)), "Buffer 24 ms");
  CHECK(r.block().empty(), "no messages when nothing changes");

  r.blocks(8);  // let the 10 ms gap after the dump pass
  r.ctl[2] = -4.0f; e = r.block();
  CHECK(e.size() == 2 && fine(e, 14) == int(std::lround(20.0 / 48.0 * 16383)), "Pitch 1 -4 st sends MSB+LSB");
  r.ctl[2] = -4.1f; e = r.block();
  CHECK(e.empty(), "a second change within 10 ms waits");
  e = r.blocks(8);
  CHECK(e.size() == 2 && fine(e, 14) == int(std::lround(19.9 / 48.0 * 16383)), "the waiting change goes out after 10 ms");

  r.ctl[12] = 1.0f; e = r.block();
  CHECK(find(e, 24) == 127, "Glide Up press is sent at once");
  r.ctl[12] = 0.0f; e = r.block();
  CHECK(find(e, 24) == 0, "Glide Up release is sent at once");

  r.sendCc(26, 127); e = r.block();
  CHECK(e.size() == 18, "resync request (CC 26) sends every control, got %zu", e.size());
  r.ctl[20] = 1.0f; e = r.block();
  CHECK(e.size() == 1 && find(e, 27) == 127, "the engine switch is sent at once");
  r.ctl[20] = 0.0f; r.block();
  r.sendCc(28, 127); CHECK(r.block().empty(), "other CCs are ignored");

  // Remote: the output equals the input, with the shifter skipped.
  r.ctl[2] = -12.0f; r.ctl[14] = 1.0f; r.blocks(40);
  bool same = true; for (int b = 0; b < 20; ++b) { r.block(0.25f); for (float x : r.out) if (x != 0.25f) same = false; }
  CHECK(same, "Remote passes the input straight through");
  r.ctl[14] = 0.0f; bool finite = true; for (int b = 0; b < 200; ++b) { r.block(0.25f * float(std::sin(b))); for (float x : r.out) if (!std::isfinite(x)) finite = false; }
  CHECK(finite, "leaving Remote resumes shifting cleanly");

  r.D->cleanup(r.h);
  printf(fails ? "FAIL: %d checks\n" : "PASS\n", fails);
  return fails ? 1 : 0;
}
