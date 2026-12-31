// RicocheT3K for Bela Gem Stereo: the same pitch shifter as the MOD Dwarf plugin.
// Guitar into input 1 (left); both pitches, mixed to mono, on output 1 (left). Output 2 stays silent. Control is one-way and comes from
// ONE source at a time, picked on the panel's GEM page:
//   MIDI  the Dwarf plugin's CCs (R3kMidiMap.h). The Gem sends CC 26 whenever a MIDI device
//         appears (or on RESYNC), and the Dwarf answers with every value.
//   PAD   the front panel (R3kPanel.h): a 128x64 OLED and the Mini I2C Gamepad. MIDI in is ignored.
// Without a gamepad attached it follows the Dwarf, whatever Source says.
//
// Layout: R3kEngine.h   the DSP, copied from the Dwarf plugin on main (never edit it here)
//         R3kControls.h the 13 controls and their mapping to the engine
//         R3kMidiMap.h  the CC map and 14-bit pairing
//         R3kPanel.h    panel pages, buttons and screen drawing   R3kGfx.h  framebuffer + font
//         R3kI2c.h      OLED and gamepad drivers (i2c-dev)       R3kSettings.h  saved panel settings
//         render.cpp    Bela glue: audio, MIDI ports, the panel thread
// Threads: the audio thread owns the engine and MIDI in; the panel thread owns I2C and the screen.
// They share only the atomics in gShared.
// Copyright (c) 2026 guky667, Gemini & Claude. SPDX-License-Identifier: MIT
#include <Bela.h>
#include <libraries/Midi/Midi.h>
#include <alsa/asoundlib.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>
#include "R3kEngine.h"
#include "R3kControls.h"
#include "R3kMidiMap.h"
#include "R3kPanel.h"
#include "R3kI2c.h"
#include "R3kSettings.h"

namespace {
constexpr int kInputChannel = 0;  // guitar goes into input 1 (left)
constexpr int kMaxPorts = 8;
constexpr unsigned kScanMs = 1000;

r3k::PitchShift gShift;
r3k::Controls gControls;
r3k::CcReceiver gRx;
std::vector<float> gBuf;
bool gIdle = false;  // bypassed and faded out: audio passes straight through

const char* const kSettingsPath = "/root/RicocheT3K-panel.txt";

// Audio thread <-> panel thread. In MIDI mode the audio thread publishes the values it got from
// the Dwarf; in PAD mode the panel writes them and the audio thread reads them.
struct Shared {
  std::atomic<float> val[r3k::kNumCtl];
  std::atomic<bool> pad{true}, padOk{false}, bypass{false}, resync{false}, linked{false};
  // padOk: a gamepad is connected. Source = PAD with no gamepad still follows MIDI, so a Gem
  // without a panel (or with the pad unplugged) is never stuck.
  std::atomic<int> midiCtl{-1};        // last control the Dwarf changed...
  std::atomic<uint32_t> midiSeq{0};    // ...and a counter, for the panel's "TONE 3.1 KHZ" note
} gShared;
std::thread gPanelThread;
std::atomic<bool> gPanelStop{false};

// MIDI ports. The scanner (a low-priority auxiliary task) only ever appends: it fills a slot,
// then publishes it by bumping gNumPorts. The audio thread reads the slots below gNumPorts.
struct Port { Midi* midi; char name[32]; };
Port gPorts[kMaxPorts];
std::atomic<int> gNumPorts{0};
int gResyncedPorts = 0;  // audio thread: ports that already got our resync request
AuxiliaryTask gScanTask = nullptr;

bool known(const char* name) {
  const int n = gNumPorts.load(std::memory_order_acquire);
  for (int i = 0; i < n; ++i) if (std::strcmp(gPorts[i].name, name) == 0) return true;
  return false;
}

// Opens every ALSA raw MIDI port we have not opened yet (USB host, USB gadget, ...).
void scanPorts() {
  int card = -1;
  while (snd_card_next(&card) == 0 && card >= 0) {
    char ctlName[16]; std::snprintf(ctlName, sizeof ctlName, "hw:%d", card);
    snd_ctl_t* ctl = nullptr;
    if (snd_ctl_open(&ctl, ctlName, 0) < 0) continue;
    int dev = -1;
    while (snd_ctl_rawmidi_next_device(ctl, &dev) == 0 && dev >= 0) {
      snd_rawmidi_info_t* info; snd_rawmidi_info_alloca(&info);
      snd_rawmidi_info_set_device(info, unsigned(dev));
      unsigned subs = 0;
      for (snd_rawmidi_stream_t st : {SND_RAWMIDI_STREAM_INPUT, SND_RAWMIDI_STREAM_OUTPUT}) {
        snd_rawmidi_info_set_stream(info, st);
        if (snd_ctl_rawmidi_info(ctl, info) == 0) subs = std::max(subs, snd_rawmidi_info_get_subdevices_count(info));
      }
      for (unsigned sub = 0; sub < subs; ++sub) {
        const int n = gNumPorts.load(std::memory_order_acquire);
        if (n >= kMaxPorts) break;
        char name[32]; std::snprintf(name, sizeof name, "hw:%d,%d,%u", card, dev, sub);
        if (known(name)) continue;
        Midi* m = new Midi();
        const bool in = m->readFrom(name) > 0;
        const bool out = m->writeTo(name) > 0;
        if (!in && !out) { delete m; continue; }
        if (in) m->enableParser(true);
        gPorts[n].midi = m;
        std::snprintf(gPorts[n].name, sizeof gPorts[n].name, "%s", name);
        gNumPorts.store(n + 1, std::memory_order_release);
        std::printf("RicocheT3K: MIDI %s%s%s\n", name, in ? " in" : "", out ? " out" : "");
      }
    }
    snd_ctl_close(ctl);
  }
}

void scanLoop(void*) {
  while (!Bela_stopRequested()) {
    for (unsigned t = 0; t < kScanMs && !Bela_stopRequested(); t += 100) usleep(100000);
    if (!Bela_stopRequested()) scanPorts();
  }
}

void sendTo(int port, uint8_t s, uint8_t d1, uint8_t d2) { gPorts[port].midi->writeMessage(s, s & 15, d1, d2); }

// ---------------- panel thread ----------------
uint32_t nowMs() {
  using namespace std::chrono;
  return uint32_t(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

void saveSettings(const r3k::PanelState& st) {
  const std::string tmp = std::string(kSettingsPath) + ".tmp";
  FILE* f = std::fopen(tmp.c_str(), "w");
  if (!f) return;
  const std::string txt = r3k::settingsToText(st);
  const bool ok = std::fwrite(txt.data(), 1, txt.size(), f) == txt.size();
  std::fclose(f);
  if (ok) std::rename(tmp.c_str(), kSettingsPath);
}

void loadSettings() {
  r3k::PanelState st;
  for (int i = 0; i < r3k::kNumCtl; ++i) st.val[i] = r3k::kCtlInfo[i].def;
  st.pad = true;  // no file: the gamepad is in control (MIDI is followed while no gamepad is found)
  if (FILE* f = std::fopen(kSettingsPath, "r")) {
    char text[1024]; const size_t n = std::fread(text, 1, sizeof text - 1, f); text[n] = 0;
    std::fclose(f);
    r3k::settingsFromText(text, st);
  }
  for (int i = 0; i < r3k::kNumCtl; ++i) { gShared.val[i].store(st.val[i]); gControls.set(i, st.val[i]); }
  gShared.pad.store(st.pad);
}

void panelLoop() {
  r3k::Oled oled; r3k::Gamepad pad; r3k::Panel panel; r3k::Frame fb;
  uint32_t lastScan = 0, saveAt = 0, seenSeq = gShared.midiSeq.load();
  bool found = false;
  std::string lastReport;
  panel.wake(nowMs());
  while (!gPanelStop.load()) {
    const uint32_t ms = nowMs();
    if ((!oled.ok() || !pad.ok()) && ms - lastScan > 2000) {  // at start, and after an unplug
      lastScan = ms;
      const std::string report = r3k::findPanel(oled, pad);
      if (report != lastReport) {  // print what the scan saw whenever it changes
        lastReport = report;
        std::printf("RicocheT3K: I2C scan:%s\n", report.c_str());
      }
      if ((oled.ok() || pad.ok()) && !found) {
        found = true;
        std::printf("RicocheT3K: panel found (OLED %s, gamepad %s)\n", oled.ok() ? "yes" : "no", pad.ok() ? "yes" : "no");
      }
    }
    if (!oled.ok() && !pad.ok()) { usleep(100000); continue; }

    r3k::PanelState st;
    for (int i = 0; i < r3k::kNumCtl; ++i) st.val[i] = gShared.val[i].load(std::memory_order_relaxed);
    st.pad = gShared.pad.load(); st.bypass = gShared.bypass.load(); st.linked = gShared.linked.load();

    uint32_t held = 0;
    if (pad.ok()) { const int64_t r = pad.read(); if (r < 0) pad.close(); else held = uint32_t(r); }
    gShared.padOk.store(pad.ok());
    const bool wasPad = st.pad;
    const r3k::Panel::Out out = panel.update(ms, held, st);
    if (out.changed) {
      if (st.pad && wasPad) for (int i = 0; i < r3k::kNumCtl; ++i) gShared.val[i].store(st.val[i], std::memory_order_relaxed);
      gShared.bypass.store(st.bypass);
      gShared.pad.store(st.pad);
      saveAt = ms + 2000;  // save once the knob-twiddling stops
    }
    if (out.resync) gShared.resync.store(true);
    const uint32_t seq = gShared.midiSeq.load();
    if (seq != seenSeq) {
      seenSeq = seq;
      const int id = gShared.midiCtl.load();
      if (id >= 0 && !st.pad) { panel.midiChanged(id, st, ms); panel.wake(ms); }
    }
    if (saveAt && int32_t(ms - saveAt) >= 0) { saveAt = 0; saveSettings(st); }

    if (oled.ok()) {
      panel.draw(fb, st, ms);
      if (!oled.brightness(panel.brightness(ms)) || !oled.show(fb)) oled.close();
    }
    usleep(10000);
  }
  // leave the screen dark
  if (oled.ok()) oled.brightness(0);
}
}  // namespace

bool setup(BelaContext* context, void*) {
  if (context->audioInChannels <= unsigned(kInputChannel) || context->audioOutChannels < 1) {
    std::fprintf(stderr, "RicocheT3K: needs an audio input and output\n");
    return false;
  }
  gShift.prepare(context->audioSampleRate);
  gBuf.assign(context->audioFrames, 0.0f);
  loadSettings();
  std::printf("RicocheT3K: %.0f Hz, %u-frame blocks, control from %s\n", context->audioSampleRate,
              unsigned(context->audioFrames), gShared.pad.load() ? "the gamepad (MIDI until one is found)" : "MIDI (Dwarf)");
  scanPorts();  // devices already plugged in (the usual case)
  gScanTask = Bela_createAuxiliaryTask(scanLoop, 10, "r3k-midi-scan", nullptr);
  if (gScanTask) Bela_scheduleAuxiliaryTask(gScanTask);
  gPanelThread = std::thread(panelLoop);  // plain Linux thread: I2C never touches the audio thread
  return true;
}

void render(BelaContext* context, void*) {
  const int nPorts = gNumPorts.load(std::memory_order_acquire);
  const bool pad = gShared.pad.load(std::memory_order_relaxed) && gShared.padOk.load(std::memory_order_relaxed);
  gShared.linked.store(nPorts > 0, std::memory_order_relaxed);

  // MIDI in: applied in MIDI mode, drained and ignored in PAD mode
  for (int i = 0; i < nPorts; ++i) {
    MidiParser* parser = gPorts[i].midi->getParser();
    if (!parser) continue;
    while (parser->numAvailableMessages() > 0) {
      MidiChannelMessage msg = parser->getNextChannelMessage();
      if (pad || msg.getType() != kmmControlChange) continue;
      bool resync = false;  // the Dwarf never asks us; nothing to answer
      gRx.onCc(msg.getChannel(), msg.getDataByte(0), msg.getDataByte(1), gControls, resync);
    }
  }
  if (pad) {
    for (int i = 0; i < r3k::kNumCtl; ++i) gControls.set(i, gShared.val[i].load(std::memory_order_relaxed));
  } else {
    for (int i = 0; i < r3k::kNumCtl; ++i) {
      const float v = gControls.get(i);
      if (v != gShared.val[i].load(std::memory_order_relaxed)) {
        gShared.val[i].store(v, std::memory_order_relaxed);
        gShared.midiCtl.store(i, std::memory_order_relaxed);
        gShared.midiSeq.fetch_add(1, std::memory_order_release);
      }
    }
  }
  // Ask for every value: once per new device, and when the panel switches to MIDI or hits RESYNC
  const bool resyncAll = gShared.resync.exchange(false);
  for (int port = 0; port < nPorts; ++port) {
    if (port < gResyncedPorts && !resyncAll) continue;
    r3k::sendResyncRequest([port](uint8_t s, uint8_t a, uint8_t b) { sendTo(port, s, a, b); });
  }
  gResyncedPorts = nPorts;

  // Audio: mono in, mono out on the left output only (the engine mixes both pitches).
  // Bypass fades the engine out like the Dwarf's
  // Remote switch, then passes the input straight through until it is turned off again.
  const unsigned n = context->audioFrames;
  for (unsigned f = 0; f < n; ++f) gBuf[f] = audioRead(context, int(f), kInputChannel);
  const bool bypass = gShared.bypass.load(std::memory_order_relaxed);
  gShift.setParams(gControls.params(bypass));
  if (bypass && !gShift.isRunning()) gIdle = true;
  else {
    if (gIdle) { gShift.hardReset(); gIdle = false; }  // old history is stale
    gShift.process(gBuf.data(), int(n));
  }
  for (unsigned f = 0; f < n; ++f) {
    audioWrite(context, int(f), 0, gBuf[f]);
    for (unsigned ch = 1; ch < context->audioOutChannels; ++ch) audioWrite(context, int(f), int(ch), 0.0f);
  }
}

void cleanup(BelaContext*, void*) {
  gPanelStop.store(true);
  if (gPanelThread.joinable()) gPanelThread.join();
  const int n = gNumPorts.load(std::memory_order_acquire);
  for (int i = 0; i < n; ++i) delete gPorts[i].midi;
  gNumPorts.store(0);
}
