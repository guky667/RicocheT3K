// RicocheT3K for Bela Gem Stereo: the same pitch shifter as the MOD Dwarf plugin, controlled over MIDI.
// Guitar into input 1 (left), shifted signal on both outputs. Every control follows the Dwarf
// plugin's MIDI CCs (see R3kMidiMap.h); the Gem asks for a full resync (CC 26) whenever a MIDI
// device appears, so it picks up the Dwarf's settings at boot and after a replug.
//
// Layout: R3kEngine.h   the DSP, generated from src/engine.cpp (never edit it here)
//         R3kControls.h the 12 controls and their mapping to the engine (no Bela, no MIDI)
//         R3kMidiMap.h  the CC map, 14-bit pairing and rate-limited MIDI out (no Bela)
//         render.cpp    Bela glue only: audio, MIDI ports, hot-plug scan
// A future screen + gamepad panel is one more surface calling gControls.set(id, v, Source::Local);
// those changes go back out over MIDI so the Dwarf can show them.
// Copyright (c) 2026 guky667, Gemini & Claude. SPDX-License-Identifier: MIT
#include <Bela.h>
#include <libraries/Midi/Midi.h>
#include <alsa/asoundlib.h>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <unistd.h>
#include <vector>
#include "R3kEngine.h"
#include "R3kControls.h"
#include "R3kMidiMap.h"

namespace {
constexpr int kInputChannel = 0;  // guitar goes into input 1 (left)
constexpr int kMaxPorts = 8;
constexpr unsigned kScanMs = 1000;

r3k::PitchShift gShift;
r3k::Controls gControls;
r3k::CcReceiver gRx;
r3k::CcSender gTx;
std::vector<float> gBuf;
int64_t gClock = 0;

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
}  // namespace

bool setup(BelaContext* context, void*) {
  if (context->audioInChannels <= unsigned(kInputChannel) || context->audioOutChannels < 1) {
    std::fprintf(stderr, "RicocheT3K: needs an audio input and output\n");
    return false;
  }
  gShift.prepare(context->audioSampleRate);
  gTx.setRate(context->audioSampleRate);
  gBuf.assign(context->audioFrames, 0.0f);
  std::printf("RicocheT3K: %.0f Hz, %u-frame blocks\n", context->audioSampleRate, unsigned(context->audioFrames));
  scanPorts();  // devices already plugged in (the usual case)
  gScanTask = Bela_createAuxiliaryTask(scanLoop, 10, "r3k-midi-scan", nullptr);
  if (gScanTask) Bela_scheduleAuxiliaryTask(gScanTask);
  return true;
}

void render(BelaContext* context, void*) {
  const int nPorts = gNumPorts.load(std::memory_order_acquire);

  // MIDI in -> controls
  for (int i = 0; i < nPorts; ++i) {
    MidiParser* parser = gPorts[i].midi->getParser();
    if (!parser) continue;
    while (parser->numAvailableMessages() > 0) {
      MidiChannelMessage msg = parser->getNextChannelMessage();
      if (msg.getType() != kmmControlChange) continue;
      bool resync = false;
      gRx.onCc(msg.getChannel(), msg.getDataByte(0), msg.getDataByte(1), gControls, resync);
      if (resync) gTx.requestDump();
    }
  }
  // New device: ask it for every value (the Dwarf plugin answers CC 26 with a full dump).
  for (; gResyncedPorts < nPorts; ++gResyncedPorts) {
    const int port = gResyncedPorts;
    r3k::CcSender::sendResyncRequest([port](uint8_t s, uint8_t a, uint8_t b) { sendTo(port, s, a, b); });
  }
  // Changes made on the Gem itself (none until the panel exists) -> MIDI out to every device.
  gTx.poll(gControls, gClock, [nPorts](uint8_t s, uint8_t a, uint8_t b) {
    for (int i = 0; i < nPorts; ++i) sendTo(i, s, a, b);
  });

  // Audio: mono in, the same signal on every output.
  const unsigned n = context->audioFrames;
  for (unsigned f = 0; f < n; ++f) gBuf[f] = audioRead(context, int(f), kInputChannel);
  gShift.setParams(gControls.params());
  gShift.process(gBuf.data(), int(n));
  for (unsigned f = 0; f < n; ++f)
    for (unsigned ch = 0; ch < context->audioOutChannels; ++ch) audioWrite(context, int(f), int(ch), gBuf[f]);
  gClock += n;
}

void cleanup(BelaContext*, void*) {
  const int n = gNumPorts.load(std::memory_order_acquire);
  for (int i = 0; i < n; ++i) delete gPorts[i].midi;
  gNumPorts.store(0);
}
