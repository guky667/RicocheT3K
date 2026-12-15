// Compile-check stub: only the parts of Bela's API that bela/RicocheT3K/render.cpp uses, with the
// same signatures as BelaPlatform/Bela include/Bela.h. Not a Bela emulator.
#pragma once
#include <cstdint>
struct BelaContext {
  float* audioIn; float* audioOut;
  uint32_t audioFrames, audioInChannels, audioOutChannels;
  float audioSampleRate;
};
typedef void* AuxiliaryTask;
int Bela_stopRequested();
AuxiliaryTask Bela_createAuxiliaryTask(void (*callback)(void*), int priority, const char* name, void* arg = nullptr);
int Bela_scheduleAuxiliaryTask(AuxiliaryTask task);
bool setup(BelaContext* context, void* userData);
void render(BelaContext* context, void* userData);
void cleanup(BelaContext* context, void* userData);
// Interleaved, as Bela's default
static inline float audioRead(BelaContext* c, int frame, int ch) { return c->audioIn[frame * c->audioInChannels + ch]; }
static inline void audioWrite(BelaContext* c, int frame, int ch, float v) { c->audioOut[frame * c->audioOutChannels + ch] = v; }
