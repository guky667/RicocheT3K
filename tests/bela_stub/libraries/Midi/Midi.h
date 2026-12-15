// Compile-check stub of BelaPlatform/Bela libraries/Midi/Midi.h (same signatures, no implementation).
#pragma once
#include <Bela.h>
typedef unsigned char midi_byte_t;
enum MidiMessageType { kmmNoteOff = 0, kmmNoteOn, kmmPolyphonicKeyPressure, kmmControlChange, kmmProgramChange,
                       kmmChannelPressure, kmmPitchBend, kmmSystem, kmmNone, kmmAny };
class MidiChannelMessage {
 public:
  MidiMessageType getType() const;
  int getChannel() const;
  midi_byte_t getDataByte(unsigned int index) const;
};
class MidiParser {
 public:
  int numAvailableMessages();
  MidiChannelMessage getNextChannelMessage();
};
class Midi {
 public:
  Midi();
  virtual ~Midi();
  void enableParser(bool enable);
  MidiParser* getParser();
  int readFrom(const char* port);
  int writeTo(const char* port);
  int writeMessage(midi_byte_t statusCode, midi_byte_t channel, midi_byte_t dataByte1, midi_byte_t dataByte2);
};
