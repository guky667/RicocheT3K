// RicocheT3K for Bela Gem: I2C drivers for the front panel, over Linux i2c-dev (/dev/i2c-N).
//  - Adafruit Mini I2C Gamepad (seesaw, 0x50): 6 buttons read as one 32-bit GPIO word
//  - Adafruit 1.3" 128x64 OLED (SSD1306, 0x3D or 0x3C)
// Both sit on the STEMMA QT / Qwiic chain. Only the panel thread calls these, never the audio thread.
//
// Finding the bus: unless kPanelBus is set, every /dev/i2c-N is searched. The OLED is probed with
// one 0x00 byte, the gamepad with the seesaw's own HW_ID handshake. An address that the kernel's device tree already declares on a bus (a board or cape ID EEPROM,
// the audio codec) is skipped, so the gamepad's setup writes can never land in an EEPROM at 0x50.
// Copyright (c) 2026 guky667, Gemini & Claude. SPDX-License-Identifier: MIT
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <fcntl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include "R3kGfx.h"
#include "R3kPanel.h"

namespace r3k {

// Set to the Qwiic bus number (as in /dev/i2c-N) to skip the search.
constexpr int kPanelBus = -1;

// True if the device tree declares a device at this address (then it isn't ours).
inline bool declared(int bus, int addr) {
  char path[48]; std::snprintf(path, sizeof path, "/sys/bus/i2c/devices/%d-%04x", bus, addr);
  return access(path, F_OK) == 0;
}

class I2cDev {
 public:
  ~I2cDev() { close(); }
  bool open(int bus, int addr) {
    close();
    char path[24]; std::snprintf(path, sizeof path, "/dev/i2c-%d", bus);
    fd_ = ::open(path, O_RDWR);
    if (fd_ < 0) return false;
    if (ioctl(fd_, I2C_SLAVE, addr) < 0) { close(); return false; }
    bus_ = bus; addr_ = addr;
    return true;
  }
  void close() { if (fd_ >= 0) ::close(fd_); fd_ = -1; }
  bool ok() const { return fd_ >= 0; }
  bool write(const uint8_t* d, size_t n) { return fd_ >= 0 && ::write(fd_, d, n) == ssize_t(n); }
  bool read(uint8_t* d, size_t n) { return fd_ >= 0 && ::read(fd_, d, n) == ssize_t(n); }
  int bus() const { return bus_; }
  int addr() const { return addr_; }
  // Something answers at this address. A read probe for 0x50-0x5F (as i2cdetect does, it writes
  // nothing). Elsewhere one 0x00 byte is written: for the SSD1306 that is an empty command stream.
  // (No SMBus "quick" write: the AM62's i2c-omap driver doesn't support zero-length transfers.)
  static bool probe(int bus, int addr) {
    if (declared(bus, addr)) return false;
    I2cDev d;
    if (!d.open(bus, addr)) return false;
    if (addr >= 0x50 && addr <= 0x5F) { uint8_t b; return d.read(&b, 1); }
    const uint8_t z = 0x00;
    return d.write(&z, 1);
  }
 private:
  int fd_ = -1, bus_ = -1, addr_ = 0;
};

// Adafruit seesaw firmware on the Mini I2C Gamepad (learn.adafruit.com/gamepad-qt).
class Gamepad {
 public:
  static constexpr int kAddr = 0x50;
  // seesaw GPIO pins: Select 0, B 1, Y 2, A 5, X 6, Start 16 (buttons pull low when pressed)
  static constexpr uint32_t kMask = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 6) | (1u << 16);

  bool open(int bus) {
    // The seesaw doesn't answer a bare read, so it is found by its own handshake: STATUS/HW_ID,
    // which must come back as a known seesaw chip ID. Never on an address the system declares.
    if (declared(bus, kAddr) || !dev_.open(bus, kAddr)) return false;
    uint8_t id = 0;
    lastId_ = -1;
    if (!readReg(0x00, 0x01, &id, 1)) { dev_.close(); return false; }
    lastId_ = id;
    if (!seesawId(id)) { dev_.close(); return false; }
    // GPIO: inputs with pull-ups on the six button pins
    if (!writeMask(0x03) || !writeMask(0x0B) || !writeMask(0x05)) { dev_.close(); return false; }
    return true;
  }
  // SAMD09 (0x55), ATtiny806/807/816/817/1616/1617 (0x84-0x89), ATtiny1614 etc. (0x8A-0x8F)
  static bool seesawId(uint8_t id) { return id == 0x55 || (id >= 0x84 && id <= 0x8F); }
  // For the scan report: -1 = nothing answered at 0x50 on the last try, else the ID it gave.
  int lastId() const { return lastId_; }
  bool ok() const { return dev_.ok(); }
  int bus() const { return dev_.bus(); }
  // Returns the PadButton bits held now, or -1 if the read failed (unplugged).
  int64_t read() {
    uint8_t b[4];
    if (!readReg(0x01, 0x04, b, 4)) return -1;  // GPIO / BULK
    const uint32_t pins = (uint32_t(b[0]) << 24) | (uint32_t(b[1]) << 16) | (uint32_t(b[2]) << 8) | b[3];
    const uint32_t low = ~pins & kMask;  // pressed = low
    uint32_t held = 0;
    if (low & (1u << 16)) held |= kBtnStart;
    if (low & (1u << 0)) held |= kBtnSelect;
    if (low & (1u << 6)) held |= kBtnX;
    if (low & (1u << 2)) held |= kBtnY;
    if (low & (1u << 5)) held |= kBtnA;
    if (low & (1u << 1)) held |= kBtnB;
    return held;
  }
  void close() { dev_.close(); }

 private:
  bool writeMask(uint8_t fn) {
    const uint8_t d[6] = {0x01, fn, uint8_t(kMask >> 24), uint8_t(kMask >> 16), uint8_t(kMask >> 8), uint8_t(kMask)};
    return dev_.write(d, sizeof d);
  }
  bool readReg(uint8_t base, uint8_t fn, uint8_t* out, size_t n) {
    const uint8_t r[2] = {base, fn};
    if (!dev_.write(r, 2)) return false;
    usleep(300);  // seesaw needs a moment between the register write and the read
    return dev_.read(out, n);
  }
  I2cDev dev_;
  int lastId_ = -1;
};

// SSD1306 128x64 over I2C. Frame's memory layout is the controller's own, so a frame goes out as is.
class Oled {
 public:
  bool open(int bus) {
    for (int addr : {0x3D, 0x3C}) {
      if (!I2cDev::probe(bus, addr) || !dev_.open(bus, addr)) continue;
      static const uint8_t kInit[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x00,  // off, clock, 64 rows, charge pump, horizontal addressing
        0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x2E, 0xAF};
      if (cmds(kInit, sizeof kInit)) { level_ = 2; sent_ = false; return true; }
      dev_.close();
    }
    return false;
  }
  bool ok() const { return dev_.ok(); }
  int bus() const { return dev_.bus(); }
  void close() { dev_.close(); }
  // Sends the frame only if it changed. About 1 KB: ~25 ms at 400 kHz, ~95 ms at 100 kHz.
  bool show(const Frame& fb) {
    if (sent_ && std::memcmp(fb.buf, last_.buf, sizeof fb.buf) == 0) return true;
    static const uint8_t kWin[] = {0x21, 0x00, 0x7F, 0x22, 0x00, 0x07};
    if (!cmds(kWin, sizeof kWin)) return false;
    uint8_t chunk[33]; chunk[0] = 0x40;
    for (size_t i = 0; i < sizeof fb.buf; i += 32) {
      std::memcpy(chunk + 1, fb.buf + i, 32);
      if (!dev_.write(chunk, sizeof chunk)) return false;
    }
    last_ = fb; sent_ = true;
    return true;
  }
  // 2 = full, 1 = dimmed, 0 = display off
  bool brightness(int level) {
    if (level == level_) return true;
    level_ = level;
    if (level == 0) { const uint8_t c[] = {0xAE}; return cmds(c, 1); }
    const uint8_t c[] = {0x81, uint8_t(level == 2 ? 0xCF : 0x08), 0xAF};
    return cmds(c, sizeof c);
  }

 private:
  bool cmds(const uint8_t* c, size_t n) {
    uint8_t b[32]; b[0] = 0x00;
    if (n > sizeof b - 1) return false;
    std::memcpy(b + 1, c, n);
    return dev_.write(b, n + 1);
  }
  I2cDev dev_;
  Frame last_;
  bool sent_ = false;
  int level_ = 2;
};

// Finds the panel ("+PAD" in the report = the gamepad answered its handshake): the bus where the OLED and/or the gamepad answer (both, normally: one chain).
// Returns a one-line report of what each bus showed, for the console.
inline std::string findPanel(Oled& oled, Gamepad& pad) {
  std::string report;
  const int first = kPanelBus >= 0 ? kPanelBus : 0, last = kPanelBus >= 0 ? kPanelBus : 15;
  for (int bus = first; bus <= last && !(oled.ok() && pad.ok()); ++bus) {
    char path[24]; std::snprintf(path, sizeof path, "/dev/i2c-%d", bus);
    if (access(path, F_OK) != 0) continue;
    if (access(path, R_OK | W_OK) != 0) { report += " i2c-" + std::to_string(bus) + ":no-access"; continue; }
    if (!oled.ok()) oled.open(bus);
    if (!pad.ok()) pad.open(bus);
    report += " i2c-" + std::to_string(bus) + ":";
    std::string seen;
    for (int a : {0x3C, 0x3D}) {
      char h[8]; std::snprintf(h, sizeof h, "%02x", a);
      if (declared(bus, a)) seen += std::string(seen.empty() ? "" : ",") + h + "(system)";
      else if (I2cDev::probe(bus, a)) seen += std::string(seen.empty() ? "" : ",") + h;
    }
    if (declared(bus, Gamepad::kAddr)) seen += std::string(seen.empty() ? "" : ",") + "50(system)";
    else if (!pad.ok() && pad.lastId() >= 0) {  // something at 0x50 that isn't a seesaw
      char h[16]; std::snprintf(h, sizeof h, "50(id %02x)", pad.lastId());
      seen += std::string(seen.empty() ? "" : ",") + h;
    }
    report += seen.empty() ? "nothing" : seen;
    if (oled.ok() && oled.bus() == bus) report += "+OLED";
    if (pad.ok() && pad.bus() == bus) report += "+PAD";
  }
  return report.empty() ? " no /dev/i2c-* buses" : report;
}

}  // namespace r3k
