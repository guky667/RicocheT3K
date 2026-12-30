// RicocheT3K for Bela Gem: a 128x64 1-bit framebuffer in the SSD1306's own memory layout
// (8 pages of 128 bytes, one byte = 8 pixels stacked, LSB on top) and a small 5x7 pixel font
// drawn at 1x (labels, units) or 2x (values). Pure C++: the PC tests render it to PNG.
// Copyright (c) 2026 guky667, Gemini & Claude. SPDX-License-Identifier: MIT
#pragma once
#include <cstdint>
#include <cstring>

namespace r3k {

struct Frame {
  static constexpr int W = 128, H = 64;
  uint8_t buf[W * H / 8];
  void clear() { std::memset(buf, 0, sizeof buf); }
  void px(int x, int y, bool on) {
    if (x < 0 || x >= W || y < 0 || y >= H) return;
    uint8_t& b = buf[(y >> 3) * W + x];
    const uint8_t m = uint8_t(1u << (y & 7));
    b = on ? uint8_t(b | m) : uint8_t(b & ~m);
  }
  bool get(int x, int y) const { return (buf[(y >> 3) * W + x] >> (y & 7)) & 1; }
  void fill(int x, int y, int w, int h, bool on = true) {
    for (int j = y; j < y + h; ++j) for (int i = x; i < x + w; ++i) px(i, j, on);
  }
};

// 5x7 glyphs as 5 columns, LSB = top row. Only what the panel prints: digits, A-Z, + - . :
// The dot is one column wide so a fine pitch like "-23.8" still fits a 42-pixel column at 2x.
struct Glyph { char c; uint8_t col[5]; };
constexpr Glyph kFont[] = {
  {'0', {0x3E, 0x51, 0x49, 0x45, 0x3E}}, {'1', {0x00, 0x42, 0x7F, 0x40, 0x00}},
  {'2', {0x42, 0x61, 0x51, 0x49, 0x46}}, {'3', {0x21, 0x41, 0x45, 0x4B, 0x31}},
  {'4', {0x18, 0x14, 0x12, 0x7F, 0x10}}, {'5', {0x27, 0x45, 0x45, 0x45, 0x39}},
  {'6', {0x3C, 0x4A, 0x49, 0x49, 0x30}}, {'7', {0x01, 0x71, 0x09, 0x05, 0x03}},
  {'8', {0x36, 0x49, 0x49, 0x49, 0x36}}, {'9', {0x06, 0x49, 0x49, 0x29, 0x1E}},
  {'A', {0x7E, 0x11, 0x11, 0x11, 0x7E}}, {'B', {0x7F, 0x49, 0x49, 0x49, 0x36}},
  {'C', {0x3E, 0x41, 0x41, 0x41, 0x22}}, {'D', {0x7F, 0x41, 0x41, 0x22, 0x1C}},
  {'E', {0x7F, 0x49, 0x49, 0x49, 0x41}}, {'F', {0x7F, 0x09, 0x09, 0x09, 0x01}},
  {'G', {0x3E, 0x41, 0x49, 0x49, 0x7A}}, {'H', {0x7F, 0x08, 0x08, 0x08, 0x7F}},
  {'I', {0x00, 0x41, 0x7F, 0x41, 0x00}}, {'J', {0x20, 0x40, 0x41, 0x3F, 0x01}},
  {'K', {0x7F, 0x08, 0x14, 0x22, 0x41}}, {'L', {0x7F, 0x40, 0x40, 0x40, 0x40}},
  {'M', {0x7F, 0x02, 0x0C, 0x02, 0x7F}}, {'N', {0x7F, 0x04, 0x08, 0x10, 0x7F}},
  {'O', {0x3E, 0x41, 0x41, 0x41, 0x3E}}, {'P', {0x7F, 0x09, 0x09, 0x09, 0x06}},
  {'Q', {0x3E, 0x41, 0x51, 0x21, 0x5E}}, {'R', {0x7F, 0x09, 0x19, 0x29, 0x46}},
  {'S', {0x46, 0x49, 0x49, 0x49, 0x31}}, {'T', {0x01, 0x01, 0x7F, 0x01, 0x01}},
  {'U', {0x3F, 0x40, 0x40, 0x40, 0x3F}}, {'V', {0x1F, 0x20, 0x40, 0x20, 0x1F}},
  {'W', {0x3F, 0x40, 0x38, 0x40, 0x3F}}, {'X', {0x63, 0x14, 0x08, 0x14, 0x63}},
  {'Y', {0x07, 0x08, 0x70, 0x08, 0x07}}, {'Z', {0x61, 0x51, 0x49, 0x45, 0x43}},
  {'+', {0x08, 0x08, 0x3E, 0x08, 0x08}}, {'-', {0x08, 0x08, 0x08, 0x08, 0x08}},
  {'.', {0x40, 0x00, 0x00, 0x00, 0x00}}, {':', {0x36, 0x00, 0x00, 0x00, 0x00}},
};

inline const Glyph* glyph(char c) {
  for (const Glyph& g : kFont) if (g.c == c) return &g;
  return nullptr;
}
// Proportional: blank columns at both sides are trimmed, one column of space between letters.
inline void glyphSpan(const Glyph& g, int& first, int& last) {
  first = 0; last = 4;
  while (first < 4 && !g.col[first]) ++first;
  while (last > first && !g.col[last]) --last;
}
inline int textWidth(const char* s, int scale) {
  int w = 0;
  for (const char* p = s; *p; ++p) {
    const Glyph* g = glyph(*p);
    int adv = 3;  // space
    if (g) { int f, l; glyphSpan(*g, f, l); adv = l - f + 1; }
    w += adv + (p[1] ? 1 : 0);
  }
  return w * scale;
}
// Draws at (x, y) = top-left; on = the pixel colour of the letters.
inline void drawText(Frame& fb, int x, int y, const char* s, int scale, bool on = true) {
  for (const char* p = s; *p; ++p) {
    const Glyph* g = glyph(*p);
    if (!g) { x += 4 * scale; continue; }
    int f, l; glyphSpan(*g, f, l);
    for (int c = f; c <= l; ++c)
      for (int r = 0; r < 7; ++r)
        if ((g->col[c] >> r) & 1) fb.fill(x + (c - f) * scale, y + r * scale, scale, scale, on);
    x += (l - f + 2) * scale;
  }
}
inline void drawTextCentered(Frame& fb, int cx, int y, const char* s, int scale, bool on = true) {
  drawText(fb, cx - textWidth(s, scale) / 2, y, s, scale, on);
}

}  // namespace r3k
