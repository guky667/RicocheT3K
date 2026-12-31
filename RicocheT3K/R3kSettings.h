// RicocheT3K for Bela Gem: the panel's settings file (Source and the gamepad's values), so a
// standalone Gem boots with the sound you left it on. Plain "key value" lines.
// Copyright (c) 2026 guky667, Gemini & Claude. SPDX-License-Identifier: MIT
#pragma once
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include "R3kPanel.h"

namespace r3k {

struct SettingKey { const char* key; int id; };
constexpr SettingKey kSettingKeys[] = {
  {"pitch1", kPitch1}, {"mix", kMix}, {"pitch2", kPitch2}, {"tone", kTone}, {"buffer", kBuffer}, {"step", kStep},
  {"classic", kClassic},
};

inline std::string settingsToText(const PanelState& st) {
  std::string s = "# RicocheT3K Gem panel settings\n";
  s += std::string("source ") + (st.pad ? "pad" : "midi") + "\n";
  char line[48];
  for (const SettingKey& k : kSettingKeys) { std::snprintf(line, sizeof line, "%s %.2f\n", k.key, st.val[k.id]); s += line; }
  return s;
}

// Returns false (and leaves st alone) if the text holds no known setting.
inline bool settingsFromText(const char* text, PanelState& st) {
  PanelState out = st; bool any = false;
  const char* p = text;
  while (*p) {
    char key[16] = "", val[16] = "";
    const char* eol = std::strchr(p, '\n'); if (!eol) eol = p + std::strlen(p);
    std::string line(p, size_t(eol - p));
    if (std::sscanf(line.c_str(), "%15s %15s", key, val) == 2 && key[0] != '#') {
      if (std::strcmp(key, "source") == 0) { out.pad = std::strcmp(val, "pad") == 0; any = true; }
      for (const SettingKey& k : kSettingKeys)
        if (std::strcmp(key, k.key) == 0) {
          const CtlInfo& c = kCtlInfo[k.id];
          float v = std::strtof(val, nullptr);
          if (c.toggle) v = v >= 0.5f ? 1.0f : 0.0f;
          out.val[k.id] = clampV(v, c.lo, c.hi); any = true;
        }
    }
    p = *eol ? eol + 1 : eol;
  }
  if (any) st = out;
  return any;
}

}  // namespace r3k
