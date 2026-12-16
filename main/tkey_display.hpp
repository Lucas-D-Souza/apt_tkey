#pragma once

#include <cstdint>

namespace tkey_disp {

struct StatusView {
    const char *mode_tag;   // "PAD", "SSH", "PAR"
    uint32_t    mode_hex;   // Cor de destaque da badge
    const char *link_text;  // Ex.: "NES OK", "SCAN CH6", "SEM PAR"
    uint32_t    link_hex;
    const char *right_text; // Ex.: "W:84%", "SH SY", "CH:1"
    bool        key_bl_on;
};

bool init(void);
void set_backlight(uint8_t percent);
void update(const StatusView &st);
void tick(void);

} // namespace tkey_disp