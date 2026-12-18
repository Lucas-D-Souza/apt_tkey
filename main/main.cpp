#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstring>

#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "apt_ctrl_proto.h"
#include "tkey_display.hpp"

namespace {

constexpr int kCols = 5;
constexpr int kRows = 7;

constexpr gpio_num_t kColPins[kCols] = {
    GPIO_NUM_1, GPIO_NUM_4, GPIO_NUM_5, GPIO_NUM_19, GPIO_NUM_13
};
constexpr gpio_num_t kRowPins[kRows] = {
    GPIO_NUM_0, GPIO_NUM_3, GPIO_NUM_18, GPIO_NUM_12, GPIO_NUM_11, GPIO_NUM_6, GPIO_NUM_7
};
constexpr gpio_num_t kPinKeyBl = GPIO_NUM_9;

constexpr const char *kNvsNs = "tkey_cfg";
constexpr uint8_t kBcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

constexpr int64_t kLinkTimeoutUs  = 4000000LL;  // 4 s sem telemetria -> busca canal
constexpr int64_t kDimTimeoutUs   = 25000000LL; // 25 s ocioso -> apaga visor e LEDs
constexpr int64_t kFastScanDurUs  = 15000000LL; // 15 s de busca rapida antes do standby economico
constexpr int64_t kRepeatDelayUs  = 380000LL;   // Inicio do auto-repeat no modo SSH
constexpr int64_t kRepeatRateUs   = 65000LL;    // Velocidade do auto-repeat (~15 Hz)

// Mapas de teclas [col][row] (0 = tecla especial)
constexpr char kBaseMap[kCols][kRows] = {
    {'q', 'w',  0,  'a',  0,  ' ',  0 }, // col 0: [2]=SYM, [4]=ALT, [6]=MIC (CTRL no SSH)
    {'e', 's', 'd', 'p', 'x', 'z',  0 }, // col 1: [6]=LSHIFT
    {'r', 'g', 't',  0,  'v', 'c', 'f'}, // col 2: [3]=RSHIFT
    {'u', 'h', 'y',  0,  'b', 'n', 'j'}, // col 3: [3]=ENTER
    {'o', 'l', 'i',  0,  '$', 'm', 'k'}, // col 4: [3]=BKSP
};

constexpr char kSymMap[kCols][kRows] = {
    {'#', '1',  0,  '*',  0,  ' ', '0'},
    {'2', '4', '5', '@', '8', '7',  0 },
    {'3', '/', '(',  0,  '?', '9', '6'},
    {'_', ':', ')',  0,  '!', ',', ';'},
    {'+', '"', '-',  0,  '$', '.', '\''},
};

struct SavedWatch {
    uint8_t valid;
    uint8_t mac[6];
    uint8_t channel;
};

enum class KeyMode : uint8_t { GAMEPAD = 0, KEYBOARD = 1 };

portMUX_TYPE s_mux       = portMUX_INITIALIZER_UNLOCKED;
SavedWatch   s_watch     = {};
KeyMode      s_mode      = KeyMode::GAMEPAD;
bool         s_key_bl_on = true;
uint8_t      s_cur_ch    = APT_CTRL_DEFAULT_CHANNEL;
uint8_t      s_seq       = 0;

// Estado compartilhado com callback ESP-NOW
std::atomic<int64_t> s_last_rx_us{0};
std::atomic<int64_t> s_pair_until_us{0};
std::atomic<bool>    s_pair_done_flag{false};
std::atomic<bool>    s_ui_dirty{true};

uint8_t s_new_watch_mac[6] = {};
uint8_t s_new_watch_ch     = APT_CTRL_DEFAULT_CHANNEL;
uint8_t s_watch_batt       = 255;
uint8_t s_watch_mode       = 0;
bool    s_watch_paused     = false;
char    s_watch_tag[8]     = "";

// ============================================================
// NVS & ESP-NOW
// ============================================================
void load_watch_from_nvs(void)
{
    memset(&s_watch, 0, sizeof(s_watch));
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READONLY, &h) != ESP_OK) return;
    size_t sz = sizeof(s_watch);
    if (nvs_get_blob(h, "watch", &s_watch, &sz) != ESP_OK || s_watch.valid != 1) {
        memset(&s_watch, 0, sizeof(s_watch));
    }
    nvs_close(h);
}

void save_watch_to_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(kNvsNs, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "watch", &s_watch, sizeof(s_watch));
    nvs_commit(h);
    nvs_close(h);
}

void ensure_peer(const uint8_t *mac)
{
    if (esp_now_is_peer_exist(mac)) return;
    esp_now_peer_info_t pi = {};
    memcpy(pi.peer_addr, mac, 6);
    pi.channel = 0; // Acompanha esp_wifi_set_channel()
    pi.ifidx   = WIFI_IF_STA;
    pi.encrypt = false;
    esp_now_add_peer(&pi);
}

void set_radio_channel(uint8_t ch)
{
    if (ch < 1 || ch > 13) ch = APT_CTRL_DEFAULT_CHANNEL;
    s_cur_ch = ch;
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
}

void on_espnow_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (!info || !info->src_addr || !data || len < static_cast<int>(sizeof(apt_pkt_hdr_t))) {
        return;
    }

    const auto *hdr = reinterpret_cast<const apt_pkt_hdr_t *>(data);
    if (hdr->magic[0] != APT_CTRL_MAGIC_0 ||
        hdr->magic[1] != APT_CTRL_MAGIC_1 ||
        hdr->version != APT_CTRL_PROTO_VER) {
        return;
    }

    int64_t now_us = esp_timer_get_time();

    if (hdr->type == APT_PKT_PAIR_ACK && len >= static_cast<int>(sizeof(apt_pkt_telemetry_t))) {
        if (now_us <= s_pair_until_us.load(std::memory_order_relaxed)) {
            const auto *t = reinterpret_cast<const apt_pkt_telemetry_t *>(data);
            portENTER_CRITICAL(&s_mux);
            memcpy(s_new_watch_mac, info->src_addr, 6);
            s_new_watch_ch = (t->channel >= 1 && t->channel <= 13) ? t->channel : s_cur_ch;
            s_watch_batt   = t->watch_batt;
            s_watch_mode   = t->watch_mode;
            s_watch_paused = (t->flags & 0x01) != 0;
            memcpy(s_watch_tag, t->app_tag, sizeof(s_watch_tag));
            s_watch_tag[sizeof(s_watch_tag) - 1] = '\0';
            portEXIT_CRITICAL(&s_mux);
            s_last_rx_us.store(now_us, std::memory_order_relaxed);
            s_pair_until_us.store(0, std::memory_order_relaxed);
            s_pair_done_flag.store(true, std::memory_order_release);
            s_ui_dirty.store(true, std::memory_order_relaxed);
        }
        return;
    }

    if (hdr->type == APT_PKT_TELEMETRY && len >= static_cast<int>(sizeof(apt_pkt_telemetry_t))) {
        if (!s_watch.valid || memcmp(info->src_addr, s_watch.mac, 6) != 0) return;
        const auto *t = reinterpret_cast<const apt_pkt_telemetry_t *>(data);
        portENTER_CRITICAL(&s_mux);
        s_watch_batt   = t->watch_batt;
        s_watch_mode   = t->watch_mode;
        s_watch_paused = (t->flags & 0x01) != 0;
        memcpy(s_watch_tag, t->app_tag, sizeof(s_watch_tag));
        s_watch_tag[sizeof(s_watch_tag) - 1] = '\0';
        portEXIT_CRITICAL(&s_mux);
        s_last_rx_us.store(now_us, std::memory_order_relaxed);
        s_ui_dirty.store(true, std::memory_order_relaxed);
    }
}

void init_espnow(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    load_watch_from_nvs();

    esp_netif_init();
    esp_event_loop_create_default();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_start();
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_max_tx_power(44); // 11 dBm: reduz aquecimento mantendo alcance amplo

    set_radio_channel(s_watch.valid ? s_watch.channel : APT_CTRL_DEFAULT_CHANNEL);

    esp_now_init();
    esp_now_register_recv_cb(on_espnow_recv);
    ensure_peer(kBcastMac);
    if (s_watch.valid) {
        ensure_peer(s_watch.mac);
    }
}

void send_pair_req(void)
{
    apt_pkt_pair_req_t pkt = {};
    pkt.hdr.magic[0] = APT_CTRL_MAGIC_0;
    pkt.hdr.magic[1] = APT_CTRL_MAGIC_1;
    pkt.hdr.version  = APT_CTRL_PROTO_VER;
    pkt.hdr.type     = APT_PKT_PAIR_REQ;
    pkt.dev_type     = APT_DEV_TKEYBOARD;
    pkt.batt_pct     = 255;
    strncpy(pkt.name, "T-Keyboard", sizeof(pkt.name) - 1);
    esp_now_send(kBcastMac, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
}

void send_ping(void)
{
    if (!s_watch.valid) return;
    apt_pkt_hdr_t pkt = {
        {APT_CTRL_MAGIC_0, APT_CTRL_MAGIC_1},
        APT_CTRL_PROTO_VER,
        APT_PKT_PING
    };
    esp_now_send(s_watch.mac, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
}

void send_gamepad(uint16_t buttons)
{
    if (!s_watch.valid) return;
    apt_pkt_gamepad_t pkt = {};
    pkt.hdr.magic[0] = APT_CTRL_MAGIC_0;
    pkt.hdr.magic[1] = APT_CTRL_MAGIC_1;
    pkt.hdr.version  = APT_CTRL_PROTO_VER;
    pkt.hdr.type     = APT_PKT_GAMEPAD;
    pkt.seq          = ++s_seq;
    pkt.dev_type     = APT_DEV_TKEYBOARD;
    pkt.buttons      = buttons;
    pkt.batt_pct     = 255;
    esp_now_send(s_watch.mac, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
}

void send_key_bytes(const uint8_t *bytes, uint8_t len)
{
    if (!s_watch.valid || len == 0) return;
    if (len > 16) len = 16;
    apt_pkt_key_t pkt = {};
    pkt.hdr.magic[0] = APT_CTRL_MAGIC_0;
    pkt.hdr.magic[1] = APT_CTRL_MAGIC_1;
    pkt.hdr.version  = APT_CTRL_PROTO_VER;
    pkt.hdr.type     = APT_PKT_KEY_EVENT;
    pkt.seq          = ++s_seq;
    pkt.len          = len;
    memcpy(pkt.data, bytes, len);
    esp_now_send(s_watch.mac, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
}

inline void send_key_str(const char *s)
{
    send_key_bytes(reinterpret_cast<const uint8_t *>(s), static_cast<uint8_t>(strlen(s)));
}

inline void send_key_byte(uint8_t b)
{
    send_key_bytes(&b, 1);
}

inline void set_key_backlight(bool on)
{
    // GPIO9 no T-Keyboard e ativo em nivel baixo (0 = LEDs acesos, 1 = apagados)
    gpio_set_level(kPinKeyBl, on ? 0 : 1);
}

// ============================================================
// MATRIZ DE TECLAS (VARREDURA OPEN-DRAIN SEM CURTO MULTI-KEY)
// ============================================================
void init_matrix_gpio(void)
{
    gpio_reset_pin(kPinKeyBl);
    gpio_config_t bl_cfg = {};
    bl_cfg.pin_bit_mask = (1ULL << kPinKeyBl);
    bl_cfg.mode         = GPIO_MODE_OUTPUT;
    gpio_config(&bl_cfg);
    set_key_backlight(s_key_bl_on);

    for (int c = 0; c < kCols; c++) {
        gpio_reset_pin(kColPins[c]);
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = (1ULL << kColPins[c]);
        cfg.mode         = GPIO_MODE_OUTPUT_OD;
        cfg.pull_up_en   = GPIO_PULLUP_DISABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        gpio_config(&cfg);
        gpio_set_level(kColPins[c], 1); // Alta impedancia
    }

    for (int r = 0; r < kRows; r++) {
        gpio_reset_pin(kRowPins[r]);
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = (1ULL << kRowPins[r]);
        cfg.mode         = GPIO_MODE_INPUT;
        cfg.pull_up_en   = GPIO_PULLUP_ENABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        gpio_config(&cfg);
    }
}

void scan_matrix(bool out[kCols][kRows])
{
    for (int c = 0; c < kCols; c++) {
        gpio_set_level(kColPins[c], 0);
        esp_rom_delay_us(35);
        for (int r = 0; r < kRows; r++) {
            out[c][r] = (gpio_get_level(kRowPins[r]) == 0);
        }
        gpio_set_level(kColPins[c], 1);
    }
}

uint16_t build_gamepad_mask(const bool k[kCols][kRows])
{
    uint16_t m = 0;
    // D-Pad na mao esquerda (WASD) + ombro L (Q)
    if (k[0][1]) m |= APT_BTN_UP;     // W
    if (k[1][1]) m |= APT_BTN_DOWN;   // S
    if (k[0][3]) m |= APT_BTN_LEFT;   // A
    if (k[1][2]) m |= APT_BTN_RIGHT;  // D
    if (k[0][0]) m |= APT_BTN_L;      // Q

    // Acao na mao direita (J/K/I/L) + ombro R (P)
    if (k[4][1]) m |= APT_BTN_A;      // L (Leste)
    if (k[4][6]) m |= APT_BTN_B;      // K (Sul)
    if (k[4][2]) m |= APT_BTN_X;      // I (Norte)
    if (k[3][6]) m |= APT_BTN_Y;      // J (Oeste)
    if (k[1][3]) m |= APT_BTN_R;      // P

    // Sistema
    if (k[3][3]) m |= APT_BTN_START;  // ENTER
    if (k[0][5]) m |= APT_BTN_SELECT; // SPACE
    if (k[4][3]) m |= APT_BTN_MENU;   // BACKSPACE
    return m;
}

bool handle_keyboard_press(int c, int r, bool shift, bool sym, bool alt, bool ctrl)
{
    // ENTER
    if (c == 3 && r == 3) {
        send_key_byte('\r');
        return true;
    }

    // BACKSPACE (ALT + BKSP = DEL)
    if (c == 4 && r == 3) {
        if (alt) send_key_str("\x1b[3~");
        else     send_key_byte(0x7F);
        return true;
    }

    // Camada CTRL real (MIC): Ctrl+A..Z e Ctrl+Space
    if (ctrl) {
        if (c == 0 && r == 5) { send_key_byte(0x00); return true; } // Ctrl+Space
        char base = kBaseMap[c][r];
        if (base >= 'a' && base <= 'z') {
            send_key_byte(static_cast<uint8_t>(base - 'a' + 1));
            return true;
        }
        return false;
    }

    // Camada ALT: navegacao VT100 + simbolos de shell que faltam no teclado fisico
    if (alt) {
        if (c == 0 && r == 1) { send_key_str("\x1b[A");  return true; } // W -> Up
        if (c == 1 && r == 1) { send_key_str("\x1b[B");  return true; } // S -> Down
        if (c == 0 && r == 3) { send_key_str("\x1b[D");  return true; } // A -> Left
        if (c == 1 && r == 2) { send_key_str("\x1b[C");  return true; } // D -> Right
        if (c == 0 && r == 0) { send_key_byte(0x1B);     return true; } // Q -> ESC
        if (c == 1 && r == 0) { send_key_byte('\t');     return true; } // E -> TAB
        if (c == 0 && r == 5) { send_key_byte('\t');     return true; } // Space -> TAB
        if (c == 3 && r == 1) { send_key_str("\x1b[H");  return true; } // H -> HOME
        if (c == 3 && r == 5) { send_key_str("\x1b[F");  return true; } // N -> END
        if (c == 3 && r == 0) { send_key_str("\x1b[5~"); return true; } // U -> PgUp
        if (c == 4 && r == 0) { send_key_str("\x1b[6~"); return true; } // O -> PgDn

        if (c == 4 && r == 1) { send_key_byte('|');  return true; } // L -> |
        if (c == 4 && r == 2) { send_key_byte('~');  return true; } // I -> ~
        if (c == 4 && r == 6) { send_key_byte('\\'); return true; } // K -> '\'
        if (c == 2 && r == 1) { send_key_byte('=');  return true; } // G -> =
        if (c == 1 && r == 5) { send_key_byte('<');  return true; } // Z -> <
        if (c == 1 && r == 4) { send_key_byte('>');  return true; } // X -> >
        if (c == 2 && r == 5) { send_key_byte('[');  return true; } // C -> [
        if (c == 2 && r == 4) { send_key_byte(']');  return true; } // V -> ]
        if (c == 2 && r == 2) { send_key_byte('{');  return true; } // T -> {
        if (c == 3 && r == 2) { send_key_byte('}');  return true; } // Y -> }
        if (c == 2 && r == 0) { send_key_byte('`');  return true; } // R -> `
        if (c == 2 && r == 6) { send_key_byte('&');  return true; } // F -> &
        if (c == 3 && r == 6) { send_key_byte('%');  return true; } // J -> %
        if (c == 4 && r == 4) { send_key_byte('^');  return true; } // $ -> ^
        return false;
    }

    // Camada SYM (numeros 0-9 e simbolos impressos) ou base (letras)
    char ch = sym ? kSymMap[c][r] : kBaseMap[c][r];
    if (ch == 0) return false;
    if (shift && !sym && ch >= 'a' && ch <= 'z') {
        ch = static_cast<char>(ch - 'a' + 'A');
    }
    send_key_byte(static_cast<uint8_t>(ch));
    return true;
}

void refresh_status_bar(bool shift, bool sym, bool alt, bool ctrl)
{
    int64_t now_us = esp_timer_get_time();
    bool pairing   = (now_us <= s_pair_until_us.load(std::memory_order_relaxed));
    int64_t last   = s_last_rx_us.load(std::memory_order_relaxed);
    bool linked    = s_watch.valid && last > 0 && (now_us - last) < kLinkTimeoutUs;

    uint8_t wbatt = 255;
    bool wpaused  = false;
    char wtag[8]  = {};
    portENTER_CRITICAL(&s_mux);
    wbatt   = s_watch_batt;
    wpaused = s_watch_paused;
    memcpy(wtag, s_watch_tag, sizeof(wtag));
    portEXIT_CRITICAL(&s_mux);

    char link_buf[24];
    char right_buf[24];
    tkey_disp::StatusView v = {};
    v.key_bl_on = s_key_bl_on;

    if (pairing) {
        v.mode_tag = "PAR";
        v.mode_hex = 0xD97706;
        snprintf(link_buf, sizeof(link_buf), "PAREAR CH:%u", (unsigned)s_cur_ch);
        v.link_hex = 0xFBBF24;
        snprintf(right_buf, sizeof(right_buf), "AGUARD. RELOGIO");
    } else {
        v.mode_tag = (s_mode == KeyMode::GAMEPAD) ? "PAD" : "SSH";
        v.mode_hex = (s_mode == KeyMode::GAMEPAD) ? 0x2563EB : 0x0891B2;

        if (!s_watch.valid) {
            snprintf(link_buf, sizeof(link_buf), "SEM PAR");
            v.link_hex = 0xF87171;
            snprintf(right_buf, sizeof(right_buf), "ALT+P P/ PAREAR");
        } else if (linked) {
            snprintf(link_buf, sizeof(link_buf), "%s %s",
                     wtag[0] ? wtag : "WATCH", wpaused ? "PAUSA" : "OK");
            v.link_hex = 0x4ADE80;
            if (s_mode == KeyMode::KEYBOARD && (ctrl || alt || sym || shift)) {
                snprintf(right_buf, sizeof(right_buf), "%s%s%s%s",
                         ctrl ? "CTRL " : "", alt ? "ALT " : "",
                         sym ? "SYM " : "", shift ? "SHF" : "");
            } else if (wbatt <= 100) {
                snprintf(right_buf, sizeof(right_buf), "REL:%u%%  CH:%u",
                         (unsigned)wbatt, (unsigned)s_cur_ch);
            } else {
                snprintf(right_buf, sizeof(right_buf), "LINK CH:%u", (unsigned)s_cur_ch);
            }
        } else {
            snprintf(link_buf, sizeof(link_buf), "BUSCA CH:%u", (unsigned)s_cur_ch);
            v.link_hex = 0x94A3B8;
            snprintf(right_buf, sizeof(right_buf), "ALT+M MODO");
        }
    }

    v.link_text  = link_buf;
    v.right_text = right_buf;
    tkey_disp::update(v);
}

} // namespace

extern "C" void app_main(void)
{
    init_matrix_gpio();
    init_espnow();
    tkey_disp::init();

    bool cur[kCols][kRows]  = {};
    bool prev[kCols][kRows] = {};

    uint16_t last_pad        = 0xFFFF;
    int64_t  last_pad_tx_us  = 0;
    int64_t  last_scan_us    = 0;
    int64_t  last_act_us     = esp_timer_get_time();
    bool     disp_dimmed     = false;
    bool     radio_low_pwr   = false;
    uint8_t  last_watch_mode = 0;

    // Estado de modificadores one-shot (toque curto) no modo SSH
    bool os_shift = false, os_sym = false, os_alt = false, os_ctrl = false;
    bool used_shift = false, used_sym = false, used_alt = false, used_ctrl = false;
    bool prev_shift = false, prev_sym = false, prev_alt = false, prev_ctrl = false;
    bool mic_as_zero = false;
    bool prev_mods[4] = {false, false, false, false};

    // Estado de auto-repeat no modo SSH
    int     rep_c = -1, rep_r = -1;
    int64_t rep_next_us = 0;

    refresh_status_bar(false, false, false, false);

    while (true) {
        int64_t now_us = esp_timer_get_time();

        // 1. Persiste novo pareamento concluido
        if (s_pair_done_flag.exchange(false)) {
            portENTER_CRITICAL(&s_mux);
            s_watch.valid   = 1;
            memcpy(s_watch.mac, s_new_watch_mac, 6);
            s_watch.channel = s_new_watch_ch;
            portEXIT_CRITICAL(&s_mux);
            save_watch_to_nvs();
            set_radio_channel(s_watch.channel);
            ensure_peer(s_watch.mac);
            s_ui_dirty.store(true);
        }

        // 1b. Troca automatica PAD <-> SSH conforme o app aberto no relogio
        uint8_t cur_watch_mode = 0;
        portENTER_CRITICAL(&s_mux);
        cur_watch_mode = s_watch_mode;
        portEXIT_CRITICAL(&s_mux);
        if (cur_watch_mode != 0 && cur_watch_mode != last_watch_mode) {
            last_watch_mode = cur_watch_mode;
            KeyMode desired = (cur_watch_mode == APT_WATCH_MODE_SSH)
                            ? KeyMode::KEYBOARD
                            : KeyMode::GAMEPAD;
            if (desired != s_mode) {
                s_mode = desired;
                if (s_mode == KeyMode::KEYBOARD) send_gamepad(0);
                os_shift = os_sym = os_alt = os_ctrl = false;
                rep_c = rep_r = -1;
                last_pad = 0xFFFF;
                s_ui_dirty.store(true);
            }
        }

        // 2. Varre matriz fisica (~125 Hz = 8 ms)
        scan_matrix(cur);

        bool any_change = false;
        for (int c = 0; c < kCols; c++) {
            for (int r = 0; r < kRows; r++) {
                if (cur[c][r] != prev[c][r]) any_change = true;
            }
        }

        if (any_change) {
            last_act_us = now_us;
            if (disp_dimmed) {
                tkey_disp::set_backlight(65);
                set_key_backlight(s_key_bl_on);
                disp_dimmed = false;
            }
        } else if (!disp_dimmed && (now_us - last_act_us) > kDimTimeoutUs) {
            tkey_disp::set_backlight(0);
            set_key_backlight(false);
            disp_dimmed = true;
        }

        bool sym_phys   = cur[0][2];
        bool alt_phys   = cur[0][4];
        bool shift_phys = cur[1][6] || cur[2][3];

        // No modo SSH, MIC ([0][6]) digita '0' se SYM estiver ativo; caso contrario e CTRL
        if (cur[0][6] && !prev[0][6]) {
            mic_as_zero = (s_mode == KeyMode::KEYBOARD) && (sym_phys || os_sym);
        } else if (!cur[0][6]) {
            mic_as_zero = false;
        }
        bool ctrl_phys = (s_mode == KeyMode::KEYBOARD) && cur[0][6] && !mic_as_zero;

        // 3. Atalhos globais do sistema (ALT segurado + tecla)
        bool consumed_hotkey = false;
        if (alt_phys) {
            if (cur[4][5] && !prev[4][5]) { // ALT + M: alterna PAD <-> SSH
                s_mode = (s_mode == KeyMode::GAMEPAD) ? KeyMode::KEYBOARD : KeyMode::GAMEPAD;
                if (s_mode == KeyMode::KEYBOARD) send_gamepad(0);
                os_shift = os_sym = os_alt = os_ctrl = false;
                used_alt = true;
                rep_c = rep_r = -1;
                last_pad = 0xFFFF;
                s_ui_dirty.store(true);
                consumed_hotkey = true;
            } else if (cur[1][3] && !prev[1][3]) { // ALT + P: pareamento 15 s
                s_pair_until_us.store(now_us + 15000000LL);
                set_radio_channel(APT_CTRL_DEFAULT_CHANNEL);
                os_shift = os_sym = os_alt = os_ctrl = false;
                used_alt = true;
                rep_c = rep_r = -1;
                s_ui_dirty.store(true);
                consumed_hotkey = true;
            } else if (cur[3][4] && !prev[3][4]) { // ALT + B: luz das teclas
                s_key_bl_on = !s_key_bl_on;
                set_key_backlight(s_key_bl_on);
                used_alt = true;
                s_ui_dirty.store(true);
                consumed_hotkey = true;
            }
        }

        // Controle de link e modo economico do radio quando desconectado
        int64_t last_rx = s_last_rx_us.load(std::memory_order_relaxed);
        bool pairing    = (now_us <= s_pair_until_us.load(std::memory_order_relaxed));
        bool linked     = s_watch.valid && last_rx > 0 && (now_us - last_rx) < kLinkTimeoutUs;
        bool want_low_pwr = !pairing && !linked && ((now_us - last_act_us) > kFastScanDurUs);
        if (want_low_pwr != radio_low_pwr) {
            radio_low_pwr = want_low_pwr;
            esp_wifi_set_ps(radio_low_pwr ? WIFI_PS_MIN_MODEM : WIFI_PS_NONE);
        }

        // 4. Transmissao conforme modo ativo (somente com link ativo para evitar aquecimento)
        if (!pairing && !consumed_hotkey && s_watch.valid) {
            if (s_mode == KeyMode::GAMEPAD) {
                if (linked) {
                    uint16_t pad = alt_phys ? 0 : build_gamepad_mask(cur);
                    if (pad != last_pad || (now_us - last_pad_tx_us) >= 150000LL) {
                        send_gamepad(pad);
                        last_pad       = pad;
                        last_pad_tx_us = now_us;
                    }
                }
            } else {
                // Reseta flags de "modificador usado" na borda de subida
                if (shift_phys && !prev_shift) used_shift = false;
                if (sym_phys   && !prev_sym)   used_sym   = false;
                if (alt_phys   && !prev_alt)   used_alt   = false;
                if (ctrl_phys  && !prev_ctrl)  used_ctrl  = false;

                bool eff_shift = shift_phys || os_shift;
                bool eff_sym   = sym_phys   || os_sym;
                bool eff_alt   = alt_phys   || os_alt;
                bool eff_ctrl  = ctrl_phys  || os_ctrl;

                for (int c = 0; c < kCols; c++) {
                    for (int r = 0; r < kRows; r++) {
                        if (cur[c][r] && !prev[c][r]) {
                            // Ignora os proprios modificadores (MIC so e ignorado quando age como CTRL)
                            if ((c == 0 && r == 2) || (c == 0 && r == 4) ||
                                (c == 1 && r == 6) || (c == 2 && r == 3) ||
                                (c == 0 && r == 6 && !mic_as_zero)) {
                                continue;
                            }

                            bool had_oneshot = (os_shift || os_sym || os_alt || os_ctrl);
                            if (linked) {
                                handle_keyboard_press(c, r, eff_shift, eff_sym, eff_alt, eff_ctrl);
                            }

                            if (shift_phys) used_shift = true;
                            if (sym_phys)   used_sym   = true;
                            if (alt_phys)   used_alt   = true;
                            if (ctrl_phys)  used_ctrl  = true;

                            // Consome one-shots apos a tecla digitada
                            if (had_oneshot) {
                                os_shift = os_sym = os_alt = os_ctrl = false;
                                s_ui_dirty.store(true);
                                rep_c = rep_r = -1;
                            } else {
                                rep_c = c;
                                rep_r = r;
                                rep_next_us = now_us + kRepeatDelayUs;
                            }
                        }
                    }
                }

                // Auto-repeat enquanto a ultima tecla continuar pressionada (otimo p/ setas e Backspace)
                if (rep_c >= 0 && rep_r >= 0) {
                    if (!cur[rep_c][rep_r]) {
                        rep_c = rep_r = -1;
                    } else if (linked && now_us >= rep_next_us) {
                        handle_keyboard_press(rep_c, rep_r, shift_phys, sym_phys, alt_phys, ctrl_phys);
                        rep_next_us = now_us + kRepeatRateUs;
                    }
                }

                // Toque curto (press + release sem outra tecla) alterna one-shot do modificador
                if (!shift_phys && prev_shift && !used_shift) { os_shift = !os_shift; s_ui_dirty.store(true); }
                if (!sym_phys   && prev_sym   && !used_sym)   { os_sym   = !os_sym;   s_ui_dirty.store(true); }
                if (!alt_phys   && prev_alt   && !used_alt)   { os_alt   = !os_alt;   s_ui_dirty.store(true); }
                if (!ctrl_phys  && prev_ctrl  && !used_ctrl)  { os_ctrl  = !os_ctrl;  s_ui_dirty.store(true); }

                // Heartbeat leve a cada 1s somente com link ativo
                if (linked && (now_us - last_pad_tx_us) >= 1000000LL) {
                    send_ping();
                    last_pad_tx_us = now_us;
                }
            }
        }

        prev_shift = shift_phys;
        prev_sym   = sym_phys;
        prev_alt   = alt_phys;
        prev_ctrl  = ctrl_phys;

        // 5. Varredura de canais (pareamento ou reconexao automatica com standby economico)
        if (pairing) {
            if ((now_us - last_scan_us) >= 120000LL) {
                send_pair_req();
                uint8_t next_ch = (s_cur_ch >= 13) ? 1 : static_cast<uint8_t>(s_cur_ch + 1);
                set_radio_channel(next_ch);
                last_scan_us = now_us;
                s_ui_dirty.store(true);
            }
        } else if (s_watch.valid && !linked) {
            int64_t scan_interval_us = radio_low_pwr ? 600000LL : 110000LL;
            if ((now_us - last_scan_us) >= scan_interval_us) {
                uint8_t next_ch = (s_cur_ch >= 13) ? 1 : static_cast<uint8_t>(s_cur_ch + 1);
                set_radio_channel(next_ch);
                send_ping();
                last_scan_us = now_us;
                s_ui_dirty.store(true);
            }
        }

        // 6. Atualiza a telinha 0.99" somente quando algo mudar
        bool ui_shift = shift_phys || os_shift;
        bool ui_sym   = sym_phys   || os_sym;
        bool ui_alt   = alt_phys   || os_alt;
        bool ui_ctrl  = ctrl_phys  || os_ctrl;

        if (s_mode == KeyMode::KEYBOARD &&
            (ui_shift != prev_mods[0] || ui_sym != prev_mods[1] ||
             ui_alt   != prev_mods[2] || ui_ctrl != prev_mods[3])) {
            prev_mods[0] = ui_shift;
            prev_mods[1] = ui_sym;
            prev_mods[2] = ui_alt;
            prev_mods[3] = ui_ctrl;
            s_ui_dirty.store(true);
        }

        if (s_ui_dirty.exchange(false)) {
            refresh_status_bar(ui_shift, ui_sym, ui_alt, ui_ctrl);
        } else {
            tkey_disp::tick();
        }

        memcpy(prev, cur, sizeof(cur));
        vTaskDelay(pdMS_TO_TICKS(8));
    }
}
