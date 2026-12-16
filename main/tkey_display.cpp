#include "tkey_display.hpp"

#include <cstring>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"

namespace tkey_disp {

namespace {

// Troque para 1 caso o visor apareca invertido em 180 graus
constexpr int kDispFlip = 0;

constexpr gpio_num_t kPinMosi = GPIO_NUM_10;
constexpr gpio_num_t kPinSclk = GPIO_NUM_20;
constexpr gpio_num_t kPinDc   = GPIO_NUM_2;
constexpr gpio_num_t kPinBl   = GPIO_NUM_8;

constexpr int kPhysW = 40;
constexpr int kPhysH = 160;
constexpr int kLogW  = 160;
constexpr int kLogH  = 40;

spi_device_handle_t s_spi      = nullptr;
uint16_t           *s_lv_buf   = nullptr;
uint16_t           *s_tx_buf   = nullptr;
lv_display_t       *s_disp     = nullptr;

lv_obj_t *s_badge_box = nullptr;
lv_obj_t *s_lbl_mode  = nullptr;
lv_obj_t *s_lbl_link  = nullptr;
lv_obj_t *s_lbl_right = nullptr;
lv_obj_t *s_dot_bl    = nullptr;

void spi_send_bytes(const uint8_t *data, size_t len, bool is_data)
{
    if (!s_spi || len == 0) return;
    gpio_set_level(kPinDc, is_data ? 1 : 0);

    spi_transaction_t t = {};
    t.length    = len * 8;
    t.tx_buffer = data;
    spi_device_polling_transmit(s_spi, &t);
}

void cmd(uint8_t c) { spi_send_bytes(&c, 1, false); }
void dat(uint8_t d) { spi_send_bytes(&d, 1, true); }

void lcd_init_sequence(void)
{
    // Tabela gerada do seu clone local em Etapa 1
#include "gc9d01n_init.inc"

    // MADCTL = MX | MY (0xC0), Sleep Out e Display On
    cmd(0x36);
    dat(0xC0);
    cmd(0x11);
    vTaskDelay(pdMS_TO_TICKS(150));
    cmd(0x29);
    vTaskDelay(pdMS_TO_TICKS(20));
}

void set_full_window(void)
{
    uint8_t xbuf[4] = {0x00, 0x00, 0x00, static_cast<uint8_t>(kPhysW - 1)};
    uint8_t ybuf[4] = {0x00, 0x00, 0x00, static_cast<uint8_t>(kPhysH - 1)};
    cmd(0x2A);
    spi_send_bytes(xbuf, 4, true);
    cmd(0x2B);
    spi_send_bytes(ybuf, 4, true);
    cmd(0x2C);
}

void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *, uint8_t *px_map)
{
    const auto *src = reinterpret_cast<const uint16_t *>(px_map);

    // Transpoe 160x40 (LE) -> 40x160 (BE) para o GC9D01N
    for (int py = 0; py < kPhysH; py++) {
        uint16_t *dst_row = s_tx_buf + py * kPhysW;
        for (int px = 0; px < kPhysW; px++) {
            int lx = kDispFlip ? (kLogW - 1 - py) : py;
            int ly = kDispFlip ? px : (kLogH - 1 - px);
            uint16_t c = src[ly * kLogW + lx];
            dst_row[px] = static_cast<uint16_t>((c >> 8) | (c << 8));
        }
    }

    set_full_window();
    spi_send_bytes(reinterpret_cast<const uint8_t *>(s_tx_buf),
                   static_cast<size_t>(kPhysW * kPhysH * 2), true);
    lv_display_flush_ready(disp);
}

void build_status_ui(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    // Badge esquerda: modo ativo (PAD / SSH / PAR)
    s_badge_box = lv_obj_create(scr);
    lv_obj_set_pos(s_badge_box, 2, 4);
    lv_obj_set_size(s_badge_box, 38, 32);
    lv_obj_set_style_radius(s_badge_box, 6, 0);
    lv_obj_set_style_bg_color(s_badge_box, lv_color_hex(0x2563EB), 0);
    lv_obj_set_style_border_width(s_badge_box, 0, 0);
    lv_obj_set_style_pad_all(s_badge_box, 0, 0);
    lv_obj_remove_flag(s_badge_box, LV_OBJ_FLAG_SCROLLABLE);

    s_lbl_mode = lv_label_create(s_badge_box);
    lv_label_set_text(s_lbl_mode, "PAD");
    lv_obj_set_style_text_font(s_lbl_mode, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_lbl_mode, lv_color_white(), 0);
    lv_obj_center(s_lbl_mode);

    // Linha superior direita: status do link / app no relogio
    s_lbl_link = lv_label_create(scr);
    lv_label_set_text(s_lbl_link, "INICIANDO...");
    lv_obj_set_style_text_font(s_lbl_link, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_link, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_pos(s_lbl_link, 44, 3);

    // Linha inferior direita: bateria do relogio / modificadores
    s_lbl_right = lv_label_create(scr);
    lv_label_set_text(s_lbl_right, "ALT+P PAREAR");
    lv_obj_set_style_text_font(s_lbl_right, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_lbl_right, lv_color_hex(0x94A3B8), 0);
    lv_obj_set_pos(s_lbl_right, 44, 22);

    // Indicador de backlight das teclas (ponto amarelo no canto)
    s_dot_bl = lv_obj_create(scr);
    lv_obj_set_size(s_dot_bl, 6, 6);
    lv_obj_set_pos(s_dot_bl, 151, 5);
    lv_obj_set_style_radius(s_dot_bl, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_dot_bl, lv_color_hex(0xFACC15), 0);
    lv_obj_set_style_border_width(s_dot_bl, 0, 0);
}

} // namespace

bool init(void)
{
    gpio_reset_pin(kPinDc);
    gpio_reset_pin(kPinBl);
    gpio_reset_pin(kPinMosi);
    gpio_reset_pin(kPinSclk);

    gpio_config_t dc_cfg = {};
    dc_cfg.pin_bit_mask = (1ULL << kPinDc);
    dc_cfg.mode         = GPIO_MODE_OUTPUT;
    gpio_config(&dc_cfg);

    // PWM para brilho do display
    ledc_timer_config_t tcfg = {};
    tcfg.speed_mode      = LEDC_LOW_SPEED_MODE;
    tcfg.duty_resolution = LEDC_TIMER_10_BIT;
    tcfg.timer_num       = LEDC_TIMER_0;
    tcfg.freq_hz         = 1000;
    tcfg.clk_cfg         = LEDC_AUTO_CLK;
    ledc_timer_config(&tcfg);

    ledc_channel_config_t ccfg = {};
    ccfg.gpio_num   = kPinBl;
    ccfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ccfg.channel    = LEDC_CHANNEL_0;
    ccfg.timer_sel  = LEDC_TIMER_0;
    ccfg.duty       = 0;
    ledc_channel_config(&ccfg);

    spi_bus_config_t bus = {};
    bus.mosi_io_num     = kPinMosi;
    bus.miso_io_num     = -1;
    bus.sclk_io_num     = kPinSclk;
    bus.quadwp_io_num   = -1;
    bus.quadhd_io_num   = -1;
    bus.max_transfer_sz = kPhysW * kPhysH * 2 + 16;
    if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) {
        return false;
    }

    spi_device_interface_config_t dev = {};
    dev.clock_speed_hz = 24 * 1000 * 1000;
    dev.mode           = 0;
    dev.spics_io_num   = -1;
    dev.queue_size     = 2;
    if (spi_bus_add_device(SPI2_HOST, &dev, &s_spi) != ESP_OK) {
        return false;
    }

    // Sem pino RST fisico, repetir a sequencia garante sync no cold boot
    lcd_init_sequence();
    vTaskDelay(pdMS_TO_TICKS(100));
    lcd_init_sequence();

    s_lv_buf = static_cast<uint16_t *>(
        heap_caps_calloc(kLogW * kLogH, sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    s_tx_buf = static_cast<uint16_t *>(
        heap_caps_calloc(kPhysW * kPhysH, sizeof(uint16_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    if (!s_lv_buf || !s_tx_buf) return false;

    lv_init();
    lv_tick_set_cb([]() -> uint32_t {
        return static_cast<uint32_t>(esp_timer_get_time() / 1000ULL);
    });

    s_disp = lv_display_create(kLogW, kLogH);
    lv_display_set_flush_cb(s_disp, lvgl_flush_cb);
    lv_display_set_buffers(s_disp, s_lv_buf, nullptr,
                           static_cast<uint32_t>(kLogW * kLogH * sizeof(uint16_t)),
                           LV_DISPLAY_RENDER_MODE_FULL);

    build_status_ui();
    lv_timer_handler();
    set_backlight(65);
    return true;
}

void set_backlight(uint8_t percent)
{
    if (percent > 100) percent = 100;
    uint32_t duty = (static_cast<uint32_t>(percent) * 1023U) / 100U;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

void update(const StatusView &st)
{
    if (!s_disp) return;
    if (s_badge_box) lv_obj_set_style_bg_color(s_badge_box, lv_color_hex(st.mode_hex), 0);
    if (s_lbl_mode && st.mode_tag) lv_label_set_text(s_lbl_mode, st.mode_tag);
    if (s_lbl_link && st.link_text) {
        lv_label_set_text(s_lbl_link, st.link_text);
        lv_obj_set_style_text_color(s_lbl_link, lv_color_hex(st.link_hex), 0);
    }
    if (s_lbl_right && st.right_text) lv_label_set_text(s_lbl_right, st.right_text);
    if (s_dot_bl) {
        if (st.key_bl_on) lv_obj_remove_flag(s_dot_bl, LV_OBJ_FLAG_HIDDEN);
        else              lv_obj_add_flag(s_dot_bl, LV_OBJ_FLAG_HIDDEN);
    }
    lv_timer_handler();
}

void tick(void)
{
    if (s_disp) lv_timer_handler();
}

} // namespace tkey_disp