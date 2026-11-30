#include "board_hw.h"
#include "board_pins.h"

#include <string.h>
#include "esp_log.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/rmt_tx.h"
#include "driver/temperature_sensor.h"
#include "nvs.h"

static const char *TAG = "board_hw";

static esp_lcd_panel_handle_t s_panel = NULL;
static spi_device_handle_t s_touch_spi = NULL;
static rmt_channel_handle_t s_led_chan = NULL;
static rmt_encoder_handle_t s_led_enc = NULL;
static temperature_sensor_handle_t s_temp_sens = NULL;

// Default XPT2046 resistive calibration for NM-CYD-C5 320x240 landscape
static touch_cal_t s_cal = {
    .x_min = 260,
    .x_max = 3820,
    .y_min = 240,
    .y_max = 3850,
    .swap_xy = true,
    .inv_x = false,
    .inv_y = false,
};
static bool s_has_saved_cal = false;

static void load_touch_cal(void) {
    nvs_handle_t h;
    if (nvs_open("cyd_cal", NVS_READONLY, &h) == ESP_OK) {
        size_t sz = sizeof(s_cal);
        if (nvs_get_blob(h, "cal4", &s_cal, &sz) == ESP_OK && sz == sizeof(s_cal)) {
            s_has_saved_cal = true;
            ESP_LOGI(TAG, "Loaded touch cal4: swap=%d invX=%d invY=%d X[%ld..%ld] Y[%ld..%ld]",
                     s_cal.swap_xy, s_cal.inv_x, s_cal.inv_y,
                     (long)s_cal.x_min, (long)s_cal.x_max, (long)s_cal.y_min, (long)s_cal.y_max);
        }
        nvs_close(h);
    }
}

bool board_touch_has_saved_cal(void) {
    return s_has_saved_cal;
}

void board_touch_get_cal(touch_cal_t *cal) {
    if (cal) *cal = s_cal;
}

void board_touch_set_cal(const touch_cal_t *cal) {
    if (!cal) return;
    s_cal = *cal;
    s_has_saved_cal = true;
    nvs_handle_t h;
    if (nvs_open("cyd_cal", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "cal4", &s_cal, sizeof(s_cal));
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Saved touch cal4: swap=%d invX=%d invY=%d X[%ld..%ld] Y[%ld..%ld]",
             s_cal.swap_xy, s_cal.inv_x, s_cal.inv_y,
             (long)s_cal.x_min, (long)s_cal.x_max, (long)s_cal.y_min, (long)s_cal.y_max);
}

static esp_err_t init_ws2812(void) {
    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = PIN_RGB_LED,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000, // 10 MHz (0.1us per tick)
        .mem_block_symbols = 64,
        .trans_queue_depth = 2,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &s_led_chan);
    if (err != ESP_OK) return err;

    rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 }, // 0.3us H, 0.9us L
        .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 }, // 0.9us H, 0.3us L
        .flags.msb_first = 1,
    };
    err = rmt_new_bytes_encoder(&enc_cfg, &s_led_enc);
    if (err != ESP_OK) return err;
    return rmt_enable(s_led_chan);
}

void board_rgb_set(uint8_t r, uint8_t g, uint8_t b) {
    if (!s_led_chan || !s_led_enc) return;
    uint8_t grb[3] = { g, r, b };
    rmt_transmit_config_t tcfg = { .loop_count = 0 };
    rmt_transmit(s_led_chan, s_led_enc, grb, sizeof(grb), &tcfg);
    rmt_tx_wait_all_done(s_led_chan, 50);
}

void board_lcd_set_backlight(bool on) {
    gpio_set_level(PIN_LCD_BL, on ? 1 : 0);
}

esp_err_t board_hw_init(void) {
    // Backlight GPIO (Active HIGH)
    gpio_config_t bl_cfg = {
        .pin_bit_mask = (1ULL << PIN_LCD_BL),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&bl_cfg);
    gpio_set_level(PIN_LCD_BL, 0);

    // Ensure touch CS is high before bus init
    gpio_config_t tcs_cfg = {
        .pin_bit_mask = (1ULL << PIN_TOUCH_CS),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&tcs_cfg);
    gpio_set_level(PIN_TOUCH_CS, 1);

    // Shared SPI2 Bus (ST7789 + XPT2046)
    spi_bus_config_t buscfg = {
        .sclk_io_num = PIN_SPI_SCK,
        .mosi_io_num = PIN_SPI_MOSI,
        .miso_io_num = PIN_SPI_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_W * 40 * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    // ST7789 Display Panel IO
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = PIN_LCD_DC,
        .cs_gpio_num = PIN_LCD_CS,
        .pclk_hz = 40 * 1000 * 1000,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &io_handle));

    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_cfg, &s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));
    // Landscape 320x240 orientation for NM-CYD-C5 2.8" ST7789
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(s_panel, true, false));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));
    board_lcd_set_backlight(true);
    ESP_LOGI(TAG, "ST7789 320x240 initialized (SCK=%d MOSI=%d MISO=%d CS=%d DC=%d BL=%d)",
             PIN_SPI_SCK, PIN_SPI_MOSI, PIN_SPI_MISO, PIN_LCD_CS, PIN_LCD_DC, PIN_LCD_BL);

    // XPT2046 Touch SPI device on same SPI2_HOST (2 MHz)
    spi_device_interface_config_t tdev = {
        .clock_speed_hz = 2 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = PIN_TOUCH_CS,
        .queue_size = 2,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &tdev, &s_touch_spi));
    load_touch_cal();
    ESP_LOGI(TAG, "XPT2046 polled touch initialized (CS=%d)", PIN_TOUCH_CS);

    // WS2812 RGB LED
    if (init_ws2812() == ESP_OK) {
        board_rgb_set(0, 20, 35);
    }

    // Internal ESP32-C5 Temperature Sensor
    temperature_sensor_config_t tcfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 80);
    if (temperature_sensor_install(&tcfg, &s_temp_sens) == ESP_OK) {
        temperature_sensor_enable(s_temp_sens);
    }
    return ESP_OK;
}

void board_lcd_flush(const uint16_t *fb_rgb565) {
    if (!s_panel || !fb_rgb565) return;
    // Send in 40-line strips so SPI DMA stays fast & well within max_transfer_sz
    for (int y = 0; y < LCD_H; y += 40) {
        int h = (y + 40 <= LCD_H) ? 40 : (LCD_H - y);
        esp_lcd_panel_draw_bitmap(s_panel, 0, y, LCD_W, y + h, fb_rgb565 + y * LCD_W);
    }
}

static uint16_t xpt2046_cmd(uint8_t cmd) {
    uint8_t tx[3] = { cmd, 0x00, 0x00 };
    uint8_t rx[3] = { 0 };
    spi_transaction_t t = {
        .length = 24,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    if (spi_device_polling_transmit(s_touch_spi, &t) != ESP_OK) return 0;
    return (uint16_t)(((rx[1] << 8) | rx[2]) >> 3) & 0x0FFF;
}

bool board_touch_read(touch_point_t *pt) {
    if (!s_touch_spi || !pt) return false;
    memset(pt, 0, sizeof(*pt));

    // Read Z1/Z2 pressure first (polled since NM-CYD-C5 has no touch IRQ line)
    uint16_t z1 = xpt2046_cmd(0xB1); // Z1
    uint16_t z2 = xpt2046_cmd(0xC1); // Z2
    int32_t z = (int32_t)z1 + 4095 - (int32_t)z2;
    if (z < 380) {
        // Power down ADC
        xpt2046_cmd(0xD0);
        return false;
    }

    // Average 4 samples for smooth resistive touch
    uint32_t sx = 0, sy = 0;
    for (int i = 0; i < 4; i++) {
        sx += xpt2046_cmd(0xD1); // X (12-bit)
        sy += xpt2046_cmd(0x91); // Y (12-bit)
    }
    xpt2046_cmd(0xD0); // idle

    uint16_t rx = (uint16_t)(sx / 4);
    uint16_t ry = (uint16_t)(sy / 4);
    if (rx < 50 || rx > 4050 || ry < 50 || ry > 4050) return false;

    pt->raw_x = rx;
    pt->raw_y = ry;
    int32_t ax = s_cal.swap_xy ? ry : rx;
    int32_t ay = s_cal.swap_xy ? rx : ry;

    int32_t dx = (s_cal.x_max - s_cal.x_min);
    int32_t dy = (s_cal.y_max - s_cal.y_min);
    if (dx == 0) dx = 1;
    if (dy == 0) dy = 1;

    int32_t x = (ax - s_cal.x_min) * (LCD_W - 1) / dx;
    int32_t y = (ay - s_cal.y_min) * (LCD_H - 1) / dy;
    if (s_cal.inv_x) x = (LCD_W - 1) - x;
    if (s_cal.inv_y) y = (LCD_H - 1) - y;

    if (x < 0) x = 0;
    if (x >= LCD_W) x = LCD_W - 1;
    if (y < 0) y = 0;
    if (y >= LCD_H) y = LCD_H - 1;

    pt->x = (int16_t)x;
    pt->y = (int16_t)y;
    pt->pressed = true;
    return true;
}

float board_read_temp_c(void) {
    float t = 0.0f;
    if (s_temp_sens && temperature_sensor_get_celsius(s_temp_sens, &t) == ESP_OK) {
        return t;
    }
    return 0.0f;
}
