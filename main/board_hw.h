#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    int16_t x;
    int16_t y;
    uint16_t raw_x;
    uint16_t raw_y;
    bool pressed;
} touch_point_t;

typedef struct {
    int32_t x_min;
    int32_t x_max;
    int32_t y_min;
    int32_t y_max;
    bool swap_xy;
    bool inv_x;
    bool inv_y;
} touch_cal_t;

esp_err_t board_hw_init(void);
void board_lcd_flush(const uint16_t *fb_rgb565);
void board_lcd_set_backlight(bool on);
bool board_touch_read(touch_point_t *pt);
bool board_touch_has_saved_cal(void);
void board_touch_get_cal(touch_cal_t *cal);
void board_touch_set_cal(const touch_cal_t *cal);
void board_rgb_set(uint8_t r, uint8_t g, uint8_t b);
float board_read_temp_c(void);
