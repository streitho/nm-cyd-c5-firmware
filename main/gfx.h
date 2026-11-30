#pragma once

#include <stdint.h>
#include <stdbool.h>

// Byte-swapped RGB565 helper for big-endian ST7789 SPI stream
static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    return (uint16_t)((c >> 8) | (c << 8));
}

#define COL_BG      rgb565(7, 12, 23)
#define COL_PANEL   rgb565(15, 23, 42)
#define COL_TILE    rgb565(20, 34, 58)
#define COL_TILE_HI rgb565(34, 58, 96)
#define COL_BORDER  rgb565(42, 66, 104)
#define COL_WHITE   rgb565(241, 245, 249)
#define COL_MUTED   rgb565(148, 163, 184)
#define COL_CYAN    rgb565(56, 189, 248)
#define COL_GREEN   rgb565(34, 197, 94)
#define COL_DARKGRN rgb565(13, 38, 26)
#define COL_AMBER   rgb565(245, 158, 11)
#define COL_PURPLE  rgb565(168, 85, 247)
#define COL_PINK    rgb565(236, 72, 153)
#define COL_RED     rgb565(239, 68, 68)

void gfx_init(void);
uint16_t *gfx_fb(void);
void gfx_clear(uint16_t col);
void gfx_fill_rect(int x, int y, int w, int h, uint16_t col);
void gfx_draw_rect(int x, int y, int w, int h, uint16_t col);
void gfx_hline(int x, int y, int w, uint16_t col);
void gfx_vline(int x, int y, int h, uint16_t col);
void gfx_draw_char(int x, int y, char ch, uint16_t fg, int scale);
void gfx_draw_text(int x, int y, const char *s, uint16_t fg, int scale);
void gfx_draw_text_center(int x, int y, int w, int h, const char *s, uint16_t fg, int scale);
void gfx_draw_button(int x, int y, int w, int h, const char *lbl, uint16_t fill, uint16_t border, uint16_t fg, int scale);
