#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#include "board_pins.h"
#include "board_hw.h"
#include "gfx.h"
#include "wifi_portal.h"
#include "rf_sdr.h"
#include "acoustic_modem.h"

static const char *TAG = "nm_cyd_c5";

typedef enum {
    SCR_WIFI  = 0,
    SCR_SPEC  = 1,
    SCR_AUDIO = 2,
    SCR_CTRL  = 3,
    SCR_KB    = 4,
    SCR_CAL   = 5,
} screen_t;

static screen_t s_scr = SCR_WIFI;
static scanned_ap_t s_aps[MAX_SCAN_APS];
static int s_ap_n = 0;
static int s_wifi_page = 0;
static char s_status_msg[64] = "Dual-Band 2.4G + 5G Wi-Fi 6 Ready";

// On-screen keyboard state
static char s_kb_ssid[33] = {0};
static char s_kb_pass[65] = {0};
static bool s_kb_shift = false;

static const char *KB_LO[4] = {
    "1234567890",
    "qwertyuiop",
    "asdfghjkl-",
    "zxcvbnm._!",
};
static const char *KB_HI[4] = {
    "!@#$%^&*()",
    "QWERTYUIOP",
    "ASDFGHJKL_",
    "ZXCVBNM?/+",
};

// 3-point auto-orientation calibration state (TL, TR, BL)
static int s_cal_step = 0;
static uint16_t s_cal_rx[3] = {0}, s_cal_ry[3] = {0};

static void draw_header(const wifi_status_t *st) {
    gfx_fill_rect(0, 0, LCD_W, 26, COL_PANEL);
    gfx_hline(0, 26, LCD_W, COL_BORDER);
    gfx_draw_text(6, 9, "CYD-C5", COL_CYAN, 1);

    // Live IPv4 pill
    char ip_buf[30];
    snprintf(ip_buf, sizeof(ip_buf), "%s %s", st->mode, st->ip);
    gfx_fill_rect(50, 4, 148, 18, COL_DARKGRN);
    gfx_draw_rect(50, 4, 148, 18, COL_GREEN);
    gfx_draw_text(55, 9, ip_buf, COL_GREEN, 1);

    // Live RAM pill (Internal SRAM + PSRAM MB)
    unsigned sram_kb = (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024);
    unsigned ps_mb = (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / (1024 * 1024));
    char ram_buf[24];
    snprintf(ram_buf, sizeof(ram_buf), "RAM %uK+%uM", sram_kb, ps_mb);
    gfx_draw_text(206, 9, ram_buf, COL_AMBER, 1);
}

static void draw_bottom_nav(void) {
    int y = LCD_H - 32;
    gfx_fill_rect(0, y, LCD_W, 32, COL_PANEL);
    gfx_hline(0, y, LCD_W, COL_BORDER);

    const char *tabs[4] = { "WIFI AP", "RF/SDR", "AUDIO", "CTRL" };
    uint16_t cols[4] = { COL_GREEN, COL_PURPLE, COL_CYAN, COL_AMBER };
    screen_t scrs[4] = { SCR_WIFI, SCR_SPEC, SCR_AUDIO, SCR_CTRL };
    for (int i = 0; i < 4; i++) {
        int x = 4 + i * 79;
        bool act = (s_scr == scrs[i]);
        gfx_draw_button(x, y + 4, 75, 24, tabs[i], act ? COL_TILE_HI : COL_TILE,
                        act ? COL_WHITE : cols[i], act ? COL_WHITE : cols[i], 1);
    }
}

static void draw_screen_wifi(const wifi_status_t *st) {
    gfx_clear(COL_BG);
    draw_header(st);

    // Action strip: RESCAN | < | > | count
    gfx_draw_button(6, 30, 68, 22, "SCAN", COL_TILE, COL_CYAN, COL_CYAN, 1);
    gfx_draw_button(78, 30, 34, 22, "<", COL_TILE, COL_AMBER, COL_AMBER, 1);
    gfx_draw_button(116, 30, 34, 22, ">", COL_TILE, COL_AMBER, COL_AMBER, 1);

    char info[32];
    snprintf(info, sizeof(info), "%d APs (%d 5G) P%d", s_ap_n, st->ap_5g_count, s_wifi_page + 1);
    gfx_draw_text(158, 37, info, COL_MUTED, 1);

    if (s_ap_n == 0) {
        gfx_draw_text_center(0, 80, LCD_W, 80, "Tap SCAN for 2.4G+5G APs", COL_AMBER, 1);
    } else {
        int per_page = 4;
        int start = s_wifi_page * per_page;
        for (int i = 0; i < per_page; i++) {
            int idx = start + i;
            if (idx >= s_ap_n) break;
            int y = 56 + i * 35;
            const scanned_ap_t *ap = &s_aps[idx];
            bool cur = (st->sta_connected && strcmp(st->ssid, ap->ssid) == 0);
            gfx_fill_rect(6, y, LCD_W - 12, 31, cur ? COL_TILE_HI : COL_TILE);
            gfx_draw_rect(6, y, LCD_W - 12, 31, cur ? COL_GREEN : COL_BORDER);

            // Band badge (2.4G cyan / 5G purple)
            gfx_fill_rect(10, y + 6, 32, 19, ap->is_5g ? COL_PURPLE : COL_CYAN);
            gfx_draw_text_center(10, y + 6, 32, 19, ap->is_5g ? "5G" : "2.4G", COL_BG, 1);

            char s_trunc[23];
            strncpy(s_trunc, ap->ssid, 22);
            s_trunc[22] = '\0';
            gfx_draw_text(48, y + 5, s_trunc, cur ? COL_GREEN : COL_WHITE, 1);

            char sub[34];
            snprintf(sub, sizeof(sub), "ch%d  %ddBm  %s%s", ap->channel, ap->rssi,
                     ap->open ? "OPEN" : "WPA", cur ? " [OK]" : "");
            gfx_draw_text(48, y + 18, sub, COL_MUTED, 1);

            // Signal bars on right
            int bars = ap->rssi > -55 ? 4 : (ap->rssi > -68 ? 3 : (ap->rssi > -80 ? 2 : 1));
            for (int b = 0; b < 4; b++) {
                int bh = 5 + b * 4;
                gfx_fill_rect(LCD_W - 36 + b * 7, y + 25 - bh, 5, bh, b < bars ? COL_GREEN : COL_BORDER);
            }
        }
    }

    gfx_draw_text(8, LCD_H - 42, s_status_msg, COL_MUTED, 1);
    draw_bottom_nav();
}

static void draw_screen_spec(const wifi_status_t *st) {
    gfx_clear(COL_BG);
    draw_header(st);

    rf_state_t rf;
    rf_sdr_snapshot(&rf);

    // Sub-mode strip: CSI IQ | WF 2.4G | WF 5G | 802.15.4
    const char *mlbls[4] = { "CSI IQ", "WF 2.4G", "WF 5G", "15.4 RF" };
    rf_mode_t modes[4]   = { RF_MODE_CSI, RF_MODE_WF_2G, RF_MODE_WF_5G, RF_MODE_ZIGBEE };
    uint16_t mcols[4]    = { COL_CYAN, COL_GREEN, COL_PURPLE, COL_AMBER };
    for (int i = 0; i < 4; i++) {
        int x = 4 + i * 79;
        bool act = (rf.mode == modes[i]);
        gfx_draw_button(x, 29, 75, 20, mlbls[i], act ? COL_TILE_HI : COL_TILE,
                        act ? COL_WHITE : mcols[i], act ? COL_WHITE : mcols[i], 1);
    }

    // Live Spectrum Bar Graph (y=54..102, 48px tall)
    int gx = 4, gy = 54, gw = 312, gh = 48;
    gfx_fill_rect(gx, gy, gw, gh, COL_PANEL);
    gfx_draw_rect(gx, gy, gw, gh, COL_BORDER);

    if (rf.mode == RF_MODE_CSI) {
        // Complex subcarrier I/Q amplitude trace across 64 subcarriers
        for (int c = 0; c < RF_WF_COLS; c++) {
            int bh = (rf.csi_bins[c] * (gh - 4)) / 255;
            if (bh < 1) bh = 1;
            int bx = gx + 2 + (c * (gw - 4)) / RF_WF_COLS;
            int bw = ((gw - 4) / RF_WF_COLS);
            if (bw < 2) bw = 2;
            gfx_fill_rect(bx, gy + gh - 2 - bh, bw, bh, rf_heat_color(rf.csi_bins[c]));
        }
        // Motion radar bar overlay in top-right of spectrum box
        char mbuf[36];
        snprintf(mbuf, sizeof(mbuf), "CH%d %s MOT:%u%% (%lu)",
                 rf.tune_ch, rf.tune_5g ? "5G" : "2.4G", rf.motion_idx, (unsigned long)rf.csi_frames);
        gfx_draw_text(gx + 6, gy + 4, mbuf, COL_WHITE, 1);
    } else if (rf.mode == RF_MODE_WF_2G) {
        for (int ch = 1; ch <= 13; ch++) {
            int h = (rf.ch2_rssi[ch] + 100) * (gh - 6) / 70;
            if (h < 2) h = 2;
            if (h > gh - 4) h = gh - 4;
            int bx = gx + 6 + (ch - 1) * 23;
            gfx_fill_rect(bx, gy + gh - 2 - h, 18, h, rf_heat_color((uint8_t)(h * 255 / (gh - 4))));
        }
        char sbuf[40];
        snprintf(sbuf, sizeof(sbuf), "2412-2472MHz  %lu pkt/s  %ddBm",
                 (unsigned long)rf.pkt_per_sec, rf.last_rssi);
        gfx_draw_text(gx + 6, gy + 4, sbuf, COL_WHITE, 1);
    } else if (rf.mode == RF_MODE_WF_5G) {
        for (int k = 0; k < 12; k++) {
            int h = (rf.ch5_rssi[k] + 100) * (gh - 6) / 70;
            if (h < 2) h = 2;
            if (h > gh - 4) h = gh - 4;
            int bx = gx + 8 + k * 25;
            gfx_fill_rect(bx, gy + gh - 2 - h, 19, h, rf_heat_color((uint8_t)(h * 255 / (gh - 4))));
        }
        char sbuf[40];
        snprintf(sbuf, sizeof(sbuf), "5180-5825MHz  %lu pkt/s  %ddBm",
                 (unsigned long)rf.pkt_per_sec, rf.last_rssi);
        gfx_draw_text(gx + 6, gy + 4, sbuf, COL_WHITE, 1);
    } else {
        // IEEE 802.15.4 Hardware RF Energy Detect (2405..2480 MHz, 16 ch)
        for (int k = 0; k < 16; k++) {
            int h = (rf.zb_ed_dbm[k] + 100) * (gh - 6) / 70;
            if (h < 2) h = 2;
            if (h > gh - 4) h = gh - 4;
            int bx = gx + 6 + k * 19;
            gfx_fill_rect(bx, gy + gh - 2 - h, 14, h, rf_heat_color((uint8_t)(h * 255 / (gh - 4))));
        }
        char sbuf[42];
        snprintf(sbuf, sizeof(sbuf), "2405-2480MHz HW-ED  15.4:%lu",
                 (unsigned long)rf.zb_pkts);
        gfx_draw_text(gx + 6, gy + 4, sbuf, COL_WHITE, 1);
    }

    // Live Scrolling SDR Waterfall (y=106..178, 72 rows x 64 cols stretched to 312px!)
    int wy = 106;
    uint16_t *fb = gfx_fb();
    for (int r = 0; r < RF_WF_ROWS; r++) {
        int ring_r = (rf.wf_head + r) % RF_WF_ROWS;
        uint16_t *dst = fb + (wy + r) * LCD_W + 4;
        for (int x = 0; x < 312; x++) {
            int col = (x * RF_WF_COLS) / 312;
            dst[x] = rf_heat_color(rf.wf[ring_r][col]);
        }
    }
    gfx_draw_rect(4, wy, 312, RF_WF_ROWS, COL_BORDER);

    // Mode-specific tuner / frequency scale strip (y=181..204)
    if (rf.mode == RF_MODE_CSI) {
        gfx_draw_button(4,   182, 62, 22, "CH -",  COL_TILE, COL_CYAN,   COL_CYAN,   1);
        gfx_draw_button(70,  182, 62, 22, "CH +",  COL_TILE, COL_CYAN,   COL_CYAN,   1);
        gfx_draw_button(136, 182, 74, 22, rf.tune_5g ? "BAND:5G" : "BAND:2G", COL_TILE, COL_PURPLE, COL_PURPLE, 1);
        char ibuf[24];
        snprintf(ibuf, sizeof(ibuf), "RSSI %ddBm", rf.last_rssi);
        gfx_draw_text(218, 189, ibuf, COL_GREEN, 1);
    } else if (rf.mode == RF_MODE_WF_2G) {
        gfx_draw_text(6, 188, "2412MHz (ch1)      2442MHz (ch7)      2472MHz (ch13)", COL_MUTED, 1);
    } else if (rf.mode == RF_MODE_WF_5G) {
        gfx_draw_text(6, 188, "5180MHz (36)       5500MHz (100)      5825MHz (165)", COL_MUTED, 1);
    } else {
        gfx_draw_text(6, 188, "2405MHz (ch11)  All 2.4G RF Power  2480MHz (ch26)", COL_MUTED, 1);
    }

    draw_bottom_nav();
}

static void draw_screen_audio(const wifi_status_t *st) {
    gfx_clear(COL_BG);
    draw_header(st);

    acoustic_state_t ac;
    acoustic_snapshot(&ac);

    // Top control strip: TX HI | TX IP | AUD/ULT | RX MIC
    gfx_draw_button(4,   29, 75, 20, ac.tx_active ? "TX..." : "TX HI",
                    ac.tx_active ? COL_TILE_HI : COL_TILE, COL_GREEN, COL_GREEN, 1);
    gfx_draw_button(83,  29, 75, 20, "TX IP", COL_TILE, COL_CYAN, COL_CYAN, 1);
    gfx_draw_button(162, 29, 75, 20, ac.ultrasonic ? "ULT 15k" : "AUD 2k",
                    COL_TILE, COL_PURPLE, COL_PURPLE, 1);
    gfx_draw_button(241, 29, 75, 20, ac.rx_mic_on ? "MIC:ON" : "MIC:OFF",
                    ac.rx_mic_on ? COL_TILE_HI : COL_TILE, COL_AMBER, COL_AMBER, 1);

    // Live Audio Spectrum (y=54..102)
    int gx = 4, gy = 54, gw = 312, gh = 48;
    gfx_fill_rect(gx, gy, gw, gh, COL_PANEL);
    gfx_draw_rect(gx, gy, gw, gh, COL_BORDER);
    for (int c = 0; c < AC_WF_COLS; c++) {
        int bh = (ac.spec[c] * (gh - 4)) / 255;
        if (bh < 1) bh = 1;
        int bx = gx + 2 + (c * (gw - 4)) / AC_WF_COLS;
        int bw = (gw - 4) / AC_WF_COLS;
        if (bw < 2) bw = 2;
        gfx_fill_rect(bx, gy + gh - 2 - bh, bw, bh, rf_heat_color(ac.spec[c]));
    }
    char hdr[48];
    snprintf(hdr, sizeof(hdr), "%s %uHz  TX:%lu RX:%lu",
             ac.tx_active ? "TX" : (ac.rx_mic_on ? "MIC" : "IDLE"),
             ac.cur_freq_hz, (unsigned long)ac.tx_count, (unsigned long)ac.rx_count);
    gfx_draw_text(gx + 6, gy + 4, hdr, COL_WHITE, 1);

    // Live Scrolling Frequency Waterfall (y=106..178)
    int wy = 106;
    uint16_t *fb = gfx_fb();
    for (int r = 0; r < AC_WF_ROWS; r++) {
        int ring_r = (ac.wf_head + r) % AC_WF_ROWS;
        uint16_t *dst = fb + (wy + r) * LCD_W + 4;
        for (int x = 0; x < 312; x++) {
            int col = (x * AC_WF_COLS) / 312;
            dst[x] = rf_heat_color(ac.wf[ring_r][col]);
        }
    }
    gfx_draw_rect(4, wy, 312, AC_WF_ROWS, COL_BORDER);

    // Frequency scale + last TX/RX text (y=181..204)
    if (ac.rx_mic_on && !ac.tx_active) {
        gfx_draw_text(6, 181, "0Hz      1.5kHz      3.0kHz      4.5kHz      6.0kHz", COL_MUTED, 1);
    } else if (ac.ultrasonic) {
        gfx_draw_text(6, 181, "14.0kHz    15.2kHz    16.4kHz    17.6kHz    18.8kHz", COL_MUTED, 1);
    } else {
        gfx_draw_text(6, 181, "0Hz      1.2kHz      2.4kHz      3.6kHz      4.8kHz", COL_MUTED, 1);
    }
    char msgline[54];
    if (ac.rx_count > 0 && ac.rx_mic_on) {
        snprintf(msgline, sizeof(msgline), "RX: %.44s", ac.last_rx);
        gfx_draw_text(6, 193, msgline, COL_GREEN, 1);
    } else if (ac.last_tx[0]) {
        snprintf(msgline, sizeof(msgline), "TX: %.44s", ac.last_tx);
        gfx_draw_text(6, 193, msgline, COL_CYAN, 1);
    } else {
        gfx_draw_text(6, 193, "16-MFSK GPIO26 Spkr TX | GPIO3 Mic ADC RX", COL_MUTED, 1);
    }

    draw_bottom_nav();
}

static void draw_screen_ctrl(const wifi_status_t *st) {
    gfx_clear(COL_BG);
    draw_header(st);

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char line[64];

    gfx_fill_rect(8, 32, LCD_W - 16, 86, COL_PANEL);
    gfx_draw_rect(8, 32, LCD_W - 16, 86, COL_BORDER);
    gfx_draw_text(14, 38, "ESP32-C5HR8 | 240MHz RISC-V | 16M/8M", COL_CYAN, 1);
    snprintf(line, sizeof(line), "MAC:  %02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    gfx_draw_text(14, 54, line, COL_WHITE, 1);
    snprintf(line, sizeof(line), "HTTP: http://%s/", st->ip);
    gfx_draw_text(14, 70, line, COL_GREEN, 1);
    snprintf(line, sizeof(line), "TEMP: %.1f C  |  APs: %d (%d 5G)",
             board_read_temp_c(), st->ap_count, st->ap_5g_count);
    gfx_draw_text(14, 86, line, COL_AMBER, 1);
    snprintf(line, sizeof(line), "SSID: %s", st->ssid);
    gfx_draw_text(14, 102, line, COL_MUTED, 1);

    gfx_draw_text(10, 126, "WS2812 RGB LED (GPIO 27):", COL_MUTED, 1);
    gfx_draw_button(8,   140, 72, 34, "CYAN",   COL_TILE, COL_CYAN,   COL_CYAN,   1);
    gfx_draw_button(85,  140, 72, 34, "GREEN",  COL_TILE, COL_GREEN,  COL_GREEN,  1);
    gfx_draw_button(162, 140, 72, 34, "PURPLE", COL_TILE, COL_PURPLE, COL_PURPLE, 1);
    gfx_draw_button(239, 140, 73, 34, "OFF",    COL_TILE, COL_RED,    COL_RED,    1);

    gfx_draw_button(8,   178, 150, 24, "RESCAN WIFI",  COL_TILE, COL_AMBER, COL_AMBER, 1);
    gfx_draw_button(162, 178, 150, 24, "TOUCH CAL",    COL_TILE, COL_PINK,  COL_PINK,  1);
    draw_bottom_nav();
}

static void draw_screen_kb(const wifi_status_t *st) {
    gfx_clear(COL_BG);
    draw_header(st);

    gfx_fill_rect(6, 30, LCD_W - 12, 32, COL_PANEL);
    gfx_draw_rect(6, 30, LCD_W - 12, 32, COL_CYAN);
    char l1[44], l2[44];
    snprintf(l1, sizeof(l1), "SSID: %.30s", s_kb_ssid);
    snprintf(l2, sizeof(l2), "PASS: %.28s_", s_kb_pass);
    gfx_draw_text(12, 35, l1, COL_CYAN, 1);
    gfx_draw_text(12, 49, l2, COL_WHITE, 1);

    const char **rows = s_kb_shift ? KB_HI : KB_LO;
    for (int r = 0; r < 4; r++) {
        int y = 66 + r * 34;
        for (int c = 0; c < 10; c++) {
            int x = 5 + c * 31;
            char ch[2] = { rows[r][c], 0 };
            gfx_draw_button(x, y, 29, 30, ch, COL_TILE, COL_BORDER, COL_WHITE, 2);
        }
    }

    int y0 = 204;
    gfx_draw_button(5,   y0, 56, 30, "SHFT", s_kb_shift ? COL_TILE_HI : COL_TILE, COL_CYAN,  COL_CYAN,  1);
    gfx_draw_button(65,  y0, 52, 30, "SPC",  COL_TILE, COL_MUTED, COL_MUTED, 1);
    gfx_draw_button(121, y0, 56, 30, "BKSP", COL_TILE, COL_AMBER, COL_AMBER, 1);
    gfx_draw_button(181, y0, 58, 30, "BACK", COL_TILE, COL_PINK,  COL_PINK,  1);
    gfx_draw_button(243, y0, 72, 30, "JOIN", COL_GREEN, COL_WHITE, COL_BG,   1);
}

static void draw_crosshair(int cx, int cy, uint16_t col) {
    gfx_hline(cx - 12, cy, 25, col);
    gfx_vline(cx, cy - 12, 25, col);
    gfx_draw_rect(cx - 5, cy - 5, 11, 11, col);
}

static void draw_screen_cal(const wifi_status_t *st) {
    gfx_clear(COL_BG);
    draw_header(st);
    gfx_draw_text_center(0, 82, LCD_W, 18, "3-Point Touch Auto-Calibration", COL_CYAN, 1);
    if (s_cal_step == 0) {
        gfx_draw_text_center(0, 106, LCD_W, 18, "1/3: Tap TOP-LEFT red target", COL_WHITE, 1);
        draw_crosshair(20, 42, COL_RED);
    } else if (s_cal_step == 1) {
        gfx_draw_text_center(0, 106, LCD_W, 18, "2/3: Tap TOP-RIGHT amber target", COL_WHITE, 1);
        draw_crosshair(LCD_W - 20, 42, COL_AMBER);
    } else {
        gfx_draw_text_center(0, 106, LCD_W, 18, "3/3: Tap BOTTOM-LEFT green target", COL_WHITE, 1);
        draw_crosshair(20, LCD_H - 22, COL_GREEN);
    }
    gfx_draw_text_center(0, 134, LCD_W, 16, "Auto-detects X/Y swap & inversion", COL_MUTED, 1);
}

static void redraw(void) {
    wifi_status_t st;
    wifi_portal_get_status(&st);
    switch (s_scr) {
        case SCR_WIFI:  draw_screen_wifi(&st);  break;
        case SCR_SPEC:  draw_screen_spec(&st);  break;
        case SCR_AUDIO: draw_screen_audio(&st); break;
        case SCR_CTRL:  draw_screen_ctrl(&st);  break;
        case SCR_KB:    draw_screen_kb(&st);    break;
        case SCR_CAL:   draw_screen_cal(&st);   break;
    }
    board_lcd_flush(gfx_fb());
}

static void do_scan(void) {
    snprintf(s_status_msg, sizeof(s_status_msg), "Scanning 2.4GHz + 5GHz Wi-Fi 6...");
    board_rgb_set(40, 20, 0);
    redraw();
    s_ap_n = wifi_portal_scan(s_aps, MAX_SCAN_APS);
    s_wifi_page = 0;
    snprintf(s_status_msg, sizeof(s_status_msg), "Found %d APs — tap any AP to connect", s_ap_n);
    board_rgb_set(0, 25, 40);
    redraw();
}

void app_main(void) {
    ESP_LOGI(TAG, "=== NM-CYD-C5 (ESP32-C5 Dual-Band Wi-Fi 6) Boot ===");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    gfx_init();
    ESP_ERROR_CHECK(board_hw_init());

    // Splash screen while Wi-Fi initializes
    gfx_clear(COL_BG);
    gfx_draw_text_center(0, 78, LCD_W, 24, "NM-CYD-C5", COL_CYAN, 3);
    gfx_draw_text_center(0, 122, LCD_W, 16, "ESP32-C5 Dual-Band Wi-Fi 6", COL_GREEN, 1);
    gfx_draw_text_center(0, 144, LCD_W, 16, "Initializing Wi-Fi + HTTP Portal...", COL_MUTED, 1);
    board_lcd_flush(gfx_fb());

    ESP_ERROR_CHECK(wifi_portal_init());
    rf_sdr_init();
    acoustic_init();
    s_ap_n = wifi_portal_scan(s_aps, MAX_SCAN_APS);
    if (!board_touch_has_saved_cal()) {
        s_cal_step = 0;
        s_scr = SCR_CAL;
    } else {
        s_scr = SCR_WIFI;
    }
    snprintf(s_status_msg, sizeof(s_status_msg), "Found %d APs - RF/SDR + AUDIO Ready", s_ap_n);
    board_rgb_set(0, 25, 40);
    redraw();

    int64_t last_touch_us = 0;
    int64_t last_refresh_us = esp_timer_get_time();

    while (1) {
        int64_t now = esp_timer_get_time();
        if (s_scr == SCR_SPEC) {
            rf_sdr_tick();
            if (now - last_refresh_us > 110000LL) {
                last_refresh_us = now;
                redraw();
            }
        } else if (s_scr == SCR_AUDIO) {
            if (now - last_refresh_us > 75000LL) {
                last_refresh_us = now;
                redraw();
            }
        } else if (s_scr != SCR_CAL && (now - last_refresh_us > 3000000LL)) {
            last_refresh_us = now;
            redraw();
        }

        touch_point_t pt;
        if (board_touch_read(&pt) && (now - last_touch_us > 300000LL)) {
            last_touch_us = now;
            int px = pt.x, py = pt.y;
            ESP_LOGI(TAG, "Touch x=%d y=%d (raw %u,%u)", px, py, pt.raw_x, pt.raw_y);

            if (s_scr == SCR_CAL) {
                s_cal_rx[s_cal_step] = pt.raw_x;
                s_cal_ry[s_cal_step] = pt.raw_y;
                s_cal_step++;
                if (s_cal_step >= 3) {
                    // Solve exact axis swap + inversions + full-screen min/max from 3 points:
                    // P0 = TL(20, 42), P1 = TR(300, 42), P2 = BL(20, 218)
                    int dx_h = (int)s_cal_rx[1] - (int)s_cal_rx[0];
                    int dy_h = (int)s_cal_ry[1] - (int)s_cal_ry[0];
                    touch_cal_t nc = {0};
                    int32_t x_left, x_right, y_top, y_bot;
                    if (abs(dx_h) >= abs(dy_h)) {
                        nc.swap_xy = false;
                        x_left  = s_cal_rx[0];
                        x_right = s_cal_rx[1];
                        y_top   = s_cal_ry[0];
                        y_bot   = s_cal_ry[2];
                    } else {
                        nc.swap_xy = true;
                        x_left  = s_cal_ry[0];
                        x_right = s_cal_ry[1];
                        y_top   = s_cal_rx[0];
                        y_bot   = s_cal_rx[2];
                    }
                    nc.inv_x = (x_right < x_left);
                    nc.inv_y = (y_bot < y_top);
                    int32_t ax0 = nc.inv_x ? x_right : x_left;
                    int32_t ax1 = nc.inv_x ? x_left  : x_right;
                    int32_t ay0 = nc.inv_y ? y_bot   : y_top;
                    int32_t ay1 = nc.inv_y ? y_top   : y_bot;
                    // Extrapolate margins from target centers (20..300 of 320, 42..218 of 240)
                    int32_t x_span = ax1 - ax0;
                    int32_t y_span = ay1 - ay0;
                    nc.x_min = ax0 - (x_span * 20) / 280;
                    nc.x_max = ax1 + (x_span * 20) / 280;
                    nc.y_min = ay0 - (y_span * 42) / 176;
                    nc.y_max = ay1 + (y_span * 22) / 176;
                    board_touch_set_cal(&nc);
                    snprintf(s_status_msg, sizeof(s_status_msg),
                             "Cal OK! swap=%d invX=%d invY=%d", nc.swap_xy, nc.inv_x, nc.inv_y);
                    s_cal_step = 0;
                    s_scr = SCR_WIFI;
                }
                redraw();
                continue;
            }

            if (s_scr == SCR_KB) {
                if (py >= 66 && py < 202) {
                    int r = (py - 66) / 34;
                    int c = (px - 5) / 31;
                    const char **rows = s_kb_shift ? KB_HI : KB_LO;
                    if (r >= 0 && r < 4 && c >= 0 && c < 10 && strlen(s_kb_pass) < 62) {
                        size_t l = strlen(s_kb_pass);
                        s_kb_pass[l] = rows[r][c];
                        s_kb_pass[l + 1] = '\0';
                    }
                } else if (py >= 202) {
                    if (px < 63) {
                        s_kb_shift = !s_kb_shift;
                    } else if (px < 119) {
                        size_t l = strlen(s_kb_pass);
                        if (l < 62) { s_kb_pass[l] = ' '; s_kb_pass[l + 1] = '\0'; }
                    } else if (px < 179) {
                        size_t l = strlen(s_kb_pass);
                        if (l > 0) s_kb_pass[l - 1] = '\0';
                    } else if (px < 241) {
                        s_scr = SCR_WIFI;
                    } else {
                        snprintf(s_status_msg, sizeof(s_status_msg), "Connecting to %s...", s_kb_ssid);
                        s_scr = SCR_WIFI;
                        redraw();
                        bool ok = wifi_portal_connect_sta(s_kb_ssid, s_kb_pass);
                        snprintf(s_status_msg, sizeof(s_status_msg),
                                 ok ? "Connected to %s!" : "Failed to join %s", s_kb_ssid);
                    }
                }
                redraw();
                continue;
            }

            // Bottom 4-tab navigation bar: WIFI AP | RF/SDR | AUDIO | CTRL
            if (py >= LCD_H - 34) {
                int ti = px / 80;
                if (ti == 0) {
                    rf_sdr_set_mode(RF_MODE_OFF);
                    acoustic_set_rx_mic(false);
                    s_scr = SCR_WIFI;
                } else if (ti == 1) {
                    acoustic_set_rx_mic(false);
                    s_scr = SCR_SPEC;
                    if (rf_sdr_get_mode() == RF_MODE_OFF) {
                        rf_sdr_set_mode(RF_MODE_CSI);
                    }
                } else if (ti == 2) {
                    rf_sdr_set_mode(RF_MODE_OFF);
                    s_scr = SCR_AUDIO;
                } else {
                    rf_sdr_set_mode(RF_MODE_OFF);
                    acoustic_set_rx_mic(false);
                    s_scr = SCR_CTRL;
                }
                redraw();
                continue;
            }

            if (s_scr == SCR_AUDIO) {
                if (py >= 28 && py <= 52) {
                    acoustic_state_t ac;
                    acoustic_snapshot(&ac);
                    wifi_status_t st;
                    wifi_portal_get_status(&st);
                    if (px < 80) {
                        acoustic_tx_text("CYD-C5 OK!");
                    } else if (px < 160) {
                        char ipmsg[40];
                        snprintf(ipmsg, sizeof(ipmsg), "IP:%s", st.ip);
                        acoustic_tx_text(ipmsg);
                    } else if (px < 240) {
                        acoustic_set_ultrasonic(!ac.ultrasonic);
                    } else {
                        acoustic_set_rx_mic(!ac.rx_mic_on);
                    }
                    redraw();
                }
            } else if (s_scr == SCR_SPEC) {
                if (py >= 28 && py <= 52) {
                    int mi = px / 80;
                    rf_mode_t modes[4] = { RF_MODE_CSI, RF_MODE_WF_2G, RF_MODE_WF_5G, RF_MODE_ZIGBEE };
                    if (mi >= 0 && mi < 4) rf_sdr_set_mode(modes[mi]);
                    redraw();
                } else if (rf_sdr_get_mode() == RF_MODE_CSI && py >= 180 && py <= 205) {
                    if (px < 68) rf_sdr_step_channel(-1);
                    else if (px < 134) rf_sdr_step_channel(1);
                    else if (px < 214) rf_sdr_toggle_csi_band();
                    redraw();
                }
            } else if (s_scr == SCR_WIFI) {
                if (py >= 28 && py <= 54) {
                    int max_p = (s_ap_n + 3) / 4;
                    if (max_p < 1) max_p = 1;
                    if (px < 76) do_scan();
                    else if (px < 114) { s_wifi_page = (s_wifi_page + max_p - 1) % max_p; redraw(); }
                    else if (px < 154) { s_wifi_page = (s_wifi_page + 1) % max_p; redraw(); }
                } else if (py >= 56 && py < 196) {
                    int row = (py - 56) / 35;
                    int idx = s_wifi_page * 4 + row;
                    if (idx >= 0 && idx < s_ap_n) {
                        strncpy(s_kb_ssid, s_aps[idx].ssid, 32);
                        s_kb_ssid[32] = '\0';
                        s_kb_pass[0] = '\0';
                        wifi_portal_load_saved_pass(s_kb_ssid, s_kb_pass, sizeof(s_kb_pass));
                        s_kb_shift = false;
                        if (s_aps[idx].open) {
                            snprintf(s_status_msg, sizeof(s_status_msg), "Joining open AP %s...", s_kb_ssid);
                            redraw();
                            bool ok = wifi_portal_connect_sta(s_kb_ssid, "");
                            snprintf(s_status_msg, sizeof(s_status_msg),
                                     ok ? "Connected to %s!" : "Failed to join %s", s_kb_ssid);
                            redraw();
                        } else {
                            s_scr = SCR_KB;
                            redraw();
                        }
                    }
                }
            } else if (s_scr == SCR_CTRL) {
                if (py >= 138 && py <= 175) {
                    if (px < 82) board_rgb_set(0, 35, 60);
                    else if (px < 160) board_rgb_set(0, 50, 0);
                    else if (px < 236) board_rgb_set(40, 0, 50);
                    else board_rgb_set(0, 0, 0);
                } else if (py >= 177 && py <= 204) {
                    if (px < 160) {
                        s_scr = SCR_WIFI;
                        do_scan();
                    } else {
                        s_cal_step = 0;
                        s_scr = SCR_CAL;
                        redraw();
                    }
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}
