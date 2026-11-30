#include "rf_sdr.h"
#include "gfx.h"
#include "board_hw.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_ieee802154.h"

static const char *TAG = "rf_sdr";

static const uint8_t CH_5G_LIST[12] = { 36, 40, 44, 48, 52, 60, 100, 116, 132, 149, 157, 165 };

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static rf_state_t s_rf;
static uint8_t s_prev_csi[RF_WF_COLS];
static bool s_csi_ready = false;
static bool s_zb_enabled = false;
static int s_hop_idx = 0;
static uint32_t s_sec_pkts = 0;
static int64_t s_last_sec_us = 0;

// 802.15.4 hardware energy detect handshake (ISR -> task)
static volatile bool s_ed_done = false;
static volatile int8_t s_ed_val = -100;
static int8_t s_cur_hop_peak = -100;

uint16_t rf_heat_color(uint8_t v) {
    // Inferno-inspired SDR colormap: navy -> purple -> magenta -> orange -> yellow-white
    uint8_t r, g, b;
    if (v < 48) {
        r = v / 2;
        g = v / 4;
        b = (uint8_t)(24 + v * 2);
    } else if (v < 112) {
        uint8_t t = (uint8_t)(v - 48);
        r = (uint8_t)(24 + t * 2);
        g = (uint8_t)(12 + t / 3);
        b = (uint8_t)(120 + t * 2);
    } else if (v < 180) {
        uint8_t t = (uint8_t)(v - 112);
        r = (uint8_t)(152 + (t * 100) / 68);
        g = (uint8_t)(34 + (t * 110) / 68);
        b = (uint8_t)(248 - (t * 210) / 68);
    } else {
        uint8_t t = (uint8_t)(v - 180);
        r = 255;
        g = (uint8_t)(144 + (t * 111) / 75);
        b = (uint8_t)(38 + (t * 200) / 75);
    }
    return rgb565(r, g, b);
}

static inline uint8_t dbm_to_u8(int8_t dbm) {
    int v = ((int)dbm + 98) * 255 / 68;
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    return (uint8_t)v;
}

static void push_wf_row_locked(const uint8_t row[RF_WF_COLS]) {
    s_rf.wf_head = (s_rf.wf_head + RF_WF_ROWS - 1) % RF_WF_ROWS;
    memcpy(s_rf.wf[s_rf.wf_head], row, RF_WF_COLS);
}

// ---- Wi-Fi Promiscuous Packet Callback ----
static void wifi_promisc_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (!buf) return;
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    int8_t rssi = pkt->rx_ctrl.rssi;
    portENTER_CRITICAL(&s_lock);
    s_rf.pkt_total++;
    s_sec_pkts++;
    s_rf.last_rssi = rssi;
    if (rssi > s_cur_hop_peak) s_cur_hop_peak = rssi;
    portEXIT_CRITICAL(&s_lock);
}

// ---- Wi-Fi Complex I/Q CSI Callback (2.4 GHz & 5 GHz!) ----
static void wifi_csi_cb(void *ctx, wifi_csi_info_t *info) {
    if (!info || !info->buf || info->len < 16) return;
    const int8_t *iq = info->buf;
    int start = info->first_word_invalid ? 4 : 0;
    int pairs = (info->len - start) / 2;
    if (pairs <= 0) return;

    uint8_t bins[RF_WF_COLS];
    int max_mag = 1;
    uint16_t raw_mag[RF_WF_COLS];
    for (int i = 0; i < RF_WF_COLS; i++) {
        int idx = start + ((i * pairs) / RF_WF_COLS) * 2;
        int im = iq[idx];
        int re = iq[idx + 1];
        int mag = (int)sqrtf((float)(re * re + im * im));
        raw_mag[i] = (uint16_t)mag;
        if (mag > max_mag) max_mag = mag;
    }

    int diff_sum = 0;
    for (int i = 0; i < RF_WF_COLS; i++) {
        int v = (raw_mag[i] * 255) / max_mag;
        if (v > 255) v = 255;
        bins[i] = (uint8_t)v;
        diff_sum += abs((int)bins[i] - (int)s_prev_csi[i]);
    }
    memcpy(s_prev_csi, bins, RF_WF_COLS);

    int mot = (diff_sum * 100) / (RF_WF_COLS * 55);
    if (mot > 100) mot = 100;

    portENTER_CRITICAL(&s_lock);
    s_rf.csi_frames++;
    s_rf.last_rssi = info->rx_ctrl.rssi;
    s_rf.motion_idx = (uint8_t)((s_rf.motion_idx * 3 + mot) / 4);
    memcpy(s_rf.csi_bins, bins, RF_WF_COLS);
    if (s_rf.mode == RF_MODE_CSI) {
        push_wf_row_locked(bins);
    }
    portEXIT_CRITICAL(&s_lock);
}

// ---- IEEE 802.15.4 Hardware Callbacks (ISR context on ESP32-C5) ----
void esp_ieee802154_energy_detect_done(int8_t power) {
    s_ed_val = power;
    s_ed_done = true;
}

void esp_ieee802154_receive_done(uint8_t *frame, esp_ieee802154_frame_info_t *frame_info) {
    if (frame && frame_info) {
        portENTER_CRITICAL_ISR(&s_lock);
        s_rf.zb_pkts++;
        s_rf.pkt_total++;
        s_sec_pkts++;
        s_rf.zb_last_rssi = frame_info->rssi;
        s_rf.zb_last_len = frame[0];
        s_rf.last_rssi = frame_info->rssi;
        portEXIT_CRITICAL_ISR(&s_lock);
    }
    if (frame) {
        esp_ieee802154_receive_handle_done(frame);
    }
}

void rf_sdr_init(void) {
    memset(&s_rf, 0, sizeof(s_rf));
    memset(s_prev_csi, 0, sizeof(s_prev_csi));
    s_rf.mode = RF_MODE_OFF;
    s_rf.tune_ch = 6;
    s_rf.tune_5g = false;
    s_rf.last_rssi = -95;
    for (int i = 0; i < 14; i++) s_rf.ch2_rssi[i] = -100;
    for (int i = 0; i < 12; i++) s_rf.ch5_rssi[i] = -100;
    for (int i = 0; i < 16; i++) s_rf.zb_ed_dbm[i] = -100;
    s_last_sec_us = esp_timer_get_time();

    esp_wifi_set_promiscuous_rx_cb(wifi_promisc_cb);
    esp_wifi_set_csi_rx_cb(wifi_csi_cb, NULL);

    wifi_csi_config_t csi_cfg = {0};
#if CONFIG_SOC_WIFI_MAC_VERSION_NUM == 3
    csi_cfg.enable = 1;
    csi_cfg.acquire_csi_legacy = 1;
    csi_cfg.acquire_csi_force_lltf = 1;
    csi_cfg.acquire_csi_ht20 = 1;
    csi_cfg.acquire_csi_ht40 = 0;
    csi_cfg.acquire_csi_vht = 1;
    csi_cfg.acquire_csi_su = 1;
    csi_cfg.acquire_csi_mu = 0;
    csi_cfg.acquire_csi_dcm = 0;
    csi_cfg.acquire_csi_beamformed = 0;
    csi_cfg.acquire_csi_he_stbc_mode = 0;
    csi_cfg.val_scale_cfg = 2;
    csi_cfg.dump_ack_en = 0;
    csi_cfg.lltf_bit_mode = 1; // 8-bit signed I/Q pairs
#else
    csi_cfg.enable = 1;
    csi_cfg.acquire_csi_legacy = 1;
    csi_cfg.acquire_csi_ht20 = 1;
    csi_cfg.acquire_csi_su = 1;
#endif
    if (esp_wifi_set_csi_config(&csi_cfg) == ESP_OK) {
        s_csi_ready = true;
        ESP_LOGI(TAG, "ESP32-C5 Dual-Band CSI I/Q engine configured");
    } else {
        ESP_LOGW(TAG, "CSI config returned error");
    }
}

static void stop_all_rf(void) {
    esp_wifi_set_csi(false);
    esp_wifi_set_promiscuous(false);
    if (s_zb_enabled) {
        esp_ieee802154_disable();
        s_zb_enabled = false;
    }
}

void rf_sdr_set_mode(rf_mode_t mode) {
    if (mode == s_rf.mode) return;
    stop_all_rf();

    portENTER_CRITICAL(&s_lock);
    s_rf.mode = mode;
    s_rf.pkt_total = 0;
    s_rf.pkt_per_sec = 0;
    s_rf.csi_frames = 0;
    s_rf.motion_idx = 0;
    s_rf.zb_pkts = 0;
    memset(s_rf.wf, 0, sizeof(s_rf.wf));
    s_rf.wf_head = 0;
    s_hop_idx = 0;
    s_cur_hop_peak = -100;
    portEXIT_CRITICAL(&s_lock);

    if (mode == RF_MODE_CSI) {
        esp_wifi_set_promiscuous(true);
        esp_wifi_set_channel(s_rf.tune_ch, WIFI_SECOND_CHAN_NONE);
        if (s_csi_ready) {
            esp_wifi_set_csi(true);
        }
        ESP_LOGI(TAG, "RF mode -> CSI I/Q ch %d", s_rf.tune_ch);
    } else if (mode == RF_MODE_WF_2G) {
        esp_wifi_set_promiscuous(true);
        esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
        ESP_LOGI(TAG, "RF mode -> 2.4G Waterfall");
    } else if (mode == RF_MODE_WF_5G) {
        esp_wifi_set_promiscuous(true);
        esp_wifi_set_channel(CH_5G_LIST[0], WIFI_SECOND_CHAN_NONE);
        ESP_LOGI(TAG, "RF mode -> 5G Waterfall");
    } else if (mode == RF_MODE_ZIGBEE) {
        if (esp_ieee802154_enable() == ESP_OK) {
            s_zb_enabled = true;
            esp_ieee802154_set_promiscuous(true);
            esp_ieee802154_set_channel(11);
            ESP_LOGI(TAG, "RF mode -> IEEE 802.15.4 Energy Sweep + Sniffer");
        } else {
            ESP_LOGW(TAG, "esp_ieee802154_enable failed");
        }
    }
}

rf_mode_t rf_sdr_get_mode(void) {
    return s_rf.mode;
}

void rf_sdr_step_channel(int delta) {
    if (s_rf.mode != RF_MODE_CSI) return;
    if (!s_rf.tune_5g) {
        int ch = (int)s_rf.tune_ch + delta;
        if (ch < 1) ch = 13;
        if (ch > 13) ch = 1;
        s_rf.tune_ch = (uint8_t)ch;
    } else {
        int idx = 0;
        for (int i = 0; i < 12; i++) {
            if (CH_5G_LIST[i] == s_rf.tune_ch) { idx = i; break; }
        }
        idx = (idx + 12 + delta) % 12;
        s_rf.tune_ch = CH_5G_LIST[idx];
    }
    esp_wifi_set_channel(s_rf.tune_ch, WIFI_SECOND_CHAN_NONE);
}

void rf_sdr_toggle_csi_band(void) {
    if (s_rf.mode != RF_MODE_CSI) return;
    s_rf.tune_5g = !s_rf.tune_5g;
    s_rf.tune_ch = s_rf.tune_5g ? CH_5G_LIST[0] : 6;
    esp_wifi_set_channel(s_rf.tune_ch, WIFI_SECOND_CHAN_NONE);
}

void rf_sdr_tick(void) {
    rf_mode_t m = s_rf.mode;
    if (m == RF_MODE_OFF) return;

    int64_t now = esp_timer_get_time();
    if (now - s_last_sec_us >= 1000000LL) {
        portENTER_CRITICAL(&s_lock);
        s_rf.pkt_per_sec = s_sec_pkts;
        s_sec_pkts = 0;
        portEXIT_CRITICAL(&s_lock);
        s_last_sec_us = now;
    }

    if (m == RF_MODE_CSI) {
        // Modulate RGB LED with live CSI motion radar!
        uint8_t mot = s_rf.motion_idx;
        board_rgb_set(mot / 2, mot > 30 ? 0 : 18, (uint8_t)(40 - (mot * 35) / 100));
        return;
    }

    if (m == RF_MODE_WF_2G) {
        // Record previous channel peak & hop to next channel (1..13)
        int ch = s_hop_idx + 1;
        portENTER_CRITICAL(&s_lock);
        int8_t pk = s_cur_hop_peak;
        s_cur_hop_peak = -100;
        // Decay previous reading smoothly if quiet
        if (pk <= -99) pk = (int8_t)((s_rf.ch2_rssi[ch] * 3 - 100) / 4);
        s_rf.ch2_rssi[ch] = pk;
        portEXIT_CRITICAL(&s_lock);

        s_hop_idx = (s_hop_idx + 1) % 13;
        esp_wifi_set_channel((uint8_t)(s_hop_idx + 1), WIFI_SECOND_CHAN_NONE);

        if (s_hop_idx == 0) {
            // Full 13-channel sweep finished -> push 64-col waterfall row!
            uint8_t row[RF_WF_COLS];
            for (int c = 0; c < RF_WF_COLS; c++) {
                int cidx = 1 + (c * 13) / RF_WF_COLS;
                if (cidx > 13) cidx = 13;
                row[c] = dbm_to_u8(s_rf.ch2_rssi[cidx]);
            }
            portENTER_CRITICAL(&s_lock);
            push_wf_row_locked(row);
            portEXIT_CRITICAL(&s_lock);
        }
    } else if (m == RF_MODE_WF_5G) {
        int idx = s_hop_idx;
        portENTER_CRITICAL(&s_lock);
        int8_t pk = s_cur_hop_peak;
        s_cur_hop_peak = -100;
        if (pk <= -99) pk = (int8_t)((s_rf.ch5_rssi[idx] * 3 - 100) / 4);
        s_rf.ch5_rssi[idx] = pk;
        portEXIT_CRITICAL(&s_lock);

        s_hop_idx = (s_hop_idx + 1) % 12;
        esp_wifi_set_channel(CH_5G_LIST[s_hop_idx], WIFI_SECOND_CHAN_NONE);

        if (s_hop_idx == 0) {
            uint8_t row[RF_WF_COLS];
            for (int c = 0; c < RF_WF_COLS; c++) {
                int cidx = (c * 12) / RF_WF_COLS;
                if (cidx > 11) cidx = 11;
                row[c] = dbm_to_u8(s_rf.ch5_rssi[cidx]);
            }
            portENTER_CRITICAL(&s_lock);
            push_wf_row_locked(row);
            portEXIT_CRITICAL(&s_lock);
        }
    } else if (m == RF_MODE_ZIGBEE && s_zb_enabled) {
        // Hardware Energy Detect across IEEE 802.15.4 ch 11..26 (2405..2480 MHz, 5 MHz steps!)
        uint8_t ch = (uint8_t)(11 + s_hop_idx);
        esp_ieee802154_set_channel(ch);
        s_ed_done = false;
        if (esp_ieee802154_energy_detect(12) == ESP_OK) {
            int wait = 0;
            while (!s_ed_done && wait < 15) {
                vTaskDelay(pdMS_TO_TICKS(1));
                wait++;
            }
            if (s_ed_done) {
                portENTER_CRITICAL(&s_lock);
                s_rf.zb_ed_dbm[s_hop_idx] = s_ed_val;
                portEXIT_CRITICAL(&s_lock);
            }
        }
        // Brief receive window to catch Zigbee/Thread packets on this channel
        esp_ieee802154_receive();

        s_hop_idx = (s_hop_idx + 1) % 16;
        if (s_hop_idx == 0) {
            uint8_t row[RF_WF_COLS];
            for (int c = 0; c < RF_WF_COLS; c++) {
                int cidx = (c * 16) / RF_WF_COLS;
                if (cidx > 15) cidx = 15;
                row[c] = dbm_to_u8(s_rf.zb_ed_dbm[cidx]);
            }
            portENTER_CRITICAL(&s_lock);
            push_wf_row_locked(row);
            portEXIT_CRITICAL(&s_lock);
        }
    }
}

void rf_sdr_snapshot(rf_state_t *out) {
    if (!out) return;
    portENTER_CRITICAL(&s_lock);
    *out = s_rf;
    portEXIT_CRITICAL(&s_lock);
}
