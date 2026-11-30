#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    RF_MODE_OFF     = 0,
    RF_MODE_CSI     = 1,  // Wi-Fi 2.4/5 GHz Complex Subcarrier I/Q Waterfall + Motion Radar
    RF_MODE_WF_2G   = 2,  // 2.4 GHz (ch 1..13) Promiscuous RF Waterfall
    RF_MODE_WF_5G   = 3,  // 5 GHz (ch 36..165) Promiscuous RF Waterfall
    RF_MODE_ZIGBEE  = 4,  // Native IEEE 802.15.4 Hardware RF Energy Sweep (2405..2480 MHz) + Sniffer
} rf_mode_t;

#define RF_WF_COLS 64
#define RF_WF_ROWS 72

typedef struct {
    rf_mode_t mode;
    uint8_t tune_ch;          // Active channel in CSI mode
    bool tune_5g;             // Band for CSI mode
    uint32_t pkt_total;       // Total sniffed packets in current mode
    uint32_t pkt_per_sec;     // Smoothed packets/sec
    uint32_t csi_frames;      // Total CSI I/Q frames received
    int8_t last_rssi;         // Latest packet RSSI dBm
    uint8_t motion_idx;       // 0..100 CSI motion radar metric
    uint8_t csi_bins[RF_WF_COLS];     // Latest normalized subcarrier amplitudes 0..255
    int8_t ch2_rssi[14];              // 2.4G ch 1..13 peak dBm
    int8_t ch5_rssi[12];              // 5G 12 channels peak dBm
    int8_t zb_ed_dbm[16];             // 802.15.4 ch 11..26 hardware energy dBm
    uint32_t zb_pkts;                 // 802.15.4 sniffed frame count
    int8_t zb_last_rssi;
    uint8_t zb_last_len;
    uint8_t wf[RF_WF_ROWS][RF_WF_COLS]; // Scrolling waterfall ring (0..255)
    int wf_head;
} rf_state_t;

void rf_sdr_init(void);
void rf_sdr_set_mode(rf_mode_t mode);
rf_mode_t rf_sdr_get_mode(void);
void rf_sdr_step_channel(int delta);
void rf_sdr_toggle_csi_band(void);
void rf_sdr_tick(void);
void rf_sdr_snapshot(rf_state_t *out);
uint16_t rf_heat_color(uint8_t v);
