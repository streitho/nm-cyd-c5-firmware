#pragma once

#include <stdbool.h>
#include <stdint.h>

#define AC_WF_COLS 64
#define AC_WF_ROWS 72

typedef struct {
    bool ultrasonic;       // false = Audible (1.2-3.9 kHz), true = Near-Ultrasonic (14.5-17.5 kHz)
    bool tx_active;        // Currently transmitting an acoustic packet
    bool rx_mic_on;        // Sampling ADC GPIO 3 for live mic FFT waterfall + MFSK decode
    uint16_t cur_freq_hz;  // Current TX or dominant RX peak frequency (Hz)
    uint32_t tx_count;
    uint32_t rx_count;
    char last_tx[48];
    char last_rx[48];
    uint8_t spec[AC_WF_COLS];               // Current spectrum bins (0..255)
    uint8_t wf[AC_WF_ROWS][AC_WF_COLS];     // Scrolling audio frequency waterfall
    int wf_head;
} acoustic_state_t;

void acoustic_init(void);
void acoustic_set_ultrasonic(bool ult);
void acoustic_set_rx_mic(bool on);
bool acoustic_tx_text(const char *text);
void acoustic_tick(void);
void acoustic_snapshot(acoustic_state_t *out);
