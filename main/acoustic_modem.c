#include "acoustic_modem.h"
#include "board_pins.h"
#include "board_hw.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "acoustic";

// Shared 16-Tone MFSK Protocol (matches FlowAI Studio Phone Web Audio Modem!)
#define AC_STEP_HZ      150
#define AC_AUD_BASE_HZ  1200
#define AC_ULT_BASE_HZ  14800
#define AC_SYM_MS       60
#define AC_SYNC_MS      120

#define FFT_N           128
#define RX_SAMPLE_HZ    12000  // 0..6000 Hz Nyquist -> 64 FFT bins (~93.75 Hz/bin)

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static acoustic_state_t s_ac;
static adc_oneshot_unit_handle_t s_adc = NULL;
static bool s_ledc_ok = false;

// TX queue (non-blocking trigger from UI or HTTP -> plays in background task!)
static char s_tx_buf[48] = {0};
static volatile bool s_tx_pending = false;

// RX MFSK decoder state
static int s_rx_state = 0; // 0=idle, 1=got sync_a, 2=receiving nibbles
static int s_rx_last_sym = -1;
static int s_rx_prev_nib = -1;
static uint8_t s_rx_nibbles[128];
static int s_rx_nib_cnt = 0;

static uint8_t crc8_calc(const uint8_t *data, int len) {
    uint8_t c = 0x5A;
    for (int i = 0; i < len; i++) {
        c = (uint8_t)(((c << 1) | (c >> 7)) ^ data[i]);
    }
    return c;
}

static void tone_set(uint32_t freq_hz) {
    if (!s_ledc_ok) return;
    if (freq_hz < 100) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        return;
    }
    ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, freq_hz);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 128); // 50% duty (8-bit)
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void push_wf_row_locked(const uint8_t row[AC_WF_COLS]) {
    s_ac.wf_head = (s_ac.wf_head + AC_WF_ROWS - 1) % AC_WF_ROWS;
    memcpy(s_ac.wf[s_ac.wf_head], row, AC_WF_COLS);
    memcpy(s_ac.spec, row, AC_WF_COLS);
}

static void synth_tx_waterfall_bin(uint16_t freq_hz) {
    // Map current TX tone frequency into the 64-bin live waterfall display
    // Audible view: 0..4800 Hz (75 Hz/bin); Ultrasonic view: 14000..18800 Hz (75 Hz/bin)
    uint8_t row[AC_WF_COLS];
    memset(row, 8, sizeof(row));
    int f0 = s_ac.ultrasonic ? 14000 : 0;
    int bin = ((int)freq_hz - f0) * AC_WF_COLS / 4800;
    if (bin >= 0 && bin < AC_WF_COLS) {
        row[bin] = 255;
        if (bin > 0) row[bin - 1] = 155;
        if (bin + 1 < AC_WF_COLS) row[bin + 1] = 155;
        if (bin > 1) row[bin - 2] = 65;
        if (bin + 2 < AC_WF_COLS) row[bin + 2] = 65;
    }
    portENTER_CRITICAL(&s_lock);
    s_ac.cur_freq_hz = freq_hz;
    push_wf_row_locked(row);
    portEXIT_CRITICAL(&s_lock);
}

static void emit_tone(uint16_t freq_hz, int dur_ms) {
    tone_set(freq_hz);
    int steps = dur_ms / 20;
    if (steps < 1) steps = 1;
    for (int i = 0; i < steps; i++) {
        synth_tx_waterfall_bin(freq_hz);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void tx_packet_blocking(const char *text) {
    int len = (int)strlen(text);
    if (len <= 0) return;
    if (len > 40) len = 40;

    uint16_t base = s_ac.ultrasonic ? AC_ULT_BASE_HZ : AC_AUD_BASE_HZ;
    uint16_t sync_a = (uint16_t)(base - 300);
    uint16_t sync_b = (uint16_t)(base + 17 * AC_STEP_HZ);
    uint16_t rep_hz = (uint16_t)(base + 16 * AC_STEP_HZ);
    uint16_t end_hz = (uint16_t)(base + 18 * AC_STEP_HZ);

    uint8_t frame[44];
    frame[0] = (uint8_t)len;
    memcpy(frame + 1, text, len);
    frame[1 + len] = crc8_calc(frame, 1 + len);
    int total_bytes = len + 2;

    portENTER_CRITICAL(&s_lock);
    s_ac.tx_active = true;
    strncpy(s_ac.last_tx, text, sizeof(s_ac.last_tx) - 1);
    s_ac.last_tx[sizeof(s_ac.last_tx) - 1] = '\0';
    portEXIT_CRITICAL(&s_lock);

    board_rgb_set(0, 45, 60);
    emit_tone(sync_a, AC_SYNC_MS);
    emit_tone(sync_b, AC_SYNC_MS);

    int prev_nib = -1;
    for (int i = 0; i < total_bytes; i++) {
        uint8_t nibs[2] = { (uint8_t)((frame[i] >> 4) & 0x0F), (uint8_t)(frame[i] & 0x0F) };
        for (int k = 0; k < 2; k++) {
            uint8_t nb = nibs[k];
            uint16_t hz;
            if ((int)nb == prev_nib) {
                hz = rep_hz;
                prev_nib = -2; // next symbol can safely return to same nibble
            } else {
                hz = (uint16_t)(base + nb * AC_STEP_HZ);
                prev_nib = nb;
            }
            emit_tone(hz, AC_SYM_MS);
        }
    }
    emit_tone(end_hz, AC_SYNC_MS);
    tone_set(0);

    // Push 2 quiet rows to visually separate packet in waterfall
    uint8_t quiet[AC_WF_COLS];
    memset(quiet, 6, sizeof(quiet));
    portENTER_CRITICAL(&s_lock);
    push_wf_row_locked(quiet);
    s_ac.tx_active = false;
    s_ac.tx_count++;
    s_ac.cur_freq_hz = 0;
    portEXIT_CRITICAL(&s_lock);
    board_rgb_set(0, 25, 40);
    ESP_LOGI(TAG, "Acoustic TX done (%s, %d bytes): %s", s_ac.ultrasonic ? "ULT" : "AUD", len, text);
}

// Fast in-place 128-point Radix-2 Cooley-Tukey FFT
static void fft128(float *re, float *im) {
    int n = FFT_N;
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = re[i]; re[i] = re[j]; re[j] = tr;
            float ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        float ang = -2.0f * 3.14159265f / (float)len;
        float wlen_r = cosf(ang), wlen_i = sinf(ang);
        for (int i = 0; i < n; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (int j = 0; j < len / 2; j++) {
                float ur = re[i + j], ui = im[i + j];
                float vr = re[i + j + len / 2] * wr - im[i + j + len / 2] * wi;
                float vi = re[i + j + len / 2] * wi + im[i + j + len / 2] * wr;
                re[i + j] = ur + vr;
                im[i + j] = ui + vi;
                re[i + j + len / 2] = ur - vr;
                im[i + j + len / 2] = ui - vi;
                float nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }
}

static void rx_decode_peak(uint16_t peak_hz, uint8_t peak_mag) {
    if (peak_mag < 85 || s_ac.ultrasonic) return; // ADC 12kSPS covers audible 0..6kHz band
    int sym = -99;
    if (abs((int)peak_hz - (AC_AUD_BASE_HZ - 300)) < 75) sym = 100;       // SYNC_A
    else if (abs((int)peak_hz - (AC_AUD_BASE_HZ + 17 * AC_STEP_HZ)) < 75) sym = 101; // SYNC_B
    else if (abs((int)peak_hz - (AC_AUD_BASE_HZ + 18 * AC_STEP_HZ)) < 75) sym = 102; // END
    else if (abs((int)peak_hz - (AC_AUD_BASE_HZ + 16 * AC_STEP_HZ)) < 75) sym = 16;  // REPEAT
    else {
        int idx = ((int)peak_hz - AC_AUD_BASE_HZ + AC_STEP_HZ / 2) / AC_STEP_HZ;
        if (idx >= 0 && idx < 16 && abs((int)peak_hz - (AC_AUD_BASE_HZ + idx * AC_STEP_HZ)) < 70) {
            sym = idx;
        }
    }
    if (sym == -99 || sym == s_rx_last_sym) return;
    s_rx_last_sym = sym;

    if (sym == 100) {
        s_rx_state = 1;
        s_rx_nib_cnt = 0;
        s_rx_prev_nib = -1;
    } else if (sym == 101 && s_rx_state == 1) {
        s_rx_state = 2;
        s_rx_nib_cnt = 0;
        s_rx_prev_nib = -1;
    } else if (sym == 102 && s_rx_state == 2) {
        if (s_rx_nib_cnt >= 6 && (s_rx_nib_cnt % 2) == 0) {
            int nbytes = s_rx_nib_cnt / 2;
            uint8_t pkt[64];
            for (int i = 0; i < nbytes && i < 64; i++) {
                pkt[i] = (uint8_t)((s_rx_nibbles[i * 2] << 4) | s_rx_nibbles[i * 2 + 1]);
            }
            int plen = pkt[0];
            if (plen > 0 && plen + 2 == nbytes && crc8_calc(pkt, plen + 1) == pkt[plen + 1]) {
                portENTER_CRITICAL(&s_lock);
                int clen = plen < (int)sizeof(s_ac.last_rx) - 1 ? plen : (int)sizeof(s_ac.last_rx) - 1;
                memcpy(s_ac.last_rx, pkt + 1, clen);
                s_ac.last_rx[clen] = '\0';
                s_ac.rx_count++;
                portEXIT_CRITICAL(&s_lock);
                ESP_LOGI(TAG, "Acoustic RX decoded: %s", s_ac.last_rx);
            }
        }
        s_rx_state = 0;
    } else if (s_rx_state == 2 && s_rx_nib_cnt < 126) {
        int val = (sym == 16) ? s_rx_prev_nib : sym;
        if (val >= 0 && val < 16) {
            s_rx_nibbles[s_rx_nib_cnt++] = (uint8_t)val;
            s_rx_prev_nib = val;
        }
    }
}

static void acoustic_task(void *arg) {
    float re[FFT_N], im[FFT_N];
    while (1) {
        if (s_tx_pending) {
            char msg[48];
            portENTER_CRITICAL(&s_lock);
            strncpy(msg, s_tx_buf, sizeof(msg) - 1);
            msg[sizeof(msg) - 1] = '\0';
            s_tx_pending = false;
            portEXIT_CRITICAL(&s_lock);
            tx_packet_blocking(msg);
            continue;
        }

        if (s_ac.rx_mic_on && s_adc) {
            // Capture 128 ADC samples at ~12 kSPS (83us/sample) on GPIO 3
            float mean = 0.0f;
            int raw_buf[FFT_N];
            int64_t t_next = esp_timer_get_time();
            for (int i = 0; i < FFT_N; i++) {
                int raw = 0;
                adc_oneshot_read(s_adc, ADC_CHANNEL_2, &raw);
                raw_buf[i] = raw;
                mean += (float)raw;
                t_next += (1000000 / RX_SAMPLE_HZ);
                while (esp_timer_get_time() < t_next) { /* busy wait ~40us */ }
            }
            mean /= (float)FFT_N;
            for (int i = 0; i < FFT_N; i++) {
                float win = 0.5f * (1.0f - cosf(2.0f * 3.14159265f * i / (FFT_N - 1)));
                re[i] = ((float)raw_buf[i] - mean) * win;
                im[i] = 0.0f;
            }
            fft128(re, im);

            uint8_t row[AC_WF_COLS];
            int best_bin = 1;
            float best_mag = 0.0f;
            for (int b = 0; b < AC_WF_COLS; b++) {
                float mag = sqrtf(re[b] * re[b] + im[b] * im[b]) / 18.0f;
                if (b == 0) mag = 0.0f; // suppress DC
                if (mag > best_mag) { best_mag = mag; best_bin = b; }
                int v = (int)mag;
                if (v > 255) v = 255;
                row[b] = (uint8_t)v;
            }
            uint16_t peak_hz = (uint16_t)((best_bin * RX_SAMPLE_HZ) / FFT_N);
            portENTER_CRITICAL(&s_lock);
            s_ac.cur_freq_hz = (best_mag > 25.0f) ? peak_hz : 0;
            push_wf_row_locked(row);
            portEXIT_CRITICAL(&s_lock);
            rx_decode_peak(peak_hz, row[best_bin]);
            vTaskDelay(pdMS_TO_TICKS(15));
        } else {
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }
}

void acoustic_init(void) {
    memset(&s_ac, 0, sizeof(s_ac));
    strcpy(s_ac.last_rx, "(tap TX or connect mic -> GPIO3)");

    ledc_timer_config_t tcfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz = 2000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_channel_config_t ccfg = {
        .gpio_num = PIN_AUDIO_OUT,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    if (ledc_timer_config(&tcfg) == ESP_OK && ledc_channel_config(&ccfg) == ESP_OK) {
        s_ledc_ok = true;
        ESP_LOGI(TAG, "LEDC acoustic modem TX ready on GPIO %d", PIN_AUDIO_OUT);
    }

    adc_oneshot_unit_init_cfg_t acfg = { .unit_id = ADC_UNIT_1 };
    if (adc_oneshot_new_unit(&acfg, &s_adc) == ESP_OK) {
        adc_oneshot_chan_cfg_t chcfg = {
            .bitwidth = ADC_BITWIDTH_DEFAULT,
            .atten = ADC_ATTEN_DB_12,
        };
        adc_oneshot_config_channel(s_adc, ADC_CHANNEL_2, &chcfg);
        ESP_LOGI(TAG, "ADC1 CH2 (GPIO %d) acoustic FFT RX ready", PIN_MIC_ADC);
    }

    xTaskCreate(acoustic_task, "acoustic", 4096, NULL, 4, NULL);
}

void acoustic_set_ultrasonic(bool ult) {
    portENTER_CRITICAL(&s_lock);
    s_ac.ultrasonic = ult;
    memset(s_ac.wf, 0, sizeof(s_ac.wf));
    portEXIT_CRITICAL(&s_lock);
}

void acoustic_set_rx_mic(bool on) {
    portENTER_CRITICAL(&s_lock);
    s_ac.rx_mic_on = on;
    portEXIT_CRITICAL(&s_lock);
}

bool acoustic_tx_text(const char *text) {
    if (!text || !text[0] || s_ac.tx_active) return false;
    portENTER_CRITICAL(&s_lock);
    strncpy(s_tx_buf, text, sizeof(s_tx_buf) - 1);
    s_tx_buf[sizeof(s_tx_buf) - 1] = '\0';
    s_tx_pending = true;
    portEXIT_CRITICAL(&s_lock);
    return true;
}

void acoustic_tick(void) {
    // Handled asynchronously in acoustic_task for jitter-free tone & FFT timing
}

void acoustic_snapshot(acoustic_state_t *out) {
    if (!out) return;
    portENTER_CRITICAL(&s_lock);
    *out = s_ac;
    portEXIT_CRITICAL(&s_lock);
}
