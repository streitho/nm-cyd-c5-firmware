#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define MAX_SCAN_APS 40

typedef struct {
    char ssid[33];
    int8_t rssi;
    uint8_t channel;
    bool is_5g;
    bool open;
} scanned_ap_t;

typedef struct {
    char mode[8];      // "STA" or "AP"
    char ip[20];       // e.g. "10.0.56.120" or "192.168.4.1"
    char ssid[33];
    bool sta_connected;
    int ap_count;
    int ap_5g_count;
} wifi_status_t;

esp_err_t wifi_portal_init(void);
int wifi_portal_scan(scanned_ap_t *out, int max_out);
bool wifi_portal_connect_sta(const char *ssid, const char *pass);
void wifi_portal_get_status(wifi_status_t *st);
int wifi_portal_get_cached_aps(scanned_ap_t *out, int max_out);
bool wifi_portal_load_saved_pass(const char *ssid, char *pass_out, size_t pass_len);
