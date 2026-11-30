#include "wifi_portal.h"
#include "board_hw.h"
#include "acoustic_modem.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs.h"

static const char *TAG = "wifi_portal";

#define AP_SSID_DEFAULT "NM-CYD-C5"
#define AP_PASS_DEFAULT "cyd12345"

#define BIT_STA_GOT_IP  BIT0
#define BIT_STA_FAIL    BIT1

static EventGroupHandle_t s_ev = NULL;
static SemaphoreHandle_t s_mtx = NULL;
static esp_netif_t *s_sta_netif = NULL;
static esp_netif_t *s_ap_netif = NULL;
static httpd_handle_t s_httpd = NULL;

static wifi_status_t s_status = {
    .mode = "AP",
    .ip = "192.168.4.1",
    .ssid = AP_SSID_DEFAULT,
    .sta_connected = false,
};
static scanned_ap_t s_aps[MAX_SCAN_APS];
static int s_ap_count = 0;

static void url_decode(const char *src, char *dst, size_t dst_sz) {
    size_t j = 0;
    for (size_t i = 0; src[i] && j + 1 < dst_sz; i++) {
        if (src[i] == '+') {
            dst[j++] = ' ';
        } else if (src[i] == '%' && src[i + 1] && src[i + 2]) {
            char hex[3] = { src[i + 1], src[i + 2], 0 };
            dst[j++] = (char)strtol(hex, NULL, 16);
            i += 2;
        } else {
            dst[j++] = src[i];
        }
    }
    dst[j] = '\0';
}

static void save_wifi_nvs(const char *ssid, const char *pass) {
    nvs_handle_t h;
    if (nvs_open("cyd_wifi", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid);
        nvs_set_str(h, "pass", pass ? pass : "");
        nvs_commit(h);
        nvs_close(h);
    }
}

bool wifi_portal_load_saved_pass(const char *ssid, char *pass_out, size_t pass_len) {
    if (!ssid || !pass_out || pass_len == 0) return false;
    pass_out[0] = '\0';
    nvs_handle_t h;
    if (nvs_open("cyd_wifi", NVS_READONLY, &h) != ESP_OK) return false;
    char saved_ssid[33] = {0};
    size_t slen = sizeof(saved_ssid);
    bool ok = false;
    if (nvs_get_str(h, "ssid", saved_ssid, &slen) == ESP_OK && strcmp(saved_ssid, ssid) == 0) {
        size_t plen = pass_len;
        if (nvs_get_str(h, "pass", pass_out, &plen) == ESP_OK) ok = true;
    }
    nvs_close(h);
    return ok;
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        s_status.sta_connected = false;
        strcpy(s_status.mode, "AP");
        strcpy(s_status.ip, "192.168.4.1");
        strcpy(s_status.ssid, AP_SSID_DEFAULT);
        xSemaphoreGive(s_mtx);
        xEventGroupSetBits(s_ev, BIT_STA_FAIL);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        s_status.sta_connected = true;
        strcpy(s_status.mode, "STA");
        snprintf(s_status.ip, sizeof(s_status.ip), IPSTR, IP2STR(&ev->ip_info.ip));
        xSemaphoreGive(s_mtx);
        ESP_LOGI(TAG, "STA Got IPv4: %s", s_status.ip);
        board_rgb_set(0, 35, 10);
        xEventGroupSetBits(s_ev, BIT_STA_GOT_IP);
    }
}

int wifi_portal_scan(scanned_ap_t *out, int max_out) {
    wifi_scan_config_t sc = {
        .ssid = NULL,
        .bssid = NULL,
        .channel = 0,
        .show_hidden = false,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active.min = 60,
        .scan_time.active.max = 120,
    };
    esp_wifi_scan_stop();
    if (esp_wifi_scan_start(&sc, true) != ESP_OK) {
        return 0;
    }
    uint16_t num = 0;
    esp_wifi_scan_get_ap_num(&num);
    if (num == 0) return 0;
    if (num > 64) num = 64;

    wifi_ap_record_t *recs = calloc(num, sizeof(wifi_ap_record_t));
    if (!recs) return 0;
    if (esp_wifi_scan_get_ap_records(&num, recs) != ESP_OK) {
        free(recs);
        return 0;
    }

    // Deduplicate by (SSID + band) keeping strongest RSSI
    scanned_ap_t tmp[MAX_SCAN_APS];
    int count = 0;
    int c5g = 0;
    for (int i = 0; i < num; i++) {
        const char *ssid = (const char *)recs[i].ssid;
        if (!ssid[0]) continue;
        bool is_5g = (recs[i].primary > 14);
        int dup = -1;
        for (int j = 0; j < count; j++) {
            if (strcmp(tmp[j].ssid, ssid) == 0 && tmp[j].is_5g == is_5g) {
                dup = j;
                break;
            }
        }
        if (dup >= 0) {
            if (recs[i].rssi > tmp[dup].rssi) {
                tmp[dup].rssi = recs[i].rssi;
                tmp[dup].channel = recs[i].primary;
            }
            continue;
        }
        if (count >= MAX_SCAN_APS) continue;
        strncpy(tmp[count].ssid, ssid, 32);
        tmp[count].ssid[32] = '\0';
        tmp[count].rssi = recs[i].rssi;
        tmp[count].channel = recs[i].primary;
        tmp[count].is_5g = is_5g;
        tmp[count].open = (recs[i].authmode == WIFI_AUTH_OPEN);
        if (is_5g) c5g++;
        count++;
    }
    free(recs);

    // Sort strongest RSSI first
    for (int i = 0; i < count; i++) {
        for (int j = i + 1; j < count; j++) {
            if (tmp[j].rssi > tmp[i].rssi) {
                scanned_ap_t sw = tmp[i];
                tmp[i] = tmp[j];
                tmp[j] = sw;
            }
        }
    }

    xSemaphoreTake(s_mtx, portMAX_DELAY);
    memcpy(s_aps, tmp, count * sizeof(scanned_ap_t));
    s_ap_count = count;
    s_status.ap_count = count;
    s_status.ap_5g_count = c5g;
    xSemaphoreGive(s_mtx);

    if (out && max_out > 0) {
        int n = count < max_out ? count : max_out;
        memcpy(out, tmp, n * sizeof(scanned_ap_t));
        return n;
    }
    return count;
}

bool wifi_portal_connect_sta(const char *ssid, const char *pass) {
    if (!ssid || !ssid[0]) return false;
    wifi_config_t cfg = {0};
    strncpy((char *)cfg.sta.ssid, ssid, sizeof(cfg.sta.ssid) - 1);
    if (pass) strncpy((char *)cfg.sta.password, pass, sizeof(cfg.sta.password) - 1);
    cfg.sta.threshold.authmode = (pass && pass[0]) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

    esp_wifi_disconnect();
    xEventGroupClearBits(s_ev, BIT_STA_GOT_IP | BIT_STA_FAIL);
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());

    EventBits_t bits = xEventGroupWaitBits(s_ev, BIT_STA_GOT_IP | BIT_STA_FAIL, pdFALSE, pdFALSE, pdMS_TO_TICKS(8000));
    if (bits & BIT_STA_GOT_IP) {
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        strncpy(s_status.ssid, ssid, sizeof(s_status.ssid) - 1);
        xSemaphoreGive(s_mtx);
        save_wifi_nvs(ssid, pass ? pass : "");
        return true;
    }
    return false;
}

void wifi_portal_get_status(wifi_status_t *st) {
    if (!st) return;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    *st = s_status;
    xSemaphoreGive(s_mtx);
}

int wifi_portal_get_cached_aps(scanned_ap_t *out, int max_out) {
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    int n = s_ap_count < max_out ? s_ap_count : max_out;
    if (out && n > 0) memcpy(out, s_aps, n * sizeof(scanned_ap_t));
    xSemaphoreGive(s_mtx);
    return n;
}

// ---- HTTP Web Portal (:80) ----
static esp_err_t handle_sys(httpd_req_t *req) {
    wifi_status_t st;
    wifi_portal_get_status(&st);
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    size_t int_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024;
    size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024;
    char buf[384];
    snprintf(buf, sizeof(buf),
             "{\"board\":\"NM-CYD-C5\",\"chip\":\"ESP32-C5\",\"mode\":\"%s\",\"ipv4\":\"%s\","
             "\"ssid\":\"%s\",\"aps\":%d,\"aps_5g\":%d,\"sram_free_kb\":%u,\"psram_free_kb\":%u,"
             "\"temp_c\":%.1f,\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\"}",
             st.mode, st.ip, st.ssid, st.ap_count, st.ap_5g_count,
             (unsigned)int_free, (unsigned)psram_free, board_read_temp_c(),
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t handle_setwifi(httpd_req_t *req) {
    char q[256] = {0}, r_ssid[64] = {0}, r_pass[96] = {0}, ssid[33] = {0}, pass[65] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        if (httpd_query_key_value(q, "ssid", r_ssid, sizeof(r_ssid)) == ESP_OK)
            url_decode(r_ssid, ssid, sizeof(ssid));
        if (httpd_query_key_value(q, "pass", r_pass, sizeof(r_pass)) == ESP_OK)
            url_decode(r_pass, pass, sizeof(pass));
    }
    if (!ssid[0]) return httpd_resp_sendstr(req, "Missing ssid");
    bool ok = wifi_portal_connect_sta(ssid, pass);
    wifi_status_t st;
    wifi_portal_get_status(&st);
    char resp[160];
    snprintf(resp, sizeof(resp), ok ? "Connected to %s! New IPv4: %s" : "Failed to connect to %s", ssid, st.ip);
    return httpd_resp_sendstr(req, resp);
}

static esp_err_t handle_led(httpd_req_t *req) {
    char q[64] = {0}, rv[8] = "0", gv[8] = "0", bv[8] = "0";
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        httpd_query_key_value(q, "r", rv, sizeof(rv));
        httpd_query_key_value(q, "g", gv, sizeof(gv));
        httpd_query_key_value(q, "b", bv, sizeof(bv));
    }
    board_rgb_set((uint8_t)atoi(rv), (uint8_t)atoi(gv), (uint8_t)atoi(bv));
    return httpd_resp_sendstr(req, "OK");
}

static esp_err_t handle_acoustic(httpd_req_t *req) {
    char q[128] = {0}, raw[64] = {0}, msg[48] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "msg", raw, sizeof(raw)) == ESP_OK) {
        url_decode(raw, msg, sizeof(msg));
    }
    if (!msg[0]) strcpy(msg, "CYD-C5 OK!");
    bool ok = acoustic_tx_text(msg);
    return httpd_resp_sendstr(req, ok ? "Transmitting acoustic MFSK packet..." : "Modem busy");
}

static esp_err_t handle_root(httpd_req_t *req) {
    wifi_status_t st;
    wifi_portal_get_status(&st);
    scanned_ap_t aps[16];
    int n = wifi_portal_get_cached_aps(aps, 16);

    httpd_resp_set_type(req, "text/html");
    char hdr[640];
    snprintf(hdr, sizeof(hdr),
             "<!doctype html><html><meta name='viewport' content='width=device-width,initial-scale=1'>"
             "<body style='background:#070c17;color:#f1f5f9;font-family:sans-serif;padding:16px;max-width:560px;margin:auto'>"
             "<h2 style='color:#38bdf8;margin:0 0 8px'>NM-CYD-C5 (ESP32-C5 Dual-Band Wi-Fi 6)</h2>"
             "<p style='color:#4ade80'><b>%s %s</b> (%s) · Temp: %.1f C · Free PSRAM: %u KB</p>"
             "<h3>Scanned 2.4GHz + 5GHz Access Points</h3><div>",
             st.mode, st.ip, st.ssid, board_read_temp_c(),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    httpd_resp_sendstr_chunk(req, hdr);

    for (int i = 0; i < n; i++) {
        char btn[384];
        snprintf(btn, sizeof(btn),
                 "<button type='button' style='margin:3px;padding:6px 9px;background:#131f36;color:%s;"
                 "border:1px solid #233554;border-radius:8px;cursor:pointer' "
                 "onclick=\"document.getElementById('sid').value='%s'\">%s [%s ch%d %ddBm]</button>",
                 aps[i].is_5g ? "#c084fc" : "#38bdf8",
                 aps[i].ssid, aps[i].ssid, aps[i].is_5g ? "5G" : "2.4G", aps[i].channel, aps[i].rssi);
        httpd_resp_sendstr_chunk(req, btn);
    }

    httpd_resp_sendstr_chunk(req,
        "</div><form action='/setwifi' method='get' style='margin-top:12px'>"
        "<input id='sid' name='ssid' placeholder='Wi-Fi SSID' style='padding:8px;margin:4px'/>"
        "<input name='pass' type='password' placeholder='Password' style='padding:8px;margin:4px'/>"
        "<button type='submit' style='padding:8px 14px;background:#16a34a;color:#fff;border:none;border-radius:6px'>Connect</button></form>"
        "<p style='margin-top:14px'>RGB LED: "
        "<a style='color:#38bdf8' href='/led?r=0&g=35&b=60'>Cyan</a> | "
        "<a style='color:#4ade80' href='/led?r=0&g=50&b=0'>Green</a> | "
        "<a style='color:#c084fc' href='/led?r=40&g=0&b=50'>Purple</a> | "
        "<a style='color:#94a3b8' href='/led?r=0&g=0&b=0'>Off</a></p>"
        "</body></html>");
    return httpd_resp_sendstr_chunk(req, NULL);
}

static void start_httpd(void) {
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 6144;
    if (httpd_start(&s_httpd, &cfg) == ESP_OK) {
        httpd_uri_t u_root = { .uri = "/", .method = HTTP_GET, .handler = handle_root };
        httpd_uri_t u_sys  = { .uri = "/api/sys", .method = HTTP_GET, .handler = handle_sys };
        httpd_uri_t u_wifi = { .uri = "/setwifi", .method = HTTP_GET, .handler = handle_setwifi };
        httpd_uri_t u_led  = { .uri = "/led", .method = HTTP_GET, .handler = handle_led };
        httpd_uri_t u_ac   = { .uri = "/acoustic", .method = HTTP_GET, .handler = handle_acoustic };
        httpd_register_uri_handler(s_httpd, &u_root);
        httpd_register_uri_handler(s_httpd, &u_sys);
        httpd_register_uri_handler(s_httpd, &u_wifi);
        httpd_register_uri_handler(s_httpd, &u_led);
        httpd_register_uri_handler(s_httpd, &u_ac);
    }
}

esp_err_t wifi_portal_init(void) {
    s_ev = xEventGroupCreate();
    s_mtx = xSemaphoreCreateMutex();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_sta_netif = esp_netif_create_default_wifi_sta();
    s_ap_netif = esp_netif_create_default_wifi_ap();
    (void)s_sta_netif;
    (void)s_ap_netif;

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));

    // Configure SoftAP so NM-CYD-C5 is always reachable at 192.168.4.1
    wifi_config_t ap_cfg = {0};
    strcpy((char *)ap_cfg.ap.ssid, AP_SSID_DEFAULT);
    ap_cfg.ap.ssid_len = strlen(AP_SSID_DEFAULT);
    strcpy((char *)ap_cfg.ap.password, AP_PASS_DEFAULT);
    ap_cfg.ap.channel = 6;
    ap_cfg.ap.max_connection = 4;
    ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

#ifdef WIFI_BAND_MODE_AUTO
    esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO); // Enable Dual-Band 2.4GHz + 5GHz!
#endif
    start_httpd();

    // Auto-connect to saved Wi-Fi if present in NVS
    nvs_handle_t h;
    char saved_ssid[33] = {0}, saved_pass[65] = {0};
    if (nvs_open("cyd_wifi", NVS_READONLY, &h) == ESP_OK) {
        size_t sl = sizeof(saved_ssid), pl = sizeof(saved_pass);
        if (nvs_get_str(h, "ssid", saved_ssid, &sl) == ESP_OK && saved_ssid[0]) {
            nvs_get_str(h, "pass", saved_pass, &pl);
        }
        nvs_close(h);
    }
    if (saved_ssid[0]) {
        ESP_LOGI(TAG, "Auto-connecting saved Wi-Fi: %s", saved_ssid);
        wifi_portal_connect_sta(saved_ssid, saved_pass);
    }
    return ESP_OK;
}
