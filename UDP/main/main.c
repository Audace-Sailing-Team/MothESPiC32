// codice per la comunica in UDP con Raspberry Pi

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"

#include "lwip/err.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include <lwip/netdb.h>
#include "esp_timer.h"
#include "esp_random.h"

#define WIFI_SSID      "SSID"
#define WIFI_PASS      "PASSWORD"
#define SERVER_IP      "IP SERVER"  // IP of the machine running router.py
#define SERVER_PORT    65432
#define SEND_PERIOD_MS 100             // lower it (e.g. 100) to collect loss statistics faster

/*
 * Datagramma inviato a router.py (little-endian):
 *   magic:u32 | session:u32 | seq:u32 | tx_us:i64 | corpo JSON
 * `seq` riparte da 0 ad ogni boot e permette al ricevitore di capire
 * quanti pacchetti non sono mai arrivati; `session` (casuale) distingue
 * i riavvii. Senza questi campi la perdita sarebbe invisibile: UDP non
 * ha numeri di sequenza né ACK come TCP.
 */
#define FRAME_MAGIC 0x414F4454u  // "TDOA" in memoria little-endian

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t session;
    uint32_t seq;
    int64_t  tx_us;
} frame_header_t;

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1
#define MAX_RETRY          5

static const char *TAG = "udp_client";
static EventGroupHandle_t s_wifi_event_group;
static int s_retry_num = 0;

static void event_handler(void *arg, esp_event_base_t event_base,
                          int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *disconn = (wifi_event_sta_disconnected_t *)event_data;
        ESP_LOGW(TAG, "Disconnected (reason: %d)", disconn->reason);
        if (s_retry_num < MAX_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "Retrying Wi-Fi connection (%d/%d)...", s_retry_num, MAX_RETRY);
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_scan_and_log(void)
{
    wifi_scan_config_t scan_cfg = { .show_hidden = true };
    if (esp_wifi_scan_start(&scan_cfg, true) != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi scan failed");
        return;
    }
    uint16_t ap_count = 0;
    esp_wifi_scan_get_ap_num(&ap_count);
    wifi_ap_record_t *ap_list = calloc(ap_count, sizeof(wifi_ap_record_t));
    if (!ap_list) {
        return;
    }
    if (esp_wifi_scan_get_ap_records(&ap_count, ap_list) == ESP_OK) {
        ESP_LOGI(TAG, "Visible 2.4 GHz networks (%u):", ap_count);
        for (uint16_t i = 0; i < ap_count; i++) {
            ESP_LOGI(TAG, "  [%2d] SSID: '%s' | ch: %d | rssi: %d | auth: %d",
                     i + 1, (char *)ap_list[i].ssid, ap_list[i].primary,
                     ap_list[i].rssi, ap_list[i].authmode);
        }
    }
    free(ap_list);
}

static bool wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
            .threshold.authmode = WIFI_AUTH_OPEN,
            .pmf_cfg = {
                .capable = true,
                .required = false,
            },
        },
    };
    wifi_country_t country = {
        .cc = "IT",
        .schan = 1,
        .nchan = 13,
        .policy = WIFI_COUNTRY_POLICY_MANUAL,
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_country(&country));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE,
        pdFALSE,
        portMAX_DELAY);

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "Connected to Wi-Fi SSID: %s", WIFI_SSID);
        return true;
    }

    ESP_LOGE(TAG, "Failed to connect to Wi-Fi SSID: %s", WIFI_SSID);
    wifi_scan_and_log();
    return false;
}

/*
 * Strutture dati di telemetria (allineate a core/src/main.c):
 *  - gps_data_t: stato fix, posizione, velocita', quota, satelliti, data/ora UTC
 *  - telemetry_data_t: dati Core 1 (ultrasuoni + IMU) e Core 0 (GPS)
 */
typedef struct {
    bool valid;
    float latitude;
    float longitude;
    float speed_kmh;
    float altitude_m;
    int satellites;
    int fix_quality;
    int day, month, year;
    int hour, min, sec;
} gps_data_t;

typedef struct {
    // Dati Core 1 (US + IMU BNO08x)
    float dist_mm;
    bool us_valid;
    float heading;
    float roll;
    float pitch;
    bool imu_valid;
    float accel_x;
    float accel_y;
    float accel_z;
    bool accel_valid;

    // Dati Core 0 (GPS)
    gps_data_t gps;
} telemetry_data_t;

/* 1472 B e' il payload massimo che evita la frammentazione IP su Wi-Fi (MTU 1500) */
#define DATAGRAM_MAX_BODY (1472 - sizeof(frame_header_t))

typedef struct {
    char *buf;
    size_t cap;
    size_t pos;
    bool need_comma;
    bool error;
} json_writer_t;

__attribute__((format(printf, 2, 3)))
static void jw_appendf(json_writer_t *jw, const char *fmt, ...)
{
    if (jw->error || jw->pos >= jw->cap) {
        jw->error = true;
        return;
    }

    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(jw->buf + jw->pos, jw->cap - jw->pos, fmt, args);
    va_end(args);

    if (n < 0 || (size_t)n >= (jw->cap - jw->pos)) {
        jw->error = true;
        return;
    }
    jw->pos += (size_t)n;
}

static void jw_begin_obj(json_writer_t *jw, const char *key)
{
    if (jw->need_comma) {
        jw_appendf(jw, ",");
    }
    if (key != NULL) {
        jw_appendf(jw, "\"%s\":{", key);
    } else {
        jw_appendf(jw, "{");
    }
    jw->need_comma = false;
}

static void jw_end_obj(json_writer_t *jw)
{
    jw_appendf(jw, "}");
    jw->need_comma = true;
}

static void jw_key(json_writer_t *jw, const char *key)
{
    if (jw->need_comma) {
        jw_appendf(jw, ",");
    }
    jw_appendf(jw, "\"%s\":", key);
    jw->need_comma = true;
}

static void jw_float(json_writer_t *jw, const char *key, int decimals, float val)
{
    jw_key(jw, key);
    if (isfinite(val)) {
        jw_appendf(jw, "%.*f", decimals, (double)val);
    } else {
        jw_appendf(jw, "null");
    }
}

static void jw_bool(json_writer_t *jw, const char *key, bool val)
{
    jw_key(jw, key);
    jw_appendf(jw, "%s", val ? "true" : "false");
}

static void jw_int(json_writer_t *jw, const char *key, int val)
{
    jw_key(jw, key);
    jw_appendf(jw, "%d", val);
}

/*
 * Serializza telemetry_data_t in JSON compatto (senza terminatore NUL nel payload).
 * Ritorna la lunghezza del JSON in byte (> 0), oppure -1 in caso di overflow/errore.
 */
static int telemetry_to_json(const telemetry_data_t *t, char *buf, size_t cap)
{
    if (t == NULL || buf == NULL) {
        return -1;
    }

    json_writer_t jw = { .buf = buf, .cap = cap };

    jw_begin_obj(&jw, NULL);
    jw_float(&jw, "dist_mm", 1, t->dist_mm);
    jw_bool(&jw, "us_valid", t->us_valid);
    jw_float(&jw, "heading", 2, t->heading);
    jw_float(&jw, "roll", 2, t->roll);
    jw_float(&jw, "pitch", 2, t->pitch);
    jw_bool(&jw, "imu_valid", t->imu_valid);
    jw_float(&jw, "accel_x", 2, t->accel_x);
    jw_float(&jw, "accel_y", 2, t->accel_y);
    jw_float(&jw, "accel_z", 2, t->accel_z);
    jw_bool(&jw, "accel_valid", t->accel_valid);

    jw_begin_obj(&jw, "gps");
    jw_bool(&jw, "valid", t->gps.valid);
    jw_float(&jw, "latitude", 6, t->gps.latitude);
    jw_float(&jw, "longitude", 6, t->gps.longitude);
    jw_float(&jw, "speed_kmh", 2, t->gps.speed_kmh);
    jw_float(&jw, "altitude_m", 1, t->gps.altitude_m);
    jw_int(&jw, "satellites", t->gps.satellites);
    jw_int(&jw, "fix_quality", t->gps.fix_quality);
    jw_int(&jw, "day", t->gps.day);
    jw_int(&jw, "month", t->gps.month);
    jw_int(&jw, "year", t->gps.year);
    jw_int(&jw, "hour", t->gps.hour);
    jw_int(&jw, "min", t->gps.min);
    jw_int(&jw, "sec", t->gps.sec);
    jw_end_obj(&jw);

    jw_end_obj(&jw);

    if (jw.error) {
        return -1;
    }
    return (int)jw.pos;
}

static void telemetry_populate_mock(uint32_t seq, int64_t tx_us, telemetry_data_t *t)
{
    double t_s = (tx_us > 0) ? ((double)tx_us * 1e-6) : 0.0;

    // Dati simulati Core 1 (US + IMU BNO08x)
    t->us_valid = ((seq % 50U) != 49U);
    if (t->us_valid) {
        t->dist_mm = 750.0f + 350.0f * sinf((float)(t_s * 0.7));
    }

    float heading = fmodf(180.0f + 45.0f * sinf((float)(t_s * 0.15)), 360.0f);
    if (heading < 0.0f) {
        heading += 360.0f;
    }
    t->heading = heading;
    t->roll = 12.0f * sinf((float)(t_s * 0.5));
    t->pitch = 4.5f * cosf((float)(t_s * 0.35));
    t->imu_valid = true;

    t->accel_x = 0.45f * sinf((float)(t_s * 0.9));
    t->accel_y = 0.60f * cosf((float)(t_s * 0.7));
    t->accel_z = 9.81f + 0.35f * sinf((float)(t_s * 1.3));
    t->accel_valid = true;

    // Dati simulati Core 0 (GPS)
    t->gps.valid = true;
    t->gps.latitude = 45.795961f + 0.00015f * sinf((float)(t_s * 0.05));
    t->gps.longitude = 10.835739f + 0.00015f * cosf((float)(t_s * 0.05));
    t->gps.speed_kmh = 18.0f + 3.0f * sinf((float)(t_s * 0.25));
    t->gps.altitude_m = 65.0f + 0.5f * sinf((float)(t_s * 0.1));
    t->gps.satellites = 8 + (int)(seq % 3U);
    t->gps.fix_quality = 1;

    uint32_t elapsed_s = (tx_us > 0) ? (uint32_t)(tx_us / 1000000LL) : 0U;
    uint32_t utc_s = 12U * 3600U + elapsed_s;
    t->gps.day = 12;
    t->gps.month = 12;
    t->gps.year = 2026;
    t->gps.hour = (int)((utc_s / 3600U) % 24U);
    t->gps.min = (int)((utc_s / 60U) % 60U);
    t->gps.sec = (int)(utc_s % 60U);
}

static void udp_client_task(void *pvParameters)
{
    uint8_t datagram[sizeof(frame_header_t) + DATAGRAM_MAX_BODY + 1];
    telemetry_data_t telemetry = {0};
    uint32_t seq = 0;
    frame_header_t hdr = {
        .magic = FRAME_MAGIC,
        .session = esp_random(),
        .seq = 0,
        .tx_us = 0,
    };
    struct sockaddr_in dest_addr = {
        .sin_addr.s_addr = inet_addr(SERVER_IP),
        .sin_family = AF_INET,
        .sin_port = htons(SERVER_PORT),
    };

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Unable to create socket: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Socket created, sending to %s:%d", SERVER_IP, SERVER_PORT);
    ESP_LOGI(TAG, "Session 0x%08" PRIx32 ", period %d ms", hdr.session, SEND_PERIOD_MS);

    while (1) {
        hdr.seq = seq;
        hdr.tx_us = esp_timer_get_time();
        telemetry_populate_mock(seq, hdr.tx_us, &telemetry);

        int body_len = telemetry_to_json(&telemetry,
                                         (char *)(datagram + sizeof(hdr)),
                                         DATAGRAM_MAX_BODY + 1);
        if (body_len <= 0 || (size_t)body_len > DATAGRAM_MAX_BODY) {
            ESP_LOGE(TAG, "Telemetry JSON serialization failed or exceeded MTU (seq %" PRIu32 ")", seq);
        } else {
            size_t pkt_len = sizeof(hdr) + (size_t)body_len;
            memcpy(datagram, &hdr, sizeof(hdr));

            int err = sendto(sock, datagram, pkt_len, 0,
                             (struct sockaddr *)&dest_addr, sizeof(dest_addr));
            if (err < 0) {
                ESP_LOGE(TAG, "Send failed (seq %" PRIu32 "): errno %d", seq, errno);
            } else if (err != (int)pkt_len) {
                ESP_LOGW(TAG, "Short send (seq %" PRIu32 "): %d/%u bytes",
                         seq, err, (unsigned)pkt_len);
            } else {
                ESP_LOGI(TAG, "Sent seq=%" PRIu32 " (%u B datagram, %d B body, t=%lld us)",
                         seq, (unsigned)pkt_len, body_len, (long long)hdr.tx_us);
            }
        }

        seq++;
        vTaskDelay(pdMS_TO_TICKS(SEND_PERIOD_MS));
    }

    close(sock);
    vTaskDelete(NULL);
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    if (wifi_init_sta()) {
        xTaskCreate(udp_client_task, "udp_client", 6144, NULL, 5, NULL);
    }
}
