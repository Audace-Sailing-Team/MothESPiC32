// codice per la comunica in UDP con Raspberry Pi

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

#define WIFI_SSID      "JoJo Gays - 2.4"
#define WIFI_PASS      "ImumOccupancy1to0"
#define SERVER_IP      "192.168.1.2"  // IP of the machine running router.py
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
 * Corpo del datagramma: JSON con i dati aggregati dei tre moduli remoti.
 * Sono 891 B (911 B col frame header) contro i 38 B del test "Hello":
 * serve a misurare come viaggia un pacchetto realistico. Il terminatore
 * NUL non fa parte del JSON, per questo si inviano `sizeof(body) - 1` byte.
 */
static const char body[] =
    "{\n"
    "        \"timestamp\": \"2026-06-08 17:31:11.701262\",\n"
    "        \"input_data\": {\n"
    "            \"rm1/gps/lat\": null,\n"
    "            \"rm1/last_timestamp\": \"2026-06-08 17:31:11.698321\",\n"
    "            \"rm1/gps/long\": null,\n"
    "            \"rm2/gps/lat\": 45.79596083333333,\n"
    "            \"rm2/last_timestamp\": \"2026-06-08 17:31:11.246102\",\n"
    "            \"rm2/gps/lon\": 10.835739333333333,\n"
    "            \"rm2/gps/valid\": \"A\",\n"
    "            \"rm2/gps/sats\": \"06\",\n"
    "            \"rm1/imu/ax\": -0.24,\n"
    "            \"rm1/imu/ay\": 0.88,\n"
    "            \"rm1/imu/az\": 10.05,\n"
    "            \"rm1/imu/gx\": 0.0,\n"
    "            \"rm1/imu/gy\": 0.002181661564992912,\n"
    "            \"rm1/imu/gz\": 0.0,\n"
    "            \"rm1/imu/roll\": 0.0,\n"
    "            \"rm1/imu/pitch\": -1.125,\n"
    "            \"rm1/imu/yaw\": -5.125,\n"
    "            \"rm3/env/temp\": 30.4,\n"
    "            \"rm3/last_timestamp\": \"2026-06-08 17:31:10.953951\",\n"
    "            \"rm3/env/hum\": 44.4\n"
    "        }\n"
    "    }";

/* 1472 B e' il payload massimo che evita la frammentazione IP su Wi-Fi (MTU 1500) */
#define DATAGRAM_MAX_BODY (1472 - sizeof(frame_header_t))
_Static_assert(sizeof(body) - 1 <= DATAGRAM_MAX_BODY,
               "corpo troppo grande: verrebbe frammentato a livello IP");

static void udp_client_task(void *pvParameters)
{
    uint8_t datagram[sizeof(frame_header_t) + sizeof(body) - 1];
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
        memcpy(datagram, &hdr, sizeof(hdr));
        memcpy(datagram + sizeof(hdr), body, sizeof(body) - 1);

        int err = sendto(sock, datagram, sizeof(datagram), 0,
                         (struct sockaddr *)&dest_addr, sizeof(dest_addr));
        if (err < 0) {
            ESP_LOGE(TAG, "Send failed (seq %" PRIu32 "): errno %d", seq, errno);
        } else if (err != (int)sizeof(datagram)) {
            ESP_LOGW(TAG, "Short send (seq %" PRIu32 "): %d/%u bytes",
                     seq, err, (unsigned)sizeof(datagram));
        } else {
            ESP_LOGI(TAG, "Sent seq=%" PRIu32 " (%u B datagram, %u B body, t=%lld us)",
                     seq, (unsigned)sizeof(datagram), (unsigned)(sizeof(body) - 1),
                     (long long)hdr.tx_us);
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
        xTaskCreate(udp_client_task, "udp_client", 4096, NULL, 5, NULL);
    }
}
