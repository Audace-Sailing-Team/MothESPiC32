#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/err.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "lwip/sys.h"
#include "nvs_flash.h"

#include "us_acquisition.h"

static const char *TAG = "MOTH_MAIN";

/* =========================================================================
 * CONFIGURAZIONE HARDWARE
 * ========================================================================= */

/* I2C per BNO08x */
#define I2C_MASTER_NUM              I2C_NUM_0
#define I2C_MASTER_SCL_IO           GPIO_NUM_22
#define I2C_MASTER_SDA_IO           GPIO_NUM_21

#define BNO08X_RST_GPIO             GPIO_NUM_NC
#define BNO08X_INT_GPIO             GPIO_NUM_NC

#define I2C_MASTER_FREQ_HZ          50000
#define I2C_MASTER_TIMEOUT_MS       100
#define BNO08X_SCL_WAIT_US          20000   // Tollera il clock stretching del BNO08x (20 ms)

#define BNO08X_I2C_ADDR_DEFAULT     0x4A    // DI/SA0 a GND
#define BNO08X_I2C_ADDR_ALT         0x4B    // DI/SA0 a VDD

#define BNO08X_BOOT_DELAY_MS        800
#define FCS_LOOP_PERIOD_MS          10      // 10 ms = 100 Hz
#define FCS_REPORT_INTERVAL_US      (FCS_LOOP_PERIOD_MS * 1000U)

#define IMU_STALE_TIMEOUT_MS        1000
#define IMU_REINIT_TIMEOUT_MS       2000
#define IMU_REINIT_COOLDOWN_MS      3000

/* UART2 per GPS NEO-6M (TX GPS -> GPIO 16, RX GPS -> GPIO 17) */
#define GPS_UART_NUM                UART_NUM_2
#define GPS_TX_PIN                  (17)
#define GPS_RX_PIN                  (16)
#define GPS_BUF_SIZE                (1024)

/* Wi-Fi e UDP (trasmissione telemetria verso router.py) */
#define WIFI_SSID                   "SSID"
#define WIFI_PASS                   "PASSWORD"
#define SERVER_IP                   "IP SERVER"  // IP della macchina che esegue router.py
#define SERVER_PORT                 65432
#define UDP_SEND_PERIOD_MS          100

#define WIFI_CONNECTED_BIT          BIT0
#define WIFI_FAIL_BIT               BIT1
#define WIFI_MAX_RETRY              5

/*
 * Datagramma inviato a router.py (little-endian):
 *   magic:u32 | session:u32 | seq:u32 | tx_us:i64 | corpo JSON
 */
#define FRAME_MAGIC                 0x414F4454u  // "TDOA" in memoria little-endian

/* =========================================================================
 * COSTANTI PROTOCOLLO SHTP / SH-2 (BNO08x)
 * ========================================================================= */

#define SHTP_MAX_PACKET_LEN         512

#define SHTP_CH_COMMAND             0x00
#define SHTP_CH_EXECUTABLE          0x01
#define SHTP_CH_CONTROL             0x02
#define SHTP_CH_INPUT_NORMAL        0x03

#define SH2_EXEC_CMD_RESET          0x01

#define SH2_REPORT_PROD_ID_REQ      0xF9
#define SH2_REPORT_PROD_ID_RESP     0xF8
#define SH2_REPORT_SET_FEATURE      0xFD
#define SH2_REPORT_BASE_TIMESTAMP   0xFB
#define SH2_REPORT_TIMESTAMP_REBASE 0xFA

#define SH2_SENSOR_ACCELEROMETER    0x01    // Q8  -> m/s^2
#define SH2_SENSOR_ROTATION_VECTOR  0x05    // Q14 -> quaternione unitario

#define Q8_SCALE                    (1.0 / 256.0)
#define Q14_SCALE                   (1.0 / 16384.0)
#define RAD_TO_DEG                  57.29577951308232

/* =========================================================================
 * STRUTTURE DATI
 * ========================================================================= */

typedef struct {
    double heading;
    double roll;
    double pitch;
    bool valid;
} euler_data_t;

typedef struct {
    double x;
    double y;
    double z;
    bool valid;
} accel_data_t;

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

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t session;
    uint32_t seq;
    int64_t  tx_us;
} frame_header_t;

/* 1472 B e' il payload massimo che evita la frammentazione IP su Wi-Fi (MTU 1500) */
#define DATAGRAM_MAX_BODY           (1472 - sizeof(frame_header_t))

typedef struct {
    char *buf;
    size_t cap;
    size_t pos;
    bool need_comma;
    bool error;
} json_writer_t;

static telemetry_data_t shared_data = {0};
static SemaphoreHandle_t data_mutex = NULL;

static EventGroupHandle_t s_wifi_event_group = NULL;
static int s_retry_num = 0;

static uint8_t bno_dev_addr = 0;
static bool i2c_driver_installed = false;
static uint8_t shtp_tx_seq[6] = {0};
static bool imu_ready = false;

static euler_data_t latest_euler = {0};
static accel_data_t latest_accel = {0};

/* =========================================================================
 * GESTIONE E INIZIALIZZAZIONE BUS I2C
 * ========================================================================= */

static void i2c_bus_recovery(void)
{
    gpio_set_direction(I2C_MASTER_SDA_IO, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction(I2C_MASTER_SCL_IO, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_level(I2C_MASTER_SDA_IO, 1);
    gpio_set_level(I2C_MASTER_SCL_IO, 1);
    gpio_pullup_en(I2C_MASTER_SDA_IO);
    gpio_pullup_en(I2C_MASTER_SCL_IO);
    esp_rom_delay_us(200);

    if (gpio_get_level(I2C_MASTER_SDA_IO) == 0) {
        ESP_LOGW(TAG, "SDA tenuta bassa: eseguo bus recovery");
        for (int i = 0; i < 9; i++) {
            gpio_set_level(I2C_MASTER_SCL_IO, 0);
            esp_rom_delay_us(5);
            gpio_set_level(I2C_MASTER_SCL_IO, 1);
            esp_rom_delay_us(5);
        }
        gpio_set_level(I2C_MASTER_SDA_IO, 0);
        esp_rom_delay_us(5);
        gpio_set_level(I2C_MASTER_SCL_IO, 1);
        esp_rom_delay_us(5);
        gpio_set_level(I2C_MASTER_SDA_IO, 1);
        esp_rom_delay_us(5);
    }

    gpio_reset_pin(I2C_MASTER_SDA_IO);
    gpio_reset_pin(I2C_MASTER_SCL_IO);
}

static esp_err_t i2c_master_init(void)
{
    i2c_bus_recovery();

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };

    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &conf);
    if (err != ESP_OK) {
        return err;
    }

    err = i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
    if (err != ESP_OK) {
        return err;
    }
    i2c_driver_installed = true;

    // Tollera il clock stretching del BNO08x (in ESP-IDF 5.1 il timeout e' in cicli APB a 80 MHz, max 20 bit)
    uint32_t tout_cycles = (uint32_t)BNO08X_SCL_WAIT_US * 80U;
    if (tout_cycles > 0xFFFFFU) {
        tout_cycles = 0xFFFFFU;
    }
    i2c_set_timeout(I2C_MASTER_NUM, (int)tout_cycles);

    return ESP_OK;
}

static esp_err_t i2c_probe_addr(uint8_t addr)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (uint8_t)((addr << 1) | I2C_MASTER_WRITE), true);
    i2c_master_stop(cmd);
    esp_err_t err = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
    i2c_cmd_link_delete(cmd);
    return err;
}

static uint8_t bno08x_detect_addr(void)
{
    if (i2c_probe_addr(BNO08X_I2C_ADDR_DEFAULT) == ESP_OK) {
        return BNO08X_I2C_ADDR_DEFAULT;
    }
    if (i2c_probe_addr(BNO08X_I2C_ADDR_ALT) == ESP_OK) {
        return BNO08X_I2C_ADDR_ALT;
    }
    return 0;
}

/* =========================================================================
 * LIVELLO TRASPORTO SHTP SU I2C
 * ========================================================================= */

static esp_err_t shtp_send_packet(uint8_t channel, const uint8_t *payload, uint16_t payload_len)
{
    uint16_t total_len = 4 + payload_len;
    if (total_len > SHTP_MAX_PACKET_LEN || channel >= sizeof(shtp_tx_seq)) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t frame[SHTP_MAX_PACKET_LEN];
    frame[0] = (uint8_t)(total_len & 0xFF);
    frame[1] = (uint8_t)((total_len >> 8) & 0x7F);
    frame[2] = channel;
    frame[3] = shtp_tx_seq[channel]++;
    if (payload_len > 0) {
        memcpy(&frame[4], payload, payload_len);
    }

    return i2c_master_write_to_device(
        I2C_MASTER_NUM,
        bno_dev_addr,
        frame,
        total_len,
        pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS)
    );
}

// Restituisce: >0 lunghezza pacchetto letto, 0 nessun dato pronto, <0 errore I2C
static int shtp_read_packet(uint8_t *buf, size_t buf_cap)
{
    if (BNO08X_INT_GPIO != GPIO_NUM_NC && gpio_get_level(BNO08X_INT_GPIO) != 0) {
        return 0;
    }

    uint8_t hdr[4] = {0};
    esp_err_t err = i2c_master_read_from_device(
        I2C_MASTER_NUM,
        bno_dev_addr,
        hdr,
        sizeof(hdr),
        pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS)
    );
    if (err != ESP_OK) {
        return -1;
    }

    uint16_t raw_len = (uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8);
    if (raw_len == 0 || raw_len == 0xFFFF) {
        return 0;
    }

    uint16_t pkt_len = raw_len & 0x7FFF;
    if (pkt_len < 4) {
        return 0;
    }
    if (pkt_len > buf_cap) {
        ESP_LOGW(TAG, "Pacchetto SHTP troncato (%u > %u)", pkt_len, (unsigned)buf_cap);
        pkt_len = (uint16_t)buf_cap;
    }

    // Su BNO08x I2C la lettura riparte dall'inizio del pacchetto corrente (header + cargo)
    err = i2c_master_read_from_device(
        I2C_MASTER_NUM,
        bno_dev_addr,
        buf,
        pkt_len,
        pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS)
    );
    if (err != ESP_OK) {
        return -1;
    }

    return (int)pkt_len;
}

/* =========================================================================
 * PARSING REPORT SH-2 E CONVERSIONE QUATERNIONE -> EULERO
 * ========================================================================= */

static void quat_to_euler(double w, double x, double y, double z, euler_data_t *out)
{
    // Roll (asse X)
    double sinr_cosp = 2.0 * (w * x + y * z);
    double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    out->roll = atan2(sinr_cosp, cosr_cosp) * RAD_TO_DEG;

    // Pitch (asse Y) con clamp per evitare NaN dovuti ad arrotondamenti Q14
    double sinp = 2.0 * (w * y - z * x);
    if (sinp > 1.0)  sinp = 1.0;
    if (sinp < -1.0) sinp = -1.0;
    out->pitch = asin(sinp) * RAD_TO_DEG;

    // Yaw / Heading (asse Z), normalizzato in [0, 360)
    double siny_cosp = 2.0 * (w * z + x * y);
    double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    double yaw = atan2(siny_cosp, cosy_cosp) * RAD_TO_DEG;
    if (yaw < 0.0) {
        yaw += 360.0;
    }
    out->heading = yaw;
    out->valid = true;
}

static void sh2_parse_input_reports(const uint8_t *pkt, int pkt_len)
{
    int idx = 4; // Salta header SHTP (4 byte)

    while (idx < pkt_len) {
        uint8_t report_id = pkt[idx];

        if (report_id == SH2_REPORT_BASE_TIMESTAMP || report_id == SH2_REPORT_TIMESTAMP_REBASE) {
            if (idx + 5 > pkt_len) break;
            idx += 5;
        } else if (report_id == SH2_SENSOR_ACCELEROMETER) {
            if (idx + 10 > pkt_len) break;
            int16_t raw_x = (int16_t)((uint16_t)pkt[idx + 4] | ((uint16_t)pkt[idx + 5] << 8));
            int16_t raw_y = (int16_t)((uint16_t)pkt[idx + 6] | ((uint16_t)pkt[idx + 7] << 8));
            int16_t raw_z = (int16_t)((uint16_t)pkt[idx + 8] | ((uint16_t)pkt[idx + 9] << 8));

            latest_accel.x = (double)raw_x * Q8_SCALE;
            latest_accel.y = (double)raw_y * Q8_SCALE;
            latest_accel.z = (double)raw_z * Q8_SCALE;
            latest_accel.valid = true;
            idx += 10;
        } else if (report_id == SH2_SENSOR_ROTATION_VECTOR) {
            if (idx + 14 > pkt_len) break;
            int16_t raw_i    = (int16_t)((uint16_t)pkt[idx + 4]  | ((uint16_t)pkt[idx + 5] << 8));
            int16_t raw_j    = (int16_t)((uint16_t)pkt[idx + 6]  | ((uint16_t)pkt[idx + 7] << 8));
            int16_t raw_k    = (int16_t)((uint16_t)pkt[idx + 8]  | ((uint16_t)pkt[idx + 9] << 8));
            int16_t raw_real = (int16_t)((uint16_t)pkt[idx + 10] | ((uint16_t)pkt[idx + 11] << 8));

            double qi = (double)raw_i * Q14_SCALE;
            double qj = (double)raw_j * Q14_SCALE;
            double qk = (double)raw_k * Q14_SCALE;
            double qw = (double)raw_real * Q14_SCALE;

            quat_to_euler(qw, qi, qj, qk, &latest_euler);
            idx += 14;
        } else {
            break;
        }
    }
}

static esp_err_t sh2_enable_sensor(uint8_t sensor_id, uint32_t interval_us)
{
    uint8_t cmd[17] = {0};
    cmd[0] = SH2_REPORT_SET_FEATURE;
    cmd[1] = sensor_id;
    cmd[5] = (uint8_t)(interval_us & 0xFF);
    cmd[6] = (uint8_t)((interval_us >> 8) & 0xFF);
    cmd[7] = (uint8_t)((interval_us >> 16) & 0xFF);
    cmd[8] = (uint8_t)((interval_us >> 24) & 0xFF);

    return shtp_send_packet(SHTP_CH_CONTROL, cmd, sizeof(cmd));
}

/* =========================================================================
 * INIZIALIZZAZIONE E RIPRISTINO BNO08x
 * ========================================================================= */

static esp_err_t bno08x_setup(void)
{
    bno_dev_addr = 0;
    latest_euler.valid = false;
    latest_accel.valid = false;
    memset(shtp_tx_seq, 0, sizeof(shtp_tx_seq));

    if (BNO08X_INT_GPIO != GPIO_NUM_NC) {
        gpio_reset_pin(BNO08X_INT_GPIO);
        gpio_set_direction(BNO08X_INT_GPIO, GPIO_MODE_INPUT);
        gpio_pullup_en(BNO08X_INT_GPIO);
    }

    if (BNO08X_RST_GPIO != GPIO_NUM_NC) {
        gpio_reset_pin(BNO08X_RST_GPIO);
        gpio_set_direction(BNO08X_RST_GPIO, GPIO_MODE_OUTPUT);
        gpio_set_level(BNO08X_RST_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(BNO08X_RST_GPIO, 1);
    }

    vTaskDelay(pdMS_TO_TICKS(BNO08X_BOOT_DELAY_MS));

    uint8_t dev_addr = bno08x_detect_addr();
    if (dev_addr == 0) {
        ESP_LOGE(TAG, "BNO08x non trovato sul bus I2C (atteso 0x4A o 0x4B)");
        return ESP_ERR_NOT_FOUND;
    }
    bno_dev_addr = dev_addr;

    // Soft reset via SHTP Executable Channel (Channel 1)
    uint8_t reset_cmd = SH2_EXEC_CMD_RESET;
    if (shtp_send_packet(SHTP_CH_EXECUTABLE, &reset_cmd, 1) != ESP_OK) {
        ESP_LOGE(TAG, "Invio soft reset BNO08x fallito");
        bno_dev_addr = 0;
        return ESP_FAIL;
    }
    memset(shtp_tx_seq, 0, sizeof(shtp_tx_seq));
    vTaskDelay(pdMS_TO_TICKS(300));

    // Svuota eventuali pacchetti di boot (Advertisement / Reset Complete)
    uint8_t rx_buf[SHTP_MAX_PACKET_LEN];
    for (int i = 0; i < 20; i++) {
        if (shtp_read_packet(rx_buf, sizeof(rx_buf)) <= 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    // Richiesta Product ID (0xF9) su Channel 2
    const uint8_t prod_req[2] = {SH2_REPORT_PROD_ID_REQ, 0x00};
    if (shtp_send_packet(SHTP_CH_CONTROL, prod_req, sizeof(prod_req)) != ESP_OK) {
        ESP_LOGE(TAG, "Invio Product ID Request fallito");
        bno_dev_addr = 0;
        return ESP_FAIL;
    }

    bool got_prod_id = false;
    for (int attempt = 0; attempt < 30; attempt++) {
        int len = shtp_read_packet(rx_buf, sizeof(rx_buf));
        if (len >= 20 && rx_buf[2] == SHTP_CH_CONTROL && rx_buf[4] == SH2_REPORT_PROD_ID_RESP) {
            uint8_t sw_maj = rx_buf[6];
            uint8_t sw_min = rx_buf[7];
            uint32_t sw_part = (uint32_t)rx_buf[8] |
                               ((uint32_t)rx_buf[9] << 8) |
                               ((uint32_t)rx_buf[10] << 16) |
                               ((uint32_t)rx_buf[11] << 24);
            ESP_LOGI(TAG, "BNO08x pronto (addr 0x%02X, SW v%u.%u, Part %lu)",
                     dev_addr, sw_maj, sw_min, (unsigned long)sw_part);
            got_prod_id = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    if (!got_prod_id) {
        ESP_LOGE(TAG, "Nessuna risposta Product ID dal BNO08x");
        bno_dev_addr = 0;
        return ESP_ERR_INVALID_RESPONSE;
    }

    // Abilita Rotation Vector (0x05) e Accelerometro (0x01) a 100 Hz (10000 us)
    if (sh2_enable_sensor(SH2_SENSOR_ROTATION_VECTOR, FCS_REPORT_INTERVAL_US) != ESP_OK) {
        ESP_LOGE(TAG, "Abilitazione Rotation Vector SH-2 fallita");
        bno_dev_addr = 0;
        return ESP_FAIL;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    if (sh2_enable_sensor(SH2_SENSOR_ACCELEROMETER, FCS_REPORT_INTERVAL_US) != ESP_OK) {
        ESP_LOGE(TAG, "Abilitazione Accelerometro SH-2 fallita");
        bno_dev_addr = 0;
        return ESP_FAIL;
    }

    return ESP_OK;
}

static void bno08x_recover_bus_and_setup(void)
{
    bno_dev_addr = 0;
    if (i2c_driver_installed) {
        i2c_driver_delete(I2C_MASTER_NUM);
        i2c_driver_installed = false;
    }

    if (i2c_master_init() != ESP_OK) {
        ESP_LOGE(TAG, "Errore reinizializzazione bus I2C");
        imu_ready = false;
        return;
    }

    imu_ready = (bno08x_setup() == ESP_OK);
}

/* =========================================================================
 * PARSER NMEA E UART PER GPS
 * ========================================================================= */

static bool nmea_check_checksum(const char *sentence)
{
    if (sentence[0] != '$') return false;
    const char *asterisk = strchr(sentence, '*');
    if (!asterisk || strlen(asterisk) < 3) return false;

    uint8_t checksum = 0;
    for (const char *p = sentence + 1; p < asterisk; p++) {
        checksum ^= (uint8_t)(*p);
    }
    uint8_t expected = (uint8_t)strtol(asterisk + 1, NULL, 16);
    return checksum == expected;
}

static float parse_nmea_coord(const char *val_str, char hemi)
{
    if (!val_str || strlen(val_str) < 4) return 0.0f;
    double raw = atof(val_str);
    int deg = (int)(raw / 100.0);
    double min = raw - (deg * 100.0);
    float decimal = (float)(deg + (min / 60.0));
    if (hemi == 'S' || hemi == 'W') decimal = -decimal;
    return decimal;
}

static char *next_token(char **str_ptr)
{
    if (!*str_ptr) return NULL;
    char *start = *str_ptr;
    char *comma = strpbrk(start, ",*");
    if (comma) {
        *comma = '\0';
        *str_ptr = comma + 1;
    } else {
        *str_ptr = NULL;
    }
    return start;
}

static void parse_rmc(char *line, gps_data_t *gps)
{
    char *ptr = line;
    next_token(&ptr); // $GPRMC
    char *time_str   = next_token(&ptr);
    char *status_str = next_token(&ptr);
    char *lat_str    = next_token(&ptr);
    char *lat_hemi   = next_token(&ptr);
    char *lon_str    = next_token(&ptr);
    char *lon_hemi   = next_token(&ptr);
    char *speed_str  = next_token(&ptr);
    next_token(&ptr); // Track angle
    char *date_str   = next_token(&ptr);

    if (status_str && status_str[0] == 'A') {
        gps->valid = true;
        gps->latitude  = parse_nmea_coord(lat_str, lat_hemi ? lat_hemi[0] : 'N');
        gps->longitude = parse_nmea_coord(lon_str, lon_hemi ? lon_hemi[0] : 'E');
        gps->speed_kmh = speed_str ? (atof(speed_str) * 1.852f) : 0.0f;
    } else {
        gps->valid = false;
    }

    if (time_str && strlen(time_str) >= 6) {
        char buf[3] = {0};
        memcpy(buf, time_str, 2);     gps->hour = atoi(buf);
        memcpy(buf, time_str + 2, 2); gps->min  = atoi(buf);
        memcpy(buf, time_str + 4, 2); gps->sec  = atoi(buf);
    }

    if (date_str && strlen(date_str) >= 6) {
        char buf[3] = {0};
        memcpy(buf, date_str, 2);     gps->day   = atoi(buf);
        memcpy(buf, date_str + 2, 2); gps->month = atoi(buf);
        memcpy(buf, date_str + 4, 2); gps->year  = 2000 + atoi(buf);
    }
}

static void parse_gga(char *line, gps_data_t *gps)
{
    char *ptr = line;
    next_token(&ptr); // $GPGGA
    next_token(&ptr); // Ora
    next_token(&ptr); // Lat
    next_token(&ptr); // N/S
    next_token(&ptr); // Lon
    next_token(&ptr); // E/W
    char *qual_str = next_token(&ptr);
    char *sats_str = next_token(&ptr);
    next_token(&ptr); // HDOP
    char *alt_str  = next_token(&ptr);

    if (qual_str) gps->fix_quality = atoi(qual_str);
    if (sats_str) gps->satellites  = atoi(sats_str);
    if (alt_str && strlen(alt_str) > 0) gps->altitude_m = atof(alt_str);
}

static void init_gps_uart(void)
{
    uart_config_t uart_config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(GPS_UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(GPS_UART_NUM, GPS_TX_PIN, GPS_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(GPS_UART_NUM, GPS_BUF_SIZE * 2, 0, 0, NULL, 0));
}

/* =========================================================================
 * TASK CORE 1: ULTRASUONI + IMU BNO08x (100 Hz)
 * ========================================================================= */

static void task_us_imu_core1(void *arg)
{
    us_sample_t sample;
    uint8_t rx_buf[SHTP_MAX_PACKET_LEN];
    uint8_t i2c_err_count = 0;

    TickType_t last_wake_time = xTaskGetTickCount();
    TickType_t last_imu_rx_tick = last_wake_time;
    TickType_t last_reinit_tick = last_wake_time;

    const TickType_t raw_period = pdMS_TO_TICKS(FCS_LOOP_PERIOD_MS);
    const TickType_t period = (raw_period > 0) ? raw_period : 1;

    ESP_LOGI(TAG, "Task US+IMU avviato su Core %d (IMU %s)",
             xPortGetCoreID(), imu_ready ? "OK" : "NON DISPONIBILE");

    while (1) {
        TickType_t now = xTaskGetTickCount();
        bool imu_updated = false;
        bool need_reinit = false;

        if (imu_ready) {
            for (int i = 0; i < 8; i++) {
                int len = shtp_read_packet(rx_buf, sizeof(rx_buf));
                if (len < 0) {
                    i2c_err_count++;
                    if (i2c_err_count == 1 || (i2c_err_count % 20) == 0) {
                        ESP_LOGW(TAG, "Lettura BNO08x fallita (I2C timeout o NACK)");
                    }
                    if (i2c_err_count >= 5) {
                        latest_euler.valid = false;
                        latest_accel.valid = false;
                        imu_updated = true;
                        need_reinit = true;
                    }
                    break;
                }
                i2c_err_count = 0;

                if (len == 0) {
                    break;
                }

                if (rx_buf[2] == SHTP_CH_INPUT_NORMAL) {
                    sh2_parse_input_reports(rx_buf, len);
                    imu_updated = true;
                    last_imu_rx_tick = now;
                } else if (rx_buf[2] == SHTP_CH_EXECUTABLE) {
                    ESP_LOGW(TAG, "Reset spontaneo BNO08x rilevato: riconfiguro i report");
                    latest_euler.valid = false;
                    latest_accel.valid = false;
                    imu_updated = true;
                    need_reinit = true;
                    break;
                }
            }

            if ((now - last_imu_rx_tick) > pdMS_TO_TICKS(IMU_STALE_TIMEOUT_MS)) {
                if (latest_euler.valid || latest_accel.valid) {
                    ESP_LOGW(TAG, "BNO08x fermo da >%d ms: invalido i dati", IMU_STALE_TIMEOUT_MS);
                    latest_euler.valid = false;
                    latest_accel.valid = false;
                    imu_updated = true;
                }
                if ((now - last_imu_rx_tick) > pdMS_TO_TICKS(IMU_REINIT_TIMEOUT_MS)) {
                    need_reinit = true;
                }
            }
        } else {
            need_reinit = true;
        }

        if (need_reinit && (now - last_reinit_tick) > pdMS_TO_TICKS(IMU_REINIT_COOLDOWN_MS)) {
            last_reinit_tick = now;
            ESP_LOGW(TAG, "Tentativo di ripristino I2C + BNO08x...");
            bno08x_recover_bus_and_setup();
            i2c_err_count = 0;

            latest_euler.valid = false;
            latest_accel.valid = false;
            imu_updated = true;

            TickType_t after_reinit = xTaskGetTickCount();
            if (imu_ready) {
                last_imu_rx_tick = after_reinit;
            }
            last_wake_time = after_reinit;
        }

        bool us_updated = false;
        us_sample_t latest_us = {0};
        while (us_acquisition_read(&sample, 0) == pdTRUE) {
            latest_us = sample;
            us_updated = true;
        }

        if (us_updated || imu_updated) {
            TickType_t mutex_wait = pdMS_TO_TICKS(10);
            if (xSemaphoreTake(data_mutex, (mutex_wait > 0) ? mutex_wait : 1) == pdTRUE) {
                if (us_updated) {
                    shared_data.us_valid = (latest_us.status == US_SAMPLE_VALID);
                    if (shared_data.us_valid) {
                        shared_data.dist_mm = (latest_us.echo_high_us * 0.343f) / 2.0f;
                    }
                }

                if (imu_updated) {
                    shared_data.imu_valid = latest_euler.valid;
                    if (latest_euler.valid) {
                        shared_data.heading = (float)latest_euler.heading;
                        shared_data.roll    = (float)latest_euler.roll;
                        shared_data.pitch   = (float)latest_euler.pitch;
                    }

                    shared_data.accel_valid = latest_accel.valid;
                    if (latest_accel.valid) {
                        shared_data.accel_x = (float)latest_accel.x;
                        shared_data.accel_y = (float)latest_accel.y;
                        shared_data.accel_z = (float)latest_accel.z;
                    }
                }
                xSemaphoreGive(data_mutex);
            }
        }

        vTaskDelayUntil(&last_wake_time, period);
    }
}

/* =========================================================================
 * TASK CORE 0: GPS (e futura trasmissione UDP)
 * ========================================================================= */

static void task_gps_core0(void *arg)
{
    uint8_t *rx_buffer = (uint8_t *)malloc(GPS_BUF_SIZE);
    if (!rx_buffer) {
        ESP_LOGE(TAG, "Errore allocazione buffer GPS");
        vTaskDelete(NULL);
        return;
    }

    char line_buf[128];
    size_t line_pos = 0;
    gps_data_t local_gps = {0};

    ESP_LOGI(TAG, "Task GPS avviato su Core %d (UART2: RX=16, TX=17)", xPortGetCoreID());

    while (1) {
        int len = uart_read_bytes(GPS_UART_NUM, rx_buffer, GPS_BUF_SIZE - 1, pdMS_TO_TICKS(50));

        for (int i = 0; i < len; i++) {
            char c = (char)rx_buffer[i];
            if (c == '\r') continue;

            if (c == '\n') {
                line_buf[line_pos] = '\0';

                if (nmea_check_checksum(line_buf)) {
                    if (strncmp(line_buf, "$GPRMC", 6) == 0 || strncmp(line_buf, "$GNRMC", 6) == 0) {
                        parse_rmc(line_buf, &local_gps);

                        telemetry_data_t snapshot = {0};
                        TickType_t mutex_wait = pdMS_TO_TICKS(10);
                        if (xSemaphoreTake(data_mutex, (mutex_wait > 0) ? mutex_wait : 1) == pdTRUE) {
                            shared_data.gps = local_gps;
                            snapshot = shared_data;
                            xSemaphoreGive(data_mutex);
                        }

                        // Stampa di debug combinata (1 volta al secondo)
                        ESP_LOGI(TAG,
                                 "US: %.1f mm (%s) | IMU(%s) H:%.1f R:%.1f P:%.1f | ACC(%s) X:%.2f Y:%.2f Z:%.2f | GPS %s (Sat:%d) Lat:%.6f Lon:%.6f",
                                 snapshot.dist_mm, snapshot.us_valid ? "OK" : "NO_ECHO",
                                 snapshot.imu_valid ? "OK" : "ERR",
                                 snapshot.heading, snapshot.roll, snapshot.pitch,
                                 snapshot.accel_valid ? "OK" : "ERR",
                                 snapshot.accel_x, snapshot.accel_y, snapshot.accel_z,
                                 snapshot.gps.valid ? "FIX" : "WAIT", snapshot.gps.satellites,
                                 snapshot.gps.latitude, snapshot.gps.longitude);
                    } else if (strncmp(line_buf, "$GPGGA", 6) == 0 || strncmp(line_buf, "$GNGGA", 6) == 0) {
                        parse_gga(line_buf, &local_gps);
                    }
                }
                line_pos = 0;
            } else {
                if (line_pos < sizeof(line_buf) - 1) {
                    line_buf[line_pos++] = c;
                } else {
                    line_pos = 0;
                }
            }
        }
    }

    free(rx_buffer);
    vTaskDelete(NULL);
}

/* =========================================================================
 * CONNESSIONE WI-FI E SERIALIZZAZIONE JSON / UDP
 * ========================================================================= */

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *disconn = (wifi_event_sta_disconnected_t *)event_data;
        ESP_LOGW(TAG, "Wi-Fi disconnesso (reason: %d)", disconn->reason);
        if (s_retry_num < WIFI_MAX_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "Nuovo tentativo connessione Wi-Fi (%d/%d)...", s_retry_num, WIFI_MAX_RETRY);
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "IP ottenuto: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_scan_and_log(void)
{
    wifi_scan_config_t scan_cfg = { .show_hidden = true };
    if (esp_wifi_scan_start(&scan_cfg, true) != ESP_OK) {
        ESP_LOGE(TAG, "Scansione Wi-Fi fallita");
        return;
    }
    uint16_t ap_count = 0;
    esp_wifi_scan_get_ap_num(&ap_count);
    wifi_ap_record_t *ap_list = calloc(ap_count, sizeof(wifi_ap_record_t));
    if (!ap_list) {
        return;
    }
    if (esp_wifi_scan_get_ap_records(&ap_count, ap_list) == ESP_OK) {
        ESP_LOGI(TAG, "Reti 2.4 GHz visibili (%u):", ap_count);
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
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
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
        ESP_LOGI(TAG, "Connesso alla rete Wi-Fi SSID: %s", WIFI_SSID);
        return true;
    }

    ESP_LOGE(TAG, "Connessione fallita alla rete Wi-Fi SSID: %s", WIFI_SSID);
    wifi_scan_and_log();
    return false;
}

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

static void task_udp_core0(void *pvParameters)
{
    uint8_t datagram[sizeof(frame_header_t) + DATAGRAM_MAX_BODY + 1];
    telemetry_data_t snapshot = {0};
    uint32_t seq = 0;
    frame_header_t hdr = {
        .magic = FRAME_MAGIC,
        .session = esp_random(),
        .seq = 0,
        .tx_us = 0,
    };
    struct sockaddr_in dest_addr = {
        .sin_family = AF_INET,
        .sin_port = htons(SERVER_PORT),
    };

    if (inet_pton(AF_INET, SERVER_IP, &dest_addr.sin_addr) <= 0) {
        ESP_LOGE(TAG, "SERVER_IP non valido: '%s'", SERVER_IP);
        vTaskDelete(NULL);
        return;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Impossibile creare socket UDP: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Task UDP avviato su Core %d -> %s:%d (session 0x%08" PRIx32 ", period %d ms)",
             xPortGetCoreID(), SERVER_IP, SERVER_PORT, hdr.session, UDP_SEND_PERIOD_MS);

    while (1) {
        TickType_t mutex_wait = pdMS_TO_TICKS(10);
        if (xSemaphoreTake(data_mutex, (mutex_wait > 0) ? mutex_wait : 1) == pdTRUE) {
            snapshot = shared_data;
            xSemaphoreGive(data_mutex);
        }

        hdr.seq = seq;
        hdr.tx_us = esp_timer_get_time();

        int body_len = telemetry_to_json(&snapshot,
                                         (char *)(datagram + sizeof(hdr)),
                                         DATAGRAM_MAX_BODY + 1);
        if (body_len <= 0 || (size_t)body_len > DATAGRAM_MAX_BODY) {
            ESP_LOGE(TAG, "Serializzazione JSON telemetria fallita o oltre MTU (seq %" PRIu32 ")", seq);
        } else {
            size_t pkt_len = sizeof(hdr) + (size_t)body_len;
            memcpy(datagram, &hdr, sizeof(hdr));

            int err = sendto(sock, datagram, pkt_len, 0,
                             (struct sockaddr *)&dest_addr, sizeof(dest_addr));
            if (err < 0) {
                ESP_LOGE(TAG, "Invio UDP fallito (seq %" PRIu32 "): errno %d", seq, errno);
            } else if (err != (int)pkt_len) {
                ESP_LOGW(TAG, "Invio UDP parziale (seq %" PRIu32 "): %d/%u bytes",
                         seq, err, (unsigned)pkt_len);
            } else {
                ESP_LOGD(TAG, "Inviato seq=%" PRIu32 " (%u B datagram, %d B body, t=%lld us)",
                         seq, (unsigned)pkt_len, body_len, (long long)hdr.tx_us);
            }
        }

        seq++;
        vTaskDelay(pdMS_TO_TICKS(UDP_SEND_PERIOD_MS));
    }

    close(sock);
    vTaskDelete(NULL);
}

/* =========================================================================
 * MAIN
 * ========================================================================= */

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    data_mutex = xSemaphoreCreateMutex();
    if (data_mutex == NULL) {
        ESP_LOGE(TAG, "Errore creazione mutex");
        return;
    }

    ESP_ERROR_CHECK(i2c_master_init());
    imu_ready = (bno08x_setup() == ESP_OK);

    us_acquisition_start();
    init_gps_uart();

    // Core 1: Ultrasuoni + IMU BNO08x
    xTaskCreatePinnedToCore(task_us_imu_core1, "task_us_imu", 6144, NULL, 5, NULL, 1);

    // Core 0: GPS e trasmissione UDP
    xTaskCreatePinnedToCore(task_gps_core0, "task_gps", 6144, NULL, 5, NULL, 0);

    if (wifi_init_sta()) {
        xTaskCreatePinnedToCore(task_udp_core0, "task_udp", 6144, NULL, 5, NULL, 0);
    }
}