#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "driver/i2c.h"
#include "driver/uart.h"

#include "us_acquisition.h"
#include "bno055.h"

static const char *TAG = "MOTH_MAIN";

/* =========================================================================
 * CONFIGURAZIONE HARDWARE
 * ========================================================================= */
/* I2C per BNO055 */
#define I2C_MASTER_NUM          I2C_NUM_0
#define I2C_MASTER_SDA_IO       GPIO_NUM_21
#define I2C_MASTER_SCL_IO       GPIO_NUM_22
#define I2C_MASTER_FREQ_HZ      400000
#define I2C_MASTER_TIMEOUT_MS   100

/* UART2 per GPS NEO-6M (TX GPS -> GPIO 16, RX GPS -> GPIO 17) */
#define GPS_UART_NUM            UART_NUM_2
#define GPS_TX_PIN              (17)
#define GPS_RX_PIN              (16)
#define GPS_BUF_SIZE            (1024)

/* =========================================================================
 * STRUTTURE DATI CONDIVISE (Protette da Mutex)
 * ========================================================================= */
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
    // Dati Core 1 (US + IMU)
    float dist_mm;
    bool us_valid;
    float heading;
    float roll;
    float pitch;
    bool imu_valid;

    // Dati Core 0 (GPS)
    gps_data_t gps;
} telemetry_data_t;

static telemetry_data_t shared_data = {0};
static SemaphoreHandle_t data_mutex = NULL;
static struct bno055_t bno055;

/* =========================================================================
 * INTERFACCIA I2C PER BNO055
 * ========================================================================= */
s8 BNO055_I2C_bus_write(u8 dev_addr, u8 reg_addr, u8 *reg_data, u8 cnt)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (dev_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);
    i2c_master_write(cmd, reg_data, cnt, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
    i2c_cmd_link_delete(cmd);
    return (ret == ESP_OK) ? BNO055_SUCCESS : BNO055_ERROR;
}

s8 BNO055_I2C_bus_read(u8 dev_addr, u8 reg_addr, u8 *reg_data, u8 cnt)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (dev_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg_addr, true);

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (dev_addr << 1) | I2C_MASTER_READ, true);
    if (cnt > 1) {
        i2c_master_read(cmd, reg_data, cnt - 1, I2C_MASTER_ACK);
    }
    i2c_master_read_byte(cmd, reg_data + cnt - 1, I2C_MASTER_NACK);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
    i2c_cmd_link_delete(cmd);
    return (ret == ESP_OK) ? BNO055_SUCCESS : BNO055_ERROR;
}

void BNO055_delay_msek(u32 msek)
{
    vTaskDelay(pdMS_TO_TICKS(msek));
}

static esp_err_t i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &conf);
    if (err != ESP_OK) return err;
    return i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

static void bno055_setup(void)
{
    bno055.bus_write = BNO055_I2C_bus_write;
    bno055.bus_read = BNO055_I2C_bus_read;
    bno055.delay_msec = BNO055_delay_msek;
    bno055.dev_addr = BNO055_I2C_ADDR1; // 0x28

    s8 comres = bno055_init(&bno055);
    comres += bno055_set_power_mode(BNO055_POWER_MODE_NORMAL);
    comres += bno055_set_operation_mode(BNO055_OPERATION_MODE_NDOF);

    if (comres == BNO055_SUCCESS) {
        ESP_LOGI(TAG, "BNO055 inizializzato in modalità NDOF");
    } else {
        ESP_LOGE(TAG, "Errore inizializzazione BNO055: %d", comres);
    }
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
 * TASK CORE 1: ULTRASUONI + IMU
 * ========================================================================= */
static void task_us_imu_core1(void *arg)
{
    us_sample_t sample;
    struct bno055_euler_float_t euler_hpr;

    ESP_LOGI(TAG, "Task US+IMU avviato su Core %d", xPortGetCoreID());

    while (1) {
        if (us_acquisition_read(&sample, pdMS_TO_TICKS(100)) == pdTRUE) {
            s8 imu_res = bno055_convert_float_euler_hpr_deg(&euler_hpr);

            if (xSemaphoreTake(data_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                shared_data.us_valid = (sample.status == US_SAMPLE_VALID);
                if (shared_data.us_valid) {
                    shared_data.dist_mm = (sample.echo_high_us * 0.343f) / 2.0f;
                }

                shared_data.imu_valid = (imu_res == BNO055_SUCCESS);
                if (shared_data.imu_valid) {
                    shared_data.heading = euler_hpr.h;
                    shared_data.roll    = euler_hpr.r;
                    shared_data.pitch   = euler_hpr.p;
                }
                xSemaphoreGive(data_mutex);
            }
        }
    }
}

/* =========================================================================
 * TASK CORE 0: GPS (e futura trasmissione UDP)
 * ========================================================================= */
static void task_gps_core0(void *arg)
{
    uint8_t *rx_buffer = (uint8_t *)malloc(GPS_BUF_SIZE);
    char line_buf[128];
    int line_pos = 0;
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

                        // Aggiorna la struct condivisa e legge i dati di US+IMU
                        telemetry_data_t snapshot;
                        if (xSemaphoreTake(data_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                            shared_data.gps = local_gps;
                            snapshot = shared_data;
                            xSemaphoreGive(data_mutex);
                        }

                        // Stampa di debug combinata (1 volta al secondo)
                        ESP_LOGI(TAG, "US: %.1f mm (%s) | IMU H:%.1f R:%.1f P:%.1f | GPS %s (Sat:%d) Lat:%.6f Lon:%.6f",
                                 snapshot.dist_mm, snapshot.us_valid ? "OK" : "NO_ECHO",
                                 snapshot.heading, snapshot.roll, snapshot.pitch,
                                 snapshot.gps.valid ? "FIX" : "WAIT", snapshot.gps.satellites,
                                 snapshot.gps.latitude, snapshot.gps.longitude);
                    } 
                    else if (strncmp(line_buf, "$GPGGA", 6) == 0 || strncmp(line_buf, "$GNGGA", 6) == 0) {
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
 * MAIN
 * ========================================================================= */
void app_main(void)
{
    data_mutex = xSemaphoreCreateMutex();

    // Inizializzazione periferiche
    ESP_ERROR_CHECK(i2c_master_init());
    bno055_setup();
    us_acquisition_start();
    init_gps_uart();

    // Core 1: Ultrasuoni + IMU
    xTaskCreatePinnedToCore(task_us_imu_core1, "task_us_imu", 4096, NULL, 5, NULL, 1);

    // Core 0: GPS (e futuro UDP)
    xTaskCreatePinnedToCore(task_gps_core0, "task_gps", 4096, NULL, 5, NULL, 0);
}