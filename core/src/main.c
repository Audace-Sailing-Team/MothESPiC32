#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bno055.h"
#include "gps_nmea.h"
#include "us_acquisition.h"

#include "driver/i2c.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

/* --------------------------------------------------------------------------
 * Hardware configuration
 * -------------------------------------------------------------------------- */

#define I2C_PORT                    I2C_NUM_0
#define I2C_SDA_GPIO                GPIO_NUM_21
#define I2C_SCL_GPIO                GPIO_NUM_22
#define I2C_FREQUENCY_HZ            400000
#define I2C_TIMEOUT_MS              100

#define GPS_UART                    UART_NUM_2
#define GPS_RX_GPIO                 GPIO_NUM_16
#define GPS_TX_GPIO                 GPIO_NUM_17
#define GPS_BAUD_RATE               9600
#define GPS_RX_BUFFER_SIZE          2048
#define GPS_READ_BUFFER_SIZE        256
#define GPS_NO_DATA_TIMEOUT_MS      5000

#define BNO055_CHIP_ID              0xA0
#define BNO055_BOOT_DELAY_MS        800
#define BNO055_INIT_ATTEMPTS        5
#define BNO055_RETRY_DELAY_MS       500

#define SENSOR_TASK_STACK_SIZE      4096
#define GPS_TASK_STACK_SIZE         4096
#define SENSOR_TASK_PRIORITY        5
#define GPS_TASK_PRIORITY           5

static const char *TAG = "MOTHICS_CORE";

/* --------------------------------------------------------------------------
 * Shared telemetry
 * -------------------------------------------------------------------------- */

typedef struct {
    bool valid;
    double latitude_deg;
    double longitude_deg;

    bool has_speed;
    double speed_kmh;
    bool has_course;
    double course_deg;

    bool has_altitude;
    double altitude_m;
    bool has_satellites;
    int satellites;
    int fix_quality;

    bool has_time;
    int hour;
    int minute;
    int second;
    bool has_date;
    int day;
    int month;
    int year;
} gps_telemetry_t;

typedef struct {
    bool us_valid;
    float distance_mm;
    uint32_t us_sequence;
    uint32_t us_dropped;
    us_sample_status_t us_status;

    bool imu_valid;
    float heading_deg;
    float roll_deg;
    float pitch_deg;

    gps_telemetry_t gps;
} telemetry_t;

static telemetry_t s_telemetry;
static SemaphoreHandle_t s_telemetry_mutex;
static struct bno055_t s_bno055;
static bool s_bno055_ready;

/* --------------------------------------------------------------------------
 * BNO055 I2C adapter
 * -------------------------------------------------------------------------- */

static s8 bno055_i2c_read(u8 device_address, u8 register_address,
                          u8 *data, u8 length)
{
    const esp_err_t err = i2c_master_write_read_device(
        I2C_PORT,
        device_address,
        &register_address,
        1,
        data,
        length,
        pdMS_TO_TICKS(I2C_TIMEOUT_MS));

    return (err == ESP_OK) ? BNO055_SUCCESS : BNO055_ERROR;
}

static s8 bno055_i2c_write(u8 device_address, u8 register_address,
                           u8 *data, u8 length)
{
    uint8_t buffer[1 + UINT8_MAX];
    buffer[0] = register_address;
    if (length > 0) {
        memcpy(&buffer[1], data, length);
    }

    const esp_err_t err = i2c_master_write_to_device(
        I2C_PORT,
        device_address,
        buffer,
        (size_t)length + 1,
        pdMS_TO_TICKS(I2C_TIMEOUT_MS));

    return (err == ESP_OK) ? BNO055_SUCCESS : BNO055_ERROR;
}

static void bno055_delay_ms(u32 milliseconds)
{
    vTaskDelay(pdMS_TO_TICKS(milliseconds));
}

static esp_err_t i2c_init(void)
{
    const i2c_config_t config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQUENCY_HZ,
    };

    esp_err_t err = i2c_param_config(I2C_PORT, &config);
    if (err != ESP_OK) {
        return err;
    }

    return i2c_driver_install(I2C_PORT, config.mode, 0, 0, 0);
}

static bool bno055_find_address(u8 *address)
{
    const u8 candidates[] = {BNO055_I2C_ADDR1, BNO055_I2C_ADDR2};

    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
        uint8_t chip_id = 0;
        const uint8_t register_address = 0x00;
        const esp_err_t err = i2c_master_write_read_device(
            I2C_PORT,
            candidates[i],
            &register_address,
            1,
            &chip_id,
            1,
            pdMS_TO_TICKS(I2C_TIMEOUT_MS));

        if (err == ESP_OK && chip_id == BNO055_CHIP_ID) {
            *address = candidates[i];
            return true;
        }
    }

    return false;
}

static esp_err_t bno055_init_sensor(void)
{
    vTaskDelay(pdMS_TO_TICKS(BNO055_BOOT_DELAY_MS));

    u8 address = 0;
    if (!bno055_find_address(&address)) {
        ESP_LOGE(TAG, "BNO055 non trovato (controllare alimentazione, I2C e indirizzo)");
        return ESP_ERR_NOT_FOUND;
    }

    s_bno055.bus_read = bno055_i2c_read;
    s_bno055.bus_write = bno055_i2c_write;
    s_bno055.delay_msec = bno055_delay_ms;
    s_bno055.dev_addr = address;

    s8 result = BNO055_ERROR;
    for (int attempt = 1; attempt <= BNO055_INIT_ATTEMPTS; ++attempt) {
        result = bno055_init(&s_bno055);
        if (result == BNO055_SUCCESS && s_bno055.chip_id == BNO055_CHIP_ID) {
            break;
        }
        if (attempt < BNO055_INIT_ATTEMPTS) {
            ESP_LOGW(TAG, "Init BNO055 fallita (tentativo %d/%d)",
                     attempt, BNO055_INIT_ATTEMPTS);
            vTaskDelay(pdMS_TO_TICKS(BNO055_RETRY_DELAY_MS));
        }
    }

    if (result != BNO055_SUCCESS || s_bno055.chip_id != BNO055_CHIP_ID) {
        ESP_LOGE(TAG, "Inizializzazione BNO055 fallita (result=%d, chip=0x%02X)",
                 result, s_bno055.chip_id);
        return ESP_FAIL;
    }

    if (bno055_set_power_mode(BNO055_POWER_MODE_NORMAL) != BNO055_SUCCESS) {
        ESP_LOGE(TAG, "Impossibile impostare il power mode del BNO055");
        return ESP_FAIL;
    }

    if (bno055_set_operation_mode(BNO055_OPERATION_MODE_NDOF) != BNO055_SUCCESS) {
        ESP_LOGE(TAG, "Impossibile impostare la modalita' NDOF del BNO055");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "BNO055 pronto: indirizzo 0x%02X, modalita' NDOF", address);
    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * GPS UART and parser task
 * -------------------------------------------------------------------------- */

static esp_err_t gps_uart_init(void)
{
    const uart_config_t config = {
        .baud_rate = GPS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_param_config(GPS_UART, &config);
    if (err != ESP_OK) return err;

    err = uart_set_pin(GPS_UART, GPS_TX_GPIO, GPS_RX_GPIO,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;

    return uart_driver_install(GPS_UART, GPS_RX_BUFFER_SIZE, 0, 0, NULL, 0);
}

static void gps_update_shared(gps_nmea_result_t sentence,
                              const gps_reading_t *reading)
{
    if (xSemaphoreTake(s_telemetry_mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        ESP_LOGW(TAG, "Mutex telemetria occupato: aggiornamento GPS saltato");
        return;
    }

    gps_telemetry_t *gps = &s_telemetry.gps;

    if (sentence == GPS_NMEA_RMC) {
        gps->valid = reading->valid;
        if (reading->valid) {
            gps->latitude_deg = reading->latitude_deg;
            gps->longitude_deg = reading->longitude_deg;
            gps->has_speed = reading->has_speed;
            gps->speed_kmh = reading->speed_kmh;
            gps->has_course = reading->has_course;
            gps->course_deg = reading->course_deg;
        }
        gps->has_time = reading->has_time;
        if (reading->has_time) {
            gps->hour = reading->hour;
            gps->minute = reading->minute;
            gps->second = reading->second;
        }
        gps->has_date = reading->has_date;
        if (reading->has_date) {
            gps->day = reading->day;
            gps->month = reading->month;
            gps->year = reading->year;
        }
    } else if (sentence == GPS_NMEA_GGA) {
        gps->fix_quality = reading->fix_quality;
        gps->has_satellites = reading->has_satellites;
        if (reading->has_satellites) gps->satellites = reading->satellites;
        gps->has_altitude = reading->has_altitude;
        if (reading->has_altitude) gps->altitude_m = reading->altitude_m;
    }

    xSemaphoreGive(s_telemetry_mutex);
}

static void log_telemetry_snapshot(void)
{
    telemetry_t snapshot;
    if (xSemaphoreTake(s_telemetry_mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        ESP_LOGW(TAG, "Impossibile acquisire snapshot telemetria");
        return;
    }
    snapshot = s_telemetry;
    xSemaphoreGive(s_telemetry_mutex);

    const gps_telemetry_t *gps = &snapshot.gps;
    ESP_LOGI(TAG,
             "US: %s %.1f mm (#%lu, dropped=%lu) | "
             "IMU: %s H=%.1f R=%.1f P=%.1f | "
             "GPS: %s sat=%d fix=%d lat=%.6f lon=%.6f",
             snapshot.us_valid ? "OK" :
                 (snapshot.us_status == US_SAMPLE_RX_TIMEOUT ? "TIMEOUT" : "NO_ECHO"),
             snapshot.distance_mm,
             (unsigned long)snapshot.us_sequence,
             (unsigned long)snapshot.us_dropped,
             snapshot.imu_valid ? "OK" : "ERR",
             snapshot.heading_deg,
             snapshot.roll_deg,
             snapshot.pitch_deg,
             gps->valid ? "FIX" : "NO_FIX",
             gps->has_satellites ? gps->satellites : 0,
             gps->fix_quality,
             gps->latitude_deg,
             gps->longitude_deg);
}

static void gps_task(void *argument)
{
    (void)argument;
    uint8_t rx_buffer[GPS_READ_BUFFER_SIZE];
    gps_nmea_parser_t parser = {0};
    gps_reading_t reading = {0};
    TickType_t last_activity = xTaskGetTickCount();
    bool receiving = false;

    ESP_LOGI(TAG, "GPS task avviato: UART2 RX=GPIO%d TX=GPIO%d @ %d baud",
             GPS_RX_GPIO, GPS_TX_GPIO, GPS_BAUD_RATE);

    for (;;) {
        const int length = uart_read_bytes(
            GPS_UART, rx_buffer, sizeof(rx_buffer), pdMS_TO_TICKS(250));

        if (length < 0) {
            ESP_LOGE(TAG, "Errore lettura UART GPS");
            gps_nmea_reset(&parser);
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }

        if (length > 0) {
            if (!receiving) {
                ESP_LOGI(TAG, "Ricezione GPS attiva");
                receiving = true;
            }

            for (int i = 0; i < length; ++i) {
                const gps_nmea_result_t result =
                    gps_nmea_feed(&parser, rx_buffer[i], &reading);

                if (result == GPS_NMEA_RMC || result == GPS_NMEA_GGA) {
                    gps_update_shared(result, &reading);
                    if (result == GPS_NMEA_RMC) {
                        log_telemetry_snapshot();
                    }
                } else if (result == GPS_NMEA_INVALID) {
                    ESP_LOGW(TAG, "Frase NMEA non valida: scartata");
                } else if (result == GPS_NMEA_OVERFLOW) {
                    ESP_LOGW(TAG, "Frase NMEA oltre la lunghezza massima: scartata");
                }
            }

            last_activity = xTaskGetTickCount();
        } else if ((TickType_t)(xTaskGetTickCount() - last_activity) >=
                   pdMS_TO_TICKS(GPS_NO_DATA_TIMEOUT_MS)) {
            if (receiving) {
                ESP_LOGW(TAG, "Nessun dato GPS da %d secondi: verificare cablaggio e baud rate",
                         GPS_NO_DATA_TIMEOUT_MS / 1000);
            }
            receiving = false;
            gps_nmea_reset(&parser);
            if (xSemaphoreTake(s_telemetry_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                s_telemetry.gps.valid = false;
                xSemaphoreGive(s_telemetry_mutex);
            }
            last_activity = xTaskGetTickCount();
        }
    }
}

/* --------------------------------------------------------------------------
 * Ultrasonic + IMU task
 * -------------------------------------------------------------------------- */

static void sensor_task(void *argument)
{
    (void)argument;
    us_sample_t sample;
    struct bno055_euler_float_t euler;

    ESP_LOGI(TAG, "Task sensori avviato");

    for (;;) {
        if (!us_acquisition_read(&sample, pdMS_TO_TICKS(100))) {
            continue;
        }

        const bool us_valid = sample.status == US_SAMPLE_VALID;
        const s8 imu_result = s_bno055_ready
            ? bno055_convert_float_euler_hpr_deg(&euler)
            : BNO055_ERROR;

        if (xSemaphoreTake(s_telemetry_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            s_telemetry.us_valid = us_valid;
            s_telemetry.us_sequence = sample.sequence;
            s_telemetry.us_dropped = us_acquisition_dropped();
            s_telemetry.us_status = sample.status;
            if (us_valid) {
                s_telemetry.distance_mm = (sample.echo_high_us * 0.343f) / 2.0f;
            }

            s_telemetry.imu_valid = (imu_result == BNO055_SUCCESS);
            if (s_telemetry.imu_valid) {
                s_telemetry.heading_deg = euler.h;
                s_telemetry.roll_deg = euler.r;
                s_telemetry.pitch_deg = euler.p;
            }
            xSemaphoreGive(s_telemetry_mutex);
        }
    }
}

/* --------------------------------------------------------------------------
 * Application entry point
 * -------------------------------------------------------------------------- */

void app_main(void)
{
    s_telemetry_mutex = xSemaphoreCreateMutex();
    if (s_telemetry_mutex == NULL) {
        ESP_LOGE(TAG, "Creazione mutex telemetria fallita");
        return;
    }

    ESP_ERROR_CHECK(i2c_init());
    s_bno055_ready = (bno055_init_sensor() == ESP_OK);
    if (!s_bno055_ready) {
        ESP_LOGW(TAG, "IMU non disponibile: continuo con ultrasuoni e GPS");
    }

    ESP_ERROR_CHECK(us_acquisition_start());
    ESP_ERROR_CHECK(gps_uart_init());

    if (xTaskCreate(sensor_task, "sensor_task", SENSOR_TASK_STACK_SIZE,
                    NULL, SENSOR_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Creazione task sensori fallita");
        return;
    }

    if (xTaskCreate(gps_task, "gps_task", GPS_TASK_STACK_SIZE,
                    NULL, GPS_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Creazione task GPS fallita");
        return;
    }

    ESP_LOGI(TAG, "Mothics core avviato: US + IMU + GPS");
}
