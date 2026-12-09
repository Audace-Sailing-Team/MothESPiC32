#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2c.h"

#include "us_acquisition.h"
#include "bno055.h"

static const char *TAG = "MAIN_APP";

/* Configurazione I2C per BNO055 */
#define I2C_MASTER_NUM          I2C_NUM_0
#define I2C_MASTER_SDA_IO       GPIO_NUM_21
#define I2C_MASTER_SCL_IO       GPIO_NUM_22
#define I2C_MASTER_FREQ_HZ      400000
#define I2C_MASTER_TIMEOUT_MS   100

static struct bno055_t bno055;

/* --- Funzioni di interfaccia richieste da bno055.c --- */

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
    bno055.dev_addr = BNO055_I2C_ADDR1; // 0x28 (usa BNO055_I2C_ADDR2 per 0x29)

    s8 comres = bno055_init(&bno055);
    comres += bno055_set_power_mode(BNO055_POWER_MODE_NORMAL);
    comres += bno055_set_operation_mode(BNO055_OPERATION_MODE_NDOF);

    if (comres == BNO055_SUCCESS) {
        ESP_LOGI(TAG, "BNO055 inizializzato con successo in modalità NDOF");
    } else {
        ESP_LOGE(TAG, "Errore inizializzazione BNO055: %d", comres);
    }
}

/* --- Task principale di acquisizione combinata --- */

static void debug_task(void *arg)
{
    us_sample_t sample;
    struct bno055_euler_float_t euler_hpr;
    uint32_t count = 0;

    while (1) {
        if (us_acquisition_read(&sample, pdMS_TO_TICKS(100)) == pdTRUE) {
            count++;

            /* Lettura orientamento BNO055 */
            s8 imu_res = bno055_convert_float_euler_hpr_deg(&euler_hpr);

            if (sample.status == US_SAMPLE_VALID) {
                float dist_mm = (sample.echo_high_us * 0.343f) / 2.0f;

                if (imu_res == BNO055_SUCCESS) {
                    ESP_LOGI(TAG, "[#%lu] Dist: %.1f mm | H: %.2f° R: %.2f° P: %.2f° | Dropped: %lu",
                            (unsigned long)sample.sequence,
                            dist_mm,
                            euler_hpr.h, euler_hpr.r, euler_hpr.p,
                            (unsigned long)us_acquisition_dropped());
                } else {
                    ESP_LOGW(TAG, "[#%lu] Dist: %.1f mm | Errore lettura IMU",
                            (unsigned long)sample.sequence, dist_mm);
                }
            } else {
                ESP_LOGW(TAG, "[#%lu] Ultrasuoni status=%d (no echo/timeout)",
                        (unsigned long)sample.sequence, sample.status);
            }

            if (count % 10 == 0) {
                ESP_LOGI(TAG, "Totale campioni letti: %lu", (unsigned long)count);
            }
        }
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(i2c_master_init());
    bno055_setup();

    /* Avvia acquisizione ultrasuoni (GPIO 5 trigger, GPIO 18 echo) */
    us_acquisition_start();

    xTaskCreate(debug_task, "debug_task", 4096, NULL, 5, NULL);
}