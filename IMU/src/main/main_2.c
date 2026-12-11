#include <string.h>
#include "bno055.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* --------------------------------------------------------------------------
 * Configurazione I2C e parametri BNO055
 * -------------------------------------------------------------------------- */

#define I2C_MASTER_NUM              I2C_NUM_0

// Target: ESP32 classico (esp32doit-devkit-v1).
// Non usare GPIO6..GPIO11 (riservati alla flash SPI interna); su ESP32-S3 usare GPIO8/9.
#define I2C_MASTER_SCL_IO           GPIO_NUM_22
#define I2C_MASTER_SDA_IO           GPIO_NUM_21

// 100 kHz per tollerare jumper lunghi o pull-up deboli (passare a 400 kHz solo con pull-up esterni da 2.2-4.7 kOhm).
#define I2C_MASTER_FREQ_HZ          400000
#define I2C_MASTER_TIMEOUT_MS       100

#define BNO055_BOOT_DELAY_MS        800     // Tempo di avvio del BNO055 (~650 ms da datasheet)
#define BNO055_INIT_RETRIES         5
#define BNO055_INIT_RETRY_DELAY_MS  500
#define BNO055_CHIP_ID_VALUE        0xA0    // Valore atteso nel registro CHIP_ID (0x00)
#define BNO055_EULER_LSB_PER_DEG    16.0    // Scala Bosch: 1 LSB = 1/16 di grado
#define BNO055_ACCEL_LSB_PER_MSQ    100.0   // Scala Bosch: 1 LSB = 0.01 m/s^2 (100 LSB = 1 m/s^2)

#define FCS_LOOP_PERIOD_MS          10      // Periodo loop di acquisizione (10 ms = 100 Hz)

static const char *TAG = "FCS_BNO055";
static struct bno055_t bno_sensor;
static i2c_master_bus_handle_t i2c_bus_handle = NULL;
static i2c_master_dev_handle_t bno_dev_handle = NULL;

/* --------------------------------------------------------------------------
 * Callback richieste dal driver Bosch BNO055
 * -------------------------------------------------------------------------- */

// Lettura registri via I2C
static s8 bno055_i2c_read(u8 dev_addr, u8 reg_addr, u8 *reg_data, u8 cnt) {
    (void)dev_addr;
    esp_err_t err = i2c_master_transmit_receive(
        bno_dev_handle,
        &reg_addr, 1,
        reg_data, cnt,
        I2C_MASTER_TIMEOUT_MS
    );
    return (err == ESP_OK) ? BNO055_SUCCESS : BNO055_ERROR;
}

// Scrittura registri via I2C (il primo byte del buffer e' l'indirizzo del registro)
static s8 bno055_i2c_write(u8 dev_addr, u8 reg_addr, u8 *reg_data, u8 cnt) {
    (void)dev_addr;
    uint8_t buffer[cnt + 1];
    buffer[0] = reg_addr;
    if (cnt > 0) {
        memcpy(&buffer[1], reg_data, cnt);
    }

    esp_err_t err = i2c_master_transmit(
        bno_dev_handle,
        buffer, sizeof(buffer),
        I2C_MASTER_TIMEOUT_MS
    );
    return (err == ESP_OK) ? BNO055_SUCCESS : BNO055_ERROR;
}

// Attesa in millisecondi su FreeRTOS
static void bno055_delay_ms(u32 msec) {
    vTaskDelay(pdMS_TO_TICKS(msec));
}

/* --------------------------------------------------------------------------
 * Gestione e inizializzazione bus I2C
 * -------------------------------------------------------------------------- */

// Rileva l'indirizzo del BNO055: 0x28 (ADDR a GND) oppure 0x29 (ADDR a VDD)
static u8 bno055_detect_addr(void) {
    for (u8 addr = 0x08; addr <= 0x77; addr++) {
        if (i2c_master_probe(i2c_bus_handle, addr, I2C_MASTER_TIMEOUT_MS) == ESP_OK) {
            ESP_LOGI(TAG, "Dispositivo I2C trovato all'indirizzo 0x%02X", addr);
            i2c_device_config_t probe_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addr,
            .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        };
        i2c_master_dev_handle_t probe_dev;
        if (i2c_master_bus_add_device(i2c_bus_handle, &probe_cfg, &probe_dev) == ESP_OK) {
            uint8_t rx[20] = {0};
            if (i2c_master_receive(probe_dev, rx, sizeof(rx), I2C_MASTER_TIMEOUT_MS) == ESP_OK) {
                ESP_LOG_BUFFER_HEX_LEVEL(TAG, rx, sizeof(rx), ESP_LOG_INFO);
            }

            // Invia SH-2 Product ID Request (len=6, ch=2, seq=0, cmd=0xF9, res=0x00)
            const uint8_t prod_id_req[] = {0x06, 0x00, 0x02, 0x00, 0xF9, 0x00};
            if (i2c_master_transmit(probe_dev, prod_id_req, sizeof(prod_id_req), I2C_MASTER_TIMEOUT_MS) == ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(20));
                memset(rx, 0, sizeof(rx));
                if (i2c_master_receive(probe_dev, rx, sizeof(rx), I2C_MASTER_TIMEOUT_MS) == ESP_OK) {
                    ESP_LOGI(TAG, "Risposta SH-2 da 0x%02X:", addr);
                    ESP_LOG_BUFFER_HEX_LEVEL(TAG, rx, sizeof(rx), ESP_LOG_INFO);
                }
            }
            i2c_master_bus_rm_device(probe_dev);
        }
        }
    }
    

    if (i2c_master_probe(i2c_bus_handle, BNO055_I2C_ADDR1, I2C_MASTER_TIMEOUT_MS) == ESP_OK) {
        return BNO055_I2C_ADDR1;
    }
    if (i2c_master_probe(i2c_bus_handle, BNO055_I2C_ADDR2, I2C_MASTER_TIMEOUT_MS) == ESP_OK) {
        return BNO055_I2C_ADDR2;
    }
    return 0;
}

// Sblocca il bus I2C se uno slave tiene SDA bassa (es. reset o brownout a meta' transazione)
static void i2c_bus_recovery(void) {
    gpio_set_direction(I2C_MASTER_SDA_IO, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction(I2C_MASTER_SCL_IO, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_level(I2C_MASTER_SDA_IO, 1);
    gpio_set_level(I2C_MASTER_SCL_IO, 1);
    // Pull-up interni attivi per distinguere uno slave bloccato dall'assenza di pull-up esterni
    gpio_pullup_en(I2C_MASTER_SDA_IO);
    gpio_pullup_en(I2C_MASTER_SCL_IO);
    esp_rom_delay_us(200);

    if (gpio_get_level(I2C_MASTER_SDA_IO) == 0) {
        ESP_LOGW(TAG, "SDA tenuta bassa: eseguo bus recovery");

        // 9 impulsi di clock su SCL per far completare il byte allo slave e liberare SDA
        for (int i = 0; i < 9; i++) {
            gpio_set_level(I2C_MASTER_SCL_IO, 0);
            esp_rom_delay_us(5);
            gpio_set_level(I2C_MASTER_SCL_IO, 1);
            esp_rom_delay_us(5);
        }

        // Condizione di STOP manuale (fronte di salita su SDA con SCL alto)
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

// Configura e installa il bus I2C Master
static esp_err_t i2c_master_init(void) {
    i2c_bus_recovery();

    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    return i2c_new_master_bus(&bus_config, &i2c_bus_handle);
}

/* --------------------------------------------------------------------------
 * Inizializzazione del sensore BNO055
 * -------------------------------------------------------------------------- */

static esp_err_t bno055_setup(void) {
    // Attende il completamento del boot interno prima della prima transazione I2C
    vTaskDelay(pdMS_TO_TICKS(BNO055_BOOT_DELAY_MS));

    u8 dev_addr = bno055_detect_addr();
    if (dev_addr == 0) {
        ESP_LOGE(TAG, "BNO055 non trovato sul bus I2C (SDA=GPIO%d, SCL=GPIO%d)",
                 I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = dev_addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    esp_err_t err = i2c_master_bus_add_device(i2c_bus_handle, &dev_cfg, &bno_dev_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Errore registrazione dispositivo BNO055 su I2C: %s", esp_err_to_name(err));
        return err;
    }

    bno_sensor.bus_read = bno055_i2c_read;
    bno_sensor.bus_write = bno055_i2c_write;
    bno_sensor.delay_msec = bno055_delay_ms;
    bno_sensor.dev_addr = dev_addr;

    // Dopo un reset il chip puo' fare ACK sull'indirizzo prima che i registri siano pronti
    s8 comres = BNO055_ERROR;
    for (int attempt = 1; attempt <= BNO055_INIT_RETRIES; attempt++) {
        comres = bno055_init(&bno_sensor);
        if (comres == BNO055_SUCCESS) {
            break;
        }
        if (attempt < BNO055_INIT_RETRIES) {
            vTaskDelay(pdMS_TO_TICKS(BNO055_INIT_RETRY_DELAY_MS));
        }
    }

    if (comres != BNO055_SUCCESS) {
        ESP_LOGE(TAG, "Inizializzazione BNO055 fallita (codice %d)", comres);
        return ESP_FAIL;
    }

    if (bno_sensor.chip_id != BNO055_CHIP_ID_VALUE) {
        ESP_LOGE(TAG, "Chip ID inatteso: 0x%02X (atteso 0x%02X)",
                 bno_sensor.chip_id, BNO055_CHIP_ID_VALUE);
        return ESP_ERR_INVALID_RESPONSE;
    }

    // Imposta alimentazione normale, unita' accelerometro in m/s^2 e fusione a 9 DOF (NDOF)
    u8 accel_unit = 0;
    if (bno055_set_power_mode(BNO055_POWER_MODE_NORMAL) != BNO055_SUCCESS ||
        bno055_get_accel_unit(&accel_unit) != BNO055_SUCCESS ||
        (accel_unit != BNO055_ACCEL_UNIT_MSQ &&
         bno055_set_accel_unit(BNO055_ACCEL_UNIT_MSQ) != BNO055_SUCCESS) ||
        bno055_set_operation_mode(BNO055_OPERATION_MODE_NDOF) != BNO055_SUCCESS) {
        ESP_LOGE(TAG, "Configurazione modalita' BNO055 fallita");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "BNO055 pronto (addr 0x%02X, chip ID 0x%02X, SW rev %d)",
             dev_addr, bno_sensor.chip_id, bno_sensor.sw_rev_id);
    return ESP_OK;
}


/* --------------------------------------------------------------------------
 * Entry point
 * -------------------------------------------------------------------------- */
void app_main(void) {
    esp_err_t err = i2c_master_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Errore inizializzazione I2C Master: %s", esp_err_to_name(err));
        return;
    }

    if (bno055_setup() != ESP_OK) {
        return;
    }

    // Loop deterministico a 100 Hz per l'acquisizione di angoli di Eulero e accelerazioni (X, Y, Z)
    struct bno055_euler_t euler_data;
    struct bno055_accel_t accel_data;
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(FCS_LOOP_PERIOD_MS);

    while (1) {
        if (bno055_read_euler_hrp(&euler_data) == BNO055_SUCCESS &&
            bno055_read_accel_xyz(&accel_data) == BNO055_SUCCESS) {
            double heading = (double)euler_data.h / BNO055_EULER_LSB_PER_DEG;
            double roll    = (double)euler_data.r / BNO055_EULER_LSB_PER_DEG;
            double pitch   = (double)euler_data.p / BNO055_EULER_LSB_PER_DEG;

            double accel_x = (double)accel_data.x / BNO055_ACCEL_LSB_PER_MSQ;
            double accel_y = (double)accel_data.y / BNO055_ACCEL_LSB_PER_MSQ;
            double accel_z = (double)accel_data.z / BNO055_ACCEL_LSB_PER_MSQ;

            ESP_LOGI(TAG,
                     "Euler -> Yaw/Heading: %6.2f° | Roll: %6.2f° | Pitch: %6.2f° | "
                     "Accel (m/s²) -> X: %6.2f | Y: %6.2f | Z: %6.2f",
                     heading, roll, pitch, accel_x, accel_y, accel_z);
        } else {
            ESP_LOGW(TAG, "Lettura BNO055 fallita (I2C timeout o NACK)");
        }

        vTaskDelayUntil(&last_wake_time, period);
    }
}