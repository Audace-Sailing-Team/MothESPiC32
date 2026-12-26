#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

/* --------------------------------------------------------------------------
 * Configurazione I2C e parametri BNO08x
 * -------------------------------------------------------------------------- */

#define I2C_MASTER_NUM              I2C_NUM_0

// Target: ESP32 classico (esp32doit-devkit-v1).
// Non usare GPIO6..GPIO11 (riservati alla flash SPI interna); su ESP32-S3 usare GPIO8/9.
#define I2C_MASTER_SCL_IO           GPIO_NUM_8
#define I2C_MASTER_SDA_IO           GPIO_NUM_9

// Pin opzionali (impostare a GPIO_NUM_NC se non collegati)
#define BNO08X_RST_GPIO             GPIO_NUM_NC
#define BNO08X_INT_GPIO             GPIO_NUM_NC

// Se il bus presenta errori di timeout/NACK senza pull-up esterni da 2.2-4.7 kOhm, ridurre a 100000.
#define I2C_MASTER_FREQ_HZ          50000
#define I2C_MASTER_TIMEOUT_MS       100
#define BNO08X_SCL_WAIT_US          20000   // Tollera il clock stretching del BNO08x (20 ms)

#define BNO08X_I2C_ADDR_DEFAULT     0x4A    // DI/SA0 a GND
#define BNO08X_I2C_ADDR_ALT         0x4B    // DI/SA0 a VDD

#define BNO08X_BOOT_DELAY_MS        800
#define FCS_LOOP_PERIOD_MS          10      // 10 ms = 100 Hz
#define FCS_REPORT_INTERVAL_US      (FCS_LOOP_PERIOD_MS * 1000U)

/* --------------------------------------------------------------------------
 * Costanti protocollo SHTP / SH-2
 * -------------------------------------------------------------------------- */

#define SHTP_MAX_PACKET_LEN         512

#define SHTP_CH_COMMAND             0x00
#define SHTP_CH_EXECUTABLE          0x01
#define SHTP_CH_CONTROL             0x02
#define SHTP_CH_INPUT_NORMAL        0x03

#define SH2_EXEC_CMD_RESET          0x01

#define SH2_REPORT_PROD_ID_REQ      0xF9
#define SH2_REPORT_PROD_ID_RESP     0xF8
#define SH2_REPORT_SET_FEATURE      0xFD
#define SH2_REPORT_GET_FEATURE_RESP 0xFC
#define SH2_REPORT_BASE_TIMESTAMP   0xFB
#define SH2_REPORT_TIMESTAMP_REBASE 0xFA

#define SH2_SENSOR_ACCELEROMETER    0x01    // Q8  -> m/s^2
#define SH2_SENSOR_ROTATION_VECTOR  0x05    // Q14 -> quaternione unitario, Q12 -> accuracy (rad)

#define Q8_SCALE                    (1.0 / 256.0)
#define Q14_SCALE                   (1.0 / 16384.0)
#define RAD_TO_DEG                  57.29577951308232

static const char *TAG = "FCS_BNO08X";

static uint8_t bno_dev_addr = 0;
static uint8_t shtp_tx_seq[6] = {0};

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

static euler_data_t latest_euler = {0};
static accel_data_t latest_accel = {0};

/* --------------------------------------------------------------------------
 * Gestione e inizializzazione bus I2C
 * -------------------------------------------------------------------------- */

static void i2c_bus_recovery(void) {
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

static esp_err_t i2c_master_init(void) {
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

    // Tollera il clock stretching del BNO08x
#ifdef CONFIG_IDF_TARGET_ESP32
    // ESP32 classico: timeout lineare in cicli APB (80 MHz), max 20 bit (0xFFFFF ≈ 13.1 ms)
    uint32_t tout_cycles = (uint32_t)BNO08X_SCL_WAIT_US * 80U;
    if (tout_cycles > 0xFFFFFU) {
        tout_cycles = 0xFFFFFU;
    }
    err = i2c_set_timeout(I2C_MASTER_NUM, (int)tout_cycles);
#else
    // ESP32-S3 / C3 / ecc.: registro a 5 bit esponenziale (2^val cicli di clock I2C; max 0x1F)
    // 21 -> ~26 ms @ 80 MHz o ~52 ms @ 40 MHz XTAL
    err = i2c_set_timeout(I2C_MASTER_NUM, 21);
#endif
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "i2c_set_timeout fallito: %s", esp_err_to_name(err));
    }

    return ESP_OK;
}

static esp_err_t i2c_probe_addr(uint8_t addr) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (uint8_t)((addr << 1) | I2C_MASTER_WRITE), true);
    i2c_master_stop(cmd);
    esp_err_t err = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
    i2c_cmd_link_delete(cmd);
    return err;
}

static uint8_t bno08x_detect_addr(void) {
    if (i2c_probe_addr(BNO08X_I2C_ADDR_DEFAULT) == ESP_OK) {
        return BNO08X_I2C_ADDR_DEFAULT;
    }
    if (i2c_probe_addr(BNO08X_I2C_ADDR_ALT) == ESP_OK) {
        return BNO08X_I2C_ADDR_ALT;
    }
    return 0;
}

/* --------------------------------------------------------------------------
 * Livello trasporto SHTP su I2C
 * -------------------------------------------------------------------------- */

static esp_err_t shtp_send_packet(uint8_t channel, const uint8_t *payload, uint16_t payload_len) {
    uint16_t total_len = 4 + payload_len;
    if (total_len > SHTP_MAX_PACKET_LEN || channel >= sizeof(shtp_tx_seq)) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t frame[SHTP_MAX_PACKET_LEN];
    frame[0] = (uint8_t)(total_len & 0xFF);
    frame[1] = (uint8_t)((total_len >> 8) & 0x7F);
    frame[2] = channel;
    frame[3] = shtp_tx_seq[channel];
    if (payload_len > 0) {
        memcpy(&frame[4], payload, payload_len);
    }

    esp_err_t err = i2c_master_write_to_device(
        I2C_MASTER_NUM,
        bno_dev_addr,
        frame,
        total_len,
        pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS)
    );
    if (err == ESP_OK) {
        shtp_tx_seq[channel]++;
    }
    return err;
}

// Restituisce: >0 lunghezza pacchetto letto, 0 nessun dato pronto, <0 errore I2C
static int shtp_read_packet(uint8_t *buf, size_t buf_cap) {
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

/* --------------------------------------------------------------------------
 * Parsing report SH-2 e conversione Quaternione -> Eulero
 * -------------------------------------------------------------------------- */

static void quat_to_euler(double w, double x, double y, double z, euler_data_t *out) {
    // Roll (asse X)
    double sinr_cosp = 2.0 * (w * x + y * z);
    double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    out->roll = atan2(sinr_cosp, cosr_cosp) * RAD_TO_DEG;

    // Pitch (asse Y) con clamp per evitare NaN dovuti ad arrotondamenti Q14
    double sinp = 2.0 * (w * y - z * x);
    if (sinp > 1.0)  sinp = 1.0;
    if (sinp < -1.0) sinp = -1.0;
    out->pitch = asin(sinp) * RAD_TO_DEG;

    // Yaw / Heading (asse Z), normalizzato in [0, 360) come sul BNO055
    double siny_cosp = 2.0 * (w * z + x * y);
    double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    double yaw = atan2(siny_cosp, cosy_cosp) * RAD_TO_DEG;
    if (yaw < 0.0) {
        yaw += 360.0;
    }
    out->heading = yaw;
    out->valid = true;
}

static void sh2_parse_input_reports(const uint8_t *pkt, int pkt_len) {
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
            // Report non gestito in questo payload: interrompe la scansione del pacchetto corrente
            break;
        }
    }
}

static esp_err_t sh2_enable_sensor(uint8_t sensor_id, uint32_t interval_us,
                                   uint8_t *rx_buf, size_t rx_cap) {
    uint8_t cmd[17] = {0};
    cmd[0] = SH2_REPORT_SET_FEATURE;
    cmd[1] = sensor_id;
    // cmd[2] = feature flags (0), cmd[3..4] = change sensitivity (0)
    cmd[5] = (uint8_t)(interval_us & 0xFF);
    cmd[6] = (uint8_t)((interval_us >> 8) & 0xFF);
    cmd[7] = (uint8_t)((interval_us >> 16) & 0xFF);
    cmd[8] = (uint8_t)((interval_us >> 24) & 0xFF);
    // cmd[9..16] = batch interval & sensor-specific config (0)

    esp_err_t err = ESP_FAIL;
    for (int attempt = 1; attempt <= 5; attempt++) {
        err = shtp_send_packet(SHTP_CH_CONTROL, cmd, sizeof(cmd));
        if (err == ESP_OK) {
            break;
        }
        ESP_LOGW(TAG, "SET_FEATURE 0x%02X tentativo %d fallito: %s",
                 sensor_id, attempt, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(50));
        // Svuota eventuali pacchetti pendenti prima di riprovare
        for (int i = 0; i < 4; i++) {
            if (shtp_read_packet(rx_buf, rx_cap) <= 0) {
                break;
            }
        }
    }
    if (err != ESP_OK) {
        return err;
    }

    // Attende la risposta Get Feature Response (0xFC) drenando i pacchetti in coda
    // (evita di inviare il comando successivo mentre il BNO08x sta avviando i sensori)
    for (int wait = 0; wait < 10; wait++) {
        vTaskDelay(pdMS_TO_TICKS(20));
        for (int i = 0; i < 4; i++) {
            int len = shtp_read_packet(rx_buf, rx_cap);
            if (len <= 0) {
                break;
            }
            if (len >= 6 && rx_buf[2] == SHTP_CH_CONTROL &&
                rx_buf[4] == SH2_REPORT_GET_FEATURE_RESP && rx_buf[5] == sensor_id) {
                return ESP_OK;
            }
        }
    }

    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Inizializzazione del sensore BNO08x
 * -------------------------------------------------------------------------- */

static esp_err_t bno08x_setup(void) {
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
    esp_err_t err = shtp_send_packet(SHTP_CH_EXECUTABLE, &reset_cmd, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Invio soft reset BNO08x fallito: %s", esp_err_to_name(err));
        return err;
    }
    memset(shtp_tx_seq, 0, sizeof(shtp_tx_seq));
    vTaskDelay(pdMS_TO_TICKS(300));

    // Svuota eventuali pacchetti di boot (Advertisement / Reset Complete)
    uint8_t rx_buf[SHTP_MAX_PACKET_LEN];
    for (int i = 0; i < 10; i++) {
        if (shtp_read_packet(rx_buf, sizeof(rx_buf)) <= 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    // Richiesta Product ID (0xF9) su Channel 2
    const uint8_t prod_req[2] = {SH2_REPORT_PROD_ID_REQ, 0x00};
    err = shtp_send_packet(SHTP_CH_CONTROL, prod_req, sizeof(prod_req));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Invio Product ID Request fallito: %s", esp_err_to_name(err));
        return err;
    }

    bool got_prod_id = false;
    for (int attempt = 0; attempt < 25; attempt++) {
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
        return ESP_ERR_INVALID_RESPONSE;
    }

    // Abilita Rotation Vector (0x05) e Accelerometro (0x01) a 100 Hz (10000 us)
    err = sh2_enable_sensor(SH2_SENSOR_ROTATION_VECTOR, FCS_REPORT_INTERVAL_US,
                            rx_buf, sizeof(rx_buf));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Abilitazione Rotation Vector SH-2 fallita: %s", esp_err_to_name(err));
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    err = sh2_enable_sensor(SH2_SENSOR_ACCELEROMETER, FCS_REPORT_INTERVAL_US,
                            rx_buf, sizeof(rx_buf));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Abilitazione Accelerometro SH-2 fallita: %s", esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Entry point
 * -------------------------------------------------------------------------- */

void app_main(void) {
    if (i2c_master_init() != ESP_OK) {
        ESP_LOGE(TAG, "Errore inizializzazione I2C Master");
        return;
    }

    if (bno08x_setup() != ESP_OK) {
        return;
    }

    uint8_t rx_buf[SHTP_MAX_PACKET_LEN];
    TickType_t last_wake_time = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(FCS_LOOP_PERIOD_MS);

    while (1) {
        bool updated = false;

        // Svuota tutti i pacchetti disponibili in coda
        for (int i = 0; i < 8; i++) {
            int len = shtp_read_packet(rx_buf, sizeof(rx_buf));
            if (len < 0) {
                ESP_LOGW(TAG, "Lettura BNO08x fallita (I2C timeout o NACK)");
                break;
            }
            if (len == 0) {
                break;
            }
            if (rx_buf[2] == SHTP_CH_INPUT_NORMAL) {
                sh2_parse_input_reports(rx_buf, len);
                updated = true;
            }
        }

        if (updated && latest_euler.valid && latest_accel.valid) {
            ESP_LOGI(TAG,
                     "Euler -> Yaw/Heading: %6.2f° | Roll: %6.2f° | Pitch: %6.2f° | "
                     "Accel (m/s²) -> X: %6.2f | Y: %6.2f | Z: %6.2f",
                     latest_euler.heading, latest_euler.roll, latest_euler.pitch,
                     latest_accel.x, latest_accel.y, latest_accel.z);
        }

        vTaskDelayUntil(&last_wake_time, period);
    }
}