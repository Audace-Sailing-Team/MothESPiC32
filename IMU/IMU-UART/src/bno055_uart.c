/*
 * BNO055 UART Interface for ESP32 (ESP-IDF)
 *
 * UART: 115200 baud, 8N1
 *
 * Write:
 * [0xAA][0x00][REG][LEN][DATA...]
 *
 * Read:
 * [0xAA][0x01][REG][LEN]
 *
 * Read response:
 * [0xBB][LEN][DATA...]
 *
 * Write response:
 * [0xEE][STATUS]
 *
 * No checksum is used.
 */

#include "bno055_uart.h"
#include "esp_log.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "BNO055_UART";

#define BNO055_UART_HEADER_CMD       0xAA
#define BNO055_UART_HEADER_RESP      0xBB
#define BNO055_UART_HEADER_STATUS    0xEE

#define BNO055_UART_CMD_WRITE        0x00
#define BNO055_UART_CMD_READ         0x01

#define BNO055_UART_BAUD_RATE        115200
#define BNO055_UART_TIMEOUT_MS       100

#define BNO055_UART_MAX_DATA_LEN     128
#define BNO055_UART_MAX_TX_SIZE      (4 + BNO055_UART_MAX_DATA_LEN)

static uart_port_t g_uart_num = UART_NUM_1;
static SemaphoreHandle_t g_uart_mutex = NULL;

/**
 * @brief Write bytes to UART
 */
static s32 bno055_uart_write_bytes(
    const u8 *buffer,
    u32 length
)
{
    return uart_write_bytes(
        g_uart_num,
        (const char *)buffer,
        length
    );
}

static s32 bno055_uart_read_exact(
    u8 *buffer,
    u32 length
);

static s32 bno055_uart_read_exact(u8 *buffer, u32 length)
{
    if (buffer == NULL || length == 0) {
        return -1;
    }

    u32 received = 0;

    TickType_t start = xTaskGetTickCount();
    TickType_t timeout = pdMS_TO_TICKS(BNO055_UART_TIMEOUT_MS);

    if (timeout == 0) {
        timeout = 1;
    }

    while (received < length) {

        TickType_t elapsed = xTaskGetTickCount() - start;

        if (elapsed >= timeout) {
            return -1;
        }

        TickType_t remaining = timeout - elapsed;

        int ret = uart_read_bytes(
            g_uart_num,
            buffer + received,
            length - received,
            remaining
        );

        if (ret <= 0) {
            return -1;
        }

        received += (u32)ret;
    }

    return (s32)received;
}

s8 BNO055_UART_bus_read(
    u8 dev_addr,
    u8 reg_addr,
    u8 *reg_data,
    u8 cnt
)
{
    (void)dev_addr;

    if (reg_data == NULL || cnt == 0 ||
        cnt > BNO055_UART_MAX_DATA_LEN ||
        g_uart_mutex == NULL) {
        ESP_LOGE(TAG, "Invalid read parameters");
        return BNO055_ERROR;
    }

    if (xSemaphoreTake(g_uart_mutex, portMAX_DELAY) != pdTRUE) {
        return BNO055_ERROR;
    }

    s8 result = BNO055_ERROR;

    u8 tx_packet[4] = {
        BNO055_UART_HEADER_CMD,
        BNO055_UART_CMD_READ,
        reg_addr,
        cnt
    };

    /* Discard any bytes left from a previous failed transaction. */
    uart_flush_input(g_uart_num);

    if (bno055_uart_write_bytes(tx_packet, sizeof(tx_packet))
        != (s32)sizeof(tx_packet)) {
        ESP_LOGE(TAG, "Failed to send read request");
        goto cleanup;
    }

    u8 response[2];

    if (bno055_uart_read_exact(response, sizeof(response)) !=
        (s32)sizeof(response)) {
        ESP_LOGE(TAG, "Read response timeout");
        goto cleanup;
    }

    if (response[0] == BNO055_UART_HEADER_STATUS) {
        ESP_LOGE(TAG, "Sensor read error: 0x%02X", response[1]);
        goto cleanup;
    }

    if (response[0] != BNO055_UART_HEADER_RESP) {
        ESP_LOGE(TAG, "Invalid response header: 0x%02X",
                 response[0]);
        uart_flush_input(g_uart_num);
        goto cleanup;
    }

    if (response[1] != cnt) {
        ESP_LOGE(TAG, "Unexpected response length: %u, expected: %u",
                 response[1], cnt);
        uart_flush_input(g_uart_num);
        goto cleanup;
    }

    if (bno055_uart_read_exact(reg_data, cnt) != (s32)cnt) {
        ESP_LOGE(TAG, "Incomplete register data");
        uart_flush_input(g_uart_num);
        goto cleanup;
    }

    result = BNO055_SUCCESS;

cleanup:
    xSemaphoreGive(g_uart_mutex);
    return result;
}

s8 BNO055_UART_bus_write(
    u8 dev_addr,
    u8 reg_addr,
    u8 *reg_data,
    u8 cnt
)
{
    (void)dev_addr;

    if (reg_data == NULL || cnt == 0 ||
        cnt > BNO055_UART_MAX_DATA_LEN ||
        g_uart_mutex == NULL) {
        ESP_LOGE(TAG, "Invalid write parameters");
        return BNO055_ERROR;
    }

    if (xSemaphoreTake(g_uart_mutex, portMAX_DELAY) != pdTRUE) {
        return BNO055_ERROR;
    }

    s8 result = BNO055_ERROR;

    u8 tx_packet[BNO055_UART_MAX_TX_SIZE];

    tx_packet[0] = BNO055_UART_HEADER_CMD;
    tx_packet[1] = BNO055_UART_CMD_WRITE;
    tx_packet[2] = reg_addr;
    tx_packet[3] = cnt;

    memcpy(&tx_packet[4], reg_data, cnt);

    u32 packet_len = 4 + cnt;

    uart_flush_input(g_uart_num);

    if (bno055_uart_write_bytes(tx_packet, packet_len) !=
        (s32)packet_len) {
        ESP_LOGE(TAG, "Failed to send write command");
        goto cleanup;
    }

    u8 response[2];

    if (bno055_uart_read_exact(response, sizeof(response)) !=
        (s32)sizeof(response)) {
        ESP_LOGE(TAG, "Write acknowledgement timeout");
        goto cleanup;
    }

    if (response[0] != BNO055_UART_HEADER_STATUS) {
        ESP_LOGE(TAG, "Invalid write response header: 0x%02X",
                 response[0]);
        goto cleanup;
    }

    if (response[1] != 0x01) {
        ESP_LOGE(TAG, "Write failed, sensor status: 0x%02X",
                 response[1]);
        goto cleanup;
    }

    result = BNO055_SUCCESS;

cleanup:
    xSemaphoreGive(g_uart_mutex);
    return result;
}

void BNO055_UART_delay_msek(u32 msek)
{
    if (msek == 0) {
        return;
    }

    TickType_t ticks = pdMS_TO_TICKS(msek);

    if (ticks == 0) {
        ticks = 1;
    }

    vTaskDelay(ticks);
}

s8 BNO055_UART_init(
    uart_port_t uart_num,
    gpio_num_t tx_pin,
    gpio_num_t rx_pin,
    struct bno055_t *bno055
)
{
    if (bno055 == NULL || uart_num >= UART_NUM_MAX) {
        ESP_LOGE(TAG, "Invalid initialization parameters");
        return BNO055_ERROR;
    }

    if (g_uart_mutex == NULL) {
        g_uart_mutex = xSemaphoreCreateMutex();

        if (g_uart_mutex == NULL) {
            ESP_LOGE(TAG, "Failed to create UART mutex");
            return BNO055_ERROR;
        }
    }

    uart_config_t uart_config = {
        .baud_rate = BNO055_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    esp_err_t err = uart_param_config(uart_num, &uart_config);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART configuration failed: %s",
                 esp_err_to_name(err));
        return BNO055_ERROR;
    }

    err = uart_set_pin(
        uart_num,
        tx_pin,
        rx_pin,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART pin configuration failed: %s",
                 esp_err_to_name(err));
        return BNO055_ERROR;
    }

    err = uart_driver_install(
        uart_num,
        1024,
        1024,
        0,
        NULL,
        0
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "UART driver installation failed: %s",
                 esp_err_to_name(err));
        return BNO055_ERROR;
    }

    g_uart_num = uart_num;

    bno055->bus_write = BNO055_UART_bus_write;
    bno055->bus_read = BNO055_UART_bus_read;
    bno055->delay_msec = BNO055_UART_delay_msek;
    bno055->dev_addr = BNO055_I2C_ADDR1;

    ESP_LOGI(TAG,
             "BNO055 UART initialized on UART%d (TX:%d, RX:%d)",
             uart_num, tx_pin, rx_pin);

    return BNO055_SUCCESS;
}