/**
 * BNO055 UART Interface for ESP32 (ESP-IDF)
 * 
 * This file provides UART communication functions for BNO055 sensor,
 * compatible with Bosch Sensortec's BNO055 Sensor API.
 */

#ifndef BNO055_UART_H
#define BNO055_UART_H

#include "bno055.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize BNO055 UART interface
 * 
 * This function initializes the UART peripheral and configures the
 * bno055_t structure with UART bus read/write functions.
 * 
 * @param uart_num UART port number (UART_NUM_0, UART_NUM_1, UART_NUM_2)
 * @param tx_pin GPIO number for TX
 * @param rx_pin GPIO number for RX
 * @param bno055 Pointer to bno055_t structure to initialize
 * @return BNO055_SUCCESS on success, BNO055_ERROR on failure
 */
s8 BNO055_UART_init(uart_port_t uart_num, gpio_num_t tx_pin, gpio_num_t rx_pin, struct bno055_t *bno055);

/**
 * @brief UART bus read function
 * 
 * This function implements the BNO055 UART read protocol.
 * It sends a read request and parses the response.
 * 
 * @param dev_addr Device address (not used in UART, kept for API compatibility)
 * @param reg_addr Register address to read
 * @param reg_data Pointer to buffer where data will be stored
 * @param cnt Number of bytes to read
 * @return BNO055_SUCCESS on success, BNO055_ERROR on failure
 */
s8 BNO055_UART_bus_read(u8 dev_addr, u8 reg_addr, u8 *reg_data, u8 cnt);

/**
 * @brief UART bus write function
 * 
 * This function implements the BNO055 UART write protocol.
 * It sends a write command and validates the response.
 * 
 * @param dev_addr Device address (not used in UART, kept for API compatibility)
 * @param reg_addr Register address to write
 * @param reg_data Pointer to data to write
 * @param cnt Number of bytes to write
 * @return BNO055_SUCCESS on success, BNO055_ERROR on failure
 */
s8 BNO055_UART_bus_write(u8 dev_addr, u8 reg_addr, u8 *reg_data, u8 cnt);

/**
 * @brief Delay function for BNO055 API
 * 
 * @param msek Delay in milliseconds
 */
void BNO055_UART_delay_msek(u32 msek);

#ifdef __cplusplus
}
#endif

#endif /* BNO055_UART_H */