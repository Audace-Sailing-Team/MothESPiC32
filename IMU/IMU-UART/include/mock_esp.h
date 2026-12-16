// Stub delle funzioni ESP-IDF usate dal tuo driver
#include <stdint.h>
#include <stdio.h>

typedef int esp_err_t;
typedef int uart_port_t;
typedef int gpio_num_t;
#define ESP_OK 0
#define UART_NUM_1 1
#define UART_PIN_NO_CHANGE -1
#define UART_DATA_8_BITS 0
#define UART_PARITY_DISABLE 0
#define UART_STOP_BITS_1 0
#define UART_HW_FLOWCTRL_DISABLE 0
#define UART_SCLK_APB 0
#define pdMS_TO_TICKS(x) (x)

typedef struct { int baud_rate; int data_bits; int parity; int stop_bits; int flow_ctrl; int source_clk; } uart_config_t;

// Stub functions
static inline esp_err_t uart_param_config(uart_port_t p, const uart_config_t *c) { (void)p;(void)c; return ESP_OK; }
static inline esp_err_t uart_set_pin(uart_port_t p, int t, int r, int x, int y) { (void)p;(void)t;(void)r;(void)x;(void)y; return ESP_OK; }
static inline esp_err_t uart_driver_install(uart_port_t p, int a, int b, int c, void *d, int e) { (void)p;(void)a;(void)b;(void)c;(void)d;(void)e; return ESP_OK; }
static inline int uart_write_bytes(uart_port_t p, const void *b, int l) { (void)p; printf("[UART TX] "); for(int i=0;i<l;i++) printf("%02X ", ((uint8_t*)b)[i]); printf("\n"); return l; }
static inline int uart_read_bytes(uart_port_t p, void *b, int l, int t) { (void)p;(void)t; /* qui inietti la risposta */ return l; }
static inline void vTaskDelay(int t) { (void)t; }
static inline const char* esp_err_to_name(esp_err_t e) { (void)e; return "ERR"; }

#define ESP_LOGE(tag, fmt, ...) printf("[E][%s] " fmt "\n", tag, ##__VA_ARGS__)
#define ESP_LOGI(tag, fmt, ...) printf("[I][%s] " fmt "\n", tag, ##__VA_ARGS__)