#include "main.h"
#include <string.h>

int g_compare_ch1;
int g_compare_ch2;
int g_servo_compare;
TIM_HandleTypeDef *g_motor_timer_handle;
uint8_t g_last_uart_tx[128];
uint16_t g_last_uart_tx_len;

void stub_set_compare(TIM_HandleTypeDef *timer, uint32_t channel, int value) {
    if (timer != g_motor_timer_handle) {
        g_servo_compare = value;
        return;
    }
    if (channel == TIM_CHANNEL_1) {
        g_compare_ch1 = value;
    } else if (channel == TIM_CHANNEL_2) {
        g_compare_ch2 = value;
    }
}

int HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len, uint32_t timeout) {
    (void)uart;
    (void)timeout;
    if (len > sizeof(g_last_uart_tx)) {
        len = sizeof(g_last_uart_tx);
    }
    memcpy(g_last_uart_tx, data, len);
    g_last_uart_tx_len = len;
    return HAL_OK;
}
