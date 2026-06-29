#ifndef MAIN_H
#define MAIN_H
#include <stdint.h>

typedef struct { int dummy; } TIM_HandleTypeDef;
typedef struct { int dummy; } UART_HandleTypeDef;

#define TIM_CHANNEL_1 1u
#define TIM_CHANNEL_2 2u
#define HAL_OK 0

extern int g_compare_ch1;
extern int g_compare_ch2;
extern int g_servo_compare;
extern TIM_HandleTypeDef *g_motor_timer_handle;
extern uint8_t g_last_uart_tx[128];
extern uint16_t g_last_uart_tx_len;

void stub_set_compare(TIM_HandleTypeDef *timer, uint32_t channel, int value);
int HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len, uint32_t timeout);

#define __HAL_TIM_SET_COMPARE(timer, channel, value) \
    do { (void)(timer); stub_set_compare((timer), (channel), (int)(value)); } while (0)
#define __disable_irq() do {} while (0)
#define __enable_irq() do {} while (0)

#endif
