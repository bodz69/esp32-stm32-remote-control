#ifndef VEHICLE_CONTROL_H
#define VEHICLE_CONTROL_H

#include "main.h"
#include "remote_protocol.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t battery_mv;
    int16_t motor_current_ma;
    int16_t motor_speed_rpm;
    uint8_t valid_flags;
} VehicleSensorData;

void VehicleControl_Init(TIM_HandleTypeDef *motor_timer,
                         uint32_t motor_forward_channel,
                         uint32_t motor_reverse_channel,
                         TIM_HandleTypeDef *servo_timer,
                         uint32_t servo_channel,
                         UART_HandleTypeDef *communication_uart);

/* Call from HAL_UART_RxCpltCallback for each received byte. */
void VehicleControl_OnUartByte(uint8_t byte);

/* Call from HAL_UART_ErrorCallback. The actual safety transition occurs in Update(). */
void VehicleControl_NotifyUartError(void);

/* Call repeatedly from the main loop, ideally every 1 ms. */
void VehicleControl_Update(uint32_t now_ms);

/* Optional hooks for future voltage/current/encoder sensors. */
void VehicleControl_SetSensorData(const VehicleSensorData *sensor_data);

/* Optional GPIO safety line from the gateway. Defaults to true until called. */
void VehicleControl_SetHardwareLinkState(bool link_ok);

VehicleState VehicleControl_GetState(void);
uint16_t VehicleControl_GetFaultFlags(void);

#ifdef __cplusplus
}
#endif

#endif
