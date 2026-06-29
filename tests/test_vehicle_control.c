#include "vehicle_control.h"
#include "remote_protocol.h"
#include "main.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static TIM_HandleTypeDef motor_timer;
static TIM_HandleTypeDef servo_timer;
static UART_HandleTypeDef communication_uart;
static uint16_t uart_sequence;

static void initialize_controller(void) {
    uart_sequence = 0;
    g_compare_ch1 = 0;
    g_compare_ch2 = 0;
    g_servo_compare = 0;
    g_motor_timer_handle = &motor_timer;
    VehicleControl_Init(&motor_timer,
                        TIM_CHANNEL_1,
                        TIM_CHANNEL_2,
                        &servo_timer,
                        TIM_CHANNEL_1,
                        &communication_uart);
}

static void feed_command(uint16_t session,
                         uint16_t wireless_sequence,
                         int16_t throttle,
                         int16_t steering,
                         uint8_t flags) {
    UartControlPayload payload;
    uint8_t frame[PROTO_MAX_UART_FRAME];
    size_t length;

    memset(&payload, 0, sizeof(payload));
    payload.session_id = session;
    payload.wireless_sequence = wireless_sequence;
    payload.command_age_ms = 0;
    payload.throttle = throttle;
    payload.steering = steering;
    payload.flags = flags;
    payload.link_quality = 100;

    length = proto_encode_uart_frame(PROTO_MSG_UART_CONTROL,
                                     uart_sequence++,
                                     &payload,
                                     sizeof(payload),
                                     frame,
                                     sizeof(frame));
    assert(length > 0);
    for (size_t i = 0; i < length; ++i) {
        VehicleControl_OnUartByte(frame[i]);
    }
}

static uint32_t arm_controller(uint16_t session, uint32_t start_ms) {
    uint16_t wireless_sequence = 1;
    uint32_t now;
    for (now = start_ms; now <= start_ms + 650; now += 10) {
        if (((now - start_ms) % 20u) == 0u) {
            feed_command(session,
                         wireless_sequence++,
                         0,
                         0,
                         CTRL_FLAG_LINK_OK | CTRL_FLAG_DEADMAN | CTRL_FLAG_ARM_REQUEST);
        }
        VehicleControl_Update(now);
    }
    assert(VehicleControl_GetState() == VEHICLE_STATE_ARMED);
    return now;
}

static void test_arm_run_and_link_loss(void) {
    initialize_controller();
    uint32_t now = arm_controller(100, 10);
    uint16_t wireless_sequence = 100;

    for (; now < 900; now += 10) {
        if ((now % 20u) == 0u) {
            feed_command(100,
                         wireless_sequence++,
                         800,
                         200,
                         CTRL_FLAG_LINK_OK | CTRL_FLAG_DEADMAN);
        }
        VehicleControl_Update(now);
    }

    assert(VehicleControl_GetState() == VEHICLE_STATE_RUNNING);
    assert(g_compare_ch1 > 0 || g_compare_ch2 > 0);

    feed_command(100, wireless_sequence++, 0, 0, 0);
    VehicleControl_Update(now);
    assert(VehicleControl_GetState() == VEHICLE_STATE_FAILSAFE);

    for (now += 10; now < 1250; now += 10) {
        if ((now % 20u) == 0u) {
            feed_command(100, wireless_sequence++, 0, 0, 0);
        }
        VehicleControl_Update(now);
    }

    assert(VehicleControl_GetState() == VEHICLE_STATE_DISARMED);
    assert(g_compare_ch1 == 0 && g_compare_ch2 == 0);
}

static void test_new_session_forces_failsafe(void) {
    initialize_controller();
    uint32_t now = arm_controller(200, 10);
    uint16_t wireless_sequence = 100;

    for (; now < 1000; now += 10) {
        if ((now % 20u) == 0u) {
            feed_command(200,
                         wireless_sequence++,
                         1000,
                         0,
                         CTRL_FLAG_LINK_OK | CTRL_FLAG_DEADMAN);
        }
        VehicleControl_Update(now);
    }
    assert(VehicleControl_GetState() == VEHICLE_STATE_RUNNING);

    feed_command(201,
                 1,
                 0,
                 0,
                 CTRL_FLAG_LINK_OK | CTRL_FLAG_DEADMAN | CTRL_FLAG_ARM_REQUEST);
    VehicleControl_Update(now);
    assert(VehicleControl_GetState() == VEHICLE_STATE_FAILSAFE);
}

static void test_uart_timeout_forces_failsafe(void) {
    initialize_controller();
    uint32_t now = arm_controller(300, 10);
    uint16_t wireless_sequence = 100;

    feed_command(300,
                 wireless_sequence++,
                 700,
                 0,
                 CTRL_FLAG_LINK_OK | CTRL_FLAG_DEADMAN);
    VehicleControl_Update(now);
    assert(VehicleControl_GetState() == VEHICLE_STATE_RUNNING);

    for (now += 10; now < 1000; now += 10) {
        VehicleControl_Update(now);
    }
    assert(VehicleControl_GetState() == VEHICLE_STATE_FAILSAFE ||
           VehicleControl_GetState() == VEHICLE_STATE_DISARMED);
    assert((VehicleControl_GetFaultFlags() & FAULT_COMM_TIMEOUT) != 0u);
}

static void test_estop_is_immediate_and_latched(void) {
    initialize_controller();
    feed_command(400,
                 1,
                 1000,
                 0,
                 CTRL_FLAG_LINK_OK | CTRL_FLAG_DEADMAN | CTRL_FLAG_ESTOP);
    VehicleControl_Update(10);

    assert(VehicleControl_GetState() == VEHICLE_STATE_ESTOP);
    assert((VehicleControl_GetFaultFlags() & FAULT_ESTOP_LATCHED) != 0u);
    assert(g_compare_ch1 == 0 && g_compare_ch2 == 0);

    feed_command(400, 2, 0, 0, CTRL_FLAG_LINK_OK);
    VehicleControl_Update(20);
    assert(VehicleControl_GetState() == VEHICLE_STATE_ESTOP);
}

int main(void) {
    test_arm_run_and_link_loss();
    test_new_session_forces_failsafe();
    test_uart_timeout_forces_failsafe();
    test_estop_is_immediate_and_latched();
    printf("All vehicle-control safety tests passed.\n");
    return 0;
}
