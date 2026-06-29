#include "vehicle_control.h"

#include <stdlib.h>
#include <string.h>

#define VC_MAX_PWM                    450
#define VC_CONTROL_PERIOD_MS          10u
#define VC_TELEMETRY_PERIOD_MS        50u
#define VC_UART_TIMEOUT_MS            PROTO_UART_TIMEOUT_MS
#define VC_ARM_HOLD_MS                500u
#define VC_ESTOP_CLEAR_HOLD_MS        2000u

#define VC_NORMAL_ACCEL_STEP          3
#define VC_NORMAL_DECEL_STEP          6
#define VC_SAFETY_DECEL_STEP          30

#define VC_THROTTLE_NEUTRAL           50
#define VC_STEERING_NEUTRAL           100
#define VC_RUNNING_THRESHOLD          30

#define VC_SERVO_CENTER_DEG           90
#define VC_SERVO_MIN_DEG              45
#define VC_SERVO_MAX_DEG              135
#define VC_SERVO_STEP_DEG             2

static TIM_HandleTypeDef *motor_tim;
static TIM_HandleTypeDef *servo_tim;
static UART_HandleTypeDef *comm_uart;
static uint32_t motor_forward_ch;
static uint32_t motor_reverse_ch;
static uint32_t servo_ch;

static ProtoParser uart_parser;
static volatile bool command_pending;
static volatile UartControlPayload pending_command;
static volatile uint16_t pending_sequence;
static volatile bool uart_error_pending;

static UartControlPayload active_command;
static uint16_t active_session_id;
static uint16_t last_uart_sequence;
static bool have_sequence;
static uint32_t last_uart_frame_ms;
static bool have_uart_frame;

static VehicleState vehicle_state = VEHICLE_STATE_BOOT;
static uint16_t fault_flags = FAULT_NONE;
static bool estop_latched;

static int current_speed;
static int target_speed;
static int current_servo_angle = VC_SERVO_CENTER_DEG;
static int target_servo_angle = VC_SERVO_CENTER_DEG;

static uint32_t last_control_update_ms;
static uint32_t last_telemetry_ms;
static uint32_t arm_hold_start_ms;
static uint32_t estop_clear_hold_start_ms;
static uint16_t telemetry_sequence;

static VehicleSensorData sensors;
static bool hardware_link_ok = true;

static int clamp_int(int value, int minimum, int maximum) {
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static bool elapsed(uint32_t now, uint32_t since, uint32_t period) {
    return (uint32_t)(now - since) >= period;
}

static bool command_neutral(const UartControlPayload *command) {
    return abs(command->throttle) < VC_THROTTLE_NEUTRAL &&
           abs(command->steering) < VC_STEERING_NEUTRAL;
}

static bool command_values_valid(const UartControlPayload *command) {
    return command->throttle >= -1000 && command->throttle <= 1000 &&
           command->steering >= -1000 && command->steering <= 1000;
}

static bool command_link_valid(const UartControlPayload *command) {
    return (command->flags & CTRL_FLAG_LINK_OK) != 0u &&
           command->command_age_ms <= PROTO_CONTROL_TIMEOUT_MS;
}

static bool communication_fresh(uint32_t now_ms) {
    return hardware_link_ok &&
           have_uart_frame &&
           !elapsed(now_ms, last_uart_frame_ms, VC_UART_TIMEOUT_MS) &&
           command_link_valid(&active_command);
}

static bool command_deadman(const UartControlPayload *command) {
    return (command->flags & CTRL_FLAG_DEADMAN) != 0u;
}

static bool command_arm_requested(const UartControlPayload *command) {
    return (command->flags & CTRL_FLAG_ARM_REQUEST) != 0u;
}

static bool command_estop(const UartControlPayload *command) {
    return (command->flags & CTRL_FLAG_ESTOP) != 0u;
}

static void motor_write_pwm(int signed_pwm) {
    int duty = abs(signed_pwm);
    duty = clamp_int(duty, 0, VC_MAX_PWM);

    if (signed_pwm > 0) {
        __HAL_TIM_SET_COMPARE(motor_tim, motor_forward_ch, duty);
        __HAL_TIM_SET_COMPARE(motor_tim, motor_reverse_ch, 0);
    } else if (signed_pwm < 0) {
        __HAL_TIM_SET_COMPARE(motor_tim, motor_forward_ch, 0);
        __HAL_TIM_SET_COMPARE(motor_tim, motor_reverse_ch, duty);
    } else {
        __HAL_TIM_SET_COMPARE(motor_tim, motor_forward_ch, 0);
        __HAL_TIM_SET_COMPARE(motor_tim, motor_reverse_ch, 0);
    }
}

static void motor_hard_stop(void) {
    current_speed = 0;
    target_speed = 0;
    motor_write_pwm(0);
}

static void servo_write_angle(int angle) {
    uint16_t pulse_us;
    angle = clamp_int(angle, 0, 180);
    pulse_us = (uint16_t)(500 + (angle * 2000) / 180);
    __HAL_TIM_SET_COMPARE(servo_tim, servo_ch, pulse_us);
}

static void enter_failsafe(uint16_t reason) {
    if (vehicle_state != VEHICLE_STATE_ESTOP &&
        vehicle_state != VEHICLE_STATE_FAULT) {
        vehicle_state = VEHICLE_STATE_FAILSAFE;
    }
    fault_flags |= reason;
    target_speed = 0;
    target_servo_angle = VC_SERVO_CENTER_DEG;
    arm_hold_start_ms = 0u;
}

static void enter_estop(void) {
    estop_latched = true;
    fault_flags |= FAULT_ESTOP_LATCHED;
    vehicle_state = VEHICLE_STATE_ESTOP;
    arm_hold_start_ms = 0u;
    estop_clear_hold_start_ms = 0u;
    target_servo_angle = VC_SERVO_CENTER_DEG;
    motor_hard_stop();
}

static void apply_speed_ramp(int step_up, int step_down) {
    if (current_speed < target_speed) {
        current_speed += step_up;
        if (current_speed > target_speed) {
            current_speed = target_speed;
        }
    } else if (current_speed > target_speed) {
        current_speed -= step_down;
        if (current_speed < target_speed) {
            current_speed = target_speed;
        }
    }
}

static void apply_servo_ramp(void) {
    if (current_servo_angle < target_servo_angle) {
        current_servo_angle += VC_SERVO_STEP_DEG;
        if (current_servo_angle > target_servo_angle) {
            current_servo_angle = target_servo_angle;
        }
    } else if (current_servo_angle > target_servo_angle) {
        current_servo_angle -= VC_SERVO_STEP_DEG;
        if (current_servo_angle < target_servo_angle) {
            current_servo_angle = target_servo_angle;
        }
    }
    servo_write_angle(current_servo_angle);
}

static void consume_pending_command(uint32_t now_ms) {
    UartControlPayload command;
    uint16_t sequence;
    bool pending;

    __disable_irq();
    pending = command_pending;
    if (pending) {
        command = pending_command;
        sequence = pending_sequence;
        command_pending = false;
    }
    __enable_irq();

    if (!pending) {
        return;
    }

    if (!command_values_valid(&command)) {
        fault_flags |= FAULT_BAD_COMMAND;
        enter_failsafe(FAULT_BAD_COMMAND);
        return;
    }

    if (!have_sequence || command.session_id != active_session_id) {
        const bool was_moving_or_armed = current_speed != 0 ||
                                         vehicle_state == VEHICLE_STATE_ARMED ||
                                         vehicle_state == VEHICLE_STATE_RUNNING;
        active_session_id = command.session_id;
        have_sequence = false;
        if (estop_latched) {
            vehicle_state = VEHICLE_STATE_ESTOP;
        } else if (was_moving_or_armed) {
            enter_failsafe(FAULT_COMM_TIMEOUT);
        } else {
            vehicle_state = VEHICLE_STATE_DISARMED;
        }
        target_speed = 0;
        arm_hold_start_ms = 0u;
    }

    if (have_sequence && !proto_sequence_is_newer(sequence, last_uart_sequence)) {
        return;
    }

    last_uart_sequence = sequence;
    have_sequence = true;
    active_command = command;
    last_uart_frame_ms = now_ms;
    have_uart_frame = true;

    if (command_estop(&active_command)) {
        enter_estop();
    } else if (!command_link_valid(&active_command)) {
        enter_failsafe(FAULT_COMM_TIMEOUT);
    }
}

static void update_estop_clear(uint32_t now_ms) {
    const bool clear_conditions = !command_estop(&active_command) &&
                                  command_neutral(&active_command) &&
                                  !command_deadman(&active_command) &&
                                  command_arm_requested(&active_command) &&
                                  communication_fresh(now_ms);

    if (!clear_conditions) {
        estop_clear_hold_start_ms = 0u;
        return;
    }

    if (estop_clear_hold_start_ms == 0u) {
        estop_clear_hold_start_ms = now_ms;
        return;
    }

    if (elapsed(now_ms, estop_clear_hold_start_ms, VC_ESTOP_CLEAR_HOLD_MS)) {
        estop_latched = false;
        fault_flags &= (uint16_t)~FAULT_ESTOP_LATCHED;
        vehicle_state = VEHICLE_STATE_DISARMED;
        estop_clear_hold_start_ms = 0u;
    }
}

static void update_disarmed(uint32_t now_ms) {
    const bool arm_conditions = communication_fresh(now_ms) &&
                                command_neutral(&active_command) &&
                                command_deadman(&active_command) &&
                                command_arm_requested(&active_command) &&
                                !command_estop(&active_command);

    target_speed = 0;
    target_servo_angle = VC_SERVO_CENTER_DEG;

    if (!arm_conditions) {
        arm_hold_start_ms = 0u;
        return;
    }

    if (arm_hold_start_ms == 0u) {
        arm_hold_start_ms = now_ms;
        return;
    }

    if (elapsed(now_ms, arm_hold_start_ms, VC_ARM_HOLD_MS)) {
        vehicle_state = VEHICLE_STATE_ARMED;
        fault_flags &= (uint16_t)~(FAULT_COMM_TIMEOUT | FAULT_BAD_COMMAND);
        arm_hold_start_ms = 0u;
    }
}

static void update_armed_or_running(uint32_t now_ms) {
    int commanded_pwm;
    int steering_angle;

    if (!communication_fresh(now_ms)) {
        enter_failsafe(FAULT_COMM_TIMEOUT);
        return;
    }
    if (!command_deadman(&active_command)) {
        enter_failsafe(FAULT_NONE);
        return;
    }
    if (command_estop(&active_command)) {
        enter_estop();
        return;
    }

    commanded_pwm = (active_command.throttle * VC_MAX_PWM) / 1000;
    if ((active_command.flags & CTRL_FLAG_SLOW_MODE) != 0u) {
        commanded_pwm = clamp_int(commanded_pwm,
                                  -(VC_MAX_PWM * 4) / 10,
                                  (VC_MAX_PWM * 4) / 10);
    }

    target_speed = commanded_pwm;
    steering_angle = VC_SERVO_CENTER_DEG +
                     (active_command.steering * 45) / 1000;
    target_servo_angle = clamp_int(steering_angle,
                                   VC_SERVO_MIN_DEG,
                                   VC_SERVO_MAX_DEG);

    vehicle_state = abs(active_command.throttle) > VC_RUNNING_THRESHOLD
                        ? VEHICLE_STATE_RUNNING
                        : VEHICLE_STATE_ARMED;
}

static void update_state_machine(uint32_t now_ms) {
    if (uart_error_pending) {
        __disable_irq();
        uart_error_pending = false;
        __enable_irq();
        enter_failsafe(FAULT_COMM_TIMEOUT);
    }

    if (!have_uart_frame || elapsed(now_ms, last_uart_frame_ms, VC_UART_TIMEOUT_MS)) {
        if (vehicle_state == VEHICLE_STATE_ARMED ||
            vehicle_state == VEHICLE_STATE_RUNNING ||
            vehicle_state == VEHICLE_STATE_FAILSAFE) {
            enter_failsafe(FAULT_COMM_TIMEOUT);
        }
    }

    if (estop_latched || vehicle_state == VEHICLE_STATE_ESTOP) {
        vehicle_state = VEHICLE_STATE_ESTOP;
        target_speed = 0;
        target_servo_angle = VC_SERVO_CENTER_DEG;
        update_estop_clear(now_ms);
        return;
    }

    switch (vehicle_state) {
        case VEHICLE_STATE_BOOT:
            vehicle_state = VEHICLE_STATE_DISARMED;
            break;

        case VEHICLE_STATE_DISARMED:
            update_disarmed(now_ms);
            break;

        case VEHICLE_STATE_ARMED:
        case VEHICLE_STATE_RUNNING:
            update_armed_or_running(now_ms);
            break;

        case VEHICLE_STATE_FAILSAFE:
            target_speed = 0;
            target_servo_angle = VC_SERVO_CENTER_DEG;
            if (current_speed == 0) {
                vehicle_state = VEHICLE_STATE_DISARMED;
            }
            break;

        case VEHICLE_STATE_FAULT:
        default:
            target_speed = 0;
            target_servo_angle = VC_SERVO_CENTER_DEG;
            break;
    }
}

static int16_t motor_command_permille(void) {
    return (int16_t)((current_speed * 1000) / VC_MAX_PWM);
}

static void send_telemetry(void) {
    UartTelemetryPayload payload;
    uint8_t frame[PROTO_MAX_UART_FRAME];
    size_t frame_length;

    memset(&payload, 0, sizeof(payload));
    payload.session_id = active_session_id;
    payload.ack_control_sequence = active_command.wireless_sequence;
    payload.vehicle_state = (uint8_t)vehicle_state;
    payload.sensor_valid_flags = sensors.valid_flags | SENSOR_VALID_STEER;
    payload.fault_flags = fault_flags;
    payload.battery_mv = sensors.battery_mv;
    payload.motor_current_ma = sensors.motor_current_ma;
    payload.motor_speed_rpm = sensors.motor_speed_rpm;
    payload.motor_command = motor_command_permille();
    payload.steering_angle_x10 = (int16_t)(current_servo_angle * 10);

    frame_length = proto_encode_uart_frame(PROTO_MSG_UART_TELEMETRY,
                                           telemetry_sequence++,
                                           &payload,
                                           sizeof(payload),
                                           frame,
                                           sizeof(frame));
    if (frame_length > 0u && comm_uart != NULL) {
        (void)HAL_UART_Transmit(comm_uart,
                               frame,
                               (uint16_t)frame_length,
                               5u);
    }
}

void VehicleControl_Init(TIM_HandleTypeDef *motor_timer,
                         uint32_t motor_forward_channel,
                         uint32_t motor_reverse_channel,
                         TIM_HandleTypeDef *servo_timer,
                         uint32_t servo_channel,
                         UART_HandleTypeDef *communication_uart) {
    motor_tim = motor_timer;
    motor_forward_ch = motor_forward_channel;
    motor_reverse_ch = motor_reverse_channel;
    servo_tim = servo_timer;
    servo_ch = servo_channel;
    comm_uart = communication_uart;

    proto_parser_init(&uart_parser);
    memset(&active_command, 0, sizeof(active_command));
    memset(&sensors, 0, sizeof(sensors));

    command_pending = false;
    uart_error_pending = false;
    have_uart_frame = false;
    have_sequence = false;
    active_session_id = 0u;
    last_uart_sequence = 0u;
    last_uart_frame_ms = 0u;
    last_control_update_ms = 0u;
    last_telemetry_ms = 0u;
    arm_hold_start_ms = 0u;
    estop_clear_hold_start_ms = 0u;
    telemetry_sequence = 0u;
    estop_latched = false;
    hardware_link_ok = true;
    fault_flags = FAULT_NONE;
    vehicle_state = VEHICLE_STATE_DISARMED;
    current_speed = 0;
    target_speed = 0;
    current_servo_angle = VC_SERVO_CENTER_DEG;
    target_servo_angle = VC_SERVO_CENTER_DEG;

    motor_hard_stop();
    servo_write_angle(VC_SERVO_CENTER_DEG);
}

void VehicleControl_OnUartByte(uint8_t byte) {
    ProtoMessage message;

    if (!proto_parser_feed(&uart_parser, byte, &message)) {
        return;
    }

    if (message.message_type != PROTO_MSG_UART_CONTROL ||
        message.payload_length != sizeof(UartControlPayload)) {
        return;
    }

    memcpy((void *)&pending_command, message.payload, sizeof(UartControlPayload));
    pending_sequence = message.sequence;
    command_pending = true;
}

void VehicleControl_NotifyUartError(void) {
    uart_error_pending = true;
}

void VehicleControl_Update(uint32_t now_ms) {
    consume_pending_command(now_ms);

    if (elapsed(now_ms, last_control_update_ms, VC_CONTROL_PERIOD_MS)) {
        last_control_update_ms = now_ms;
        update_state_machine(now_ms);

        if (vehicle_state == VEHICLE_STATE_ESTOP ||
            vehicle_state == VEHICLE_STATE_FAULT) {
            motor_hard_stop();
        } else if (vehicle_state == VEHICLE_STATE_FAILSAFE) {
            apply_speed_ramp(VC_SAFETY_DECEL_STEP, VC_SAFETY_DECEL_STEP);
            motor_write_pwm(current_speed);
        } else {
            apply_speed_ramp(VC_NORMAL_ACCEL_STEP, VC_NORMAL_DECEL_STEP);
            motor_write_pwm(current_speed);
        }

        apply_servo_ramp();
    }

    if (elapsed(now_ms, last_telemetry_ms, VC_TELEMETRY_PERIOD_MS)) {
        last_telemetry_ms = now_ms;
        send_telemetry();
    }
}

void VehicleControl_SetSensorData(const VehicleSensorData *sensor_data) {
    if (sensor_data != NULL) {
        sensors = *sensor_data;
    }
}

void VehicleControl_SetHardwareLinkState(bool link_ok) {
    hardware_link_ok = link_ok;
    if (!link_ok) {
        uart_error_pending = true;
    }
}

VehicleState VehicleControl_GetState(void) {
    return vehicle_state;
}

uint16_t VehicleControl_GetFaultFlags(void) {
    return fault_flags;
}
