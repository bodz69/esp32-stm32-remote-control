#ifndef REMOTE_PROTOCOL_H
#define REMOTE_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_MAGIC                 0xCAFEu
#define PROTO_VERSION               1u
#define PROTO_SOF1                  0xAAu
#define PROTO_SOF2                  0x55u
#define PROTO_MAX_PAYLOAD           32u
#define PROTO_UART_OVERHEAD         9u
#define PROTO_MAX_UART_FRAME        (PROTO_MAX_PAYLOAD + PROTO_UART_OVERHEAD)

#define PROTO_CONTROL_TIMEOUT_MS    150u
#define PROTO_UART_TIMEOUT_MS       120u

/* Message types used on ESP-NOW and UART. */
typedef enum {
    PROTO_MSG_WIRELESS_CONTROL   = 0x01,
    PROTO_MSG_WIRELESS_TELEMETRY = 0x02,
    PROTO_MSG_UART_CONTROL       = 0x11,
    PROTO_MSG_UART_TELEMETRY     = 0x12
} ProtoMessageType;

/* Flags originating from the remote. Gateway adds LINK_OK before UART forwarding. */
typedef enum {
    CTRL_FLAG_ARM_REQUEST = (1u << 0),
    CTRL_FLAG_DEADMAN     = (1u << 1),
    CTRL_FLAG_ESTOP       = (1u << 2),
    CTRL_FLAG_SLOW_MODE   = (1u << 3),
    CTRL_FLAG_HORN        = (1u << 4),
    CTRL_FLAG_LINK_OK     = (1u << 7)
} ControlFlags;

typedef enum {
    VEHICLE_STATE_BOOT = 0,
    VEHICLE_STATE_DISARMED,
    VEHICLE_STATE_ARMED,
    VEHICLE_STATE_RUNNING,
    VEHICLE_STATE_FAILSAFE,
    VEHICLE_STATE_ESTOP,
    VEHICLE_STATE_FAULT
} VehicleState;

typedef enum {
    FAULT_NONE          = 0,
    FAULT_COMM_TIMEOUT  = (1u << 0),
    FAULT_ESTOP_LATCHED = (1u << 1),
    FAULT_BAD_COMMAND   = (1u << 2),
    FAULT_MOTOR_STALL   = (1u << 3),
    FAULT_UNDERVOLTAGE  = (1u << 4),
    FAULT_OVERCURRENT   = (1u << 5)
} FaultFlags;

typedef enum {
    SENSOR_VALID_BATTERY = (1u << 0),
    SENSOR_VALID_CURRENT = (1u << 1),
    SENSOR_VALID_SPEED   = (1u << 2),
    SENSOR_VALID_STEER   = (1u << 3)
} SensorValidFlags;

#pragma pack(push, 1)

/* ESP-NOW packet from the hand controller to the vehicle gateway. */
typedef struct {
    uint16_t magic;
    uint8_t version;
    uint8_t message_type;
    uint16_t session_id;
    uint16_t sequence;
    uint32_t timestamp_ms;
    int16_t throttle;          /* -1000 .. +1000 */
    int16_t steering;          /* -1000 .. +1000 */
    uint16_t buttons;
    uint8_t flags;
    uint8_t reserved;
    uint16_t crc16;
} WirelessControlPacket;

/* ESP-NOW packet from the vehicle gateway back to the hand controller. */
typedef struct {
    uint16_t magic;
    uint8_t version;
    uint8_t message_type;
    uint16_t session_id;
    uint16_t telemetry_sequence;
    uint16_t ack_control_sequence;
    uint32_t timestamp_ms;
    uint8_t vehicle_state;
    uint8_t link_quality;      /* 0 .. 100 */
    int8_t rssi_dbm;
    uint8_t sensor_valid_flags;
    uint16_t fault_flags;
    uint16_t battery_mv;
    int16_t motor_current_ma;
    int16_t motor_speed_rpm;
    int16_t motor_command;     /* -1000 .. +1000 */
    int16_t steering_angle_x10;
    uint16_t crc16;
} WirelessTelemetryPacket;

/* UART payload created by the gateway. It is wrapped in the generic UART frame. */
typedef struct {
    uint16_t session_id;
    uint16_t wireless_sequence;
    uint16_t command_age_ms;
    int16_t throttle;
    int16_t steering;
    uint16_t buttons;
    uint8_t flags;
    uint8_t link_quality;
} UartControlPayload;

/* UART payload created by STM32. It is wrapped in the generic UART frame. */
typedef struct {
    uint16_t session_id;
    uint16_t ack_control_sequence;
    uint8_t vehicle_state;
    uint8_t sensor_valid_flags;
    uint16_t fault_flags;
    uint16_t battery_mv;
    int16_t motor_current_ma;
    int16_t motor_speed_rpm;
    int16_t motor_command;
    int16_t steering_angle_x10;
} UartTelemetryPayload;

#pragma pack(pop)

typedef struct {
    uint8_t message_type;
    uint16_t sequence;
    uint8_t payload_length;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} ProtoMessage;

typedef enum {
    PARSER_WAIT_SOF1 = 0,
    PARSER_WAIT_SOF2,
    PARSER_READ_BODY,
    PARSER_READ_CRC_LOW,
    PARSER_READ_CRC_HIGH
} ProtoParserState;

typedef struct {
    ProtoParserState state;
    uint8_t body[5u + PROTO_MAX_PAYLOAD];
    uint8_t body_index;
    uint8_t body_target;
    uint16_t received_crc;
} ProtoParser;

uint16_t proto_crc16_ccitt(const uint8_t *data, size_t length);

void proto_finalize_wireless_control(WirelessControlPacket *packet);
bool proto_validate_wireless_control(const WirelessControlPacket *packet);

void proto_finalize_wireless_telemetry(WirelessTelemetryPacket *packet);
bool proto_validate_wireless_telemetry(const WirelessTelemetryPacket *packet);

size_t proto_encode_uart_frame(uint8_t message_type,
                               uint16_t sequence,
                               const void *payload,
                               uint8_t payload_length,
                               uint8_t *output,
                               size_t output_capacity);

void proto_parser_init(ProtoParser *parser);
bool proto_parser_feed(ProtoParser *parser, uint8_t byte, ProtoMessage *message_out);

bool proto_sequence_is_newer(uint16_t incoming, uint16_t previous);
int16_t proto_clamp_command(int32_t value);

#ifdef __cplusplus
}
#endif

#endif
