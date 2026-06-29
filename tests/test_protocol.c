#include "remote_protocol.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_crc_known_vector(void) {
    const uint8_t data[] = "123456789";
    assert(proto_crc16_ccitt(data, 9) == 0x29B1u);
}

static void test_wireless_packet_crc(void) {
    WirelessControlPacket packet = {0};
    packet.session_id = 42;
    packet.sequence = 65530;
    packet.timestamp_ms = 123456;
    packet.throttle = -700;
    packet.steering = 250;
    packet.buttons = 3;
    packet.flags = CTRL_FLAG_ARM_REQUEST | CTRL_FLAG_DEADMAN;

    proto_finalize_wireless_control(&packet);
    assert(proto_validate_wireless_control(&packet));

    packet.throttle++;
    assert(!proto_validate_wireless_control(&packet));
}

static void test_uart_round_trip(void) {
    UartControlPayload payload = {0};
    payload.session_id = 77;
    payload.wireless_sequence = 1234;
    payload.command_age_ms = 20;
    payload.throttle = 500;
    payload.steering = -300;
    payload.buttons = 2;
    payload.flags = CTRL_FLAG_DEADMAN | CTRL_FLAG_LINK_OK;
    payload.link_quality = 88;

    uint8_t frame[PROTO_MAX_UART_FRAME];
    const size_t length = proto_encode_uart_frame(PROTO_MSG_UART_CONTROL,
                                                   10,
                                                   &payload,
                                                   sizeof(payload),
                                                   frame,
                                                   sizeof(frame));
    assert(length == sizeof(payload) + PROTO_UART_OVERHEAD);

    ProtoParser parser;
    ProtoMessage message;
    proto_parser_init(&parser);

    bool ready = false;
    const uint8_t garbage[] = {0x00, 0xAA, 0xAA};
    for (size_t i = 0; i < sizeof(garbage); ++i) {
        ready = proto_parser_feed(&parser, garbage[i], &message);
        assert(!ready);
    }

    /* The last garbage byte is an SOF1, so skip the frame's first SOF1. */
    for (size_t i = 1; i < length; ++i) {
        if (proto_parser_feed(&parser, frame[i], &message)) {
            ready = true;
        }
    }

    assert(ready);
    assert(message.message_type == PROTO_MSG_UART_CONTROL);
    assert(message.sequence == 10);
    assert(message.payload_length == sizeof(payload));

    UartControlPayload decoded;
    memcpy(&decoded, message.payload, sizeof(decoded));
    assert(memcmp(&decoded, &payload, sizeof(payload)) == 0);
}

static void test_crc_rejects_corrupted_uart_frame(void) {
    UartTelemetryPayload payload = {0};
    uint8_t frame[PROTO_MAX_UART_FRAME];
    const size_t length = proto_encode_uart_frame(PROTO_MSG_UART_TELEMETRY,
                                                   99,
                                                   &payload,
                                                   sizeof(payload),
                                                   frame,
                                                   sizeof(frame));
    assert(length > 0);
    frame[8] ^= 0x80u;

    ProtoParser parser;
    ProtoMessage message;
    proto_parser_init(&parser);

    bool ready = false;
    for (size_t i = 0; i < length; ++i) {
        ready |= proto_parser_feed(&parser, frame[i], &message);
    }
    assert(!ready);
}

static void test_sequence_wrap(void) {
    assert(proto_sequence_is_newer(11, 10));
    assert(!proto_sequence_is_newer(10, 10));
    assert(proto_sequence_is_newer(0, 65535));
    assert(!proto_sequence_is_newer(65535, 0));
}

int main(void) {
    test_crc_known_vector();
    test_wireless_packet_crc();
    test_uart_round_trip();
    test_crc_rejects_corrupted_uart_frame();
    test_sequence_wrap();

    printf("All protocol tests passed.\n");
    printf("Sizes: WirelessControl=%zu WirelessTelemetry=%zu UartControl=%zu UartTelemetry=%zu\n",
           sizeof(WirelessControlPacket),
           sizeof(WirelessTelemetryPacket),
           sizeof(UartControlPayload),
           sizeof(UartTelemetryPayload));
    return 0;
}
