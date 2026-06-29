#include "remote_protocol.h"

#include <string.h>

uint16_t proto_crc16_ccitt(const uint8_t *data, size_t length) {
    uint16_t crc = 0xFFFFu;
    size_t i;
    uint8_t bit;

    if (data == NULL) {
        return crc;
    }

    for (i = 0; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

void proto_finalize_wireless_control(WirelessControlPacket *packet) {
    if (packet == NULL) {
        return;
    }
    packet->magic = PROTO_MAGIC;
    packet->version = PROTO_VERSION;
    packet->message_type = PROTO_MSG_WIRELESS_CONTROL;
    packet->crc16 = 0u;
    packet->crc16 = proto_crc16_ccitt((const uint8_t *)packet,
                                      sizeof(*packet) - sizeof(packet->crc16));
}

bool proto_validate_wireless_control(const WirelessControlPacket *packet) {
    uint16_t expected;
    if (packet == NULL ||
        packet->magic != PROTO_MAGIC ||
        packet->version != PROTO_VERSION ||
        packet->message_type != PROTO_MSG_WIRELESS_CONTROL) {
        return false;
    }
    expected = proto_crc16_ccitt((const uint8_t *)packet,
                                 sizeof(*packet) - sizeof(packet->crc16));
    return expected == packet->crc16;
}

void proto_finalize_wireless_telemetry(WirelessTelemetryPacket *packet) {
    if (packet == NULL) {
        return;
    }
    packet->magic = PROTO_MAGIC;
    packet->version = PROTO_VERSION;
    packet->message_type = PROTO_MSG_WIRELESS_TELEMETRY;
    packet->crc16 = 0u;
    packet->crc16 = proto_crc16_ccitt((const uint8_t *)packet,
                                      sizeof(*packet) - sizeof(packet->crc16));
}

bool proto_validate_wireless_telemetry(const WirelessTelemetryPacket *packet) {
    uint16_t expected;
    if (packet == NULL ||
        packet->magic != PROTO_MAGIC ||
        packet->version != PROTO_VERSION ||
        packet->message_type != PROTO_MSG_WIRELESS_TELEMETRY) {
        return false;
    }
    expected = proto_crc16_ccitt((const uint8_t *)packet,
                                 sizeof(*packet) - sizeof(packet->crc16));
    return expected == packet->crc16;
}

size_t proto_encode_uart_frame(uint8_t message_type,
                               uint16_t sequence,
                               const void *payload,
                               uint8_t payload_length,
                               uint8_t *output,
                               size_t output_capacity) {
    size_t frame_length;
    uint16_t crc;

    if (output == NULL || payload_length > PROTO_MAX_PAYLOAD) {
        return 0u;
    }
    if (payload_length > 0u && payload == NULL) {
        return 0u;
    }

    frame_length = (size_t)payload_length + PROTO_UART_OVERHEAD;
    if (output_capacity < frame_length) {
        return 0u;
    }

    output[0] = PROTO_SOF1;
    output[1] = PROTO_SOF2;
    output[2] = PROTO_VERSION;
    output[3] = message_type;
    output[4] = payload_length;
    output[5] = (uint8_t)(sequence & 0xFFu);
    output[6] = (uint8_t)((sequence >> 8) & 0xFFu);

    if (payload_length > 0u) {
        memcpy(&output[7], payload, payload_length);
    }

    /* CRC covers version, type, length, sequence and payload; SOF is excluded. */
    crc = proto_crc16_ccitt(&output[2], (size_t)5u + payload_length);
    output[7u + payload_length] = (uint8_t)(crc & 0xFFu);
    output[8u + payload_length] = (uint8_t)((crc >> 8) & 0xFFu);
    return frame_length;
}

void proto_parser_init(ProtoParser *parser) {
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    parser->state = PARSER_WAIT_SOF1;
}

static void parser_reset(ProtoParser *parser) {
    parser->state = PARSER_WAIT_SOF1;
    parser->body_index = 0u;
    parser->body_target = 0u;
    parser->received_crc = 0u;
}

bool proto_parser_feed(ProtoParser *parser, uint8_t byte, ProtoMessage *message_out) {
    uint16_t calculated_crc;
    uint8_t payload_length;

    if (parser == NULL || message_out == NULL) {
        return false;
    }

    switch (parser->state) {
        case PARSER_WAIT_SOF1:
            if (byte == PROTO_SOF1) {
                parser->state = PARSER_WAIT_SOF2;
            }
            break;

        case PARSER_WAIT_SOF2:
            if (byte == PROTO_SOF2) {
                parser->body_index = 0u;
                parser->body_target = 0u;
                parser->state = PARSER_READ_BODY;
            } else if (byte != PROTO_SOF1) {
                parser_reset(parser);
            }
            break;

        case PARSER_READ_BODY:
            if (parser->body_index >= sizeof(parser->body)) {
                parser_reset(parser);
                break;
            }

            parser->body[parser->body_index++] = byte;

            if (parser->body_index == 3u) {
                payload_length = parser->body[2];
                if (payload_length > PROTO_MAX_PAYLOAD) {
                    parser_reset(parser);
                    break;
                }
                parser->body_target = (uint8_t)(5u + payload_length);
            }

            if (parser->body_target > 0u &&
                parser->body_index >= parser->body_target) {
                parser->state = PARSER_READ_CRC_LOW;
            }
            break;

        case PARSER_READ_CRC_LOW:
            parser->received_crc = byte;
            parser->state = PARSER_READ_CRC_HIGH;
            break;

        case PARSER_READ_CRC_HIGH:
            parser->received_crc |= (uint16_t)byte << 8;
            calculated_crc = proto_crc16_ccitt(parser->body, parser->body_target);

            if (calculated_crc == parser->received_crc &&
                parser->body[0] == PROTO_VERSION) {
                payload_length = parser->body[2];
                message_out->message_type = parser->body[1];
                message_out->payload_length = payload_length;
                message_out->sequence = (uint16_t)parser->body[3] |
                                        ((uint16_t)parser->body[4] << 8);
                if (payload_length > 0u) {
                    memcpy(message_out->payload, &parser->body[5], payload_length);
                }
                parser_reset(parser);
                return true;
            }

            parser_reset(parser);
            break;

        default:
            parser_reset(parser);
            break;
    }

    return false;
}

bool proto_sequence_is_newer(uint16_t incoming, uint16_t previous) {
    return (incoming != previous) && ((uint16_t)(incoming - previous) < 0x8000u);
}

int16_t proto_clamp_command(int32_t value) {
    if (value > 1000) {
        return 1000;
    }
    if (value < -1000) {
        return -1000;
    }
    return (int16_t)value;
}
