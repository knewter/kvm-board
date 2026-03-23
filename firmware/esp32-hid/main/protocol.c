#include "protocol.h"
#include <string.h>

uint8_t protocol_checksum(const uint8_t *data, size_t len) {
    uint8_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return sum;
}

void protocol_parser_init(protocol_parser_t *parser) {
    memset(parser, 0, sizeof(*parser));
    parser->state = PARSE_STATE_TYPE;
}

bool protocol_parser_feed(protocol_parser_t *parser, uint8_t byte) {
    switch (parser->state) {
        case PARSE_STATE_TYPE:
            parser->cmd.type = byte;
            parser->running_sum = byte;
            parser->state = PARSE_STATE_LENGTH;
            break;
        case PARSE_STATE_LENGTH:
            parser->cmd.length = byte;
            parser->running_sum += byte;
            parser->payload_idx = 0;
            if (byte == 0) {
                parser->state = PARSE_STATE_CHECKSUM;
            } else {
                parser->state = PARSE_STATE_PAYLOAD;
            }
            break;
        case PARSE_STATE_PAYLOAD:
            parser->cmd.payload[parser->payload_idx++] = byte;
            parser->running_sum += byte;
            if (parser->payload_idx >= parser->cmd.length) {
                parser->state = PARSE_STATE_CHECKSUM;
            }
            break;
        case PARSE_STATE_CHECKSUM:
            parser->state = PARSE_STATE_TYPE;
            if (byte == (parser->running_sum & 0xFF)) {
                return true;
            }
            break;
    }
    return false;
}

size_t protocol_build_packet(uint8_t *buf, size_t buf_size,
                             uint8_t cmd_type,
                             const uint8_t *payload, uint8_t payload_len) {
    size_t total = PROTOCOL_HEADER_SIZE + payload_len + PROTOCOL_CHECKSUM_SIZE;
    if (buf_size < total) return 0;
    buf[0] = cmd_type;
    buf[1] = payload_len;
    if (payload_len > 0 && payload != NULL) {
        memcpy(&buf[2], payload, payload_len);
    }
    buf[2 + payload_len] = protocol_checksum(buf, 2 + payload_len);
    return total;
}
