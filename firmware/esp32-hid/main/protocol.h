#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define CMD_KEY_DOWN      0x01
#define CMD_KEY_UP        0x02
#define CMD_MOUSE_MOVE    0x03
#define CMD_MOUSE_BUTTON  0x04
#define CMD_MOUSE_SCROLL  0x05
#define CMD_RESET         0x06

#define PROTOCOL_MAX_PAYLOAD 255
#define PROTOCOL_HEADER_SIZE 2
#define PROTOCOL_CHECKSUM_SIZE 1

typedef struct {
    uint8_t type;
    uint8_t length;
    uint8_t payload[PROTOCOL_MAX_PAYLOAD];
} protocol_cmd_t;

typedef enum {
    PARSE_STATE_TYPE,
    PARSE_STATE_LENGTH,
    PARSE_STATE_PAYLOAD,
    PARSE_STATE_CHECKSUM,
} parse_state_t;

typedef struct {
    parse_state_t state;
    protocol_cmd_t cmd;
    uint8_t payload_idx;
    uint8_t running_sum;
} protocol_parser_t;

void protocol_parser_init(protocol_parser_t *parser);
bool protocol_parser_feed(protocol_parser_t *parser, uint8_t byte);
size_t protocol_build_packet(uint8_t *buf, size_t buf_size,
                             uint8_t cmd_type,
                             const uint8_t *payload, uint8_t payload_len);
uint8_t protocol_checksum(const uint8_t *data, size_t len);
