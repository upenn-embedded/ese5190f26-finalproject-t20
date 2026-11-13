#include "packet.h"

void
packet_init(packet_parser_t *p) {
    p->length = 0;
    p->active = false;
    p->invalid = false;
    p->saw_cr = false;
    p->last_byte_ms = 0;
}

uint16_t
packet_crc16(const char *data, uint8_t length) {
    uint16_t crc = 0xffffu;
    for (uint8_t i = 0; i < length; ++i) {
        crc ^= (uint16_t) ((uint16_t) (uint8_t) data[i] << 8);
        for (uint8_t bit = 0; bit < 8u; ++bit) {
            crc = (uint16_t) ((crc & 0x8000u) ? ((uint32_t) crc << 1) ^ 0x1021ul : ((uint32_t) crc << 1));
        }
    }
    return crc;
}

static int8_t
hex_value(char c) {
    if (c >= '0' && c <= '9') {
        return (int8_t) (c - '0');
    }
    if (c >= 'A' && c <= 'F') {
        return (int8_t) (c - 'A' + 10);
    }
    if (c >= 'a' && c <= 'f') {
        return (int8_t) (c - 'a' + 10);
    }
    return -1;
}

static bool
read_decimal(const char **cursor, uint16_t limit, uint16_t *value, char delimiter) {
    const char *s = *cursor;
    uint32_t n = 0;
    uint8_t digits = 0;
    while (*s >= '0' && *s <= '9') {
        if (++digits > 5u) {
            return false;
        }
        n = n * 10ul + (uint32_t) (*s++ - '0');
        if (n > limit) {
            return false;
        }
    }
    if (digits == 0u || *s != delimiter) {
        return false;
    }
    *value = (uint16_t) n;
    *cursor = s + 1;
    return true;
}

static bool
parse_task(packet_parser_t *p, packet_task_t *out) {
    /* The smallest payload is TASK,1,0,0,0,0,0*0000. */
    if (p->length < 20u || p->invalid) {
        return false;
    }
    uint8_t star = (uint8_t) (p->length - 5u);
    if (p->body[star] != '*') {
        return false;
    }
    uint16_t received_crc = 0;
    for (uint8_t i = (uint8_t) (star + 1u); i < p->length; ++i) {
        int8_t digit = hex_value(p->body[i]);
        if (digit < 0) {
            return false;
        }
        received_crc = (uint16_t) ((uint16_t) (received_crc << 4) | (uint16_t) digit);
    }
    if (received_crc != packet_crc16(p->body, star)) {
        return false;
    }
    const char prefix[] = "TASK,1,";
    for (uint8_t i = 0; i < sizeof(prefix) - 1u; ++i) {
        if (p->body[i] != prefix[i]) {
            return false;
        }
    }
    const char *cursor = p->body + sizeof(prefix) - 1u;
    packet_task_t candidate;
    if (!read_decimal(&cursor, UINT16_MAX, &candidate.sequence, ',') || !read_decimal(&cursor, PACKET_BOARD_X_MM, &candidate.x_mm, ',') ||
        !read_decimal(&cursor, PACKET_BOARD_Y_MM, &candidate.y_mm, ',') || !read_decimal(&cursor, PACKET_BOARD_X_MM, &candidate.target_x_mm, ',') ||
        !read_decimal(&cursor, PACKET_BOARD_Y_MM, &candidate.target_y_mm, '*') || cursor != p->body + star + 1u) {
        return false;
    }
    *out = candidate;
    return true;
}

packet_result_t
packet_expire(packet_parser_t *p, uint32_t now_ms) {
    if (p->active && now_ms - p->last_byte_ms >= PACKET_TIMEOUT_MS) {
        packet_init(p);
        return PACKET_REJECT;
    }
    return PACKET_NONE;
}

packet_result_t
packet_feed(packet_parser_t *p, char byte, uint32_t now_ms, packet_task_t *out) {
    packet_result_t expired = packet_expire(p, now_ms);
    if (byte == '@') {
        bool interrupted = p->active;
        packet_init(p);
        p->active = true;
        p->last_byte_ms = now_ms;
        return interrupted ? PACKET_REJECT : expired;
    }
    if (!p->active) {
        return expired;
    }
    p->last_byte_ms = now_ms;
    if (byte == '\n') {
        p->body[p->length] = '\0';
        bool accepted = parse_task(p, out);
        packet_init(p);
        return accepted ? PACKET_ACCEPT : PACKET_REJECT;
    }
    if (byte == '\r' && !p->saw_cr) {
        p->saw_cr = true;
        return PACKET_NONE;
    }
    if (p->saw_cr || byte < ' ' || byte > '~' || p->length >= PACKET_MAX_LINE - 1u) {
        p->invalid = true;
        return PACKET_NONE;
    }
    if (!p->invalid) {
        p->body[p->length++] = byte;
    }
    return PACKET_NONE;
}
