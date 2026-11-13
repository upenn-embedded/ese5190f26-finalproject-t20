/*
 * packet.h - parser for the one object upload of Sprint 1.
 *
 * Pure C with no hardware access, so the unit tests can run it. Receiving a
 * packet never starts any motion. The format is one line of text:
 *
 *   @TASK,1,sequence,x_mm,y_mm,target_x_mm,target_y_mm*CCCC\n
 *
 * CCCC is a CRC-16/CCITT-FALSE (polynomial 0x1021, start value 0xffff, no
 * reflection, no final XOR) over the ASCII bytes between @ and *. The fields
 * are unsigned decimals. The sequence is at most 65535 and the coordinates
 * must lie on the 1016 x 762 mm board. Lines may end in LF or CRLF. The
 * reply is ACK,<sequence> or NAK. See firmware/PROTOCOL.md for the details.
 */
#ifndef PACKET_H
#define PACKET_H

#include <stdbool.h>
#include <stdint.h>

#define PACKET_BOARD_X_MM 1016u
#define PACKET_BOARD_Y_MM 762u
#define PACKET_MAX_LINE   64u
#define PACKET_TIMEOUT_MS 250ul

typedef struct {
    uint16_t sequence;
    uint16_t x_mm;
    uint16_t y_mm;
    uint16_t target_x_mm;
    uint16_t target_y_mm;
} packet_task_t;

typedef enum { PACKET_NONE, PACKET_ACCEPT, PACKET_REJECT } packet_result_t;

typedef struct {
    char body[PACKET_MAX_LINE];
    uint32_t last_byte_ms;
    uint8_t length;
    bool active;
    bool invalid;
    bool saw_cr;
} packet_parser_t;

void packet_init(packet_parser_t *p);
uint16_t packet_crc16(const char *data, uint8_t length);

/* out is modified only on ACCEPT. Noise outside @...LF is ignored. A new @
 * rejects an unfinished packet and immediately begins a fresh one. Each
 * transport needs its own parser. On UART loss call packet_init(): bytes
 * without a fresh @ will then be ignored. */
packet_result_t packet_feed(packet_parser_t *p, char byte, uint32_t now_ms, packet_task_t *out);

/* Call between bytes too, so an abandoned frame cannot remain pending. */
packet_result_t packet_expire(packet_parser_t *p, uint32_t now_ms);

#endif
