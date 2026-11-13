/*
 * console.h - sorts the bytes from the debug UART into commands and packets.
 *
 * Pure C with no hardware access, so the unit tests can run it. A line that
 * starts with @ goes to the packet parser, and any other line is a typed
 * command. Both can share the same serial port this way.
 */
#ifndef CONSOLE_H
#define CONSOLE_H

#include "cmd.h"
#include "packet.h"

typedef enum { CONSOLE_NONE, CONSOLE_COMMAND, CONSOLE_ERROR, CONSOLE_TASK, CONSOLE_NAK } console_result_t;

typedef struct {
    cmd_line_t line;
    cmd_t command;
    packet_parser_t packet;
    packet_task_t task;
    bool packet_line;
    bool skip_lf;
} console_t;

void console_init(console_t *c);
console_result_t console_feed(console_t *c, char byte, uint32_t now_ms);
console_result_t console_expire(console_t *c, uint32_t now_ms);

#endif
