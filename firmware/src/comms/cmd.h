/*
 * cmd.h - line assembly and parsing for the debug UART command interface.
 *
 * Pure C with no hardware access, so the host tests in test/ can run it.
 *
 * A command is one line: a single letter followed by up to CMD_MAX_ARGS
 * signed decimal integers separated by spaces or commas, for example
 * "v 100 -100 2000". The meaning of each letter lives in commands.c.
 */
#ifndef CMD_H
#define CMD_H

#include <stdbool.h>
#include <stdint.h>

#define CMD_LINE_MAX 48u
#define CMD_MAX_ARGS 5u

typedef struct {
    char buf[CMD_LINE_MAX];
    uint8_t len;
    bool overflow;
} cmd_line_t;

typedef struct {
    char letter; /* 0 for an empty line */
    uint8_t argc;
    int32_t argv[CMD_MAX_ARGS];
} cmd_t;

void cmd_line_init(cmd_line_t *l);

/*
 * Feed one received character. Returns true when a full line is ready in
 * l->buf (NUL terminated, without the line ending). The caller parses it,
 * then calls cmd_line_init() before feeding more.
 *
 * A line longer than the buffer is thrown away whole: this returns true at
 * its line ending with l->overflow set and an empty buffer.
 */
bool cmd_line_feed(cmd_line_t *l, char c);

/* Parse a NUL-terminated line. Returns false if it is malformed. */
bool cmd_parse(const char *line, cmd_t *out);

#endif
