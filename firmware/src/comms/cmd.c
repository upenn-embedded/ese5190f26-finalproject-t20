#include "cmd.h"

void
cmd_line_init(cmd_line_t *l) {
    l->len = 0;
    l->overflow = false;
    l->buf[0] = '\0';
}

bool
cmd_line_feed(cmd_line_t *l, char c) {
    if (c == '\n' || c == '\r') {
        if (l->overflow) {
            l->len = 0;
        }
        l->buf[l->len] = '\0';
        return true;
    }
    if (l->overflow) {
        return false;
    }
    if (l->len >= CMD_LINE_MAX - 1u) {
        l->overflow = true;
        return false;
    }
    l->buf[l->len++] = c;
    return false;
}

static bool
is_sep(char c) {
    return c == ' ' || c == ',' || c == '\t';
}

bool
cmd_parse(const char *line, cmd_t *out) {
    const char *p = line;

    out->letter = 0;
    out->argc = 0;

    while (is_sep(*p)) {
        p++;
    }
    if (*p == '\0') {
        return true; /* empty line */
    }

    out->letter = *p++;
    if (*p != '\0' && !is_sep(*p)) {
        return false; /* the command is a single letter */
    }

    for (;;) {
        while (is_sep(*p)) {
            p++;
        }
        if (*p == '\0') {
            return true;
        }
        if (out->argc >= CMD_MAX_ARGS) {
            return false;
        }

        bool neg = false;
        if (*p == '-' || *p == '+') {
            neg = (*p == '-');
            p++;
        }
        if (*p < '0' || *p > '9') {
            return false;
        }

        /* Accumulate as a magnitude and reject anything past 9 digits' worth. */
        uint32_t mag = 0;
        while (*p >= '0' && *p <= '9') {
            if (mag > 99999999ul) {
                return false;
            }
            mag = mag * 10u + (uint32_t) (*p - '0');
            p++;
        }
        if (*p != '\0' && !is_sep(*p)) {
            return false;
        }

        out->argv[out->argc++] = neg ? -(int32_t) mag : (int32_t) mag;
    }
}
