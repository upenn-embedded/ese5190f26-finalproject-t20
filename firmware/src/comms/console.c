#include "console.h"

void
console_init(console_t *c) {
    cmd_line_init(&c->line);
    packet_init(&c->packet);
    c->packet_line = false;
    c->skip_lf = false;
}

static console_result_t
packet_result(packet_result_t result) {
    if (result == PACKET_ACCEPT) {
        return CONSOLE_TASK;
    }
    return result == PACKET_REJECT ? CONSOLE_NAK : CONSOLE_NONE;
}

console_result_t
console_feed(console_t *c, char byte, uint32_t now_ms) {
    bool skip = c->skip_lf && byte == '\n';
    c->skip_lf = false;
    if (skip) {
        return CONSOLE_NONE;
    }
    if (c->packet_line || byte == '@') {
        cmd_line_init(&c->line);
        packet_result_t result = packet_feed(&c->packet, byte, now_ms, &c->task);
        /*
         * Stay in packet mode until the line ends, so the tail of a damaged
         * packet can never be read as a motor command. The line ends at LF,
         * or at a CR once the parser has given up on the packet. Terminals
         * that send only CR for Enter would otherwise never leave this mode.
         */
        bool ended_by_cr = byte == '\r' && !c->packet.active;
        c->packet_line = byte != '\n' && !ended_by_cr;
        if (ended_by_cr) {
            c->skip_lf = true;
        }
        return packet_result(result);
    }
    if (!cmd_line_feed(&c->line, byte)) {
        return CONSOLE_NONE;
    }
    c->skip_lf = byte == '\r';
    bool valid = !c->line.overflow && cmd_parse(c->line.buf, &c->command);
    cmd_line_init(&c->line);
    return valid ? CONSOLE_COMMAND : CONSOLE_ERROR;
}

console_result_t
console_expire(console_t *c, uint32_t now_ms) {
    /*
     * A packet that timed out after its CR was a complete line from a
     * terminal that sends CR only, so the line is over. Without a CR the
     * rest of the line may still arrive, and it stays swallowed through LF.
     */
    bool saw_cr = c->packet.saw_cr;
    packet_result_t result = packet_expire(&c->packet, now_ms);

    if (result == PACKET_REJECT && saw_cr) {
        c->packet_line = false;
        c->skip_lf = true;
    }
    return packet_result(result);
}
