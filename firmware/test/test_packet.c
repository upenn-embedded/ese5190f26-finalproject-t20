#include <stdio.h>
#include <string.h>

#include "packet.h"
#include "test.h"

static packet_result_t
feed(packet_parser_t *p, const char *s, packet_task_t *out) {
    packet_result_t result = PACKET_NONE;
    for (; *s != '\0'; ++s) {
        packet_result_t r = packet_feed(p, *s, 10, out);
        if (r != PACKET_NONE) {
            result = r;
        }
    }
    return result;
}

static void
frame(char *out, const char *body) {
    (void) snprintf(out, 128, "@%s*%04X\n", body, (unsigned int) packet_crc16(body, (uint8_t) strlen(body)));
}

static void
reject_body(packet_parser_t *p, packet_task_t *out, const char *body) {
    char wire[128];
    packet_task_t before = *out;
    frame(wire, body);
    CHECK_EQ(feed(p, wire, out), PACKET_REJECT);
    CHECK_EQ(out->sequence, before.sequence);
    CHECK_EQ(out->x_mm, before.x_mm);
    CHECK_EQ(out->y_mm, before.y_mm);
    CHECK_EQ(out->target_x_mm, before.target_x_mm);
    CHECK_EQ(out->target_y_mm, before.target_y_mm);
}

int
main(void) {
    packet_parser_t p;
    packet_task_t out = {0};
    char wire[128];
    packet_init(&p);
    CHECK_EQ(packet_crc16("123456789", 9), 0x29b1);
    CHECK_EQ(feed(&p, "noise\r\nOK\r\n", &out), PACKET_NONE);
    frame(wire, "TASK,1,65535,1016,762,0,0");
    CHECK_EQ(feed(&p, wire, &out), PACKET_ACCEPT);
    CHECK_EQ(out.sequence, 65535);
    CHECK_EQ(out.x_mm, 1016);
    CHECK_EQ(out.y_mm, 762);
    CHECK_EQ(out.target_x_mm, 0);
    CHECK_EQ(out.target_y_mm, 0);

    /* Streaming acceptance, repeated uploads, corruption preservation. */
    for (unsigned int i = 0; i < 100; ++i) {
        char body[64];
        (void) snprintf(body, sizeof(body), "TASK,1,%u,200,300,400,500", i);
        frame(wire, body);
        CHECK_EQ(feed(&p, wire, &out), PACKET_ACCEPT);
        CHECK_EQ(out.sequence, i);
    }
    for (uint8_t i = 0; i < 20; ++i) {
        frame(wire, "TASK,1,100,200,300,400,500");
        wire[9 + i % 8u] ^= 1; /* Payload or separator changes without a new CRC. */
        CHECK_EQ(feed(&p, wire, &out), PACKET_REJECT);
        CHECK_EQ(out.sequence, 99);
        CHECK_EQ(out.x_mm, 200);
    }
    reject_body(&p, &out, "TASK,2,1,200,300,400,500");
    reject_body(&p, &out, "TASK,1,65536,200,300,400,500");
    reject_body(&p, &out, "TASK,1,1,1017,300,400,500");
    reject_body(&p, &out, "TASK,1,1,200,763,400,500");
    reject_body(&p, &out, "TASK,1,1,200,300,1017,500");
    reject_body(&p, &out, "TASK,1,1,200,300,400,763");
    reject_body(&p, &out, "TASK,1,1,-1,300,400,500");
    reject_body(&p, &out, "TASK,1,1,+1,300,400,500");
    reject_body(&p, &out, "TASK,1,1,1.5,300,400,500");
    reject_body(&p, &out, "TASK,1,1,200,300,400");
    reject_body(&p, &out, "TASK,1,1,200,300,400,500,600");
    reject_body(&p, &out, "TASK,1,1, 200,300,400,500");
    reject_body(&p, &out, "TASK,1,1,999999999999,300,400,500");

    frame(wire, "TASK,1,0,0,0,0,0");
    size_t n = strlen(wire);
    wire[n - 1u] = '\r';
    wire[n] = '\n';
    wire[n + 1u] = '\0';
    CHECK_EQ(feed(&p, wire, &out), PACKET_ACCEPT);
    CHECK_EQ(feed(&p, "\r\n", &out), PACKET_NONE); /* CRLF cannot duplicate ACK. */

    frame(wire, "TASK,1,1,200,300,400,500");
    wire[strlen(wire) - 2u] = 'Z';
    CHECK_EQ(feed(&p, wire, &out), PACKET_REJECT);
    CHECK_EQ(feed(&p, "@TASK,1,1,200\r,300,400,500*0000\n", &out), PACKET_REJECT);

    CHECK_EQ(feed(&p, "@partial", &out), PACKET_NONE);
    CHECK_EQ(packet_feed(&p, '\0', 10, &out), PACKET_NONE);
    CHECK_EQ(feed(&p, "\n", &out), PACKET_REJECT);
    CHECK_EQ(feed(&p, "@", &out), PACKET_NONE);
    for (uint8_t i = 0; i < 100; ++i) {
        CHECK_EQ(packet_feed(&p, 'A', 10, &out), PACKET_NONE);
    }
    CHECK_EQ(feed(&p, "\n", &out), PACKET_REJECT);
    frame(wire, "TASK,1,5,200,300,400,500");
    CHECK_EQ(feed(&p, wire, &out), PACKET_ACCEPT); /* Recovery after overflow. */

    CHECK_EQ(feed(&p, "@unfinished", &out), PACKET_NONE);
    CHECK_EQ(packet_feed(&p, '@', 10, &out), PACKET_REJECT);
    CHECK(p.active);
    CHECK_EQ(feed(&p, wire + 1, &out), PACKET_ACCEPT);

    CHECK_EQ(packet_feed(&p, '@', UINT32_MAX - 20u, &out), PACKET_NONE);
    CHECK_EQ(packet_expire(&p, 100), PACKET_NONE);
    CHECK_EQ(packet_expire(&p, 229), PACKET_REJECT); /* Millisecond rollover. */
    CHECK(!p.active);
    CHECK_EQ(feed(&p, wire + 1, &out), PACKET_NONE); /* Truncated suffix ignored. */
    CHECK_EQ(feed(&p, wire, &out), PACKET_ACCEPT);

    CHECK_EQ(feed(&p, "@partial", &out), PACKET_NONE);
    packet_init(&p); /* UART error/overflow resets parser. */
    CHECK_EQ(feed(&p, wire + 1, &out), PACKET_NONE);
    CHECK_EQ(feed(&p, wire, &out), PACKET_ACCEPT);

    /* The checksum may be written in lower case hex. The firmware's own value for this body is 6CF8. */
    packet_init(&p);
    CHECK_EQ(feed(&p, "@TASK,1,1,200,300,400,500*6cf8\n", &out), PACKET_ACCEPT);
    CHECK_EQ(out.sequence, 1);
    CHECK_EQ(out.target_y_mm, 500);
    CHECK_EQ(feed(&p, "@TASK,1,2,200,300,400,500*6cF8\n", &out), PACKET_REJECT); /* sequence changed, old checksum */
    CHECK_EQ(out.sequence, 1);

    /*
     * A control byte inside an otherwise correct packet. The byte is not
     * stored, so the text that remains has a matching checksum, but the
     * packet was damaged on the wire and must be refused.
     */
    packet_init(&p);
    CHECK_EQ(feed(&p,
                  "@TASK,1,3,200,\x01"
                  "300,400,500*",
                  &out),
             PACKET_NONE);
    {
        char tail[16];
        const char *clean = "TASK,1,3,200,300,400,500";
        (void) snprintf(tail, sizeof tail, "%04X\n", (unsigned int) packet_crc16(clean, (uint8_t) strlen(clean)));
        CHECK_EQ(feed(&p, tail, &out), PACKET_REJECT);
    }
    CHECK_EQ(out.sequence, 1);

    /* The shortest packet there can be: every field a single zero. */
    packet_init(&p);
    {
        frame(wire, "TASK,1,0,0,0,0,0");
        CHECK_EQ(feed(&p, wire, &out), PACKET_ACCEPT);
        CHECK_EQ(out.sequence, 0);
        CHECK_EQ(out.x_mm, 0);
    }

    /* An empty field is not a zero, and a field must end in a comma and nothing else. */
    reject_body(&p, &out, "TASK,1,,200,300,400,500");
    reject_body(&p, &out, "TASK,1,7,200,300,400,");
    reject_body(&p, &out, "TASK,1,7.200,300,400,500");
    reject_body(&p, &out, "TASK,1,7,200 ,300,400,500");

    /*
     * A long packet followed by a short one. Nothing of the first may leak
     * into the second, which would happen if the stored text were not ended
     * properly before it is read.
     */
    {
        frame(wire, "TASK,1,65535,1016,762,1016,762");
        CHECK_EQ(feed(&p, wire, &out), PACKET_ACCEPT);
        frame(wire, "TASK,1,3,4,5,6,7");
        CHECK_EQ(feed(&p, wire, &out), PACKET_ACCEPT);
        CHECK_EQ(out.sequence, 3);
        CHECK_EQ(out.x_mm, 4);
        CHECK_EQ(out.y_mm, 5);
        CHECK_EQ(out.target_x_mm, 6);
        CHECK_EQ(out.target_y_mm, 7);
    }

    /*
     * The 250 ms timeout is the time since the last byte, not since the
     * start of the packet. A sender that takes two seconds in total but
     * never pauses longer than 200 ms is fine.
     */
    {
        uint32_t t = 100000;
        packet_result_t last = PACKET_NONE;
        frame(wire, "TASK,1,9,10,20,30,40");
        packet_init(&p);
        for (const char *c = wire; *c != '\0'; c++) {
            t += 200;
            CHECK_EQ(packet_expire(&p, t), PACKET_NONE);
            last = packet_feed(&p, *c, t, &out);
        }
        CHECK_EQ(last, PACKET_ACCEPT);
        CHECK_EQ(out.sequence, 9);
        /* The same sender pausing for 250 ms in the middle loses the packet. */
        packet_init(&p);
        CHECK_EQ(packet_feed(&p, '@', t, &out), PACKET_NONE);
        CHECK_EQ(packet_feed(&p, 'T', t + 10, &out), PACKET_NONE);
        CHECK_EQ(packet_expire(&p, t + 259), PACKET_NONE);
        CHECK_EQ(packet_expire(&p, t + 260), PACKET_REJECT);
    }

    /* A field may have at most five digits, even if its value is small and the checksum is right. */
    packet_init(&p);
    reject_body(&p, &out, "TASK,1,000001,200,300,400,500");
    reject_body(&p, &out, "TASK,1,1,000200,300,400,500");

    /* Anything between the CR and the LF of the line end is damage too. */
    packet_init(&p);
    CHECK_EQ(feed(&p, "@TASK,1,1,200,300,400,500*6CF8\rX\n", &out), PACKET_REJECT);
    return test_result("packet");
}
