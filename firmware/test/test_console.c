#include <stdio.h>
#include <string.h>

#include "console.h"
#include "test.h"

static console_result_t
feed(console_t *c, const char *s, uint32_t time) {
    console_result_t result = CONSOLE_NONE;
    while (*s) {
        console_result_t next = console_feed(c, *s++, time);
        if (next != CONSOLE_NONE) {
            result = next;
        }
    }
    return result;
}

int
main(void) {
    console_t c;
    console_init(&c);
    CHECK(feed(&c, "v 100 100\r", 0) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 'v');
    CHECK(console_feed(&c, '\n', 0) == CONSOLE_NONE);
    CHECK(feed(&c, "x\r\n", 0) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 'x');
    CHECK(console_feed(&c, '\n', 0) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 0);

    char frame[80];
    const char *body = "TASK,1,7,100,200,300,400";
    (void) snprintf(frame, sizeof(frame), "@%s*%04X\r\n", body, packet_crc16(body, (uint8_t) strlen(body)));
    CHECK(feed(&c, frame, 10) == CONSOLE_TASK);
    CHECK(c.task.sequence == 7);
    CHECK(c.task.x_mm == 100);
    CHECK(feed(&c, "@bad*v 100 100\n", 20) == CONSOLE_NAK);
    CHECK(c.task.sequence == 7);

    CHECK(feed(&c, "@TASK,", 30) == CONSOLE_NONE);
    CHECK(console_expire(&c, 30 + PACKET_TIMEOUT_MS + 1) == CONSOLE_NAK);
    CHECK(feed(&c, "v 100 100\n", 400) == CONSOLE_NONE);
    CHECK(feed(&c, "v 60 60\r\n", 401) == CONSOLE_COMMAND);
    CHECK(c.command.argv[0] == 60);

    CHECK(feed(&c, "v 100 ", 500) == CONSOLE_NONE);
    CHECK(feed(&c, frame, 501) == CONSOLE_TASK);
    CHECK(feed(&c, "100\n", 502) == CONSOLE_ERROR);
    char long_line[100];
    memset(long_line, '9', sizeof(long_line) - 2);
    long_line[sizeof(long_line) - 2] = '\n';
    long_line[sizeof(long_line) - 1] = '\0';
    CHECK(feed(&c, long_line, 503) == CONSOLE_ERROR);
    CHECK(feed(&c, "x\n", 504) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 'x');

    /*
     * A terminal that sends only CR for Enter. A pasted packet can never be
     * valid there (it needs LF), but it must not leave the console deaf:
     * after the NAK the next command has to work.
     */
    console_init(&c);
    (void) snprintf(frame, sizeof(frame), "@%s*%04X\r", body, packet_crc16(body, (uint8_t) strlen(body)));
    CHECK(feed(&c, frame, 1000) == CONSOLE_NONE);
    CHECK(console_expire(&c, 1000 + PACKET_TIMEOUT_MS + 1) == CONSOLE_NAK);
    CHECK(feed(&c, "x\r", 2000) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 'x');
    CHECK(feed(&c, "\r", 2001) == CONSOLE_COMMAND); /* the empty line that means stop */
    CHECK(c.command.letter == 0);

    /* A stray @ in the middle of a typed line costs that one line and no more. */
    console_init(&c);
    CHECK(feed(&c, "v 100 100@\r", 3000) == CONSOLE_NONE);
    CHECK(console_expire(&c, 3000 + PACKET_TIMEOUT_MS + 1) == CONSOLE_NAK);
    CHECK(feed(&c, "x\r", 4000) == CONSOLE_COMMAND);

    /* A damaged packet that ends in CR: its tail must not turn into a command. */
    console_init(&c);
    CHECK(feed(&c, "@bad*v 100 100\r", 5000) == CONSOLE_NONE);
    CHECK(console_expire(&c, 5000 + PACKET_TIMEOUT_MS + 1) == CONSOLE_NAK);
    CHECK(feed(&c, "x\r", 6000) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 'x');

    /* The first byte after start-up may be a line end. It is an empty line, which means stop. */
    console_init(&c);
    CHECK(console_feed(&c, '\n', 0) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 0);

    /*
     * A packet that was abandoned and timed out, whose tail arrives later
     * and ends in CR LF. The tail is swallowed, the LF of that pair is not
     * read as an empty line, and the next command works.
     */
    console_init(&c);
    CHECK(feed(&c, "@TASK,1,", 8000) == CONSOLE_NONE);
    CHECK(console_expire(&c, 8000 + PACKET_TIMEOUT_MS + 1) == CONSOLE_NAK);
    CHECK(feed(&c, "5,6,7,8*0000\r", 9000) == CONSOLE_NONE);
    CHECK(console_feed(&c, '\n', 9001) == CONSOLE_NONE);
    CHECK(feed(&c, "x\n", 9002) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 'x');

    /* A CR-ended packet that timed out, with its LF arriving late: that LF is not an empty line either. */
    console_init(&c);
    (void) snprintf(frame, sizeof(frame), "@%s*%04X\r", body, packet_crc16(body, (uint8_t) strlen(body)));
    CHECK(feed(&c, frame, 10000) == CONSOLE_NONE);
    CHECK(console_expire(&c, 10000 + PACKET_TIMEOUT_MS + 1) == CONSOLE_NAK);
    CHECK(console_feed(&c, '\n', 10300) == CONSOLE_NONE);
    CHECK(feed(&c, "e\n", 10301) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 'e');

    /* A packet with CRLF still works after all that, and its LF is not read as an empty line. */
    (void) snprintf(frame, sizeof(frame), "@%s*%04X\r\n", body, packet_crc16(body, (uint8_t) strlen(body)));
    CHECK(feed(&c, frame, 7000) == CONSOLE_TASK);
    CHECK(feed(&c, "e\n", 7001) == CONSOLE_COMMAND);
    CHECK(c.command.letter == 'e');
    return test_result("console");
}
