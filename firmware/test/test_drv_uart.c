/*
 * test_drv_uart.c - laptop tests for the two UART drivers against the fake
 * registers in test/fake_avr:
 *   uart.c         debug UART, USART3 on PB0 (TX) and PB1 (RX)
 *   bridge_uart.c  Wi-Fi bridge, USART1 on its alternate pins PC4 (TX) and PC5 (RX)
 *
 * Both drivers have the same shape (a transmit ring emptied by the
 * data-register-empty interrupt and a receive ring filled by the
 * receive-complete interrupt), so the tests that apply to both are written
 * once and run on each through a small table. What differs is tested
 * separately: the pins, the ring sizes and what happens after lost input.
 *
 * A test plays the hardware: to "receive" a byte it puts the byte in RXDATAL
 * and the status in RXDATAH and calls the receive handler; to "transmit" it
 * calls the data-register-empty handler and looks at TXDATAL.
 */
#include <avr/io.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "bridge_uart.h"
#include "test.h"
#include "uart.h"

/* The interrupt handlers, by their real vector names. */
void USART3_DRE_vect(void);
void USART3_RXC_vect(void);
void USART1_DRE_vect(void);
void USART1_RXC_vect(void);

/*
 * RXDATAH as the chip shows it for a good byte: only the "receive complete"
 * flag (bit 7) is set. Using 0 here would hide a driver that treats that
 * flag as an error.
 */
#define RX_OK     0x80u
#define RX_FERR   0x84u /* framing error, bit 2 */
#define RX_BUFOVF 0xC0u /* the two byte hardware buffer overflowed, bit 6 */

/* CTRLA values: bit 7 is the receive interrupt enable, bit 5 the data-register-empty interrupt enable. */
#define CTRLA_RX_ONLY   0x80u
#define CTRLA_RX_AND_TX 0xA0u

typedef struct {
    const char *name;
    USART_t *usart;
    void (*fresh)(void); /* registers reset, driver initialised, both rings empty, no fault pending */
    void (*dre_isr)(void);
    void (*rxc_isr)(void);
    bool (*write)(const char *data, uint8_t len);
    uint8_t (*tx_free)(void); /* NULL where the driver has no such call */
    int16_t (*read)(void);
    uint16_t (*tx_dropped)(void);
    uint16_t (*rx_errors)(void);
    unsigned tx_capacity; /* largest message an empty transmit ring takes */
    unsigned rx_capacity; /* most unread bytes the receive ring holds */
} dut_t;

/*
 * uart.c keeps its ring indices, its fault flag and its counters in static
 * variables that uart_init() does not clear, and it has no call that does.
 * So this gets back to a known state through the driver's own behavior:
 *   - the data-register-empty handler removes one queued byte per call
 *   - a line ending leaves the "discard the rest of the line" state
 *   - uart_read() reports a pending fault once and then drains the ring
 * The counters cannot be cleared, so the tests only look at how much they
 * change.
 */
static void
dbg_fresh(void) {
    fake_avr_reset();
    uart_init();
    for (unsigned i = 0; i < 256u && uart_tx_free() != 255u; i++) {
        USART3_DRE_vect();
    }
    USART3.RXDATAH = RX_OK;
    USART3.RXDATAL = '\n';
    USART3_RXC_vect();
    for (unsigned i = 0; i < 70u && uart_read() != -1; i++) {
    }
}

/* bridge_uart_init() clears the rings, the fault flag and both counters itself. */
static void
bridge_fresh(void) {
    fake_avr_reset();
    bridge_uart_init();
}

/* 256 byte transmit ring and 64 byte receive ring, one slot of each stays empty. */
static const dut_t dbg = {
    "the debug UART (uart.c)", &USART3, dbg_fresh, USART3_DRE_vect, USART3_RXC_vect, uart_write, uart_tx_free, uart_read, uart_tx_dropped, uart_rx_overruns, 255u, 63u,
};

/* 128 byte rings both ways, one slot of each stays empty. */
static const dut_t bridge = {
    "the Wi-Fi bridge UART (bridge_uart.c)",
    &USART1,
    bridge_fresh,
    USART1_DRE_vect,
    USART1_RXC_vect,
    bridge_uart_write,
    NULL,
    bridge_uart_read,
    bridge_uart_tx_dropped,
    bridge_uart_rx_errors,
    127u,
    127u,
};

/* ---- Helpers ------------------------------------------------------------------- */

/* Byte k of a test pattern. 251 is prime, so the pattern never lines up with a ring size. */
static uint8_t
stream_byte(unsigned k) {
    return (uint8_t) (k % 251u);
}

/*
 * Run the transmit handler once and say whether it sent this byte. TXDATAL
 * is preloaded with a different value, so a handler that writes nothing
 * cannot pass because of what an earlier call left there.
 */
static bool
tx_sends(const dut_t *d, uint8_t want) {
    d->usart->TXDATAL = (uint8_t) ~want;
    d->dre_isr();
    return d->usart->TXDATAL == want;
}

/*
 * Run the transmit handler on what should be an empty queue. It must send
 * nothing and turn its own interrupt off (on the chip it would otherwise
 * fire forever), without touching the receive interrupt enable.
 */
static bool
tx_goes_idle(const dut_t *d) {
    d->usart->TXDATAL = 0x5Au;
    d->dre_isr();
    return d->usart->TXDATAL == 0x5Au && d->usart->CTRLA == CTRLA_RX_ONLY;
}

static void
rx_byte(const dut_t *d, uint8_t byte, uint8_t status) {
    d->usart->RXDATAH = status;
    d->usart->RXDATAL = byte;
    d->rxc_isr();
}

static void
rx_text(const dut_t *d, const char *s) {
    while (*s != '\0') {
        rx_byte(d, (uint8_t) *s++, RX_OK);
    }
}

/* True if the next reads return exactly this text. */
static bool
rx_gives(const dut_t *d, const char *s) {
    bool same = true;

    while (*s != '\0') {
        same = (d->read() == (int16_t) (uint8_t) *s++) && same;
    }
    return same;
}

static unsigned
dropped_since(const dut_t *d, uint16_t before) {
    return (uint16_t) (d->tx_dropped() - before);
}

static unsigned
rx_errors_since(const dut_t *d, uint16_t before) {
    return (uint16_t) (d->rx_errors() - before);
}

/* ---- Init: registers ------------------------------------------------------------ */

static void
test_dbg_init_registers(void) {
    fake_avr_reset();
    /* PORTB is shared: PB3 is the LED and PB4 is the motor driver STBY. Both are set up as outputs elsewhere. */
    PORTB.DIR = 0x18;
    PORTB.OUT = 0x08;
    uart_init();

    /* TX is PB0: driven high (the idle level) and made an output. Only that pin. */
    CHECK_EQ(PORTB.OUTSET, 0x01);
    CHECK_EQ(PORTB.DIRSET, 0x01);
    /* RX is PB1: an input with the pull-up (bit 3 of PINnCTRL), or it floats until a terminal opens the port. */
    CHECK_EQ(PORTB.DIRCLR, 0x02);
    CHECK_EQ(PORTB.PIN1CTRL, 0x08);
    CHECK_EQ(PORTB.PIN0CTRL, 0x00);
    /* The whole-port registers must be left alone, or init would switch off STBY and the LED. */
    CHECK_EQ(PORTB.DIR, 0x18);
    CHECK_EQ(PORTB.OUT, 0x08);

    /* BAUD = 64 * f_clk / (16 * baud) = 64 * 24000000 / (16 * 115200) = 833.33, rounded to 833. */
    CHECK_EQ(USART3.BAUD, 833);
    /* 8N1, asynchronous: only the character size field is non-zero, 3 = 8 bits. */
    CHECK_EQ(USART3.CTRLC, 0x03);
    /* Receiver (bit 7) and transmitter (bit 6) on, normal speed, nothing else. */
    CHECK_EQ(USART3.CTRLB, 0xC0);
    /* Receive interrupt on. The transmit interrupt stays off until something is queued. */
    CHECK_EQ(USART3.CTRLA, CTRLA_RX_ONLY);

    /* USART3 uses its default pins, and the bridge's USART is not this driver's business. */
    CHECK_EQ(PORTMUX.USARTROUTEA, 0x00);
    CHECK_EQ(USART1.BAUD, 0);
    CHECK_EQ(USART1.CTRLB, 0x00);
}

static void
test_bridge_init_registers(void) {
    /*
     * USARTROUTEA holds two bits per USART: USART0 in bits 1:0, USART1 in
     * 3:2, USART2 in 5:4, USART3 in 7:6. The bridge needs USART1 = 01
     * (alternate pins PC4/PC5) and must keep the other three fields.
     *   0x00 -> 0x04   nothing set before
     *   0xFF -> 0xF7   every field 11: only bit 3 may be cleared
     *   0xAE -> 0xA6   1010 1110: the old USART1 value 11 becomes 01
     */
    static const uint8_t before[3] = {0x00, 0xFF, 0xAE};
    static const uint8_t after[3] = {0x04, 0xF7, 0xA6};

    for (unsigned i = 0; i < 3u; i++) {
        fake_avr_reset();
        PORTMUX.USARTROUTEA = before[i];
        PORTMUX.TCAROUTEA = 0x02; /* the motor PWM route, in the neighboring register */
        bridge_uart_init();
        CHECK_EQ(PORTMUX.USARTROUTEA, after[i]);
        CHECK_EQ(PORTMUX.TCAROUTEA, 0x02);
    }

    fake_avr_reset();
    /* PORTC also carries the motor pins: PC0..PC3, PC6 and PC7 are outputs, here with AIN1 and AIN2 high. */
    PORTC.DIR = 0xCF;
    PORTC.OUT = 0x0C;
    bridge_uart_init();

    /* TX is PC4: high and an output. RX is PC5: an input with its pull-up. */
    CHECK_EQ(PORTC.OUTSET, 0x10);
    CHECK_EQ(PORTC.DIRSET, 0x10);
    CHECK_EQ(PORTC.DIRCLR, 0x20);
    CHECK_EQ(PORTC.PIN5CTRL, 0x08);
    CHECK_EQ(PORTC.PIN4CTRL, 0x00);
    /* A whole-port write here would change the motor direction pins. */
    CHECK_EQ(PORTC.DIR, 0xCF);
    CHECK_EQ(PORTC.OUT, 0x0C);

    /* Same 115200 8N1 setup as the debug UART: 64 * 24000000 / (16 * 115200) = 833.33 -> 833. */
    CHECK_EQ(USART1.BAUD, 833);
    CHECK_EQ(USART1.CTRLC, 0x03);
    CHECK_EQ(USART1.CTRLB, 0xC0);
    CHECK_EQ(USART1.CTRLA, CTRLA_RX_ONLY);

    CHECK_EQ(USART3.BAUD, 0);
    CHECK_EQ(USART3.CTRLB, 0x00);
}

/* ---- Transmit, both drivers ------------------------------------------------------- */

static void
test_tx_order_and_interrupt_enable(const dut_t *d) {
    /* A message is counted bytes, not a C string: 0x00 and bytes above 0x7F must go out too. */
    static const char binary[3] = {0x00, (char) 0xFF, (char) 0x80};

    d->fresh();
    uint16_t dropped0 = d->tx_dropped();

    CHECK_EQ(d->usart->CTRLA, CTRLA_RX_ONLY);
    CHECK(d->write("AB", 2));
    /* Queuing turns the transmit interrupt on and leaves the receive interrupt on. */
    CHECK_EQ(d->usart->CTRLA, CTRLA_RX_AND_TX);
    CHECK(d->write(binary, 3));

    CHECK(tx_sends(d, 'A'));
    /* More is queued, so the handler must not switch itself off yet. */
    CHECK_EQ(d->usart->CTRLA, CTRLA_RX_AND_TX);
    CHECK(tx_sends(d, 'B'));
    CHECK(tx_sends(d, 0x00));
    CHECK(tx_sends(d, 0xFF));
    CHECK(tx_sends(d, 0x80));
    CHECK(tx_goes_idle(d));
    CHECK(tx_goes_idle(d)); /* and a second call on an empty queue still sends nothing */

    /* The next message has to start the transmitter again. */
    CHECK(d->write("C", 1));
    CHECK_EQ(d->usart->CTRLA, CTRLA_RX_AND_TX);
    CHECK(tx_sends(d, 'C'));
    CHECK(tx_goes_idle(d));

    CHECK_EQ(dropped_since(d, dropped0), 0);
}

/*
 * Queuing switches interrupts off for a moment to change CTRLA. It has to put
 * the interrupt bit back the way it found it: on when called from the main
 * loop, and still off when called with interrupts already disabled.
 */
static void
test_tx_keeps_interrupt_state(const dut_t *d) {
    d->fresh();

    SREG = 0x80;
    CHECK(d->write("a", 1));
    CHECK_EQ(SREG, 0x80);

    SREG = 0x00;
    CHECK(d->write("b", 1));
    CHECK_EQ(SREG, 0x00);
    /* The enable bit is set in this case too. */
    CHECK_EQ(d->usart->CTRLA, CTRLA_RX_AND_TX);
    SREG = 0x80;
}

static void
test_tx_drops_whole_message(const dut_t *d) {
    char fill[255];
    unsigned kept = d->tx_capacity - 5u; /* leaves room for exactly 5 more bytes */
    unsigned wrong = 0;

    d->fresh();
    uint16_t dropped0 = d->tx_dropped();

    for (unsigned i = 0; i < kept; i++) {
        fill[i] = (char) stream_byte(i);
    }
    CHECK(d->write(fill, (uint8_t) kept));

    /* Six bytes do not fit in five. None of them may be queued. */
    CHECK(!d->write("DROPME", 6));
    CHECK_EQ(dropped_since(d, dropped0), 1);
    if (d->tx_free != NULL) {
        CHECK_EQ(d->tx_free(), 5);
    }
    /* The space is still all there: a five byte message goes in, a sixth byte does not. */
    CHECK(d->write("12345", 5));
    CHECK(!d->write("6", 1));
    CHECK_EQ(dropped_since(d, dropped0), 2);

    /* What comes out is the first message and the five byte one, with nothing of the dropped ones. */
    for (unsigned i = 0; i < kept; i++) {
        wrong += tx_sends(d, stream_byte(i)) ? 0u : 1u;
    }
    CHECK_EQ(wrong, 0);
    CHECK(tx_sends(d, '1'));
    CHECK(tx_sends(d, '2'));
    CHECK(tx_sends(d, '3'));
    CHECK(tx_sends(d, '4'));
    CHECK(tx_sends(d, '5'));
    CHECK(tx_goes_idle(d));
}

static void
test_tx_largest_message(const dut_t *d) {
    char buf[255];
    unsigned wrong = 0;

    d->fresh();
    uint16_t dropped0 = d->tx_dropped();

    /* Move the ring indices to 100 first, so the big message has to wrap around the end of the array. */
    for (unsigned i = 0; i < 100u; i++) {
        buf[i] = (char) stream_byte(i);
    }
    CHECK(d->write(buf, 100));
    for (unsigned i = 0; i < 100u; i++) {
        wrong += tx_sends(d, stream_byte(i)) ? 0u : 1u;
    }

    /* An empty ring takes a message of ring size minus one, and then it is full. */
    for (unsigned i = 0; i < d->tx_capacity; i++) {
        buf[i] = (char) stream_byte(100u + i);
    }
    CHECK(d->write(buf, (uint8_t) d->tx_capacity));
    if (d->tx_free != NULL) {
        CHECK_EQ(d->tx_free(), 0);
    }
    CHECK(!d->write("x", 1));
    CHECK_EQ(dropped_since(d, dropped0), 1);
    for (unsigned i = 0; i < d->tx_capacity; i++) {
        wrong += tx_sends(d, stream_byte(100u + i)) ? 0u : 1u;
    }
    CHECK_EQ(wrong, 0);
    CHECK(tx_goes_idle(d));

    /* With one byte waiting, the same message is one byte too long, and one byte shorter just fits. */
    CHECK(d->write("q", 1));
    CHECK(!d->write(buf, (uint8_t) d->tx_capacity));
    CHECK(d->write(buf, (uint8_t) (d->tx_capacity - 1u)));
    CHECK(!d->write("x", 1));
    CHECK_EQ(dropped_since(d, dropped0), 3);
    CHECK(tx_sends(d, 'q'));
    wrong = 0;
    for (unsigned i = 0; i + 1u < d->tx_capacity; i++) {
        wrong += tx_sends(d, stream_byte(100u + i)) ? 0u : 1u;
    }
    CHECK_EQ(wrong, 0);
    CHECK(tx_goes_idle(d));
}

/*
 * Push several thousand bytes through the ring in uneven pieces (about 4400
 * for the bridge and 4500 for the debug UART, against rings of 128 and 256),
 * so the indices wrap many times and at many fill levels. Messages go in a
 * little faster than bytes come out, so the ring spends most of the run
 * nearly full, which is where a mistake in the free space arithmetic shows.
 *
 * Each round first offers a message one byte longer than the free space,
 * which must be refused, and then one that fits (often exactly), which must
 * be accepted. The bytes that come out must be the accepted ones, in order.
 * Failures are counted and checked once at the end to keep the output short.
 */
static void
test_tx_accounting_across_wrap(const dut_t *d) {
    static char probe[255];
    char msg[45];
    unsigned queued = 0; /* what the ring should hold */
    unsigned sent = 0;   /* pattern bytes queued so far */
    unsigned taken = 0;  /* pattern bytes seen at TXDATAL so far */
    unsigned probes = 0;
    unsigned wrong_accept = 0;
    unsigned wrong_refuse = 0;
    unsigned wrong_order = 0;
    unsigned wrong_free = 0;

    d->fresh();
    uint16_t dropped0 = d->tx_dropped();
    memset(probe, '!', sizeof probe);

    for (unsigned round = 0; round < 300u; round++) {
        unsigned space = d->tx_capacity - queued;

        /* The length is a uint8_t, so "one more than 255 free" cannot be asked for. */
        if (space < 255u) {
            wrong_accept += d->write(probe, (uint8_t) (space + 1u)) ? 1u : 0u;
            probes++;
        }

        unsigned len = 1u + (round * 7u) % 45u;
        if (len > space) {
            len = space;
        }
        if (len > 0u) {
            for (unsigned i = 0; i < len; i++) {
                msg[i] = (char) stream_byte(sent + i);
            }
            wrong_refuse += d->write(msg, (uint8_t) len) ? 0u : 1u;
            sent += len;
            queued += len;
        }

        unsigned n = (round * 5u) % 31u;
        if (n > queued) {
            n = queued;
        }
        for (unsigned i = 0; i < n; i++) {
            wrong_order += tx_sends(d, stream_byte(taken)) ? 0u : 1u;
            taken++;
        }
        queued -= n;

        if (d->tx_free != NULL) {
            wrong_free += (d->tx_free() == d->tx_capacity - queued) ? 0u : 1u;
        }
    }
    while (taken < sent) {
        wrong_order += tx_sends(d, stream_byte(taken)) ? 0u : 1u;
        taken++;
    }

    CHECK_EQ(wrong_accept, 0);
    CHECK_EQ(wrong_refuse, 0);
    CHECK_EQ(wrong_order, 0);
    CHECK_EQ(wrong_free, 0);
    CHECK(tx_goes_idle(d));
    /* Every refused probe is one dropped message, and nothing else was dropped. */
    CHECK_EQ(dropped_since(d, dropped0), probes);
}

/* ---- Receive, both drivers -------------------------------------------------------- */

static void
test_rx_order_and_no_data(const dut_t *d) {
    d->fresh();
    uint16_t errors0 = d->rx_errors();

    CHECK_EQ(d->read(), -1);
    CHECK_EQ(d->read(), -1);

    rx_text(d, "@T\n");
    /* 0x00 is data, not "empty", and 0xFF must come back as 255, not as -1. */
    rx_byte(d, 0x00, RX_OK);
    rx_byte(d, 0x80, RX_OK);
    rx_byte(d, 0xFF, RX_OK);
    CHECK_EQ(d->read(), '@');
    CHECK_EQ(d->read(), 'T');
    CHECK_EQ(d->read(), '\n');
    CHECK_EQ(d->read(), 0);
    CHECK_EQ(d->read(), 128);
    CHECK_EQ(d->read(), 255);
    CHECK_EQ(d->read(), -1);

    /* Bytes arriving between reads, as they do on the robot. */
    rx_text(d, "a");
    CHECK_EQ(d->read(), 'a');
    CHECK_EQ(d->read(), -1);
    rx_text(d, "bc");
    CHECK_EQ(d->read(), 'b');
    rx_text(d, "d");
    CHECK(rx_gives(d, "cd"));
    CHECK_EQ(d->read(), -1);

    CHECK_EQ(rx_errors_since(d, errors0), 0);
}

/*
 * The ring holds its size minus one. Filling it to exactly that, six times
 * over, is not an overflow, and the indices wrap at a different place each
 * time (6 * 63 = 378 bytes through a 64 byte ring, 6 * 127 = 762 through a
 * 128 byte one).
 */
static void
test_rx_holds_capacity_across_wrap(const dut_t *d) {
    unsigned wrong = 0;
    unsigned k_in = 0;
    unsigned k_out = 0;

    d->fresh();
    uint16_t errors0 = d->rx_errors();

    for (unsigned round = 0; round < 6u; round++) {
        for (unsigned i = 0; i < d->rx_capacity; i++) {
            rx_byte(d, stream_byte(k_in++), RX_OK);
        }
        for (unsigned i = 0; i < d->rx_capacity; i++) {
            wrong += (d->read() == (int16_t) stream_byte(k_out++)) ? 0u : 1u;
        }
        wrong += (d->read() == -1) ? 0u : 1u;
    }
    CHECK_EQ(wrong, 0);
    CHECK_EQ(rx_errors_since(d, errors0), 0);
}

/* Reading masks interrupts briefly. Every way out must restore the interrupt bit as it was. */
static void
test_rx_keeps_interrupt_state(const dut_t *d) {
    d->fresh();

    /* Nothing to read. */
    SREG = 0x80;
    CHECK_EQ(d->read(), -1);
    CHECK_EQ(SREG, 0x80);
    SREG = 0x00;
    CHECK_EQ(d->read(), -1);
    CHECK_EQ(SREG, 0x00);

    /* A byte to read. */
    rx_text(d, "kk");
    SREG = 0x80;
    CHECK_EQ(d->read(), 'k');
    CHECK_EQ(SREG, 0x80);
    SREG = 0x00;
    CHECK_EQ(d->read(), 'k');
    CHECK_EQ(SREG, 0x00);

    /* A fault to report. */
    rx_byte(d, 'x', RX_FERR);
    SREG = 0x80;
    CHECK_EQ(d->read(), -2);
    CHECK_EQ(SREG, 0x80);
    rx_byte(d, 'x', RX_FERR);
    SREG = 0x00;
    CHECK_EQ(d->read(), -2);
    CHECK_EQ(SREG, 0x00);

    /* Reading the 16 bit error counter. */
    SREG = 0x80;
    (void) d->rx_errors();
    CHECK_EQ(SREG, 0x80);
    SREG = 0x00;
    (void) d->rx_errors();
    CHECK_EQ(SREG, 0x00);
    SREG = 0x80;
}

/* ---- Debug UART only ---------------------------------------------------------------- */

/* The boot banner path. Only with text that fits: nothing empties the ring here, so a longer one would wait forever. */
static void
test_dbg_write_blocking(void) {
    dbg_fresh();
    uint16_t dropped0 = uart_tx_dropped();

    uart_write_blocking("boot\n");
    CHECK_EQ(USART3.CTRLA, CTRLA_RX_AND_TX);
    CHECK_EQ(uart_tx_free(), 250); /* 255 - 5: the terminating zero is not queued */
    CHECK(tx_sends(&dbg, 'b'));
    CHECK(tx_sends(&dbg, 'o'));
    CHECK(tx_sends(&dbg, 'o'));
    CHECK(tx_sends(&dbg, 't'));
    CHECK(tx_sends(&dbg, '\n'));
    CHECK(tx_goes_idle(&dbg));

    /* It shares the ring with uart_write(), so the two keep their order. */
    CHECK(uart_write("1", 1));
    uart_write_blocking("23");
    CHECK(uart_write("4", 1));
    CHECK(tx_sends(&dbg, '1'));
    CHECK(tx_sends(&dbg, '2'));
    CHECK(tx_sends(&dbg, '3'));
    CHECK(tx_sends(&dbg, '4'));
    CHECK(tx_goes_idle(&dbg));
    CHECK_EQ(dropped_since(&dbg, dropped0), 0);
}

/*
 * A 64th unread byte does not fit. uart.h: the read returns -2 once, and the
 * driver throws away the damaged line through the next newline. commands.c
 * locks the motors on that -2, so it must not be missed and must not repeat.
 */
static void
test_dbg_rx_full_ring(void) {
    dbg_fresh();
    uint16_t errors0 = uart_rx_overruns();

    for (unsigned i = 0; i < 63u; i++) {
        rx_byte(&dbg, 'a', RX_OK);
    }
    CHECK_EQ(rx_errors_since(&dbg, errors0), 0);
    rx_byte(&dbg, 'X', RX_OK);
    CHECK_EQ(rx_errors_since(&dbg, errors0), 1);
    rx_text(&dbg, "rest of the long line");

    CHECK_EQ(uart_read(), -2);
    /* The 63 bytes that were waiting belong to the damaged line and are gone, and so is its tail. */
    CHECK_EQ(uart_read(), -1);
    CHECK_EQ(uart_read(), -1);

    /* Still inside the damaged line until its newline arrives. The newline itself is not delivered. */
    rx_text(&dbg, "more");
    CHECK_EQ(uart_read(), -1);
    rx_text(&dbg, "\n");
    CHECK_EQ(uart_read(), -1);

    /* The next line is received normally. */
    rx_text(&dbg, "c\n");
    CHECK(rx_gives(&dbg, "c\n"));
    CHECK_EQ(uart_read(), -1);
    /* One overflow is one count, however many bytes were thrown away after it. */
    CHECK_EQ(rx_errors_since(&dbg, errors0), 1);
}

static void
test_dbg_rx_error_flags(void) {
    static const uint8_t flags[2] = {RX_FERR, RX_BUFOVF};

    for (unsigned i = 0; i < 2u; i++) {
        dbg_fresh();
        uint16_t errors0 = uart_rx_overruns();

        /* "ab" arrives clean, the third byte of the line is damaged, then the line ends and a good one follows. */
        rx_text(&dbg, "ab");
        rx_byte(&dbg, 'c', flags[i]);
        CHECK_EQ(rx_errors_since(&dbg, errors0), 1);
        rx_text(&dbg, "d\n");
        rx_text(&dbg, "ok\n");

        /*
         * The fault comes first, even though good bytes are already waiting
         * behind it. Nothing of the damaged line is delivered, neither the
         * part before the bad byte nor the part after it.
         */
        CHECK_EQ(uart_read(), -2);
        CHECK(rx_gives(&dbg, "ok\n"));
        CHECK_EQ(uart_read(), -1);
        CHECK_EQ(rx_errors_since(&dbg, errors0), 1);
    }

    /* The part of a line that the main loop already read does not stop the rest from being discarded. */
    dbg_fresh();
    rx_text(&dbg, "ab");
    CHECK_EQ(uart_read(), 'a');
    rx_byte(&dbg, 'c', RX_FERR);
    CHECK_EQ(uart_read(), -2);
    CHECK_EQ(uart_read(), -1);

    /*
     * A terminal that ends lines with CR only must be able to recover too
     * (console.c accepts CR as a line ending).
     */
    dbg_fresh();
    rx_byte(&dbg, 'z', RX_FERR);
    rx_text(&dbg, "junk\rgo\r");
    CHECK_EQ(uart_read(), -2);
    CHECK(rx_gives(&dbg, "go\r"));
    CHECK_EQ(uart_read(), -1);

    /* Two damaged bytes before the main loop looks: both are counted, and the line is still discarded. */
    dbg_fresh();
    uint16_t errors0 = uart_rx_overruns();
    rx_byte(&dbg, 'p', RX_FERR);
    rx_text(&dbg, "q");
    rx_byte(&dbg, 'r', RX_BUFOVF);
    rx_text(&dbg, "s\n");
    CHECK_EQ(rx_errors_since(&dbg, errors0), 2);
    CHECK_EQ(uart_read(), -2);
    CHECK_EQ(uart_read(), -1);
}

/* ---- Bridge UART only ----------------------------------------------------------------- */

/*
 * A 128th unread byte does not fit. bridge_uart.h: the read returns -2, the
 * pending bytes are discarded, and it is the packet parser that waits for
 * the next '@'. So unlike the debug UART the driver itself receives again
 * right after the -2, without waiting for a newline.
 */
static void
test_bridge_rx_full_ring(void) {
    bridge_fresh();

    for (unsigned i = 0; i < 127u; i++) {
        rx_byte(&bridge, 'a', RX_OK);
    }
    CHECK_EQ(bridge_uart_rx_errors(), 0);
    rx_byte(&bridge, 'X', RX_OK);
    CHECK_EQ(bridge_uart_rx_errors(), 1);

    CHECK_EQ(bridge_uart_read(), -2);
    /* The 127 waiting bytes are part of a stream with a hole in it. They are dropped. */
    CHECK_EQ(bridge_uart_read(), -1);
    CHECK_EQ(bridge_uart_read(), -1);

    rx_text(&bridge, "@T");
    CHECK(rx_gives(&bridge, "@T"));
    CHECK_EQ(bridge_uart_read(), -1);
    CHECK_EQ(bridge_uart_rx_errors(), 1);

    /* The ring is really empty again: it takes another 127 bytes without a new error. */
    for (unsigned i = 0; i < 127u; i++) {
        rx_byte(&bridge, 'b', RX_OK);
    }
    CHECK_EQ(bridge_uart_rx_errors(), 1);
    CHECK_EQ(bridge_uart_read(), 'b');
}

static void
test_bridge_rx_error_flags(void) {
    static const uint8_t flags[2] = {RX_FERR, RX_BUFOVF};

    for (unsigned i = 0; i < 2u; i++) {
        bridge_fresh();

        /* "ab" is waiting, the next byte is damaged, and "cd" arrives before the main loop has seen the fault. */
        rx_text(&bridge, "ab");
        rx_byte(&bridge, 'c', flags[i]);
        rx_text(&bridge, "cd");
        CHECK_EQ(bridge_uart_rx_errors(), 1);

        /* -2 first, and then nothing: the bytes from both sides of the damaged one are dropped. */
        CHECK_EQ(bridge_uart_read(), -2);
        CHECK_EQ(bridge_uart_read(), -1);
        CHECK_EQ(bridge_uart_read(), -1);

        /* A new frame after the -2 is received from its first byte. */
        rx_text(&bridge, "@1\n");
        CHECK(rx_gives(&bridge, "@1\n"));
        CHECK_EQ(bridge_uart_read(), -1);
        CHECK_EQ(bridge_uart_rx_errors(), 1);
    }

    /* Each fault is reported, not only the first one. */
    bridge_fresh();
    rx_byte(&bridge, 'x', RX_FERR);
    CHECK_EQ(bridge_uart_read(), -2);
    rx_byte(&bridge, 'y', RX_BUFOVF);
    CHECK_EQ(bridge_uart_read(), -2);
    CHECK_EQ(bridge_uart_read(), -1);
    CHECK_EQ(bridge_uart_rx_errors(), 2);
}

/* bridge_uart_init() promises a clean driver, which the other bridge tests rely on. */
static void
test_bridge_init_clears_state(void) {
    char buf[127];

    bridge_fresh();
    memset(buf, 'u', sizeof buf);

    /* Leave something behind everywhere: queued output, a dropped message, unread input and a fault. */
    CHECK(bridge_uart_write(buf, 100));
    CHECK(!bridge_uart_write(buf, 100));
    rx_text(&bridge, "old");
    rx_byte(&bridge, 'x', RX_FERR);
    CHECK_EQ(bridge_uart_tx_dropped(), 1);
    CHECK_EQ(bridge_uart_rx_errors(), 1);

    bridge_uart_init();
    CHECK_EQ(bridge_uart_tx_dropped(), 0);
    CHECK_EQ(bridge_uart_rx_errors(), 0);
    CHECK_EQ(bridge_uart_read(), -1); /* neither the old fault nor the old bytes */
    CHECK_EQ(USART1.CTRLA, CTRLA_RX_ONLY);
    /* The whole transmit ring is free again and holds nothing of the old message. */
    CHECK(bridge_uart_write(buf, 127));
    CHECK(tx_sends(&bridge, 'u'));

    /* An empty ring still refuses anything above 127 bytes, up to the largest length the call can express. */
    bridge_fresh();
    CHECK(!bridge_uart_write(buf, 128));
    CHECK(!bridge_uart_write(buf, 255));
    CHECK_EQ(bridge_uart_tx_dropped(), 2);
    CHECK(tx_goes_idle(&bridge));
}

/* ---- Main ----------------------------------------------------------------------------- */

static void
run_shared_tests(const dut_t *d) {
    int failures_before = test_failures;

    test_tx_order_and_interrupt_enable(d);
    test_tx_keeps_interrupt_state(d);
    test_tx_drops_whole_message(d);
    test_tx_largest_message(d);
    test_tx_accounting_across_wrap(d);
    test_rx_order_and_no_data(d);
    test_rx_holds_capacity_across_wrap(d);
    test_rx_keeps_interrupt_state(d);

    /* The shared tests run twice from the same lines, so say which driver the failures belong to. */
    if (test_failures != failures_before) {
        printf("  the %d failure(s) just above are for %s\n", test_failures - failures_before, d->name);
    }
}

int
main(void) {
    test_dbg_init_registers();
    test_bridge_init_registers();

    run_shared_tests(&dbg);
    run_shared_tests(&bridge);

    test_dbg_write_blocking();
    test_dbg_rx_full_ring();
    test_dbg_rx_error_flags();

    test_bridge_rx_full_ring();
    test_bridge_rx_error_flags();
    test_bridge_init_clears_state();

    return test_result("test_drv_uart");
}
