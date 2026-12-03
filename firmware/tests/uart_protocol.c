/* ESP -> AVR waypoint packet diagnostic. Output is on Nano USB CDC. */
#include <avr/io.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <util/delay.h>
#include <debug_uart/debug_uart.h>
#include <uart/uart.h>

_Static_assert(sizeof(float) == 4, "Protocol requires IEEE-754 float32");

/* This diagnostic only sends two 13-byte points. Keep the receive path free
 * of console output until the entire packet is in RAM: at 115200 baud, a
 * printf can overrun the AVR USART's small hardware receive buffer. */
#define DIAGNOSTIC_POINTS 2
#define POINT_BYTES 13
static uint8_t points[DIAGNOSTIC_POINTS][POINT_BYTES];
static uint8_t receive_error;
static const uint8_t route_sync[] = {0xA5, 0x5A, 0xC3, 0x3C};

static bool get_byte(uint8_t *value) {
    for (uint32_t ticks = 0; ticks < 100000; ++ticks) {
        if (USART2.STATUS & USART_RXCIF_bm) {
            uint8_t status = USART2.RXDATAH;
            *value = USART2.RXDATAL;
            if (status & (USART_FERR_bm | USART_PERR_bm | USART_BUFOVF_bm)) {
                receive_error = status;
                return false;
            }
            return true;
        }
        _delay_us(10);
    }
    return false;
}

static uint32_t float_bits(const uint8_t *bytes) {
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
}

static void wait_for_route_sync(void) {
    uint8_t matched = 0;
    while (matched < sizeof(route_sync)) {
        uint8_t byte;
        if (!get_byte(&byte)) {
            matched = 0;
            continue;
        }
        if (byte == route_sync[matched]) {
            matched++;
        } else {
            matched = byte == route_sync[0] ? 1 : 0;
        }
    }
}

int main(void) {
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0); /* 4 MHz */
    debug_uart_init();
    initialise_UART();
    printf("UART protocol test: ESP TX -> AVR PF5, 115200 8N1\n");
    for (;;) {
        receive_error = 0;
        wait_for_route_sync();
        uint8_t lo, hi;
        if (!get_byte(&lo)) continue;
        if (!get_byte(&hi)) {
            printf("Timeout/error after length byte (status 0x%02X)\n", receive_error);
            continue;
        }
        uint16_t count = (uint16_t)lo | ((uint16_t)hi << 8);
        if (count != DIAGNOSTIC_POINTS) {
            printf("Unexpected packet count=%u; reset AVR before retry\n", count);
            continue;
        }
        bool complete = true;
        for (uint16_t i = 0; i < count; ++i) {
            for (uint8_t j = 0; j < POINT_BYTES; ++j) {
                if (!get_byte(&points[i][j])) {
                    printf("Timeout/error at point %u byte %u (status 0x%02X); discard packet\n",
                           i + 1, j + 1, receive_error);
                    complete = false;
                    break;
                }
            }
            if (!complete) break;
        }
        if (!complete) continue;

        printf("Packet count=%u\n", count);
        for (uint16_t i = 0; i < count; ++i) {
            uint32_t x = float_bits(&points[i][0]);
            uint32_t y = float_bits(&points[i][4]);
            uint32_t heading = float_bits(&points[i][8]);
            uint8_t type = points[i][12];
            /* AVR libc's default printf has no float formatter. Print the
             * exact received IEEE-754 words to verify byte order too. */
            printf("%u: x=0x%08lX y=0x%08lX heading=0x%08lX type=%u\n",
                   i + 1, (unsigned long)x, (unsigned long)y,
                   (unsigned long)heading, type);
            if (type > 2) printf("Invalid type at point %u\n", i + 1);
        }
        printf("Packet complete: %u points\n", count);
    }
}
