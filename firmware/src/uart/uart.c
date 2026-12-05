/* USART2 link to the ESP on PF4 (TX) and PF5 (RX), including the pose telemetry packet. */
#include <processor/processor.h>

#include <avr/io.h>
#include <math.h>
#include <string.h>

#include <uart/uart.h>

void
initialise_UART(void) {
    PORTF.DIRCLR = UART_RX_PIN;
    PORTF.DIRSET = UART_TX_PIN;
    PORTMUX.USARTROUTEA = (PORTMUX.USARTROUTEA & (uint8_t) ~PORTMUX_USART2_gm) | PORTMUX_USART2_ALT1_gc;   // ALT1 routes TX to PF4 and RX to PF5.

    // Baud rate (normal asynchronous mode)
    uint32_t SAMPLING_RATE = (UART_BAUD * 16);   // RX samples 16 times for each bit
    double TICKS_PER_SAMPLE = (double) F_CPU / SAMPLING_RATE;
    USART2.BAUD = (uint16_t) round(TICKS_PER_SAMPLE * 64);   // hardware stores (ticks * 2**6)

    // Asynchronous, no parity, 1 stop bit, 8 data bits
    USART2.CTRLC = USART_CMODE_ASYNCHRONOUS_gc | USART_PMODE_DISABLED_gc | USART_SBMODE_1BIT_gc | USART_CHSIZE_8BIT_gc;

    USART2.CTRLB = USART_RXEN_bm | USART_TXEN_bm;
}

static void
uart_send_byte(uint8_t value, uint8_t *checksum) {
    while (!(USART2.STATUS & USART_DREIF_bm)) {
    }
    USART2.TXDATAL = value;
    *checksum ^= value;
}

static void
uart_send_float(float value, uint8_t *checksum) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    for (uint8_t byte = 0; byte < 4; byte++) {
        uart_send_byte((uint8_t) (bits >> (8 * byte)), checksum);
    }
}

void
uart_publish_pose(const RobotState *state, uint16_t sequence, const PathPoint *goal, uint16_t goal_index) {
    /* Version 2 includes the active waypoint. The sync is not checksummed. */
    static const uint8_t sync[] = {0xD6, 0x6D, 0x54, 0x02};
    uint8_t checksum = 0;
    for (uint8_t i = 0; i < sizeof(sync); i++) {
        while (!(USART2.STATUS & USART_DREIF_bm)) {
        }
        USART2.TXDATAL = sync[i];
    }
    uart_send_byte((uint8_t) sequence, &checksum);
    uart_send_byte((uint8_t) (sequence >> 8), &checksum);
    uart_send_float(state->location.x_cm, &checksum);
    uart_send_float(state->location.y_cm, &checksum);
    uart_send_float(state->heading_rad, &checksum);
    uint16_t published_index = goal == NULL ? UINT16_MAX : goal_index;
    uart_send_byte((uint8_t) published_index, &checksum);
    uart_send_byte((uint8_t) (published_index >> 8), &checksum);
    uart_send_float(goal == NULL ? 0.0f : goal->xCm, &checksum);
    uart_send_float(goal == NULL ? 0.0f : goal->yCm, &checksum);
    uart_send_float(goal == NULL ? 0.0f : goal->headingRad, &checksum);
    uart_send_byte((uint8_t) state->currentOp, &checksum);
    uart_send_byte(checksum, &checksum);
}

uint8_t
uart_receive(void) {
    // Wait until a byte has arrived
    while (!(USART2.STATUS & USART_RXCIF_bm)) {
    }

    // Read the received byte
    return USART2.RXDATAL;
}
