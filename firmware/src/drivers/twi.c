#include "twi.h"

#include <avr/io.h>

#include "config.h"

/*
 * 300 kHz, not the nominal 400 kHz of Fast mode. At 24 MHz the baud formula
 * for 400 kHz gives an SCL low time just under the 1.3 us that Fast mode and
 * the IMU require. 300 kHz keeps a margin and is still plenty for 104 Hz.
 */
#define TWI_BAUD_HZ    300000ul
#define TWI_TIMEOUT_MS 10ul

typedef enum { BUS_WAIT, SEND_REGISTER, SEND_DATA, FINISH_WRITE, READ_DATA } bus_phase_t;

static twi_result_t result;
static bus_phase_t phase;
static uint8_t slave;
static uint8_t reg_address;
static uint8_t write_value;
static uint8_t read_count;
static uint8_t received;
static uint8_t data[6];
static uint32_t started_ms;

void
twi_init(void) {
    TWI0.MCTRLA = 0;
    TWI0.CTRLA = 0; /* Fast mode, not Fast-mode Plus; dual mode disabled */
    TWI0.DUALCTRL = 0;
    PORTMUX.TWIROUTEA = (uint8_t) (PORTMUX.TWIROUTEA & (uint8_t) ~PORTMUX_TWI0_gm);
    PORTA.DIRCLR = PIN2_bm | PIN3_bm;
    /* The bus needs external pull-ups to 3.3 V. The internal ones are too weak for Fast mode. */
    PORTA.PIN2CTRL = PORT_PULLUPEN_bm;
    PORTA.PIN3CTRL = PORT_PULLUPEN_bm;
    TWI0.MBAUD = (uint8_t) (F_CPU_HZ / (2ul * TWI_BAUD_HZ) - 5ul);
    TWI0.MCTRLA = TWI_ENABLE_bm;
    TWI0.MSTATUS = TWI_BUSSTATE_IDLE_gc;
    result = TWI_IDLE;
}

static bool
begin(uint8_t address, uint8_t reg, uint8_t count, uint8_t value, uint32_t now_ms) {
    if (result == TWI_ACTIVE || address > 0x7fu || count > sizeof(data)) {
        return false;
    }
    slave = address;
    reg_address = reg;
    write_value = value;
    read_count = count;
    received = 0;
    started_ms = now_ms;
    phase = BUS_WAIT;
    result = TWI_ACTIVE;
    return true;
}

bool
twi_read_register(uint8_t address, uint8_t reg, uint8_t count, uint32_t now_ms) {
    return count != 0u && begin(address, reg, count, 0u, now_ms);
}

bool
twi_write_register(uint8_t address, uint8_t reg, uint8_t value, uint32_t now_ms) {
    return begin(address, reg, 0u, value, now_ms);
}

static void
fail(void) {
    if ((TWI0.MSTATUS & TWI_BUSSTATE_gm) == TWI_BUSSTATE_OWNER_gc) {
        TWI0.MCTRLB = TWI_MCMD_STOP_gc;
    }
    /* Release the controller after NACK, arbitration loss, or a stuck bus.
     * A physically held-low bus remains a fault; never wait for recovery.
     */
    TWI0.MCTRLA = 0;
    TWI0.MCTRLA = TWI_ENABLE_bm;
    TWI0.MSTATUS = TWI_BUSSTATE_IDLE_gc;
    result = TWI_FAILED;
}

void
twi_task(uint32_t now_ms) {
    if (result != TWI_ACTIVE) {
        return;
    }
    uint8_t status = TWI0.MSTATUS;
    if (status & (TWI_BUSERR_bm | TWI_ARBLOST_bm)) {
        fail();
        return;
    }

    /*
     * First try to move the transfer forward, and restart the timeout each
     * time that works. The timeout is checked only when nothing could be
     * done in this call. That way a main loop that was busy elsewhere for
     * a while is not mistaken for a dead bus.
     */
    if (phase == BUS_WAIT) {
        if ((status & TWI_BUSSTATE_gm) == TWI_BUSSTATE_IDLE_gc) {
            TWI0.MADDR = (uint8_t) (slave << 1);
            phase = SEND_REGISTER;
            started_ms = now_ms;
            return;
        }
    } else if (status & TWI_WIF_bm) {
        if (status & TWI_RXACK_bm) {
            fail();
            return;
        }
        started_ms = now_ms;
        if (phase == SEND_REGISTER) {
            TWI0.MDATA = reg_address;
            phase = SEND_DATA;
        } else if (phase == SEND_DATA) {
            if (read_count != 0u) {
                TWI0.MADDR = (uint8_t) ((slave << 1) | 1u); /* repeated START */
                phase = READ_DATA;
            } else {
                TWI0.MDATA = write_value;
                phase = FINISH_WRITE;
            }
        } else if (phase == FINISH_WRITE) {
            TWI0.MCTRLB = TWI_MCMD_STOP_gc;
            result = TWI_DONE;
        } else {
            fail();
        }
        return;
    } else if (phase == READ_DATA && (status & TWI_RIF_bm)) {
        started_ms = now_ms;
        data[received++] = TWI0.MDATA;
        if (received == read_count) {
            TWI0.MCTRLB = TWI_ACKACT_NACK_gc | TWI_MCMD_STOP_gc;
            result = TWI_DONE;
        } else {
            TWI0.MCTRLB = TWI_ACKACT_ACK_gc | TWI_MCMD_RECVTRANS_gc;
        }
        return;
    }

    if (now_ms - started_ms >= TWI_TIMEOUT_MS) {
        fail();
    }
}

twi_result_t
twi_result(void) {
    return result;
}

uint8_t
twi_data(uint8_t index) {
    return (index < received) ? data[index] : 0u;
}
