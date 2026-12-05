/* LSM6DSOX on AVR TWI1: SDA PF2, SCL PF3. Raw accel/gyro samples. */
#include <avr/io.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <util/delay.h>

#include <debug_uart/debug_uart.h>

#define IMU_ADDR 0x6A /* SA0 low. Try 0x6B if SA0 is high. */

static bool
twi_wait(uint8_t flag) {
    for (uint16_t n = 0; n < 20000; ++n) {
        if (TWI1.MSTATUS & (TWI_BUSERR_bm | TWI_ARBLOST_bm))
            return false;
        if (TWI1.MSTATUS & flag)
            return true;
    }
    return false;
}

static void
twi_stop(void) {
    TWI1.MCTRLB = TWI_MCMD_STOP_gc;
}

static bool
read_reg(uint8_t reg, uint8_t *value) {
    TWI1.MADDR = (IMU_ADDR << 1);
    if (!twi_wait(TWI_WIF_bm) || (TWI1.MSTATUS & TWI_RXACK_bm))
        goto fail;
    TWI1.MDATA = reg;
    if (!twi_wait(TWI_WIF_bm) || (TWI1.MSTATUS & TWI_RXACK_bm))
        goto fail;
    TWI1.MADDR = (IMU_ADDR << 1) | 1;
    if (!twi_wait(TWI_RIF_bm))
        goto fail;
    *value = TWI1.MDATA;
    TWI1.MCTRLB = TWI_ACKACT_bm | TWI_MCMD_STOP_gc;
    return true;
fail:
    twi_stop();
    return false;
}

static bool
write_reg(uint8_t reg, uint8_t value) {
    TWI1.MADDR = (IMU_ADDR << 1);
    if (!twi_wait(TWI_WIF_bm) || (TWI1.MSTATUS & TWI_RXACK_bm))
        goto fail;
    TWI1.MDATA = reg;
    if (!twi_wait(TWI_WIF_bm) || (TWI1.MSTATUS & TWI_RXACK_bm))
        goto fail;
    TWI1.MDATA = value;
    if (!twi_wait(TWI_WIF_bm) || (TWI1.MSTATUS & TWI_RXACK_bm))
        goto fail;
    twi_stop();
    return true;
fail:
    twi_stop();
    return false;
}

static bool
sample_axis(uint8_t low_reg, int16_t *out) {
    uint8_t low, high;
    if (!read_reg(low_reg, &low) || !read_reg(low_reg + 1, &high))
        return false;
    *out = (int16_t) ((uint16_t) low | ((uint16_t) high << 8));
    return true;
}

int
main(void) {
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0);
    debug_uart_init();
    /* TWI1 default route is PF2 SDA / PF3 SCL. External breakout pullups required. */
    PORTMUX.TWIROUTEA = (PORTMUX.TWIROUTEA & (uint8_t) ~PORTMUX_TWI1_gm) | PORTMUX_TWI1_DEFAULT_gc;
    PORTF.DIRCLR = PIN2_bm | PIN3_bm;
    TWI1.MBAUD = 15; /* approximately 100 kHz at 4 MHz */
    TWI1.MCTRLA = TWI_ENABLE_bm;
    TWI1.MSTATUS = TWI_BUSSTATE_IDLE_gc;
    printf("IMU test: LSM6DSOX TWI1 PF2/PF3, address 0x%02X\n", IMU_ADDR);
    uint8_t id;
    if (!read_reg(0x0F, &id)) {
        printf("WHO_AM_I read failed; check power, pullups, wiring, address\n");
    } else {
        printf("WHO_AM_I=0x%02X (expected 0x6C)\n", id);
    }
    if (!write_reg(0x12, 0x44) || /* BDU=1, IF_INC=1 */
        !write_reg(0x10, 0x40) || /* accel 104 Hz, +/-2 g */
        !write_reg(0x11, 0x40)) { /* gyro 104 Hz, +/-250 dps */
        printf("IMU configuration failed\n");
    }
    for (;;) {
        int16_t gx, gy, gz, ax, ay, az;
        if (sample_axis(0x22, &gx) && sample_axis(0x24, &gy) && sample_axis(0x26, &gz) && sample_axis(0x28, &ax) && sample_axis(0x2A, &ay) && sample_axis(0x2C, &az)) {
            printf("gyro raw %d %d %d | accel raw %d %d %d\n", gx, gy, gz, ax, ay, az);
        } else {
            printf("IMU read failed\n");
        }
        _delay_ms(250);
    }
}
