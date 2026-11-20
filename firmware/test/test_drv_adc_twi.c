/*
 * test_drv_adc_twi.c - laptop tests for three drivers, run against the fake
 * registers in test/fake_avr:
 *
 *   adc.c    the 1 ms scan of PD0 to PD7: the four cliff sensors, the FSR
 *            (its divider and OP1's output), the IR sensor and the 5 V rail;
 *            the brake it applies from inside the ADC interrupt (SRS-07);
 *            and the averages of PD4 to PD7 that it hands the main loop
 *   opamp.c  OP1 set up as the unity-gain buffer for the FSR
 *   twi.c    the polled I2C host that the IMU driver uses
 *
 * For the ADC the test plays the hardware: it calls adc_tick_isr() as the
 * 1 ms timer would, puts a reading in ADC0.RES and calls the result
 * interrupt. For I2C it plays the bus: it sets TWI0.MSTATUS to what the chip
 * would report, calls twi_task() and looks at what the driver wrote to MADDR,
 * MDATA and MCTRLB.
 *
 * The fake registers do not clear flags or start conversions on their own, so
 * this only shows how the drivers react to the values put in. Timing on the
 * real chip (the 5 ms of SRS-07, the length of a scan) and the analog
 * behavior of the op amp still have to be measured on the board.
 */
#include <avr/io.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "adc.h"
#include "cliff.h"
#include "config.h"
#include "motor.h"
#include "opamp.h"
#include "test.h"
#include "tick.h"
#include "twi.h"

void TCB0_INT_vect(void);
void ADC0_RESRDY_vect(void);

/* ---- ADC helpers ------------------------------------------------------------------ */

/* PC2, PC3, PC6 and PC7 high: IN1 = IN2 = 1 on both halves of the TB6612, its short brake. */
#define BRAKE_PINS 0xccu

/*
 * The default thresholds are meant to be re-measured on the mat, so the tests
 * that run with the defaults take them from config.h. The comparison itself
 * is pinned with literal numbers in test_adc_new_thresholds_are_used().
 */
#define AT_TRIP     CLIFF_TRIP_RAW
#define BELOW_TRIP  (CLIFF_TRIP_RAW - 1u)
#define AT_CLEAR    CLIFF_CLEAR_RAW
#define ABOVE_CLEAR (CLIFF_CLEAR_RAW + 1u)

/* One conversion result arriving, as the ADC interrupt sees it. */
static void
adc_result(uint16_t raw) {
    ADC0.RES = raw;
    ADC0_RESRDY_vect();
}

/* One healthy millisecond: the tick starts a scan and all eight results arrive, in channel order. */
static void
adc_scan_all(const uint16_t v[ADC_SCAN_CHANNELS]) {
    adc_tick_isr();
    for (uint8_t ch = 0; ch < ADC_SCAN_CHANNELS; ch++) {
        adc_result(v[ch]);
    }
}

/* A scan with the four cliff readings and the FSR pin given. The FSR buffer, the IR sensor and the rail read 0. */
static void
adc_scan(uint16_t s0, uint16_t s1, uint16_t s2, uint16_t s3, uint16_t fsr) {
    const uint16_t v[ADC_SCAN_CHANNELS] = {s0, s1, s2, s3, fsr, 0, 0, 0};
    adc_scan_all(v);
}

/* A scan with every cliff sensor on the surface and the four measured inputs given. */
static void
adc_scan_analog(uint16_t fsr_pin, uint16_t fsr_buf, uint16_t ir, uint16_t rail) {
    const uint16_t v[ADC_SCAN_CHANNELS] = {AT_CLEAR, AT_CLEAR, AT_CLEAR, AT_CLEAR, fsr_pin, fsr_buf, ir, rail};
    adc_scan_all(v);
}

/* A scan where every cliff sensor is on the surface except one. */
static void
adc_scan_one(uint8_t sensor, uint16_t raw) {
    uint16_t v[CLIFF_COUNT] = {AT_CLEAR, AT_CLEAR, AT_CLEAR, AT_CLEAR};

    v[sensor] = raw;
    adc_scan(v[0], v[1], v[2], v[3], 0);
}

/*
 * Forget an earlier brake so the next one can be seen. motor_unlock() itself
 * writes the brake pattern to OUTSET, so that register is zeroed afterwards:
 * a nonzero value later on was written by the code under test.
 */
static void
adc_rearm(void) {
    motor_unlock();
    PORTC.OUTSET = 0;
}

/*
 * The state right after a successful "c" command: all four sensors read and
 * on the surface, no latched history, motors unlocked. One scan has completed.
 */
static void
adc_start_unlocked(void) {
    fake_avr_reset();
    motor_init();
    adc_init();
    adc_scan(AT_CLEAR, AT_CLEAR, AT_CLEAR, AT_CLEAR, 0);
    adc_clear_latch();
    adc_rearm();
}

/* ---- ADC: setup ------------------------------------------------------------------- */

static void
test_adc_init_registers(void) {
    fake_avr_reset();
    /* Garbage in the registers that must end up zero, so those checks can fail. */
    ADC0.CTRLB = 0xff;
    ADC0.MUXPOS = 0x1f;
    /* And a pull-up with the digital buffer on, on every analog pin, which adc_init() has to undo. */
    PORTD.PIN4CTRL = PORT_PULLUPEN_bm;
    PORTD.PIN5CTRL = PORT_PULLUPEN_bm;
    PORTD.PIN6CTRL = PORT_PULLUPEN_bm;
    PORTD.PIN7CTRL = PORT_PULLUPEN_bm;
    adc_init();

    /* Enabled, 12 bit (the thresholds are 12-bit counts), no free running: each scan is started by the tick. */
    CHECK_EQ(ADC0.CTRLA, ADC_ENABLE_bm | ADC_RESSEL_12BIT_gc);
    CHECK_EQ(ADC0.CTRLB, ADC_SAMPNUM_NONE_gc);
    /*
     * 24 MHz / 24 = 1 MHz ADC clock. With 15 extra sample cycles a
     * conversion is about 30 us, so all eight fit well inside one 1 ms tick.
     */
    CHECK_EQ(ADC0.CTRLC, ADC_PRESC_DIV24_gc);
    CHECK_EQ(ADC0.CTRLD, ADC_INITDLY_DLY32_gc);
    CHECK_EQ(ADC0.SAMPCTRL, 15);
    CHECK_EQ(ADC0.MUXPOS, ADC_MUXPOS_AIN0_gc);
    /* The thresholds are counts relative to VDD. */
    CHECK_EQ(VREF.ADC0REF, VREF_REFSEL_VDD_gc);
    /* The brake runs in the result interrupt, so it has to be enabled, with any old flag cleared first. */
    CHECK_EQ(ADC0.INTCTRL, ADC_RESRDY_bm);
    CHECK_EQ(ADC0.INTFLAGS, ADC_RESRDY_bm);

    /* PD0 to PD7 are all inputs. PD5 is driven by OP1, so the port must not drive it as well. */
    CHECK_EQ(PORTD.DIRCLR, 0xff);
    CHECK_EQ(PORTD.DIRSET, 0x00);
    /*
     * Cliff inputs: digital buffer off (0x04) and pull-up on (0x08). The
     * pull-up is what makes an unplugged sensor read high, which is an edge.
     */
    CHECK_EQ(PORTD.PIN0CTRL, 0x0c);
    CHECK_EQ(PORTD.PIN1CTRL, 0x0c);
    CHECK_EQ(PORTD.PIN2CTRL, 0x0c);
    CHECK_EQ(PORTD.PIN3CTRL, 0x0c);
    /* The FSR is a resistor divider, so no pull-up there: it would shift the reading. */
    CHECK_EQ(PORTD.PIN4CTRL, 0x04);
    /* The same for OP1's output, the Sharp divider and the rail divider: digital buffer off, no pull-up. */
    CHECK_EQ(PORTD.PIN5CTRL, 0x04);
    CHECK_EQ(PORTD.PIN6CTRL, 0x04);
    CHECK_EQ(PORTD.PIN7CTRL, 0x04);
    CHECK_EQ(PORTD.PIN5CTRL, PORT_ISC_INPUT_DISABLE_gc);

    /* The measured inputs start from nothing: no scan yet, so the averages are the (zero) latest samples. */
    adc_analog_t a = {1, 1, 1, 1, 1};
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 0);
    CHECK_EQ(a.fsr, 0);
    CHECK_EQ(a.fsr_pin, 0);
    CHECK_EQ(a.ir, 0);
    CHECK_EQ(a.rail, 0);
}

static void
test_adc_init_locks_motors(void) {
    fake_avr_reset();
    motor_init();
    CHECK(!motor_locked());
    PORTC.OUTSET = 0;

    adc_init();
    CHECK(motor_locked());
    CHECK_EQ(PORTC.OUTSET, BRAKE_PINS);

    /* Nothing has been read yet, so an unlock must be refused. */
    CHECK(!adc_can_clear());
    adc_snapshot_t snap;
    adc_snapshot(&snap);
    CHECK_EQ(snap.valid_mask, 0x00);
    CHECK_EQ(snap.unsafe_mask, 0x0f);
    CHECK_EQ(snap.frames, 0);
    for (uint8_t i = 0; i < 4; i++) {
        CHECK_EQ(snap.trip[i], CLIFF_TRIP_RAW);
        CHECK_EQ(snap.clear[i], CLIFF_CLEAR_RAW);
    }
}

/* ---- ADC: the scan ---------------------------------------------------------------- */

static void
test_adc_tick_starts_scan_at_channel_0(void) {
    fake_avr_reset();
    motor_init();
    adc_init();
    ADC0.MUXPOS = 3;
    ADC0.COMMAND = 0;

    adc_tick_isr();
    CHECK_EQ(ADC0.MUXPOS, 0);
    CHECK_EQ(ADC0.COMMAND, ADC_STCONV_bm);
}

static void
test_adc_scan_walks_eight_channels(void) {
    /* The input each result selects next: PD0..PD7 are AIN0..AIN7, in pin order. */
    static const uint8_t next_mux[ADC_SCAN_CHANNELS - 1u] = {
        ADC_MUXPOS_AIN1_gc, ADC_MUXPOS_AIN2_gc, ADC_MUXPOS_AIN3_gc, ADC_MUXPOS_AIN4_gc, ADC_MUXPOS_AIN5_gc, ADC_MUXPOS_AIN6_gc, ADC_MUXPOS_AIN7_gc,
    };
    adc_snapshot_t snap;
    adc_analog_t a;

    adc_start_unlocked();
    adc_snapshot(&snap);
    CHECK_EQ(snap.frames, 1); /* the scan done by adc_start_unlocked() */
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 1);

    adc_tick_isr();
    CHECK_EQ(ADC0.MUXPOS, ADC_MUXPOS_AIN0_gc);
    for (uint8_t ch = 0; ch < ADC_SCAN_CHANNELS - 1u; ch++) {
        ADC0.COMMAND = 0;
        ADC0.INTFLAGS = 0;
        adc_result((uint16_t) (100u + ch));
        /* The next input is selected and its conversion started. */
        CHECK_EQ(ADC0.MUXPOS, next_mux[ch]);
        CHECK_EQ(ADC0.MUXPOS, ch + 1);
        CHECK_EQ(ADC0.COMMAND, ADC_STCONV_bm);
        CHECK_EQ(ADC0.INTFLAGS, ADC_RESRDY_bm);
        /* Seven of eight results are not a frame yet, for the cliff logic or for the sums. */
        adc_snapshot(&snap);
        CHECK_EQ(snap.frames, 1);
    }
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 0);

    /* The eighth result ends the scan: no ninth conversion, and the frame counter moves. */
    ADC0.COMMAND = 0;
    adc_result(107);
    CHECK_EQ(ADC0.COMMAND, 0);
    adc_snapshot(&snap);
    CHECK_EQ(snap.frames, 2);

    /* Each result landed in the slot of the pin it was taken from. */
    for (uint8_t ch = 0; ch < ADC_SENSOR_CHANNELS; ch++) {
        CHECK_EQ(snap.raw[ch], 100u + ch);
    }
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 1);
    CHECK_EQ(a.fsr_pin, 104);
    CHECK_EQ(a.ir, 106);
    CHECK_EQ(a.rail, 107);

    /* The next tick starts over at channel 0 right away. */
    adc_tick_isr();
    CHECK_EQ(ADC0.MUXPOS, 0);
    CHECK_EQ(ADC0.COMMAND, ADC_STCONV_bm);
}

static void
test_adc_snapshot_returns_samples(void) {
    adc_snapshot_t snap;

    adc_start_unlocked();
    adc_scan(111, 222, 333, 444, 3999);
    adc_snapshot(&snap);
    /* Each reading lands in the slot of the pin it was taken from. */
    CHECK_EQ(snap.raw[0], 111);
    CHECK_EQ(snap.raw[1], 222);
    CHECK_EQ(snap.raw[2], 333);
    CHECK_EQ(snap.raw[3], 444);
    CHECK_EQ(snap.raw[ADC_FSR_CHANNEL], 3999);
    CHECK_EQ(snap.frames, 2);
    CHECK_EQ(snap.valid_mask, 0x0f);
    CHECK_EQ(snap.unsafe_mask, 0x00);
    CHECK_EQ(snap.latched_mask, 0x00);
    CHECK_EQ(snap.age_ms, 0);

    /* One tick with no result yet: the data is 1 ms old. */
    adc_tick_isr();
    adc_snapshot(&snap);
    CHECK_EQ(snap.age_ms, 1);

    /* The A line keeps its five values: the snapshot's FSR slot is PD4, the divider itself, never OP1's output. */
    adc_start_unlocked();
    adc_scan_analog(1234, 2345, 3456, 3210);
    adc_snapshot(&snap);
    CHECK_EQ(snap.raw[ADC_FSR_CHANNEL], 1234);
    CHECK_EQ(ADC_FSR_CHANNEL, ADC_FSR_RAW_CHANNEL);
    CHECK_EQ(sizeof snap.raw / sizeof snap.raw[0], 5);
}

/* ---- ADC: the cliff brake (SRS-07) -------------------------------------------------- */

static void
test_adc_trip_brakes_inside_interrupt(void) {
    for (uint8_t sensor = 0; sensor < 4; sensor++) {
        adc_start_unlocked();
        adc_tick_isr();
        for (uint8_t ch = 0; ch < ADC_SCAN_CHANNELS; ch++) {
            adc_result(ch == sensor ? AT_TRIP : AT_CLEAR);
            if (ch < sensor) {
                /* Safe readings before the edge do nothing. */
                CHECK(!motor_locked());
                CHECK_EQ(PORTC.OUTSET, 0);
            } else if (ch == sensor) {
                /* The brake is applied by the very interrupt that delivered the reading, not at the end of the frame. */
                CHECK(motor_locked());
                CHECK_EQ(PORTC.OUTSET, BRAKE_PINS);
            }
        }
        adc_snapshot_t snap;
        adc_snapshot(&snap);
        CHECK_EQ(snap.unsafe_mask, 1u << sensor);
        CHECK_EQ(snap.latched_mask, 1u << sensor);
        CHECK(!adc_can_clear());
    }

    /* A floating input reads full scale through the pull-up. That must brake as well. */
    adc_start_unlocked();
    adc_scan_one(2, 4095);
    CHECK(motor_locked());
    CHECK_EQ(PORTC.OUTSET, BRAKE_PINS);
}

static void
test_adc_fsr_never_trips(void) {
    adc_snapshot_t snap;

    /* The FSR reads high whenever the robot pushes a block. That is not an edge. */
    adc_start_unlocked();
    adc_scan(AT_CLEAR, AT_CLEAR, AT_CLEAR, AT_CLEAR, 4095);
    CHECK(!motor_locked());
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK(adc_can_clear());
    adc_snapshot(&snap);
    CHECK_EQ(snap.raw[ADC_FSR_CHANNEL], 4095);
    CHECK_EQ(snap.unsafe_mask, 0x00);
    CHECK_EQ(snap.latched_mask, 0x00);

    /*
     * Neither are the other measured inputs: OP1's output follows the FSR,
     * a block close to the IR sensor reads high, and the rail divider sits
     * near 3100 counts all the time. Full scale and the cliff trip value on
     * all four never brake and never touch the cliff state.
     */
    static const uint16_t high[] = {4095, AT_TRIP};
    for (uint8_t i = 0; i < 2; i++) {
        adc_start_unlocked();
        for (uint8_t k = 0; k < 10; k++) {
            adc_scan_analog(high[i], high[i], high[i], high[i]);
        }
        CHECK(!motor_locked());
        CHECK_EQ(PORTC.OUTSET, 0);
        CHECK(adc_can_clear());
        adc_snapshot(&snap);
        CHECK_EQ(snap.valid_mask, 0x0f);
        CHECK_EQ(snap.unsafe_mask, 0x00);
        CHECK_EQ(snap.latched_mask, 0x00);
    }
}

static void
test_adc_can_clear_needs_every_sensor(void) {
    adc_snapshot_t snap;

    fake_avr_reset();
    motor_init();
    adc_init();
    adc_tick_isr();
    for (uint8_t ch = 0; ch < 3; ch++) {
        adc_result(AT_CLEAR);
        /* Some sensors are still unread, so the robot may be hanging over an edge. */
        CHECK(!adc_can_clear());
        adc_snapshot(&snap);
        CHECK_EQ(snap.valid_mask, (1u << (ch + 1u)) - 1u);
        CHECK_EQ(snap.unsafe_mask, 0x0fu & ~snap.valid_mask);
    }
    adc_result(AT_CLEAR); /* the fourth cliff sensor */
    /*
     * Every cliff sensor is read and safe now, but the readings only count
     * as fresh once the whole scan is in, after the eighth result.
     */
    for (uint8_t ch = CLIFF_COUNT; ch < ADC_SCAN_CHANNELS; ch++) {
        adc_snapshot(&snap);
        CHECK_EQ(snap.valid_mask, 0x0f);
        CHECK_EQ(snap.unsafe_mask, 0x00);
        CHECK(!adc_can_clear());
        adc_result(0);
    }
    CHECK(adc_can_clear());
    /* Safe readings allow an unlock. They never unlock by themselves. */
    CHECK(motor_locked());

    /* One unsafe sensor is enough to refuse, whichever one it is. */
    for (uint8_t sensor = 0; sensor < 4; sensor++) {
        adc_start_unlocked();
        adc_scan_one(sensor, AT_TRIP);
        CHECK(!adc_can_clear());
        adc_scan_one(sensor, AT_CLEAR);
        CHECK(adc_can_clear());
    }
}

static void
test_adc_hysteresis_keeps_previous_answer(void) {
    adc_start_unlocked();

    /* A sensor that was safe stays safe anywhere below the trip value. */
    adc_scan(BELOW_TRIP, BELOW_TRIP, BELOW_TRIP, BELOW_TRIP, 0);
    CHECK(!motor_locked());
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK(adc_can_clear());

    adc_scan_one(1, AT_TRIP);
    CHECK(motor_locked());

    /*
     * A sensor that tripped stays unsafe until it is back at the clear value.
     * While it is unsafe every reading brakes again, even if something had
     * cleared the lock flag in between.
     */
    adc_rearm();
    adc_scan_one(1, BELOW_TRIP);
    CHECK(motor_locked());
    CHECK_EQ(PORTC.OUTSET, BRAKE_PINS);
    CHECK(!adc_can_clear());

    adc_rearm();
    adc_scan_one(1, ABOVE_CLEAR);
    CHECK(motor_locked());
    CHECK(!adc_can_clear());

    adc_rearm();
    adc_scan_one(1, AT_CLEAR);
    CHECK(!motor_locked());
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK(adc_can_clear());
}

/* ---- ADC: stale data and the lost conversion watchdog ------------------------------- */

static void
test_adc_stale_scan_locks(void) {
    adc_snapshot_t snap;

    /*
     * CLIFF_STALE_MS is 3. It has to stay well under the 5 ms of SRS-07,
     * because a dead ADC is only noticed after this long.
     * The ticks below start scans, but no result ever comes back.
     */
    adc_start_unlocked();
    adc_tick_isr();
    adc_tick_isr();
    CHECK(!motor_locked());
    CHECK(adc_can_clear());
    adc_snapshot(&snap);
    CHECK_EQ(snap.latched_mask, 0x00);

    adc_tick_isr(); /* third millisecond without a finished scan */
    CHECK(motor_locked());
    CHECK_EQ(PORTC.OUTSET, BRAKE_PINS);
    CHECK(!adc_can_clear());
    adc_snapshot(&snap);
    CHECK_EQ(snap.latched_mask, 0x80); /* bit 7: the ADC went stale; no cliff bit is set */
    CHECK_EQ(snap.age_ms, 3);

    /* When scans come back the unlock is allowed again, but the lock and the latched reason stay. */
    adc_scan(AT_CLEAR, AT_CLEAR, AT_CLEAR, AT_CLEAR, 0);
    CHECK(adc_can_clear());
    CHECK(motor_locked());
    adc_snapshot(&snap);
    CHECK_EQ(snap.latched_mask, 0x80);
    CHECK_EQ(snap.age_ms, 0);
}

static void
test_adc_lost_conversion_restarts_scan(void) {
    adc_snapshot_t snap;

    adc_start_unlocked();
    adc_tick_isr();
    adc_result(AT_CLEAR);
    adc_result(AT_CLEAR);
    /* The conversion on channel 2 is now running. Pretend its result never arrives. */
    CHECK_EQ(ADC0.MUXPOS, 2);
    ADC0.COMMAND = 0;

    /*
     * A tick must leave a running scan alone. Moving MUXPOS in the middle
     * would file the next reading under the wrong sensor.
     */
    adc_tick_isr();
    CHECK_EQ(ADC0.MUXPOS, 2);
    CHECK_EQ(ADC0.COMMAND, 0);
    adc_tick_isr();
    CHECK_EQ(ADC0.MUXPOS, 2);
    CHECK_EQ(ADC0.COMMAND, 0);
    /* The data is stale by now, so the motors are already locked when the scan is given up. */
    CHECK(motor_locked());

    /* Third tick after the scan started: start again from channel 0 instead of hanging forever. */
    adc_tick_isr();
    CHECK_EQ(ADC0.MUXPOS, 0);
    CHECK_EQ(ADC0.COMMAND, ADC_STCONV_bm);

    /* The wait starts over for the new scan. If that one is lost too it is restarted the same way. */
    ADC0.COMMAND = 0;
    adc_tick_isr();
    adc_tick_isr();
    CHECK_EQ(ADC0.COMMAND, 0);
    adc_tick_isr();
    CHECK_EQ(ADC0.COMMAND, ADC_STCONV_bm);

    /* The restarted scan fills the slots from channel 0 and counts as one frame. */
    for (uint8_t ch = 0; ch < ADC_SCAN_CHANNELS; ch++) {
        adc_result((uint16_t) (11u + ch));
    }
    adc_snapshot(&snap);
    CHECK_EQ(snap.raw[0], 11);
    CHECK_EQ(snap.raw[1], 12);
    CHECK_EQ(snap.raw[2], 13);
    CHECK_EQ(snap.raw[3], 14);
    CHECK_EQ(snap.raw[4], 15);
    CHECK_EQ(snap.frames, 2);
    CHECK(adc_can_clear());
}

/* ---- ADC: thresholds and the latch --------------------------------------------------- */

static void
test_adc_set_threshold_validation(void) {
    adc_snapshot_t snap;

    adc_start_unlocked();
    CHECK(!adc_set_threshold(4, 2000, 1500)); /* channel 4 is the FSR, not a cliff sensor */
    CHECK(!adc_set_threshold(5, 2000, 1500)); /* and 5 to 7 are OP1's output, the IR sensor and the rail */
    CHECK(!adc_set_threshold(6, 2000, 1500));
    CHECK(!adc_set_threshold(7, 2000, 1500));
    CHECK(!adc_set_threshold(255, 2000, 1500)); /* far out of range must not index the tables */
    CHECK(!adc_set_threshold(0, 2000, 2000));   /* clear has to be below trip */
    CHECK(!adc_set_threshold(0, 1500, 2000));
    CHECK(!adc_set_threshold(0, 4096, 1500)); /* a 12-bit reading can never reach 4096: the sensor would be switched off */

    /* A refused change leaves everything as it was. */
    CHECK(!motor_locked());
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK(adc_can_clear());
    adc_snapshot(&snap);
    CHECK_EQ(snap.trip[0], CLIFF_TRIP_RAW);
    CHECK_EQ(snap.clear[0], CLIFF_CLEAR_RAW);

    /* The limits themselves are allowed. */
    CHECK(adc_set_threshold(3, 4095, 4094));
    CHECK(adc_set_threshold(0, 1, 0));
    adc_snapshot(&snap);
    CHECK_EQ(snap.trip[3], 4095);
    CHECK_EQ(snap.clear[3], 4094);
    CHECK_EQ(snap.trip[0], 1);
    CHECK_EQ(snap.clear[0], 0);
}

static void
test_adc_new_thresholds_are_used(void) {
    adc_snapshot_t snap;

    adc_start_unlocked();
    CHECK(adc_set_threshold(2, 2000, 1500));

    /* The change locks the motors, and the sensor counts as unread and unsafe until its next reading. */
    CHECK(motor_locked());
    CHECK_EQ(PORTC.OUTSET, BRAKE_PINS);
    CHECK(!adc_can_clear());
    adc_snapshot(&snap);
    CHECK_EQ(snap.trip[2], 2000);
    CHECK_EQ(snap.clear[2], 1500);
    CHECK_EQ(snap.valid_mask, 0x0b);
    CHECK_EQ(snap.unsafe_mask, 0x04);
    CHECK_EQ(snap.trip[1], CLIFF_TRIP_RAW); /* the other sensors keep theirs */
    CHECK_EQ(snap.clear[1], CLIFF_CLEAR_RAW);

    /* Give sensor 1 literal thresholds too, so the readings below do not depend on the defaults. */
    CHECK(adc_set_threshold(1, 3500, 3300));

    /* 1501 is above the new clear value of sensor 2, so it is not safe yet. 1500 is. */
    adc_scan(0, 0, 1501, 0, 0);
    CHECK(!adc_can_clear());
    adc_scan(0, 0, 1500, 0, 0);
    CHECK(adc_can_clear());

    adc_rearm();
    adc_scan(0, 0, 1999, 0, 0); /* one count under the new trip value */
    CHECK(!motor_locked());
    adc_scan(0, 2000, 0, 0, 0); /* 2000 on sensor 1 is far below its own 3500 */
    CHECK(!motor_locked());
    CHECK_EQ(PORTC.OUTSET, 0);
    adc_scan(0, 0, 2000, 0, 0); /* 2000 on sensor 2 is its trip value */
    CHECK(motor_locked());
    CHECK_EQ(PORTC.OUTSET, BRAKE_PINS);
    adc_snapshot(&snap);
    CHECK_EQ(snap.latched_mask, 0x04);

    adc_rearm();
    adc_scan(0, 3500, 1500, 0, 0); /* and sensor 1 trips at 3500 */
    CHECK(motor_locked());
    adc_snapshot(&snap);
    CHECK_EQ(snap.unsafe_mask, 0x02);
}

static void
test_adc_clear_latch(void) {
    adc_snapshot_t snap;

    adc_start_unlocked();
    adc_scan(AT_TRIP, AT_CLEAR, AT_CLEAR, AT_TRIP, 0);
    adc_snapshot(&snap);
    CHECK_EQ(snap.latched_mask, 0x09);

    /* The latch is history for the "a" command: it still names the sensors after they read safe again. */
    adc_scan(AT_CLEAR, AT_CLEAR, AT_CLEAR, AT_CLEAR, 0);
    adc_snapshot(&snap);
    CHECK_EQ(snap.latched_mask, 0x09);
    CHECK_EQ(snap.unsafe_mask, 0x00);

    adc_clear_latch();
    adc_snapshot(&snap);
    CHECK_EQ(snap.latched_mask, 0x00);
    /* Clearing the history is not an unlock. */
    CHECK(motor_locked());

    /* It also must not hide a sensor that is over an edge right now. */
    adc_scan_one(0, AT_TRIP);
    adc_clear_latch();
    CHECK(!adc_can_clear());
    adc_snapshot(&snap);
    CHECK_EQ(snap.unsafe_mask, 0x01);
}

static void
test_adc_critical_sections_restore_sreg(void) {
    adc_snapshot_t snap;

    /* Called with interrupts on: they must be back on afterwards, or the 1 ms tick and the brake stop. */
    adc_start_unlocked();
    adc_snapshot(&snap);
    CHECK_EQ(SREG & FAKE_SREG_I, FAKE_SREG_I);
    CHECK(adc_set_threshold(0, 2000, 1500));
    CHECK_EQ(SREG & FAKE_SREG_I, FAKE_SREG_I);
    CHECK(!adc_set_threshold(9, 2000, 1500));
    CHECK_EQ(SREG & FAKE_SREG_I, FAKE_SREG_I);

    adc_analog_t a;
    adc_take_analog(&a);
    CHECK_EQ(SREG & FAKE_SREG_I, FAKE_SREG_I);

    /* Called with interrupts off (the unlock command does that): they must not be switched on. */
    SREG = 0;
    adc_snapshot(&snap);
    CHECK_EQ(SREG & FAKE_SREG_I, 0);
    CHECK(adc_set_threshold(0, 2100, 1600));
    CHECK_EQ(SREG & FAKE_SREG_I, 0);
    adc_take_analog(&a);
    CHECK_EQ(SREG & FAKE_SREG_I, 0);
}

/* ---- ADC: the averages of the measured inputs --------------------------------------------- */

/* The eight results of a scan that is already running, without a tick in front. */
static void
adc_results(const uint16_t v[ADC_SCAN_CHANNELS]) {
    for (uint8_t ch = 0; ch < ADC_SCAN_CHANNELS; ch++) {
        adc_result(v[ch]);
    }
}

/* adc_start_unlocked(), then one take, so the sums hold nothing yet. */
static void
adc_start_analog(void) {
    adc_analog_t a;

    adc_start_unlocked();
    adc_take_analog(&a);
}

/* What adc_take_analog() should give: sum / n to the nearest count, ties rounded up. */
static uint16_t
want_average(uint32_t sum, uint32_t n) {
    return (uint16_t) ((sum + n / 2u) / n);
}

static void
test_adc_analog_averages(void) {
    adc_analog_t a;

    adc_start_unlocked();
    adc_take_analog(&a); /* the scan of adc_start_unlocked(), with 0 on the measured inputs */
    CHECK_EQ(a.frames, 1);
    CHECK_EQ(a.fsr_pin, 0);

    /* Three scans: each average is the sum over them divided by three, rounded. */
    adc_scan_analog(100, 1000, 2000, 3000);
    adc_scan_analog(101, 1001, 2002, 3003);
    adc_scan_analog(103, 1003, 2004, 3005);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 3);
    CHECK_EQ(a.fsr_pin, 101); /* 304 / 3 = 101.3 */
    CHECK_EQ(a.ir, 2002);     /* 6006 / 3 */
    CHECK_EQ(a.rail, 3003);   /* 9008 / 3 = 3002.7 */
    CHECK_EQ(a.fsr, FSR_USE_BUFFER ? 1001 : 101);

    /* A tie rounds up: (100 + 101) / 2 = 100.5. */
    adc_scan_analog(100, 100, 100, 100);
    adc_scan_analog(101, 101, 101, 101);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 2);
    CHECK_EQ(a.fsr_pin, 101);
    CHECK_EQ(a.fsr, 101);
    CHECK_EQ(a.ir, 101);
    CHECK_EQ(a.rail, 101);

    /*
     * Random 12-bit readings, 1 to 60 scans per take, against the exact
     * rounded average. Small sums take the 16-bit division in adc.c and
     * large ones the 32-bit one; both must be seen.
     */
    uint32_t seed = 12345u;
    int small_sums = 0;
    int large_sums = 0;
    for (int round = 0; round < 400; round++) {
        uint32_t sum[4] = {0, 0, 0, 0};
        seed = seed * 1103515245u + 12345u;
        uint32_t n = 1u + (seed >> 8) % 60u;
        for (uint32_t k = 0; k < n; k++) {
            uint16_t v[4];
            for (int c = 0; c < 4; c++) {
                seed = seed * 1103515245u + 12345u;
                v[c] = (uint16_t) ((seed >> 8) % 4096u);
                sum[c] += v[c];
            }
            adc_scan_analog(v[0], v[1], v[2], v[3]);
        }
        adc_take_analog(&a);
        CHECK_EQ(a.frames, n);
        CHECK_EQ(a.fsr_pin, want_average(sum[0], n));
        CHECK_EQ(a.fsr, want_average(sum[FSR_USE_BUFFER ? 1 : 0], n));
        CHECK_EQ(a.ir, want_average(sum[2], n));
        CHECK_EQ(a.rail, want_average(sum[3], n));
        for (int c = 0; c < 4; c++) {
            if (sum[c] <= 65535u - n) {
                small_sums++;
            } else {
                large_sums++;
            }
        }
    }
    CHECK(small_sums > 100);
    CHECK(large_sums > 100);
}

static void
test_adc_take_restarts_the_sums(void) {
    adc_analog_t a;

    adc_start_analog();
    adc_scan_analog(500, 600, 700, 800);
    adc_scan_analog(502, 602, 702, 802);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 2);
    CHECK_EQ(a.fsr_pin, 501);
    CHECK_EQ(a.ir, 701);

    /* Right after a take no new scan has finished: frames is 0 and the latest samples stand in for the averages. */
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 0);
    CHECK_EQ(a.fsr_pin, 502);
    CHECK_EQ(a.fsr, FSR_USE_BUFFER ? 602 : 502);
    CHECK_EQ(a.ir, 702);
    CHECK_EQ(a.rail, 802);

    /* The next take holds only the scans since the previous one. */
    adc_scan_analog(10, 20, 30, 40);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 1);
    CHECK_EQ(a.fsr_pin, 10);
    CHECK_EQ(a.fsr, FSR_USE_BUFFER ? 20 : 10);
    CHECK_EQ(a.ir, 30);
    CHECK_EQ(a.rail, 40);
}

static void
test_adc_take_counts_whole_scans(void) {
    adc_analog_t a;

    adc_start_analog();
    adc_scan_analog(100, 200, 300, 400);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 1);

    /* A scan that has got as far as channel 5 is not in the sums yet. */
    adc_tick_isr();
    for (uint8_t ch = 0; ch < CLIFF_COUNT; ch++) {
        adc_result(AT_CLEAR);
    }
    adc_result(111);
    adc_result(222);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 0);
    /* With no whole scan the latest samples are handed out: the new ones of channels 4 and 5, the older ones of 6 and 7. */
    CHECK_EQ(a.fsr_pin, 111);
    CHECK_EQ(a.fsr, FSR_USE_BUFFER ? 222 : 111);
    CHECK_EQ(a.ir, 300);
    CHECK_EQ(a.rail, 400);

    /* The rest of that scan arrives, and the whole scan counts in the next take. */
    adc_result(333);
    adc_result(444);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 1);
    CHECK_EQ(a.fsr_pin, 111);
    CHECK_EQ(a.fsr, FSR_USE_BUFFER ? 222 : 111);
    CHECK_EQ(a.ir, 333);
    CHECK_EQ(a.rail, 444);

    /*
     * A scan whose conversion of channel 6 is lost. The tick gives it up
     * after CLIFF_STALE_MS and starts over at channel 0. The readings it got
     * from channels 4 and 5 are overwritten by the new scan before that one
     * is counted, so only the new scan reaches the sums.
     */
    adc_tick_isr();
    for (uint8_t ch = 0; ch < CLIFF_COUNT; ch++) {
        adc_result(AT_CLEAR);
    }
    adc_result(3000);
    adc_result(3000);
    for (uint8_t t = 0; t < CLIFF_STALE_MS; t++) {
        adc_tick_isr();
    }
    CHECK_EQ(ADC0.MUXPOS, ADC_MUXPOS_AIN0_gc); /* the new scan has started */
    const uint16_t fresh[ADC_SCAN_CHANNELS] = {AT_CLEAR, AT_CLEAR, AT_CLEAR, AT_CLEAR, 50, 60, 70, 80};
    adc_results(fresh);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 1);
    CHECK_EQ(a.fsr_pin, 50);
    CHECK_EQ(a.fsr, FSR_USE_BUFFER ? 60 : 50);
    CHECK_EQ(a.ir, 70);
    CHECK_EQ(a.rail, 80);
}

static void
test_adc_frame_saturation(void) {
    adc_analog_t a;
    adc_snapshot_t snap;

    /* 255 scans at full scale on all four inputs: the largest sums there can be, 255 * 4095. */
    adc_start_analog();
    for (int i = 0; i < 255; i++) {
        adc_scan_analog(4095, 4095, 4095, 4095);
    }
    /* 45 more at zero, as if the main loop had been stuck for 300 ms. They change neither the count nor the sums. */
    for (int i = 0; i < 45; i++) {
        adc_scan_analog(0, 0, 0, 0);
    }
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 255); /* not 300 - 256 = 44, which a counter that wraps would say */
    CHECK_EQ(a.fsr_pin, 4095);
    CHECK_EQ(a.fsr, 4095);
    CHECK_EQ(a.ir, 4095);
    CHECK_EQ(a.rail, 4095);

    /* The cliff side counted every scan and stayed unlocked: the limit only concerns the sums. */
    adc_snapshot(&snap);
    CHECK_EQ(snap.frames, 1 + 300);
    CHECK(!motor_locked());
    CHECK(adc_can_clear());

    /* After the take everything starts over. */
    adc_scan_analog(7, 8, 9, 10);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 1);
    CHECK_EQ(a.fsr_pin, 7);
    CHECK_EQ(a.fsr, FSR_USE_BUFFER ? 8 : 7);
    CHECK_EQ(a.ir, 9);
    CHECK_EQ(a.rail, 10);

    /* Right at the limit: the 255th scan still counts, the 256th does not. */
    for (int i = 0; i < 254; i++) {
        adc_scan_analog(1000, 1000, 1000, 1000);
    }
    adc_scan_analog(1255, 1255, 1255, 1255);
    adc_scan_analog(4095, 4095, 4095, 4095);
    adc_take_analog(&a);
    CHECK_EQ(a.frames, 255);
    CHECK_EQ(a.fsr_pin, want_average(254u * 1000u + 1255u, 255u));
    CHECK_EQ(a.rail, 1001);
}

static void
test_adc_fsr_channel_choice(void) {
    adc_analog_t a;

    /*
     * FSR_USE_BUFFER picks where the force comes from: OP1's output on PD5
     * when it is 1, the divider on PD4 when it is 0. fsr_pin is always PD4,
     * so the two can be compared to check the buffer on the robot.
     */
    adc_start_analog();
    adc_scan_analog(1111, 2222, 0, 0);
    adc_take_analog(&a);
    CHECK_EQ(a.fsr_pin, 1111);
#if FSR_USE_BUFFER
    CHECK_EQ(a.fsr, 2222);
#else
    CHECK_EQ(a.fsr, 1111);
#endif

    /* The IR sensor and the rail never stand in for the force. */
    adc_scan_analog(0, 0, 3333, 3444);
    adc_take_analog(&a);
    CHECK_EQ(a.fsr, 0);
    CHECK_EQ(a.fsr_pin, 0);
    CHECK_EQ(a.ir, 3333);
    CHECK_EQ(a.rail, 3444);
}

/* ---- OPAMP: the FSR buffer ------------------------------------------------------------------ */

static void
test_opamp_init_registers(void) {
    fake_avr_reset();
    /* What old code or a debugger session might leave: every op amp on, the ladder connected, the reduced input range. */
    OPAMP.OP0CTRLA = OPAMP_ALWAYSON_bm | OPAMP_OP0CTRLA_OUTMODE_NORMAL_gc;
    OPAMP.OP2CTRLA = OPAMP_ALWAYSON_bm | OPAMP_OP2CTRLA_OUTMODE_NORMAL_gc;
    OPAMP.OP1RESMUX = 0xff;
    OPAMP.OP1INMUX = 0xff;
    OPAMP.PWRCTRL = OPAMP_PWRCTRL_IRSEL_REDUCED_gc;
    OPAMP.TIMEBASE = 0x01; /* the reset value on the chip */
    /* The factory offset calibration, which must survive. */
    OPAMP.OP0CAL = 0x5a;
    OPAMP.OP1CAL = 0xa5;
    OPAMP.OP2CAL = 0x3c;

    opamp_init();

#if FSR_USE_BUFFER
    /* 24 MHz: 24 peripheral clock cycles make 1 us, and the field takes one less. */
    CHECK_EQ(OPAMP.TIMEBASE, 23);
    /* Full, rail-to-rail input range (IRSEL 0). */
    CHECK_EQ(OPAMP.PWRCTRL, 0x00);
    /* + from the INP pin, PD4 (MUXPOS 0), - from OP1's own output (MUXNEG 2 in bits 4..6): the unity-gain buffer. */
    CHECK_EQ(OPAMP.OP1INMUX, 0x20);
    CHECK_EQ(OPAMP.OP1INMUX, OPAMP_OP1INMUX_MUXPOS_INP_gc | OPAMP_OP1INMUX_MUXNEG_OUT_gc);
    /* No resistor ladder: top and bottom both disconnected. */
    CHECK_EQ(OPAMP.OP1RESMUX, 0x00);
    /* The longest settling time, 127 us, because the load's own is not known. */
    CHECK_EQ(OPAMP.OP1SETTLE, 127);
    /* Always on (bit 0), output driver in normal mode (OUTMODE 1, bits 2..3), no events, off in standby. */
    CHECK_EQ(OPAMP.OP1CTRLA, 0x05);
    CHECK_EQ(OPAMP.OP1CTRLA, OPAMP_ALWAYSON_bm | OPAMP_OP1CTRLA_OUTMODE_NORMAL_gc);
    /* The block is enabled. */
    CHECK_EQ(OPAMP.CTRLA, OPAMP_ENABLE_bm);
    /* OP0 would drive PD2, a cliff sensor input, and OP2 sits on PE1 to PE3: both off with their outputs off. */
    CHECK_EQ(OPAMP.OP0CTRLA, 0);
    CHECK_EQ(OPAMP.OP2CTRLA, 0);
#else
    /* The FSR is read from PD4 directly: the whole OPAMP block stays off. */
    CHECK_EQ(OPAMP.CTRLA, 0);
#endif
    CHECK_EQ(OPAMP.OP0CAL, 0x5a);
    CHECK_EQ(OPAMP.OP1CAL, 0xa5);
    CHECK_EQ(OPAMP.OP2CAL, 0x3c);

    /* The op amp setup leaves the pins to adc_init(), and adc_init() leaves the op amps alone. */
    CHECK_EQ(PORTD.PIN4CTRL, 0);
    CHECK_EQ(PORTD.PIN5CTRL, 0);
    CHECK_EQ(PORTD.DIRSET, 0);
    CHECK_EQ(PORTD.DIRCLR, 0);
    OPAMP_t before = OPAMP;
    motor_init();
    adc_init();
    CHECK_EQ(memcmp((const void *) &before, (const void *) &OPAMP, sizeof before), 0);
    /* After both, PD4 and PD5 are analog inputs: OP1 drives PD5 and the ADC reads both. */
    CHECK_EQ(PORTD.DIRCLR & 0x30, 0x30);
    CHECK_EQ(PORTD.PIN4CTRL, PORT_ISC_INPUT_DISABLE_gc);
    CHECK_EQ(PORTD.PIN5CTRL, PORT_ISC_INPUT_DISABLE_gc);
}

/* ---- I2C helpers --------------------------------------------------------------------- */

/* The IMU address and its shifted forms on the wire: 0x6a << 1 = 0xd4 to write, 0xd5 to read. */
#define DEV       0x6au
#define DEV_WRITE 0xd4u
#define DEV_READ  0xd5u

/* What the test writes to MSTATUS, named for what just happened on the bus. */
#define BUS_IDLE     ((uint8_t) TWI_BUSSTATE_IDLE_gc)
#define BUS_BUSY     ((uint8_t) TWI_BUSSTATE_BUSY_gc)                                /* someone else, or a stuck line */
#define BUS_SHIFTING ((uint8_t) TWI_BUSSTATE_OWNER_gc)                               /* our byte is still on the wire */
#define BUS_ACKED    ((uint8_t) (TWI_BUSSTATE_OWNER_gc | TWI_WIF_bm))                /* byte sent, device answered ACK */
#define BUS_NACKED   ((uint8_t) (TWI_BUSSTATE_OWNER_gc | TWI_WIF_bm | TWI_RXACK_bm)) /* byte sent, nobody answered */
#define BUS_RECEIVED ((uint8_t) (TWI_BUSSTATE_OWNER_gc | TWI_RIF_bm))                /* a data byte is waiting in MDATA */

/* What the driver should write to MCTRLB. */
#define CMD_ACK_AND_NEXT  0x02u /* ACK (bit 2 clear) and receive another byte (command 2) */
#define CMD_NACK_AND_STOP 0x07u /* NACK (bit 2 set) and STOP (command 3) */
#define CMD_STOP          0x03u

static void
twi_start(void) {
    fake_avr_reset();
    twi_init();
}

/* One call of twi_task() with the bus in the given state. */
static void
twi_step(uint8_t status, uint32_t now_ms) {
    TWI0.MSTATUS = status;
    twi_task(now_ms);
}

/* The device hands over one data byte. */
static void
twi_step_receive(uint8_t value, uint32_t now_ms) {
    TWI0.MDATA = value;
    twi_step(BUS_RECEIVED, now_ms);
}

/* The release every failed transfer needs so the next one can start. */
#define CHECK_TWI_FAILED_AND_RELEASED()                                                                                                                                                                \
    do {                                                                                                                                                                                               \
        CHECK_EQ(twi_result(), TWI_FAILED);                                                                                                                                                            \
        CHECK_EQ(TWI0.MCTRLA, TWI_ENABLE_bm);                                                                                                                                                          \
        CHECK_EQ(TWI0.MSTATUS, BUS_IDLE);                                                                                                                                                              \
    } while (0)

/*
 * Nothing else starts a cliff scan: the 1 ms timer interrupt does. If that
 * call were lost the sensors would never be read again and the robot would
 * sit locked. Each timer interrupt must leave a conversion of channel 0
 * running.
 */
static void
test_timer_interrupt_starts_the_scan(void) {
    fake_avr_reset();
    adc_init();
    tick_init();
    ADC0.COMMAND = 0;
    ADC0.MUXPOS = 0xff;
    TCB0_INT_vect();
    CHECK_EQ(ADC0.COMMAND, ADC_STCONV_bm);
    CHECK_EQ(ADC0.MUXPOS, ADC_MUXPOS_AIN0_gc);
}

/* ---- I2C: setup ---------------------------------------------------------------------- */

static void
test_twi_init_registers(void) {
    fake_avr_reset();
    TWI0.CTRLA = 0xff;
    TWI0.DUALCTRL = 0xff;
    PORTMUX.TWIROUTEA = 0xff;
    twi_init();

    /*
     * twi.c asks for 300 kHz. With f_SCL = f_CLK / (10 + 2 * BAUD):
     * BAUD = 24e6 / (2 * 300e3) - 5 = 40 - 5 = 35, and back: 24e6 / 80 = 300 kHz.
     * SCL is low for (BAUD + 5) / 24e6 = 1.67 us, above the 1.3 us the IMU needs.
     */
    CHECK_EQ(TWI0.MBAUD, 35);
    /* Enabled, with both interrupts off: the driver is polled and has no interrupt handler. */
    CHECK_EQ(TWI0.MCTRLA, TWI_ENABLE_bm);
    /* After reset the bus state is "unknown" and no transfer would ever start. Init forces it to idle. */
    CHECK_EQ(TWI0.MSTATUS, BUS_IDLE);
    CHECK_EQ(TWI0.CTRLA, 0);
    CHECK_EQ(TWI0.DUALCTRL, 0);
    /* TWI0 on its default pins PA2 and PA3 (field value 0). The TWI1 field of the same register is kept. */
    CHECK_EQ(PORTMUX.TWIROUTEA, 0xfc);
    CHECK_EQ(PORTA.DIRCLR, 0x0c);
    CHECK_EQ(PORTA.PIN2CTRL, PORT_PULLUPEN_bm);
    CHECK_EQ(PORTA.PIN3CTRL, PORT_PULLUPEN_bm);
    CHECK_EQ(twi_result(), TWI_IDLE);

    /* imu.c calls twi_init() again to recover from errors. That has to drop a transfer left half done. */
    CHECK(twi_read_register(DEV, 0x22, 1, 0));
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_init();
    CHECK_EQ(twi_result(), TWI_IDLE);
    CHECK(twi_read_register(DEV, 0x22, 1, 0));
}

/* ---- I2C: complete transfers ----------------------------------------------------------- */

static void
test_twi_read_three_bytes(void) {
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 3, 100));
    CHECK_EQ(twi_result(), TWI_ACTIVE);

    /* Bus idle: START and the address with the write bit. */
    twi_task(100);
    CHECK_EQ(TWI0.MADDR, DEV_WRITE);

    /* While the address is still going out there is nothing to do. */
    TWI0.MDATA = 0xee;
    twi_step(BUS_SHIFTING, 101);
    CHECK_EQ(TWI0.MDATA, 0xee);
    CHECK_EQ(twi_result(), TWI_ACTIVE);

    /* Address acknowledged: the register number. */
    twi_step(BUS_ACKED, 101);
    CHECK_EQ(TWI0.MDATA, 0x22);

    /* Register acknowledged: repeated START with the read bit, and no STOP in between. */
    TWI0.MCTRLB = 0;
    twi_step(BUS_ACKED, 102);
    CHECK_EQ(TWI0.MADDR, DEV_READ);
    CHECK_EQ(TWI0.MCTRLB, 0);

    /* Every byte but the last is acknowledged so the device sends the next one. */
    twi_step_receive(0x11, 103);
    CHECK_EQ(TWI0.MCTRLB, CMD_ACK_AND_NEXT);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    TWI0.MCTRLB = 0;
    twi_step_receive(0x22, 104);
    CHECK_EQ(TWI0.MCTRLB, CMD_ACK_AND_NEXT);
    CHECK_EQ(twi_result(), TWI_ACTIVE);

    /* The last byte gets NACK and STOP, which tells the device to let go of SDA. */
    twi_step_receive(0x33, 105);
    CHECK_EQ(TWI0.MCTRLB, CMD_NACK_AND_STOP);
    CHECK_EQ(twi_result(), TWI_DONE);

    CHECK_EQ(twi_data(0), 0x11);
    CHECK_EQ(twi_data(1), 0x22);
    CHECK_EQ(twi_data(2), 0x33);
    CHECK_EQ(twi_data(3), 0); /* past the bytes that were read */
    CHECK_EQ(twi_data(6), 0); /* past the buffer */
    CHECK_EQ(twi_data(255), 0);

    /* A finished transfer is left alone: more calls write nothing to the bus. */
    TWI0.MADDR = 0;
    TWI0.MCTRLB = 0;
    twi_step(BUS_ACKED, 106);
    twi_step_receive(0x44, 107);
    CHECK_EQ(TWI0.MADDR, 0);
    CHECK_EQ(TWI0.MCTRLB, 0);
    CHECK_EQ(twi_result(), TWI_DONE);
    CHECK_EQ(twi_data(3), 0);
}

static void
test_twi_read_six_bytes_fills_buffer(void) {
    /* Six bytes is the gyro and accelerometer block the IMU driver reads, and exactly the buffer size. */
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 6, 0));
    twi_task(0);
    twi_step(BUS_ACKED, 0);
    twi_step(BUS_ACKED, 0);
    for (uint8_t i = 0; i < 6; i++) {
        CHECK_EQ(twi_result(), TWI_ACTIVE);
        twi_step_receive((uint8_t) (0xa0u + i), 0);
        CHECK_EQ(TWI0.MCTRLB, i < 5 ? CMD_ACK_AND_NEXT : CMD_NACK_AND_STOP);
    }
    CHECK_EQ(twi_result(), TWI_DONE);
    for (uint8_t i = 0; i < 6; i++) {
        CHECK_EQ(twi_data(i), 0xa0 + i);
    }
    CHECK_EQ(twi_data(6), 0);

    /* A shorter read afterwards must not hand out bytes of the old one. */
    CHECK(twi_read_register(DEV, 0x0f, 1, 0));
    CHECK_EQ(twi_data(0), 0);
    twi_step(BUS_IDLE, 0);
    twi_step(BUS_ACKED, 0);
    twi_step(BUS_ACKED, 0);
    twi_step_receive(0x6c, 0);
    CHECK_EQ(TWI0.MCTRLB, CMD_NACK_AND_STOP); /* a single byte is also the last one */
    CHECK_EQ(twi_result(), TWI_DONE);
    CHECK_EQ(twi_data(0), 0x6c);
    CHECK_EQ(twi_data(1), 0);
}

static void
test_twi_write_register(void) {
    twi_start();
    CHECK(twi_write_register(DEV, 0x11, 0x4c, 0));
    CHECK_EQ(twi_result(), TWI_ACTIVE);

    twi_task(0);
    CHECK_EQ(TWI0.MADDR, DEV_WRITE);
    twi_step(BUS_ACKED, 1);
    CHECK_EQ(TWI0.MDATA, 0x11);
    /* A write stays in write direction: no second address, the value follows the register number. */
    TWI0.MADDR = 0;
    TWI0.MCTRLB = 0;
    twi_step(BUS_ACKED, 2);
    CHECK_EQ(TWI0.MDATA, 0x4c);
    CHECK_EQ(TWI0.MADDR, 0);
    /* No STOP before the device has acknowledged the value. */
    twi_step(BUS_SHIFTING, 3);
    CHECK_EQ(TWI0.MCTRLB, 0);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step(BUS_ACKED, 3);
    CHECK_EQ(TWI0.MCTRLB, CMD_STOP);
    CHECK_EQ(twi_result(), TWI_DONE);
    CHECK_EQ(twi_data(0), 0); /* a write returns no data */
}

/* ---- I2C: error paths ------------------------------------------------------------------ */

static void
test_twi_nack_fails_at_every_step(void) {
    /*
     * A read sends three bytes before data comes back (address, register,
     * address again with the read bit) and a write sends three as well
     * (address, register, value). A NACK on any of them ends the transfer.
     */
    for (int is_read = 0; is_read <= 1; is_read++) {
        for (int acked = 0; acked < 3; acked++) {
            twi_start();
            if (is_read) {
                CHECK(twi_read_register(DEV, 0x22, 2, 0));
            } else {
                CHECK(twi_write_register(DEV, 0x11, 0x40, 0));
            }
            twi_task(0);
            for (int i = 0; i < acked; i++) {
                twi_step(BUS_ACKED, 0);
            }
            CHECK_EQ(twi_result(), TWI_ACTIVE);

            TWI0.MCTRLB = 0;
            twi_step(BUS_NACKED, 0);
            CHECK_TWI_FAILED_AND_RELEASED();
            /* We still own the bus at that point, so it is released with a STOP. */
            CHECK_EQ(TWI0.MCTRLB, CMD_STOP);
        }
    }
}

static void
test_twi_bus_error_and_arbitration_loss(void) {
    /* Bus error in the middle of the address phase. */
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 2, 0));
    twi_task(0);
    twi_step((uint8_t) (TWI_BUSSTATE_IDLE_gc | TWI_WIF_bm | TWI_BUSERR_bm), 1);
    CHECK_TWI_FAILED_AND_RELEASED();

    /*
     * Arbitration lost: the flag comes with WIF and without RXACK, which
     * looks like an ACK if the error bits are not checked first. The bus now
     * belongs to someone else, so no STOP may be sent and no register byte.
     */
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 2, 0));
    twi_task(0);
    TWI0.MCTRLB = 0;
    TWI0.MDATA = 0xee;
    twi_step((uint8_t) (TWI_BUSSTATE_BUSY_gc | TWI_WIF_bm | TWI_ARBLOST_bm), 1);
    CHECK_TWI_FAILED_AND_RELEASED();
    CHECK_EQ(TWI0.MCTRLB, 0);
    CHECK_EQ(TWI0.MDATA, 0xee);

    /* The same errors while data is coming in. */
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 2, 0));
    twi_task(0);
    twi_step(BUS_ACKED, 0);
    twi_step(BUS_ACKED, 0);
    twi_step_receive(0x11, 0);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    TWI0.MDATA = 0x22;
    twi_step((uint8_t) (BUS_RECEIVED | TWI_BUSERR_bm), 1);
    CHECK_TWI_FAILED_AND_RELEASED();

    /* And before the transfer got on the bus at all. */
    twi_start();
    CHECK(twi_write_register(DEV, 0x11, 0x40, 0));
    TWI0.MADDR = 0;
    twi_step((uint8_t) (TWI_BUSSTATE_IDLE_gc | TWI_ARBLOST_bm), 0);
    CHECK_TWI_FAILED_AND_RELEASED();
    CHECK_EQ(TWI0.MADDR, 0);
}

static void
test_twi_timeout_without_progress(void) {
    /* The bus never goes idle (SDA or SCL held low): fail 10 ms after the request, not before. */
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 1, 1000));
    TWI0.MADDR = 0;
    TWI0.MCTRLB = 0;
    twi_step(BUS_BUSY, 1000);
    twi_step(BUS_BUSY, 1009);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step(BUS_BUSY, 1010);
    CHECK_TWI_FAILED_AND_RELEASED();
    CHECK_EQ(TWI0.MADDR, 0);  /* nothing was sent on a bus that was not ours */
    CHECK_EQ(TWI0.MCTRLB, 0); /* and no STOP either */

    /* The address went out but no flag ever comes back (device holds SCL low). */
    twi_start();
    CHECK(twi_write_register(DEV, 0x11, 0x40, 0));
    twi_task(0);
    TWI0.MCTRLB = 0;
    twi_step(BUS_SHIFTING, 9);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step(BUS_SHIFTING, 10);
    CHECK_TWI_FAILED_AND_RELEASED();
    CHECK_EQ(TWI0.MCTRLB, CMD_STOP);

    /* The device stops answering in the middle of a read. */
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 2, 0));
    twi_task(0);
    twi_step(BUS_ACKED, 1);
    twi_step(BUS_ACKED, 2);
    twi_step_receive(0x11, 3);
    twi_step(BUS_SHIFTING, 12);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step(BUS_SHIFTING, 13);
    CHECK_TWI_FAILED_AND_RELEASED();

    /* The millisecond counter wrapping around during the wait changes nothing: 0xfffffffb + 10 = 5. */
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 1, 0xfffffffbu));
    twi_step(BUS_BUSY, 0xffffffffu);
    twi_step(BUS_BUSY, 4);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step(BUS_BUSY, 5);
    CHECK_EQ(twi_result(), TWI_FAILED);
}

static void
test_twi_timeout_restarts_on_progress(void) {
    /* Each step that works gets a fresh 10 ms, so a slow but live device is fine. */
    twi_start();
    CHECK(twi_write_register(DEV, 0x11, 0x40, 0));
    twi_task(0);
    twi_step(BUS_SHIFTING, 9);
    twi_step(BUS_ACKED, 9); /* register byte sent at 9 ms */
    twi_step(BUS_SHIFTING, 18);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step(BUS_ACKED, 18); /* value sent at 18 ms */
    twi_step(BUS_SHIFTING, 27);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step(BUS_SHIFTING, 28);
    CHECK_EQ(twi_result(), TWI_FAILED);
}

static void
test_twi_slow_caller_is_not_a_timeout(void) {
    /*
     * The main loop was busy and twi_task() is called seconds late each
     * time, but the bus is ready on every call. That is not a dead bus.
     */
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 2, 0));
    twi_task(5000);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    CHECK_EQ(TWI0.MADDR, DEV_WRITE);
    twi_step(BUS_ACKED, 10000);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    CHECK_EQ(TWI0.MDATA, 0x22);
    twi_step(BUS_ACKED, 15000);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    CHECK_EQ(TWI0.MADDR, DEV_READ);
    twi_step_receive(0x01, 20000);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step_receive(0x02, 25000);
    CHECK_EQ(twi_result(), TWI_DONE);
    CHECK_EQ(twi_data(0), 0x01);
    CHECK_EQ(twi_data(1), 0x02);

    twi_start();
    CHECK(twi_write_register(DEV, 0x11, 0x40, 0));
    twi_task(5000);
    twi_step(BUS_ACKED, 10000);
    twi_step(BUS_ACKED, 15000);
    twi_step(BUS_ACKED, 20000);
    CHECK_EQ(twi_result(), TWI_DONE);

    /* After a late step the 10 ms count from that step, not from the request. */
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 2, 0));
    twi_task(5000);
    twi_step(BUS_SHIFTING, 5009);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step(BUS_SHIFTING, 5010);
    CHECK_EQ(twi_result(), TWI_FAILED);
}

/* ---- I2C: requests that must be refused -------------------------------------------------- */

/*
 * While data bytes are being read, the only flag that should appear is
 * "byte received". A "byte sent" flag there means the bus and the driver
 * disagree about where the transfer is, so the driver gives up on it.
 */
static void
test_twi_write_flag_while_reading_fails(void) {
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 2, 0));
    twi_task(0);            /* address with the write bit */
    twi_step(BUS_ACKED, 1); /* register number */
    twi_step(BUS_ACKED, 2); /* repeated start with the read bit */
    CHECK_EQ(TWI0.MADDR, DEV_READ);
    twi_step_receive(0x11, 3);
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    twi_step(BUS_ACKED, 4);
    CHECK_TWI_FAILED_AND_RELEASED();
}

static void
test_twi_refuses_bad_requests(void) {
    twi_start();
    /* Zero bytes would run as a write of 0x00 to the register, because count 0 is how a write is stored. */
    CHECK(!twi_read_register(DEV, 0x22, 0, 0));
    CHECK(!twi_read_register(DEV, 0x22, 7, 0)); /* the buffer holds six */
    CHECK(!twi_read_register(DEV, 0x22, 255, 0));
    CHECK(!twi_read_register(0x80, 0x22, 1, 0)); /* shifted left this would address device 0x00 */
    CHECK(!twi_write_register(0x80, 0x11, 0x40, 0));
    CHECK_EQ(twi_result(), TWI_IDLE);

    /* A refused request never reaches the bus. */
    TWI0.MADDR = 0;
    twi_task(0);
    CHECK_EQ(TWI0.MADDR, 0);

    /* The largest valid address is accepted: 0x7f << 1 = 0xfe. */
    CHECK(twi_write_register(0x7f, 0x11, 0x40, 0));
    twi_task(0);
    CHECK_EQ(TWI0.MADDR, 0xfe);
}

static void
test_twi_refuses_while_active(void) {
    twi_start();
    CHECK(twi_read_register(DEV, 0x22, 1, 0));
    CHECK(!twi_read_register(0x35, 0x0f, 2, 0));
    CHECK(!twi_write_register(0x35, 0x10, 0x99, 0));
    twi_task(0);
    CHECK_EQ(TWI0.MADDR, DEV_WRITE);
    CHECK(!twi_read_register(0x35, 0x0f, 2, 0));
    CHECK(!twi_write_register(0x35, 0x10, 0x99, 0));
    CHECK_EQ(twi_result(), TWI_ACTIVE);

    /* The refused requests did not change the transfer that is running. */
    twi_step(BUS_ACKED, 0);
    CHECK_EQ(TWI0.MDATA, 0x22);
    twi_step(BUS_ACKED, 0);
    CHECK_EQ(TWI0.MADDR, DEV_READ);
    twi_step_receive(0x5a, 0);
    CHECK_EQ(TWI0.MCTRLB, CMD_NACK_AND_STOP);
    CHECK_EQ(twi_result(), TWI_DONE);
    CHECK_EQ(twi_data(0), 0x5a);
    CHECK_EQ(twi_data(1), 0);
}

static void
test_twi_new_transfer_after_done_and_failed(void) {
    twi_start();
    CHECK(twi_read_register(DEV, 0x0f, 1, 0));
    twi_task(0);
    twi_step(BUS_ACKED, 0);
    twi_step(BUS_ACKED, 0);
    twi_step_receive(0x6c, 0);
    CHECK_EQ(twi_result(), TWI_DONE);

    /* Accepted right after DONE, but it waits until the STOP of the old transfer is off the bus. */
    CHECK(twi_write_register(DEV, 0x12, 0x44, 50));
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    TWI0.MADDR = 0;
    twi_step(BUS_SHIFTING, 50);
    CHECK_EQ(TWI0.MADDR, 0);
    twi_step(BUS_IDLE, 51);
    CHECK_EQ(TWI0.MADDR, DEV_WRITE);
    twi_step(BUS_ACKED, 52);
    CHECK_EQ(TWI0.MDATA, 0x12);

    /* Make this one fail. */
    twi_step(BUS_NACKED, 53);
    CHECK_EQ(twi_result(), TWI_FAILED);

    /*
     * A failure leaves the bus state at idle, so the next transfer starts on
     * the next call without the test touching MSTATUS, and runs to the end.
     */
    CHECK(twi_read_register(DEV, 0x22, 2, 60));
    CHECK_EQ(twi_result(), TWI_ACTIVE);
    TWI0.MADDR = 0;
    twi_task(60);
    CHECK_EQ(TWI0.MADDR, DEV_WRITE);
    twi_step(BUS_ACKED, 61);
    CHECK_EQ(TWI0.MDATA, 0x22);
    twi_step(BUS_ACKED, 62);
    CHECK_EQ(TWI0.MADDR, DEV_READ);
    twi_step_receive(0x34, 63);
    twi_step_receive(0x12, 64);
    CHECK_EQ(twi_result(), TWI_DONE);
    CHECK_EQ(twi_data(0), 0x34);
    CHECK_EQ(twi_data(1), 0x12);
}

int
main(void) {
    test_adc_init_registers();
    test_adc_init_locks_motors();
    test_adc_tick_starts_scan_at_channel_0();
    test_adc_scan_walks_eight_channels();
    test_adc_snapshot_returns_samples();
    test_adc_trip_brakes_inside_interrupt();
    test_adc_fsr_never_trips();
    test_adc_can_clear_needs_every_sensor();
    test_adc_hysteresis_keeps_previous_answer();
    test_adc_stale_scan_locks();
    test_adc_lost_conversion_restarts_scan();
    test_adc_set_threshold_validation();
    test_adc_new_thresholds_are_used();
    test_adc_clear_latch();
    test_adc_critical_sections_restore_sreg();
    test_adc_analog_averages();
    test_adc_take_restarts_the_sums();
    test_adc_take_counts_whole_scans();
    test_adc_frame_saturation();
    test_adc_fsr_channel_choice();

    test_opamp_init_registers();

    test_timer_interrupt_starts_the_scan();

    test_timer_interrupt_starts_the_scan();

    test_twi_init_registers();
    test_twi_read_three_bytes();
    test_twi_read_six_bytes_fills_buffer();
    test_twi_write_register();
    test_twi_nack_fails_at_every_step();
    test_twi_bus_error_and_arbitration_loss();
    test_twi_timeout_without_progress();
    test_twi_timeout_restarts_on_progress();
    test_twi_slow_caller_is_not_a_timeout();
    test_twi_write_flag_while_reading_fails();
    test_twi_refuses_bad_requests();
    test_twi_refuses_while_active();
    test_twi_new_transfer_after_done_and_failed();
    return test_result("test_drv_adc_twi");
}
