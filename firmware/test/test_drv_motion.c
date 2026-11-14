/*
 * test_drv_motion.c - host tests for the register level drivers that move
 * the robot and keep time: motor.c, motor_isr.h, encoder.c, encoder_isr.h,
 * button.c and tick.c.
 *
 * The drivers are compiled against test/fake_avr, where every register is a
 * plain variable. A test sets registers, calls a driver function or an
 * interrupt handler by its vector name, and checks what the driver wrote.
 * The limits of that are listed in test/fake_avr/avr/io.h. Two of them shape
 * these tests:
 *   - OUTSET and OUTCLR only hold the last value written, so the tests look
 *     at those two registers and never at OUT.
 *   - Writing a 1 to an interrupt flag does not clear it, so a test clears
 *     TCB0.INTFLAGS by hand where the real timer would have done it.
 *
 * Static driver state survives fake_avr_reset(). Every test therefore puts
 * the drivers it uses into a known state through their own functions (the
 * setup helpers below), and encoder counts and times are compared as changes
 * from a reading taken at the start of the test.
 */
#include <stdbool.h>
#include <stdint.h>

#include <avr/io.h>

#include "button.h"
#include "config.h"
#include "encoder.h"
#include "motor.h"
#include "motor_isr.h"
#include "test.h"
#include "tick.h"

/* The interrupt handlers of the drivers under test. */
void TCB0_INT_vect(void);
void PORTF_PORT_vect(void);
void PORTB_PORT_vect(void);

/*
 * The wiring from the README pin table, written out again here instead of
 * taken from pins.h. A wrong edit to pins.h should fail a test.
 */
#define MOT_PWM    (PIN0_bm | PIN1_bm) /* PC0 = PWMA (left), PC1 = PWMB (right) */
#define MOT_AIN1   PIN2_bm             /* PC2 */
#define MOT_AIN2   PIN3_bm             /* PC3 */
#define MOT_BIN1   PIN6_bm             /* PC6 */
#define MOT_BIN2   PIN7_bm             /* PC7 */
#define MOT_IN_ALL 0xCCu               /* PC2 | PC3 | PC6 | PC7 */
#define STBY_PIN   PIN4_bm             /* PB4 */
#define SW0_PIN    PIN2_bm             /* PB2 */
#define ENC_PINS   0x3Cu               /* PF2..PF5 */

/*
 * MOTOR_*_SIGN and ENC_*_SIGN are bring-up settings. The README says to flip
 * one if a wheel turns or counts the wrong way, so the expected values
 * follow them and flipping one in config.h does not break these tests.
 * With a sign of +1, forward is IN1 high and IN2 low.
 */
#define LEFT_FWD  ((MOTOR_LEFT_SIGN > 0) ? MOT_AIN1 : MOT_AIN2)
#define LEFT_REV  ((MOTOR_LEFT_SIGN > 0) ? MOT_AIN2 : MOT_AIN1)
#define RIGHT_FWD ((MOTOR_RIGHT_SIGN > 0) ? MOT_BIN1 : MOT_BIN2)
#define RIGHT_REV ((MOTOR_RIGHT_SIGN > 0) ? MOT_BIN2 : MOT_BIN1)

/*
 * Runs a call once with interrupts on and once with them off. The driver
 * functions switch interrupts off for a moment and must put SREG back the
 * way they found it: on in the main loop, and still off when the caller is
 * itself inside a critical section.
 */
#define CHECK_KEEPS_SREG(call)                                                                                                                                                                         \
    do {                                                                                                                                                                                               \
        SREG = FAKE_SREG_I;                                                                                                                                                                            \
        call;                                                                                                                                                                                          \
        CHECK_EQ(SREG, FAKE_SREG_I);                                                                                                                                                                   \
        SREG = 0;                                                                                                                                                                                      \
        call;                                                                                                                                                                                          \
        CHECK_EQ(SREG, 0);                                                                                                                                                                             \
        SREG = FAKE_SREG_I;                                                                                                                                                                            \
    } while (0)

/* ---- motor ----------------------------------------------------------------- */

/* Forget earlier writes to the set and clear registers, so a check sees only what the next call writes. */
static void
clear_port_writes(void) {
    PORTB.OUTSET = 0;
    PORTB.OUTCLR = 0;
    PORTC.OUTSET = 0;
    PORTC.OUTCLR = 0;
}

static void
motor_setup(void) {
    fake_avr_reset();
    motor_init();
    motor_unlock(); /* the lock flag is static, so do not rely on what an earlier test left */
    clear_port_writes();
}

/* motor_set() with the direction registers cleared first. */
static void
drive(int16_t left, int16_t right) {
    PORTC.OUTSET = 0;
    PORTC.OUTCLR = 0;
    motor_set(left, right);
}

static void
test_motor_init_registers(void) {
    fake_avr_reset();
    /* Values a correct init has to overwrite, next to neighbours it has to leave alone. */
    PORTMUX.TCAROUTEA = 0x3Du; /* TCA1 field (bits 5:3) all ones, TCA0 field (bits 2:0) = 5, which is PORTF */
    PORTB.DIR = PIN0_bm;       /* debug UART TX */
    PORTC.DIR = PIN4_bm;       /* bridge UART TX */
    TCA0.SINGLE.CTRLB = TCA_SINGLE_CMP2EN_bm;
    TCA0.SINGLE.CTRLD = TCA_SINGLE_SPLITM_bm;
    TCA0.SINGLE.CNT = 777u;
    TCA0.SINGLE.PER = 0xFFFFu;
    TCA0.SINGLE.CMP0 = 600u;
    TCA0.SINGLE.CMP1 = 600u;

    motor_init();

    /* Standby: STBY is an output and driven low, and nothing raises it. */
    CHECK_EQ(PORTB.OUTCLR, STBY_PIN);
    CHECK_EQ(PORTB.DIRSET, STBY_PIN);
    CHECK_EQ(PORTB.OUTSET, 0);

    /* Brake state for the moment standby is released: all four inputs high, both PWM pins low. */
    CHECK_EQ(PORTC.OUTSET, MOT_IN_ALL);
    CHECK_EQ(PORTC.OUTCLR, MOT_PWM);
    CHECK_EQ(PORTC.DIRSET, MOT_IN_ALL | MOT_PWM); /* 0xCF: PC4 and PC5 belong to the bridge UART */

    /* Whole-port writes would change pins that other drivers own. */
    CHECK_EQ(PORTB.DIR, PIN0_bm);
    CHECK_EQ(PORTC.DIR, PIN4_bm);
    CHECK_EQ(PORTC.OUT, 0);

    /* TCA0 goes to PORTC (field value 2) and the TCA1 field keeps its bits: 0x38 | 0x02. */
    CHECK_EQ(PORTMUX.TCAROUTEA, 0x3Au);

    /* 24 MHz / 20 kHz = 1200 counts per period, and the period register holds counts - 1. */
    CHECK_EQ(TCA0.SINGLE.PER, 1199);
    /* That only gives 20 kHz with the timer running from the undivided clock (CLKSEL = 0). */
    CHECK_EQ(TCA0.SINGLE.CTRLA, TCA_SINGLE_ENABLE_bm);
    CHECK_EQ(TCA0.SINGLE.CTRLD, 0); /* not split mode */
    CHECK_EQ(TCA0.SINGLE.CNT, 0);
    CHECK_EQ(TCA0.SINGLE.CMP0, 0); /* both outputs start at zero duty */
    CHECK_EQ(TCA0.SINGLE.CMP1, 0);
    /* Single slope PWM (mode 3) on WO0 and WO1 only: 0x10 | 0x20 | 0x03. */
    CHECK_EQ(TCA0.SINGLE.CTRLB, 0x33u);
    /* Said again on its own because it is the dangerous one: WO2 would take PC2 (AIN1) away from the port. */
    CHECK((TCA0.SINGLE.CTRLB & TCA_SINGLE_CMP2EN_bm) == 0u);

    /* The same routing starting from the reset value of the register. */
    fake_avr_reset();
    motor_init();
    CHECK_EQ(PORTMUX.TCAROUTEA, 0x02u);
}

static void
test_motor_enable_disable(void) {
    motor_setup();
    motor_set(300, 400);
    clear_port_writes();

    motor_enable();
    CHECK_EQ(PORTB.OUTSET, STBY_PIN);
    CHECK_EQ(PORTB.OUTCLR, 0);

    clear_port_writes();
    motor_disable();
    CHECK_EQ(PORTB.OUTCLR, STBY_PIN);
    CHECK_EQ(PORTB.OUTSET, 0);

    /* STBY only: no direction pin, no duty and no lock change. */
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK_EQ(PORTC.OUTCLR, 0);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 300);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 400);
    CHECK(!motor_locked());

    /* main() raises STBY while the motors are still locked from boot. That must not unlock them. */
    motor_lock();
    clear_port_writes();
    motor_enable();
    CHECK_EQ(PORTB.OUTSET, STBY_PIN);
    CHECK(motor_locked());
    CHECK_EQ(PORTC.OUTCLR, 0);
}

static void
test_motor_set_directions(void) {
    motor_setup();

    /* Different duties left and right, so a swap of the two compare channels shows up. */
    drive(300, 500);
    CHECK_EQ(PORTC.OUTSET, LEFT_FWD | RIGHT_FWD);
    CHECK_EQ(PORTC.OUTCLR, LEFT_REV | RIGHT_REV);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 300); /* WO0 = PC0 = PWMA = left */
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 500); /* WO1 = PC1 = PWMB = right */

    /* Reverse: the other input of each pair goes high, and the duty is the magnitude. */
    drive(-300, -500);
    CHECK_EQ(PORTC.OUTSET, LEFT_REV | RIGHT_REV);
    CHECK_EQ(PORTC.OUTCLR, LEFT_FWD | RIGHT_FWD);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 300);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 500);

    /* Turning on the spot, both ways. */
    drive(700, -200);
    CHECK_EQ(PORTC.OUTSET, LEFT_FWD | RIGHT_REV);
    CHECK_EQ(PORTC.OUTCLR, LEFT_REV | RIGHT_FWD);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 700);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 200);

    drive(-1, 1199);
    CHECK_EQ(PORTC.OUTSET, LEFT_REV | RIGHT_FWD);
    CHECK_EQ(PORTC.OUTCLR, LEFT_FWD | RIGHT_REV);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 1);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 1199);

    /* The duty goes through the buffered registers. A direct write to CMPn can glitch the output. */
    CHECK_EQ(TCA0.SINGLE.CMP0, 0);
    CHECK_EQ(TCA0.SINGLE.CMP1, 0);
    /* STBY is not motor_set's business. */
    CHECK_EQ(PORTB.OUTSET, 0);
    CHECK_EQ(PORTB.OUTCLR, 0);
}

static void
test_motor_set_zero_duty(void) {
    motor_setup();
    motor_set(300, 300);

    /* Zero on the left: only the right wheel's direction pins are written, and the left duty drops to 0. */
    drive(0, 400);
    CHECK_EQ(PORTC.OUTSET, RIGHT_FWD);
    CHECK_EQ(PORTC.OUTCLR, RIGHT_REV);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 0);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 400);

    drive(-400, 0);
    CHECK_EQ(PORTC.OUTSET, LEFT_REV);
    CHECK_EQ(PORTC.OUTCLR, LEFT_FWD);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 400);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 0);

    /* Both zero: no pin is touched. Clearing one would move that wheel from brake towards coast. */
    drive(0, 0);
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK_EQ(PORTC.OUTCLR, 0);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 0);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 0);
}

static void
test_motor_set_clamps(void) {
    motor_setup();

    /* Full scale is 1200 counts, which is 100 % duty with PER = 1199. */
    drive(1200, -1200);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 1200);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 1200);

    drive(1199, -1199); /* just inside: unchanged */
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 1199);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 1199);

    drive(-1201, 1201); /* just outside */
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 1200);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 1200);
    CHECK_EQ(PORTC.OUTSET, LEFT_REV | RIGHT_FWD);

    /* INT16_MIN is the value that overflows if the driver negates before it clamps. */
    drive(INT16_MAX, INT16_MIN);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 1200);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 1200);
    CHECK_EQ(PORTC.OUTSET, LEFT_FWD | RIGHT_REV);
    CHECK_EQ(PORTC.OUTCLR, LEFT_REV | RIGHT_FWD);

    drive(INT16_MIN, INT16_MAX);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 1200);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 1200);
    CHECK_EQ(PORTC.OUTSET, LEFT_REV | RIGHT_FWD);
}

static void
test_motor_brake(void) {
    motor_setup();
    motor_set(300, -400);
    clear_port_writes();

    motor_brake();
    CHECK_EQ(PORTC.OUTSET, MOT_IN_ALL); /* IN1 = IN2 = high on both channels */
    CHECK_EQ(PORTC.OUTCLR, 0);          /* a low/low pair would coast instead */
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 0);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 0);
    CHECK_EQ(PORTB.OUTCLR, 0); /* STBY stays high: standby lets the motors coast */

    /* A brake is not a lock. The next command drives again. */
    CHECK(!motor_locked());
    drive(100, 100);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 100);
    CHECK_EQ(PORTC.OUTSET, LEFT_FWD | RIGHT_FWD);
}

static void
test_motor_lock_blocks_set(void) {
    motor_setup();
    motor_set(300, -400);
    clear_port_writes();

    motor_lock();
    CHECK(motor_locked());
    CHECK_EQ(PORTC.OUTSET, MOT_IN_ALL);
    CHECK_EQ(PORTC.OUTCLR, 0);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 0);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 0);
    CHECK_EQ(PORTB.OUTCLR, 0);

    /* While locked, motor_set must not write a single register. */
    drive(900, -900);
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK_EQ(PORTC.OUTCLR, 0);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 0);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 0);
    CHECK(motor_locked());

    /* Out of range values take the same early exit. */
    drive(INT16_MIN, INT16_MAX);
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK_EQ(PORTC.OUTCLR, 0);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 0);

    /* Locking twice is harmless and stays locked. */
    motor_lock();
    CHECK(motor_locked());
}

static void
test_motor_lock_isr(void) {
    motor_setup();
    motor_set(300, 400);
    clear_port_writes();

    /* This is what the cliff and STOP interrupts call. */
    motor_lock_isr();
    CHECK_EQ(PORTC.OUTSET, MOT_IN_ALL); /* all four inputs in one write, so both wheels brake together */
    CHECK_EQ(PORTC.OUTCLR, 0);
    CHECK_EQ(PORTB.OUTCLR, 0);
    CHECK(motor_locked());

    /* The control loop cannot switch the motors back on behind the interrupt. */
    drive(500, -500);
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK_EQ(PORTC.OUTCLR, 0);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 300);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 400);
}

static void
test_motor_unlock(void) {
    motor_setup();
    motor_set(300, -400);
    motor_lock_isr();
    /* The interrupt path leaves the old duty in the compare registers. Unlocking must not let it through. */
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 300);
    clear_port_writes();

    motor_unlock();
    CHECK(!motor_locked());
    CHECK_EQ(PORTC.OUTSET, MOT_IN_ALL);
    CHECK_EQ(PORTC.OUTCLR, 0);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 0);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 0);
    CHECK_EQ(PORTB.OUTSET, 0);
    CHECK_EQ(PORTB.OUTCLR, 0);

    /* Only a new command moves the robot again. */
    drive(250, 0);
    CHECK_EQ(PORTC.OUTSET, LEFT_FWD);
    CHECK_EQ(PORTC.OUTCLR, LEFT_REV);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 250);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 0);
}

static void
test_motor_keeps_sreg(void) {
    motor_setup();
    CHECK_KEEPS_SREG(motor_set(100, -100));
    CHECK_KEEPS_SREG(motor_brake());
    CHECK_KEEPS_SREG(motor_lock());
    CHECK_KEEPS_SREG(motor_set(100, -100)); /* the locked path leaves the critical section too */
    CHECK_KEEPS_SREG(motor_unlock());
    CHECK(!motor_locked());
}

/* ---- tick ------------------------------------------------------------------ */

static void
tick_isr(unsigned count) {
    while (count-- > 0u) {
        TCB0_INT_vect();
    }
}

/*
 * tick.c keeps its place inside the 10 ms period in a static variable. Run
 * the interrupt until a control tick fires, so the next one is exactly ten
 * interrupts away and nothing is pending.
 */
static void
tick_align(void) {
    (void) tick_take();
    for (int i = 0; i < 10; i++) {
        TCB0_INT_vect();
        if (tick_take() != 0u) {
            break;
        }
    }
}

static void
tick_setup(void) {
    fake_avr_reset();
    tick_init();
    tick_align();
    TCB0.INTFLAGS = 0; /* the handler's write would have cleared the real flag */
}

static void
test_tick_init_registers(void) {
    fake_avr_reset();
    TCB0.CTRLA = 0xFFu;
    TCB0.CTRLB = 0xFFu;
    TCB0.CNT = 12345u;

    tick_init();

    /* 24 MHz / 1000 Hz = 24000 counts per millisecond, and the period register holds counts - 1. */
    CHECK_EQ(TCB0.CCMP, 23999);
    /* That only gives 1 ms from the undivided clock (CLKSEL = 0). Bit 0 is the enable. */
    CHECK_EQ(TCB0.CTRLA, TCB_ENABLE_bm);
    /* Mode 0 is the periodic interrupt mode. Bit 4 (CCMPEN) would drive the timer's output pin. */
    CHECK_EQ(TCB0.CTRLB, 0);
    CHECK_EQ(TCB0.CNT, 0);
    CHECK_EQ(TCB0.INTCTRL, TCB_CAPT_bm);
    CHECK((TCB0.INTFLAGS & TCB_CAPT_bm) != 0u); /* a 1 written to the flag drops an interrupt left pending */
}

static void
test_tick_control_period(void) {
    tick_setup();

    /* Nine 1 ms interrupts are not a control tick yet. The tenth is. */
    for (int i = 0; i < 9; i++) {
        TCB0_INT_vect();
        CHECK_EQ(tick_take(), 0);
    }
    TCB0_INT_vect();
    CHECK_EQ(tick_take(), 1);
    CHECK_EQ(tick_take(), 0); /* taking it clears it */

    /* The same without polling in between. */
    tick_isr(10);
    CHECK_EQ(tick_take(), 1);

    /* A main loop that is 35 ms late sees three ticks at once, and the 5 ms left over still count. */
    tick_isr(35);
    CHECK_EQ(tick_take(), 3);
    CHECK_EQ(tick_take(), 0);
    tick_isr(4);
    CHECK_EQ(tick_take(), 0);
    tick_isr(1);
    CHECK_EQ(tick_take(), 1);

    CHECK_KEEPS_SREG((void) tick_take());
}

static void
test_tick_pending_saturates(void) {
    tick_setup();

    /* 3000 ms is 300 control ticks. An 8-bit counter that wrapped would report 300 - 256 = 44. */
    tick_isr(3000);
    CHECK_EQ(tick_take(), 255);
    CHECK_EQ(tick_take(), 0);

    /* Counting carries on normally afterwards. */
    tick_isr(10);
    CHECK_EQ(tick_take(), 1);
}

static void
test_tick_ms(void) {
    tick_setup();
    uint32_t start = tick_ms();

    TCB0_INT_vect();
    CHECK_EQ((uint32_t) (tick_ms() - start), 1);
    tick_isr(25);
    CHECK_EQ((uint32_t) (tick_ms() - start), 26);

    /* Reading the pending control ticks does not disturb the clock. */
    (void) tick_take();
    CHECK_EQ((uint32_t) (tick_ms() - start), 26);

    CHECK_KEEPS_SREG((void) tick_ms());
}

static void
test_tick_us(void) {
    tick_setup();
    uint32_t ms = tick_ms();

    /* No wrap pending: whole milliseconds plus the timer count at 24 counts per microsecond. */
    TCB0.INTFLAGS = 0;
    TCB0.CNT = 0;
    uint32_t start = tick_us();
    CHECK_EQ(start, (uint32_t) (ms * 1000u));

    TCB0.CNT = 240u; /* 240 / 24 = 10 us */
    CHECK_EQ((uint32_t) (tick_us() - start), 10);
    TCB0.CNT = 23u; /* less than one microsecond */
    CHECK_EQ((uint32_t) (tick_us() - start), 0);
    TCB0.CNT = 24u;
    CHECK_EQ((uint32_t) (tick_us() - start), 1);
    TCB0.CNT = 23999u; /* last count of the period: 23999 / 24 = 999 us */
    uint32_t before_wrap = tick_us();
    CHECK_EQ((uint32_t) (before_wrap - start), 999);

    /*
     * The timer has wrapped but its interrupt has not run yet, as happens
     * when tick_us() is called with interrupts off. The millisecond count
     * is one behind and the flag is the only sign of it. Without the
     * correction the time would jump back by 999 us here.
     */
    TCB0.INTFLAGS = TCB_CAPT_bm;
    TCB0.CNT = 0;
    uint32_t pending = tick_us();
    CHECK_EQ((uint32_t) (pending - start), 1000);
    CHECK_EQ((uint32_t) (pending - before_wrap), 1);
    TCB0.CNT = 48u; /* 2 us into the new period */
    CHECK_EQ((uint32_t) (tick_us() - start), 1002);
    /* The correction is local to the reading. The stored milliseconds are left to the handler. */
    CHECK_EQ(tick_ms(), ms);

    /* Now the handler runs. The reading carries on from the same point and does not count the wrap twice. */
    TCB0_INT_vect();
    TCB0.INTFLAGS = 0;
    TCB0.CNT = 120u; /* 5 us */
    CHECK_EQ((uint32_t) (tick_us() - start), 1005);

    CHECK_KEEPS_SREG((void) tick_us());
}

/* ---- encoders -------------------------------------------------------------- */

/*
 * The test's own model of the two encoders. A wheel's position is a step
 * count, and its two channels follow the quadrature cycle below, written as
 * (high pin << 1) | low pin. Counting up through the cycle is the direction
 * the decoder counts as +1 before ENC_*_SIGN is applied.
 */
static const uint8_t enc_cycle[4] = {0u, 2u, 3u, 1u};

static int enc_pos_left;
static int enc_pos_right;
static uint8_t enc_other_pins; /* levels of PF0, PF1, PF6 and PF7 */
static int32_t enc_base_left;
static int32_t enc_base_right;
static uint16_t enc_base_errors;

typedef struct {
    int32_t left;
    int32_t right;
} counts_t;

static uint8_t
enc_port_value(void) {
    uint8_t left = enc_cycle[(unsigned) enc_pos_left & 3u];
    uint8_t right = enc_cycle[(unsigned) enc_pos_right & 3u];
    /* Left on PF2 and PF3, right on PF4 and PF5. */
    return (uint8_t) ((left << 2) | (right << 4) | (enc_other_pins & (uint8_t) ~ENC_PINS));
}

/* Put the model's pin levels on the port and run the pin interrupt. The driver reads the pins through VPORTF. */
static void
enc_edge(void) {
    VPORTF.IN = enc_port_value();
    PORTF.INTFLAGS = ENC_PINS;
    PORTF_PORT_vect();
}

/*
 * Turn the wheels by whole steps, one interrupt per step. Positive is
 * forward as config.h defines it, so the expected counts below are plain
 * numbers whatever ENC_*_SIGN is. While both wheels still have steps to go
 * they change in the same interrupt.
 */
static void
enc_spin(int left_steps, int right_steps) {
    while (left_steps != 0 || right_steps != 0) {
        if (left_steps != 0) {
            int dir = (left_steps > 0) ? 1 : -1;
            enc_pos_left += dir * ENC_LEFT_SIGN;
            left_steps -= dir;
        }
        if (right_steps != 0) {
            int dir = (right_steps > 0) ? 1 : -1;
            enc_pos_right += dir * ENC_RIGHT_SIGN;
            right_steps -= dir;
        }
        enc_edge();
    }
}

/* Start a test with the wheels at the given places in the cycle. Counts are reported from here on. */
static void
enc_setup(int pos_left, int pos_right) {
    fake_avr_reset();
    enc_pos_left = pos_left;
    enc_pos_right = pos_right;
    enc_other_pins = 0;
    VPORTF.IN = enc_port_value();
    encoder_init();
    encoder_get_now(&enc_base_left, &enc_base_right);
    enc_base_errors = encoder_error_count();
}

static counts_t
enc_now(void) {
    counts_t c;
    encoder_get_now(&c.left, &c.right);
    c.left -= enc_base_left;
    c.right -= enc_base_right;
    return c;
}

static counts_t
enc_latched(void) {
    counts_t c;
    encoder_get_latched(&c.left, &c.right);
    c.left -= enc_base_left;
    c.right -= enc_base_right;
    return c;
}

static uint16_t
enc_errors(void) {
    return (uint16_t) (encoder_error_count() - enc_base_errors);
}

static void
test_encoder_init_registers(void) {
    fake_avr_reset();
    /* Mark every pin configuration and the direction register, to see which ones the driver writes. */
    for (uint8_t pin = 0; pin < 8u; pin++) {
        *(&PORTF.PIN0CTRL + pin) = PORT_INVEN_bm;
    }
    PORTF.DIR = 0xC3u;

    encoder_init();

    CHECK_EQ(PORTF.DIRCLR, ENC_PINS);
    /* Pull-up (0x08) plus an interrupt on both edges (0x01), which is what makes the decoding 4x. */
    CHECK_EQ(PORTF.PIN2CTRL, 0x09u);
    CHECK_EQ(PORTF.PIN3CTRL, 0x09u);
    CHECK_EQ(PORTF.PIN4CTRL, 0x09u);
    CHECK_EQ(PORTF.PIN5CTRL, 0x09u);
    /* The other pins of the port are not the encoder driver's. */
    CHECK_EQ(PORTF.PIN0CTRL, PORT_INVEN_bm);
    CHECK_EQ(PORTF.PIN1CTRL, PORT_INVEN_bm);
    CHECK_EQ(PORTF.PIN6CTRL, PORT_INVEN_bm);
    CHECK_EQ(PORTF.PIN7CTRL, PORT_INVEN_bm);
    CHECK_EQ(PORTF.DIR, 0xC3u);
    CHECK_EQ(PORTF.DIRSET, 0);
    /* Edges seen while the pins were being configured are dropped. */
    CHECK_EQ(PORTF.INTFLAGS, ENC_PINS);
}

static void
test_encoder_left_wheel(void) {
    enc_setup(0, 0);

    enc_spin(1, 0);
    CHECK_EQ(enc_now().left, 1);
    enc_spin(3, 0); /* one full quadrature cycle is four counts */
    CHECK_EQ(enc_now().left, 4);
    enc_spin(2796, 0); /* 2800 counts: one wheel revolution with the 1:100 gearbox */
    CHECK_EQ(enc_now().left, 2800);

    enc_spin(-1, 0);
    CHECK_EQ(enc_now().left, 2799);
    enc_spin(-3299, 0); /* back through the starting point */
    CHECK_EQ(enc_now().left, -500);

    CHECK_EQ(enc_now().right, 0);
    CHECK_EQ(enc_errors(), 0);
}

static void
test_encoder_right_wheel(void) {
    enc_setup(0, 0);

    enc_spin(0, -1);
    CHECK_EQ(enc_now().right, -1);
    enc_spin(0, -1999);
    CHECK_EQ(enc_now().right, -2000);
    enc_spin(0, 2007);
    CHECK_EQ(enc_now().right, 7);

    CHECK_EQ(enc_now().left, 0);
    CHECK_EQ(enc_errors(), 0);
}

static void
test_encoder_both_wheels(void) {
    enc_setup(1, 2);

    /* Driving straight: both wheels step in the same interrupt. */
    enc_spin(1000, 1000);
    CHECK_EQ(enc_now().left, 1000);
    CHECK_EQ(enc_now().right, 1000);

    /* Turning on the spot: opposite directions and different distances. */
    enc_spin(300, -200);
    CHECK_EQ(enc_now().left, 1300);
    CHECK_EQ(enc_now().right, 800);
    enc_spin(-50, 75);
    CHECK_EQ(enc_now().left, 1250);
    CHECK_EQ(enc_now().right, 875);

    CHECK_EQ(enc_errors(), 0);
}

static void
test_encoder_starts_from_pin_state(void) {
    /*
     * Both channels of the left wheel are high at power-up and the right
     * wheel has one channel high. A driver that assumed 00 would count the
     * first left step backward and call the first right step invalid.
     */
    enc_setup(2, 1);
    enc_spin(1, 1);
    CHECK_EQ(enc_now().left, 1);
    CHECK_EQ(enc_now().right, 1);
    CHECK_EQ(enc_errors(), 0);
}

static void
test_encoder_invalid_jump(void) {
    enc_setup(0, 0);
    enc_spin(5, 7);

    /* Both channels of the left wheel change at once: an edge was missed, and the direction is unknown. */
    enc_pos_left += 2;
    enc_edge();
    CHECK_EQ(enc_errors(), 1);
    CHECK_EQ(enc_now().left, 5);
    CHECK_EQ(enc_now().right, 7);

    /* The decoder carries on from the new pin state. The next single step counts and is not another error. */
    enc_spin(1, 0);
    CHECK_EQ(enc_now().left, 6);
    CHECK_EQ(enc_errors(), 1);

    /* A bad jump on the right wheel does not cost the left wheel a good step in the same interrupt. */
    enc_pos_right += 2;
    enc_spin(1, 0);
    CHECK_EQ(enc_errors(), 2);
    CHECK_EQ(enc_now().left, 7);
    CHECK_EQ(enc_now().right, 7);

    /* Both wheels jump in one interrupt: two errors. */
    enc_pos_left -= 2;
    enc_pos_right -= 2;
    enc_edge();
    CHECK_EQ(enc_errors(), 4);
    CHECK_EQ(enc_now().left, 7);
    CHECK_EQ(enc_now().right, 7);

    CHECK_KEEPS_SREG((void) encoder_error_count());
}

static void
test_encoder_ignores_other_activity(void) {
    enc_setup(3, 0);
    enc_spin(2, -2);

    /* The handler runs again with no pin changed, which the driver's own comment says can happen. */
    enc_edge();
    enc_edge();

    /* The other four pins of PORTF move. */
    enc_other_pins = 0xC3u;
    enc_edge();
    enc_other_pins = 0x41u;
    enc_edge();
    enc_other_pins = 0;
    enc_edge();

    CHECK_EQ(enc_now().left, 2);
    CHECK_EQ(enc_now().right, -2);
    CHECK_EQ(enc_errors(), 0);

    /* And the decoder is still in step afterwards. */
    enc_other_pins = 0x82u;
    enc_spin(1, 1);
    CHECK_EQ(enc_now().left, 3);
    CHECK_EQ(enc_now().right, -1);
    CHECK_EQ(enc_errors(), 0);
}

static void
test_encoder_latch_on_control_tick(void) {
    enc_setup(0, 0);
    tick_align(); /* the next latch is ten timer interrupts away */

    enc_spin(5, -3);
    CHECK_EQ(enc_now().left, 5);
    CHECK_EQ(enc_now().right, -3);
    /* The control task still sees the counts of the last 10 ms tick. */
    CHECK_EQ(enc_latched().left, 0);
    CHECK_EQ(enc_latched().right, 0);

    /* Nine 1 ms interrupts do not latch. */
    for (int i = 0; i < 9; i++) {
        TCB0_INT_vect();
        CHECK_EQ(enc_latched().left, 0);
        CHECK_EQ(enc_latched().right, 0);
    }
    enc_spin(2, 2);

    /* The tenth does, and it takes the counts as they are at that moment. */
    TCB0_INT_vect();
    CHECK_EQ(enc_latched().left, 7);
    CHECK_EQ(enc_latched().right, -1);

    /* Later edges show in the live counts only, until the next tick. */
    enc_spin(1, -4);
    CHECK_EQ(enc_now().left, 8);
    CHECK_EQ(enc_now().right, -5);
    CHECK_EQ(enc_latched().left, 7);
    CHECK_EQ(enc_latched().right, -1);
    tick_isr(10);
    CHECK_EQ(enc_latched().left, 8);
    CHECK_EQ(enc_latched().right, -5);

    int32_t left;
    int32_t right;
    CHECK_KEEPS_SREG(encoder_get_now(&left, &right));
    CHECK_KEEPS_SREG(encoder_get_latched(&left, &right));
}

/* ---- button ---------------------------------------------------------------- */

/* SW0 pulls PB2 low. The other pins of the port keep whatever level they have. */
static void
sw0_set(bool pressed) {
    if (pressed) {
        PORTB.IN = (uint8_t) (PORTB.IN & (uint8_t) ~SW0_PIN);
    } else {
        PORTB.IN = (uint8_t) (PORTB.IN | SW0_PIN);
    }
}

/* Run button_task() for a number of 10 ms ticks and return how many presses it reported. */
static int
button_ticks(int count) {
    int stops = 0;
    for (int i = 0; i < count; i++) {
        if (button_task() == BUTTON_STOPPED) {
            stops++;
        }
    }
    return stops;
}

/*
 * The debounce state is static and button_init() does not reset it. Hold
 * the button released for long enough that the driver is back where it is
 * after reset, then unlock the motors.
 */
static void
button_setup(uint8_t other_pins) {
    fake_avr_reset();
    button_init();
    PORTB.IN = (uint8_t) (other_pins & (uint8_t) ~SW0_PIN);
    sw0_set(false);
    (void) button_ticks(10);
    motor_init();
    motor_unlock();
    clear_port_writes();
}

static void
test_button_init_registers(void) {
    fake_avr_reset();
    for (uint8_t pin = 0; pin < 8u; pin++) {
        *(&PORTB.PIN0CTRL + pin) = PORT_INVEN_bm;
    }
    PORTB.DIR = PIN0_bm | PIN3_bm | PIN4_bm; /* debug TX, LED0 and STBY are outputs */

    button_init();

    CHECK_EQ(PORTB.DIRCLR, SW0_PIN);
    /* Pull-up (0x08), because the board has none, and an interrupt on the falling edge (0x03): a press pulls the pin low. */
    CHECK_EQ(PORTB.PIN2CTRL, 0x0Bu);
    CHECK_EQ(PORTB.INTFLAGS, SW0_PIN);
    /* The neighbours on PORTB are left alone: debug UART on PB0 and PB1, LED0 on PB3, STBY on PB4. */
    CHECK_EQ(PORTB.PIN0CTRL, PORT_INVEN_bm);
    CHECK_EQ(PORTB.PIN1CTRL, PORT_INVEN_bm);
    CHECK_EQ(PORTB.PIN3CTRL, PORT_INVEN_bm);
    CHECK_EQ(PORTB.PIN4CTRL, PORT_INVEN_bm);
    CHECK_EQ(PORTB.DIR, PIN0_bm | PIN3_bm | PIN4_bm);
    CHECK_EQ(PORTB.OUTSET, 0);
    CHECK_EQ(PORTB.OUTCLR, 0);
}

static void
test_button_isr_locks(void) {
    button_setup(0);
    motor_set(600, 600);
    clear_port_writes();
    CHECK(!motor_locked());

    /*
     * The pin already reads high again, as it does when the contact bounces
     * before the handler runs. The latched flag alone must stop the robot.
     */
    PORTB.INTFLAGS = SW0_PIN;
    PORTB_PORT_vect();
    CHECK(motor_locked());
    CHECK_EQ(PORTC.OUTSET, MOT_IN_ALL);
    CHECK_EQ(PORTC.OUTCLR, 0);
    CHECK_EQ(PORTB.OUTCLR, 0); /* braked, not put in standby */

    /* From here the control loop cannot drive. */
    drive(600, 600);
    CHECK_EQ(PORTC.OUTSET, 0);
    CHECK_EQ(PORTC.OUTCLR, 0);
}

static void
test_button_isr_needs_its_flag(void) {
    button_setup(0xFFu);

    /* The handler runs with no flag set. */
    PORTB.INTFLAGS = 0;
    PORTB_PORT_vect();
    CHECK(!motor_locked());

    /* Flags of every other pin of the port, but not SW0. */
    PORTB.INTFLAGS = (uint8_t) ~SW0_PIN;
    PORTB_PORT_vect();
    CHECK(!motor_locked());
    CHECK_EQ(PORTC.OUTSET, 0);

    /* The same flags with SW0 among them. */
    PORTB.INTFLAGS = 0xFFu;
    PORTB_PORT_vect();
    CHECK(motor_locked());
}

static void
test_button_press_reported_once(void) {
    button_setup(0);

    /* A real press: the falling edge interrupt comes first and locks at once, before any debouncing. */
    sw0_set(true);
    PORTB.INTFLAGS = SW0_PIN;
    PORTB_PORT_vect();
    CHECK(motor_locked());

    /* The report follows after three ticks (30 ms) of a steady low level, not after two. */
    CHECK_EQ(button_task(), BUTTON_NONE);
    CHECK_EQ(button_task(), BUTTON_NONE);
    CHECK_EQ(button_task(), BUTTON_STOPPED);

    /* Holding the button for another second reports nothing more. */
    CHECK_EQ(button_ticks(100), 0);

    /* Neither does letting go, and letting go does not unlock. */
    sw0_set(false);
    CHECK_EQ(button_ticks(10), 0);
    CHECK(motor_locked());

    /* The next press is a new event. */
    sw0_set(true);
    CHECK_EQ(button_ticks(2), 0);
    CHECK_EQ(button_ticks(1), 1);
}

static void
test_button_bounce_ignored(void) {
    button_setup(0);

    /* Low for two ticks at a time never adds up to a press. No interrupt is run here, so only the task could lock. */
    static const uint8_t bouncing[] = {1, 1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 0};
    for (unsigned i = 0; i < sizeof bouncing; i++) {
        sw0_set(bouncing[i] != 0u);
        CHECK_EQ(button_task(), BUTTON_NONE);
    }
    CHECK(!motor_locked());

    /* A full press. */
    sw0_set(true);
    CHECK_EQ(button_ticks(3), 1);
    CHECK(motor_locked());

    /*
     * While the button is held, the contact opens for two ticks and closes
     * again. That is not a release, so it must not produce a second press.
     * The lock is cleared by hand to see whether the task sets it again.
     */
    motor_unlock();
    sw0_set(false);
    CHECK_EQ(button_ticks(2), 0);
    sw0_set(true);
    CHECK_EQ(button_ticks(10), 0);
    CHECK(!motor_locked());

    /* A release that lasts three ticks is real, and the press after it counts again. */
    sw0_set(false);
    CHECK_EQ(button_ticks(3), 0);
    sw0_set(true);
    CHECK_EQ(button_ticks(3), 1);
    CHECK(motor_locked());
}

static void
test_button_held_at_startup(void) {
    button_setup(0);
    motor_set(300, 300);
    clear_port_writes();

    /*
     * The button is down from the start, so there was no falling edge and
     * the interrupt never ran. The debounced level has to lock on its own.
     */
    sw0_set(true);
    CHECK_EQ(button_ticks(2), 0);
    CHECK(!motor_locked());
    CHECK_EQ(button_task(), BUTTON_STOPPED);
    CHECK(motor_locked());
    /* A full motor_lock(): inputs to brake and the duty to zero. */
    CHECK_EQ(PORTC.OUTSET, MOT_IN_ALL);
    CHECK_EQ(TCA0.SINGLE.CMP0BUF, 0);
    CHECK_EQ(TCA0.SINGLE.CMP1BUF, 0);
}

static void
test_button_reads_only_its_pin(void) {
    /* Every other pin of PORTB high: PB2 high is still "released". */
    button_setup(0xFFu);
    CHECK_EQ(button_ticks(10), 0);
    CHECK(!motor_locked());
    /* Only PB2 goes low. */
    sw0_set(true);
    CHECK_EQ(PORTB.IN, 0xFBu);
    CHECK_EQ(button_ticks(3), 1);

    /* Every other pin low: PB2 high is still "released", and the low neighbours are not a press. */
    button_setup(0);
    CHECK_EQ(PORTB.IN, SW0_PIN);
    CHECK_EQ(button_ticks(10), 0);
    CHECK(!motor_locked());
}

/*
 * The chip starts at 4 MHz. Every baud rate and timer period in the firmware
 * assumes 24 MHz, so the oscillator has to be switched before anything else.
 * The frequency field of OSCHFCTRLA is bits 5 to 2, and 24 MHz is code 9,
 * which makes the register value 9 << 2 = 0x24.
 */
static void
test_clock_is_set_to_24_mhz(void) {
    fake_avr_reset();
    clock_init();
    CHECK_EQ(CLKCTRL.OSCHFCTRLA, 0x24);
}

/*
 * The timer flag is not cleared by the chip when the handler runs. The
 * handler has to write a 1 to it, or it would be called again forever and
 * the main loop would never run.
 */
static void
test_timer_handler_acknowledges_its_interrupt(void) {
    fake_avr_reset();
    tick_init();
    TCB0.INTFLAGS = 0;
    TCB0_INT_vect();
    CHECK_EQ(TCB0.INTFLAGS, TCB_CAPT_bm);
}

int
main(void) {
    test_motor_init_registers();
    test_motor_enable_disable();
    test_motor_set_directions();
    test_motor_set_zero_duty();
    test_motor_set_clamps();
    test_motor_brake();
    test_motor_lock_blocks_set();
    test_motor_lock_isr();
    test_motor_unlock();
    test_motor_keeps_sreg();

    test_tick_init_registers();
    test_tick_control_period();
    test_tick_pending_saturates();
    test_tick_ms();
    test_tick_us();

    test_encoder_init_registers();
    test_encoder_left_wheel();
    test_encoder_right_wheel();
    test_encoder_both_wheels();
    test_encoder_starts_from_pin_state();
    test_encoder_invalid_jump();
    test_encoder_ignores_other_activity();
    test_encoder_latch_on_control_tick();

    test_button_init_registers();
    test_button_isr_locks();
    test_button_isr_needs_its_flag();
    test_button_press_reported_once();
    test_button_bounce_ignored();
    test_button_held_at_startup();
    test_button_reads_only_its_pin();

    test_clock_is_set_to_24_mhz();
    test_timer_handler_acknowledges_its_interrupt();
    return test_result("drv_motion");
}
