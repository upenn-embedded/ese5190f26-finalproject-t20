#include <stdint.h>
#include <string.h>

#include "cliff.h"
#include "config.h"
#include "gyro_bias.h"
#include "imu.h"
#include "test.h"
#include "twi.h"

/* An asynchronous LSM6DSOX model: a 104Hz data-ready flag is consumed once
 * when Z is read. No AVR register headers are used in this test.
 */
static twi_result_t bus_result;
static uint8_t bus_reg;
static uint8_t bus_read_count;
static uint8_t bus_value;
static uint8_t bus_data[6];
static uint32_t sensor_sequence;
static uint32_t consumed_sequence;
static bool bus_fail;
static bool wrong_id;
static bool data_stopped;
static uint8_t ctrl2;
static uint8_t ctrl3;
static int16_t gyro_raw = 80;
static int bus_transfers; /* how many transfers the driver has started */
static int bus_inits;     /* how many times the driver has set the bus up */
static int bus_delay;     /* twi_task() calls a transfer stays active before it completes */
static int bus_waited;

void
twi_init(void) {
    bus_inits++;
    bus_result = TWI_IDLE;
}

bool
twi_read_register(uint8_t address, uint8_t reg, uint8_t count, uint32_t now_ms) {
    (void) now_ms;
    CHECK_EQ(address, IMU_ADDRESS);
    CHECK(count == 1u || count == 6u);
    CHECK(bus_result != TWI_ACTIVE);
    bus_transfers++;
    bus_reg = reg;
    bus_read_count = count;
    bus_result = TWI_ACTIVE;
    return true;
}

bool
twi_write_register(uint8_t address, uint8_t reg, uint8_t value, uint32_t now_ms) {
    (void) now_ms;
    CHECK_EQ(address, IMU_ADDRESS);
    CHECK(bus_result != TWI_ACTIVE);
    bus_reg = reg;
    bus_value = value;
    bus_read_count = 0;
    bus_result = TWI_ACTIVE;
    return true;
}

void
twi_task(uint32_t now_ms) {
    if (bus_result != TWI_ACTIVE) {
        return;
    }
    if (bus_fail) {
        bus_result = TWI_FAILED;
        return;
    }
    if (bus_waited < bus_delay) {
        bus_waited++;
        return; /* still on the wire */
    }
    bus_waited = 0;
    sensor_sequence = now_ms * 104ul / 1000ul;
    if (bus_read_count != 0u) {
        if (bus_reg == 0x0fu) {
            bus_data[0] = wrong_id ? 0u : 0x6cu;
        } else if (bus_reg == 0x1eu) {
            bus_data[0] = (!data_stopped && sensor_sequence != consumed_sequence) ? 2u : 0u;
        } else if (bus_reg == 0x22u) {
            bus_data[4] = (uint8_t) gyro_raw;
            bus_data[5] = (uint8_t) ((uint16_t) gyro_raw >> 8);
            consumed_sequence = sensor_sequence;
        } else {
            CHECK(false);
        }
    } else if (bus_reg == 0x11u) {
        ctrl2 = bus_value;
    } else if (bus_reg == 0x12u) {
        ctrl3 = bus_value;
    } else {
        CHECK(false);
    }
    bus_result = TWI_DONE;
}

twi_result_t
twi_result(void) {
    return bus_result;
}

uint8_t
twi_data(uint8_t index) {
    return bus_data[index];
}

static void
test_cliff(void) {
    cliff_t s;

    /* Before the first scan nothing is known, so the very first tick already counts as stale. */
    memset(&s, 0, sizeof s);
    cliff_init(&s);
    CHECK(cliff_tick(&s));
    CHECK((s.latched_mask & CLIFF_STALE_MASK) != 0u);

    cliff_init(&s);
    CHECK(!cliff_can_clear(&s));
    for (uint8_t i = 0; i < CLIFF_COUNT; i++) {
        CHECK(!cliff_sample(&s, i, CLIFF_CLEAR_RAW));
        if (i + 1u != CLIFF_COUNT) {
            CHECK(!cliff_can_clear(&s));
        }
    }
    cliff_frame_complete(&s);
    CHECK(cliff_can_clear(&s));
    CHECK(cliff_sample(&s, 2u, CLIFF_TRIP_RAW));
    CHECK_EQ(s.latched_mask, 4u);
    CHECK(!cliff_can_clear(&s));
    CHECK(cliff_sample(&s, 2u, CLIFF_TRIP_RAW - 1u));
    CHECK(!cliff_sample(&s, 2u, CLIFF_CLEAR_RAW));
    CHECK(cliff_can_clear(&s));
    CHECK_EQ(s.latched_mask, 4u); /* recovery never clears historical latch */
    for (uint8_t i = 1; i < CLIFF_STALE_MS; i++) {
        CHECK(!cliff_tick(&s));
    }
    CHECK(cliff_tick(&s));
    CHECK(!cliff_can_clear(&s));
    CHECK((s.latched_mask & CLIFF_STALE_MASK) != 0u);
    for (uint16_t i = 0; i < 300u; i++) {
        CHECK(cliff_tick(&s));
    }
    CHECK_EQ(s.age_ms, UINT8_MAX);
    cliff_frame_complete(&s);
    CHECK(cliff_can_clear(&s));
    CHECK(!cliff_set_threshold(&s, 4u, 2000u, 1000u));
    CHECK(!cliff_set_threshold(&s, 0u, 4096u, 1000u));
    CHECK(!cliff_set_threshold(&s, 0u, 1000u, 1000u));
    CHECK(cliff_set_threshold(&s, 0u, 2000u, 1500u));
    CHECK(!cliff_can_clear(&s));
    CHECK(!cliff_sample(&s, 0u, 1500u));
    CHECK(cliff_can_clear(&s));
    CHECK(cliff_sample(&s, 0u, 2000u));
    CHECK(!cliff_sample(&s, 4u, 4095u));
}

static void
test_bias(void) {
    gyro_bias_t b;
    gyro_bias_start(&b, 0u);
    for (uint32_t t = 0; t < 2000ul; t += 10ul) {
        gyro_bias_push(&b, 80, t, true);
    }
    CHECK(!b.ready);
    gyro_bias_push(&b, 80, 2000ul, true);
    CHECK(b.ready);
    CHECK_EQ(b.bias_raw, 80);
    CHECK_EQ(gyro_bias_rate_mdps(&b, 84), 35);
    CHECK_EQ(gyro_bias_rate_mdps(&b, 76), -35);
    gyro_bias_start(&b, 0u);
    gyro_bias_push(&b, 80, 0u, true);
    gyro_bias_push(&b, 80, 3000u, true);
    CHECK(!b.ready); /* elapsed time alone is insufficient */
    gyro_bias_push(&b, 80, 3010u, false);
    CHECK_EQ(b.count, 0);
    gyro_bias_push(&b, 0, 3020u, true);
    gyro_bias_push(&b, IMU_CAL_SPREAD_RAW + 1, 3030u, true);
    CHECK_EQ(b.count, 0);
    CHECK(!b.ready);
    uint32_t start = UINT32_MAX - 1000u;
    gyro_bias_start(&b, start);
    for (uint32_t dt = 0; dt <= 2000ul; dt += 10ul) {
        gyro_bias_push(&b, -80, start + dt, true);
    }
    CHECK(b.ready);
    CHECK_EQ(b.bias_raw, -80);
    CHECK_EQ(gyro_bias_rate_mdps(&b, INT16_MAX), 287411);

    /* Starting again forgets the old bias at once, so no rate is reported from a stale value. */
    gyro_bias_start(&b, 9000u);
    CHECK(!b.ready);
    CHECK_EQ(b.bias_raw, 0);
    CHECK_EQ(gyro_bias_rate_mdps(&b, 500), 0);

    /* The two seconds count from the start time given, not from zero. */
    gyro_bias_start(&b, 5000u);
    for (uint32_t t = 5000u; t < 7000u; t += 5u) {
        gyro_bias_push(&b, 10, t, true);
    }
    CHECK(!b.ready);
    CHECK_EQ(b.count, 400);
    gyro_bias_push(&b, 10, 7000u, true);
    CHECK(b.ready);

    /*
     * The spread check uses only the samples of the current window. A first
     * window near -1000 must not make a later quiet window near zero look
     * noisy. Then a steady offset of 150 counts, which is well inside the
     * allowed spread even though 150 + 150 is above it.
     */
    gyro_bias_start(&b, 0u);
    gyro_bias_push(&b, -1000, 0u, true);
    gyro_bias_start(&b, 100u);
    for (uint32_t t = 100u; t <= 2100u; t += 10u) {
        gyro_bias_push(&b, (int16_t) ((t / 10u) % 3u), t, true);
    }
    CHECK(b.ready);
    CHECK_EQ(b.bias_raw, 1); /* the mean of 0, 1, 2 repeated, truncated */
    gyro_bias_start(&b, 0u);
    for (uint32_t t = 0u; t <= 2000u; t += 10u) {
        gyro_bias_push(&b, 150, t, true);
    }
    CHECK(b.ready);
    CHECK_EQ(b.bias_raw, 150);

    /*
     * Samples arriving far faster than the sensor can produce them would
     * overflow nothing, because the window gives up and starts again once
     * it holds 1000 samples without having lasted two seconds.
     */
    gyro_bias_start(&b, 0u);
    for (uint32_t t = 0u; t < 1000u; t++) {
        gyro_bias_push(&b, 5, t, true);
    }
    CHECK_EQ(b.count, 1000);
    CHECK(!b.ready);
    gyro_bias_push(&b, 5, 1000u, true);
    CHECK_EQ(b.count, 0);
    CHECK(!b.ready);

    /* Exactly at the allowed spread is still accepted. One count more restarts the window. */
    gyro_bias_start(&b, 0u);
    gyro_bias_push(&b, 0, 0u, true);
    gyro_bias_push(&b, IMU_CAL_SPREAD_RAW, 10u, true);
    CHECK_EQ(b.count, 2);
}

static void
run_imu(uint32_t start, uint32_t end, bool stationary) {
    for (uint32_t t = start; t < end; t++) {
        for (uint8_t pass = 0; pass < 20u; pass++) {
            imu_task(t, stationary);
        }
    }
}

static void
test_imu(void) {
    /* The sensor gets 20 ms to start up before the first transfer. */
    imu_init();
    bus_transfers = 0;
    run_imu(0u, 20u, true); /* 0 to 19 ms */
    CHECK_EQ(bus_transfers, 0);
    CHECK_EQ(imu_status()->state, IMU_STARTING);
    run_imu(20u, 21u, true);
    CHECK(bus_transfers > 0);

    imu_init();
    run_imu(0u, 2000u, true);
    CHECK_EQ(ctrl2, 0x40u);
    CHECK_EQ(ctrl3, 0x44u);
    CHECK_EQ(imu_status()->state, IMU_CALIBRATING);
    run_imu(2000u, 2300u, true);
    CHECK_EQ(imu_status()->state, IMU_READY);
    CHECK_EQ(imu_status()->bias_z, 80);
    CHECK_EQ(imu_status()->yaw_mdps, 0);
    CHECK(imu_status()->calibration_samples >= IMU_CAL_MIN_SAMPLES);
    CHECK(imu_status()->samples >= 200u && imu_status()->samples < 240u);
    gyro_raw = 84;
    run_imu(2300u, 2320u, false);
    CHECK_EQ(imu_status()->yaw_mdps, 35);
    imu_start_calibration(2320u);
    /* A restart drops the rate and the ready state immediately, before any new sample. */
    CHECK_EQ(imu_status()->state, IMU_CALIBRATING);
    CHECK_EQ(imu_status()->yaw_mdps, 0);
    CHECK_EQ(imu_status()->bias_z, 0);
    CHECK_EQ(imu_status()->calibration_samples, 0);
    run_imu(2320u, 5000u, false);
    CHECK_EQ(imu_status()->state, IMU_CALIBRATING);
    CHECK_EQ(imu_status()->calibration_samples, 0);
    run_imu(5000u, 7100u, true);
    CHECK_EQ(imu_status()->state, IMU_READY);
    data_stopped = true;
    run_imu(7100u, 7250u, true);
    CHECK_EQ(imu_status()->state, IMU_FAULT);
    CHECK_EQ(imu_status()->errors, 1); /* one fault so far, counted once */
    CHECK_EQ(imu_status()->yaw_mdps, 0);
    data_stopped = false;
    bus_fail = true;
    run_imu(7250u, 8400u, true);
    CHECK_EQ(imu_status()->state, IMU_FAULT);
    CHECK(imu_status()->errors >= 2u && imu_status()->errors < 10u); /* it retries about once a second, not in a tight loop */
    bus_fail = false;
    wrong_id = true;
    run_imu(8400u, 9500u, true);
    CHECK_EQ(imu_status()->state, IMU_FAULT);
    wrong_id = false;
    run_imu(9500u, 12800u, true);
    CHECK_EQ(imu_status()->state, IMU_READY);
}

/*
 * On the real bus a transfer takes many passes of the main loop. The driver
 * has to wait for it and must not start another one in the meantime (the
 * fake bus checks that). The result is the same as with an instant bus.
 */
static void
test_imu_waits_for_a_slow_bus(void) {
    gyro_raw = 80;
    bus_delay = 7;
    bus_waited = 0;
    imu_init();
    run_imu(20000u, 22400u, true);
    CHECK_EQ(imu_status()->state, IMU_READY);
    CHECK_EQ(imu_status()->bias_z, 80);
    CHECK_EQ(imu_status()->errors, 0);
    CHECK(imu_status()->samples >= 200u);
    bus_delay = 0;
}

/*
 * The start-up sequence in time. The driver is started at power-up, when
 * the millisecond clock reads zero: 20 ms for the sensor to boot, the
 * identity check and two configuration writes, then 100 ms for the gyro to
 * settle. Only then does calibration start, with an empty sample count.
 */
static void
test_imu_start_up_timing(void) {
    gyro_raw = 80;
    bus_inits = 0;
    ctrl2 = 0;
    imu_init();
    CHECK_EQ(bus_inits, 1); /* the driver sets the bus up itself */
    CHECK_EQ(imu_status()->state, IMU_STARTING);
    run_imu(0u, 115u, true);
    CHECK_EQ(imu_status()->state, IMU_STARTING);
    CHECK_EQ(ctrl2, 0x40u); /* the gyro was configured well before the settling time is over */
    CHECK_EQ(imu_status()->samples, 0);
    run_imu(115u, 130u, true);
    CHECK_EQ(imu_status()->state, IMU_CALIBRATING);
    CHECK(imu_status()->calibration_samples <= 2u);
}

/*
 * The data-ready flag is polled every 2 ms, and the six data bytes are read
 * only when it is set. One second therefore holds about 500 status reads
 * and 104 data reads. Far more would starve the main loop, and far fewer
 * would miss samples of the 104 Hz gyro.
 */
static void
test_imu_poll_rate(void) {
    imu_init();
    run_imu(50000u, 52500u, true);
    CHECK_EQ(imu_status()->state, IMU_READY);
    int before = bus_transfers;
    uint16_t samples_before = imu_status()->samples;
    run_imu(52500u, 53500u, true);
    int transfers = bus_transfers - before;
    int samples = imu_status()->samples - samples_before;
    CHECK(transfers >= 450 && transfers <= 700);
    CHECK(samples >= 102 && samples <= 106);
}

/*
 * After a failure the driver leaves the bus alone for a second, sets it up
 * again and starts over. It must not hammer a dead bus in a tight loop, and
 * it must come back by itself once the sensor answers again.
 */
static void
test_imu_retries_once_a_second(void) {
    gyro_raw = 80;
    imu_init();
    run_imu(60000u, 62400u, true);
    CHECK_EQ(imu_status()->state, IMU_READY);
    gyro_raw = 84;
    run_imu(62400u, 62420u, true);
    CHECK_EQ(imu_status()->yaw_mdps, 35); /* turning: 4 counts * 8.75 mdps */

    bus_fail = true;
    run_imu(62420u, 62440u, true);
    CHECK_EQ(imu_status()->state, IMU_FAULT);
    CHECK_EQ(imu_status()->errors, 1);
    CHECK_EQ(imu_status()->yaw_mdps, 0); /* a rate from a sensor that stopped answering is not reported */

    /* For the rest of that second: silence. */
    int transfers = bus_transfers;
    int inits = bus_inits;
    run_imu(62440u, 63300u, true);
    CHECK_EQ(bus_transfers, transfers);
    CHECK_EQ(bus_inits, inits);
    CHECK_EQ(imu_status()->errors, 1);

    /* Then one fresh attempt, which fails again while the bus is still dead. */
    run_imu(63300u, 63600u, true);
    CHECK_EQ(bus_inits, inits + 1);
    CHECK_EQ(bus_transfers, transfers + 1);
    CHECK_EQ(imu_status()->errors, 2);
    CHECK_EQ(imu_status()->state, IMU_FAULT);

    /*
     * The sensor comes back. The next attempt, a second after the last
     * failure, succeeds, and while the gyro settles the state reads
     * "starting", not "fault". Then the driver calibrates again from the start.
     */
    bus_fail = false;
    gyro_raw = 80;
    run_imu(63600u, 64480u, true);
    CHECK_EQ(imu_status()->state, IMU_STARTING);
    CHECK_EQ(bus_inits, inits + 2);
    run_imu(64480u, 64700u, true);
    CHECK_EQ(imu_status()->state, IMU_CALIBRATING);
    CHECK_EQ(imu_status()->errors, 2);
    run_imu(64700u, 67000u, true);
    CHECK_EQ(imu_status()->state, IMU_READY);
    CHECK_EQ(imu_status()->bias_z, 80);
}

int
main(void) {
    test_cliff();
    test_bias();
    test_imu();
    test_imu_waits_for_a_slow_bus();
    test_imu_start_up_timing();
    test_imu_poll_rate();
    test_imu_retries_once_a_second();
    return test_result("sensors");
}
