#include <stdint.h>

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

void
twi_init(void) {
    bus_result = TWI_IDLE;
}

bool
twi_read_register(uint8_t address, uint8_t reg, uint8_t count, uint32_t now_ms) {
    (void) now_ms;
    CHECK_EQ(address, IMU_ADDRESS);
    CHECK(count == 1u || count == 6u);
    CHECK(bus_result != TWI_ACTIVE);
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
    run_imu(2320u, 5000u, false);
    CHECK_EQ(imu_status()->state, IMU_CALIBRATING);
    CHECK_EQ(imu_status()->calibration_samples, 0);
    run_imu(5000u, 7100u, true);
    CHECK_EQ(imu_status()->state, IMU_READY);
    data_stopped = true;
    run_imu(7100u, 7250u, true);
    CHECK_EQ(imu_status()->state, IMU_FAULT);
    CHECK(imu_status()->errors > 0u);
    CHECK_EQ(imu_status()->yaw_mdps, 0);
    data_stopped = false;
    bus_fail = true;
    run_imu(7250u, 8400u, true);
    CHECK_EQ(imu_status()->state, IMU_FAULT);
    bus_fail = false;
    wrong_id = true;
    run_imu(8400u, 9500u, true);
    CHECK_EQ(imu_status()->state, IMU_FAULT);
    wrong_id = false;
    run_imu(9500u, 12800u, true);
    CHECK_EQ(imu_status()->state, IMU_READY);
}

int
main(void) {
    test_cliff();
    test_bias();
    test_imu();
    return test_result("sensors");
}
