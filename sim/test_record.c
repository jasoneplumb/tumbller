/*
 * Tests of the flight recorder's encoding and ring (core/record.c).
 */
#include <math.h>
#include <stdio.h>

#include "../core/record.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

#define DEG (3.14159265f / 180.0f)

static void test_round_trip(void)
{
    printf("round_trip\n");
    const tb_state_t state = {.tilt = 12.3f * DEG, .wheel_vel = -4.62f, .yaw_rate = 3.0f};
    const tb_record_sample_t s = tb_record_encode(&state, 5.93f, 4, true, 2);

    CHECK(sizeof s == 5);
    CHECK(tb_record_tilt_cdeg(&s) == 1250);    /* to the nearest 0.5 deg */
    CHECK(tb_record_wheel_crad_s(&s) == -460); /* nearest 0.1 rad/s */
    CHECK(tb_record_yaw_crad_s(&s) == 300);
    CHECK(tb_record_drive_mv(&s) == 5950); /* nearest 50 mV */
    CHECK(tb_record_wander(&s) == 4 && tb_record_armed(&s) && tb_record_mode(&s) == 2);

    const tb_record_sample_t idle = tb_record_encode(&state, 0.0f, 0, false, 0);
    CHECK(tb_record_wander(&idle) == 0 && !tb_record_armed(&idle) && tb_record_mode(&idle) == 0);
}

static void test_saturates(void)
{
    printf("saturates\n");
    const tb_state_t lying = {.tilt = 90.0f * DEG, .wheel_vel = -30.0f, .yaw_rate = 1e30f};
    const tb_record_sample_t s = tb_record_encode(&lying, -12.0f, 1, false, 2);

    CHECK(tb_record_tilt_cdeg(&s) == 6350);
    CHECK(tb_record_wheel_crad_s(&s) == -1270);
    CHECK(tb_record_yaw_crad_s(&s) == 635);
    CHECK(tb_record_drive_mv(&s) == -6350);

    const tb_state_t bad = {.tilt = NAN};
    const tb_record_sample_t n = tb_record_encode(&bad, 0.0f, 0, false, 0);
    CHECK(tb_record_tilt_cdeg(&n) == 0);
}

static void test_ring_keeps_the_newest(void)
{
    printf("ring_keeps_the_newest\n");
    tb_record_t r;
    tb_record_clear(&r);
    CHECK(r.count == 0);

    for (int i = 0; i < 30; i++) {
        const tb_state_t state = {.wheel_vel = (float)i * 0.1f};
        const tb_record_sample_t s = tb_record_encode(&state, 0.0f, 0, false, 0);
        tb_record_push(&r, &s);
    }
    CHECK(r.count == 30);
    CHECK(tb_record_at(&r, 0)->wheel_vel == 0 && tb_record_at(&r, 29)->wheel_vel == 29);

    for (int i = 30; i < TB_RECORD_LEN + 50; i++) {
        const tb_state_t state = {.wheel_vel = (float)(i % 120) * 0.1f};
        const tb_record_sample_t s = tb_record_encode(&state, 0.0f, 0, false, 0);
        tb_record_push(&r, &s);
    }
    CHECK(r.count == TB_RECORD_LEN);
    /* Oldest first: samples 50..129 of the 130 pushed. */
    for (uint8_t i = 0; i < TB_RECORD_LEN; i++) {
        CHECK(tb_record_at(&r, i)->wheel_vel == (int8_t)((50 + i) % 120));
    }
}

int main(void)
{
    test_round_trip();
    test_saturates();
    test_ring_keeps_the_newest();

    printf("%s\n", failures ? "FAILED" : "all record tests passed");
    return failures ? 1 : 0;
}
