/*
 * Tests of the link watchdog (core/link.c): its timing on its own, and the
 * firmware's response to a lost link (fw/main.c) in closed loop against the
 * plant model: a wander in progress ends and the robot keeps balancing.
 */
#include <stdio.h>

#include "../core/link.h"
#include "../core/wander.h"
#include "rig.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

#define TIMEOUT 100 /* 0.5 s, the host tool's */

/* Periods until the watchdog first fires, or -1 within `limit`. */
static int periods_to_loss(tb_link_t *l, int limit)
{
    for (int i = 1; i <= limit; i++) {
        if (tb_link_step(l)) {
            return i;
        }
    }
    return -1;
}

static void test_off_by_default(void)
{
    printf("off_by_default\n");
    tb_link_t l = {0}; /* as the firmware starts */
    CHECK(periods_to_loss(&l, 100000) == -1);

    tb_link_init(&l, TIMEOUT);
    tb_link_init(&l, 0); /* turned off again */
    CHECK(periods_to_loss(&l, 100000) == -1);
}

static void test_fires_once_per_loss(void)
{
    printf("fires_once_per_loss\n");
    tb_link_t l;
    tb_link_init(&l, TIMEOUT);

    CHECK(periods_to_loss(&l, 1000) == TIMEOUT);
    CHECK(l.lost);
    CHECK(periods_to_loss(&l, 1000) == -1); /* stays lost, quietly */

    tb_link_heard(&l);
    CHECK(!l.lost);
    CHECK(periods_to_loss(&l, 1000) == TIMEOUT); /* and can be lost again */
}

static void test_lines_in_time_keep_it(void)
{
    printf("lines_in_time_keep_it\n");
    tb_link_t l;
    tb_link_init(&l, TIMEOUT);

    for (int i = 0; i < 50; i++) {
        CHECK(periods_to_loss(&l, TIMEOUT - 1) == -1);
        tb_link_heard(&l);
    }
    CHECK(!l.lost);
}

/* Wandering under a heartbeat every 0.1 s, which stops at 4 s. As in the
 * firmware, the loss ends the wander and zeroes the setpoint: the robot
 * stays upright and comes to rest within a short distance. With a phone on
 * top (plant_add_phone). */
static void test_closed_loop_loss_ends_wander(void)
{
    printf("closed_loop_loss_ends_wander\n");
    rig_t rig;
    rig_init(&rig, 0.0);
    /* As the default gains expect (#21). Without the phone they let it creep
     * about 10 cm in the last second after the loss. */
    plant_add_phone(&rig.plant.p, PHONE_HEIGHT);
    const double r = rig.plant.p.r_wheel;
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    tb_link_t l;
    bool wandering = true;
    double lost_at = -1.0, lost_x = 0.0, late_x = 0.0;

    tb_wander_init(&w, 77);
    for (int i = 0; i < 400; i++) {
        rig_step(&rig, 0.0, 0.0);
    }
    CHECK(rig.loop.armed);
    tb_link_init(&l, TIMEOUT);

    const double quiet_from = rig.t + 4.0;
    int period = 0;
    while (rig.t < quiet_from + 4.0) {
        if (rig.t < quiet_from && period++ % 20 == 0) {
            tb_link_heard(&l);
        }
        if (tb_link_step(&l)) {
            wandering = false;
            sp = (tb_setpoint_t){0};
            lost_at = rig.t;
            lost_x = rig.plant.s.x;
        }
        if (wandering) {
            tb_wander_step(&w, &rig.loop.state, &rig.loop.target, &rig.cmd, 0.0f, 0U,
                           (float)CONTROL_DT, &sp);
        }
        rig_step(&rig, (double)sp.wheel_vel * r, (double)sp.yaw_rate);
        if (rig.t <= quiet_from + 3.0) {
            late_x = rig.plant.s.x;
        }
    }

    /* The last heartbeat was up to 0.1 s before the quiet began. */
    printf("  lost %.3f s into the quiet, rolled %.3f m after, %.3f m in the last second\n",
           lost_at - quiet_from, rig.plant.s.x - lost_x, rig.plant.s.x - late_x);
    CHECK(lost_at > quiet_from + 0.5 - 0.1 - CONTROL_DT && lost_at < quiet_from + 0.5);
    CHECK(lost_x > 0.5); /* it was wandering forward when it was lost */
    CHECK(rig.loop.armed);
    CHECK(rig.max_tilt < 15.0 * DEG);
    CHECK(rig.plant.s.x - lost_x < 0.25);
    CHECK(fabs(rig.plant.s.x - late_x) < 0.05); /* holding its place */
    CHECK(sp.wheel_vel == 0.0f && sp.yaw_rate == 0.0f);
}

static void test_link_rate(void)
{
    printf("link_rate\n");
    CHECK(tb_link_baud(0xFF) == TB_LINK_FAST_BAUD); /* erased EEPROM */
    CHECK(tb_link_baud(0x00) == TB_LINK_FAST_BAUD);
    CHECK(tb_link_baud(0x5A) == TB_LINK_FAST_BAUD); /* another flag's value */
    CHECK(tb_link_baud(tb_link_rate_byte(true)) == TB_LINK_SLOW_BAUD);
    CHECK(tb_link_baud(tb_link_rate_byte(false)) == TB_LINK_FAST_BAUD);

    /* The power-up report period, 5 a second, fits both rates. */
    CHECK(tb_link_report_fits(TB_LINK_SLOW_BAUD, 40));
    CHECK(tb_link_report_fits(TB_LINK_FAST_BAUD, 40));
    /* 20 a second fits only the fast one. */
    CHECK(!tb_link_report_fits(TB_LINK_SLOW_BAUD, 10));
    CHECK(tb_link_report_fits(TB_LINK_FAST_BAUD, 10));
    CHECK(!tb_link_report_fits(TB_LINK_SLOW_BAUD, 39));
}

int main(void)
{
    test_link_rate();
    test_off_by_default();
    test_fires_once_per_loss();
    test_lines_in_time_keep_it();
    test_closed_loop_loss_ends_wander();

    printf("%s\n", failures ? "FAILED" : "all link tests passed");
    return failures ? 1 : 0;
}
