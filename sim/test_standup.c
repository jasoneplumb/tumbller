/*
 * Standing up by itself (core/control.h, tb_loop_step): from a lean resting
 * on a stand, the loop arms there and drives the body up, then balances. The
 * plant model's rest (sim/plant.h) is the stand.
 */
#include <math.h>
#include <stdio.h>

#include "rig.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

/* The firmware's limits (fw/main.c), resting at `rest_deg`: positive on a
 * stand in front, negative on one behind. */
static void standup_rig(rig_t *rig, double rest_deg, double vbat, float v_max)
{
    rig_init(rig, rest_deg);
    rig->plant.p.vbat = vbat;
    if (rest_deg > 0.0) {
        rig->plant.p.rest_front = rest_deg * DEG;
    } else {
        rig->plant.p.rest_back = -rest_deg * DEG;
    }
    tb_limits_t *lim = &rig->loop.limits;
    lim->tilt_rearm = (float)(8.0 * DEG);
    lim->v_max = v_max;
    lim->rest_min = TB_REST_MIN;
    lim->rest_max = TB_REST_MAX;
    lim->rest_rate = TB_REST_RATE;
    lim->rest_time = TB_REST_TIME;
    lim->standup_time = TB_STANDUP_TIME;
    lim->standup_v_min = TB_STANDUP_V_MIN;
    lim->standup_clear = TB_STANDUP_CLEAR;
    lim->standup_clear_vel = TB_STANDUP_CLEAR_VEL;
}

typedef struct {
    double armed_at;   /* s, when it armed; negative if it never did */
    double up_at;      /* s, when the stand-up ended upright; negative if not */
    double overshoot;  /* largest true lean past upright, away from the rest, rad */
    double saturated;  /* longest the loop counted the output at the limit, s */
    double standing_volts; /* |command| in the first period of a stand-up, V */
    double voltage;    /* largest |command|, V */
} watch_t;

static void run(rig_t *rig, double seconds, double rest_deg, watch_t *w)
{
    const double end = rig->t + seconds;
    const double away = rest_deg > 0.0 ? -1.0 : 1.0;

    while (rig->t < end - 0.5 * CONTROL_DT) {
        const bool was_standing = rig->loop.standup > 0.0f;
        rig_step(rig, 0.0, 0.0);
        if (rig->loop.armed && w->armed_at < 0.0) {
            w->armed_at = rig->t;
        }
        if (was_standing && tb_loop_upright(&rig->loop)) {
            w->up_at = rig->t;
        }
        if (w->armed_at >= 0.0) {
            w->overshoot = fmax(w->overshoot, away * rig->plant.s.theta);
        }
        w->saturated = fmax(w->saturated, (double)rig->loop.saturated);
        if (!was_standing && rig->loop.standup > 0.0f) {
            w->standing_volts = fabs((double)rig->cmd.left);
        }
        w->voltage = fmax(w->voltage, fabs((double)rig->cmd.left));
    }
}

static void watch_init(watch_t *w)
{
    *w = (watch_t){.armed_at = -1.0, .up_at = -1.0};
}

/* From each rest in the window, forward and back, with the battery full and
 * low: it waits to be still for rest_time, stands within standup_time, swings
 * past upright well short of the cutoff, and is balancing 3 s later. From
 * 12 deg up the stand-up starts at the voltage limit (from 10 the controller
 * asks for 4.6 to 4.8 V, and is up in 0.03 s); catching the swing past upright may
 * reach it too, but never for the firmware's 0.5 s stop. */
static void test_stands_up_from_rest(void)
{
    /* From 10 deg, where the window starts now, as on the robot's lengthened
     * back stand. */
    static const double rests[] = {10.0, 13.0, 16.0, 20.0, 24.0,
                                   -10.0, -13.0, -16.0, -20.0, -24.0};
    static const double vbats[] = {8.1, 6.2};

    printf("stands_up_from_rest\n");
    for (unsigned b = 0; b < sizeof vbats / sizeof vbats[0]; b++) {
        for (unsigned i = 0; i < sizeof rests / sizeof rests[0]; i++) {
            rig_t rig;
            watch_t w;
            standup_rig(&rig, rests[i], vbats[b], 6.0f);
            watch_init(&w);
            run(&rig, 5.0, rests[i], &w);

            const double t_rest = (double)TB_REST_TIME;
            const bool ok = w.armed_at >= t_rest && w.armed_at < t_rest + 0.1
                && w.up_at > w.armed_at && w.up_at - w.armed_at <= (double)TB_STANDUP_TIME
                && w.overshoot < 25.0 * DEG && w.saturated < 0.3
                && (fabs(rests[i]) < 12.0 || w.standing_volts >= 0.95 * 6.0)
                && rig.loop.armed && !rig.loop.standup_spent
                && fabs(rig.plant.s.theta) < 3.0 * DEG && fabs(rig.plant.s.x) < 0.5;
            if (!ok) {
                printf("  rest %.0f deg, battery %.1f V: armed %.2f s, up %.2f s, past upright %.1f deg, "
                       "standing %.2f V, saturated %.2f s, tilt %.1f deg, x %.2f m\n",
                       rests[i], vbats[b], w.armed_at, w.up_at, w.overshoot / DEG,
                       w.standing_volts, w.saturated,
                       rig.plant.s.theta / DEG, rig.plant.s.x);
            }
            CHECK(ok);
        }
    }
}

/* How far the body is from a stand that stays put (plant_rest_lean), m:
 * horizontally, at the height it touches. */
static double stand_clearance(const plant_t *pl, double rest_deg)
{
    const plant_params_t *p = &pl->p;
    const double side = rest_deg > 0.0 ? 1.0 : -1.0;
    const double stand = p->rest_x + side * p->rest_height * sin(fabs(rest_deg) * DEG);
    return side * (stand - (pl->s.x + p->rest_height * sin(pl->s.theta)));
}

/* With the stand left in place: once up, it moves 3.5 rad of wheel
 * travel off, about 11 cm, and from 3 s after `stood up` stays 5 cm or more
 * clear of the stand, without touching it again after `stood up`. The stand is a prop touching the body `height` above the
 * axle: through the rise it is the model's usual stand (sim/plant.h), and
 * then it is left where the body's contact point got furthest toward it, as
 * if shoved there, and stays put from once the body, up, draws back from it. */
static void test_moves_clear_of_the_stand(void)
{
    static const double rests[] = {13.0, 16.0, 20.0, 24.0, -13.0, -16.0, -20.0, -24.0};
    static const double vbats[] = {8.1, 6.2};
    const double height = 0.15; /* m, a guess at where a prop would touch */

    printf("moves_clear_of_the_stand\n");
    for (unsigned b = 0; b < sizeof vbats / sizeof vbats[0]; b++) {
        for (unsigned i = 0; i < sizeof rests / sizeof rests[0]; i++) {
            const double side = rests[i] > 0.0 ? 1.0 : -1.0;
            double clearance[2] = {0.0, 0.0};
            for (int moving = 0; moving <= 1; moving++) {
                rig_t rig;
                watch_t w;
                plant_params_t *p = &rig.plant.p;
                standup_rig(&rig, rests[i], vbats[b], 6.0f);
                if (!moving) {
                    rig.loop.limits.standup_clear = 0.0f;
                }
                watch_init(&w);
                bool touched = false;
                double furthest = -HUGE_VAL, nearest = HUGE_VAL;
                while (rig.t < 6.0) {
                    run(&rig, CONTROL_DT, rests[i], &w);
                    const double contact = rig.plant.s.x + height * sin(rig.plant.s.theta);
                    if (!(p->rest_height > 0.0)) {
                        furthest = fmax(furthest, side * contact);
                        if (w.up_at < 0.0 || side * contact > furthest - 0.001) {
                            continue;
                        }
                        /* Up, and the body is drawing back from the stand. */
                        p->rest_height = height;
                        p->rest_x = side * furthest - side * height * sin(fabs(rests[i]) * DEG);
                    }
                    touched |= rig.plant.touching;
                    if (rig.t > w.up_at + 3.0) {
                        nearest = fmin(nearest, stand_clearance(&rig.plant, rests[i]));
                    }
                }
                clearance[moving] = nearest;
                /* The stand was left, and the clearance measured. Moving off,
                 * the model gives 11 to 21 cm (docs/behaviour.md), the check
                 * 10. */
                const bool ok = w.up_at > 0.0 && rig.loop.clear == 0.0f
                    && fabs(rig.plant.s.theta) < 3.0 * DEG && p->rest_height > 0.0
                    && isfinite(nearest) && (!moving || (!touched && nearest >= 0.10));
                if (!ok) {
                    printf("  rest %.0f deg, battery %.1f V, %s: up %.2f s, touched %d, "
                           "nearest %.3f m, tilt %.1f deg, x %.3f m\n",
                           rests[i], vbats[b], moving ? "moving off" : "holding", w.up_at,
                           touched, nearest, rig.plant.s.theta / DEG, rig.plant.s.x);
                }
                CHECK(ok);
            }
            /* The move is what clears it: holding where it armed, it stays
             * nearer, often under the 10 cm the move is held to above. On the
             * default gains (#21) the move adds 2.7 to 10 cm across the noise
             * seeds, the least from the steepest rests, where holding
             * already leaves it 10 to 14 cm clear. */
            CHECK(clearance[1] - clearance[0] > 0.02);
        }
    }
}

/* A drive started while it moves off takes over: the rest of the move is
 * dropped. */
static void test_drive_takes_over_the_move(void)
{
    rig_t rig;
    watch_t w;

    printf("drive_takes_over_the_move\n");
    standup_rig(&rig, 20.0, 7.8, 6.0f);
    watch_init(&w);
    while (w.up_at < 0.0 && rig.t < 3.0) {
        run(&rig, CONTROL_DT, 20.0, &w);
    }
    CHECK(w.up_at > 0.0 && rig.loop.clear < 0.0f);
    run(&rig, 0.2, 20.0, &w);
    CHECK(rig.loop.clear < 0.0f && rig.loop.target.wheel_vel < 0.0f);
    rig_step(&rig, 0.1, 0.0);
    CHECK(rig.loop.clear == 0.0f);
    for (int i = 0; i < 200; i++) {
        rig_step(&rig, 0.1, 0.0);
    }
    CHECK(fabs((double)rig.loop.target.wheel_vel - 0.1 / rig.plant.p.r_wheel) < 1e-3);
}

/* Lying still on the stand, it does nothing until rest_time has passed. */
static void test_waits_for_rest_time(void)
{
    rig_t rig;
    watch_t w;

    printf("waits_for_rest_time\n");
    standup_rig(&rig, 20.0, 7.8, 6.0f);
    watch_init(&w);
    run(&rig, (double)TB_REST_TIME - 0.05, 20.0, &w);
    CHECK(w.armed_at < 0.0 && w.voltage == 0.0);

    /* Nudged before it starts: the wait begins again. */
    rig.plant.s.theta_dot = -0.5;
    run(&rig, 0.5, 20.0, &w);
    CHECK(w.armed_at < 0.0);
    run(&rig, (double)TB_REST_TIME, 20.0, &w);
    CHECK(w.armed_at > 0.0);
}

/* Outside the window, or with less than standup_v_min to drive it, it stays
 * off: lying on the ground after a fall, or beyond the window, or with the
 * voltage limit at the firmware's default or a flat battery. The window
 * starts inside the re-arm window, so nothing short of upright is
 * outside both. */
static void test_stays_off_unless_it_can_stand(void)
{
    static const struct {
        double rest_deg, vbat;
        float v_max;
    } cases[] = {
        {70.0, 7.8, 6.0f}, {-68.0, 7.8, 6.0f}, {30.0, 7.8, 6.0f}, {-28.0, 7.8, 6.0f},
        {20.0, 7.8, 3.0f}, {20.0, 5.8, 6.0f},
    };

    printf("stays_off_unless_it_can_stand\n");
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        rig_t rig;
        watch_t w;
        standup_rig(&rig, cases[i].rest_deg, cases[i].vbat, cases[i].v_max);
        watch_init(&w);
        run(&rig, 4.0, cases[i].rest_deg, &w);
        if (w.armed_at >= 0.0 || w.voltage != 0.0) {
            printf("  case %u armed at %.2f s\n", i, w.armed_at);
        }
        CHECK(w.armed_at < 0.0 && w.voltage == 0.0);
    }
}

/* An attempt that does not come up in time ends with the motors off, and is
 * not tried again until the robot has been armed by hand. */
static void test_gives_up_once(void)
{
    rig_t rig;
    watch_t w;

    printf("gives_up_once\n");
    standup_rig(&rig, 24.0, 7.8, 6.0f);
    rig.loop.limits.standup_time = 0.05f; /* too short to come up */
    watch_init(&w);
    run(&rig, 2.0, 24.0, &w);
    CHECK(w.armed_at > 0.0 && w.up_at < 0.0);
    CHECK(!rig.loop.armed && rig.loop.standup == 0.0f && rig.loop.standup_spent);
    CHECK(rig.cmd.left == 0.0f && rig.cmd.right == 0.0f);

    /* Back on its stand and still: no second attempt. */
    rig.plant.s.theta = 24.0 * DEG;
    rig.plant.s.theta_dot = 0.0;
    watch_init(&w);
    run(&rig, 3.0, 24.0, &w);
    CHECK(w.armed_at < 0.0);

    /* Held upright by hand until it arms, it balances as before, and may
     * stand up again. */
    rig.plant.p.rest_front = 0.0;
    for (int i = 0; i < 400 && !rig.loop.armed; i++) {
        rig.plant.s.theta = 0.0;
        rig.plant.s.theta_dot = 0.0;
        rig_step(&rig, 0.0, 0.0);
    }
    run(&rig, 2.0, 24.0, &w);
    CHECK(rig.loop.armed && !rig.loop.standup_spent);
    CHECK(fabs(rig.plant.s.theta) < 3.0 * DEG);
}

/* While it stands up the loop is armed but not upright, so the firmware does
 * not let a drive or a wander start until it is up. */
static void test_not_upright_until_up(void)
{
    rig_t rig;
    watch_t w;
    bool standing_seen = false, upright_while_standing = false;

    printf("not_upright_until_up\n");
    standup_rig(&rig, 20.0, 7.8, 6.0f);
    watch_init(&w);
    for (int i = 0; i < 400; i++) {
        run(&rig, CONTROL_DT, 20.0, &w);
        if (rig.loop.standup > 0.0f) {
            standing_seen = true;
            upright_while_standing |= tb_loop_upright(&rig.loop);
            CHECK(rig.loop.armed);
        }
    }
    CHECK(standing_seen && !upright_while_standing);
    CHECK(tb_loop_upright(&rig.loop));
}

/* A fall that comes to rest in the window, as one log shows
 * (docs/behaviour.md, "Standing up"), is not taken for a stand: it waits to
 * be held upright. */
static void test_no_stand_up_after_a_fall(void)
{
    rig_t rig;
    watch_t w;

    printf("no_stand_up_after_a_fall\n");
    standup_rig(&rig, 20.0, 7.8, 6.0f);
    rig.plant.p.rest_front = 0.0;
    for (int i = 0; i < 400 && !rig.loop.armed; i++) { /* held upright */
        rig.plant.s.theta = 0.0;
        rig.plant.s.theta_dot = 0.0;
        rig_step(&rig, 0.0, 0.0);
    }
    run(&rig, 1.0, 20.0, &w);
    CHECK(tb_loop_upright(&rig.loop));

    rig.plant.s.theta_dot += 12.0; /* knocked over, past the cutoff */
    run(&rig, 0.5, 20.0, &w);
    CHECK(!rig.loop.armed && rig.loop.standup_spent);

    /* Then it comes to rest at 20 degrees, as if picked up and set down. */
    rig.plant.p.rest_front = 20.0 * DEG;
    rig.plant.s.theta = 20.0 * DEG;
    rig.plant.s.theta_dot = 0.0;
    watch_init(&w);
    run(&rig, 4.0, 20.0, &w);
    CHECK(w.armed_at < 0.0 && w.voltage == 0.0);
}

int main(void)
{
    test_stands_up_from_rest();
    test_moves_clear_of_the_stand();
    test_drive_takes_over_the_move();
    test_waits_for_rest_time();
    test_stays_off_unless_it_can_stand();
    test_gives_up_once();
    test_not_upright_until_up();
    test_no_stand_up_after_a_fall();

    printf("%s\n", failures ? "FAILED" : "all tests passed");
    return failures ? 1 : 0;
}
