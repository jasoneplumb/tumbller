/*
 * Closed-loop simulation tests: the control core running against the plant
 * model at the real control rate.
 *
 * Usage: test_balance [trace.csv]
 */
#include <math.h>
#include <stdio.h>

#include "../core/wander.h"
#include "rig.h"

static FILE *trace;
static const char *current_test;
static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static void begin(const char *name)
{
    current_test = name;
    printf("%s\n", name);
}

/* Setpoints are given in m/s and rad/s. */
static void rig_run(rig_t *rig, double seconds, double speed, double yaw_rate)
{
    const double end = rig->t + seconds;

    rig->max_tilt = 0.0;
    while (rig->t < end - 0.5 * CONTROL_DT) {
        rig_step(rig, speed, yaw_rate);

        const plant_state_t *s = &rig->plant.s;
        if (trace) {
            fprintf(trace, "%s,%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%s\n",
                    current_test, rig->t, s->theta, (double)rig->loop.state.tilt,
                    s->x, s->x_dot, s->psi_dot, (double)rig->cmd.left,
                    (double)rig->cmd.right, rig->table[rig->loop.active]->name);
        }
    }
}

static void test_recovers_from_initial_tilt(void)
{
    rig_t rig;
    begin("recovers_from_initial_tilt");
    rig_init(&rig, 8.0);
    rig_run(&rig, 4.0, 0.0, 0.0);
    CHECK(rig.loop.armed);

    /* Settled: upright, nearly stationary, and it has not wandered off.
     * Standing, the model rocks by up to about 2 degrees and 0.08 m/s as its
     * wheels stick and slip (the robot by about 1.4 degrees), so the bounds
     * allow for that and the speed is a mean over the 2 s. */
    const double x0 = rig.plant.s.x;
    rig_run(&rig, 2.0, 0.0, 0.0);
    CHECK(rig.max_tilt < 2.5 * DEG);
    CHECK(fabs(rig.plant.s.x - x0) / 2.0 < 0.05);
    CHECK(fabs(rig.plant.s.x) < 0.5);
}

static void test_rejects_push(void)
{
    rig_t rig;
    begin("rejects_push");
    rig_init(&rig, 0.0);
    rig_run(&rig, 2.0, 0.0, 0.0);

    rig.plant.s.theta_dot += 1.0; /* a shove on the top of the body, rad/s */
    rig_run(&rig, 3.0, 0.0, 0.0);
    CHECK(rig.loop.armed);
    CHECK(rig.max_tilt < 20.0 * DEG);

    rig_run(&rig, 2.0, 0.0, 0.0);
    CHECK(rig.max_tilt < 2.5 * DEG); /* back to the steady rocking */
}

static void test_tracks_speed(void)
{
    rig_t rig;
    begin("tracks_speed");
    rig_init(&rig, 0.0);
    rig_run(&rig, 2.0, 0.0, 0.0);
    rig_run(&rig, 4.0, 0.3, 0.0);

    const double x0 = rig.plant.s.x;
    rig_run(&rig, 2.0, 0.3, 0.0);
    const double mean_speed = (rig.plant.s.x - x0) / 2.0;
    CHECK(rig.loop.armed);
    CHECK(fabs(mean_speed - 0.3) < 0.03);
}

/* The largest the saturation count reaches (`saturated`). */
static double run_watching_saturation(rig_t *rig, double seconds, double speed, bool hold_tilt)
{
    const double end = rig->t + seconds;
    const double tilt = rig->plant.s.theta;
    double longest = 0.0;

    while (rig->t < end - 0.5 * CONTROL_DT) {
        rig_step(rig, speed, 0.0);
        if (hold_tilt) { /* held by hand: the body does not respond */
            rig->plant.s.theta = tilt;
            rig->plant.s.theta_dot = 0.0;
        }
        longest = fmax(longest, (double)rig->loop.saturated);
    }
    return longest;
}

static void test_measures_saturation(void)
{
    rig_t rig;
    begin("measures_saturation");
    rig_init(&rig, 0.0);
    rig.loop.limits.v_max = 6.0f;

    /* Balancing and driving at the wander speed: never pinned for long. */
    CHECK(run_watching_saturation(&rig, 2.0, 0.0, false) < 0.05);
    CHECK(run_watching_saturation(&rig, 6.0, 0.15, false) < 0.1);
    CHECK(rig.loop.armed);

    /* Held at a 5 degree lean, the controller drives the wheels to the limit
     * and keeps them there, past the firmware's 0.5 s. */
    rig.plant.s.theta = 5.0 * DEG;
    CHECK(run_watching_saturation(&rig, 2.0, 0.0, true) > 0.6);
    CHECK(rig.loop.armed);

    /* Disarmed, it reads zero. */
    rig.plant.s.theta = 60.0 * DEG;
    run_watching_saturation(&rig, 1.0, 0.0, true);
    CHECK(!rig.loop.armed && rig.loop.saturated == 0.0f);
}

/* The count's rules on their own, with an estimator and a controller that
 * give what the test sets. */
static float stub_rate;
static tb_command_t stub_out;

static void stub_reset(void *ctx)
{
    (void)ctx;
}

static void stub_update(void *ctx, const tb_sensors_t *in, float dt, tb_state_t *out)
{
    (void)ctx;
    (void)in;
    (void)dt;
    *out = (tb_state_t){.tilt_rate = stub_rate};
}

static void stub_step(void *ctx, const tb_state_t *state, const tb_setpoint_t *sp, float dt,
                      float v_limit, tb_command_t *out)
{
    (void)ctx;
    (void)state;
    (void)sp;
    (void)dt;
    (void)v_limit;
    *out = stub_out;
}

/* One period with the drive and tilt rate given; returns `saturated`. */
static float count_step(tb_loop_t *loop, float left, float right, float rate)
{
    const tb_sensors_t in = {.vbat = 7.9f};
    const tb_setpoint_t sp = {0};
    tb_command_t out;
    stub_out = (tb_command_t){left, right};
    stub_rate = rate;
    tb_loop_step(loop, &in, &sp, (float)CONTROL_DT, &out);
    return loop->saturated;
}

/* `saturated` reads `n` control periods, to within float rounding. */
static bool periods(float saturated, double n)
{
    return fabs((double)saturated - n * CONTROL_DT) < 1e-5;
}

static void test_saturation_count_rules(void)
{
    begin("saturation_count_rules");
    const tb_estimator_t est = {"stub", stub_reset, stub_update, NULL};
    const tb_controller_t ctrl = {"stub", stub_reset, stub_step, NULL, 0, NULL};
    const tb_controller_t *const table[] = {&ctrl};
    const tb_limits_t lim = {
        .tilt_cutoff = (float)(35.0 * DEG),
        .tilt_rearm = (float)(15.0 * DEG),
        .v_max = 6.0f,
    };
    const float r = TB_SAT_CATCH_RATE;
    tb_loop_t loop;
    tb_loop_init(&loop, &est, table, 1, &lim);

    /* Pinned forward, the body still or pitching with the drive: it counts. */
    CHECK(periods(count_step(&loop, 6.0f, 6.0f, 0.0f), 1.0) && loop.armed);
    CHECK(periods(count_step(&loop, 6.0f, 6.0f, 0.5f), 2.0));
    CHECK(periods(count_step(&loop, 6.0f, 6.0f, -0.0f), 3.0));
    CHECK(periods(count_step(&loop, 6.0f, 6.0f, -r), 4.0)); /* at the threshold */
    /* Turned back against the drive by more: paused, not cleared. */
    CHECK(periods(count_step(&loop, 6.0f, 6.0f, -1.01f * r), 4.0));
    CHECK(periods(count_step(&loop, 6.0f, 6.0f, -3.0f), 4.0));
    CHECK(periods(count_step(&loop, 6.0f, 6.0f, 0.0f), 5.0));

    /* Pinned back: the same, the other way. */
    CHECK(periods(count_step(&loop, -6.0f, -6.0f, 1.01f * r), 5.0));
    CHECK(periods(count_step(&loop, -6.0f, -6.0f, -1.01f * r), 6.0));
    CHECK(periods(count_step(&loop, -6.0f, -6.0f, r), 7.0));

    /* Turning, one motor pinned and the other driving the other way: the
     * drive is their sum. */
    CHECK(periods(count_step(&loop, -2.0f, 6.0f, -0.5f), 7.0));
    CHECK(periods(count_step(&loop, -2.0f, 6.0f, 0.5f), 8.0));
    CHECK(periods(count_step(&loop, -6.0f, 2.0f, 0.5f), 8.0));
    CHECK(periods(count_step(&loop, -6.0f, 2.0f, -0.5f), 9.0));
    CHECK(periods(count_step(&loop, 6.0f, -6.0f, 0.0f), 10.0)); /* spinning in place */

    /* Off the limit: it drains at TB_SAT_LEAK, so a hand swinging the body
     * that pulls the drive off the limit now and then does not clear it. */
    const double drained = 10.0 - (double)TB_SAT_LEAK;
    CHECK(periods(count_step(&loop, 5.9f, 5.9f, 0.0f), drained));
    CHECK(periods(count_step(&loop, 6.0f, 6.0f, 0.0f), drained + 1.0));
    /* Not below zero. */
    for (int i = 0; i < 20; i++) {
        count_step(&loop, 5.9f, 5.9f, 0.0f);
    }
    CHECK(loop.saturated == 0.0f);
}

/* As in fw/main.c: a balance run, wander and follow included, stops once
 * `saturated` reaches this. */
#define SATURATION_STOP_S 0.5

/* A rig with the firmware's limits on a full pack, a floor drag of `roll`
 * of the robot's weight and a wander, standing for 2 s before it sets off. */
static void wander_rig(rig_t *rig, tb_wander_t *w, double roll)
{
    rig_init(rig, 0.0);
    rig->loop.limits.v_max = 6.0f; /* the button run's limit (fw/main.c) */
    rig->plant.p.vbat = 7.9;
    rig->plant.p.roll_resist = roll;
    tb_wander_init(w, 777);
    rig_run(rig, 2.0, 0.0, 0.0);
}

/* The wander's setpoint for this period, no obstacle in sight. */
static void wander_set(rig_t *rig, tb_wander_t *w, tb_setpoint_t *sp)
{
    tb_wander_step(w, &rig->loop.state, &rig->loop.target, &rig->cmd, 0.0f, 0U,
                   (float)CONTROL_DT, sp);
}

static void wander_step(rig_t *rig, const tb_setpoint_t *sp)
{
    rig_step(rig, (double)sp->wheel_vel * rig->plant.p.r_wheel, (double)sp->yaw_rate);
}

/* The firmware's stop would cut the motors this period. */
static bool stop_reached(const rig_t *rig)
{
    return (double)rig->loop.saturated >= SATURATION_STOP_S - 0.5 * CONTROL_DT;
}

/* A wander setting off on carpet, with a shove of `push` rad/s on the
 * body as it sets off, as a hard start on the robot: 6 s with the saturation stop when `stop` is set, and
 * without it otherwise. Gives the largest the saturation count reached
 * (`saturated`), s, and the largest true tilt; sets *stopped when the stop
 * cut the motors. */
static double carpet_set_off(double push, bool stop, double *max_tilt, bool *stopped)
{
    rig_t rig;
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    wander_rig(&rig, &w, 0.05); /* the floor of 2026-11-27 */
    const float limit = rig.loop.limits.v_max;

    const double start = rig.t;
    double pinned = 0.0, longest = 0.0;
    bool pushed = false;
    *stopped = false;
    *max_tilt = 0.0;
    while (rig.t < start + 6.0 && fabs(rig.plant.s.theta) < 60.0 * DEG) {
        wander_set(&rig, &w, &sp);
        if (!pushed && rig.t >= start + 0.5) {
            rig.plant.s.theta_dot += push;
            pushed = true;
        }
        if (*stopped) { /* the motors off, the robot left to fall or not */
            const tb_command_t off = {0.0f, 0.0f};
            plant_step(&rig.plant, &off, CONTROL_DT, PLANT_H);
            rig.t += CONTROL_DT;
        } else {
            wander_step(&rig, &sp);
            const bool held = fabsf(rig.cmd.left) >= limit || fabsf(rig.cmd.right) >= limit;
            pinned = held ? pinned + CONTROL_DT : 0.0;
            longest = fmax(longest, pinned);
            *stopped = stop && stop_reached(&rig);
        }
        *max_tilt = fmax(*max_tilt, fabs(rig.plant.s.theta));
    }
    return longest;
}

/* The saturation stop dropped a robot that was catching a lean on carpet:
 * the drive at the limit for over 0.5 s, the tilt coming back toward upright
 * all the while, and cut at 1 degree it fell forward
 * (data/wander-carpet-noprop-fall-2026-11-29-record.csv). Over a range
 * of shoves either way, the stop does not drop a robot that would have
 * caught itself with the drive held at the limit for under CATCH_HELD_S, and
 * one it stops would have fallen anyway, or held the limit for longer. Held
 * that long, the wheels are at their top speed and the tilt barely moves,
 * which the loop cannot tell from a robot held in the hand. */
#define CATCH_HELD_S 1.0

static void test_saturation_stop_spares_a_catch(void)
{
    begin("saturation_stop_spares_a_catch");
    /* Forward as it sets off, as on the robot, and back against it, which
     * takes a harder shove: each up to past what it can catch. */
    const double from[] = {1.8, -2.8}, to[] = {2.85, -3.85};
    for (int d = 0; d < 2; d++) {
        int spared = 0, stops = 0;
        for (int i = 0; i <= 20; i++) {
            const double push = from[d] + (to[d] - from[d]) * i / 20.0;
            double tilt_free, tilt_stop;
            bool unused, stopped;
            const double held = carpet_set_off(push, false, &tilt_free, &unused);
            const double pinned = carpet_set_off(push, true, &tilt_stop, &stopped);
            const bool recovers = tilt_free < 30.0 * DEG;

            if (recovers && held < CATCH_HELD_S) {
                CHECK(!stopped && tilt_stop < 30.0 * DEG);
                spared += pinned > SATURATION_STOP_S;
            }
            if (stopped) {
                CHECK(!recovers || held >= CATCH_HELD_S);
                stops++;
            }
        }
        printf("  shoves %+.2f to %+.2f rad/s: %d caught with the drive held at the limit "
               "for over %.1f s, %d stopped\n", from[d], to[d], spared, SATURATION_STOP_S, stops);
        /* Some catches held the limit for longer than the stop allowed, and
         * the hardest shoves are still stopped. */
        CHECK(spared > 0);
        CHECK(stops > 0);
    }
}

/* Picked up while wandering, and held at `lean` deg, swung by the hand
 * `amp` deg either way at `hz`: the time from the lift to the saturation
 * stop, s, or -1 if it did not stop within 10 s. */
static double lifted(double lean, double amp, double hz)
{
    rig_t rig;
    tb_wander_t w;
    tb_setpoint_t sp = {0};
    wander_rig(&rig, &w, 0.0);
    for (int i = 0; i < 600; i++) {
        wander_set(&rig, &w, &sp);
        wander_step(&rig, &sp);
    }

    /* The hand takes the body to the lean over 0.3 s and holds it there:
     * the body no longer answers the drive. */
    const double start = rig.t, from = rig.plant.s.theta, om = 2.0 * PLANT_PI * hz;
    while (rig.t < start + 10.0) {
        wander_set(&rig, &w, &sp);
        wander_step(&rig, &sp);
        const double u = rig.t - start;
        const double held = from + fmin(u / 0.3, 1.0) * (lean * DEG - from);
        rig.plant.s.theta = held + amp * DEG * sin(om * u);
        rig.plant.s.theta_dot = amp * DEG * om * cos(om * u);
        if (stop_reached(&rig)) {
            return u;
        }
    }
    return -1.0;
}

/* The stop's purpose: a robot picked up while balancing stops rather than
 * spinning its wheels. Held still it stops in under 2 s, as before;
 * swung in the hand, the swings back against the drive do not count, so it
 * may take longer, but it still stops. */
static void test_saturation_stop_on_pickup(void)
{
    begin("saturation_stop_on_pickup");
    const double leans[] = {2.0, 5.0, 10.0, -5.0, -10.0};
    const double amps[] = {2.0, 5.0, 10.0};
    const double hzs[] = {0.5, 1.0, 2.0, 4.0};
    double still = 0.0, swung = 0.0;

    for (int i = 0; i < 5; i++) {
        const double t = lifted(leans[i], 0.0, 1.0);
        CHECK(t > 0.0 && t < 2.0);
        still = fmax(still, t);
        for (int j = 0; j < 3; j++) {
            for (int k = 0; k < 4; k++) {
                const double u = lifted(leans[i], amps[j], hzs[k]);
                CHECK(u > 0.0 && u < 4.0);
                swung = fmax(swung, u);
            }
        }
    }
    printf("  stopped at most %.2f s after a lift held still, %.2f s swung\n", still, swung);
}

static void test_tracks_yaw_rate(void)
{
    rig_t rig;
    begin("tracks_yaw_rate");
    rig_init(&rig, 0.0);
    rig_run(&rig, 2.0, 0.0, 0.0);
    rig_run(&rig, 2.0, 0.0, 1.0);

    const double psi0 = rig.plant.s.psi;
    rig_run(&rig, 2.0, 0.0, 1.0);
    const double mean_rate = (rig.plant.s.psi - psi0) / 2.0;
    CHECK(rig.loop.armed);
    CHECK(fabs(mean_rate - 1.0) < 0.05);
    CHECK(rig.max_tilt < 3.0 * DEG);
}

static void test_stays_off_when_fallen(void)
{
    rig_t rig;
    begin("stays_off_when_fallen");
    rig_init(&rig, 50.0);
    rig_run(&rig, 2.0, 0.0, 0.0);
    CHECK(!rig.loop.armed);
    CHECK(rig.cmd.left == 0.0f && rig.cmd.right == 0.0f);
}

static void test_cuts_motors_past_tilt_limit(void)
{
    rig_t rig;
    begin("cuts_motors_past_tilt_limit");
    rig_init(&rig, 0.0);
    rig_run(&rig, 2.0, 0.0, 0.0);
    CHECK(rig.loop.armed);

    rig.plant.s.theta_dot += 12.0; /* far more than the motors can catch */
    rig_run(&rig, 2.0, 0.0, 0.0);
    CHECK(!rig.loop.armed);
    CHECK(rig.cmd.left == 0.0f && rig.cmd.right == 0.0f);
}

static void test_disarms_on_corrupt_sample(void)
{
    rig_t rig;
    const tb_setpoint_t sp = {0};
    tb_sensors_t sensors;

    begin("disarms_on_corrupt_sample");
    rig_init(&rig, 0.0);
    rig_run(&rig, 2.0, 0.0, 0.0);
    CHECK(rig.loop.armed);

    /* One bad gyro read, as a failed bus transaction might produce. */
    rig_sense(&rig, &sensors);
    sensors.gyro_pitch = NAN;
    tb_loop_step(&rig.loop, &sensors, &sp, (float)CONTROL_DT, &rig.cmd);
    CHECK(!rig.loop.armed);
    CHECK(rig.loop.faults == 1);
    CHECK(rig.cmd.left == 0.0f && rig.cmd.right == 0.0f);


    /* A battery reading that cannot be a voltage is rejected the same way. */
    const float bad_vbat[] = {NAN, -1.0f, 0.0f};
    for (int i = 0; i < 3; i++) {
        rig_run(&rig, 2.0, 0.0, 0.0);
        CHECK(rig.loop.armed);
        rig_sense(&rig, &sensors);
        sensors.vbat = bad_vbat[i];
        tb_loop_step(&rig.loop, &sensors, &sp, (float)CONTROL_DT, &rig.cmd);
        CHECK(!rig.loop.armed);
        CHECK(rig.loop.faults == 2 + i);
        CHECK(rig.cmd.left == 0.0f && rig.cmd.right == 0.0f);
    }

    /* Good samples resume: the estimator restarts and the loop re-arms. */
    rig_run(&rig, 3.0, 0.0, 0.0);
    CHECK(rig.loop.armed);
    CHECK(rig.loop.faults == 4);
    CHECK(isfinite(rig.loop.state.tilt));
    CHECK(fabs(rig.plant.s.theta) < 3.0 * DEG);
}

static void test_integrators_off_without_a_limit(void)
{
    rig_t rig;
    begin("integrators_off_without_a_limit");
    rig_init(&rig, 0.0);
    rig_run(&rig, 2.0, 0.0, 0.0);

    /* A mistyped negative limit must not pin the integrators to a constant. */
    rig.ctrl[CTRL_PID].params[TB_PID_INT_LIMIT] = -0.5f;
    rig_run(&rig, 3.0, 0.2, 0.5);
    CHECK(rig.pid_ctx[CTRL_PID].vel_integral == 0.0f);
    CHECK(rig.pid_ctx[CTRL_PID].yaw_integral == 0.0f);
    CHECK(rig.loop.armed);
    CHECK(rig.max_tilt < 10.0 * DEG);
}

/* One period of two PID controllers given the same state and speed target,
 * `on` with the stiction dither (core/ctrl_pid.c) and `off` without. The
 * dither is added after the integrators, so the difference between their
 * commands is the dither alone; it must be the same on both motors. */
static float dither_seen(tb_controller_t *on, tb_controller_t *off, const tb_state_t *state,
                         float target, float v_limit)
{
    const tb_setpoint_t sp = {.wheel_vel = target};
    tb_command_t a, b;

    on->step(on->ctx, state, &sp, (float)CONTROL_DT, v_limit, &a);
    off->step(off->ctx, state, &sp, (float)CONTROL_DT, v_limit, &b);
    CHECK(fabsf((a.left - b.left) - (a.right - b.right)) < 1e-5f);
    return a.left - b.left;
}

static void test_stiction_dither_rules(void)
{
    begin("stiction_dither_rules");
    tb_pid_t pon, poff;
    tb_controller_t on, off;
    tb_pid_init(&pon, &on, "on");
    tb_pid_init(&poff, &off, "off");
    poff.params[TB_PID_V_STICK] = 0.0f;
    const float v = pon.params[TB_PID_V_STICK];
    CHECK(v == 1.0f);
    tb_state_t st = {0};

    /* With no speed target, or one of 1.25 rad/s or less, nothing: balancing
     * in place and holding a point are unchanged, even with the wheels
     * swinging the other way on the gears' play. */
    for (int i = 0; i < 20; i++) {
        CHECK(dither_seen(&on, &off, &st, 0.0f, 6.0f) == 0.0f);
        CHECK(dither_seen(&on, &off, &st, 1.25f, 6.0f) == 0.0f);
        CHECK(dither_seen(&on, &off, &st, -0.5f, 6.0f) == 0.0f);
    }
    st.wheel_vel = 0.95f;
    CHECK(dither_seen(&on, &off, &st, -0.14f, 6.0f) == 0.0f);
    st.wheel_vel = 0.0f;

    /* With the wheels stopped and a target of 2.5 rad/s or more either way,
     * a square wave of v_stick, 6 periods each way. */
    const float targets[] = {2.5f, -3.0f};
    for (int k = 0; k < 2; k++) {
        on.reset(on.ctx);
        off.reset(off.ctx);
        int ups = 0, flips = 0;
        float previous = 0.0f;
        for (int i = 0; i < 24; i++) {
            const float d = dither_seen(&on, &off, &st, targets[k], 6.0f);
            CHECK(fabsf(fabsf(d) - v) < 1e-5f);
            ups += d > 0.0f;
            flips += i > 0 && d * previous < 0.0f;
            previous = d;
        }
        CHECK(ups == 12 && flips == 4); /* the first half-cycle one period short */
        /* The integrators never see it. */
        CHECK(pon.vel_integral == poff.vel_integral && pon.yaw_integral == poff.yaw_integral);
    }

    /* It fades in with the target and out as the wheels speed up. */
    CHECK(fabsf(fabsf(dither_seen(&on, &off, &st, 1.875f, 6.0f)) - 0.5f * v) < 1e-5f);
    st.wheel_vel = 0.5f;
    CHECK(fabsf(fabsf(dither_seen(&on, &off, &st, 3.0f, 6.0f)) - 0.5f * v) < 1e-5f);
    st.wheel_vel = -1.0f;
    CHECK(dither_seen(&on, &off, &st, 3.0f, 6.0f) == 0.0f);
    /* Reversing, with the wheels still turning slowly the old way: faded by
     * their speed alone. */
    st.wheel_vel = 0.5f;
    CHECK(fabsf(fabsf(dither_seen(&on, &off, &st, -3.0f, 6.0f)) - 0.5f * v) < 1e-5f);

    /* Not where it would take a motor past the limit, so that a drive held
     * there stays there for the saturation stop. From a reset the drive is
     * the tilt and speed terms alone. */
    st = (tb_state_t){.tilt = 0.1f};
    const float drive =
        fabsf(0.1f * pon.params[TB_PID_KP_TILT] - 3.0f * pon.params[TB_PID_KP_VEL]);
    on.reset(on.ctx);
    off.reset(off.ctx);
    CHECK(dither_seen(&on, &off, &st, 3.0f, drive + 0.5f * v) == 0.0f);
    on.reset(on.ctx);
    off.reset(off.ctx);
    CHECK(dither_seen(&on, &off, &st, 3.0f, drive + 2.0f * v) != 0.0f);

    /* A gain of zero, below it or NaN turns it off. */
    st = (tb_state_t){0};
    const float gains[] = {0.0f, -1.0f, NAN};
    for (int k = 0; k < 3; k++) {
        pon.params[TB_PID_V_STICK] = gains[k];
        CHECK(dither_seen(&on, &off, &st, 3.0f, 6.0f) == 0.0f);
    }
}

/* A 0.23 m/s drive for 3 s from a standstill, then a stop, on a floor whose
 * wheels must break `roll_stick` of the robot's weight to start rolling
 * (roll_resist 0.05 once they do; zero for a hard floor), with the dither at
 * `v_stick`, at the button run's limit on a full pack. */
typedef struct {
    bool armed;
    double max_tilt; /* rad, true */
    double reach;    /* s until the wheels first turn at 3 rad/s; -1 for never */
    double travel;   /* m in the 3 s */
    /* rad: the most the wheel travel the loop counts, from encoder edges
     * whose direction it takes from the motor voltage, is off the true one */
    double miscount;
} set_off_t;

static set_off_t drive_set_off(double roll_stick, float v_stick)
{
    rig_t rig;
    rig_init(&rig, 0.0);
    rig.loop.limits.v_max = 6.0f;
    rig.plant.p.vbat = 7.9;
    if (roll_stick > 0.0) {
        rig.plant.p.roll_resist = 0.05;
        rig.plant.p.roll_stick = roll_stick;
    }
    rig.ctrl[CTRL_PID].params[TB_PID_V_STICK] = v_stick;
    rig_run(&rig, 2.0, 0.0, 0.0);

    set_off_t out = {.reach = -1.0};
    const double t0 = rig.t, x0 = rig.plant.s.x, r = rig.plant.p.r_wheel;
    const double counted0 = (double)rig.loop.state.wheel_pos;
    rig.max_tilt = 0.0;
    while (rig.t < t0 + 6.0 - 0.5 * CONTROL_DT && rig.loop.armed) {
        const bool driving = rig.t < t0 + 3.0 - 0.5 * CONTROL_DT;
        rig_step(&rig, driving ? 0.232 : 0.0, 0.0);
        if (out.reach < 0.0 && rig.plant.s.x_dot / r > 3.0) {
            out.reach = rig.t - t0;
        }
        if (driving) {
            out.travel = rig.plant.s.x - x0;
        }
        const double counted = (double)rig.loop.state.wheel_pos - counted0;
        out.miscount = fmax(out.miscount, fabs(counted - (rig.plant.s.x - x0) / r));
    }
    out.armed = rig.loop.armed;
    out.max_tilt = rig.max_tilt;
    printf("  roll_stick %.2f, v_stick %.1f: %s, peak lean %.1f deg, 3 rad/s at %.2f s, "
           "%.2f m, wheel travel miscounted by up to %.2f rad\n", roll_stick, (double)v_stick,
           out.armed ? "up" : "fell", out.max_tilt / DEG, out.reach, out.travel, out.miscount);
    return out;
}

/* On carpet the wheels can stay put for over a second as a drive sets off,
 * because the loop's first drives are under the 0.8 to 1 V it takes to
 * start them; the lean grows meanwhile, and once they break free it may be
 * too late to catch. In the model, a floor that needs 0.12 of the robot's
 * weight to start the wheels holds them until about 1 V; on one that needs
 * 0.2 the robot leans 12 degrees and does not move in the 3 s at all. The
 * dither gets both going sooner and with less lean; on a hard floor the drive
 * is the same, and balancing in place is unchanged. */
static void test_stiction_on_carpet(void)
{
    begin("stiction_on_carpet");
    const set_off_t thick_off = drive_set_off(0.2, 0.0f);
    const set_off_t thick = drive_set_off(0.2, 1.0f);
    CHECK(thick_off.travel < 0.05);
    CHECK(thick.armed && thick.travel > 0.3);
    CHECK(thick.max_tilt < thick_off.max_tilt - 2.0 * DEG);
    /* The loop takes each encoder edge's direction from the motor voltage,
     * which the dither flips. The wheels follow it, so the travel counted
     * stays close to the true travel. */
    CHECK(thick.miscount < 0.25);

    const set_off_t carpet_off = drive_set_off(0.12, 0.0f);
    const set_off_t carpet = drive_set_off(0.12, 1.0f);
    CHECK(carpet_off.armed && carpet.armed);
    CHECK(carpet.miscount < 0.25);
    /* 1.6 to 2.6 degrees less lean and 0.45 to 0.54 s sooner under the
     * gate's noise seeds. */
    CHECK(carpet.max_tilt < carpet_off.max_tilt - 1.0 * DEG);
    CHECK(carpet.reach > 0.0 && carpet.reach < carpet_off.reach - 0.15);

    const set_off_t hard_off = drive_set_off(0.0, 0.0f);
    const set_off_t hard = drive_set_off(0.0, 1.0f);
    CHECK(hard_off.armed && hard.armed);
    CHECK(hard.miscount < 0.25);
    CHECK(fabs(hard.max_tilt / hard_off.max_tilt - 1.0) < 0.1);
    CHECK(fabs(hard.reach / hard_off.reach - 1.0) < 0.1);
    CHECK(fabs(hard.travel / hard_off.travel - 1.0) < 0.1);

    /* Balancing in place, the commands with and without are the same. */
    rig_t a, b;
    rig_init(&a, 3.0);
    rig_init(&b, 3.0);
    b.ctrl[CTRL_PID].params[TB_PID_V_STICK] = 0.0f;
    bool same = true;
    for (int i = 0; i < 2000; i++) {
        rig_step(&a, 0.0, 0.0);
        rig_step(&b, 0.0, 0.0);
        same = same && a.cmd.left == b.cmd.left && a.cmd.right == b.cmd.right;
    }
    CHECK(same && a.loop.armed);
}

/* How hard the motors are being worked while standing still: the largest
 * drive voltage and how often it changes sign, over `seconds`. */
static void idle_drive(rig_t *rig, double seconds, double *peak_volts, double *flips_per_s)
{
    const double end = rig->t + seconds;
    double previous = 0.0;
    int flips = 0;

    *peak_volts = 0.0;
    while (rig->t < end - 0.5 * CONTROL_DT) {
        rig_step(rig, 0.0, 0.0);
        const double volts = (double)rig->cmd.left;
        *peak_volts = fmax(*peak_volts, fabs(volts));
        flips += volts * previous < 0.0;
        previous = volts;
    }
    *flips_per_s = flips / seconds;
}

/* The robot shook at a tilt rate gain of 3.0 and did not at 1.5. The model
 * has to show the same, or it cannot be used to choose that gain. In the
 * model the gear play makes the shake (sim/plant.h); it shakes at about the
 * robot's rate, but its shake stays near 1.5 V where the robot's ran to the
 * 6 V limit, so only the rate is checked. Both are measured late, since the
 * robot's shake took some seconds to start. The other gains are the ones the
 * robot had then, since this checks the model against those runs. */
static void test_shakes_at_the_higher_rate_gain_only(void)
{
    rig_t rig;
    double peak, flips;

    begin("shakes_at_the_higher_rate_gain_only");
    rig_init(&rig, 1.0);
    rig_reference_gains(&rig);
    rig.loop.limits.v_max = 6.0f; /* as on the robot */
    rig_run(&rig, 25.0, 0.0, 0.0);
    idle_drive(&rig, 10.0, &peak, &flips);
    CHECK(peak < 2.0);
    CHECK(flips < 6.0);

    rig_init(&rig, 1.0);
    rig_reference_gains(&rig);
    rig.loop.limits.v_max = 6.0f;
    rig.ctrl[CTRL_PID].params[TB_PID_KD_TILT] = 3.0f;
    rig_run(&rig, 25.0, 0.0, 0.0);
    idle_drive(&rig, 10.0, &peak, &flips);
    CHECK(flips > 9.0);

    /* Without the play, it does not shake. */
    rig_init(&rig, 1.0);
    rig_reference_gains(&rig);
    rig.loop.limits.v_max = 6.0f;
    rig.plant.p.backlash = 0.0;
    rig.ctrl[CTRL_PID].params[TB_PID_KD_TILT] = 3.0f;
    rig_run(&rig, 25.0, 0.0, 0.0);
    idle_drive(&rig, 10.0, &peak, &flips);
    CHECK(flips < 6.0);
}

/* The defaults (#21), measured as above. With the phone on top they are
 * held to the rate the reference gains, which did not shake, are held to.
 * Without it the model puts them at 5.6 to 7.2 sign changes a second, past
 * that but short of the 9 the robot's shaking gain gives: an unloaded hold on
 * the robot is what will tell which side of that they fall. */
static void test_default_gains_shake(void)
{
    begin("default_gains_shake");
    for (int phone = 0; phone <= 1; phone++) {
        rig_t rig;
        double peak, flips;
        rig_init(&rig, 1.0);
        if (phone) {
            plant_add_phone(&rig.plant.p, PHONE_HEIGHT);
        }
        rig.loop.limits.v_max = 6.0f;
        rig_run(&rig, 25.0, 0.0, 0.0);
        idle_drive(&rig, 10.0, &peak, &flips);
        printf("  %s: up to %.2f V, %.1f sign changes a second\n",
               phone ? "with the phone" : "without it", peak, flips);
        CHECK(rig.loop.armed);
        CHECK(peak < 2.0);
        CHECK(flips < (phone ? 6.0 : 9.0));
    }
}

static void test_wheel_direction_rules(void)
{
    tb_wheel_t wheel;
    begin("wheel_direction_rules");
    tb_wheel_init(&wheel, WHEEL_PERSIST, WHEEL_RATE_LIMIT);

    /* Driven forward from rest: counts up. */
    for (int i = 0; i < 40; i++) {
        tb_wheel_update(&wheel, 1, 2.0f);
    }
    CHECK(wheel.dir == 1 && wheel.edges == 40);

    /* A command that changes sign every period does not flip the direction.
     * This is the oscillation seen on the robot. */
    for (int i = 0; i < 40; i++) {
        tb_wheel_update(&wheel, 1, i % 2 ? 1.5f : -1.5f);
    }
    CHECK(wheel.dir == 1 && wheel.edges == 80);

    /* Braking at speed: a reversed voltage does not flip a fast wheel. */
    for (int i = 0; i < 40; i++) {
        tb_wheel_update(&wheel, 6, -3.0f);
    }
    CHECK(wheel.dir == 1 && wheel.edges == 320);

    /* Once it has slowed, the sustained reverse voltage does. */
    for (int i = 0; i < 40; i++) {
        tb_wheel_update(&wheel, 0, -3.0f);
    }
    for (int i = 0; i < 10; i++) {
        tb_wheel_update(&wheel, 1, -3.0f);
    }
    CHECK(wheel.dir == -1 && wheel.edges == 310);

    /* Undriven, it keeps counting the way it was going. */
    for (int i = 0; i < 100; i++) {
        tb_wheel_update(&wheel, 1, 0.0f);
    }
    CHECK(wheel.dir == -1 && wheel.edges == 210);
}

static void test_switches_controller_while_balancing(void)
{
    rig_t rig;
    begin("switches_controller_while_balancing");
    rig_init(&rig, 0.0);
    rig_run(&rig, 2.0, 0.2, 0.0);

    /* A stale integrator must not leak into the next time it is selected. */
    rig.pid_ctx[CTRL_PID_SOFT].vel_integral = 3.0f;
    CHECK(tb_loop_select(&rig.loop, CTRL_PID_SOFT) == TB_OK);
    CHECK(rig.loop.active == CTRL_PID_SOFT);
    CHECK(rig.pid_ctx[CTRL_PID_SOFT].vel_integral == 0.0f);

    rig_run(&rig, 3.0, 0.2, 0.0);
    CHECK(rig.loop.armed);
    CHECK(rig.max_tilt < 10.0 * DEG);

    /* Switching back while moving, then stopping. The handover resets the
     * integrator that was holding the drive voltage, so there is a bump; it
     * must stay well short of the 35 degree cutoff. */
    CHECK(tb_loop_select(&rig.loop, CTRL_PID) == TB_OK);
    rig_run(&rig, 3.0, 0.0, 0.0);
    CHECK(rig.loop.armed);
    CHECK(rig.max_tilt < 15.0 * DEG);
}

/* A restart clears the active controller's wound-up integrators and the
 * ramped target, and the robot goes on balancing. */
static void test_restarts_controller_in_place(void)
{
    rig_t rig;
    begin("restarts_controller_in_place");
    rig_init(&rig, 0.0);
    rig_run(&rig, 2.0, 0.0, 0.0);

    rig.pid_ctx[CTRL_PID].vel_integral = 3.0f;
    rig.pid_ctx[CTRL_PID].yaw_integral = -2.0f;
    rig.loop.target.wheel_vel = -4.0f;
    tb_loop_restart(&rig.loop);
    CHECK(rig.loop.armed && rig.loop.active == CTRL_PID);
    CHECK(rig.pid_ctx[CTRL_PID].vel_integral == 0.0f);
    CHECK(rig.pid_ctx[CTRL_PID].yaw_integral == 0.0f);
    CHECK(rig.loop.target.wheel_vel == 0.0f && rig.loop.target.yaw_rate == 0.0f);

    rig.max_tilt = 0.0;
    rig_run(&rig, 3.0, 0.0, 0.0);
    CHECK(rig.loop.armed);
    CHECK(rig.max_tilt < 5.0 * DEG);
}

static void test_refuses_unsafe_or_invalid_switch(void)
{
    rig_t rig;
    begin("refuses_unsafe_or_invalid_switch");
    rig_init(&rig, 0.0);
    rig_run(&rig, 2.0, 0.0, 0.0);
    CHECK(tb_loop_select(&rig.loop, CTRL_COUNT) == TB_ERR_INDEX);

    /* Push it outside the switch window but inside the cutoff. */
    rig.plant.s.theta_dot += 4.5;
    while (rig.loop.armed && fabsf(rig.loop.state.tilt) <= rig.loop.limits.tilt_switch) {
        rig_run(&rig, CONTROL_DT, 0.0, 0.0);
        if (rig.t > 4.0) {
            break;
        }
    }
    CHECK(rig.loop.armed);
    CHECK(tb_loop_select(&rig.loop, CTRL_PID_SOFT) == TB_ERR_TILT);
    CHECK(rig.loop.active == CTRL_PID);

    /* Selecting the controller that is already active is always allowed. */
    CHECK(tb_loop_select(&rig.loop, CTRL_PID) == TB_OK);
}

/* Trace only: a long hands-off run, for comparing steady rocking with logs
 * from the robot. Nothing is checked. */
static void trace_long_settle(void)
{
    rig_t rig;
    begin("long_settle");
    rig_init(&rig, 2.0);
    rig_run(&rig, 30.0, 0.0, 0.0);
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        trace = fopen(argv[1], "w");
        if (!trace) {
            perror(argv[1]);
            return 2;
        }
        fprintf(trace, "test,t,tilt,tilt_est,x,x_dot,yaw_rate,v_left,v_right,controller\n");
    }

    test_recovers_from_initial_tilt();
    test_rejects_push();
    test_tracks_speed();
    test_measures_saturation();
    test_saturation_count_rules();
    test_saturation_stop_spares_a_catch();
    test_saturation_stop_on_pickup();
    test_tracks_yaw_rate();
    test_stays_off_when_fallen();
    test_cuts_motors_past_tilt_limit();
    test_disarms_on_corrupt_sample();
    test_integrators_off_without_a_limit();
    test_stiction_dither_rules();
    test_stiction_on_carpet();
    test_shakes_at_the_higher_rate_gain_only();
    test_default_gains_shake();
    test_wheel_direction_rules();
    test_switches_controller_while_balancing();
    test_refuses_unsafe_or_invalid_switch();
    test_restarts_controller_in_place();

    if (trace) {
        trace_long_settle();
        fclose(trace);
    }
    printf("%s\n", failures ? "FAILED" : "all tests passed");
    return failures ? 1 : 0;
}
