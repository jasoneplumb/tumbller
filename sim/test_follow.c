/*
 * Tests of the follow behaviour (core/follow.c): its choices on their own,
 * and in closed loop against the plant model, with a phone on top as the
 * default gains expect (plant_add_phone), and an object moving ahead of
 * it, seen by a model of the ultrasonic and side IR sensors.
 */
#include <math.h>
#include <stdio.h>

#include "../core/follow.h"
#include "rig.h"

#define NO_RANGE 0.0f
#define NO_IR 0U

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static const float DT = (float)CONTROL_DT;

/* One period at `range`, after one with none, so that the object's speed
 * does not come from the jump between unrelated readings. */
static void step_fresh(tb_follow_t *f, const tb_state_t *state, float range, tb_setpoint_t *sp)
{
    tb_follow_step(f, state, NO_RANGE, NO_IR, DT, sp);
    tb_follow_step(f, state, range, NO_IR, DT, sp);
}

/* Speed against the range: toward one farther than the target, away from
 * one closer, limited either way, and nothing outside the window. */
static void test_speed_for_range(void)
{
    printf("speed_for_range\n");
    const tb_state_t state = {0};
    const float r = (float)TB_WHEEL_RADIUS;
    tb_follow_t f;
    tb_setpoint_t sp;

    tb_follow_init(&f, 0.0f, &state);
    CHECK(fabsf(f.target_range - 0.2f) < 1e-6f);
    /* 0.5/s times the error beyond the 2 cm deadband: 0.08 m. */
    tb_follow_step(&f, &state, 0.30f, NO_IR, DT, &sp);
    CHECK(fabsf(sp.wheel_vel - 0.04f / r) < 1e-3f && sp.yaw_rate == 0.0f);
    CHECK(!f.holding && f.found == 1);
    step_fresh(&f, &state, 0.15f, &sp);
    CHECK(fabsf(sp.wheel_vel + 0.015f / r) < 1e-3f);
    step_fresh(&f, &state, 0.215f, &sp);
    CHECK(sp.wheel_vel == 0.0f);
    step_fresh(&f, &state, 0.185f, &sp);
    CHECK(sp.wheel_vel == 0.0f);

    /* Closing, no faster than it could stop from by stop_range at
     * brake_decel; and 0.46 m/s either way at most. */
    f.gain = 100.0f;
    step_fresh(&f, &state, 0.5f, &sp);
    CHECK(fabsf(sp.wheel_vel - sqrtf(2.0f * 2.3f * 0.4f / r)) < 1e-3f);
    f.brake_decel = 1000.0f;
    step_fresh(&f, &state, 0.5f, &sp);
    CHECK(fabsf(sp.wheel_vel - 0.46f / r) < 1e-3f);
    step_fresh(&f, &state, 0.03f, &sp);
    CHECK(fabsf(sp.wheel_vel + 0.46f / r) < 1e-3f);
    f.brake_decel = 2.3f;
    step_fresh(&f, &state, 0.1f, &sp);
    CHECK(sp.wheel_vel < 0.0f); /* backing away is not limited */

    /* No echo, beyond the window, inside it, or not a number: no speed. */
    const float none[] = {NO_RANGE, 0.51f, 0.029f, -1.0f, NAN, INFINITY, 4.0f};
    for (unsigned k = 0; k < sizeof none / sizeof none[0]; k++) {
        tb_follow_step(&f, &state, none[k], NO_IR, DT, &sp);
        CHECK(sp.wheel_vel == 0.0f && sp.yaw_rate == 0.0f);
    }
    CHECK(!f.holding); /* not yet for long */

    /* A target range of its own. */
    tb_follow_init(&f, 0.3f, &state);
    tb_follow_step(&f, &state, 0.30f, NO_IR, DT, &sp);
    CHECK(fabsf(sp.wheel_vel) < 1e-4f);

    /* At the closest target `f` takes, 150 mm, it may still keep pace with
     * an object moving away at 0.065 m/s, there being room to stop. */
    tb_follow_init(&f, 0.15f, &state);
    step_fresh(&f, &state, 0.15f, &sp);
    f.object_vel = 2.0f;
    tb_follow_step(&f, &state, 0.15f, NO_IR, DT, &sp);
    CHECK(fabsf(sp.wheel_vel - 2.0f) < 0.02f); /* less one period of smoothing */

    /* Held far from its hold point, no faster than max_vel. */
    tb_follow_init(&f, 0.0f, &state);
    const tb_state_t far = {.wheel_pos = -100.0f};
    tb_follow_step(&f, &far, NO_RANGE, NO_IR, DT, &sp);
    CHECK(fabsf(sp.wheel_vel - f.max_vel) < 1e-4f);
}

/* The object's speed, from the range and the robot's own travel: a box
 * moving away at 0.1 m/s from 5 cm, read every 50 ms, while the robot
 * stands for 4 s, and then while it keeps pace. Losing the range forgets it. */
static void test_object_speed(void)
{
    printf("object_speed\n");
    const float r = (float)TB_WHEEL_RADIUS;
    tb_state_t state = {0};
    tb_follow_t f;
    tb_setpoint_t sp;

    tb_follow_init(&f, 0.0f, &state);
    double box = 0.05;
    float reading = 0.05f;
    for (int i = 0; i < 1600; i++) {
        box += 0.1 * CONTROL_DT;
        if (i == 800) {
            state.wheel_vel = 0.1f / r; /* now the robot keeps pace */
        }
        state.wheel_pos += state.wheel_vel * DT;
        if (i % 10 == 0) {
            reading = (float)(box - (double)(state.wheel_pos * r));
        }
        tb_follow_step(&f, &state, reading, NO_IR, DT, &sp);
        if (i == 799) {
            CHECK(fabsf(f.object_vel * r - 0.1f) < 0.005f);
        }
    }
    CHECK(fabsf(f.object_vel * r - 0.1f) < 0.005f);
    /* Its speed, and more to close from 0.45 m to the target range. */
    CHECK(sp.wheel_vel > f.object_vel + 0.05f);
    tb_follow_step(&f, &state, NO_RANGE, NO_IR, DT, &sp);
    tb_follow_step(&f, &state, 0.2f, NO_IR, DT, &sp);
    CHECK(f.object_vel == 0.0f);
}

/* Turns toward the side IR sensor that sees something, when only one does,
 * with no speed of its own unless the ultrasonic sees it too. */
static void test_turns_toward_ir(void)
{
    printf("turns_toward_ir\n");
    const tb_state_t state = {0};
    tb_follow_t f;
    tb_setpoint_t sp;

    tb_follow_init(&f, 0.0f, &state);
    tb_follow_step(&f, &state, NO_RANGE, TB_IR_LEFT, DT, &sp);
    CHECK(sp.yaw_rate == f.turn_rate && sp.wheel_vel == 0.0f && !f.holding);
    tb_follow_step(&f, &state, NO_RANGE, TB_IR_RIGHT, DT, &sp);
    CHECK(sp.yaw_rate == -f.turn_rate && sp.wheel_vel == 0.0f);
    tb_follow_step(&f, &state, NO_RANGE, TB_IR_LEFT | TB_IR_RIGHT, DT, &sp);
    CHECK(sp.yaw_rate == 0.0f && sp.wheel_vel == 0.0f);
    tb_follow_step(&f, &state, 0.3f, TB_IR_RIGHT, DT, &sp);
    CHECK(sp.yaw_rate == -f.turn_rate && sp.wheel_vel > 0.0f);
    CHECK(f.found == 1);

    /* With no range, both sensors or one seeing something, it holds where
     * the range was last seen: pushed 0.4 rad on, it steers back. */
    tb_state_t pushed = {.wheel_pos = 2.0f};
    tb_follow_step(&f, &pushed, 0.3f, NO_IR, DT, &sp);
    pushed.wheel_pos = 2.4f;
    tb_follow_step(&f, &pushed, NO_RANGE, TB_IR_LEFT | TB_IR_RIGHT, DT, &sp);
    CHECK(fabsf(f.hold_pos - 2.4f) < 1e-6f); /* where it last saw the range */
    pushed.wheel_pos = 2.8f;
    tb_follow_step(&f, &pushed, NO_RANGE, TB_IR_LEFT | TB_IR_RIGHT, DT, &sp);
    CHECK(fabsf(sp.wheel_vel + 0.2f) < 1e-4f && sp.yaw_rate == 0.0f && !f.holding);
    tb_follow_step(&f, &pushed, NO_RANGE, TB_IR_LEFT, DT, &sp);
    CHECK(fabsf(sp.wheel_vel + 0.2f) < 1e-4f && sp.yaw_rate == f.turn_rate);
}

/* Nothing seen for lost_time: it holds where it was then, steering back to
 * it, and follows again once something is back. */
static void test_holds_when_lost(void)
{
    printf("holds_when_lost\n");
    tb_state_t state = {.wheel_pos = 3.0f};
    tb_follow_t f;
    tb_setpoint_t sp;

    /* Starts holding where it is. */
    tb_follow_init(&f, 0.0f, &state);
    CHECK(f.holding && f.found == 0);
    state.wheel_pos = 3.4f;
    tb_follow_step(&f, &state, NO_RANGE, NO_IR, DT, &sp);
    CHECK(fabsf(sp.wheel_vel + 0.2f) < 1e-4f); /* 0.5/s * 0.4 rad back */

    tb_follow_step(&f, &state, 0.3f, NO_IR, DT, &sp);
    CHECK(!f.holding && f.found == 1);
    double t = 0.0;
    state.wheel_pos = 5.0f;
    while (!f.holding && t < 3.0) {
        tb_follow_step(&f, &state, NO_RANGE, NO_IR, DT, &sp);
        t += CONTROL_DT;
    }
    CHECK(fabs(t - (double)f.lost_time) < 0.01);
    CHECK(f.holding && f.hold_pos == 5.0f);
    state.wheel_pos = 5.2f;
    tb_follow_step(&f, &state, NO_RANGE, NO_IR, DT, &sp);
    CHECK(fabsf(sp.wheel_vel + 0.1f) < 1e-4f);

    /* Back in range. */
    tb_follow_step(&f, &state, 0.25f, NO_IR, DT, &sp);
    CHECK(!f.holding && f.found == 2 && sp.wheel_vel > 0.0f);
}

/* ---- Closed loop ----------------------------------------------------------- */

/* The ultrasonic sensor as in sim/test_wander.c: reads 3% long plus 14 mm,
 * from a face `face` ahead of the axle, a reading every 50 ms (10 control
 * periods). Only what is within `cone` of straight ahead echoes, out to 4 m. */
typedef struct {
    double face;
    float reading;
    int until;
} sonar_t;

#define SONAR_CONE (15.0 * DEG)
#define IR_REACH 0.25         /* m from the axle */
#define IR_FROM (15.0 * DEG)  /* each side sensor's field, off straight ahead */
#define IR_TO (70.0 * DEG)

/* `gap`: from the robot's front to the object, along the line to it;
 * `bearing`: of the object off the robot's heading, positive left. */
static float sonar_step(sonar_t *s, double gap, double bearing)
{
    if (--s->until <= 0) {
        s->until = 10;
        const double mm = 1.03 * (gap + s->face) * 1000.0 + 14.0;
        s->reading = fabs(bearing) > SONAR_CONE || mm > 4000.0 ? NO_RANGE
                                                              : (float)(floor(mm) / 1000.0);
    }
    return s->reading;
}

static uint8_t ir_step(double distance, double bearing)
{
    if (distance > IR_REACH || fabs(bearing) < IR_FROM || fabs(bearing) > IR_TO) {
        return NO_IR;
    }
    return bearing > 0.0 ? TB_IR_LEFT : TB_IR_RIGHT;
}

/* Where the robot is in the plane: the plant tracks only distance along its
 * path and its heading. */
typedef struct {
    rig_t rig;
    double px, py, last_x;
    sonar_t sonar;
    tb_follow_t f;
} world_t;

#define FRONT 0.06 /* m from the axle to the robot's front */

static void world_init(world_t *w)
{
    rig_init(&w->rig, 0.0);
    plant_add_phone(&w->rig.plant.p, PHONE_HEIGHT); /* as the default gains expect (#21) */
    for (int i = 0; i < 400; i++) { /* stand for 2 s */
        rig_step(&w->rig, 0.0, 0.0);
    }
    w->px = w->py = 0.0;
    w->last_x = w->rig.plant.s.x;
    w->sonar = (sonar_t){.face = 0.04, .reading = NO_RANGE, .until = 0};
    tb_follow_init(&w->f, 0.0f, &w->rig.loop.state);
    w->rig.max_tilt = 0.0;
}

/* One control period, with the object at (ox, oy). Returns the distance from
 * the robot's front to it. */
static double world_step(world_t *w, double ox, double oy)
{
    const double dx = ox - w->px, dy = oy - w->py;
    const double distance = sqrt(dx * dx + dy * dy);
    double bearing = atan2(dy, dx) - w->rig.plant.s.psi;
    bearing = atan2(sin(bearing), cos(bearing));
    const float range = sonar_step(&w->sonar, distance - FRONT, bearing);
    tb_setpoint_t sp;

    tb_follow_step(&w->f, &w->rig.loop.state, range, ir_step(distance, bearing), DT, &sp);
    rig_step(&w->rig, (double)sp.wheel_vel * w->rig.plant.p.r_wheel, (double)sp.yaw_rate);
    const double moved = w->rig.plant.s.x - w->last_x;
    w->last_x = w->rig.plant.s.x;
    w->px += moved * cos(w->rig.plant.s.psi);
    w->py += moved * sin(w->rig.plant.s.psi);
    return distance - FRONT;
}

/* The gap the target range reads as. */
static double target_gap(const world_t *w)
{
    return ((double)w->f.target_range * 1000.0 - 14.0) / 1030.0 - w->sonar.face;
}

/* The gap from `from` s on: its mean, closest and farthest. */
typedef struct {
    double sum, closest, farthest;
    int n;
} gaps_t;

static void gaps_add(gaps_t *g, double gap)
{
    if (g->n == 0) {
        g->closest = g->farthest = gap;
    }
    g->sum += gap;
    g->closest = fmin(g->closest, gap);
    g->farthest = fmax(g->farthest, gap);
    g->n++;
}

static double gaps_mean(const gaps_t *g)
{
    return g->n ? g->sum / g->n : 0.0;
}

/* Standing, the model's robot rocks back and forth about 5 cm on its gear
 * play with no setpoint at all (sim/plant.h), so the gap swings by about
 * that much at best. */
#define SWING 0.07
/* The mean gap may sit anywhere in the deadband, 2 cm either way, and a
 * little beyond. */
#define TOLERANCE 0.03

/* A box 0.25 m ahead: the robot settles at the target range, follows the
 * box as it moves away at `speed` for 6 s, then stops dead; the robot stops
 * short of it and settles again.
 *
 * Without the stiction dither (core/ctrl_pid.c): at 0.20 m/s the settled
 * gap sits within about 1 mm of TOLERANCE (2.8 to 2.9 cm past the hold
 * without the dither), and the dither's jiggle as follow sets off moves it
 * by about a millimetre either way, past it under some noise seeds and
 * libms (#48). That says nothing about following; it runs here on a hard
 * floor, where the dither is not needed. */
static void check_follows_moving_box(double speed)
{
    printf("  box moving away at %.2f m/s\n", speed);
    world_t w;
    world_init(&w);
    w.rig.ctrl[CTRL_PID].params[TB_PID_V_STICK] = 0.0f;
    const double hold = target_gap(&w);
    double ox = 0.25 + FRONT;
    gaps_t before = {0}, moving = {0}, after = {0}, stopping = {0};
    const double t0 = w.rig.t;

    while (w.rig.t - t0 < 25.0) {
        const double t = w.rig.t - t0;
        if (t >= 8.0 && t < 14.0) {
            ox += speed * CONTROL_DT;
        }
        const double gap = world_step(&w, ox, 0.0);
        if (t >= 4.0 && t < 8.0) {
            gaps_add(&before, gap);
        } else if (t >= 11.0 && t < 14.0) {
            gaps_add(&moving, gap);
        } else if (t >= 14.0 && t < 18.0) {
            gaps_add(&stopping, gap);
        } else if (t >= 18.0) {
            gaps_add(&after, gap);
        }
    }
    printf("    holds %.3f m; gap before %.3f (%.3f..%.3f), moving %.3f, stopping from %.3f "
           "to %.3f, after %.3f (%.3f..%.3f); %.2f m travelled\n",
           hold, gaps_mean(&before), before.closest, before.farthest, gaps_mean(&moving),
           moving.farthest, stopping.closest, gaps_mean(&after), after.closest, after.farthest,
           w.px);
    CHECK(w.rig.loop.armed);
    CHECK(w.rig.max_tilt < 15.0 * DEG);
    CHECK(fabs(gaps_mean(&before) - hold) < TOLERANCE);
    CHECK(fabs(gaps_mean(&after) - hold) < TOLERANCE);
    CHECK(before.farthest - before.closest < 2.0 * SWING);
    CHECK(after.farthest - after.closest < 2.0 * SWING);
    /* Keeping pace, no farther back than the braking limit sets it. */
    const double room = speed * speed / (2.0 * (double)w.f.brake_decel * TB_WHEEL_RADIUS);
    CHECK(gaps_mean(&moving) < hold + SWING / 2.0 + room);
    CHECK(gaps_mean(&moving) > hold - SWING / 2.0);
    CHECK(stopping.closest > 0.04); /* stopped short of it: 4.7 to 5.8 cm, by libm */
    CHECK(!w.f.holding && w.f.found == 1); /* never lost it */
}

static void test_closed_loop_follows(void)
{
    printf("closed_loop_follows\n");
    check_follows_moving_box(0.05);
    check_follows_moving_box(0.10);
    check_follows_moving_box(0.20);
}

/* A box going faster than the robot may follow so close gets out of range:
 * the robot keeps its distance up to the window's edge, then stops and holds
 * the point it chose when it lost the range, where the ramp limit stops it,
 * rather than driving back to where the range was lost. The point comes from
 * the measured wheel speed, which carries the rocking (sim/plant.h), so how
 * far short of the furthest it went the robot holds varies with the noise
 * seed, from 7 to 13 cm; how far past where it lost the range does too. */
static void test_closed_loop_falls_behind(void)
{
    printf("closed_loop_falls_behind\n");
    world_t w;
    world_init(&w);
    double ox = 0.25 + FRONT, stopped = 0.0, furthest = 0.0, lost_at = 0.0, hold_at = 0.0;
    gaps_t at = {0}; /* here the "gap" is the robot's position */
    const double t0 = w.rig.t;

    while (w.rig.t - t0 < 20.0) {
        const double t = w.rig.t - t0;
        if (t >= 5.0) {
            ox += 0.4 * CONTROL_DT;
        }
        const bool tracked = w.f.tracked;
        world_step(&w, ox, 0.0);
        if (t >= 5.0 && tracked && !w.f.tracked && lost_at == 0.0) {
            /* The path is straight ahead, so the hold point is this far on. */
            lost_at = w.px;
            hold_at = w.px + (double)(w.f.hold_pos - w.rig.loop.state.wheel_pos) * TB_WHEEL_RADIUS;
        }
        if (w.f.holding && stopped == 0.0) {
            stopped = t;
        }
        furthest = fmax(furthest, w.px);
        if (t >= 15.0) {
            gaps_add(&at, w.px);
        }
    }
    printf("    lost the range at %.3f m, holding %.3f m; held from %.2f s; furthest %.3f m, "
           "then %.3f m (%.3f..%.3f)\n",
           lost_at, hold_at, stopped, furthest, gaps_mean(&at), at.closest, at.farthest);
    CHECK(w.f.holding && w.f.found == 1);
    CHECK(stopped > 5.0 && gaps_mean(&at) > 0.15);
    CHECK(fabs(gaps_mean(&at) - hold_at) < SWING / 2.0); /* where it chose */
    CHECK(gaps_mean(&at) - lost_at > 0.05);              /* not back where it lost it */
    CHECK(at.farthest - at.closest < 2.0 * SWING);
    CHECK(w.rig.loop.armed && w.rig.max_tilt < 15.0 * DEG);
}

/* A hand pushed toward the robot at 0.1 m/s for 2 s: it backs away and
 * keeps its distance. How far it backed is judged by its mean position
 * before and after, not one sample of each: it rocks on its gear play, and a
 * sample lands anywhere in the swing by the noise seed. */
static void test_closed_loop_backs_away(void)
{
    printf("closed_loop_backs_away\n");
    world_t w;
    world_init(&w);
    const double hold = target_gap(&w);
    double ox = 0.25 + FRONT;
    gaps_t pushed = {0}, after = {0};
    gaps_t start = {0}, end = {0}; /* here the "gap" is the robot's position */
    const double t0 = w.rig.t;

    while (w.rig.t - t0 < 18.0) {
        const double t = w.rig.t - t0;
        if (t >= 8.0 && t < 10.0) {
            ox -= 0.1 * CONTROL_DT;
        }
        const double gap = world_step(&w, ox, 0.0);
        if (t < 8.0) {
            if (t >= 4.0) {
                gaps_add(&start, w.px);
            }
        } else if (t < 12.0) {
            gaps_add(&pushed, gap);
        } else if (t >= 12.0) {
            gaps_add(&after, gap);
            gaps_add(&end, w.px);
        }
    }
    const double backed = gaps_mean(&start) - gaps_mean(&end);
    printf("    closest %.3f m while pushed, then %.3f m; %.3f m backed\n", pushed.closest,
           gaps_mean(&after), backed);
    CHECK(w.rig.loop.armed && w.rig.max_tilt < 15.0 * DEG);
    CHECK(backed > 0.15);
    CHECK(pushed.closest > 0.03);
    CHECK(fabs(gaps_mean(&after) - hold) < TOLERANCE);
}

/* The box is taken away: the robot stops and holds where it was, rather than
 * creeping or wandering off, and follows it again when it comes back. While
 * holding it rocks on its gear play as it does following a box that stands
 * still, so its position is judged as the gaps are: its mean, and its swing,
 * not one sample of it, which lands anywhere in the swing by the noise seed. */
static void test_closed_loop_holds_when_lost(void)
{
    printf("closed_loop_holds_when_lost\n");
    world_t w;
    world_init(&w);
    const double ox = 0.25 + FRONT;
    const double t0 = w.rig.t;
    gaps_t before = {0}, held = {0}, first = {0}, second = {0}, after = {0};

    while (w.rig.t - t0 < 30.0) {
        const double t = w.rig.t - t0;
        const bool away = t >= 8.0 && t < 20.0;
        const double gap = world_step(&w, away ? 10.0 : ox, 0.0);
        if (t >= 4.0 && t < 8.0) {
            gaps_add(&before, w.px); /* here the "gaps" are the robot's position */
        } else if (t >= 12.0 && away) { /* the speed loop has 3 s to come to rest */
            gaps_add(&held, w.px);
            gaps_add(t < 16.0 ? &first : &second, w.px);
            CHECK(w.f.holding);
        } else if (t >= 24.0) {
            gaps_add(&after, gap);
        }
    }
    const double creep = gaps_mean(&second) - gaps_mean(&first);
    printf("    held %.3f m from where it followed (%.3f..%.3f), creeping %.4f m in 4 s; "
           "then %.3f m from it again\n",
           gaps_mean(&held) - gaps_mean(&before), held.closest - gaps_mean(&before),
           held.farthest - gaps_mean(&before), creep, gaps_mean(&after));
    CHECK(fabs(gaps_mean(&held) - gaps_mean(&before)) < SWING);
    CHECK(held.farthest - held.closest < 2.0 * SWING);
    CHECK(fabs(creep) < 0.01);
    CHECK(w.f.found == 2 && !w.f.holding);
    CHECK(fabs(gaps_mean(&after) - target_gap(&w)) < TOLERANCE);
    CHECK(w.rig.loop.armed && w.rig.max_tilt < 15.0 * DEG);
}

/* A box off a front corner, out of the ultrasonic's beam: the IR sensor on
 * that side sees it, the robot turns until the ultrasonic does, then keeps
 * its distance. */
static void test_closed_loop_turns_to_ir(void)
{
    printf("closed_loop_turns_to_ir\n");
    for (int side = 1; side >= -1; side -= 2) {
        world_t w;
        world_init(&w);
        const double ox = 0.2 * cos(40.0 * DEG), oy = side * 0.2 * sin(40.0 * DEG);
        const double t0 = w.rig.t;
        gaps_t after = {0};

        while (w.rig.t - t0 < 15.0) {
            const double gap = world_step(&w, ox, oy);
            if (w.rig.t - t0 >= 8.0) {
                gaps_add(&after, gap);
            }
        }
        const double bearing = atan2(oy - w.py, ox - w.px) - w.rig.plant.s.psi;
        printf("    %s: turned %.0f deg, bearing %.0f deg, gap %.3f m\n",
               side > 0 ? "left" : "right", w.rig.plant.s.psi / DEG, bearing / DEG,
               gaps_mean(&after));
        CHECK(w.rig.plant.s.psi * side > 20.0 * DEG);
        CHECK(fabs(bearing) < SONAR_CONE);
        CHECK(fabs(gaps_mean(&after) - target_gap(&w)) < TOLERANCE);
        CHECK(w.rig.loop.armed && w.rig.max_tilt < 15.0 * DEG);
    }
}

int main(void)
{
    test_speed_for_range();
    test_object_speed();
    test_turns_toward_ir();
    test_holds_when_lost();
    test_closed_loop_follows();
    test_closed_loop_falls_behind();
    test_closed_loop_backs_away();
    test_closed_loop_holds_when_lost();
    test_closed_loop_turns_to_ir();

    printf("%s\n", failures ? "FAILED" : "all follow tests passed");
    return failures ? 1 : 0;
}
