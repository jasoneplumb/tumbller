#include "wander.h"

#include <math.h>

#include "robot.h"

#define DEG (3.14159265f / 180.0f)

/* The fall in the speed target, as a fraction of forward_vel, that restarts
 * stall_settle: about 1 cm of range while slowing. */
#define STEADY_BAND 0.02f

/* s the drive difference's cruising level is smoothed over, and the fraction
 * of the speed target the wheels must be making for it to count as cruising.
 * A graze slows the wheels within 0.15 s of contact. */
#define STEER_REF_TAU 2.0f
#define STEER_REF_SPEED 0.9f

/* s the back-up's wheel speed is smoothed over, for backup_slow: the robot's
 * wheels rock back and forth by about 1 rad/s as it balances. */
#define BACKUP_SPEED_TAU 0.5f

/* xorshift32: small and good enough to pick a turn. */
static uint32_t next_random(tb_wander_t *w)
{
    uint32_t x = w->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    w->rng = x;
    return x;
}

/* Uniform in [0, 1). */
static float random_unit(tb_wander_t *w)
{
    return (float)(next_random(w) >> 8) * (1.0f / 16777216.0f);
}

static void enter(tb_wander_t *w, tb_wander_phase_t phase)
{
    w->phase = phase;
    w->elapsed = 0.0f;
    w->stalled = 0.0f;
    w->near = 0.0f;
    w->steady = 0.0f;
    w->steady_vel = 0.0f;
}

/* Away from the side that was hit; either way after a head-on bump. */
static void choose_turn(tb_wander_t *w)
{
    const float angle = w->turn_min + (w->turn_max - w->turn_min) * random_unit(w);
    const bool coin = (next_random(w) & 0x80000000UL) != 0;
    const bool left = w->side ? w->side < 0 : coin;

    w->turn_goal = left ? angle : -angle;
    w->turned = 0.0f;
}

static void set_off(tb_wander_t *w)
{
    w->front = -INFINITY;
    w->yaw_peak = 0.0f;
    w->steer_ref = 0.0f;
    w->steer_peak = 0.0f;
    w->steer_known = false;
    w->cruise = w->forward_vel;
    enter(w, TB_WANDER_FORWARD);
}

void tb_wander_init(tb_wander_t *w, uint32_t seed)
{
    const float r = (float)TB_WHEEL_RADIUS;

    /* What the robot did in every run so far. These were set as 0.15 m/s,
     * 0.1 m/s, 6 in, 1.5 rad/s^2 and 0.05 rad when wheel travel was read 1.545
     * times low (an encoder count of 890 per turn, not 576). */
    w->forward_vel = 0.232f / r;
    w->backup_vel = 0.155f / r;
    w->backup_dist = 0.235f / r; /* about 9 in; it creeps back some while it settles */
    w->backup_decel = 2.3f;      /* half the default ramp limit */
    w->backup_done = 0.077f;
    /* The back-ups that crawled on 2026-11-27 all but stopped 0.3 to 1.5 rad
     * short; the free ones in data/ were still backing at 5 rad/s or more
     * that close to the end. */
    w->backup_near = 1.5f;
    w->backup_slow = 1.5f;
    w->hold_gain = 0.5f; /* faster oscillates: the ramp lags the setpoint by ~1 s */
    w->turn_rate = 1.0f;
    w->turn_min = 95.0f * DEG;
    w->turn_max = 175.0f * DEG;
    w->turn_gain = 2.0f;
    w->turn_done = 2.0f * DEG;
    w->stall_fraction = 0.3f;
    w->stall_time = 0.15f;
    /* Slowing for the range, the wheels undershoot the falling target: on
     * the robot to 26% of it for a moment (data/wander-chair-leg-2026-11-26.csv),
     * in the model below 30% for longer than stall_time, the target having
     * held for at most 0.24 s by then. */
    w->stall_settle = 0.5f;
    /* In the back-ups in data/, the wheels lagged a ramped target by this
     * for up to 0.57 s; pinned, for 3 s. */
    w->stuck_lag = 0.7f * w->backup_vel;
    w->stuck_time = 1.0f;
    w->propped_tilt = 10.0f * DEG;
    w->backup_settle = 1.0f;
    w->turn_settle = 0.5f;
    w->phase_timeout = 6.0f;
    w->side_yaw = 1.0f;
    /* Grazing a wall gave 0.35 V and head-on bumps at most 0.27 V. */
    w->side_drive = 0.3f;
    /* A left tyre strike was seen 0.35 s after its yaw peak: at 0.5 s that
     * had faded to 7% over side_yaw; at 1 s it is 33% over. */
    w->side_tau = 1.0f;
    /* At forward_vel it closes on a wall at about 0.21 m/s (by the range
     * sensor, data/range-approach-2026-11-23.csv), and the ramp limit takes
     * over a second to stop it from there. Slowed to half by 0.2 m, about 0.15 m from the
     * front of the robot, it stops a few cm short of contact. In contact the
     * sensor read 33 to 61 mm (data/range-approach-2026-11-23.csv). */
    w->slow_range = 0.5f;
    w->stop_range = 0.2f;
    w->slow_fraction = 0.5f;
    w->range_time = 0.075f; /* two readings, 50 ms apart */

    /* xorshift never leaves zero. */
    w->rng = seed ? seed : 0x9E3779B9UL;
    w->bumps = 0;
    w->range_bumps = 0;
    w->ir_bumps = 0;
    w->stuck = 0;
    w->side = 0;
    w->turned = 0.0f;
    w->turn_goal = 0.0f;
    set_off(w);
}

static bool bumped(tb_wander_t *w, const tb_state_t *state, const tb_setpoint_t *target, float dt)
{
    if (state->tilt > w->propped_tilt) {
        return true;
    }
    /* Only once the ramp has reached the speed set, slowed or not: while it
     * ramps the wheels lag the target, and at the start they even run
     * backward. */
    const bool ramped = target->wheel_vel >= 0.95f * w->cruise;

    /* And only once the target has stopped falling for stall_settle: to slow
     * down the robot leans back, and its wheels undershoot the falling
     * target. A fall smaller than STEADY_BAND, the sensor's jitter, does not
     * count. */
    if (target->wheel_vel < w->steady_vel - STEADY_BAND * w->forward_vel) {
        w->steady = 0.0f;
        w->steady_vel = target->wheel_vel;
    } else {
        w->steady += dt;
        w->steady_vel = fmaxf(w->steady_vel, target->wheel_vel);
    }
    const bool settled = w->steady >= w->stall_settle;

    if (ramped && settled && state->wheel_vel < w->stall_fraction * w->cruise) {
        w->stalled += dt;
    } else {
        w->stalled = 0.0f;
    }
    return w->stalled >= w->stall_time;
}

/* The range has stayed inside stop_range for range_time. NaN, infinity and
 * 0 all fail the test, so none of them is near. */
static bool range_near(tb_wander_t *w, float range, float dt)
{
    if (range > 0.0f && range <= w->stop_range) {
        w->near += dt;
    } else {
        w->near = 0.0f;
    }
    return w->near >= w->range_time;
}

/* Fades `*peak` over `tau`, and replaces it with `x` when that is larger
 * either way. */
static void hold_peak(float *peak, float x, float dt, float tau)
{
    *peak -= *peak * dt / tau;
    if (fabsf(x) > fabsf(*peak)) {
        *peak = x;
    }
}

/* Follows the drive's left minus right, `steer`, and holds the fading peak of
 * its rise over its level while cruising. That level is not zero: the yaw
 * loop's integrator holds what the two motors' mismatch needs. */
static void follow_steer(tb_wander_t *w, const tb_state_t *state, const tb_setpoint_t *target,
                         float steer, float dt)
{
    if (!w->steer_known) {
        w->steer_ref = steer;
        w->steer_known = true;
    } else if (target->wheel_vel > 0.0f
               && state->wheel_vel >= STEER_REF_SPEED * target->wheel_vel) {
        w->steer_ref += (steer - w->steer_ref) * fminf(dt / STEER_REF_TAU, 1.0f);
    }
    hold_peak(&w->steer_peak, steer - w->steer_ref, dt, w->side_tau);
}

/* 1 for a peak at least `threshold` positive, -1 negative, else 0. */
static int8_t peak_side(float peak, float threshold)
{
    return (int8_t)(fabsf(peak) < threshold ? 0 : (peak > 0.0f ? 1 : -1));
}

/* The side of a contact: 1 left, -1 right, 0 for none or head-on. A yaw snap
 * is contact on that side. Failing one, the side the yaw loop pushes harder
 * on is held back: a positive drive difference, more on the left, is a left
 * bump. */
static int8_t touch_side(const tb_wander_t *w)
{
    const int8_t snap = peak_side(w->yaw_peak, w->side_yaw);

    return snap ? snap : peak_side(w->steer_peak, w->side_drive);
}

/* The side an IR sensor sees: 1 left, -1 right, 0 for both or neither. */
static int8_t ir_side(uint8_t ir)
{
    const bool left = (ir & TB_IR_LEFT) != 0;
    const bool right = (ir & TB_IR_RIGHT) != 0;

    return (int8_t)(left == right ? 0 : (left ? 1 : -1));
}

/* Sets and returns the forward speed for the range ahead: full beyond
 * slow_range or with no echo, falling in proportion to slow_fraction of it
 * at stop_range. */
static float cruise(tb_wander_t *w, float range)
{
    float fraction = 1.0f;

    if (range > 0.0f && range < w->slow_range) {
        const float span = tb_clampf((range - w->stop_range) / (w->slow_range - w->stop_range),
                                     0.0f, 1.0f);
        fraction = w->slow_fraction + (1.0f - w->slow_fraction) * span;
    }
    w->cruise = w->forward_vel * fraction;
    return w->cruise;
}

/* The back-up's wheels have lagged its speed target, `speed`, for stuck_time
 * net. Only once the ramp has reached the target: while it ramps from going
 * forward, the wheels first roll on forward to lean back. */
static bool backup_stuck(tb_wander_t *w, const tb_state_t *state, const tb_setpoint_t *target,
                         float speed, float dt)
{
    const bool ramped = speed < 0.0f && target->wheel_vel <= 0.95f * speed;

    if (ramped && state->wheel_vel - target->wheel_vel > w->stuck_lag) {
        w->stalled += dt;
    } else {
        w->stalled = fmaxf(w->stalled - dt, 0.0f);
    }
    return w->stalled >= w->stuck_time;
}

/* The back-up, `left` short of its end point, is within backup_near of it
 * and its wheels, smoothed, are turning slower than backup_slow, either way. */
static bool backup_slowed(tb_wander_t *w, const tb_state_t *state, float left, float dt)
{
    w->backup_speed += (state->wheel_vel - w->backup_speed) * fminf(dt / BACKUP_SPEED_TAU, 1.0f);
    return left <= w->backup_near && fabsf(w->backup_speed) < w->backup_slow;
}

/* Speed toward the back-up's end point: while backing up, up to backup_vel
 * and slowing into the end at backup_decel; while holding there afterwards,
 * gently, in proportion to the distance off. */
static float toward_end(const tb_wander_t *w, const tb_state_t *state)
{
    const float error = w->front - w->backup_dist - state->wheel_pos;
    const float distance = fabsf(error);
    float speed = fminf(w->backup_vel, sqrtf(2.0f * w->backup_decel * distance));

    if (w->phase != TB_WANDER_BACKUP) {
        speed = fminf(speed, w->hold_gain * distance);
    }
    return copysignf(speed, error);
}

bool tb_wander_step(tb_wander_t *w, const tb_state_t *state, const tb_setpoint_t *target,
                    const tb_command_t *drive, float range, uint8_t ir, float dt,
                    tb_setpoint_t *sp)
{
    bool restart = false;

    w->elapsed += dt;
    *sp = (tb_setpoint_t){0};

    switch (w->phase) {
    case TB_WANDER_FORWARD:
        /* A robot that bounces off what it hit is already backing away by
         * the time the stall is seen, so the back-up is measured from the
         * furthest point reached. */
        w->front = fmaxf(w->front, state->wheel_pos);
        /* The side's yaw spike and drive difference come a few tenths of a
         * second before the stall is seen, so their peaks are held, fading. */
        hold_peak(&w->yaw_peak, state->yaw_rate, dt, w->side_tau);
        follow_steer(w, state, target, drive->left - drive->right, dt);
        /* Both run every period, to keep their timers. */
        const bool touched = bumped(w, state, target, dt);
        const bool seen = range_near(w, range, dt);
        const bool sided = (ir & (TB_IR_LEFT | TB_IR_RIGHT)) != 0;
        if (touched || seen || sided) {
            w->bumps++;
            /* Contact on one side, which a stop by range can come with too;
             * failing that, the side an IR sensor sees. */
            const int8_t side = touch_side(w);
            w->side = side ? side : ir_side(ir);
            if (!touched) {
                if (seen) {
                    w->range_bumps++;
                } else {
                    w->ir_bumps++;
                }
            }
            enter(w, TB_WANDER_BACKUP);
            w->backup_speed = state->wheel_vel;
        } else {
            sp->wheel_vel = cruise(w, range);
            break;
        }
        /* fall through */
    case TB_WANDER_BACKUP: {
        const float left = state->wheel_pos - (w->front - w->backup_dist);
        const bool slowed = backup_slowed(w, state, left, dt);
        if (backup_stuck(w, state, target, toward_end(w, state), dt)) {
            /* The end point moves to here, so the settle and the turn hold
             * the robot where it is instead of pushing on. */
            w->front = state->wheel_pos + w->backup_dist;
            w->stuck++;
            restart = true;
            enter(w, TB_WANDER_BACKUP_SETTLE);
        } else if (left <= w->backup_done || slowed || w->elapsed >= w->phase_timeout) {
            enter(w, TB_WANDER_BACKUP_SETTLE);
        }
        sp->wheel_vel = toward_end(w, state);
        break;
    }
    case TB_WANDER_BACKUP_SETTLE:
        sp->wheel_vel = toward_end(w, state);
        if (w->elapsed >= w->backup_settle) {
            choose_turn(w);
            enter(w, TB_WANDER_TURN);
            sp->yaw_rate = copysignf(w->turn_rate, w->turn_goal);
        }
        break;
    case TB_WANDER_TURN: {
        /* Turning in place leaves wheel_pos, the mean of the wheels, alone. */
        sp->wheel_vel = toward_end(w, state);
        w->turned += state->yaw_rate * dt;
        /* Slow as the goal nears, so the turn does not coast past it. */
        const float left = w->turn_goal - w->turned;
        if (fabsf(left) <= w->turn_done || w->elapsed >= w->phase_timeout) {
            enter(w, TB_WANDER_TURN_SETTLE);
        } else {
            sp->yaw_rate = tb_clampf(w->turn_gain * left, -w->turn_rate, w->turn_rate);
        }
        break;
    }
    case TB_WANDER_TURN_SETTLE:
        sp->wheel_vel = toward_end(w, state);
        if (w->elapsed >= w->turn_settle) {
            set_off(w);
            sp->wheel_vel = cruise(w, range);
        }
        break;
    }
    return restart;
}
