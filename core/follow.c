#include "follow.h"

#include <math.h>

#include "robot.h"

void tb_follow_init(tb_follow_t *f, float target_range, const tb_state_t *state)
{
    const float r = (float)TB_WHEEL_RADIUS;

    f->target_range = target_range > 0.0f ? target_range : 0.2f;
    /* The stock firmware follows from 3 to 35 cm. In contact with a wall the
     * sensor read 33 to 61 mm (data/range-approach-2026-11-23.csv). Out to
     * 50 cm, where wander starts to slow, an object that pulls away has room
     * to be caught. */
    f->min_range = 0.03f;
    f->max_range = 0.5f;
    f->gain = 0.5f;
    f->deadband = 0.02f;
    f->speed_tau = 1.0f;
    f->max_vel = 0.46f / r; /* `d`'s limit */
    /* Half the default ramp limit, as wander's back-up slows by: the rest
     * covers the lean the robot needs before it can slow. */
    f->brake_decel = 2.3f;
    f->stop_range = 0.1f;
    f->turn_rate = 0.8f;
    f->lost_time = 1.0f;
    f->hold_gain = 0.5f; /* as wander's: faster oscillates */

    f->holding = true;
    f->tracked = false;
    f->lost = f->lost_time;
    f->hold_pos = state->wheel_pos;
    f->object = 0.0f;
    f->object_vel = 0.0f;
    f->found = 0;
}

/* The range is an object's: a reading inside the window. NaN and infinity
 * fail the test. */
static bool in_range(const tb_follow_t *f, float range)
{
    return range >= f->min_range && range <= f->max_range;
}

/* Follows the object's position along the robot's path, the range ahead of
 * the wheels, and smooths its rate of change: the object's speed. The range
 * is read every 50 ms and held between, so the rate comes in steps that the
 * smoothing evens out. Starts again from rest whenever the range was lost. */
static void track(tb_follow_t *f, const tb_state_t *state, float range, float dt)
{
    const float object = state->wheel_pos + range / (float)TB_WHEEL_RADIUS;

    if (f->tracked) {
        const float rate = (object - f->object) / dt;
        f->object_vel += (rate - f->object_vel) * fminf(dt / f->speed_tau, 1.0f);
    } else {
        f->object_vel = 0.0f;
    }
    f->object = object;
    f->tracked = true;
}

void tb_follow_step(tb_follow_t *f, const tb_state_t *state, float range, uint8_t ir, float dt,
                    tb_setpoint_t *sp)
{
    const bool left = (ir & TB_IR_LEFT) != 0;
    const bool right = (ir & TB_IR_RIGHT) != 0;
    const bool ranged = in_range(f, range);

    *sp = (tb_setpoint_t){0};

    if (ranged || left || right) {
        if (f->holding) {
            f->found++;
        }
        f->lost = 0.0f;
        f->holding = false;
    } else if (!f->holding) {
        f->lost += dt;
        f->holding = f->lost >= f->lost_time;
    }

    if (ranged) {
        track(f, state, range, dt);
    } else if (f->tracked) {
        /* Where the ramp limit, twice brake_decel, can stop the robot from
         * here: a hold point behind it would drive it back. */
        const float v = state->wheel_vel;
        f->tracked = false;
        f->hold_pos = state->wheel_pos + v * fabsf(v) / (4.0f * f->brake_decel);
    }

    if (!ranged) {
        /* Seen only from the side, by both or one, or for a while by
         * neither: back to where the range was last seen, gently. */
        sp->wheel_vel = tb_clampf(f->hold_gain * (f->hold_pos - state->wheel_pos), -f->max_vel,
                                  f->max_vel);
    } else {
        const float off = range - f->target_range;
        const float beyond = copysignf(fmaxf(fabsf(off) - f->deadband, 0.0f), off);
        const float room = fmaxf(range - f->stop_range, 0.0f) / (float)TB_WHEEL_RADIUS;
        const float brake = sqrtf(2.0f * f->brake_decel * room);
        sp->wheel_vel = tb_clampf(f->object_vel + f->gain * beyond / (float)TB_WHEEL_RADIUS,
                                  -f->max_vel, fminf(f->max_vel, brake));
    }
    if (left != right) {
        sp->yaw_rate = left ? f->turn_rate : -f->turn_rate;
    }
}
