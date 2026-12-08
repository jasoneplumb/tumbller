#include "control.h"

#include <math.h>
#include <string.h>

static const tb_controller_t *active_ctrl(const tb_loop_t *loop)
{
    return loop->ctrls[loop->active];
}

static bool state_finite(const tb_state_t *s)
{
    return isfinite(s->tilt) && isfinite(s->tilt_rate) && isfinite(s->wheel_pos)
        && isfinite(s->wheel_vel) && isfinite(s->yaw_rate);
}

/* Comparisons against NaN are all false, so a bad sample would otherwise slip
 * past both the tilt cutoff and the output clamp. */
static void fault(tb_loop_t *loop, tb_command_t *out)
{
    loop->armed = false;
    loop->faults++;
    loop->saturated = 0.0f;
    loop->rest = 0.0f;
    loop->standup = 0.0f;
    loop->standup_spent = true;
    loop->clear = 0.0f;
    loop->still = 0.0f;
    loop->est->reset(loop->est->ctx);
    out->left = 0.0f;
    out->right = 0.0f;
}

void tb_loop_init(tb_loop_t *loop, const tb_estimator_t *est,
                  const tb_controller_t *const *ctrls, uint8_t ctrl_count,
                  const tb_limits_t *limits)
{
    loop->est = est;
    loop->ctrls = ctrls;
    loop->ctrl_count = ctrl_count;
    loop->active = 0;
    loop->armed = false;
    loop->faults = 0;
    loop->saturated = 0.0f;
    loop->rest = 0.0f;
    loop->standup = 0.0f;
    loop->standup_spent = false;
    loop->clear = 0.0f;
    loop->capture = false;
    loop->track = false;
    loop->still = 0.0f;
    loop->limits = *limits;
    loop->state = (tb_state_t){0};
    loop->target = (tb_setpoint_t){0};
    est->reset(est->ctx);
}

/* Lying still at a lean it may stand up from, the voltage it also needs
 * aside. */
static bool resting(const tb_loop_t *loop)
{
    const tb_limits_t *lim = &loop->limits;
    const float tilt = fabsf(loop->state.tilt);

    return lim->rest_max > lim->rest_min && tilt >= lim->rest_min && tilt <= lim->rest_max
        && fabsf(loop->state.tilt_rate) < lim->rest_rate;
}

void tb_loop_step(tb_loop_t *loop, const tb_sensors_t *in,
                  const tb_setpoint_t *sp, float dt, tb_command_t *out)
{
    const tb_limits_t *lim = &loop->limits;

    loop->est->update(loop->est->ctx, in, dt, &loop->state);
    /* From here every angle is measured from the trim. */
    const float read = loop->state.tilt;
    loop->state.tilt = read - lim->trim;

    /* Written so that a NaN battery reading fails it too. A non-positive
     * limit would invert the output clamp. */
    if (!state_finite(&loop->state) || !(in->vbat > 0.0f)) {
        fault(loop, out);
        return;
    }

    const tb_controller_t *ctrl = active_ctrl(loop);
    const float limit = in->vbat < lim->v_max ? in->vbat : lim->v_max;

    /* A run's first arming, held still within `trim_max` read: the trim
     * becomes the tilt read. With a trim saved (not 0), only within
     * `rest_min` of it: further, it is resting on a stand, and stands up from
     * there below. With none, anywhere. */
    const bool banded = lim->trim != 0.0f;
    const bool reach = fabsf(read) < lim->trim_max
        && (!banded || fabsf(loop->state.tilt) < lim->rest_min);
    if (loop->capture && !loop->armed) {
        const bool held = reach && fabsf(loop->state.tilt_rate) < lim->rest_rate;
        loop->still = held ? loop->still + dt : 0.0f;
        if (held && loop->still >= lim->capture_time) {
            loop->limits.trim = read;
            loop->state.tilt = 0.0f; /* from the new trim: it arms below */
            loop->capture = false;
        }
    }

    const float tilt = fabsf(loop->state.tilt);
    const bool past = tilt > lim->tilt_cutoff || fabsf(read) > TB_TILT_READ_MAX;

    if (loop->armed && loop->standup > 0.0f) {
        loop->standup -= dt;
        if (tilt < lim->tilt_rearm) {
            loop->standup = 0.0f; /* up: balancing from here */
        } else if (!(loop->standup > 0.0f) || past) {
            loop->armed = false;
            loop->standup = 0.0f;
            loop->standup_spent = true;
        }
    } else if (loop->armed && past) {
        /* A fall can come to rest inside the window; that is no stand. */
        loop->armed = false;
        loop->standup_spent = true;
    } else if (!loop->armed && !loop->capture && tilt < lim->tilt_rearm) {
        ctrl->reset(ctrl->ctx);
        loop->target = (tb_setpoint_t){0};
        loop->armed = true;
        loop->standup_spent = false;
    }

    /* Capturing, it does not stand up from where it could capture.
     * With a trim saved that is nowhere it rests: the window starts where the
     * capture band ends, at `rest_min` from the trim. */
    if (!loop->armed && !loop->standup_spent && resting(loop)
        && !(loop->capture && reach)
        && limit >= lim->standup_v_min) {
        loop->rest += dt;
        if (loop->rest >= lim->rest_time) {
            ctrl->reset(ctrl->ctx);
            loop->target = (tb_setpoint_t){0};
            loop->armed = true;
            loop->standup = lim->standup_time;
            loop->rest = 0.0f;
            /* Away from the stand once up: it leans toward it. */
            loop->clear = loop->state.tilt > 0.0f ? -lim->standup_clear : lim->standup_clear;
        }
    } else {
        loop->rest = 0.0f;
    }
    if (loop->armed) {
        loop->capture = false; /* however it armed, the run has started */
    }

    if (!loop->armed) {
        out->left = 0.0f;
        out->right = 0.0f;
        loop->saturated = 0.0f;
        loop->clear = 0.0f;
        return;
    }

    /* A step in commanded speed would demand more lean than the motors can
     * catch, so every controller sees a ramp instead. */
    const float accel = lim->wheel_accel_max;
    const float dv = accel * dt;
    float want = sp->wheel_vel;
    if (sp->wheel_vel != 0.0f || sp->yaw_rate != 0.0f) {
        loop->clear = 0.0f; /* a drive takes over from the move off the stand */
    }
    const bool up = !(loop->standup > 0.0f); /* not standing up */
    const bool moving_off = loop->clear != 0.0f && up;
    /* Balancing steadily, the trim follows the mean tilt read: the tilt
     * measured from it is how far it is off. Leaning on something inside the
     * cutoff is not balancing. A stand-up from inside the re-arm window
     * (`rest_min` is below it) is up the period after it starts. */
    const bool standing = loop->standup > 0.0f;
    if (loop->track && !moving_off && !standing && tilt < lim->tilt_rearm
        && loop->target.wheel_vel == 0.0f) {
        /* A step that would leave `trim_max` is not taken: it stops there. */
        const float trim = lim->trim + dt * (1.0f / TB_TRIM_TAU) * loop->state.tilt;
        if (fabsf(trim) <= lim->trim_max) {
            loop->limits.trim = trim;
        }
    }
    if (moving_off) {
        /* No faster than it can stop from in the travel left. */
        const float speed = sqrtf(2.0f * accel * fabsf(loop->clear));
        want = copysignf(speed < lim->standup_clear_vel ? speed : lim->standup_clear_vel,
                         loop->clear);
    }
    loop->target.wheel_vel = tb_clampf(want, loop->target.wheel_vel - dv,
                                       loop->target.wheel_vel + dv);
    loop->target.yaw_rate = sp->yaw_rate;

    /* The speed loop's integral holds the wheels where the target has
     * travelled, so the hold point moves with it. Done once past the end, or
     * within a fraction of an encoder edge of it. */
    if (moving_off) {
        const float left = loop->clear - loop->target.wheel_vel * dt;
        loop->clear = (left > 0.0f) == (loop->clear > 0.0f) && fabsf(left) > 1e-3f ? left : 0.0f;
    }

    ctrl->step(ctrl->ctx, &loop->state, &loop->target, dt, limit, out);

    if (!isfinite(out->left) || !isfinite(out->right)) {
        fault(loop, out);
        return;
    }
    out->left = tb_clampf(out->left, -limit, limit);
    out->right = tb_clampf(out->right, -limit, limit);

    /* Balancing needs headroom; a motor pinned at the limit for long means
     * the robot is out of control, or off the ground with its wheels free.
     * Not while the tilt rate runs against the drive by more than
     * TB_SAT_CATCH_RATE: on the ground, catching a lean. Wheels
     * spinning free, or a lean beyond the drive's reach, do not turn the body
     * back. Such a period pauses the count; it does not clear it. Off the
     * limit it drains at TB_SAT_LEAK.
     *
     * The drive is the two motors' sum, as it is their sum that pitches the
     * body: in a turn one motor may be pinned while the other drives the
     * other way. Done on the bits, since each float compare costs flash: the
     * rate with its sign flipped when that sum is negative is below
     * -TB_SAT_CATCH_RATE exactly when its bits, unsigned, are above that
     * value's. The rate is finite, checked above. */
    if (up && (fabsf(out->left) >= limit || fabsf(out->right) >= limit)) {
        const float against = -TB_SAT_CATCH_RATE, sum = out->left + out->right;
        uint32_t rate, drive, catching;
        memcpy(&rate, &loop->state.tilt_rate, sizeof rate);
        memcpy(&drive, &sum, sizeof drive);
        memcpy(&catching, &against, sizeof catching);
        if ((rate ^ (drive & 0x80000000UL)) <= catching) {
            loop->saturated += dt;
        }
    } else if (up) {
        const float left = loop->saturated - TB_SAT_LEAK * dt;
        loop->saturated = left > 0.0f ? left : 0.0f;
    } else {
        loop->saturated = 0.0f;
    }
}

#define TRIM_STEP (0.25f * 0.017453293f) /* rad per count of the byte */
#define TRIM_COUNTS 120                  /* TB_TRIM_MAX in counts */

uint8_t tb_trim_byte(float trim)
{
    return (uint8_t)~(uint8_t)lroundf(trim * (1.0f / TRIM_STEP));
}

float tb_trim_from_byte(uint8_t byte)
{
    const int8_t q = (int8_t)(uint8_t)~byte;

    return q < -TRIM_COUNTS || q > TRIM_COUNTS ? 0.0f : (float)q * TRIM_STEP;
}

void tb_loop_restart(tb_loop_t *loop)
{
    const tb_controller_t *ctrl = active_ctrl(loop);
    ctrl->reset(ctrl->ctx);
    loop->target = (tb_setpoint_t){0};
    loop->clear = 0.0f;
}

tb_status_t tb_loop_select(tb_loop_t *loop, uint8_t index)
{
    if (index >= loop->ctrl_count) {
        return TB_ERR_INDEX;
    }
    if (index == loop->active) {
        return TB_OK;
    }
    if (loop->armed && fabsf(loop->state.tilt) > loop->limits.tilt_switch) {
        return TB_ERR_TILT;
    }
    loop->active = index;
    if (loop->armed) {
        const tb_controller_t *ctrl = active_ctrl(loop);
        ctrl->reset(ctrl->ctx);
    }
    return TB_OK;
}

void tb_wheel_init(tb_wheel_t *wheel, uint8_t persist, float rate_limit)
{
    wheel->edges = 0;
    wheel->dir = 1;
    wheel->opposed = 0;
    wheel->persist = persist;
    wheel->rate = 0.0f;
    wheel->rate_limit = rate_limit;
}

void tb_wheel_update(tb_wheel_t *wheel, uint16_t new_edges, float volts)
{
    wheel->rate += 0.5f * ((float)new_edges - wheel->rate);

    /* Count how long the voltage has pushed against the assumed direction.
     * Zero, or NaN, counts as not pushing. */
    if ((volts > 0.0f && wheel->dir < 0) || (volts < 0.0f && wheel->dir > 0)) {
        if (wheel->opposed < UINT8_MAX) {
            wheel->opposed++;
        }
    } else {
        wheel->opposed = 0;
    }

    if (wheel->opposed >= wheel->persist && wheel->rate < wheel->rate_limit) {
        wheel->dir = (int8_t)-wheel->dir;
        wheel->opposed = 0;
    }
    wheel->edges += (int32_t)wheel->dir * new_edges;
}
