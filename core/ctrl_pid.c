/*
 * Cascaded PID: a PD loop on tilt, a PI loop on wheel velocity and a PI loop
 * on yaw rate, summed into the two motor voltages.
 *
 * The velocity loop has positive feedback on purpose. To slow down, the robot
 * must first lean back, and it can only lean back by driving the wheels
 * further forward.
 */
#include "control.h"

#include <math.h>

/* The stiction dither starts once the speed target passes STICK_T either
 * way, reaches full size at twice that, and fades out as the wheels speed up
 * to STICK_W, rad/s. Each half of its square wave lasts STICK_HALF control
 * periods: 30 ms at the firmware's 200 Hz, about 17 Hz in all. STICK_T is
 * above most of the targets follow holds a point with and well under
 * wander's 4.6 and 6.8 rad/s. In the model a saturation-stop catch and the
 * range stop's dip, each within a percent of its bound, also pass at 1.25
 * under the gate's noise seeds but not at 2 (#48). */
#define STICK_T 1.25f
#define STICK_W 1.0f
#define STICK_HALF 6U

static void reset(void *ctx)
{
    tb_pid_t *p = ctx;
    p->vel_integral = 0.0f;
    p->yaw_integral = 0.0f;
    p->dither = 0;
}

/* The stiction dither for this period, in volts, for both motors.
 *
 * On a floor that holds the wheels until the drive passes a breakaway
 * voltage, a set-off's first drives are too small to turn them, so the speed
 * target climbs, the lean it asks for grows, and the wheels break free late
 * with a lean that is hard to catch or a back-up that crawls (#48). A steady
 * extra voltage in the direction of travel does not help: the tilt loop
 * cancels it with a degree or two of lean. A square wave of `v_stick` each
 * way, faster than the body can follow, frees the wheels every half-cycle
 * and adds almost nothing to the mean drive.
 *
 * It runs only with the wheels near a standstill and a target well away
 * from one. Balancing in place, the small targets wander and follow hold a
 * point with (while the wheels swing about 1 rad/s on the gears' play), and
 * braking with the wheels faster than STICK_W are left as they were. On a
 * hard floor it still runs briefly as a drive sets off or reverses (the
 * wheels roll back to lean into the motion), and a robot pinned against
 * something with a target looks the same from here. */
static float dither(tb_pid_t *p, const tb_state_t *state, const tb_setpoint_t *sp)
{
    const float v_stick = p->params[TB_PID_V_STICK];
    const float still = 1.0f - fabsf(state->wheel_vel) * (1.0f / STICK_W);
    const float want = fabsf(sp->wheel_vel) * (1.0f / STICK_T) - 1.0f;

    /* Negated comparisons, so that a NaN gain also turns it off. */
    if (!(v_stick > 0.0f) || !(still > 0.0f) || !(want > 0.0f)) {
        p->dither = 0;
        return 0.0f;
    }
    /* Advanced before use, so the first half-cycle is one period short. */
    p->dither = (uint8_t)((p->dither + 1U) % (2U * STICK_HALF));
    const float size = v_stick * still * (want < 1.0f ? want : 1.0f);
    return p->dither < STICK_HALF ? size : -size;
}

/* Anti-windup: hold the integrator while a motor command is past the limit
 * and the increment would push it further. `a` and `b` are the two motor
 * commands, each signed so that it rises with this integrator. */
static float integrate(float integral, float increment, float a, float b,
                       float v_limit, float int_limit)
{
    const float hi = a > b ? a : b;
    const float lo = a < b ? a : b;

    /* A limit of zero switches the integrator off. Negative or NaN limits are
     * treated the same way, since they would invert the clamp below. */
    if (!(int_limit > 0.0f)) {
        return 0.0f;
    }

    if ((increment > 0.0f && hi > v_limit) || (increment < 0.0f && lo < -v_limit)) {
        return integral;
    }
    return tb_clampf(integral + increment, -int_limit, int_limit);
}

static void step(void *ctx, const tb_state_t *state, const tb_setpoint_t *sp,
                 float dt, float v_limit, tb_command_t *out)
{
    tb_pid_t *p = ctx;
    const float *k = p->params;
    const float int_limit = k[TB_PID_INT_LIMIT];
    const float vel_err = state->wheel_vel - sp->wheel_vel;
    const float yaw_err = sp->yaw_rate - state->yaw_rate;

    const float drive = k[TB_PID_KP_TILT] * state->tilt
                      + k[TB_PID_KD_TILT] * state->tilt_rate
                      + k[TB_PID_KP_VEL] * vel_err
                      + p->vel_integral;
    const float turn = k[TB_PID_KP_YAW] * yaw_err + p->yaw_integral;

    out->left = drive - turn;
    out->right = drive + turn;

    p->vel_integral = integrate(p->vel_integral, k[TB_PID_KI_VEL] * vel_err * dt,
                                out->left, out->right, v_limit, int_limit);
    p->yaw_integral = integrate(p->yaw_integral, k[TB_PID_KI_YAW] * yaw_err * dt,
                                out->right, -out->left, v_limit, int_limit);

    /* Added after the integrators, so that their anti-windup never sees it.
     * Left out when it would take either motor past the limit: a drive held
     * at the limit must stay there for the loop's saturation count, which
     * stops a robot that is pinned or picked up. */
    const float d = dither(p, state, sp);
    if (fabsf(out->left) + fabsf(d) <= v_limit && fabsf(out->right) + fabsf(d) <= v_limit) {
        out->left += d;
        out->right += d;
    }
}

void tb_pid_init(tb_pid_t *ctx, tb_controller_t *iface, const char *name)
{
    /* Designed for the robot with a phone on top (#11, docs/behaviour.md),
     * by a search on the identified plant with the phone added; `tools/
     * gains.py score --phone` checks them there (docs/simulation.md). With
     * the gains before, 27, 1.5, 0.583 and 0.259, the loaded model falls when
     * driving, and the loaded robot rocked five times as much. On the
     * unloaded model these rock about half as much as those did, but change
     * the drive's sign more often, which is how the model shows shaking
     * (docs/simulation.md, "Choosing the gains"). The tilt rate gain stays
     * under 3.0, which shook on the robot at about 10 Hz. */
    ctx->params[TB_PID_KP_TILT] = 42.319f;
    ctx->params[TB_PID_KD_TILT] = 1.184f;
    ctx->params[TB_PID_KP_VEL] = 0.636f;
    ctx->params[TB_PID_KI_VEL] = 0.267f;
    ctx->params[TB_PID_KP_YAW] = 0.5f;
    ctx->params[TB_PID_KI_YAW] = 5.0f;
    ctx->params[TB_PID_INT_LIMIT] = 4.0f;
    /* On carpet the motors and floor together needed about 0.8 to 1 V
     * before the wheels turned. Set live with `p 7 MILLI`. */
    ctx->params[TB_PID_V_STICK] = 1.0f;
    reset(ctx);

    iface->name = name;
    iface->reset = reset;
    iface->step = step;
    iface->params = ctx->params;
    iface->param_count = TB_PID_PARAM_COUNT;
    iface->ctx = ctx;
}
