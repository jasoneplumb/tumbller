/*
 * Cascaded PID: a PD loop on tilt, a PI loop on wheel velocity and a PI loop
 * on yaw rate, summed into the two motor voltages.
 *
 * The velocity loop has positive feedback on purpose. To slow down, the robot
 * must first lean back, and it can only lean back by driving the wheels
 * further forward.
 */
#include "control.h"

static void reset(void *ctx)
{
    tb_pid_t *p = ctx;
    p->vel_integral = 0.0f;
    p->yaw_integral = 0.0f;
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
    reset(ctx);

    iface->name = name;
    iface->reset = reset;
    iface->step = step;
    iface->params = ctx->params;
    iface->param_count = TB_PID_PARAM_COUNT;
    iface->ctx = ctx;
}
