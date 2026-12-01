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
    /* From an LQR design on the guessed plant in sim/plant.h, except the tilt
     * rate gain: 3.0 shook on the robot at about 10 Hz and 1.5 did not. The
     * speed gains were 0.9 and 0.4 with wheel speeds read 1.545 times low
     * (an encoder count of 890 per turn, not 576); these are the same gains
     * in true units, so the robot behaves as it did. A search on the
     * identified plant (tools/gains.py; docs/simulation.md, "Choosing the
     * gains") found nothing better that is not also closer to shaking. */
    ctx->params[TB_PID_KP_TILT] = 27.0f;
    ctx->params[TB_PID_KD_TILT] = 1.5f;
    ctx->params[TB_PID_KP_VEL] = 0.9f / 1.545f;
    ctx->params[TB_PID_KI_VEL] = 0.4f / 1.545f;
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
