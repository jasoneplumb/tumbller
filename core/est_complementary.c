/*
 * Complementary-filter estimator: the gyro is trusted over short horizons and
 * the accelerometer's gravity direction over long ones. Gyro bias is not
 * estimated.
 */
#include "control.h"

#include <math.h>

static void reset(void *ctx)
{
    tb_est_complementary_t *e = ctx;
    e->tilt = 0.0f;
    e->enc_vel = 0.0f;
    e->enc_prev = 0.0f;
    e->primed = false;
}

static void update(void *ctx, const tb_sensors_t *in, float dt, tb_state_t *out)
{
    tb_est_complementary_t *e = ctx;

    /* At rest, a forward lean of tilt reads accel_x = -g sin(tilt). */
    const float accel_tilt = atan2f(-in->accel_x, in->accel_z);
    const float enc = 0.5f * (in->enc_left + in->enc_right);

    if (!e->primed) {
        e->tilt = accel_tilt;
        e->enc_prev = enc;
        e->primed = true;
    }

    const float a = e->tilt_tau / (e->tilt_tau + dt);
    e->tilt = a * (e->tilt + in->gyro_pitch * dt) + (1.0f - a) * accel_tilt;

    /* Encoder counts are coarse at this sample rate, so the difference is
     * low-pass filtered. */
    const float b = dt / (e->vel_tau + dt);
    e->enc_vel += b * ((enc - e->enc_prev) / dt - e->enc_vel);
    e->enc_prev = enc;

    /* Encoders measure the wheel relative to the body; add the body's own
     * rotation to get the wheel relative to the ground. */
    out->tilt = e->tilt;
    out->tilt_rate = in->gyro_pitch;
    out->wheel_pos = enc + e->tilt;
    out->wheel_vel = e->enc_vel + in->gyro_pitch;
    out->yaw_rate = in->gyro_yaw;
}

void tb_est_complementary_init(tb_est_complementary_t *ctx, tb_estimator_t *iface)
{
    ctx->tilt_tau = 0.5f;
    ctx->vel_tau = 0.05f;
    reset(ctx);

    iface->name = "complementary";
    iface->reset = reset;
    iface->update = update;
    iface->ctx = ctx;
}
