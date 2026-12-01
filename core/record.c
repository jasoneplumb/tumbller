#include "record.h"

#include <math.h>

#define DEG (3.14159265f / 180.0f)

/* Steps per unit for each field, and the report line's units per step. */
#define TILT_STEP (0.5f * DEG) /* rad */
#define WHEEL_STEP 0.1f        /* rad/s */
#define YAW_STEP 0.05f         /* rad/s */
#define DRIVE_STEP 0.05f       /* V */

static int8_t quantise(float value, float step)
{
    if (!isfinite(value)) {
        return 0;
    }
    return (int8_t)lroundf(tb_clampf(value / step, -127.0f, 127.0f));
}

void tb_record_clear(tb_record_t *r)
{
    r->next = 0;
    r->count = 0;
}

void tb_record_push(tb_record_t *r, const tb_record_sample_t *s)
{
    r->samples[r->next] = *s;
    r->next = (uint8_t)((r->next + 1U) % TB_RECORD_LEN);
    if (r->count < TB_RECORD_LEN) {
        r->count++;
    }
}

const tb_record_sample_t *tb_record_at(const tb_record_t *r, uint8_t i)
{
    const uint8_t oldest = r->count < TB_RECORD_LEN ? 0U : r->next;

    return &r->samples[(oldest + i) % TB_RECORD_LEN];
}

tb_record_sample_t tb_record_encode(const tb_state_t *state, float drive, uint8_t wander,
                                    bool armed, uint8_t mode)
{
    return (tb_record_sample_t){
        .tilt = quantise(state->tilt, TILT_STEP),
        .wheel_vel = quantise(state->wheel_vel, WHEEL_STEP),
        .yaw_rate = quantise(state->yaw_rate, YAW_STEP),
        .drive = quantise(drive, DRIVE_STEP),
        .flags = (uint8_t)((wander & 0x07U) | (armed ? 0x08U : 0U) | ((mode & 0x03U) << 4)),
    };
}

int16_t tb_record_tilt_cdeg(const tb_record_sample_t *s)
{
    return (int16_t)(s->tilt * 50);
}

int16_t tb_record_wheel_crad_s(const tb_record_sample_t *s)
{
    return (int16_t)(s->wheel_vel * 10);
}

int16_t tb_record_yaw_crad_s(const tb_record_sample_t *s)
{
    return (int16_t)(s->yaw_rate * 5);
}

int16_t tb_record_drive_mv(const tb_record_sample_t *s)
{
    return (int16_t)(s->drive * 50);
}

uint8_t tb_record_wander(const tb_record_sample_t *s)
{
    return s->flags & 0x07U;
}

bool tb_record_armed(const tb_record_sample_t *s)
{
    return (s->flags & 0x08U) != 0;
}

uint8_t tb_record_mode(const tb_record_sample_t *s)
{
    return (uint8_t)((s->flags >> 4) & 0x03U);
}
