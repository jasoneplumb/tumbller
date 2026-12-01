/*
 * Flight recorder: the last TB_RECORD_LEN samples of a run, five bytes each,
 * so a run with no host attached can be read back afterwards. This is the
 * encoding and the ring; when to sample and where to keep it are the
 * caller's.
 */
#ifndef TB_RECORD_H
#define TB_RECORD_H

#include <stdbool.h>
#include <stdint.h>

#include "control.h"

#define TB_RECORD_LEN 80 /* samples */
#define TB_RECORD_HZ 10  /* samples per second the firmware takes */

/* Each field saturates at +-127 steps: tilt in 0.5 deg (to 63.5 deg), wheel
 * speed in 0.1 rad/s, yaw rate in 0.05 rad/s, mean motor drive in 0.05 V. */
typedef struct {
    int8_t tilt;
    int8_t wheel_vel;
    int8_t yaw_rate;
    int8_t drive;
    uint8_t flags; /* bits 0-2 wander phase as reported, bit 3 armed, bits 4-5 mode */
} tb_record_sample_t;

typedef struct {
    tb_record_sample_t samples[TB_RECORD_LEN];
    uint8_t next;  /* where the next sample goes */
    uint8_t count; /* samples held, up to TB_RECORD_LEN */
} tb_record_t;

void tb_record_clear(tb_record_t *r);
/* Adds a sample, overwriting the oldest once full. */
void tb_record_push(tb_record_t *r, const tb_record_sample_t *s);
/* Sample `i` counting from the oldest held; `i` must be below `count`. */
const tb_record_sample_t *tb_record_at(const tb_record_t *r, uint8_t i);

/* `drive` in V; `wander` is the report line's wander phase (0..7). */
tb_record_sample_t tb_record_encode(const tb_state_t *state, float drive, uint8_t wander,
                                    bool armed, uint8_t mode);

/* Back to the report line's units. */
int16_t tb_record_tilt_cdeg(const tb_record_sample_t *s);
int16_t tb_record_wheel_crad_s(const tb_record_sample_t *s);
int16_t tb_record_yaw_crad_s(const tb_record_sample_t *s);
int16_t tb_record_drive_mv(const tb_record_sample_t *s);
uint8_t tb_record_wander(const tb_record_sample_t *s);
bool tb_record_armed(const tb_record_sample_t *s);
uint8_t tb_record_mode(const tb_record_sample_t *s);

#endif
