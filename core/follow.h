/*
 * Follow: keep a set distance from an object ahead. It drives toward
 * an object the ultrasonic sensor sees farther than `target_range` and backs
 * away from one closer, so it covers both of the stock firmware's follow
 * modes, forward and backward. It only chooses setpoints; the control loop
 * still balances and ramps them (the speed limit and ramp are those of `d`),
 * and the caller ends it when the loop disarms.
 *
 * Speed: the object's own speed, plus `gain` times the range's error from
 * `target_range` beyond `deadband`, up to `max_vel` either way. The object's
 * speed is how fast the range changes plus how fast the robot goes, smoothed
 * over `speed_tau`: with it the robot keeps pace with a moving object instead
 * of lagging it by its speed over the gain. Closing, it goes no faster than
 * it could stop from, at `brake_decel`, by `stop_range`: an object that
 * stops dead is not hit, and the faster the object the farther back the
 * robot follows it; `target_range` must be well beyond `stop_range` for the
 * robot to keep pace there at all. The gain is low, as wander's
 * hold (`hold_gain`) is, since a balancing robot must lean before it can
 * change speed: in the model a gain of 1/s already oscillates. Standing
 * still, the model's robot rocks a few cm on its gear play; the deadband
 * keeps the range loop from pumping that.
 *
 * Ranges are the sensor's readings, uncorrected, and an object only from
 * `min_range` to `max_range`; a reading of 0, no echo, is nothing.
 *
 * Turning: toward the side IR sensor that sees something, when only one does,
 * at `turn_rate`, to bring the object round in front of the ultrasonic.
 *
 * With no range, whether an IR sensor sees something (one or both) or
 * neither does, it holds where it can stop from where the range was last
 * seen, at the default ramp limit (twice `brake_decel`), steering back to
 * that point at `hold_gain`, as wander does after a back-up, since the speed
 * loop's integrator otherwise creeps it. The ramp limit eases it there, so a
 * missed echo does not jerk it.
 *
 * Losing it: once nothing has been seen by either sensor for `lost_time`,
 * it counts as holding, as the report shows, until something is back in
 * sight. It never wanders off by itself.
 */
#ifndef TB_FOLLOW_H
#define TB_FOLLOW_H

#include <stdbool.h>
#include <stdint.h>

#include "control.h"

typedef struct {
    /* Parameters, SI units; wheel speeds and distances in rad of wheel. */
    float target_range; /* m, as read */
    float min_range;    /* m: readings below this are not an object */
    float max_range;    /* m: nor are readings beyond this */
    float gain;         /* 1/s: wheel speed per wheel rad of range error */
    float deadband;     /* m either side of target_range with no correction */
    float speed_tau;    /* s the object's speed is smoothed over */
    float max_vel;      /* rad/s, either way */
    float brake_decel;  /* rad/s^2 it could stop at by stop_range, closing */
    float stop_range;   /* m, as read */
    float turn_rate;    /* rad/s, positive */
    float lost_time;    /* s with nothing seen before it holds */
    float hold_gain;    /* 1/s: speed per rad from the hold point */

    /* State. */
    bool holding;     /* nothing seen for lost_time */
    bool tracked;     /* in range last period: object and object_vel are current */
    float lost;       /* s since anything was last seen */
    float hold_pos;   /* wheel_pos to hold with no range, rad */
    float object;     /* the object's position along the robot's path, rad */
    float object_vel; /* rad/s, smoothed */
    uint16_t found;   /* times something came into sight while holding */
} tb_follow_t;

/* Default parameters, holding where it starts until something is in sight.
 * `target_range` in m; 0 for the default. */
void tb_follow_init(tb_follow_t *f, float target_range, const tb_state_t *state);

/* One control period. `state` is the loop's latest estimate; `range` the
 * latest range sensor reading in m, 0 (or anything but a positive finite
 * number) for none; `ir` holds TB_IR_LEFT and TB_IR_RIGHT for the side
 * sensors that see an obstacle; `sp` receives the next setpoint. */
void tb_follow_step(tb_follow_t *f, const tb_state_t *state, float range, uint8_t ir, float dt,
                    tb_setpoint_t *sp);

#endif
