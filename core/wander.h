/*
 * Wander: drive forward until a bump, back up a set distance, turn left or
 * right at random by a random angle, and repeat. It only chooses setpoints;
 * the control loop still balances and ramps them, and the caller ends it
 * when the loop disarms.
 *
 * From the bump until it sets off again it steers to the back-up's end point
 * rather than just stopping there: the speed loop's integrator otherwise
 * creeps the robot back toward the obstacle while it settles and turns.
 *
 * A bump is inferred from motion, since the robot has no contact sensor:
 *   - stall: once the speed target has ramped up to the forward speed, and
 *     has not fallen for `stall_settle`, the wheels run below
 *     `stall_fraction` of it for `stall_time`. Slowing for the range, the
 *     robot leans back and its wheels undershoot the falling target, on the
 *     robot to 26% of it for a moment and in the model below 30% for 0.17 s;
 *     that is not a stall. A stall while slowing is seen once the
 *     robot has stopped closing on what the sensor sees;
 *   - propped: the robot leans forward past `propped_tilt`, as it does
 *     resting against a wall.
 * Thresholds are from data/bump-run1-2026-11-23.csv.
 *
 * Ahead of a bump the ultrasonic range sensor sees most obstacles coming:
 *   - slowing: from `slow_range` in, the forward speed falls in proportion to
 *     the range, to `slow_fraction` of it at `stop_range`;
 *   - stopping: the range at or inside `stop_range` for `range_time` counts as
 *     a bump, head-on, before contact. One reading every 50 ms, so a single
 *     short reading is not enough.
 * Ranges are the sensor's readings, uncorrected. A reading of 0, no echo,
 * is clear. The touch-based bump stays as the fallback for what the sensor
 * misses: an obstacle below its beam, or one that returns no echo.
 *
 * The side IR obstacle sensors look out to the front corners, which the
 * ultrasonic's beam misses. An obstacle one of them sees counts as a
 * bump on that side, before contact; the firmware has already filtered their
 * readings (fw/ir.c), so one period is enough. One both see is head-on.
 *
 * The side of a bump comes first from the yaw rate: a corner that catches
 * first snaps the robot round toward it, about 3 rad/s for a moment, where a
 * head-on bump barely turns it (data/bump-left-, bump-right-2026-11-23.csv).
 * A touch with no snap, a graze or a soft hit, still turns the robot a
 * little toward the side held back, and the yaw loop pushes that wheel
 * harder to undo it: the drive's left minus right rises over what it was
 * while cruising, by `side_drive` or more. Grazing a wall on the left
 * gave +0.35 V with a yaw peak of only 0.2 rad/s; the head-on bumps in data/
 * gave at most 0.27 V either way (data/wander-wall-graze-2026-11-26.csv,
 * wander-cork-45deg-2026-11-26.csv). Both peaks are held, fading over
 * `side_tau`, since they come a few tenths of a second before the stall is
 * seen. Either marks contact, so it sides a stop by range too: a corner can
 * hit as the sensor sees what it hit. Failing both, a bump takes the side an
 * IR sensor sees, if just one does. The robot turns away from that side, or
 * either way at random when the bump was head-on. The angle is random either
 * way.
 *
 * A back-up can be stuck. To back up, a balancing robot first rolls its
 * wheels forward to lean back; pressed against an obstacle it cannot, and the
 * speed loop keeps adding forward drive until something gives. On the robot
 * (data/wander-untethered-ble-2026-11-27.csv) the wheels barely turned for
 * 3 s while the drive rose to 5.6 V, then broke free and fell. So once
 * the speed target has ramped to the back-up's speed, the wheels lagging it
 * by more than `stuck_lag` count as stuck. The time counts up while they do
 * and back down while they do not, so brief creeps either way neither start
 * nor reset it; at `stuck_time` the back-up ends where the robot is. It then
 * settles and turns as usual, since a turn may get it free, and the caller
 * restarts the controller so the drive wound up does not carry into them.
 *
 * A back-up can also crawl to its end. On one floor the wheels lurched back
 * past the speed target, then all but stopped with 1 to 5 cm still to go,
 * the drive under 1 V, and crept the rest; 8 of 12 back-ups ran to the 6 s
 * `phase_timeout` (data/wander-untethered-ble-2026-11-27.csv). So within
 * `backup_near` of the end, the wheel speed, smoothed over half a second,
 * below `backup_slow` ends the back-up there too. The settle and the turn
 * still steer to the end point. That near, the speed target is at most
 * sqrt(2 `backup_decel` `backup_near`), 2.6 rad/s, under `stuck_lag`, so a
 * back-up held there still could not be found stuck: it pushed on to the
 * time-out, and now stops pushing sooner.
 */
#ifndef TB_WANDER_H
#define TB_WANDER_H

#include <stdint.h>

#include "control.h"

typedef enum {
    TB_WANDER_FORWARD,
    TB_WANDER_BACKUP,
    TB_WANDER_BACKUP_SETTLE,
    TB_WANDER_TURN,
    TB_WANDER_TURN_SETTLE
} tb_wander_phase_t;

typedef struct {
    /* Parameters, SI units; wheel speeds and distances in rad of wheel. */
    float forward_vel;    /* rad/s */
    float backup_vel;     /* rad/s, positive */
    float backup_dist;    /* rad, from the furthest point forward */
    float backup_decel;   /* rad/s^2 the back-up slows by as it nears the end */
    float backup_done;    /* rad short of the end that counts as there */
    float backup_near;    /* rad short of the end where a slow back-up counts as there */
    float backup_slow;    /* rad/s: below this, smoothed, a back-up that near is slow */
    float hold_gain;      /* 1/s: speed per rad from the end while holding there */
    float turn_rate;      /* rad/s, positive */
    float turn_min;       /* rad */
    float turn_max;       /* rad */
    float turn_gain;      /* 1/s: turn rate per rad still to turn, up to turn_rate */
    float turn_done;      /* rad short of the goal that counts as there */
    float stall_fraction; /* of forward_vel */
    float stall_time;     /* s */
    float stall_settle;   /* s the speed target must have stopped falling for */
    float stuck_lag;      /* rad/s the wheels may run behind a back-up's speed target */
    float stuck_time;     /* s of lagging, net, that ends a back-up as stuck */
    float propped_tilt;   /* rad */
    float backup_settle;  /* s at rest after backing up */
    float turn_settle;    /* s at rest after turning */
    float phase_timeout;  /* s; a back-up or turn that takes longer ends anyway */
    float side_yaw;       /* rad/s: a yaw rate peak at least this marks a side bump */
    float side_drive;     /* V: a drive difference peak at least this marks one too */
    float side_tau;       /* s both peaks fade over */
    float slow_range;     /* m: closer than this, slow down */
    float stop_range;     /* m: this close or closer, a bump */
    float slow_fraction;  /* of forward_vel, at stop_range */
    float range_time;     /* s the range must stay inside stop_range */

    /* State. */
    tb_wander_phase_t phase;
    float elapsed;   /* s in this phase */
    float stalled;   /* s the stall condition has held, or net s a back-up has lagged */
    float near;      /* s the range has stayed inside stop_range */
    float steady;    /* s since the speed target last fell */
    float steady_vel; /* rad/s: the speed target's highest since then */
    float backup_speed; /* rad/s: the wheel speed while backing up, smoothed */
    float cruise;    /* rad/s: forward speed set last period, after slowing */
    float front;     /* furthest wheel_pos forward since the last turn, rad */
    float turned;    /* rad turned so far in this turn, signed */
    float turn_goal; /* rad, signed: positive is a left turn */
    float yaw_peak;  /* rad/s, signed: fading peak yaw rate while going forward */
    float steer_ref;  /* V: the drive's left minus right while cruising, smoothed */
    float steer_peak; /* V, signed: fading peak of its rise over steer_ref */
    bool steer_known; /* steer_ref has been set since setting off */
    int8_t side;     /* of the last bump: 1 left, -1 right, 0 head-on */
    uint32_t rng;
    uint16_t bumps;
    uint16_t range_bumps; /* of the bumps, those seen by the range sensor */
    uint16_t ir_bumps;    /* of the rest, those seen by the IR sensors before a touch */
    uint16_t stuck;       /* back-ups ended as stuck */
} tb_wander_t;

/* Default parameters, starting forward. Any seed works, 0 included. */
void tb_wander_init(tb_wander_t *w, uint32_t seed);

/* One control period. `state` is the loop's latest estimate and `target` its
 * setpoint after the ramp limit; `drive` is the voltage the motors had over
 * the last period; `range` is the latest range sensor reading in m, 0 (or
 * anything but a positive finite number) for none; `ir` holds
 * TB_IR_LEFT and TB_IR_RIGHT for the side sensors that see an obstacle; `sp`
 * receives the next setpoint. Returns true in the period a back-up is found
 * stuck: the caller should then restart the controller (tb_loop_restart),
 * whose speed integrator has wound up pushing against whatever holds the
 * robot. */
bool tb_wander_step(tb_wander_t *w, const tb_state_t *state, const tb_setpoint_t *target,
                    const tb_command_t *drive, float range, uint8_t ir, float dt,
                    tb_setpoint_t *sp);

#endif
