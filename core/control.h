/*
 * Tumbller control core: estimator and controller plugin interfaces and the
 * loop that runs them. Plain C11 with no hardware dependencies, so the same
 * code builds for the host simulation and for the ATmega328P.
 *
 * Conventions (SI units throughout):
 *   - Forward is +x. Tilt is positive when the body leans forward.
 *   - Yaw is positive counter-clockwise seen from above (a left turn).
 *   - A positive motor voltage drives that wheel forward.
 *   - Wheel angles and rates are in radians of wheel rotation.
 */
#ifndef TB_CONTROL_H
#define TB_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/* A NaN passes through unchanged; tb_loop_step rejects non-finite values. */
static inline float tb_clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* One sample of driver output, already converted to SI units. */
typedef struct {
    float accel_x;    /* specific force along the body forward axis, m/s^2 */
    float accel_z;    /* specific force along the body up axis, m/s^2 */
    float gyro_pitch; /* rad/s */
    float gyro_yaw;   /* rad/s */
    float enc_left;   /* cumulative wheel angle relative to the body, rad */
    float enc_right;
    float vbat;       /* battery voltage, V */
} tb_sensors_t;

/* The state every controller receives. */
typedef struct {
    float tilt;      /* rad */
    float tilt_rate; /* rad/s */
    float wheel_pos; /* mean wheel angle relative to the ground, rad */
    float wheel_vel; /* rad/s */
    float yaw_rate;  /* rad/s */
} tb_state_t;

typedef struct {
    float wheel_vel; /* rad/s */
    float yaw_rate;  /* rad/s */
} tb_setpoint_t;

typedef struct {
    float left; /* motor voltage, V */
    float right;
} tb_command_t;

/* Side IR obstacle sensors seeing something, as flags: the `ir` input of
 * wander and follow. */
#define TB_IR_LEFT 1U
#define TB_IR_RIGHT 2U

/*
 * Plugin interfaces. Instances are statically allocated by the caller; `ctx`
 * points at the plugin's own state.
 */
typedef struct {
    const char *name;
    void (*reset)(void *ctx);
    void (*update)(void *ctx, const tb_sensors_t *in, float dt, tb_state_t *out);
    void *ctx;
} tb_estimator_t;

typedef struct {
    const char *name;
    /* Clear internal state. Called on arming and on a runtime switch. */
    void (*reset)(void *ctx);
    /* `v_limit` is the per-motor voltage available this period; anything
     * beyond it is clipped by the loop. */
    void (*step)(void *ctx, const tb_state_t *state, const tb_setpoint_t *sp,
                 float dt, float v_limit, tb_command_t *out);
    /* Live-tunable gains; the index meaning is defined by each plugin. */
    float *params;
    uint8_t param_count;
    void *ctx;
} tb_controller_t;

/* ---- Control loop ------------------------------------------------------ */

typedef struct {
    float tilt_cutoff; /* motors are cut beyond this tilt, rad */
    float tilt_rearm;  /* motors re-enable once back inside this tilt, rad */
    float tilt_switch; /* a controller switch while armed needs |tilt| below this */
    float v_max;       /* per-motor command limit, V (also capped at vbat) */
    float wheel_accel_max; /* slew limit on the speed setpoint, rad/s^2 */
    /* Standing up by itself (tb_loop_step). Left at zero, it never does. */
    float rest_min;     /* a stand-up starts only from a lean, either way, */
    float rest_max;     /* between these, rad */
    float rest_rate;    /* still: |tilt rate| below this, rad/s */
    float rest_time;    /* s still in that window before it starts */
    float standup_time; /* s it has to come inside tilt_rearm */
    float standup_v_min; /* V: refused when the voltage available is below this */
    /* Once up, the wheel travel the hold point then moves away from the
     * stand, rad (zero for none), at up to this speed, rad/s. */
    float standup_clear;
    float standup_clear_vel;
    /* Balance trim: the tilt read at which the robot balances, rad.
     * Every angle above, and the controller's set-point, is measured from it
     * (tb_loop_t's `state.tilt` is the tilt read less this), so a robot whose
     * centre of mass sits off its axis, as with a stand clipped on, balances
     * where it should. Captured when a run starts held (`capture`), and
     * refined while balancing (tb_loop_t's `track`); within `trim_max` either
     * way. Left at zero, with `capture` unset, the loop measures from upright
     * and never moves the trim. */
    float trim;
    float trim_max;     /* rad */
    float capture_time; /* s held still (`rest_rate`) before a run arms there */
} tb_limits_t;

/* The stand-up limits the firmware uses, chosen on the simulation
 * (docs/behaviour.md, "Standing up"; tested in sim/test_standup.c). At 6 V
 * the model stood from up to 28 degrees in 0.34 s at most, and from
 * 36 degrees up not at any voltage up to 7.2 V. The IMU reads a lean about 1.17 times too large, so
 * 25 degrees read is about 21 true. TB_REST_MIN is also the band about a
 * saved trim that a run captures in (tb_loop_step), so a stand just outside
 * that band stands up: the robot's lengthened back stand rests 10 to
 * 13 degrees behind its balance angle. Disarmed but not capturing, a lean
 * under the re-arm window (8 degrees) arms there instead. */
#define TB_REST_MIN (6.0f * 0.017453293f)
#define TB_REST_MAX (25.0f * 0.017453293f)
#define TB_REST_RATE 0.1f
#define TB_REST_TIME 1.0f
#define TB_STANDUP_TIME 0.4f
#define TB_STANDUP_V_MIN 6.0f
/* About 11 cm, at about 0.1 m/s: on the robot a stand left in place was
 * bumped by every swing from the hold point it armed at. It was 2.5 rad,
 * about 8 cm, until the default gains were designed for a phone on top
 * (#21): on those the model came to rest 8 cm from a stand, under the 10 cm
 * sim/test_standup.c asks for. */
#define TB_STANDUP_CLEAR 3.5f
#define TB_STANDUP_CLEAR_VEL 3.0f

/* The trim limits the firmware uses (tested in sim/test_trim.c). */
#define TB_TRIM_MAX (30.0f * 0.017453293f)
#define TB_CAPTURE_TIME 0.5f
/* Past this tilt read it is on the ground, and disarms whatever the trim:
 * falls logged in data/ came to rest at 58 to 72 degrees read. With the trim
 * at 20 degrees it is the cutoff forward. */
#define TB_TILT_READ_MAX (55.0f * 0.017453293f)
#define TB_TRIM_TAU 10.0f /* s: how fast `track` moves it */

/* `saturated` does not count while the tilt rate opposes the drive by more
 * than this, rad/s: the drive is catching a lean on the ground. The
 * robot came back at 0.35 to 0.87 rad/s while pinned on carpet
 * (data/wander-carpet-noprop-fall-2026-11-29-record.csv), the model at 0.4. */
#define TB_SAT_CATCH_RATE 0.2f
/* Off the limit, `saturated` drains at this many seconds a second rather
 * than clearing, so it grows while the drive is at the limit more than half
 * the time. A robot lifted and swung by hand pulls the drive off the limit
 * on each swing; on the gains for a phone on top (#21) a count that cleared
 * then was never reached (sim/test_balance.c, saturation_stop_on_pickup). */
#define TB_SAT_LEAK 1.0f

/* The trim kept in one EEPROM byte, in quarter degrees: erased EEPROM (0xFF)
 * reads as 0, as does anything beyond TB_TRIM_MAX. tb_trim_byte needs a trim
 * within TB_TRIM_MAX, as the loop always keeps it. */
uint8_t tb_trim_byte(float trim);
float tb_trim_from_byte(uint8_t byte);

/* The save rule for the end of a run still armed, not fallen and not
 * stopped by the saturation stop: whether `trim` replaces the one saved,
 * `saved` in the byte's quarter degrees. Only when it moved more than
 * TB_TRIM_SAVE (1 deg), so writes stay rare, and only with a trim saved
 * (not 0) when the run started: with none saved a run captures
 * wherever it is held still within `trim_max` read, a stand's lean
 * as well as the balance angle, and kept, a stand's lean 10 deg behind the
 * balance angle would make every later hold there a stand to stand up
 * from, in the hand. A trim with none saved comes from `t` alone. */
#define TB_TRIM_SAVE 4
static inline bool tb_trim_save(int8_t saved, float trim)
{
    const int16_t moved = (int8_t)~tb_trim_byte(trim) - saved;

    return saved != 0 && (moved > TB_TRIM_SAVE || moved < -TB_TRIM_SAVE);
}

typedef enum {
    TB_OK = 0,
    TB_ERR_INDEX, /* no controller at that index */
    TB_ERR_TILT   /* refused: tilt is outside the switch window */
} tb_status_t;

typedef struct {
    const tb_estimator_t *est;
    const tb_controller_t *const *ctrls;
    uint8_t ctrl_count;
    uint8_t active;
    bool armed;
    uint16_t faults; /* periods rejected for an unusable sample or command */
    /* s an armed output has been held at the voltage limit, less what has
     * drained since (TB_SAT_LEAK); periods the drive turns the body back
     * against it are not counted (TB_SAT_CATCH_RATE). Zero while disarmed or
     * standing up. */
    float saturated;
    float rest;      /* s lain still in the stand-up window */
    float standup;   /* s left of a stand-up under way; 0 when there is none */
    bool standup_spent; /* failed or fell: no stand-up until armed by hand, or init */
    float clear;     /* wheel travel left of the move away from the stand, signed rad */
    /* Set by the caller when a run starts: until it first arms, it arms
     * where it is held still instead of in the re-arm window, taking the
     * trim from there, or stands up from a stand (tb_loop_step). Cleared once
     * armed. */
    bool capture;
    float still;     /* s held still where it may capture */
    /* Set by the caller each period the robot balances with nothing driving
     * it: no drive, wander, follow or lie-down. While it is set, armed and
     * inside the re-arm window, with no move off a stand and the speed
     * target at zero (so not while it ramps down after a drive), the trim
     * follows the mean tilt read with time constant TB_TRIM_TAU, within
     * `trim_max`. The trim only ever comes from finite tilts. */
    bool track;
    tb_limits_t limits;
    tb_state_t state;    /* latest estimate, its tilt measured from the trim */
    tb_setpoint_t target; /* setpoint after slew limiting */
} tb_loop_t;

/* `ctrls` must hold at least one controller; index 0 starts active. */
void tb_loop_init(tb_loop_t *loop, const tb_estimator_t *est,
                  const tb_controller_t *const *ctrls, uint8_t ctrl_count,
                  const tb_limits_t *limits);

/* Run one control period. The loop starts disarmed and outputs zero until the
 * tilt estimate is inside the re-arm window. Every tilt here is the one read
 * less `limits.trim`, except that it also disarms, as past the cutoff, once
 * the tilt read is past TB_TILT_READ_MAX: lying on the ground, whatever the
 * trim.
 *
 * Capturing the trim: while `capture` is set and the loop has not armed, it
 * does not arm in the re-arm window. Instead a robot held still (tilt rate
 * under `rest_rate`) for `capture_time` takes the tilt read as its trim, and
 * so arms there, in the re-arm window measured from it. Never beyond
 * `trim_max` read. Within it:
 *   - With a trim saved (not 0), only within `rest_min` of the trim: held
 *     at the balance angle (so with `rest_min` at 0 it never captures).
 *     Further, it is resting on a stand, and stands up from there,
 *     measured from the trim, as below; the window starts at the same
 *     `rest_min`, so there is no gap. Beyond `rest_max`, or without the
 *     voltage, it waits to be held.
 *   - With no trim saved (0), anywhere, wherever the run started: a
 *     robot lying still on a stand captures that lean and arms leaning on
 *     the stand, and while `capture` is set it does not stand up from
 *     within `trim_max` read.
 *
 * A non-finite estimate or command, or a battery reading that is not
 * positive, disarms the loop, restarts the estimator and counts a fault.
 *
 * Standing up: disarmed, a robot that has lain still (`rest_rate`) for
 * `rest_time` at a lean between `rest_min` and `rest_max`, forward or back,
 * arms there, with `standup` counting down from `standup_time`, provided the
 * voltage available (vbat or v_max, the lower) is at least `standup_v_min`.
 * The active controller then drives it up: from the lean it is at the voltage
 * limit, and its tilt rate term brakes the swing past upright. Once inside
 * `tilt_rearm` it carries on balancing with nothing restarted. If the time
 * runs out first, or the tilt passes the cutoff, it disarms and sets
 * `standup_spent`, so it does not try again until it is armed in the re-arm
 * window or the loop is initialised. A fall past the cutoff while balancing,
 * or a fault, sets it too: a robot that fell may come to rest in the window,
 * and only a fresh run or a hand sets it on a stand. While standing up the output is
 * expected to be at the limit, so `saturated` stays at zero.
 *
 * Once up, the hold point moves `standup_clear` of wheel travel away from the
 * stand, back after rising from a forward lean and forward after a backward
 * one, so the swings of balancing do not bump a stand left in place. The
 * speed target rises to `standup_clear_vel` and falls back to zero within
 * `wheel_accel_max`, as a drive's does; `clear` is the travel still to go. A
 * setpoint that is not zero, a restart or a disarm drops what is left. A
 * robot armed by hand, even one leaning on a stand inside `tilt_rearm`, does
 * not move. */
void tb_loop_step(tb_loop_t *loop, const tb_sensors_t *in,
                  const tb_setpoint_t *sp, float dt, tb_command_t *out);

/* The tilt read, rad: the estimate before the trim is taken off. */
static inline float tb_loop_tilt_read(const tb_loop_t *loop)
{
    return loop->state.tilt + loop->limits.trim;
}


/* Armed and past any stand-up: what driving and wandering need. */
static inline bool tb_loop_upright(const tb_loop_t *loop)
{
    return loop->armed && !(loop->standup > 0.0f);
}

/* Start the active controller afresh while armed, as on arming: its
 * integrators cleared, the ramped speed target at zero and any move away
 * from a stand dropped. For a robot at rest
 * whose integrators have wound up pushing against something that holds it. */
void tb_loop_restart(tb_loop_t *loop);

/* Make another controller active. Takes effect on the next step. */
tb_status_t tb_loop_select(tb_loop_t *loop, uint8_t index);

/* ---- Wheel direction for single-channel encoders ------------------------
 * A single hall channel gives edges but not direction, so direction is
 * inferred from the motor voltage. The assumed direction reverses only when
 * both of these hold:
 *
 *   - The voltage has pushed against it for `persist` periods in a row. With
 *     no persistence, the speed estimate changes sign with the command and,
 *     through the speed loop, the two flip each other every period.
 *   - The wheel is slow. A wheel cannot reverse without passing through zero
 *     speed, so at speed an opposing voltage is only braking.
 */
typedef struct {
    int32_t edges;    /* signed edge count since tb_wheel_init */
    int8_t dir;       /* +1 or -1 */
    uint8_t opposed;  /* periods in a row the voltage has opposed dir */
    uint8_t persist;  /* periods of opposition needed to reverse */
    float rate;       /* short average of edges per control period */
    float rate_limit; /* dir may reverse only while rate is below this */
} tb_wheel_t;

/* `rate_limit` must be high enough that a reversing wheel is seen below it
 * for `persist` periods, or the direction can stay wrong. */
void tb_wheel_init(tb_wheel_t *wheel, uint8_t persist, float rate_limit);
/* `new_edges` is the count for this period and `volts` the motor voltage
 * applied during it (0 when undriven). */
void tb_wheel_update(tb_wheel_t *wheel, uint16_t new_edges, float volts);

/* ---- Complementary-filter estimator ------------------------------------ */

typedef struct {
    float tilt_tau; /* gyro/accelerometer crossover time constant, s */
    float vel_tau;  /* wheel velocity low-pass time constant, s */
    float tilt;
    float enc_vel;
    float enc_prev;
    bool primed;
} tb_est_complementary_t;

void tb_est_complementary_init(tb_est_complementary_t *ctx, tb_estimator_t *iface);

/* ---- Cascaded PID controller ------------------------------------------- */

enum {
    TB_PID_KP_TILT,   /* V/rad */
    TB_PID_KD_TILT,   /* V/(rad/s) */
    TB_PID_KP_VEL,    /* V/(rad/s) */
    TB_PID_KI_VEL,    /* V/rad */
    TB_PID_KP_YAW,    /* V/(rad/s) */
    TB_PID_KI_YAW,    /* V/rad */
    TB_PID_INT_LIMIT, /* bound on each integrator's output, V; <= 0 turns both off */
    TB_PID_V_STICK,   /* stiction dither's size with the wheels stopped, V; <= 0 turns it off */
    TB_PID_PARAM_COUNT
};

typedef struct {
    float params[TB_PID_PARAM_COUNT];
    float vel_integral; /* V */
    float yaw_integral; /* V */
    uint8_t dither;     /* where the stiction dither is in its cycle, control periods */
} tb_pid_t;

/* Initialises `ctx` with default gains and fills in `iface`. */
void tb_pid_init(tb_pid_t *ctx, tb_controller_t *iface, const char *name);

#endif
