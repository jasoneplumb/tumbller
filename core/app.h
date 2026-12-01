/*
 * The ElegooKit phone app: telling its commands from host lines, what
 * each of its buttons does, and the lie-down its "tilt forward" button asks
 * for (also the host's `z`), here back onto the back stand. Acting on them is
 * the firmware's (fw/main.c); this is here so it can be tested on the host.
 *
 * The app sends single bytes with no line ending, over the same Bluetooth
 * module a host uses. A byte from its set that starts a line and is followed
 * by nothing for TB_APP_QUIET_MS is an app command, but only while the link
 * watchdog is off: a host on Bluetooth always turns the watchdog on (`h MS`)
 * and checksums its lines, so its commands are never taken for the app's.
 * Anything else is a line, as before. The same byte again within the wait,
 * the app repeating a held button, acts on the first at once and waits on
 * the second, so a held button that repeats faster than the wait still
 * drives. A line typed one key at a time in a terminal can look like the app.
 *
 * Buttons (the app's byte, then what it does):
 *   f b      drive forward or back at TB_APP_SPEED, as `d`, while it repeats
 *   l i      turn left or right at TB_APP_TURN, the same way
 *   s        the app's release: stop a drive, keep balancing. Not the host's
 *            `s` line. A wander or a follow goes on: the stock firmware's
 *            release leaves its modes running, so the app may send it after
 *            any button.
 *   1        follow
 *   2        wander
 *   5        stand up: a balance run, which stands up from a stand
 *   4        lie down, backward (below)
 *   6..9     LED brightness: 9 off, 7 a step dimmer, 8 a step brighter,
 *            6 the default
 *   0 3      follow backward and the light show: not supported, ignored
 *
 * Lie-down: from balancing, come to rest under the balance controller,
 * then, once the body is not swinging forward, drive both wheels forward at
 * TB_LIE_VOLTS so the body tips back, until the tilt reaches TB_LIE_TILT
 * behind the trim, and brake (0 V, the driver's short brake) while it falls
 * onto its back stand, for TB_LIE_BRAKE_S or until TB_LIE_END behind; then
 * the caller stops the motors. Backward only: a front stand would block the
 * ultrasonic and the side IR. Tipping from a stop keeps it from falling
 * forward: the robot drives forward from under itself, which only ever leans
 * it back, and braking a robot already moving forward would lean it forward.
 */
#ifndef TB_APP_H
#define TB_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "control.h"

#define TB_APP_QUIET_MS 50U
#define TB_APP_SPEED 0.2f /* m/s */
#define TB_APP_TURN 1.0f  /* rad/s, positive to the left */

typedef enum {
    TB_APP_NONE,    /* not an app byte */
    TB_APP_IGNORE,  /* `0` and `3` */
    TB_APP_DRIVE,   /* f b l i: tb_app_drive */
    TB_APP_RELEASE, /* s */
    TB_APP_FOLLOW,  /* 1 */
    TB_APP_WANDER,  /* 2 */
    TB_APP_BALANCE, /* 5 */
    TB_APP_LIE,     /* 4 */
    TB_APP_LEDS     /* 6..9: tb_app_led_level */
} tb_app_action_t;

tb_app_action_t tb_app_action(char byte);

/* The drive for a TB_APP_DRIVE byte: speed in m/s, turn rate in rad/s. */
void tb_app_drive(char byte, float *speed, float *turn);

/* The LED brightness a TB_APP_LEDS byte sets, from `level`
 * (0..TB_STATUS_LEVELS-1). */
uint8_t tb_app_led_level(char byte, uint8_t level);

/* Received bytes, as they arrive, for app commands. Zeroed is empty. */
typedef struct {
    char held;         /* an app byte waiting for TB_APP_QUIET_MS, else 0 */
    uint16_t quiet_ms; /* since it arrived */
} tb_app_rx_t;

/* A received byte that is not a line ending. `first` when it starts a line,
 * nothing being in the line buffer; `checked` while the link watchdog is on.
 * Returns an app byte to act on now, else 0: when `byte` repeats the one
 * held, the held one is acted on and `byte` is held in its place, so the
 * caller does not add it to the line. Otherwise the caller adds it. */
char tb_app_rx_byte(tb_app_rx_t *rx, char byte, bool first, bool checked);

/* A line ending arrived: what is held was the start of a line. */
void tb_app_rx_line(tb_app_rx_t *rx);

/* `dt_ms` since the last call. Returns the held byte once it has waited
 * TB_APP_QUIET_MS, for the caller to act on and clear from the line, else 0. */
char tb_app_rx_step(tb_app_rx_t *rx, uint16_t dt_ms);

/* ---- Lie-down ----------------------------------------------------------- */

/* Settled: wheel speed and tilt under these for TB_LIE_STILL_S. The tip then
 * waits for a tilt rate of zero or less. */
#define TB_LIE_STILL_VEL 1.5f                /* rad/s, about 5 cm/s */
#define TB_LIE_STILL_TILT (3.0f * 0.017453293f)
#define TB_LIE_STILL_S 0.5f
/* Under the 3 V default limit, so the limit never cuts it; the stock firmware
 * drives at 110/255 of the battery, about 3.3 V, to tip onto its front. */
#define TB_LIE_VOLTS 3.0f
#define TB_LIE_TILT (6.0f * 0.017453293f)
#define TB_LIE_TIP_S 0.5f   /* the most it drives forward for */
#define TB_LIE_BRAKE_S 1.0f /* braked while it falls onto the stand */
/* Done this far back, short of the 35 deg cutoff, while it falls the rest of
 * the way: the back stand holds it about 35 deg behind the trim, and a
 * disarm on the way there would be a fall. */
#define TB_LIE_END (30.0f * 0.017453293f)

typedef enum { TB_LIE_SETTLE, TB_LIE_TIP, TB_LIE_BRAKE } tb_lie_phase_t;

typedef struct {
    tb_lie_phase_t phase;
    float time; /* s in the phase, or settled */
} tb_lie_t;

void tb_lie_init(tb_lie_t *l);

/* One control period, with the loop armed: `balance` is the balance loop's
 * command this period. Writes the motor command to `out` and returns true
 * while lying down; false once done, for the caller to stop the motors. */
bool tb_lie_step(tb_lie_t *l, const tb_state_t *state, const tb_command_t *balance,
                 float dt, tb_command_t *out);

#endif
