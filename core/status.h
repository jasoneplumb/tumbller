/*
 * Status LEDs: what the four WS2812B RGB LEDs on the expansion board
 * show, as the bytes of one frame. Sending the frame is the firmware's
 * (fw/leds.c); this decides the colours, watches the battery and paces the
 * frames, so it can be tested on the host.
 *
 * Pixels in chain order, per Elegoo's source (Rgb.h): 0 rear right, 1 rear
 * left, 2 front left, 3 front right. Each is three bytes, green, red, blue,
 * as the LEDs take them.
 *
 * All four show the robot's state, most urgent first:
 *   orange   stopped by a low battery or a saturated drive, until a command
 *   red      fell while balancing, until set upright or a command
 *   yellow   link lost (`h`), until a line arrives
 *   green    balancing, upright
 *   blue     wandering; the rear pair white while it backs up
 *   violet   following
 *   cyan     balancing but not upright yet
 *   magenta  open-loop motor test
 * Green, blue and violet are the mode button's modes (core/button.h), on all
 * four while one runs. Idle, the front pair shows the selected mode's colour
 * and the rear pair white, so stopped and running tell apart at a glance.
 * A battery warning turns the rear pair red over any of these but the first
 * two, well before BATTERY_MIN stops a run.
 *
 * While a long press's start waits (core/button.h), all four blink
 * white at full brightness, whatever the level and over everything above,
 * and are off between the blinks; after a refused one, red.
 */
#ifndef TB_STATUS_H
#define TB_STATUS_H

#include <stdbool.h>
#include <stdint.h>

#include "button.h"

#define TB_STATUS_PIXELS 4U
#define TB_STATUS_BYTES (3U * TB_STATUS_PIXELS)

/* Brightness steps, 0 for off. */
#define TB_STATUS_LEVELS 5U
#define TB_STATUS_LEVEL_DEFAULT 3U /* as bright as the stock firmware's default */

/* Battery warning. Normal runs read 6.7 to 7.7 V, dipping under load; the
 * firmware stops a run below 6.0 V (BATTERY_MIN). The warning latches once
 * the reading has stayed below TB_STATUS_BATTERY_WARN for
 * TB_STATUS_BATTERY_WARN_S, so it does not flicker as the load changes, and
 * clears only when the pack is switched off: below TB_STATUS_BATTERY_PRESENT,
 * where USB power alone reads about 4.15 V. */
#define TB_STATUS_BATTERY_WARN 6.5f    /* V */
#define TB_STATUS_BATTERY_WARN_S 2.0f
#define TB_STATUS_BATTERY_PRESENT 5.0f /* V */

/* A frame goes out at most once every this many pacing calls (below). */
#define TB_STATUS_MIN_CALLS 4U

/* Latched events, in rising order of urgency: a more urgent one replaces a
 * less urgent one, never the other way round. */
typedef enum {
    TB_EVENT_NONE,
    TB_EVENT_LINK_LOST,
    TB_EVENT_FALLEN,
    TB_EVENT_STOPPED
} tb_status_event_t;

typedef struct {
    uint8_t mode;         /* as the report's M=: 0 idle, 1 test, 2 balance */
    bool armed;           /* the control loop is driving */
    tb_mode_t run;        /* balancing upright: the mode running */
    tb_mode_t selected;   /* idle: the mode the button would start */
    bool backing_up;      /* a wander's back-up phase */
    bool battery_low;     /* tb_battery_watch_t's verdict */
    tb_status_event_t event;
    bool waiting;         /* a start's blinks are under way (tb_start_t) */
    bool blink;           /* and the LEDs are lit now (tb_start_blink) */
    bool refused;         /* red, the start refused, not white */
    bool fixed;           /* show fixed_rgb on all four instead (`c R G B`) */
    uint8_t fixed_rgb[3];
} tb_status_in_t;

/* The frame for `in` at brightness `level` (0..TB_STATUS_LEVELS-1; higher
 * reads as the brightest). */
void tb_status_frame(const tb_status_in_t *in, uint8_t level, uint8_t out[TB_STATUS_BYTES]);

typedef struct {
    float below_s; /* time the reading has stayed below the warning level */
    bool low;
} tb_battery_watch_t;

/* One control period with reading `vbat`, in V. */
void tb_battery_watch_step(tb_battery_watch_t *w, float vbat, float dt);

typedef struct {
    uint8_t shown[TB_STATUS_BYTES];
    uint8_t wait; /* calls until the next frame may go out */
    bool sent;    /* a frame has gone out since power-up */
} tb_status_pace_t;

/* Called at each moment a frame could go out. True when `frame` should be
 * sent now: the first call, and afterwards when it differs from the one last
 * sent and TB_STATUS_MIN_CALLS calls have passed since then. The frame is
 * then taken as sent. A frame held back goes out at a later call if it still
 * differs then. */
bool tb_status_pace(tb_status_pace_t *p, const uint8_t frame[TB_STATUS_BYTES]);

#endif
