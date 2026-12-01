/*
 * Mode button: debounce and press length for the expansion board's
 * MODE button S2. Reading the pin is the firmware's (fw/button.c); this turns
 * the level, sampled once a control period, into presses, so it can be tested
 * on the host.
 *
 * A level counts only once it has held for TB_BUTTON_DEBOUNCE_MS. A press
 * held for TB_BUTTON_LONG_MS after that, counting only the samples that read
 * pressed, is a long press, reported at that moment, while
 * the button is still down, so the operator knows when to let go; its
 * release then reports nothing. A shorter press is reported when it is
 * released.
 *
 * The press map is here too, so it can be tested on the host; starting
 * and stopping runs is the firmware's. There are three modes, in the order a
 * short press steps through them: balance, wander, follow, then balance
 * again. One is always selected, and kept across power-off. Stopped, a short
 * press selects the next mode and a long press starts the selected one.
 * Running, a short press switches to the mode after the one running, without
 * stopping, and selects it; a long press stops.
 *
 * A long press that starts a run blinks the status LEDs white
 * (core/status.h) and starts it only once the blinks end, TB_START_MS after
 * the press, so a hand still steadying the robot is gone before the run arms
 * or captures its trim. The blinks are TB_START_BLINK_MS on and as long off,
 * three times, each change a frame: TB_STATUS_MIN_CALLS ultrasonic periods,
 * 200 ms, apart, the fastest the LED pacing allows. A start refused (IMU or
 * battery) blinks them red instead, twice, TB_REFUSE_MS, at the same
 * pace, and starts nothing; presses act as usual meanwhile. A long press that
 * stops acts at once.
 */
#ifndef TB_BUTTON_H
#define TB_BUTTON_H

#include <stdbool.h>
#include <stdint.h>

#define TB_BUTTON_DEBOUNCE_MS 50U
#define TB_BUTTON_LONG_MS 2000U

typedef enum {
    TB_BUTTON_NONE,
    TB_BUTTON_SHORT,
    TB_BUTTON_LONG
} tb_button_event_t;

typedef enum {
    TB_MODE_BALANCE,
    TB_MODE_WANDER,
    TB_MODE_FOLLOW,
    TB_MODES
} tb_mode_t;

/* What a press does. */
typedef enum {
    TB_PRESS_NOTHING,
    TB_PRESS_SELECT, /* stopped: the next mode is selected */
    TB_PRESS_SWITCH, /* running: switch to the next mode, now selected */
    TB_PRESS_START,  /* stopped: start the selected mode */
    TB_PRESS_STOP    /* running: stop */
} tb_press_t;

/* Zeroed is released, as at power-up. */
typedef struct {
    bool level;         /* the latest raw level, true when pressed */
    uint16_t steady_ms; /* time it has held, up to TB_BUTTON_DEBOUNCE_MS */
    bool down;          /* the debounced level */
    uint16_t held_ms;   /* time down, up to TB_BUTTON_LONG_MS */
    bool long_sent;     /* this press has been reported as long */
} tb_button_t;

/* One sample of the raw level, `dt_ms` after the last. Steps longer than
 * TB_BUTTON_DEBOUNCE_MS make the debounce coarser but are safe. */
tb_button_event_t tb_button_step(tb_button_t *b, bool pressed, uint16_t dt_ms);

/* The mode after `mode`, balance after follow. */
tb_mode_t tb_mode_next(tb_mode_t mode);

/* The mode a saved byte selects: anything but a mode, erased EEPROM's 0xFF
 * included, is balance. A mode is saved as its value. */
tb_mode_t tb_mode_from_byte(uint8_t byte);

/* What `event` does, `running` or stopped, with `*selected` the selected
 * mode and `current` the one running (ignored when stopped). On
 * TB_PRESS_SELECT and TB_PRESS_SWITCH, `*selected` becomes the next mode:
 * after the selected one when stopped, after `current` when running. */
tb_press_t tb_button_press(tb_button_event_t event, bool running, tb_mode_t current,
                           tb_mode_t *selected);

/* A start waiting for its blinks, or a refused one's. Zeroed is none. */
#define TB_START_BLINK_MS 200U
#define TB_START_BLINKS 3U
#define TB_START_MS ((2U * TB_START_BLINKS - 1U) * TB_START_BLINK_MS) /* 1000 */
#define TB_REFUSE_BLINKS 2U
#define TB_REFUSE_MS ((2U * TB_REFUSE_BLINKS - 1U) * TB_START_BLINK_MS) /* 600 */

typedef struct {
    uint16_t left_ms; /* until the blinks end, 0 when none */
    bool refused;     /* red, and nothing starts when they end */
} tb_start_t;

/* A long press's TB_PRESS_START: the white blinks begin, or the red ones when
 * `refused`. Returns true when the start was not refused. Zeroing `left_ms`
 * stops the blinks, and the start. */
bool tb_start_press(tb_start_t *s, bool refused);

/* `dt_ms` after the last call. True once, when the white blinks have ended
 * and the run starts now; nothing then waits. */
bool tb_start_step(tb_start_t *s, uint16_t dt_ms);

/* The LEDs are lit now (white, or red when `refused`): in an on part of a
 * blink. Off between them. */
bool tb_start_blink(const tb_start_t *s);

#endif
