#include "status.h"

#include <string.h>

typedef struct {
    uint8_t r, g, b;
} rgb_t;

static const rgb_t OFF = {0, 0, 0};
static const rgb_t WHITE = {255, 255, 255};
static const rgb_t RED = {255, 0, 0};
static const rgb_t ORANGE = {255, 64, 0};
static const rgb_t YELLOW = {255, 200, 0};
static const rgb_t GREEN = {0, 255, 0};
static const rgb_t CYAN = {0, 255, 255};
static const rgb_t BLUE = {0, 0, 255};
/* Half the red of magenta, so it reads apart from it and from blue. */
static const rgb_t VIOLET = {120, 0, 255};
static const rgb_t MAGENTA = {255, 0, 255};

/* Out of 255. The top step is kept to 100: four white pixels at full scale
 * would draw about 240 mA from the board's 5 V. */
static const uint8_t level_scale[TB_STATUS_LEVELS] = {0, 10, 25, 50, 100};

enum { REAR_RIGHT, REAR_LEFT, FRONT_LEFT, FRONT_RIGHT };

static uint8_t scale(uint8_t value, uint8_t by)
{
    return (uint8_t)(((uint16_t)value * by + 127U) / 255U);
}

static void put(uint8_t out[TB_STATUS_BYTES], uint8_t pixel, rgb_t c, uint8_t by)
{
    out[3U * pixel] = scale(c.g, by);
    out[3U * pixel + 1U] = scale(c.r, by);
    out[3U * pixel + 2U] = scale(c.b, by);
}

static rgb_t mode_colour(tb_mode_t mode)
{
    switch (mode) {
    case TB_MODE_WANDER:
        return BLUE;
    case TB_MODE_FOLLOW:
        return VIOLET;
    case TB_MODE_BALANCE:
    case TB_MODES:
        break;
    }
    return GREEN;
}

static rgb_t state_colour(const tb_status_in_t *in)
{
    switch (in->event) {
    case TB_EVENT_STOPPED:
        return ORANGE;
    case TB_EVENT_FALLEN:
        return RED;
    case TB_EVENT_LINK_LOST:
        return YELLOW;
    case TB_EVENT_NONE:
        break;
    }
    if (in->mode == 2U) {
        if (!in->armed) {
            return CYAN;
        }
        return mode_colour(in->run);
    }
    if (in->mode == 1U) {
        return MAGENTA;
    }
    return mode_colour(in->selected);
}

/* Idle with no event: the stopped display. */
static bool stopped(const tb_status_in_t *in)
{
    return in->mode == 0U && in->event == TB_EVENT_NONE;
}

void tb_status_frame(const tb_status_in_t *in, uint8_t level, uint8_t out[TB_STATUS_BYTES])
{
    uint8_t by = level_scale[level < TB_STATUS_LEVELS ? level : TB_STATUS_LEVELS - 1U];
    rgb_t front, rear;

    if (in->waiting) {
        front = rear = !in->blink ? OFF : in->refused ? RED : WHITE;
        by = level_scale[TB_STATUS_LEVELS - 1U]; /* whatever the level */
    } else if (in->fixed) {
        front.r = in->fixed_rgb[0];
        front.g = in->fixed_rgb[1];
        front.b = in->fixed_rgb[2];
        rear = front;
    } else {
        front = rear = state_colour(in);
        const bool live = in->event == TB_EVENT_NONE;
        const bool urgent = in->event == TB_EVENT_STOPPED || in->event == TB_EVENT_FALLEN;
        if (in->battery_low && !urgent) {
            rear = RED;
        } else if (stopped(in)
                   || (live && in->mode == 2U && in->armed && in->run == TB_MODE_WANDER
                       && in->backing_up)) {
            rear = WHITE; /* idle, or reversing lights */
        }
    }
    if (by == 0U) {
        front = rear = OFF;
    }
    put(out, REAR_RIGHT, rear, by);
    put(out, REAR_LEFT, rear, by);
    put(out, FRONT_LEFT, front, by);
    put(out, FRONT_RIGHT, front, by);
}

void tb_battery_watch_step(tb_battery_watch_t *w, float vbat, float dt)
{
    if (vbat < TB_STATUS_BATTERY_PRESENT) {
        w->below_s = 0.0f;
        w->low = false;
    } else if (vbat < TB_STATUS_BATTERY_WARN) {
        if (w->below_s < TB_STATUS_BATTERY_WARN_S) {
            w->below_s += dt;
        }
        if (w->below_s >= TB_STATUS_BATTERY_WARN_S) {
            w->low = true;
        }
    } else {
        w->below_s = 0.0f;
    }
}

bool tb_status_pace(tb_status_pace_t *p, const uint8_t frame[TB_STATUS_BYTES])
{
    if (p->wait) {
        p->wait--;
    }
    if (p->sent && (p->wait || memcmp(p->shown, frame, TB_STATUS_BYTES) == 0)) {
        return false;
    }
    memcpy(p->shown, frame, TB_STATUS_BYTES);
    p->sent = true;
    p->wait = TB_STATUS_MIN_CALLS;
    return true;
}
