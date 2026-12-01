#include "button.h"

/* `value` + `dt`, held to `limit`; `value` is never above it. */
static uint16_t add_to(uint16_t value, uint16_t dt, uint16_t limit)
{
    return dt < limit - value ? (uint16_t)(value + dt) : limit;
}

tb_button_event_t tb_button_step(tb_button_t *b, bool pressed, uint16_t dt_ms)
{
    if (pressed != b->level) {
        b->level = pressed;
        b->steady_ms = 0;
    }
    b->steady_ms = add_to(b->steady_ms, dt_ms, TB_BUTTON_DEBOUNCE_MS);

    if (b->steady_ms >= TB_BUTTON_DEBOUNCE_MS && b->level != b->down) {
        b->down = b->level;
        if (b->down) {
            b->held_ms = 0;
            b->long_sent = false;
        } else if (!b->long_sent) {
            return TB_BUTTON_SHORT;
        }
        return TB_BUTTON_NONE;
    }
    if (b->down && b->level && !b->long_sent) {
        b->held_ms = add_to(b->held_ms, dt_ms, TB_BUTTON_LONG_MS);
        if (b->held_ms >= TB_BUTTON_LONG_MS) {
            b->long_sent = true;
            return TB_BUTTON_LONG;
        }
    }
    return TB_BUTTON_NONE;
}

tb_mode_t tb_mode_next(tb_mode_t mode)
{
    return mode + 1 < TB_MODES ? (tb_mode_t)(mode + 1) : TB_MODE_BALANCE;
}

tb_mode_t tb_mode_from_byte(uint8_t byte)
{
    return byte < TB_MODES ? (tb_mode_t)byte : TB_MODE_BALANCE;
}

tb_press_t tb_button_press(tb_button_event_t event, bool running, tb_mode_t current,
                           tb_mode_t *selected)
{
    switch (event) {
    case TB_BUTTON_SHORT:
        *selected = tb_mode_next(running ? current : *selected);
        return running ? TB_PRESS_SWITCH : TB_PRESS_SELECT;
    case TB_BUTTON_LONG:
        return running ? TB_PRESS_STOP : TB_PRESS_START;
    case TB_BUTTON_NONE:
        break;
    }
    return TB_PRESS_NOTHING;
}

bool tb_start_press(tb_start_t *s, bool refused)
{
    s->left_ms = refused ? TB_REFUSE_MS : TB_START_MS;
    s->refused = refused;
    return !refused;
}

bool tb_start_step(tb_start_t *s, uint16_t dt_ms)
{
    if (!s->left_ms) {
        return false;
    }
    s->left_ms = dt_ms < s->left_ms ? (uint16_t)(s->left_ms - dt_ms) : 0U;
    return !s->left_ms && !s->refused;
}

bool tb_start_blink(const tb_start_t *s)
{
    /* Counted back from the end, which an odd number of parts makes on. */
    return s->left_ms && ((s->left_ms - 1U) / TB_START_BLINK_MS) % 2U == 0U;
}
