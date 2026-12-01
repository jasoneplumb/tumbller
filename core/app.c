#include "app.h"

#include <math.h>

#include "status.h"

tb_app_action_t tb_app_action(char byte)
{
    switch (byte) {
    case 'f':
    case 'b':
    case 'l':
    case 'i':
        return TB_APP_DRIVE;
    case 's':
        return TB_APP_RELEASE;
    case '1':
        return TB_APP_FOLLOW;
    case '2':
        return TB_APP_WANDER;
    case '4':
        return TB_APP_LIE;
    case '5':
        return TB_APP_BALANCE;
    case '0':
    case '3':
        return TB_APP_IGNORE;
    default:
        return byte >= '6' && byte <= '9' ? TB_APP_LEDS : TB_APP_NONE;
    }
}

void tb_app_drive(char byte, float *speed, float *turn)
{
    *speed = byte == 'f' ? TB_APP_SPEED : byte == 'b' ? -TB_APP_SPEED : 0.0f;
    *turn = byte == 'l' ? TB_APP_TURN : byte == 'i' ? -TB_APP_TURN : 0.0f;
}

uint8_t tb_app_led_level(char byte, uint8_t level)
{
    switch (byte) {
    case '9':
        return 0U;
    case '7':
        return level ? (uint8_t)(level - 1U) : 0U;
    case '8':
        return level + 1U < TB_STATUS_LEVELS ? (uint8_t)(level + 1U) : (uint8_t)(TB_STATUS_LEVELS - 1U);
    default:
        return TB_STATUS_LEVEL_DEFAULT;
    }
}

char tb_app_rx_byte(tb_app_rx_t *rx, char byte, bool first, bool checked)
{
    const char held = rx->held;

    rx->quiet_ms = 0;
    if (held && byte == held) {
        return held; /* the repeat waits in its place */
    }
    rx->held = first && !checked && tb_app_action(byte) != TB_APP_NONE ? byte : 0;
    return 0;
}

void tb_app_rx_line(tb_app_rx_t *rx)
{
    rx->held = 0;
}

char tb_app_rx_step(tb_app_rx_t *rx, uint16_t dt_ms)
{
    const char held = rx->held;

    if (!held) {
        return 0;
    }
    rx->quiet_ms = (uint16_t)(rx->quiet_ms + dt_ms);
    if (rx->quiet_ms < TB_APP_QUIET_MS) {
        return 0;
    }
    rx->held = 0;
    return held;
}

void tb_lie_init(tb_lie_t *l)
{
    l->phase = TB_LIE_SETTLE;
    l->time = 0.0f;
}

bool tb_lie_step(tb_lie_t *l, const tb_state_t *state, const tb_command_t *balance,
                 float dt, tb_command_t *out)
{
    float volts = 0.0f;

    switch (l->phase) {
    case TB_LIE_SETTLE:
        *out = *balance;
        if (fabsf(state->wheel_vel) < TB_LIE_STILL_VEL && fabsf(state->tilt) < TB_LIE_STILL_TILT) {
            l->time += dt;
        } else {
            l->time = 0.0f;
        }
        /* Tip on the backward swing: driving forward under a body still
         * swinging forward lets it carry on forward a little first. */
        if (l->time >= TB_LIE_STILL_S && state->tilt_rate <= 0.0f) {
            l->phase = TB_LIE_TIP;
            l->time = 0.0f;
        }
        return true;
    case TB_LIE_TIP:
        l->time += dt;
        if (state->tilt > -TB_LIE_TILT && l->time <= TB_LIE_TIP_S) {
            volts = TB_LIE_VOLTS;
        } else {
            l->phase = TB_LIE_BRAKE;
            l->time = 0.0f;
        }
        break;
    case TB_LIE_BRAKE:
        l->time += dt;
        if (l->time > TB_LIE_BRAKE_S || state->tilt < -TB_LIE_END) {
            return false;
        }
        break;
    }
    out->left = volts;
    out->right = volts;
    return true;
}
