#include "link.h"

void tb_link_init(tb_link_t *l, uint16_t timeout)
{
    l->timeout = timeout;
    tb_link_heard(l);
}

void tb_link_heard(tb_link_t *l)
{
    l->quiet = 0;
    l->lost = false;
}

bool tb_link_step(tb_link_t *l)
{
    if (l->timeout == 0 || l->lost) {
        return false;
    }
    if (++l->quiet < l->timeout) {
        return false;
    }
    l->lost = true;
    return true;
}

uint8_t tb_link_rate_byte(bool slow)
{
    return slow ? (uint8_t)TB_LINK_SLOW_FLAG : 0x00U;
}

uint32_t tb_link_baud(uint8_t stored)
{
    return stored == TB_LINK_SLOW_FLAG ? TB_LINK_SLOW_BAUD : TB_LINK_FAST_BAUD;
}

bool tb_link_report_fits(uint32_t baud, uint16_t ticks)
{
    return baud != TB_LINK_SLOW_BAUD || ticks >= TB_LINK_SLOW_MIN_REPORT_TICKS;
}
