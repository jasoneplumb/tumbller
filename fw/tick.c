/*
 * Control tick on Timer2: an interrupt every millisecond, every fifth of
 * which is a control tick. HAL_TICK_HZ is not reachable on the 8-bit timer
 * directly, and Timer1, which could, makes the IR carrier on D9 (OC1A).
 * Timer2's own pins, D11 and D3, stay plain outputs: its compare outputs are
 * left disconnected. Timer0 is the motor PWM.
 */
#include "hal.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>

#define MS_PRESCALE 64UL
#define MS_TOP (F_CPU / MS_PRESCALE / 1000UL - 1UL)
#define US_PER_COUNT (MS_PRESCALE * 1000000UL / F_CPU)
#define MS_PER_TICK (1000U / HAL_TICK_HZ)

#if (F_CPU % (MS_PRESCALE * 1000UL)) != 0 || MS_TOP > 255UL \
    || (MS_PRESCALE * 1000000UL) % F_CPU != 0
#error "1 ms is not exactly reachable on Timer2 with this prescaler"
#endif
#if 1000U % HAL_TICK_HZ != 0
#error "HAL_TICK_HZ must divide 1000"
#endif

static volatile uint8_t pending;
static uint8_t ms_in_tick; /* used only in the interrupt */
/* tick_now() at the start of the current millisecond and of the current
 * control period, wrapping at 2^32 so that differences are right across the
 * wrap. */
static volatile uint32_t base;
static volatile uint32_t period_start;

void tick_init(void)
{
    /* Clear-on-compare mode, counting F_CPU / 64, outputs disconnected. */
    TCCR2A = _BV(WGM21);
    TCCR2B = _BV(CS22);
    OCR2A = (uint8_t)MS_TOP;
    TIMSK2 = _BV(OCIE2A);
}

uint8_t tick_take(void)
{
    uint8_t count;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count = pending;
        pending = 0;
    }
    return count;
}

uint32_t tick_now(void)
{
    uint32_t start;
    uint8_t timer;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        start = base;
        timer = TCNT2;
        /* With interrupts off the timer can wrap before its interrupt moves
         * the base on, which leaves the flag set. Re-read it: a small value
         * has wrapped, one near the top is about to. */
        if (TIFR2 & _BV(OCF2A)) {
            timer = TCNT2;
            if (timer < (MS_TOP + 1UL) / 2U) {
                start += 1000UL;
            }
        }
    }
    return start + (uint32_t)timer * US_PER_COUNT;
}

uint16_t tick_period_us(void)
{
    uint32_t elapsed;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        elapsed = tick_now() - period_start;
    }
    return elapsed > UINT16_MAX ? UINT16_MAX : (uint16_t)elapsed;
}

ISR(TIMER2_COMPA_vect)
{
    base += 1000UL;
    if (++ms_in_tick == MS_PER_TICK) {
        ms_in_tick = 0;
        period_start = base;
        if (pending < UINT8_MAX) {
            pending++;
        }
    }
    ir_ms();
}
