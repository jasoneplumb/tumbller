/*
 * Battery voltage on ADC2 (pin A2) through a resistor divider, measured
 * against the internal 1.1 V reference.
 *
 * The pin, the 10k/1.5k divider and the reference choice are taken from
 * Elegoo's published source. On the board the reading went from 4.15 V to
 * 7.69 V when the pack was switched on, which fits a two-cell pack, but it
 * has not been checked against a meter. With the pack off the pin still reads
 * about 4.15 V from USB power.
 */
#include "hal.h"

#include <avr/io.h>

#define BATTERY_CHANNEL 2U
#define REF_MILLIVOLTS 1100UL
#define DIVIDER_TOP 10000UL  /* ohm, battery to pin */
#define DIVIDER_BOTTOM 1500UL /* ohm, pin to ground */

void battery_init(void)
{
    DIDR0 |= _BV(ADC2D); /* no digital input buffer on the analogue pin */
    ADMUX = _BV(REFS1) | _BV(REFS0) | BATTERY_CHANNEL;
    /* 16 MHz / 128 = 125 kHz conversion clock; a conversion takes 104 us. */
    ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
}

uint16_t battery_millivolts(void)
{
    /* Called once per control period, so the previous conversion is long
     * finished. If it somehow is not, report the last value again. */
    static uint16_t millivolts;

    if (ADCSRA & _BV(ADSC)) {
        return millivolts;
    }
    if (ADCSRA & _BV(ADIF)) {
        const uint32_t pin_mv = (uint32_t)ADC * REF_MILLIVOLTS / 1024UL;
        millivolts = (uint16_t)(pin_mv * (DIVIDER_TOP + DIVIDER_BOTTOM) / DIVIDER_BOTTOM);
    }
    ADCSRA |= _BV(ADIF) | _BV(ADSC); /* clear the flag, start the next one */
    return millivolts;
}
