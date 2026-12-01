/*
 * MODE button S2 on D10 (PB2), per Elegoo's schematic (zone C3) and
 * Lesson 5: it pulls the pin low while pressed, against a 10 kohm pull-up on
 * the board. The internal pull-up is on as well, as in Elegoo's source
 * (INPUT_PULLUP), which does no harm. The pin is polled once a control
 * period; core/button.h debounces it. D10 is also OC1B and SPI SS, neither
 * of which is used: Timer1 drives only OC1A (fw/ir.c), and SPI is off, so SS
 * as an input has no effect.
 */
#include "hal.h"

#include <avr/io.h>

#define BUTTON_BIT PB2

void button_init(void)
{
    DDRB &= (uint8_t)~_BV(BUTTON_BIT);
    PORTB |= _BV(BUTTON_BIT);
}

bool button_down(void)
{
    return (PINB & _BV(BUTTON_BIT)) == 0;
}
