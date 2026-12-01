/*
 * Wheel encoder edge counters. Left is on D2 (INT0), right on D4 (PCINT20).
 * Both edges of each hall pulse are counted.
 */
#include "hal.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>

#define LEFT_BIT PD2
#define RIGHT_BIT PD4

static volatile uint16_t left_edges, right_edges;

void encoder_init(void)
{
    DDRD &= (uint8_t)~(_BV(LEFT_BIT) | _BV(RIGHT_BIT));
    PORTD |= _BV(LEFT_BIT) | _BV(RIGHT_BIT); /* pull-ups, harmless if driven */

    EICRA = _BV(ISC00); /* INT0 on any edge */
    EIMSK = _BV(INT0);

    /* D4 is the only pin enabled in its pin-change group, so every interrupt
     * from the group is an edge on it. */
    PCMSK2 = _BV(PCINT20);
    PCICR = _BV(PCIE2);
}

void encoder_take(uint16_t *left, uint16_t *right)
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        *left = left_edges;
        *right = right_edges;
        left_edges = 0;
        right_edges = 0;
    }
}

ISR(INT0_vect)
{
    left_edges++;
}

ISR(PCINT2_vect)
{
    right_edges++;
}
