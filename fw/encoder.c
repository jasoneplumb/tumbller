/*
 * Wheel encoder edge counters. Left is on D2 (INT0), right on D4 (PCINT20).
 * Both edges of each hall pulse are counted, through the glitch filter in
 * core/edge.h: motor switching rings these lines (#25).
 */
#include "hal.h"

#include "../core/edge.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>

#define LEFT_BIT PD2
#define RIGHT_BIT PD4

static volatile uint16_t left_edges, right_edges;
static tb_edge_t left_filter, right_filter; /* used only in the interrupts */

void encoder_init(void)
{
    DDRD &= (uint8_t)~(_BV(LEFT_BIT) | _BV(RIGHT_BIT));
    PORTD |= _BV(LEFT_BIT) | _BV(RIGHT_BIT); /* pull-ups, harmless if driven */

    const uint32_t now = tick_now();
    tb_edge_init(&left_filter, (PIND & _BV(LEFT_BIT)) != 0, now);
    tb_edge_init(&right_filter, (PIND & _BV(RIGHT_BIT)) != 0, now);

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

/* One copy for both interrupts, to save flash. */
static __attribute__((noinline)) void edge(tb_edge_t *filter, uint8_t bit,
                                           volatile uint16_t *edges)
{
    if (tb_edge_accept(filter, (PIND & bit) != 0, tick_now())) {
        (*edges)++;
    }
}

ISR(INT0_vect)
{
    edge(&left_filter, _BV(LEFT_BIT), &left_edges);
}

ISR(PCINT2_vect)
{
    edge(&right_filter, _BV(RIGHT_BIT), &right_edges);
}
