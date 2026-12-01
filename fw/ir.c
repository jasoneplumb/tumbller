/*
 * Side infrared obstacle sensors. Pins and parts from Elegoo's
 * schematic (BalanceCarRobot-SCH-V06) and Lesson 3:
 *
 *   - D9 (PB1, OC1A) sinks two IR204C-A LEDs, 940 nm, wired 5 V -> 2 kohm ->
 *     LED -> D9: low lights them, at about 1.9 mA.
 *   - A0 (PC0, PCINT8) and A1 (PC1, PCINT9) are the left and right IRM-56384
 *     receivers. Each output goes low while it sees a 38 kHz carrier, in
 *     pulses of 400 to 800 us for a burst like this one.
 *
 * Timer1 runs continuously in clear-on-compare mode with no prescaler,
 * toggling OC1A at twice the carrier frequency. A burst connects OC1A to the
 * pin; between bursts the pin is a plain output held high, LEDs off. So the
 * carrier is exact, costs no CPU and does not jitter with other interrupts,
 * which Elegoo's bit-banged 1 ms burst every 15 ms did (Ultrasonic.h).
 *
 * Detection is tied to the burst: only a receiver output falling within
 * IR_LISTEN_MS of the burst's start is a hit, and a receiver held low by
 * something else gives no falling edge. Elegoo's code counted every low pulse
 * in a 50 ms window instead.
 */
#include "hal.h"
#include "../core/wander.h"

#include <avr/interrupt.h>
#include <avr/io.h>

#define LED_BIT PB1
#define LEFT_BIT PC0
#define RIGHT_BIT PC1
#define RECEIVER_BITS (_BV(LEFT_BIT) | _BV(RIGHT_BIT))

#define CARRIER_HZ 38000UL
/* Two compare matches per carrier cycle: 38.10 kHz. */
#define CARRIER_TOP (F_CPU / (2UL * CARRIER_HZ) - 1UL)
#define BURST_MS 1U /* 38 carrier cycles; Elegoo's source sends 39 */

#if CARRIER_TOP > 65535UL
#error "the carrier is not reachable on Timer1"
#endif
#if IR_HISTORY != 8U || IR_SEEN_HITS > IR_HISTORY
#error "the history is one bit per burst in a byte"
#endif
#if BURST_MS >= IR_LISTEN_MS || IR_LISTEN_MS >= IR_PERIOD_MS
#error "the burst must end within the listening window, and that within the period"
#endif

/* Used only in the interrupts, which do not nest. */
static uint8_t ms_in_period;
static bool listening;  /* the window after a burst's start is open */
static uint8_t fell;    /* receiver bits that fell in this window */
static uint8_t last_pins; /* receiver levels at the last pin change */
/* One bit per burst, newest in bit 0. Written only in the tick interrupt;
 * one byte each, so the main loop reads them whole. */
static volatile uint8_t left_history, right_history;

void ir_init(void)
{
    PORTB |= _BV(LED_BIT);
    DDRB |= _BV(LED_BIT);

    TCCR1A = 0; /* carrier disconnected */
    TCCR1B = _BV(WGM12) | _BV(CS10);
    OCR1A = (uint16_t)CARRIER_TOP;
    TIMSK1 = 0;

    /* The receivers drive their outputs; the pull-ups are as in Elegoo's
     * source, and hold the inputs high if one is unplugged. */
    DDRC &= (uint8_t)~RECEIVER_BITS;
    PORTC |= RECEIVER_BITS;
    last_pins = PINC & RECEIVER_BITS;

    PCMSK1 |= _BV(PCINT8) | _BV(PCINT9);
    PCICR |= _BV(PCIE1);
}

static uint8_t count_ones(uint8_t bits)
{
    uint8_t count = 0;

    for (; bits; bits &= (uint8_t)(bits - 1U)) {
        count++;
    }
    return count;
}

void ir_hits(uint8_t *left, uint8_t *right)
{
    *left = count_ones(left_history);
    *right = count_ones(right_history);
}

uint8_t ir_seen(void)
{
    uint8_t left, right;

    ir_hits(&left, &right);
    return (uint8_t)((left >= IR_SEEN_HITS ? TB_IR_LEFT : 0U)
                     | (right >= IR_SEEN_HITS ? TB_IR_RIGHT : 0U));
}

void ir_ms(void)
{
    if (ms_in_period == 0) {
        fell = 0;
        listening = true;
        TCCR1A = _BV(COM1A0); /* toggle OC1A on each compare: the carrier */
    } else if (ms_in_period == BURST_MS) {
        TCCR1A = 0; /* back to the port, which holds the LEDs off */
    } else if (ms_in_period == IR_LISTEN_MS) {
        listening = false;
        left_history = (uint8_t)(left_history << 1) | ((fell & _BV(LEFT_BIT)) ? 1U : 0U);
        right_history = (uint8_t)(right_history << 1) | ((fell & _BV(RIGHT_BIT)) ? 1U : 0U);
    }
    if (++ms_in_period == IR_PERIOD_MS) {
        ms_in_period = 0;
    }
}

void ir_pin_change(uint8_t pins)
{
    pins &= RECEIVER_BITS;
    if (listening) {
        fell |= (uint8_t)(last_pins & ~pins);
    }
    last_pins = pins;
}
