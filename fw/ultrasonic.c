/*
 * Ultrasonic range sensor (HC-SR04 type): trigger D11 (PB3), echo A3 (PC3,
 * PCINT11). Pins from Elegoo's published Tumbller source.
 *
 * The sensor answers a 10 us trigger with an echo pulse as long as the sound
 * took to get there and back. A pulse longer than RANGE_MAX_MM's, or none by
 * the next trigger, counts as no echo in range.
 */
#include "hal.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>
#include <util/delay.h>

#define TRIG_BIT PB3
#define ECHO_BIT PC3

#define RANGE_MAX_MM 4000UL
/* Sound at about 20 C: 343 m/s, there and back, so 0.1715 mm per us. */
#define MM_PER_1000_US 172UL
#define ECHO_MAX_US (RANGE_MAX_MM * 1000UL / MM_PER_1000_US)

static volatile uint32_t rise;      /* tick_now() at the echo's rising edge */
static volatile uint32_t width;     /* echo length in us */
static volatile bool rose, measured;
static bool echo_high;              /* the echo's level at the last interrupt */
static uint16_t distance_mm;
static uint8_t until_trigger = 1;

void ultrasonic_init(void)
{
    DDRB |= _BV(TRIG_BIT);
    PORTB &= (uint8_t)~_BV(TRIG_BIT);
    DDRC &= (uint8_t)~_BV(ECHO_BIT); /* the sensor drives it */
    echo_high = (PINC & _BV(ECHO_BIT)) != 0;

    PCMSK1 |= _BV(PCINT11);
    PCICR |= _BV(PCIE1);
}

void ultrasonic_poll(void)
{
    if (--until_trigger) {
        return;
    }
    until_trigger = RANGE_PERIOD_TICKS;

    /* Result of the measurement started last time. */
    bool done;
    uint32_t us;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        done = measured;
        us = width;
        measured = false;
        rose = false;
    }
    distance_mm = (done && us <= ECHO_MAX_US) ? (uint16_t)(us * MM_PER_1000_US / 1000UL) : 0;

    PORTB |= _BV(TRIG_BIT);
    _delay_us(10);
    PORTB &= (uint8_t)~_BV(TRIG_BIT);
}

/* The previous trigger was RANGE_PERIOD_TICKS - 1 periods ago, 45 ms: longer
 * than the longest echo in range (23 ms) and the sensor's own no-echo
 * timeout (about 38 ms). */
bool ultrasonic_quiet(void)
{
    return until_trigger == 1U;
}

uint16_t ultrasonic_mm(void)
{
    return distance_mm;
}

/* The IR receivers share the interrupt, so only a change on the echo counts. */
void ultrasonic_pin_change(uint8_t pins, uint32_t now)
{
    const bool high = (pins & _BV(ECHO_BIT)) != 0;

    if (high == echo_high) {
        return;
    }
    echo_high = high;
    if (high) {
        rise = now;
        rose = true;
    } else if (rose && !measured) {
        width = now - rise;
        measured = true;
    }
}

/* Port C's pin-change interrupt, shared by the echo (A3) and the IR
 * receivers (A0, A1). The pins and the time are read once, first, for all. */
ISR(PCINT1_vect)
{
    const uint8_t pins = PINC;
    const uint32_t now = tick_now();

    ultrasonic_pin_change(pins, now);
    ir_pin_change(pins);
}
