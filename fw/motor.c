/*
 * TB6612 motor driver. Each motor has one direction pin (the board inverts it
 * for the driver's second input) and one PWM pin on Timer0.
 *
 *   left:  direction D7 (PD7), PWM D5 (PD5, OC0B)
 *   right: direction D12 (PB4), PWM D6 (PD6, OC0A)
 *   standby: D8 (PB0), low = standby
 */
#include "hal.h"

#include <avr/io.h>

#define LEFT_DIR_BIT PD7
#define LEFT_PWM_BIT PD5
#define RIGHT_PWM_BIT PD6
#define RIGHT_DIR_BIT PB4
#define STANDBY_BIT PB0

/* Direction pin level that turns the wheel forward. */
#define LEFT_FORWARD_HIGH 0
#define RIGHT_FORWARD_HIGH 0

void motor_init(void)
{
    PORTB &= (uint8_t)~_BV(STANDBY_BIT);
    DDRB |= _BV(STANDBY_BIT) | _BV(RIGHT_DIR_BIT);
    DDRD |= _BV(LEFT_DIR_BIT) | _BV(LEFT_PWM_BIT) | _BV(RIGHT_PWM_BIT);

    /* Phase-correct PWM at F_CPU / 510 = 31.4 kHz, above hearing. In this
     * mode a compare value of zero holds the pin low for the whole cycle. */
    OCR0A = 0;
    OCR0B = 0;
    TCCR0A = _BV(COM0A1) | _BV(COM0B1) | _BV(WGM00);
    TCCR0B = _BV(CS00);
}

void motor_enable(bool on)
{
    if (on) {
        PORTB |= _BV(STANDBY_BIT);
    } else {
        OCR0A = 0;
        OCR0B = 0;
        PORTB &= (uint8_t)~_BV(STANDBY_BIT);
    }
}

static uint8_t magnitude(int16_t duty)
{
    if (duty < 0) {
        duty = (int16_t)-duty;
    }
    return (uint8_t)(duty > MOTOR_DUTY_MAX ? MOTOR_DUTY_MAX : duty);
}

void motor_set(int16_t left, int16_t right)
{
    if ((left >= 0) == (bool)LEFT_FORWARD_HIGH) {
        PORTD |= _BV(LEFT_DIR_BIT);
    } else {
        PORTD &= (uint8_t)~_BV(LEFT_DIR_BIT);
    }
    if ((right >= 0) == (bool)RIGHT_FORWARD_HIGH) {
        PORTB |= _BV(RIGHT_DIR_BIT);
    } else {
        PORTB &= (uint8_t)~_BV(RIGHT_DIR_BIT);
    }
    OCR0B = magnitude(left);
    OCR0A = magnitude(right);
}
