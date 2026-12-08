/*
 * Hardware layer for the Tumbller's ATmega328P (16 MHz crystal). Bare-metal:
 * no Arduino core. F_CPU comes from the build.
 */
#ifndef TB_HAL_H
#define TB_HAL_H

#include <stdbool.h>
#include <stdint.h>

#include "../core/control.h"

#define HAL_TICK_HZ 200U /* control rate */

/* ---- UART (USART0, 8N1) ------------------------------------------------
 * Transmit never blocks: bytes that do not fit in the buffer are dropped and
 * counted, so a slow link cannot stall the control loop.
 *
 * D0/D1 are shared by the Nano's USB serial (CH340) and the DX-BT16
 * Bluetooth LE module: whatever is sent goes to both, and either can send.
 * The rate is the link rate kept in EEPROM (core/link.h, `n`). */
void uart_init(uint32_t baud);
/* Changes the rate at once, even mid-byte: wait for uart_tx_idle first. */
void uart_set_baud(uint32_t baud);
/* True when every queued byte has been sent, the last one completely. */
bool uart_tx_idle(void);
bool uart_put(uint8_t byte);
void uart_write(const char *text);
/* Same for a string in program memory (PSTR), which costs no RAM. */
void uart_write_P(const char *text);
int16_t uart_get(void);            /* next received byte, or -1 */
uint16_t uart_tx_dropped(void);

/* ---- Control tick (Timer2) ---------------------------------------------
 * A 1 ms interrupt on Timer2, every fifth of which is a control tick. Timer1
 * is the IR carrier (below) and Timer0 the motor PWM. */
void tick_init(void);
/* Ticks elapsed since the last call. More than 1 means the loop overran. */
uint8_t tick_take(void);
/* Time in microseconds, in 4 us steps, wrapping at 2^32 (about 71 minutes),
 * so the unsigned difference of two readings is the time between them. Safe
 * in an interrupt handler. */
uint32_t tick_now(void);
/* Microseconds since the latest tick began. */
uint16_t tick_period_us(void);

/* ---- Ultrasonic range sensor -------------------------------------------
 * Trigger on D11, echo on A3 (PCINT11), per Elegoo's Tumbller source. A 10 us
 * trigger every RANGE_PERIOD_TICKS control periods; the echo's length is timed
 * in the pin-change interrupt. Call ultrasonic_init after encoder_init, which
 * sets the pin-change enable register outright. */
#define RANGE_PERIOD_TICKS 10U /* 50 ms */
void ultrasonic_init(void);
/* Once per control period: starts a measurement when one is due. */
void ultrasonic_poll(void);
/* Latest distance in mm, 0 when the last measurement had no echo in range. */
uint16_t ultrasonic_mm(void);
/* True in the period whose ultrasonic_poll will trigger: the last echo has
 * long ended and the next has not begun, so interrupts can be held off for a
 * moment without spoiling a measurement. */
bool ultrasonic_quiet(void);

/* ---- Status LEDs ---------------------------------------------------------
 * Four WS2812B RGB LEDs chained from D3; core/status.h gives the frame. */
void leds_init(void);
/* Sends `count` bytes, three per LED, green, red, blue. Interrupts are held
 * off throughout: about 10 us a byte. Call it only when ultrasonic_quiet. */
void leds_show(const uint8_t *bytes, uint8_t count);

/* ---- Side infrared obstacle sensors -------------------------------------
 * Two IR LEDs on D9 (OC1A), active-low, and two 38 kHz receivers, left on A0
 * (PCINT8) and right on A1 (PCINT9), whose output is low while they see the
 * carrier. Every IR_PERIOD_MS a 1 ms burst of Timer1's 38 kHz carrier goes
 * out; a receiver output that falls within IR_LISTEN_MS of the burst's start
 * is a hit on that side. Light that does not come from the burst, such as a
 * remote control's, rarely falls in that window. Both run in interrupts, so
 * the control loop never waits. Call ir_init after encoder_init and
 * tick_init. */
#define IR_PERIOD_MS 15U /* as in Elegoo's source */
#define IR_LISTEN_MS 2U
#define IR_HISTORY 8U    /* bursts kept */
#define IR_SEEN_HITS 5U  /* hits of the last IR_HISTORY that are an obstacle */
void ir_init(void);
/* How many of the last IR_HISTORY bursts were hits on each side. */
void ir_hits(uint8_t *left, uint8_t *right);
/* TB_IR_LEFT and TB_IR_RIGHT (core/wander.h) for each side with at least
 * IR_SEEN_HITS hits. */
uint8_t ir_seen(void);

/* ---- Mode button --------------------------------------------------------
 * MODE button S2 on D10, active-low; core/button.h debounces it. */
void button_init(void);
bool button_down(void); /* the raw level: true while pressed */

/* ---- Interrupt hooks ------------------------------------------------------
 * Called only from the interrupt handlers named, not by the main loop. */
/* From the tick interrupt, once a millisecond: times the IR bursts. */
void ir_ms(void);
/* From the PCINT1 interrupt (port C, A0..A5) with the port's pin levels
 * (PINC) and tick_now(), read once for both. Several pins share the
 * interrupt, so each handler looks for a change on its own pins. */
void ultrasonic_pin_change(uint8_t pins, uint32_t now);
void ir_pin_change(uint8_t pins);

/* ---- IMU (MPU-6050 on I2C) ----------------------------------------------
 * Configured for +/-4 g and +/-500 deg/s at a 200 Hz output rate. Axes are
 * the chip's own; mapping them to the robot is the caller's job.
 *
 * Measured on this board by moving the robot by hand: chip Z points up, a
 * forward lean raises accelerometer Y and reads positive on gyro X, and a
 * left turn reads positive on gyro Z. */
#define IMU_ACCEL_LSB_PER_G 8192
#define IMU_GYRO_LSB_PER_DPS 65.5f

typedef struct {
    int16_t accel[3]; /* x, y, z */
    int16_t gyro[3];
} imu_raw_t;

/* Both return false on a bus error or timeout; neither can block for long.
 * `who_am_i` receives the chip's identity register (0x68 on a genuine part). */
bool imu_init(uint8_t *who_am_i);
bool imu_read(imu_raw_t *out);

/* ---- Wheel encoders -----------------------------------------------------
 * One hall channel per wheel, so only the edge count is known. Direction has
 * to be inferred by the caller. Motor switching rings these lines; edges
 * pass a glitch filter (core/edge.h, #25). One revolution is 576 edges: the right wheel
 * gave 2881 for 5 turns by hand (core/robot.h). */
void encoder_init(void);
/* Edges on each wheel since the last call. */
void encoder_take(uint16_t *left, uint16_t *right);

/* ---- Battery voltage ---------------------------------------------------- */
void battery_init(void);
/* Latest reading in millivolts; also starts the next conversion. The first
 * call after battery_init returns 0. */
uint16_t battery_millivolts(void);

/* ---- Motors (TB6612 driver) ---------------------------------------------
 * Duty is -255..255, positive driving the wheel forward. The driver brakes
 * during the off part of each PWM cycle, so the mean motor voltage is close
 * to duty / 255 of the battery voltage. */
#define MOTOR_DUTY_MAX 255

void motor_init(void);         /* leaves the driver in standby */
void motor_enable(bool on);    /* false puts the driver in standby: wheels free */
void motor_set(int16_t left, int16_t right);

/* ---- Sensors in the control core's frame --------------------------------
 * Reads the IMU, encoders and battery and converts them to the units and
 * axes of tb_sensors_t. */
typedef enum {
    CAL_IDLE,
    CAL_BUSY,
    CAL_DONE,
    CAL_MOVED /* the robot was not still; the old offsets were kept */
} cal_status_t;

void sensors_init(void);
/* `volts_left` and `volts_right` are the motor voltages applied over the last
 * period (0 when undriven); wheel direction is inferred from them, since the
 * encoders cannot tell. Returns false if the IMU read failed; the IMU fields
 * are then NaN so the control loop rejects them. */
bool sensors_read(float volts_left, float volts_right, tb_sensors_t *out);
/* Start measuring the gyro offsets over the next second. The robot must be
 * still. Poll sensors_calibration() for the outcome. */
void sensors_calibrate(void);
cal_status_t sensors_calibration(void);

#endif
