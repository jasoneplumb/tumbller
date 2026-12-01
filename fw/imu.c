/*
 * MPU-6050 driver over a polled I2C master. Every wait is bounded, so a stuck
 * bus fails the transfer instead of stalling the control loop.
 */
#include "hal.h"

#include <avr/io.h>
#include <util/delay.h>
#include <util/twi.h>

#define IMU_ADDR 0x68U

#define REG_SMPLRT_DIV 0x19U
#define REG_ACCEL_XOUT_H 0x3BU
#define REG_PWR_MGMT_1 0x6BU
#define REG_WHO_AM_I 0x75U

#define SCL_HZ 400000UL
/* Polls of TWINT before giving up. One byte takes about 25 us at 400 kHz and
 * a poll takes well under 1 us, so this is roughly forty byte times. */
#define TWI_POLLS 4000U

#define SDA_BIT PC4
#define SCL_BIT PC5

static bool twi_wait(void)
{
    for (uint16_t polls = TWI_POLLS; polls; polls--) {
        if (TWCR & _BV(TWINT)) {
            return true;
        }
    }
    return false;
}

/* An interrupted transfer, whether from a reset or a glitch, can leave the
 * chip holding SDA low while it waits for clocks. Clocking SCL by hand lets it
 * finish the byte and release the line. Costs at most 90 us, and nothing when
 * SDA is already high. */
static void bus_release(void)
{
    PORTC |= _BV(SDA_BIT) | _BV(SCL_BIT); /* pull-ups, in case the board has none */
    for (uint8_t i = 0; i < 9 && !(PINC & _BV(SDA_BIT)); i++) {
        DDRC |= _BV(SCL_BIT);
        PORTC &= (uint8_t)~_BV(SCL_BIT);
        _delay_us(5);
        DDRC &= (uint8_t)~_BV(SCL_BIT);
        PORTC |= _BV(SCL_BIT);
        _delay_us(5);
    }
}

/* Bring the bus to a known idle state. Used at start-up and after every
 * failed transfer, so the next one starts clean. */
static void twi_reset(void)
{
    TWCR = 0; /* hand the pins back so they can be driven directly */
    bus_release();
    TWSR = 0; /* prescaler 1 */
    TWBR = (uint8_t)((F_CPU / SCL_HZ - 16UL) / 2UL);
    TWCR = _BV(TWEN);
}

static void twi_stop(void)
{
    TWCR = _BV(TWINT) | _BV(TWSTO) | _BV(TWEN);
    for (uint16_t polls = TWI_POLLS; polls && (TWCR & _BV(TWSTO)); polls--) {
    }
}

static bool twi_start(uint8_t address_rw, uint8_t expect_start, uint8_t expect_ack)
{
    TWCR = _BV(TWINT) | _BV(TWSTA) | _BV(TWEN);
    if (!twi_wait() || TW_STATUS != expect_start) {
        return false;
    }
    TWDR = address_rw;
    TWCR = _BV(TWINT) | _BV(TWEN);
    return twi_wait() && TW_STATUS == expect_ack;
}

static bool twi_send(uint8_t byte)
{
    TWDR = byte;
    TWCR = _BV(TWINT) | _BV(TWEN);
    return twi_wait() && TW_STATUS == TW_MT_DATA_ACK;
}

static bool write_regs(uint8_t reg, const uint8_t *data, uint8_t len)
{
    bool ok = twi_start((uint8_t)(IMU_ADDR << 1) | TW_WRITE, TW_START, TW_MT_SLA_ACK)
           && twi_send(reg);

    while (ok && len--) {
        ok = twi_send(*data++);
    }
    if (!ok) {
        twi_reset();
        return false;
    }
    twi_stop();
    return true;
}

static bool read_regs(uint8_t reg, uint8_t *data, uint8_t len)
{
    bool ok = twi_start((uint8_t)(IMU_ADDR << 1) | TW_WRITE, TW_START, TW_MT_SLA_ACK)
           && twi_send(reg)
           && twi_start((uint8_t)(IMU_ADDR << 1) | TW_READ, TW_REP_START, TW_MR_SLA_ACK);

    while (ok && len--) {
        /* Acknowledge every byte except the last. */
        TWCR = _BV(TWINT) | _BV(TWEN) | (len ? _BV(TWEA) : 0);
        ok = twi_wait();
        *data++ = TWDR;
    }
    if (!ok) {
        twi_reset();
        return false;
    }
    twi_stop();
    return true;
}

static bool configure(uint8_t *who_am_i)
{
    /* Starting at SMPLRT_DIV: 1 kHz / (1 + 4) = 200 Hz output, 94 Hz low-pass,
     * gyro +/-500 deg/s, accelerometer +/-4 g. */
    static const uint8_t config[] = {0x04, 0x02, 0x08, 0x08};
    static const uint8_t wake = 0x01; /* leave sleep, clock from the X gyro */

    twi_reset();

    if (!read_regs(REG_WHO_AM_I, who_am_i, 1) || !write_regs(REG_PWR_MGMT_1, &wake, 1)) {
        return false;
    }
    _delay_ms(50); /* oscillator start-up after leaving sleep */
    return write_regs(REG_SMPLRT_DIV, config, sizeof config);
}

bool imu_init(uint8_t *who_am_i)
{
    /* The first attempt can fail when the processor was reset in the middle
     * of a transfer; seen once on the bench. An unconfigured chip stays asleep
     * and reads as all zeros, which would look like a perfectly upright robot,
     * so the caller must not balance if this returns false. */
    for (uint8_t attempt = 0; attempt < 3; attempt++) {
        if (configure(who_am_i)) {
            return true;
        }
    }
    return false;
}

bool imu_read(imu_raw_t *out)
{
    /* Accelerometer, temperature, gyro: seven big-endian words. */
    uint8_t raw[14];

    if (!read_regs(REG_ACCEL_XOUT_H, raw, sizeof raw)) {
        return false;
    }
    for (uint8_t i = 0; i < 3; i++) {
        out->accel[i] = (int16_t)(((uint16_t)raw[2 * i] << 8) | raw[2 * i + 1]);
        out->gyro[i] = (int16_t)(((uint16_t)raw[8 + 2 * i] << 8) | raw[9 + 2 * i]);
    }
    return true;
}
