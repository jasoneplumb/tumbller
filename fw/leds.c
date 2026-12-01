/*
 * Four WS2812B RGB LEDs chained from D3 (PD3), per Elegoo's schematic
 * (BalanceCarRobot-SCH-V06, zone C2-D2) and Lesson 5. What they show is
 * core/status.c's.
 *
 * The LEDs take 24 bits each at 800 kHz, the length of each high pulse
 * giving the bit (WS2812B datasheet, pp. 2-5): T0H 0.35 us, T1H 0.9 us, each
 * +-150 ns, a bit 1.25 us. At 16 MHz that is 20 cycles a bit, high for 6 for
 * a 0 (375 ns) and 14 for a 1 (875 ns). The timing is too tight for C, so
 * the bits go out from cycle-counted assembly with interrupts off. Between
 * bytes the line stays low 5 cycles longer, well inside what the LEDs allow.
 *
 * A frame is 12 bytes, about 123 us. The blackout delays interrupts, never
 * loses them, so long as no source fires twice within it:
 *   - encoder edges at the top wheel speed, about 18 rad/s at 576 edges a
 *     turn, come 0.6 ms apart on each wheel;
 *   - the UART holds two received bytes and a third in its shift register,
 *     and at 115200 baud no more than two arrive in 123 us;
 *   - the 1 ms tick is a little late, which tick_now() allows for.
 * The ultrasonic echo is timed in its interrupt, so a blackout over one of
 * its edges would add up to 123 us, about 2 cm. The caller sends frames only
 * just before a trigger (ultrasonic_quiet), when no echo is under way.
 *
 * Nothing else on port D is written in an interrupt, so the port is read
 * once for the frame, with interrupts off.
 */
#include "hal.h"

#include <avr/io.h>
#include <util/atomic.h>

#define DATA_BIT PD3

#if F_CPU != 16000000UL
#error "the bit timing is counted in cycles of a 16 MHz clock"
#endif

void leds_init(void)
{
    PORTD &= (uint8_t)~_BV(DATA_BIT);
    DDRD |= _BV(DATA_BIT);
}

void leds_show(const uint8_t *bytes, uint8_t count)
{
    if (count == 0) {
        return;
    }

    uint8_t byte, bit;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        const uint8_t hi = PORTD | _BV(DATA_BIT);
        const uint8_t lo = PORTD & (uint8_t)~_BV(DATA_BIT);

        /* Cycle counts from the rising edge, the `out` of hi at 0. */
        __asm__ volatile(
            "1:  ld   %[byte], %a[ptr]+ \n\t"
            "    ldi  %[bit], 8         \n\t"
            "2:  out  %[port], %[hi]    \n\t" /* 0: rise */
            "    nop                    \n\t" /* 1 */
            "    nop                    \n\t" /* 2 */
            "    nop                    \n\t" /* 3 */
            "    nop                    \n\t" /* 4 */
            "    sbrs %[byte], 7        \n\t" /* 5; skips to 7 for a 1 */
            "    out  %[port], %[lo]    \n\t" /* 6: fall for a 0 */
            "    lsl  %[byte]           \n\t" /* 7 */
            "    nop                    \n\t" /* 8 */
            "    nop                    \n\t" /* 9 */
            "    nop                    \n\t" /* 10 */
            "    nop                    \n\t" /* 11 */
            "    nop                    \n\t" /* 12 */
            "    nop                    \n\t" /* 13 */
            "    out  %[port], %[lo]    \n\t" /* 14: fall for a 1 */
            "    nop                    \n\t" /* 15 */
            "    nop                    \n\t" /* 16 */
            "    dec  %[bit]            \n\t" /* 17 */
            "    brne 2b                \n\t" /* 18-19, then the next rise at 20 */
            "    dec  %[count]          \n\t" /* 19: a byte done */
            "    brne 1b                \n\t" /* 20-21; ld, ldi, rise at 25 */
            : [byte] "=&r"(byte), [bit] "=&d"(bit), [ptr] "+e"(bytes), [count] "+r"(count)
            : [port] "I"(_SFR_IO_ADDR(PORTD)), [hi] "r"(hi), [lo] "r"(lo)
            : "memory");
    }
    /* The line now stays low, which latches the frame after 50 us; frames
     * are far further apart than that. */
}
