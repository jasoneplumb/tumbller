#include "hal.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/atomic.h>

/* Sizes must be powers of two no larger than 256: indices are 8-bit and wrap
 * with a mask. One slot is always left empty to tell full from empty. */
#define TX_SIZE 256U /* holds two of the longest report lines */
#define RX_SIZE 32U

/* Each index has a single writer: head by the producer, tail by the consumer. */
static uint8_t tx_buf[TX_SIZE];
static volatile uint8_t tx_head, tx_tail;
static uint8_t rx_buf[RX_SIZE];
static volatile uint8_t rx_head, rx_tail;
static volatile uint16_t tx_dropped;
static volatile bool tx_started; /* TXC0 is only meaningful once a byte has gone */

void uart_init(uint32_t baud)
{
    /* The Bluetooth module drives RXD through an open-collector transistor,
     * so with the USB cable unplugged nothing else may hold it high. */
    PORTD |= _BV(PD0);
    uart_set_baud(baud);
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);
    UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);
}

void uart_set_baud(uint32_t baud)
{
    /* Double-speed mode: 16 MHz reaches 115200 with a 2.1 % error, and
     * 9600..38400 with 0.2 %. */
    UCSR0A = _BV(U2X0);
    UBRR0 = (uint16_t)((F_CPU + 4UL * baud) / (8UL * baud) - 1UL);
}

bool uart_tx_idle(void)
{
    return tx_head == tx_tail && (!tx_started || (UCSR0A & _BV(TXC0)));
}

bool uart_put(uint8_t byte)
{
    const uint8_t head = tx_head;
    const uint8_t next = (uint8_t)((head + 1U) & (TX_SIZE - 1U));

    if (next == tx_tail) {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            tx_dropped++;
        }
        return false;
    }
    tx_buf[head] = byte;
    tx_head = next;

    /* UCSR0B is also written by the transmit interrupt. */
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        UCSR0B |= _BV(UDRIE0);
    }
    return true;
}

void uart_write(const char *text)
{
    while (*text) {
        uart_put((uint8_t)*text++);
    }
}

void uart_write_P(const char *text)
{
    char c;

    while ((c = (char)pgm_read_byte(text++)) != '\0') {
        uart_put((uint8_t)c);
    }
}

int16_t uart_get(void)
{
    const uint8_t tail = rx_tail;

    if (tail == rx_head) {
        return -1;
    }
    const uint8_t byte = rx_buf[tail];
    rx_tail = (uint8_t)((tail + 1U) & (RX_SIZE - 1U));
    return byte;
}

uint16_t uart_tx_dropped(void)
{
    uint16_t count;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        count = tx_dropped;
    }
    return count;
}

ISR(USART_UDRE_vect)
{
    const uint8_t tail = tx_tail;

    if (tail == tx_head) {
        UCSR0B &= (uint8_t)~_BV(UDRIE0);
        return;
    }
    /* Writing 1 clears the transmit-complete flag, which sets again once
     * this byte has left the shift register with nothing after it. The
     * error flags must be written as 0. */
    UCSR0A = _BV(U2X0) | _BV(TXC0);
    tx_started = true;
    UDR0 = tx_buf[tail];
    tx_tail = (uint8_t)((tail + 1U) & (TX_SIZE - 1U));
}

ISR(USART_RX_vect)
{
    const uint8_t byte = UDR0; /* reading clears the interrupt */
    const uint8_t head = rx_head;
    const uint8_t next = (uint8_t)((head + 1U) & (RX_SIZE - 1U));

    if (next != rx_tail) {
        rx_buf[head] = byte;
        rx_head = next;
    }
}
