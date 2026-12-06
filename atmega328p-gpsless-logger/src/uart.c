#include "uart.h"
#include "config.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

#define RX_BUF_SIZE 128U

static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint8_t rx_head = 0;
static volatile uint8_t rx_tail = 0;

ISR(USART_RX_vect) {
    uint8_t data = UDR0;
    uint8_t next = (uint8_t)((rx_head + 1U) % RX_BUF_SIZE);
    if (next != rx_tail) {
        rx_buf[rx_head] = data;
        rx_head = next;
    }
}

void uart_init(uint32_t baud) {
    /* Use U2X0 = 1 for clean 9600 baud at 16 MHz */
    uint16_t ubrr = (uint16_t)((F_CPU / (8UL * baud)) - 1UL);
    UCSR0A = (1U << U2X0);
    UBRR0H = (uint8_t)(ubrr >> 8);
    UBRR0L = (uint8_t)(ubrr & 0xFFU);

    UCSR0B = (1U << RXEN0) | (1U << TXEN0) | (1U << RXCIE0);
    UCSR0C = (1U << UCSZ01) | (1U << UCSZ00); /* 8N1 */

    UART_MUX_DDR |= (1U << UART_MUX_PIN);
    uart_set_route(UART_ROUTE_GPS);
}

void uart_set_route(uart_route_t route) {
    if (route == UART_ROUTE_GSM) {
        UART_MUX_PORT |= (1U << UART_MUX_PIN);
    } else {
        UART_MUX_PORT &= (uint8_t)~(1U << UART_MUX_PIN);
    }
    _delay_ms(5);
    uart_flush_rx();
}

void uart_flush_rx(void) {
    cli();
    rx_head = 0;
    rx_tail = 0;
    sei();
}

void uart_write_byte(uint8_t b) {
    while (!(UCSR0A & (1U << UDRE0))) {
        ;
    }
    UDR0 = b;
}

void uart_write_str(const char *s) {
    while (*s) {
        uart_write_byte((uint8_t)*s++);
    }
}

bool uart_available(void) {
    return (rx_head != rx_tail);
}

uint8_t uart_read_byte(void) {
    if (rx_head == rx_tail) {
        return 0;
    }
    uint8_t b = rx_buf[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1U) % RX_BUF_SIZE);
    return b;
}

bool uart_read_line(char *buf, uint16_t max_len) {
    static uint16_t idx = 0;
    while (uart_available()) {
        char c = (char)uart_read_byte();
        if (c == '\n' || c == '\r') {
            if (idx > 0) {
                buf[idx] = '\0';
                idx = 0;
                return true;
            }
        } else if (idx < (max_len - 1U)) {
            buf[idx++] = c;
        } else {
            /* Overflow protection: reset line */
            idx = 0;
        }
    }
    return false;
}
