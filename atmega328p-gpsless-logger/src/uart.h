#ifndef UART_H
#define UART_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    UART_ROUTE_GPS = 0,
    UART_ROUTE_GSM = 1
} uart_route_t;

void uart_init(uint32_t baud);
void uart_set_route(uart_route_t route);
void uart_flush_rx(void);
void uart_write_byte(uint8_t b);
void uart_write_str(const char *s);
bool uart_available(void);
uint8_t uart_read_byte(void);
bool uart_read_line(char *buf, uint16_t max_len);

#endif /* UART_H */
