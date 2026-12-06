#include "sim800l.h"
#include "uart.h"
#include <string.h>
#include <stdlib.h>
#include <util/delay.h>

void sim800l_init_basic(void) {
    uart_set_route(UART_ROUTE_GSM);
    uart_write_str("AT\r\n");
    _delay_ms(200);
    uart_write_str("ATE0\r\n");
    _delay_ms(200);
    /* Enable GPRS bearer for CIPGSMLOC (edit APN for your carrier if needed) */
    uart_write_str("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"\r\n");
    _delay_ms(300);
    uart_write_str("AT+SAPBR=1,1\r\n");
    _delay_ms(500);
}

void sim800l_request_location(void) {
    uart_set_route(UART_ROUTE_GSM);
    uart_write_str("AT+CIPGSMLOC=1,1\r\n");
}

bool sim800l_parse_line(const char *line, gsm_loc_t *loc) {
    /* Expected format: +CIPGSMLOC: <err>,<lon>,<lat>,<yyyy/mm/dd>,<hh:mm:ss> */
    if (strncmp(line, "+CIPGSMLOC:", 11) != 0) {
        return false;
    }

    char copy[96];
    strncpy(copy, line + 11, sizeof(copy) - 1U);
    copy[sizeof(copy) - 1U] = '\0';

    char *tok[5] = {0};
    uint8_t n = 0;
    char *p = copy;
    while (*p == ' ') p++;
    tok[n++] = p;
    while (*p && n < 5U) {
        if (*p == ',') {
            *p = '\0';
            tok[n++] = p + 1;
        }
        p++;
    }

    if (n >= 3U && atoi(tok[0]) == 0) {
        double lon = atof(tok[1]);
        double lat = atof(tok[2]);
        if (lat != 0.0 || lon != 0.0) {
            loc->lat_deg = lat;
            loc->lon_deg = lon;
            loc->valid = true;
            return true;
        }
    }
    return false;
}
