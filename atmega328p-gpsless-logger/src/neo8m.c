#include "neo8m.h"
#include "config.h"
#include "uart.h"
#include <string.h>
#include <stdlib.h>
#include <util/delay.h>

/* Converts NMEA ddmm.mmmm or dddmm.mmmm to signed decimal degrees */
static double nmea_to_deg(const char *field, char hemi) {
    double val = atof(field);
    int deg = (int)(val / 100.0);
    double minutes = val - ((double)deg * 100.0);
    double out = (double)deg + (minutes / 60.0);
    if (hemi == 'S' || hemi == 'W') {
        out = -out;
    }
    return out;
}

void neo8m_power_init(void) {
    GPS_PWR_DDR |= (1U << GPS_PWR_PIN);
    neo8m_set_power(true);
}

void neo8m_set_power(bool enable) {
    if (enable) {
        /* Active-low P-MOSFET gate */
        GPS_PWR_PORT &= (uint8_t)~(1U << GPS_PWR_PIN);
    } else {
        GPS_PWR_PORT |= (1U << GPS_PWR_PIN);
    }
}

bool neo8m_poll_fix_line(const char *line, gps_fix_t *fix) {
    /* Support $GNRMC / $GPRMC and $GNGGA / $GPGGA */
    bool is_rmc = (strncmp(line, "$GNRMC,", 7) == 0 || strncmp(line, "$GPRMC,", 7) == 0);
    bool is_gga = (strncmp(line, "$GNGGA,", 7) == 0 || strncmp(line, "$GPGGA,", 7) == 0);
    if (!is_rmc && !is_gga) {
        return false;
    }

    char copy[96];
    strncpy(copy, line, sizeof(copy) - 1U);
    copy[sizeof(copy) - 1U] = '\0';

    /* Tokenize comma-separated fields */
    char *fields[16] = {0};
    uint8_t count = 0;
    char *p = copy;
    fields[count++] = p;
    while (*p && count < 16U) {
        if (*p == ',') {
            *p = '\0';
            fields[count++] = p + 1;
        }
        p++;
    }

    if (is_rmc) {
        /* $xxRMC,time,status,lat,N/S,lon,E/W,... */
        if (count > 6U && fields[2][0] == 'A' && fields[3][0] != '\0' && fields[5][0] != '\0') {
            fix->lat_deg = nmea_to_deg(fields[3], fields[4][0]);
            fix->lon_deg = nmea_to_deg(fields[5], fields[6][0]);
            fix->valid = true;
            return true;
        }
    } else if (is_gga) {
        /* $xxGGA,time,lat,N/S,lon,E/W,fix_quality,... */
        if (count > 6U && fields[6][0] >= '1' && fields[6][0] <= '6' &&
            fields[2][0] != '\0' && fields[4][0] != '\0') {
            fix->lat_deg = nmea_to_deg(fields[2], fields[3][0]);
            fix->lon_deg = nmea_to_deg(fields[4], fields[5][0]);
            fix->valid = true;
            return true;
        }
    }

    return false;
}

void neo8m_shutdown(void) {
    /* UBX-RXM-PMREQ (backup mode, indefinite sleep):
       Header B5 62, Class 02, ID 41, Len 08 00, duration=0, flags=02 (backup), CK_A, CK_B
       Checksum (Fletcher-8 over class..payload) = 0x4D, 0x3B */
    static const uint8_t ubx_pmreq[] = {
        0xB5, 0x62, 0x02, 0x41, 0x08, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
        0x4D, 0x3B
    };
    uart_set_route(UART_ROUTE_GPS);
    for (uint8_t i = 0; i < sizeof(ubx_pmreq); i++) {
        uart_write_byte(ubx_pmreq[i]);
    }
    _delay_ms(50);
    /* Cut VCC via high-side P-MOSFET */
    neo8m_set_power(false);
}
