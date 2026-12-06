#ifndef NEO8M_H
#define NEO8M_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    bool valid;
    double lat_deg;
    double lon_deg;
} gps_fix_t;

void neo8m_power_init(void);
void neo8m_set_power(bool enable);
bool neo8m_poll_fix_line(const char *line, gps_fix_t *fix);
void neo8m_shutdown(void);

#endif /* NEO8M_H */
