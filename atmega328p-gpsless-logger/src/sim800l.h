#ifndef SIM800L_H
#define SIM800L_H

#include <stdbool.h>

typedef struct {
    bool valid;
    double lat_deg;
    double lon_deg;
} gsm_loc_t;

void sim800l_init_basic(void);
void sim800l_request_location(void);
bool sim800l_parse_line(const char *line, gsm_loc_t *loc);

#endif /* SIM800L_H */
