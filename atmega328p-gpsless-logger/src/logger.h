#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>
#include "kalman.h"

typedef struct __attribute__((packed)) {
    uint32_t t_ms;
    int32_t x_mm;
    int32_t y_mm;
    int16_t vx_mms;
    int16_t vy_mms;
    uint8_t flags; /* bit0: gsm_updated */
} log_entry_t;

void logger_reset_session(void);
void logger_append(const kf_state_t *kf, uint32_t t_ms, uint8_t flags);

#endif /* LOGGER_H */
