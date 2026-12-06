#ifndef IO_FEEDBACK_H
#define IO_FEEDBACK_H

#include <stdint.h>

void io_init(void);
void led_set(uint8_t on);
void buzzer_beep_ms(uint16_t ms);
void signal_boot(void);
void signal_gps_locked(void);
void signal_error(void);

#endif /* IO_FEEDBACK_H */
