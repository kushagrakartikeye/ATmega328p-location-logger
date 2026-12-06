#include "logger.h"
#include <avr/eeprom.h>
#include <math.h>

/* Reserve first 4 bytes of 1024-byte EEPROM for write index */
#define EEPROM_IDX_ADDR   ((uint32_t *)0)
#define EEPROM_DATA_BASE  4U
#define EEPROM_TOTAL_BYTES 1024U
#define MAX_ENTRIES       ((EEPROM_TOTAL_BYTES - EEPROM_DATA_BASE) / sizeof(log_entry_t))

static uint16_t write_idx = 0;

void logger_reset_session(void) {
    write_idx = 0;
    eeprom_update_dword(EEPROM_IDX_ADDR, 0U);
}

void logger_append(const kf_state_t *kf, uint32_t t_ms, uint8_t flags) {
    if (write_idx >= MAX_ENTRIES) {
        return; /* Ring buffer full for current session */
    }

    log_entry_t entry;
    entry.t_ms = t_ms;
    entry.x_mm = (int32_t)lroundf(kf->x_m * 1000.0f);
    entry.y_mm = (int32_t)lroundf(kf->y_m * 1000.0f);
    entry.vx_mms = (int16_t)lroundf(kf->vx_mps * 1000.0f);
    entry.vy_mms = (int16_t)lroundf(kf->vy_mps * 1000.0f);
    entry.flags = flags;

    uint16_t addr = (uint16_t)(EEPROM_DATA_BASE + (write_idx * sizeof(log_entry_t)));
    eeprom_update_block(&entry, (void *)(uintptr_t)addr, sizeof(entry));
    write_idx++;
    eeprom_update_dword(EEPROM_IDX_ADDR, (uint32_t)write_idx);
}
