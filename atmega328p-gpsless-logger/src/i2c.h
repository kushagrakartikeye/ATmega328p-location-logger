#ifndef I2C_H
#define I2C_H

#include <stdint.h>
#include <stdbool.h>

void i2c_init(uint32_t scl_hz);
bool i2c_write_reg(uint8_t dev_addr, uint8_t reg, uint8_t data);
bool i2c_read_regs(uint8_t dev_addr, uint8_t reg, uint8_t *buf, uint8_t len);

#endif /* I2C_H */
