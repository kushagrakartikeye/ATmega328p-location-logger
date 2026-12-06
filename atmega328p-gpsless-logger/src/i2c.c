#include "i2c.h"
#include "config.h"
#include <avr/io.h>

#define I2C_TIMEOUT_LOOPS 40000UL

static bool i2c_wait_twint(void) {
    uint32_t t = 0;
    while (!(TWCR & (1U << TWINT))) {
        if (++t > I2C_TIMEOUT_LOOPS) {
            return false;
        }
    }
    return true;
}

static bool i2c_start(uint8_t sla_rw) {
    TWCR = (1U << TWINT) | (1U << TWSTA) | (1U << TWEN);
    if (!i2c_wait_twint()) {
        return false;
    }
    uint8_t status = TWSR & 0xF8U;
    if (status != 0x08U && status != 0x10U) {
        return false;
    }
    TWDR = sla_rw;
    TWCR = (1U << TWINT) | (1U << TWEN);
    if (!i2c_wait_twint()) {
        return false;
    }
    status = TWSR & 0xF8U;
    return (status == 0x18U || status == 0x40U);
}

static void i2c_stop(void) {
    TWCR = (1U << TWINT) | (1U << TWSTO) | (1U << TWEN);
}

void i2c_init(uint32_t scl_hz) {
    TWSR = 0x00; /* Prescaler = 1 */
    uint32_t twbr = ((F_CPU / scl_hz) - 16UL) / 2UL;
    if (twbr < 10UL) {
        twbr = 10UL;
    }
    TWBR = (uint8_t)(twbr & 0xFFU);
    TWCR = (1U << TWEN);
}

bool i2c_write_reg(uint8_t dev_addr, uint8_t reg, uint8_t data) {
    if (!i2c_start((uint8_t)(dev_addr << 1) | 0x00U)) {
        i2c_stop();
        return false;
    }
    TWDR = reg;
    TWCR = (1U << TWINT) | (1U << TWEN);
    if (!i2c_wait_twint() || ((TWSR & 0xF8U) != 0x28U)) {
        i2c_stop();
        return false;
    }
    TWDR = data;
    TWCR = (1U << TWINT) | (1U << TWEN);
    if (!i2c_wait_twint() || ((TWSR & 0xF8U) != 0x28U)) {
        i2c_stop();
        return false;
    }
    i2c_stop();
    return true;
}

bool i2c_read_regs(uint8_t dev_addr, uint8_t reg, uint8_t *buf, uint8_t len) {
    if (len == 0) {
        return false;
    }
    if (!i2c_start((uint8_t)(dev_addr << 1) | 0x00U)) {
        i2c_stop();
        return false;
    }
    TWDR = reg;
    TWCR = (1U << TWINT) | (1U << TWEN);
    if (!i2c_wait_twint() || ((TWSR & 0xF8U) != 0x28U)) {
        i2c_stop();
        return false;
    }

    if (!i2c_start((uint8_t)(dev_addr << 1) | 0x01U)) {
        i2c_stop();
        return false;
    }

    for (uint8_t i = 0; i < len; i++) {
        if (i < (len - 1U)) {
            TWCR = (1U << TWINT) | (1U << TWEN) | (1U << TWEA);
            if (!i2c_wait_twint() || ((TWSR & 0xF8U) != 0x50U)) {
                i2c_stop();
                return false;
            }
        } else {
            TWCR = (1U << TWINT) | (1U << TWEN);
            if (!i2c_wait_twint() || ((TWSR & 0xF8U) != 0x58U)) {
                i2c_stop();
                return false;
            }
        }
        buf[i] = TWDR;
    }

    i2c_stop();
    return true;
}
