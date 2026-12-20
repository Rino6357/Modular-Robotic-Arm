// as5600.c -- I2C driver for the AS5600 12-bit magnetic rotary encoder.
#include "as5600.h"

#include "hardware/gpio.h"

#define REG_STATUS      0x0B
#define REG_RAW_ANGLE_H 0x0C
#define REG_ANGLE_H     0x0E

#define I2C_TIMEOUT_US  2000u

static bool read_regs(uint8_t start_reg, uint8_t *buf, size_t len)
{
    int written = i2c_write_timeout_us(AS5600_I2C_INST, AS5600_I2C_ADDR,
                                       &start_reg, 1, true, I2C_TIMEOUT_US);
    if (written != 1) {
        return false;
    }

    int read = i2c_read_timeout_us(AS5600_I2C_INST, AS5600_I2C_ADDR,
                                   buf, len, false, I2C_TIMEOUT_US);
    return (read == (int)len);
}

void as5600_init(void)
{
    i2c_init(AS5600_I2C_INST, AS5600_I2C_BAUD);
    gpio_set_function(AS5600_PIN_SDA, GPIO_FUNC_I2C);
    gpio_set_function(AS5600_PIN_SCL, GPIO_FUNC_I2C);
    // PCB already includes 4.7 kOhm external pull-ups; internal pull-ups kept enabled as fallback.
    gpio_pull_up(AS5600_PIN_SDA);
    gpio_pull_up(AS5600_PIN_SCL);
}

bool as5600_read_raw_angle(uint16_t *raw_angle)
{
    if (!raw_angle) {
        return false;
    }
    uint8_t buf[2];
    if (!read_regs(REG_RAW_ANGLE_H, buf, sizeof buf)) {
        return false;
    }
    *raw_angle = (uint16_t)(((uint16_t)(buf[0] & 0x0Fu) << 8) | buf[1]);
    return true;
}

bool as5600_read_angle(uint16_t *angle)
{
    if (!angle) {
        return false;
    }
    uint8_t buf[2];
    if (!read_regs(REG_ANGLE_H, buf, sizeof buf)) {
        return false;
    }
    *angle = (uint16_t)(((uint16_t)(buf[0] & 0x0Fu) << 8) | buf[1]);
    return true;
}

bool as5600_read_status(uint8_t *status)
{
    if (!status) {
        return false;
    }
    return read_regs(REG_STATUS, status, 1);
}
