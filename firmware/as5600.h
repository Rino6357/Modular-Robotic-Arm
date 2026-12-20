// as5600.h -- I2C driver for the coaxial AS5600 12-bit magnetic rotary encoder.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "hardware/i2c.h"

// Rev 1 PCB schematic (RobotArm.SchDoc): SDA = GP2, SCL = GP3 -> RP2040 i2c1.
#ifndef AS5600_I2C_INST
#define AS5600_I2C_INST   i2c1
#endif

#ifndef AS5600_PIN_SDA
#define AS5600_PIN_SDA    2
#endif

#ifndef AS5600_PIN_SCL
#define AS5600_PIN_SCL    3
#endif

#ifndef AS5600_I2C_BAUD
#define AS5600_I2C_BAUD   400000u   // 400 kHz Fast Mode (4.7k external pull-ups on PCB)
#endif

#define AS5600_I2C_ADDR         0x36
#define AS5600_STATUS_MD        0x20  // Magnet detected
#define AS5600_STATUS_ML        0x10  // AGC max gain overflow (magnet too weak)
#define AS5600_STATUS_MH        0x08  // AGC min gain overflow (magnet too strong)

// Initialize i2c1 on GP2/GP3 for the AS5600 encoder.
void as5600_init(void);

// Read 12-bit raw angle (0..4095). Returns true on I2C ACK.
bool as5600_read_raw_angle(uint16_t *raw_angle);

// Read 12-bit filtered/scaled angle (0..4095). Returns true on I2C ACK.
bool as5600_read_angle(uint16_t *angle);

// Read AS5600 STATUS register (check AS5600_STATUS_MD / ML / MH).
bool as5600_read_status(uint8_t *status);

// Convert 12-bit raw angle (0..4095) to degrees [0.0, 360.0).
static inline float as5600_raw_to_deg(uint16_t raw_angle) {
    return (float)(raw_angle & 0x0FFFu) * (360.0f / 4096.0f);
}
