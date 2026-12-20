// boards/robot_arm_node.h -- Pico SDK board definition for the Rev 1 Robot Arm Joint PCB.
//
// Key differences from a standard Raspberry Pi Pico:
//   - External QSPI flash is a 16 MB W25Q128JVSIQ (instead of 2 MB)
//   - No onboard user LED (GP25 is wired to A4988 MS1; PICO_DEFAULT_LED_PIN is left undefined)
//   - Default I2C bus is i2c1 on GP2 (SDA) / GP3 (SCL) for the coaxial AS5600 magnetic encoder

#ifndef _BOARDS_ROBOT_ARM_NODE_H
#define _BOARDS_ROBOT_ARM_NODE_H

// For board detection
#define ROBOT_ARM_NODE_REV1

// --- UART (unused by default; stdio runs over Micro-USB) ---
#ifndef PICO_DEFAULT_UART
#define PICO_DEFAULT_UART 0
#endif
#ifndef PICO_DEFAULT_UART_TX_PIN
#define PICO_DEFAULT_UART_TX_PIN 0
#endif
#ifndef PICO_DEFAULT_UART_RX_PIN
#define PICO_DEFAULT_UART_RX_PIN 1
#endif

// --- I2C (AS5600 magnetic rotary encoder on GP2/GP3) ---
#ifndef PICO_DEFAULT_I2C
#define PICO_DEFAULT_I2C 1
#endif
#ifndef PICO_DEFAULT_I2C_SDA_PIN
#define PICO_DEFAULT_I2C_SDA_PIN 2
#endif
#ifndef PICO_DEFAULT_I2C_SCL_PIN
#define PICO_DEFAULT_I2C_SCL_PIN 3
#endif

// --- Flash (W25Q128JVSIQ — 16 MB QSPI) ---
#define PICO_BOOT_STAGE2_CHOOSE_W25Q080 1

#ifndef PICO_FLASH_SPI_CLKDIV
#define PICO_FLASH_SPI_CLKDIV 2
#endif

#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (16 * 1024 * 1024)
#endif

// Extra startup margin for custom 12 MHz ABM8-272-T3 crystal
#ifndef PICO_XOSC_STARTUP_DELAY_MULTIPLIER
#define PICO_XOSC_STARTUP_DELAY_MULTIPLIER 64
#endif

// Standard RP2040 B0+ support
#ifndef PICO_RP2040_B0_SUPPORTED
#define PICO_RP2040_B0_SUPPORTED 1
#endif

#endif // _BOARDS_ROBOT_ARM_NODE_H
