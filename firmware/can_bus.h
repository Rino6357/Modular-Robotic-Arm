// can_bus.h -- PIO0 can2040 wrapper with ISR-safe RX ring buffer.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "can2040.h"

// Rev 1 PCB schematic (RobotArm.SchDoc): SN65HVD234 RX = GP5, TX = GP10.
#ifndef CAN_PIN_RX
#define CAN_PIN_RX   5
#endif

#ifndef CAN_PIN_TX
#define CAN_PIN_TX   10
#endif

#ifndef CAN_BITRATE
#define CAN_BITRATE  500000u   // 500 kbps
#endif

// Initialize can2040 on PIO0 and enable PIO0_IRQ_0.
void can_bus_init(void);

// Queue a CAN frame for transmission. Returns true if queued, false if TX queue is full.
bool can_bus_send(const struct can2040_msg *msg);

// Pop the oldest received CAN frame from the RX ring buffer.
// Returns true if a frame was written to `out`, false if the buffer is empty.
bool can_bus_pop(struct can2040_msg *out);

// Return cumulative RX buffer overflow count (dropped frames if main loop fell behind).
uint32_t can_bus_rx_drops(void);
