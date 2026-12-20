// can_protocol.h -- message layout shared by node.c and host.c
#pragma once
#include <stdint.h>

/*
 * CAN ID (11 bits) = type * 8 + node
 *   node: 0 = everyone (broadcast), 1..6 = axis boards, 7 = spare
 *   type: what kind of message it is. Lower type = higher bus priority.
 *
 * All multi-byte numbers in the data bytes are little-endian (what the RP2040
 * uses natively), so memcpy() between a variable and the data bytes just works.
 */
#define TYPE_ESTOP   0    // host -> all   (node 0)  no data
#define TYPE_SYNC    1    // host -> all   (node 0)  no data
#define TYPE_STOP    2    // host -> node            no data
#define TYPE_MOVE    3    // host -> node            MOVE_DLC bytes
#define TYPE_ENABLE  4    // host -> node            1 byte: 1 = driver on, 0 = off
#define TYPE_CONFIG  5    // host -> node            CONFIG_DLC bytes
#define TYPE_STATUS  16   // node -> host            STATUS_DLC bytes

#define MAKE_ID(type, node) ((uint32_t)(type) * 8u + (uint32_t)(node))
#define ID_TYPE(id)         ((uint32_t)(id) / 8u)
#define ID_NODE(id)         ((uint32_t)(id) % 8u)

/* MOVE
 *   bytes 0-3  int32   steps: microsteps in the board's current mode, sign = direction
 *   bytes 4-5  uint16  rate: steps per second
 *   byte  6    uint8   flags
 */
#define MOVE_DLC             7
#define MOVE_FLAG_WAIT_SYNC  0x01   // load the move but wait for a SYNC frame to start

/* CONFIG
 *   byte  0    uint8   setting (0 is reserved for "current limit", not implemented yet)
 *   bytes 1-2  uint16  value
 */
#define CONFIG_DLC           3
#define CFG_MICROSTEP        1      // value: 1, 2, 4, 8 or 16 (the divisor)

/* STATUS
 *   bytes 0-3  int32   position, in 1/16-step units (the same units in every microstep mode)
 *   byte  4    uint8   state
 *   byte  5    uint8   flags
 */
#define STATUS_DLC           6
#define STATE_IDLE           0
#define STATE_MOVING         1
#define STATE_FAULT          2      // after an E-stop; cleared by ENABLE = 1
#define STATE_ARMED          3      // move loaded, waiting for SYNC
#define STATUS_FLAG_ENABLED  0x01   // A4988 outputs are on
