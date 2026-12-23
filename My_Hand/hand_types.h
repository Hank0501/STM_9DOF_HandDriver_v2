#ifndef HAND_TYPES_H
#define HAND_TYPES_H

#include <stdbool.h>
#include <stdint.h>

/* Shared dimensions and opaque types. No finger, bus or board dependencies. */
#define FINGER_NUM 3
#define HAND_AXIS_COUNT 9u
#define HAND_ALL_AXES ((1u << HAND_AXIS_COUNT) - 1u)

typedef struct HandModel HandModel;
typedef struct HandControlState HandControlState;

/* Public diagnosis. These values also form the CAN protocol. */
enum {
    HAND_RUNNING = 0, HAND_DEGRADED = 1, HAND_STOPPING = 2,
    HAND_HALTED = 3, HAND_INITIALIZING = 4
};
enum {
    HAND_WARN_DXL_CRC = 0x01, HAND_WARN_DXL_RX_TIMEOUT = 0x02,
    HAND_WARN_DXL_FRAME = 0x04, HAND_WARN_DXL_RECOVERED = 0x08,
    HAND_WARN_CAN_TX_DROP = 0x10, HAND_WARN_CAN_INVALID = 0x20,
    HAND_WARN_BUTTON = 0x40
};
typedef struct {
    uint8_t state, detail;
    uint16_t error, warnings, stopStatus;
} HandStatus;

#endif
