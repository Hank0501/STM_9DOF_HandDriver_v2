#ifndef HAND_STATUS_H
#define HAND_STATUS_H

#include <stdint.h>

/* Public diagnostics. Numeric values are part of the CAN protocol.
 * AppCan_EncodeStatus encodes each field independently of enum sizes. */
typedef enum {
    HAND_STATE_RUNNING      = 0,
    HAND_STATE_DEGRADED     = 1,
    HAND_STATE_STOPPING     = 2,
    HAND_STATE_HALTED       = 3,
    HAND_STATE_INITIALIZING = 4
} HandRunState;

typedef enum {
    HAND_ERROR_NONE                = 0x0000,

    HAND_ERROR_SERVO_INIT          = 0x0101,
    HAND_ERROR_SERVO_CONFIG        = 0x0102,
    HAND_ERROR_SERVO_ENABLE        = 0x0103,

    HAND_ERROR_DXL_CONSECUTIVE     = 0x0201,
    HAND_ERROR_DXL_FREQUENT        = 0x0202,
    HAND_ERROR_DXL_STALE           = 0x0203,
    HAND_ERROR_DXL_RECOVERY        = 0x0204,
    HAND_ERROR_SERVO_WRITE         = 0x0205,
    HAND_ERROR_SERVO_READ          = 0x0206,

    HAND_ERROR_SERVO_ALERT         = 0x0301,
    HAND_ERROR_CURRENT_LIMIT       = 0x0302,

    HAND_ERROR_CONTROL_DEADLINE    = 0x0401,
    HAND_ERROR_CONTROL_INVALID     = 0x0402,
    HAND_ERROR_TIMER               = 0x0403,

    HAND_ERROR_CAN_RX              = 0x0501,
    HAND_ERROR_CAN_TX              = 0x0502,
    HAND_ERROR_CAN_BUS_OFF         = 0x0503,
    HAND_ERROR_CAN_START           = 0x0504,

    HAND_ERROR_BUTTON              = 0x0601,
} HandErrorCode;

/* Stable detail values, independent of the DXL library's enum order. */
typedef enum {
    HAND_DETAIL_NONE               = 0,
    HAND_DETAIL_DXL_MORE           = 1,
    HAND_DETAIL_DXL_INVALID_PARAM  = 2,
    HAND_DETAIL_DXL_BUSY           = 3,
    HAND_DETAIL_DXL_TX_START       = 4,
    HAND_DETAIL_DXL_TX_TIMEOUT     = 5,
    HAND_DETAIL_DXL_RX_START       = 6,
    HAND_DETAIL_DXL_RX_TIMEOUT     = 7,
    HAND_DETAIL_DXL_UART           = 8,
    HAND_DETAIL_DXL_DMA            = 9,
    HAND_DETAIL_DXL_DMA_STOP       = 10,
    HAND_DETAIL_DXL_HEADER         = 11,
    HAND_DETAIL_DXL_LENGTH         = 12,
    HAND_DETAIL_DXL_CRC            = 13,
    HAND_DETAIL_DXL_ID             = 14,
    HAND_DETAIL_DXL_DUPLICATE_ID   = 15,
    HAND_DETAIL_DXL_BUFFER_FULL    = 16,
    HAND_DETAIL_DXL_INSTRUCTION    = 17,
    HAND_DETAIL_DXL_DEVICE         = 18,
    HAND_DETAIL_DXL_HW_ALERT       = 19,
    HAND_DETAIL_DXL_DEADLINE       = 20,
    HAND_DETAIL_DXL_RECOVERY       = 21,
    HAND_DETAIL_DXL_UNSUPPORTED    = 22,
    HAND_DETAIL_DXL_LIMIT          = 23,
    HAND_DETAIL_UNKNOWN            = 255,
} HandDetailCode;

/* Bits 0..5 latch hand events. Bit 6 is reserved. Bit 7 mirrors joint warnings. */
enum {
    HAND_WARN_DXL_CRC        = 0x01,
    HAND_WARN_DXL_RX_TIMEOUT = 0x02,
    HAND_WARN_DXL_FRAME      = 0x04,
    HAND_WARN_DXL_RECOVERED  = 0x08,
    HAND_WARN_CAN_TX_DROP    = 0x10,
    HAND_WARN_CAN_INVALID    = 0x20,
    HAND_WARN_FINGER         = 0x80  /* Any active joint has a warning. */
};

/* Bits 0..8 follow the axis map. Confirmations require register readback. */
enum {
    HAND_STOP_TORQUE_OFF_MASK = 0x01FF,
    HAND_STOP_ZERO_ATTEMPTED  = 0x0200,
    HAND_STOP_ZERO_SENT       = 0x0400,
    HAND_STOP_ZERO_CONFIRMED  = 0x0800, /* All Goal Current registers are zero. */
    HAND_STOP_FALLBACK_USED   = 0x1000
};

typedef struct {
    HandRunState state;
    HandDetailCode dxlDetail;
    HandErrorCode errorCode;
    uint16_t warningFlags;
    uint16_t stopFlags;
} HandStatus;

#endif
