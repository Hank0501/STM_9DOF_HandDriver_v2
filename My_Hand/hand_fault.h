#ifndef HAND_FAULT_H
#define HAND_FAULT_H

#include "hand_types.h"
#include "dxl_types.h"
#include "hand_policy.h"

/* Stable debugger summary bits. The button alone does not stop control. */
#define ERR_EXCEPTION_BUTTON_PRESSED 0x01
#define ERR_CAN_TX_QUEUE_FULL 0x02
#define ERR_CAN_RX_QUEUE_FULL 0x04
#define ERR_SERVO_RX_FAIL 0x10
#define ERR_SERVO_SHUTDOWN 0x20
#define ERR_CONTROL_DEADLINE 0x40
#define ERR_CAN_START 0x80

typedef enum {
    HAND_OK, HAND_INIT, HAND_CONFIG, HAND_ENABLE, HAND_SCHEDULE, HAND_READ,
    HAND_COMPUTE, HAND_WRITE, HAND_CAN_RX, HAND_CAN_TX, HAND_CAN_START,
    HAND_CAN_OFF, HAND_TIMER
} HandFault;

enum {
    HAND_ERROR_SERVO_INIT = 0x0101, HAND_ERROR_SERVO_CONFIG = 0x0102,
    HAND_ERROR_SERVO_ENABLE = 0x0103, HAND_ERROR_COMM_CONSECUTIVE = 0x0201,
    HAND_ERROR_COMM_FREQUENT = 0x0202, HAND_ERROR_COMM_STALE = 0x0203,
    HAND_ERROR_COMM_RECOVERY = 0x0204, HAND_ERROR_SERVO_WRITE = 0x0205,
    HAND_ERROR_SERVO_READ = 0x0206, HAND_ERROR_SERVO_ALERT = 0x0301,
    HAND_ERROR_CURRENT_LIMIT = 0x0302, HAND_ERROR_CONTROL_DEADLINE = 0x0401,
    HAND_ERROR_CONTROL_INVALID = 0x0402, HAND_ERROR_TIMER = 0x0403,
    HAND_ERROR_CAN_RX = 0x0501, HAND_ERROR_CAN_TX = 0x0502,
    HAND_ERROR_CAN_BUS_OFF = 0x0503, HAND_ERROR_CAN_START = 0x0504
};

typedef struct {
    uint32_t totalErrors, crcErrors, timeoutErrors, frameErrors, recoveryCount;
    uint32_t lastErrorUs, lastValidFeedbackUs, lastOutputUs;
    uint32_t quietSinceUs, lastActivityUs, quietUs, sampleUs, maxSampleUs;
    uint32_t lastRecoverySampleUs, lastRecoveryOutputGapUs;
    float previousPeakMa;
    uint32_t window[HAND_COMM_MAX_WINDOW_ERRORS + 1u];
    uint16_t consecutiveErrors, windowErrors;
    uint8_t oldest;
    bool pending, quietObserved, previousAllowed;
    DXL_Diag lastErrorDiag;
} HandCommHealth;

void Hand_Fail(HandControlState *h, HandFault fault, DXL_Result result);
bool Hand_CheckFault(HandControlState *h);
void Hand_ObserveRecovery(HandControlState *h);
bool Hand_RecoverFeedback(HandControlState *h, uint32_t end);
bool Hand_OnReadError(HandControlState *h, DXL_Result rc, uint32_t now);
bool Hand_RecordFeedback(HandControlState *h, uint32_t now);
bool Hand_ModesAllowed(const HandControlState *h);
void Hand_StopOnFault(HandControlState *h, uint16_t *summary, bool (*quiet)(void));

#endif
