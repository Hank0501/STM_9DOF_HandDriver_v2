#ifndef HAND_FAULT_H
#define HAND_FAULT_H

#include "hand_types.h"
#include "dxl_types.h"
#include "hand_policy.h"
#include "finger_runtime.h"

typedef enum {
    HAND_FAULT_NONE = 0,
    HAND_FAULT_INIT,
    HAND_FAULT_CONFIG,
    HAND_FAULT_ENABLE,
    HAND_FAULT_SCHEDULE,
    HAND_FAULT_READ,
    HAND_FAULT_COMPUTE,
    HAND_FAULT_WRITE,
    HAND_FAULT_CAN_RX,
    HAND_FAULT_CAN_TX,
    HAND_FAULT_CAN_START,
    HAND_FAULT_CAN_BUS_OFF,
    HAND_FAULT_TIMER
} HandFaultSource;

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

void Hand_Fail(HandControlState *h, HandFaultSource source, DXL_Result result);
void Hand_FailFingerControl(HandControlState *h, uint8_t fingerIndex, FingerResult result);
bool Hand_PollFaults(HandControlState *h);
void Hand_ObserveRecovery(HandControlState *h);
bool Hand_RecoverFeedback(HandControlState *h, uint32_t end);
bool Hand_OnReadError(HandControlState *h, DXL_Result rc, uint32_t now);
bool Hand_RecordFeedback(HandControlState *h, uint32_t now);
bool Hand_ModesAllowed(const HandControlState *h);
void Hand_StopOnFault(HandControlState *h, bool (*quiet)(void));

#endif
