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
    HAND_FAULT_TIMER,
    HAND_FAULT_BUTTON
} HandFaultSource;

/* The first fatal error and the last DXL transaction at that instant.
 * Non-DXL faults such as an external stop can have dxlResult == DXL_OK. */
typedef struct {
    HandFaultSource source;
    DXL_Result dxlResult;
    DXL_Diag dxlDiag;
    FingerResult fingerResult;
    uint8_t fingerIndex; /* Zero-based, valid only for fingerResult != FINGER_OK. */

    /* Filled after the torque-off attempt for motors reporting Alert.
     * Bit i confirms a successful Hardware Error Status read for axis i. */
    uint16_t hardwareStatusMask;
    uint8_t hardwareStatus[HAND_AXIS_COUNT];
} HandFaultRecord;

/* Sent describes completion of the group write. A mask requires readback. */
typedef struct {
    bool attempted;
    bool zeroCurrentAttempted;
    DXL_Result zeroCurrentWriteResult;
    bool zeroCurrentSent;
    uint16_t zeroCurrentMask;
    bool fallbackUsed;
    bool torqueOffSent;
    uint16_t torqueOffMask;
} HandStopRecord;

typedef struct {
    uint32_t totalReadErrors, crcErrors, timeoutErrors, frameErrors, recoveryCount;
    uint32_t lastErrorUs, lastValidFeedbackUs, lastOutputUs;
    uint32_t quietSinceUs, lastActivityUs, quietUs, sampleUs, maxSampleUs;
    uint32_t lastRecoverySampleUs, lastRecoveryOutputGapUs;
    float previousPeakMa;
    uint32_t window[HAND_DXL_MAX_WINDOW_ERRORS + 1u];
    uint16_t consecutiveErrors, windowErrors;
    uint8_t oldest;
    bool recoveryPending, quietObserved, previousAllowed;
    DXL_Diag lastErrorDiag;
} HandDxlCommHealth;

void Hand_Fail(HandControlContext *h, HandFaultSource source, DXL_Result result);
void Hand_FailFingerControl(HandControlContext *h, uint8_t fingerIndex, FingerResult result);
bool Hand_CheckAndLatchFaults(HandControlContext *h);
void Hand_MonitorDxlRecovery(HandControlContext *h);
bool Hand_TryRecoverDxlBus(HandControlContext *h, uint32_t end);
bool Hand_OnReadError(HandControlContext *h, DXL_Result rc, uint32_t now);
bool Hand_RecordFeedback(HandControlContext *h, uint32_t now);
bool Hand_ModesAllowed(const HandControlContext *h);
void Hand_StopOnFault(HandControlContext *h, bool (*quiet)(void));

#endif
