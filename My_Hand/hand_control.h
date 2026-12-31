#ifndef HAND_CONTROL_H
#define HAND_CONTROL_H

#include "hand_types.h"
#include "hand_status.h"
#include "hand_feedback.h"
#include "hand_fault.h"
#include "my_dynamixel.h"
#include "finger_control.h"

/* Initial budgets in microseconds. Validate with measured worst-case times on the board. */
#define HAND_PERIOD_US       1700u
#define HAND_COMPUTE_US       600u
#define HAND_WRITE_US         180u
#define HAND_GUARD_US          70u
#define HAND_READ_US (HAND_PERIOD_US - HAND_COMPUTE_US - HAND_WRITE_US - HAND_GUARD_US)
#define HAND_IO_TIMEOUT_MS     10u
#define HAND_BOOT_TIMEOUT_US 250000u

#if HAND_COMPUTE_US + HAND_WRITE_US + HAND_GUARD_US >= HAND_PERIOD_US
#error Invalid hand control time budgets
#endif
#if HAND_DXL_QUIET_US >= HAND_PERIOD_US
#error Recovery must fit in a control period
#endif

typedef struct {
    /* Published by TIM6. The foreground owns the remaining fields. */
    volatile uint32_t sequence, scheduledUs;
    uint32_t consumed, missed, completed;
    uint32_t latenessUs, readUs, computeUs, writeUs, elapsedUs, maxElapsedUs;
} HandTiming;

struct HandControlContext {
    HandModel *model;
    DXL_Bus *bus;
    DXL_Group group;
    DXL_ReadMode readMode;
    bool (*sampleQuiet)(void);
    bool (*buttonPressed)(void);

    uint8_t startupMotorId; /* Nonzero during an individual startup transaction. */
    uint16_t torqueOnMask;
    bool controlReady;

    HandTiming timing;
    HandFeedback feedback;
    DXL_Diag readDiag, writeDiag;
    HandDxlCommHealth dxlComm;

    volatile HandFaultSource pendingIrqFault;
    HandFaultRecord fault;
    HandStopRecord stop;
    HandStatus status; /* Public diagnostics shared with the CAN layer. */
};

static inline bool Hand_IsControlDue(const HandControlContext *h)
{
    return h->timing.sequence != h->timing.consumed;
}

typedef enum { HAND_STEP_IDLE, HAND_STEP_OK, HAND_STEP_SKIPPED, HAND_STEP_FATAL } HandStepResult;
typedef void (*HandCompute)(HandControlContext *h, const HandFeedback *feedback, float *goals);

void Hand_InitControllers(HandModel *model);
void Hand_Tick(HandControlContext *h, uint32_t now);
HandStepResult Hand_Step(HandControlContext *h, float *goals, HandCompute compute);
void Hand_Compute(HandControlContext *h, const HandFeedback *feedback, float *goals);

/* Joint torque in N-mm to actuator current in mA, including position compensation. */
void Hand_ComputeGoalCurrent(const Finger *finger, FingerController *controller);

#endif
