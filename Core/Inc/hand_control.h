#ifndef HAND_CONTROL_H
#define HAND_CONTROL_H

#include "hand_feedback.h"
#include "my_finger.h"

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

typedef enum {
    HAND_OK, HAND_INIT, HAND_CONFIG, HAND_ENABLE, HAND_SCHEDULE, HAND_READ,
    HAND_COMPUTE, HAND_WRITE, HAND_CAN_RX, HAND_CAN_TX, HAND_CAN_START
} HandFault;

typedef struct {
    DXL_Bus *bus;
    DXL_Group group;
    DXL_ReadMode readMode;
    HandFeedback frame;
    uint8_t hardwareStatus[HAND_AXIS_COUNT];
    DXL_Diag readDiag, writeDiag, faultDiag;
    volatile HandFault irqFault;
    HandFault fault;
    DXL_Result result;
    uint8_t startupId;
    uint16_t torqueOnMask, torqueOffMask, hardwareStatusMask;
    bool stopAttempted, stopSent;
    volatile uint32_t sequence, scheduledUs;
    uint32_t consumed, missed, completed;
    uint32_t latenessUs, readUs, computeUs, writeUs, elapsedUs, maxElapsedUs;
} HandControl;

typedef void (*HandCompute)(const HandFeedback *frame, float *goals);

void Hand_Fail(HandControl *h, HandFault fault, DXL_Result result);
bool Hand_CheckFault(HandControl *h);
bool Hand_Prepare(HandControl *h, bool tryFast);
bool Hand_Enable(HandControl *h);
bool Hand_FirstFrame(HandControl *h);
void Hand_UpdateJoint(volatile Finger *finger, int joint, const HandAxisFeedback *axis, bool seed);
void Hand_Tick(HandControl *h, uint32_t now);
bool Hand_Step(HandControl *h, float *goals, HandCompute compute);
void Hand_StopTorque(HandControl *h, bool (*quiet)(void));

#endif
