#ifndef HAND_FEEDBACK_H
#define HAND_FEEDBACK_H

#include "my_dynamixel.h"

#define HAND_AXIS_COUNT 9u
#define HAND_FEEDBACK_BYTES 10u
#if DXL_MAX_DEVICES < HAND_AXIS_COUNT || DXL_MAX_DATA < HAND_FEEDBACK_BYTES
#error Insufficient DXL capacity for hand feedback
#endif

typedef struct {
    uint8_t id;
    int16_t rawCurrent;
    int32_t rawVelocity, rawPosition;
    float current_mA, velocity_rpm, position_deg;
} HandAxisFeedback;

typedef struct {
    uint8_t count;
    HandAxisFeedback axis[HAND_AXIS_COUNT];
} HandFeedback;

DXL_Result Hand_ReadFeedback(DXL_Group *group, DXL_ReadMode mode, HandFeedback *frame,
                             DXL_Time time);

#endif
