#ifndef HAND_FEEDBACK_H
#define HAND_FEEDBACK_H

#include "hand_types.h"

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

void Hand_ApplyFeedback(HandModel *model, const HandFeedback *frame, bool seed);
void Hand_ApplyRecoveredFeedback(HandModel *model, const HandFeedback *frame, uint32_t sampleUs);

#endif
