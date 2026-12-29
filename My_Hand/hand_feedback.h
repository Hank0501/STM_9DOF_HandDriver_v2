#ifndef HAND_FEEDBACK_H
#define HAND_FEEDBACK_H

#include "hand_types.h"

typedef struct {
    int16_t rawCurrent;
    int32_t rawVelocity, rawPosition;
    float current_mA, velocity_rpm, position_deg;
} HandAxisFeedback;

typedef struct {
    /* DXL group order matches HandModel.axes[]. */
    HandAxisFeedback axis[HAND_AXIS_COUNT];
} HandFeedback;

void Hand_ApplyFeedback(HandModel *model, const HandFeedback *feedback, bool seed);
void Hand_ApplyRecoveredFeedback(HandModel *model, const HandFeedback *feedback, uint32_t sampleUs);

#endif
