#ifndef HAND_MODEL_H
#define HAND_MODEL_H

#include "hand_types.h"
#include "finger_runtime.h"

typedef struct {
    uint8_t id, finger, joint;
} HandAxis;

struct HandModel {
    FingerSystem *fingers[FINGER_NUM];
    const HandAxis *axes;
    float gravity[3];
};

#endif
