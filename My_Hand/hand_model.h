#ifndef HAND_MODEL_H
#define HAND_MODEL_H

#include "hand_types.h"
#include "finger_runtime.h"

typedef struct {
    uint8_t id;     /* Motor ID on the DYNAMIXEL bus. */
    uint8_t finger; /* Zero-based index into HandModel.fingers[]. */
    uint8_t joint;  /* Joint index within this finger, starting at 0 nearest the palm. */
} HandAxis;

struct HandModel {
    FingerSystem *fingers[FINGER_NUM];
    const HandAxis *axes;
    float gravity[3];
};

#endif
