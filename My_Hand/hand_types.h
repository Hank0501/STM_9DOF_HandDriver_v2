#ifndef HAND_TYPES_H
#define HAND_TYPES_H

#include <stdbool.h>
#include <stdint.h>

/* Shared dimensions and opaque types. No finger, bus or board dependencies. */
#define FINGER_NUM 3
#define HAND_AXIS_COUNT 9u
#define HAND_ALL_AXES ((1u << HAND_AXIS_COUNT) - 1u)

typedef struct HandModel HandModel;
typedef struct HandControlContext HandControlContext;

#endif
