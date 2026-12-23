#include "hand_model_08.h"
#include "finger_model_08.h"
#include "finger_config_08hand.h"

#if FINGER_NUM != 3 || THUMB_JOINT_NUM != 3 || INDEX_JOINT_NUM != 3 || MIDDLE_JOINT_NUM != 3
#error The 08 hand has three fingers with three joints each
#endif
#if THUMB_JOINT_NUM + INDEX_JOINT_NUM + MIDDLE_JOINT_NUM != HAND_AXIS_COUNT
#error Hand feedback must match the configured joint count
#endif

/* In DXL group order. Each entry is {motor ID, finger index, joint index}. */
enum { THUMB, INDEX_FINGER, MIDDLE };
static const HandAxis axes[] = {
    {1, THUMB, 0}, {2, THUMB, 1}, {3, THUMB, 2},
    {4, INDEX_FINGER, 0}, {5, INDEX_FINGER, 1}, {6, INDEX_FINGER, 2},
    {7, MIDDLE, 0}, {8, MIDDLE, 1}, {9, MIDDLE, 2}
};
_Static_assert(sizeof axes / sizeof axes[0] == HAND_AXIS_COUNT, "Check hand axis map");

HandModel hand_model_08 = {
    .fingers = {&thumb_sys, &index_sys, &middle_sys},
    .axes = axes
};
