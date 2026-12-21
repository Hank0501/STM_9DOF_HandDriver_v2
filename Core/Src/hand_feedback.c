#include "hand_feedback.h"

DXL_Result Hand_ReadFeedback(DXL_Group *group, DXL_ReadMode mode, HandFeedback *frame,
                             DXL_Time time)
{
    if (!group || group->count != HAND_AXIS_COUNT || !frame)
        return DXL_ERR_INVALID_PARAM;

    uint8_t raw[HAND_AXIS_COUNT * HAND_FEEDBACK_BYTES];
    DXL_Result rc = DXL_SyncReadBlock(group, mode, XM430_ADDR_PRESENT_CURRENT,
                                      HAND_FEEDBACK_BYTES, raw, sizeof raw, time);
    if (rc != DXL_OK)
        return rc;

    /* The hand selects 126..135. No state is published on a partial bus read. */
    for (size_t i = 0; i < group->count; ++i) {
        const uint8_t *p = raw + i * HAND_FEEDBACK_BYTES;
        HandAxisFeedback *a = &frame->axis[i];
        a->id = group->members[i]->info.id;
        a->rawCurrent = DXL_DecodeInt16(p);
        a->rawVelocity = DXL_DecodeInt32(p + 2);
        a->rawPosition = DXL_DecodeInt32(p + 6);
        a->current_mA = XM430_CurrentToMilliAmp(a->rawCurrent);
        a->velocity_rpm = XM430_VelocityToRPM(a->rawVelocity);
        a->position_deg = XM430_PositionToDegree(a->rawPosition);
    }
    frame->count = HAND_AXIS_COUNT;
    return DXL_OK;
}
