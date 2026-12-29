#include "hand_feedback.h"
#include "hand_control.h"
#include "hand_model.h"

/* Keep the existing debug arrays in bus order. */
float cur_ang_list[HAND_AXIS_COUNT];
float cur_vel_list[HAND_AXIS_COUNT];
float cur_current_list[HAND_AXIS_COUNT];

static void apply(HandModel *model, const HandFeedback *feedback, bool seed, uint32_t gapUs)
{
    for (unsigned i = 0; i < HAND_AXIS_COUNT; ++i) {
        const HandAxis *axis = &model->axes[i];
        FingerSystem *s = model->fingers[axis->finger];
        int j = axis->joint;
        const HandAxisFeedback *a = &feedback->axis[i];
        cur_ang_list[i] = a->position_deg;
        cur_vel_list[i] = a->velocity_rpm;
        cur_current_list[i] = a->current_mA;
        Finger_UpdateJoint(s, j, a->position_deg, a->current_mA,
                           (gapUs ? gapUs : HAND_PERIOD_US) * 1.0e-6f, seed);
        if (gapUs)
            Finger_ResyncJoint(s, j);
    }
}

void Hand_ApplyFeedback(HandModel *model, const HandFeedback *feedback, bool seed)
{
    apply(model, feedback, seed, 0);
}

void Hand_ApplyRecoveredFeedback(HandModel *model, const HandFeedback *feedback, uint32_t sampleUs)
{
    apply(model, feedback, false, sampleUs);
}
