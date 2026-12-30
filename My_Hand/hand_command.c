#include "hand_command.h"
#include "hand_model.h"
#include <string.h>

static void apply_single(FingerSystem *s, const HandCommand *cmd)
{
    switch (cmd->kind) {
    case HAND_SET_MODE:
        Finger_SetModeBuffer(s, cmd->data.mode);
        break;
    case HAND_QUEUE_POINT:
        Finger_QueuePoint(s, cmd->data.point.joint, (TrajectoryPoint){
            .time = cmd->data.point.time, .pos = cmd->data.point.pos, .vel = cmd->data.point.vel});
        break;
    case HAND_CONTACT_POSITION:
    case HAND_CONTACT_ROTATION:
        Finger_SetContact(s, cmd->data.contact.basis, cmd->data.contact.value,
                          cmd->kind == HAND_CONTACT_ROTATION);
        break;
    case HAND_SET_FORCE:
    case HAND_SET_TORQUE:
        Finger_SetWrenchBuffer(s, cmd->data.vector, cmd->kind == HAND_SET_TORQUE);
        break;
    default:
        break;
    }
}

static void apply_group(HandModel *model, const HandCommand *cmd)
{
    for (unsigned i = 0; i < FINGER_NUM; ++i) {
        FingerSystem *s = model->fingers[i];
        bool selected = (cmd->mask & (1u << i)) != 0;
        /* Enable writes all fingers, including a disable for every clear bit. */
        if (cmd->kind == HAND_ENABLE_TRAJECTORY) {
            Finger_EnableTrajectory(s, selected);
            continue;
        }
        if (!selected)
            continue;
        switch (cmd->kind) {
        case HAND_TRIGGER_MODE:
            Finger_ApplyMode(s);
            break;
        case HAND_TRIGGER_WRENCH:
            Finger_ApplyWrench(s);
            break;
        case HAND_STALL_SETTINGS:
            Finger_SetStallThresholds(s, cmd->data.stall.time, cmd->data.stall.error,
                                      cmd->data.stall.velocity, cmd->data.stall.torque);
            break;
        case HAND_CLEAR_WARNING:
            Finger_ClearWarnings(s);
            break;
        default:
            break;
        }
    }
}

void Hand_ApplyCommand(HandModel *model, HandStatus *status, const HandCommand *cmd)
{
    switch (cmd->kind) {
    case HAND_GRAVITY:
        memcpy(model->gravity, cmd->data.vector, sizeof model->gravity);
        return;
    case HAND_TRIGGER_MODE:
    case HAND_ENABLE_TRAJECTORY:
    case HAND_TRIGGER_WRENCH:
    case HAND_STALL_SETTINGS:
    case HAND_CLEAR_WARNING:
        apply_group(model, cmd);
        break;
    default:
        if (cmd->finger < FINGER_NUM)
            apply_single(model->fingers[cmd->finger], cmd);
        break;
    }
    Hand_RefreshFingerWarning(model, status);
}

static uint8_t finger_warning_mask(const FingerSystem *s)
{
    uint8_t mask = 0;
    for (int j = 0; j < s->finger.joint_num; ++j)
        if (s->controller.warning_code[j])
            mask |= 1u << j;
    return mask;
}

void Hand_RefreshFingerWarning(const HandModel *model, HandStatus *status)
{
    if (!status)
        return;
    for (unsigned i = 0; model && i < FINGER_NUM; ++i) {
        if (model->fingers[i] && finger_warning_mask(model->fingers[i])) {
            status->warningFlags |= HAND_WARN_FINGER;
            return;
        }
    }
    status->warningFlags &= (uint16_t)~HAND_WARN_FINGER;
}

HandFingerState Hand_GetFingerState(const HandModel *model, unsigned i)
{
    const FingerSystem *s = model->fingers[i];
    const FingerController *c = &s->controller;
    HandFingerState state = {.mode = c->control_mode, .warningMask = finger_warning_mask(s),
                             .completed = true, .maxStall = Finger_GetMaxStalledLevel(s)};
    for (int j = 0; j < s->finger.joint_num; ++j) {
        if (c->traj_intp[j].traj_progress < 0.9999f)
            state.completed = false;
    }
    return state;
}

unsigned Hand_JointCount(const HandModel *model, unsigned i)
{
    return (unsigned)model->fingers[i]->finger.joint_num;
}

HandJointState Hand_GetJointState(const HandModel *model, unsigned i, unsigned j)
{
    const FingerSystem *s = model->fingers[i];
    const FingerController *c = &s->controller;
    return (HandJointState){c->traj_intp[j].traj_progress, s->finger.cur_q[j],
                            c->stalled_level[j], c->warning_code[j]};
}

void Hand_GetSensorPose(const HandModel *model, unsigned i, float param[6])
{
    transform2Param(&model->fingers[i]->finger.tf_PSens, param);
}
