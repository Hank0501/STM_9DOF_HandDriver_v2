#include "app_can.h"
#include "app_can_codec.h"
#include "hand_command.h"
#include "my_can_table.h"

void AppCan_Init(AppCanContext *context, HandModel *model, HandStatus *status,
                 CAN_Queue *tx_queue, FingerReportControl reports[FINGER_NUM])
{
    *context = (AppCanContext){
        .model = model, .status = status, .tx_queue = tx_queue, .reports = reports
    };
    AppReport_Init(reports);
}

CAN_Frame AppCan_BuildStatus(const HandModel *model, const HandStatus *status, bool event)
{
    /* Zero on the wire means RUNNING. Never infer readiness from a missing status. */
    HandStatus report = status ? *status : (HandStatus){.state = HAND_STATE_INITIALIZING};
    report.warningFlags &= (uint16_t)~HAND_WARN_FINGER;
    if (Hand_HasFingerWarning(model))
        report.warningFlags |= HAND_WARN_FINGER;
    return AppCan_EncodeStatus(report, event);
}

static bool enqueue(AppCanContext *context, CAN_Frame frame)
{
    if (CAN_Queue_Push(context->tx_queue, &frame))
        return true;
    /* A single reporting pass can drop multiple frames. */
    if (context->health.txDropCount != UINT32_MAX)
        ++context->health.txDropCount;
    return false;
}

bool AppCan_ProcessFrame(AppCanContext *context, const CAN_Frame *frame)
{
    static const uint8_t minDlc[] = {0,2,1,8,1,8,8,7,7,1,6,5,2,2,2,1};
    if (frame->id > CANID_CLEAR_WARNING)
        return true;
    if (frame->dlc > 8 || frame->dlc < minDlc[frame->id] ||
        (frame->id == CANID_PING_REQ && frame->dlc != 0 && frame->dlc != 8)) {
        if (context->health.invalidFrameCount != UINT32_MAX)
            ++context->health.invalidFrameCount;
        if (context->status)
            context->status->warningFlags |= HAND_WARN_CAN_INVALID;
        return true;
    }
    AppCanMessage message;
    switch (AppCan_Decode(frame, &message)) {
    case CAN_PING:
        return enqueue(context, AppCan_BuildStatus(context->model, context->status, false));
    case CAN_SUBSCRIBE:
        AppReport_Subscribe(context->reports, message.report, message.command.mask,
                            message.frequency_hz);
        break;
    case CAN_COMMAND:
        if (message.command.kind == HAND_CLEAR_WARNING && context->status &&
            (message.command.mask & CAN_CLEAR_HAND_WARNING))
            context->status->warningFlags = 0;
        Hand_ApplyCommand(context->model, &message.command);
        break;
    case CAN_IGNORE:
        break;
    }
    return true;
}

bool AppCan_QueueReports(AppCanContext *context, HandReportType type)
{
    bool ok = true;
    for (uint8_t i = 0; i < FINGER_NUM; ++i) {
        ReportControl *control = AppReport_GetDue(&context->reports[i], type);
        if (!control)
            continue;
        /* Finish the original reporting pass even if a queue push fails. */
        if (type == REPORT_FINGER) {
            HandFingerState finger = Hand_GetFingerState(context->model, i);
            ok &= enqueue(context, AppCan_EncodeFinger(i, finger));
        } else if (type == REPORT_JOINT) {
            unsigned count = Hand_JointCount(context->model, i);
            for (uint8_t j = 0; j < count; ++j)
                ok &= enqueue(context, AppCan_EncodeJoint(i, j, Hand_GetJointState(context->model, i, j)));
        } else {
            float param[6] = {0};
            Hand_GetSensorPose(context->model, i, param);
            ok &= enqueue(context, AppCan_EncodePose(i, param, false));
            ok &= enqueue(context, AppCan_EncodePose(i, param, true));
        }
        control->tick_count = 0;
    }
    return ok;
}
