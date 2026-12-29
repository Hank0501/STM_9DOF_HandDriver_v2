#ifndef APP_CAN_H
#define APP_CAN_H

#include "app_report.h"
#include "hand_status.h"
#include "my_canbus.h"

typedef struct {
    HandModel *model;
    CAN_Queue *tx_queue;
    FingerReportControl *reports;
    HandStatus *status;
} AppCanContext;

void AppCan_Init(AppCanContext *context, HandModel *model, HandStatus *status,
                 CAN_Queue *tx_queue, FingerReportControl reports[FINGER_NUM]);
/* False means that at least one outgoing frame could not be queued. */
bool AppCan_ProcessFrame(AppCanContext *context, const CAN_Frame *frame);
bool AppCan_QueueReports(AppCanContext *context, HandReportType type);

#endif
