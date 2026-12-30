#ifndef APP_CAN_H
#define APP_CAN_H

#include "app_can_health.h"
#include "app_report.h"
#include "hand_status.h"
#include "my_canbus.h"

typedef struct {
    HandModel *model;
    CAN_Queue *tx_queue;
    FingerReportControl *reports;
    HandStatus *status;
    AppCanHealth health;
} AppCanContext;

void AppCan_Init(AppCanContext *context, HandModel *model, HandStatus *status,
                 CAN_Queue *tx_queue, FingerReportControl reports[FINGER_NUM]);
/* Also used by service_halted_can() before AppCan_Init() on startup failure. */
CAN_Frame AppCan_BuildStatus(const HandModel *model, const HandStatus *status, bool event);
/* False means that at least one outgoing frame could not be queued. */
bool AppCan_ProcessFrame(AppCanContext *context, const CAN_Frame *frame);
bool AppCan_QueueReports(AppCanContext *context, HandReportType type);

#endif
