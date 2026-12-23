#ifndef APP_REPORT_H
#define APP_REPORT_H

#include "hand_types.h"

/* The foreground visits these in transmission order. */
typedef enum { REPORT_FINGER, REPORT_JOINT, REPORT_SENSOR, REPORT_COUNT } HandReportType;

typedef struct {
    volatile bool enabled;
    float frequency_hz;
    volatile int tick_count;
} ReportControl;

typedef struct {
    ReportControl finger_state;
    ReportControl joint_state;
    ReportControl sensor_pose;
} FingerReportControl;

void AppReport_Init(FingerReportControl reports[FINGER_NUM]);
void AppReport_Tick(FingerReportControl reports[FINGER_NUM]);
void AppReport_Subscribe(FingerReportControl reports[FINGER_NUM], HandReportType type,
                         uint8_t mask, float frequency_hz);
/* Returns NULL until due. Clear tick_count after attempting all frames for this finger. */
ReportControl *AppReport_GetDue(FingerReportControl *finger, HandReportType type);

#endif
