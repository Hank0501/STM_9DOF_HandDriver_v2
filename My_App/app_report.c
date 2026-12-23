#include "app_report.h"
#include <stddef.h>

#define REPORT_TICK_MS 0.5f

static ReportControl *select_report(FingerReportControl *finger, HandReportType type)
{
    switch (type) {
    case REPORT_FINGER: return &finger->finger_state;
    case REPORT_JOINT:  return &finger->joint_state;
    case REPORT_SENSOR: return &finger->sensor_pose;
    default: return NULL;
    }
}

void AppReport_Init(FingerReportControl reports[FINGER_NUM])
{
    for (int i = 0; i < FINGER_NUM; ++i)
        reports[i] = (FingerReportControl){0};
}

static void tick_if_enabled(ReportControl *control)
{
    if (control->enabled)
        ++control->tick_count;
}

/* TIM7 interrupt. Keep the original finger-first traversal. */
void AppReport_Tick(FingerReportControl reports[FINGER_NUM])
{
    for (int i = 0; i < FINGER_NUM; ++i) {
        tick_if_enabled(&reports[i].finger_state);
        tick_if_enabled(&reports[i].joint_state);
        tick_if_enabled(&reports[i].sensor_pose);
    }
}

void AppReport_Subscribe(FingerReportControl reports[FINGER_NUM], HandReportType type,
                         uint8_t mask, float frequency_hz)
{
    for (int i = 0; i < FINGER_NUM; ++i) {
        ReportControl *control = select_report(&reports[i], type);
        if (!control)
            return;
        /* Clearing a mask bit preserves the previous count and frequency. */
        control->enabled = (mask & (1u << i)) != 0;
        if (control->enabled) {
            control->tick_count = 0;
            control->frequency_hz = frequency_hz;
        }
    }
}

ReportControl *AppReport_GetDue(FingerReportControl *finger, HandReportType type)
{
    ReportControl *control = select_report(finger, type);
    if (!control || !control->enabled ||
        !(REPORT_TICK_MS * control->tick_count >= 1000.0f / control->frequency_hz))
        return NULL;
    return control;
}
