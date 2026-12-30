#ifndef REPLAY_ADAPTER_H
#define REPLAY_ADAPTER_H

#include "fake_servos.h"
#include "hand_xm430.h"
#include "app_can.h"
#include "hand_control.h"
#include "hand_model_08.h"

static HandControlContext hand_control = {.model = &hand_model_08, .bus = &f.bus};
static DXL_Device motors[HAND_AXIS_COUNT];
static AppCanContext app_can;
static FingerReportControl finger_report[FINGER_NUM];
static CAN_Queue tx_queue;
static float goal_current_list[HAND_AXIS_COUNT];

static bool initialize(HandFeedback *feedback)
{
    DXL_BusConfig cfg = servo_config();
    currentLimit = 1193;
    if (!Hand_Attach(&hand_control, &cfg, motors) || !Hand_Prepare(&hand_control, true))
        return false;
    Hand_ApplyFeedback(&hand_model_08, feedback, true);
    Hand_InitControllers(&hand_model_08);
    hand_control.status.state = HAND_STATE_RUNNING;
    AppCan_Init(&app_can, &hand_model_08, &hand_control.status, &tx_queue, finger_report);
    CAN_Queue_Init(&tx_queue);
    return true;
}

static void send(CAN_Frame frame)
{
    if (!AppCan_ProcessFrame(&app_can, &frame))
        hand_control.status.warningFlags |= HAND_WARN_CAN_TX_DROP;
}

static void report_tick(void) { AppReport_Tick(finger_report); }

static void report(void)
{
    for (int i = 0; i < REPORT_COUNT; ++i)
        if (!AppCan_QueueReports(&app_can, (HandReportType)i))
            hand_control.status.warningFlags |= HAND_WARN_CAN_TX_DROP;
}

static bool pop(CAN_Frame *frame) { return CAN_Queue_Pop(&tx_queue, frame); }

#endif
