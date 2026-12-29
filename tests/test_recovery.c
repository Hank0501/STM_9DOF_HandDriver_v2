/* Drive real group transactions and simulate line activity
 * independently of UART DMA completion. No board or motors required. */
#include "fake_servos.h"
#include "hand_model_08.h"
#include "hand_xm430.h"
#include "app_can.h"
#include "app_can_codec.h"
#include "my_can_table.h"
#include <math.h>

static HandControlContext hand;
static DXL_Device devices[HAND_AXIS_COUNT];
static float goals[HAND_AXIS_COUNT];
static unsigned computes, samples;
static bool wireBusy;
static float extraCurrent;

static bool sample(void)
{
    ++samples;
    return !wireBusy;
}

static void check_current(const uint8_t *tx, uint16_t size)
{
    if (size != 41 || !readDone || tx[8] != XM430_ADDR_GOAL_CURRENT)
        f.orderingFault = true;
    readDone = false;
}

static void compute(HandControlContext *h, const HandFeedback *feedback, float *out)
{
    ++computes;
    Hand_Compute(h, feedback, out);
    out[8] = extraCurrent;
}

static HandStepResult cycle(void)
{
    f.now = hand.timing.scheduledUs + HAND_PERIOD_US;
    Hand_Tick(&hand, f.now);
    return Hand_Step(&hand, goals, compute);
}

static bool start(bool fast)
{
    DXL_BusConfig cfg = servo_config();
    hand = (HandControlContext){.bus = &f.bus, .model = &hand_model_08, .sampleQuiet = sample};
    memset(torque, 0, sizeof torque);
    wireBusy = corrupt = noReply = badHeader = false;
    alert = corruptAxis = 0;
    writes = computes = samples = 0;
    if (!Hand_Attach(&hand, &cfg, devices) || !Hand_Prepare(&hand, fast) ||
        !Hand_Enable(&hand) || !Hand_ReadInitialFeedback(&hand))
        return false;
    Hand_ApplyFeedback(hand.model, &hand.feedback, true);
    Hand_InitControllers(hand.model);
    hand.timing.scheduledUs = UINT32_MAX - 4300u;
    return cycle() == HAND_STEP_OK && !f.orderingFault;
}

int main(void)
{
#ifdef TEST_HOLD_LIMIT
    /* Only the simulated devices need a higher raw Current Limit so the
     * test can distinguish the skip threshold from the motor limit. */
    currentLimit = 300;
    CHECK(start(true));
    extraCurrent = -500.0f;
    CHECK(cycle() == HAND_STEP_OK && hand.comm.previousPeakMa == 500.0f);
    CHECK(hand.comm.previousAllowed);
    hand.model->fingers[0]->controller.control_mode = FINGER_POS_CTRL;
    hand.model->fingers[1]->controller.control_mode = FINGER_FORCE_CTRL;
    corrupt = true;
    CHECK(cycle() == HAND_STEP_SKIPPED && hand.comm.pending && writes == 2);
    hand.model->fingers[0]->controller.control_mode = FINGER_IDLE;
    hand.model->fingers[1]->controller.control_mode = FINGER_IDLE;
    corrupt = false;
    extraCurrent = 501.0f;
    CHECK(cycle() == HAND_STEP_OK && hand.comm.recoveryCount == 1);
    CHECK(hand.comm.previousPeakMa == 501.0f && !hand.comm.previousAllowed);
    corrupt = true;
    CHECK(cycle() == HAND_STEP_FATAL && hand.status.errorCode == HAND_ERROR_SERVO_READ);
    CHECK(writes == 3 && computes == 3 && !hand.comm.pending && !f.orderingFault);

    extraCurrent = 0;
    CHECK(start(true));
    noReply = true;
    CHECK(cycle() == HAND_STEP_FATAL && hand.readDiag.result == DXL_ERR_RX_TIMEOUT);
    CHECK(hand.status.errorCode == HAND_ERROR_SERVO_READ && writes == 1 && !hand.comm.pending);
    return 0;
#else
    CHECK(start(true));
    uint32_t firstFeedbackUs = hand.comm.lastValidFeedbackUs;
    corrupt = true;
    CHECK(cycle() == HAND_STEP_SKIPPED && hand.status.state == HAND_STATE_DEGRADED);
    CHECK(writes == 1 && computes == 1 && samples && hand.comm.pending);
    CHECK(hand.comm.lastErrorDiag.result == DXL_ERR_CRC && hand.comm.lastErrorDiag.rxBytes == 134);
    CHECK(hand.comm.consecutiveErrors == 1 && hand.comm.windowErrors == 1);
    CHECK(f.bus.recoveryRequired && hand.fault.source == HAND_FAULT_NONE && !hand.timing.writeUs);
    /* A late byte observed in the unused period restarts the guard. */
    f.now += 400;
    wireBusy = true;
    Hand_ObserveRecovery(&hand);
    CHECK(!hand.comm.quietObserved && !hand.comm.quietUs);
    wireBusy = false;
    Hand_ObserveRecovery(&hand);
    CHECK(hand.comm.quietObserved);
    corrupt = false;
    FingerSystem *s = hand.model->fingers[0];
    s->finger.prev_q[0] -= 0.001f;
    s->controller.est_z3[0] = 5.0f;
    CHECK(cycle() == HAND_STEP_OK && !f.bus.recoveryRequired);
    uint32_t dt = hand.comm.lastValidFeedbackUs - firstFeedbackUs;
    CHECK(dt > 3400 && dt < 3420 && hand.comm.sampleUs == dt && hand.comm.maxSampleUs == dt);
    CHECK(hand.comm.lastRecoverySampleUs == dt && hand.comm.lastRecoveryOutputGapUs == dt);
    CHECK(fabsf(s->finger.cur_q_dot_raw[0] - 0.001f / (dt * 1e-6f)) < 0.001f);
    CHECK(s->controller.est_z3[0] == 0.0f);
    CHECK(hand.comm.recoveryCount == 1 && !hand.comm.consecutiveErrors && hand.comm.windowErrors == 1);
    CHECK(hand.status.state == HAND_STATE_RUNNING && writes == 2 && computes == 2 && !f.orderingFault);
    CHECK(hand.status.warningFlags == (HAND_WARN_DXL_CRC | HAND_WARN_DXL_RECOVERED));

    AppCanContext app = {.model = hand.model, .status = &hand.status};
    CAN_Frame clear = {CANID_CLEAR_WARNING, 1, {CAN_CLEAR_HAND_WARNING}};
    CHECK(AppCan_ProcessFrame(&app, &clear) && !hand.status.warningFlags);
    CHECK(hand.comm.windowErrors == 1 && hand.comm.totalErrors == 1);
    for (int i = 2; i <= 5; ++i) {
        corrupt = true;
        HandStepResult step = cycle();
        if (i == 5) {
            CHECK(step == HAND_STEP_FATAL && hand.status.errorCode == HAND_ERROR_COMM_FREQUENT);
            break;
        }
        CHECK(step == HAND_STEP_SKIPPED);
        corrupt = false;
        CHECK(cycle() == HAND_STEP_OK);
    }
    CHECK(hand.comm.totalErrors == 5 && hand.comm.windowErrors == 5 && hand.comm.crcErrors == 5);
    CHECK(hand.status.dxlDetail == HAND_DETAIL_DXL_CRC && hand.fault.dxlDiag.result == DXL_ERR_CRC);

    CHECK(start(false));
    corruptAxis = 3;
    CHECK(cycle() == HAND_STEP_SKIPPED && hand.readDiag.receivedMask == 3);
    CHECK(AppCan_ProcessFrame(&app, &clear) && hand.comm.consecutiveErrors == 1);
    CHECK(cycle() == HAND_STEP_FATAL && hand.status.errorCode == HAND_ERROR_COMM_CONSECUTIVE);
    CHECK(writes == 1 && computes == 1 && !f.orderingFault);

    CHECK(start(true));
    noReply = true;
    CHECK(cycle() == HAND_STEP_SKIPPED && hand.comm.timeoutErrors == 1);
    noReply = false;
    CHECK(cycle() == HAND_STEP_OK && hand.comm.recoveryCount == 1);
    /* A success just before the boundary keeps the event, exactly at it expires. */
    uint32_t boundary = hand.comm.lastErrorUs + HAND_COMM_WINDOW_MS * 1000u;
    CHECK(Hand_RecordFeedback(&hand, boundary - 1) && hand.comm.windowErrors == 1);
    CHECK(Hand_RecordFeedback(&hand, boundary) && hand.comm.windowErrors == 0);
    hand.timing.scheduledUs = hand.comm.lastOutputUs = boundary;
    corrupt = true;
    CHECK(cycle() == HAND_STEP_SKIPPED && hand.comm.windowErrors == 1);
    CHECK(hand.comm.totalErrors == 2);

    CHECK(start(true));
    corrupt = true;
    CHECK(cycle() == HAND_STEP_SKIPPED);
    wireBusy = true;
    CHECK(cycle() == HAND_STEP_FATAL && hand.status.errorCode == HAND_ERROR_COMM_RECOVERY);
    CHECK(computes == 1 && writes == 1 && f.bus.recoveryRequired);

    CHECK(start(true));
    corrupt = true;
    CHECK(cycle() == HAND_STEP_SKIPPED);
    f.now = hand.comm.lastValidFeedbackUs + HAND_COMM_MAX_STALE_US;
    Hand_ObserveRecovery(&hand);
    CHECK(hand.status.errorCode == HAND_ERROR_COMM_STALE && hand.status.dxlDetail == HAND_DETAIL_DXL_CRC);

    CHECK(start(true));
    corrupt = true;
    f.stopDelay = 2000;
    CHECK(cycle() == HAND_STEP_FATAL && hand.readDiag.rxStopResult == DXL_ERR_DMA_STOP);
    CHECK(hand.readDiag.result == DXL_ERR_CRC && !hand.comm.pending);
    CHECK(start(true));
    badHeader = true;
    CHECK(cycle() == HAND_STEP_FATAL && hand.comm.frameErrors == 1 && writes == 1);
    CHECK(start(true));
    alert = 6;
    CHECK(cycle() == HAND_STEP_FATAL && hand.status.errorCode == HAND_ERROR_SERVO_ALERT);
    CHECK(start(true));
    hand.model->fingers[1]->controller.control_mode = FINGER_FORCE_CTRL;
    corrupt = true;
    CHECK(cycle() == HAND_STEP_FATAL && hand.status.errorCode == HAND_ERROR_SERVO_READ);
    CHECK(start(true));
    extraCurrent = 4.0f;
    CHECK(cycle() == HAND_STEP_OK && hand.comm.previousAllowed);
    corrupt = true;
    CHECK(cycle() == HAND_STEP_SKIPPED && hand.comm.previousPeakMa == 4.0f);
    corrupt = false;
    CHECK(cycle() == HAND_STEP_OK && hand.comm.recoveryCount == 1);
    extraCurrent = -10.0f;
    CHECK(cycle() == HAND_STEP_OK && hand.comm.previousPeakMa == 10.0f);
    CHECK(!hand.comm.previousAllowed);
    corrupt = true;
    CHECK(cycle() == HAND_STEP_FATAL && !hand.comm.pending);
    extraCurrent = 0;
    CHECK(start(true));
    corrupt = true;
    CHECK(cycle() == HAND_STEP_SKIPPED);
    DXL_OnUartError(&f.bus, 8u);
    CHECK(cycle() == HAND_STEP_FATAL && hand.fault.dxlResult == DXL_ERR_UART && writes == 1);

    CHECK(start(true));
    hand.model->fingers[1]->controller.control_mode = 99;
    CHECK(cycle() == HAND_STEP_FATAL && writes == 1 && hand.fault.source == HAND_FAULT_COMPUTE);
    CHECK(hand.fault.fingerIndex == 1 && hand.fault.fingerResult == FINGER_INVALID_MODE);
    CHECK(hand.fault.dxlResult == DXL_OK && hand.status.dxlDetail == HAND_DETAIL_NONE);
    CHECK(hand.status.errorCode == HAND_ERROR_CONTROL_INVALID && hand.status.state == HAND_STATE_STOPPING);
    CAN_Frame event = AppCan_EncodeStatus(hand.status, true);
    CHECK(event.data[1] == 2 && event.data[2] == 4 && event.data[5] == 2);
    Hand_Fail(&hand, HAND_FAULT_READ, DXL_ERR_CRC);
    Hand_FailFingerControl(&hand, 0, FINGER_PROJECTION_FAILED);
    CHECK(hand.fault.source == HAND_FAULT_COMPUTE && hand.fault.dxlResult == DXL_OK);
    CHECK(hand.fault.fingerIndex == 1 && hand.fault.fingerResult == FINGER_INVALID_MODE);

    CHECK(start(true));
    hand.model->fingers[2]->controller.control_mode = FINGER_FORCE_CTRL;
    hand.model->fingers[2]->finger.sensors.contact_f_num = 0;
    CHECK(cycle() == HAND_STEP_FATAL && writes == 1 && hand.fault.source == HAND_FAULT_COMPUTE);
    CHECK(hand.fault.fingerIndex == 2 && hand.fault.fingerResult == FINGER_PROJECTION_FAILED);
    CHECK(hand.fault.dxlResult == DXL_OK && hand.status.errorCode == HAND_ERROR_CONTROL_INVALID);
    return 0;
#endif
}
