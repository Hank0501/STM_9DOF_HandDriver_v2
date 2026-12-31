#include "fake_servos.h"
#include "hand_control.h"
#include "hand_xm430.h"
#include "finger_runtime.h"
#include <math.h>
#include <string.h>

static HandControlContext hand;
static DXL_Device axes[9];
static FingerSystem test_finger = {
    .finger = {.joint_num = 3, .homing_offset = {10.0f}, .vel_filter_alpha = {0.85f}}
};
static float goals[9];
static unsigned computes, quietCalls, slowCompute;
static bool busyWire, interruptCompute, badGoal, canFault;

static bool pressed_during_compute(void) { return computes != 0; }

static void check_current(const uint8_t *tx, uint16_t size)
{
    if (!computes || readDone || size != 41 || dxl_u16(tx + 13) != 0xfffe)
        f.orderingFault = true;
}

static bool quiet(void)
{
    ++quietCalls;
    return !busyWire;
}

static void compute(HandControlContext *h, const HandFeedback *feedback, float *output)
{
    if (!readDone || f.rx.State)
        f.orderingFault = true;
    /* Each simulated servo reports its ID as the raw current. */
    for (size_t i = 0; i < HAND_AXIS_COUNT; ++i) {
        const uint8_t id = h->group.members[i]->info.id;
        if (feedback->axis[i].rawCurrent != id)
            f.orderingFault = true;
    }
    readDone = false;
    ++computes;
    output[0] = badGoal ? NAN : -5.38f;
    f.now += slowCompute;
    if (interruptCompute)
        Hand_Tick(&hand, hand.timing.scheduledUs + HAND_PERIOD_US);
    if (canFault)
        hand.pendingIrqFault = HAND_FAULT_CAN_RX;
}

static bool setup(void)
{
    fake_init();
    hand = (HandControlContext){.bus = &f.bus};
    f.step = 8;
    f.respond = respond;
    computes = writes = stops = quietCalls = slowCompute = settingWrites = 0;
    corrupt = busyWire = interruptCompute = badGoal = canFault = readDone = false;
    stoppingHand = false;
    memset(goalRaw, 0, sizeof goalRaw);
    ignoreZero = ignoreGroupZero = failGoalRead = 0;
    zeroWrites = zeroRetries = 0;
    drive = rejectEnable = alert = missing = badModel = 0;
    oldFirmware = 8;
    fastReads = standardReads = 0;
    DXL_Device *members[9];
    for (int i = 0; i < 9; ++i) {
        torque[i + 1] = mode[i + 1] = delay[i + 1] = 0;
        members[i] = &axes[i];
        if (DXL_DeviceInit(members[i], &f.bus, i + 1) != DXL_OK)
            return false;
    }
    return DXL_GroupInit(&hand.group, members, DXL_ARRAY_SIZE(members)) == DXL_OK;
}

static bool stop(HandErrorCode expected)
{
    stoppingHand = true;
    Hand_StopOnFault(&hand, quiet);
    return hand.status.state == HAND_STATE_HALTED && hand.status.errorCode == expected;
}

static bool cycle(unsigned periods)
{
    f.now = hand.timing.scheduledUs + HAND_PERIOD_US * periods;
    Hand_Tick(&hand, f.now);
    return Hand_Step(&hand, goals, compute) == HAND_STEP_OK;
}

int main(void)
{
    CHECK(setup());
    mode[3] = 3;
    delay[5] = 250;
    CHECK(Hand_Prepare(&hand, true) && settingWrites == 2 && hand.readMode == DXL_SYNC_READ);
    CHECK(Hand_Enable(&hand) && hand.torqueOnMask == 0x1ff);
    CHECK(Hand_ReadInitialFeedback(&hand) && !f.orderingFault);
    readDone = false;
    hand.timing.scheduledUs = UINT32_MAX - 750;
    hand.timing.sequence = hand.timing.consumed = UINT32_MAX;
    CHECK(cycle(1) && hand.timing.completed == 1 && computes == 1 && writes == 1);
    CHECK(hand.readDiag.receivedMask == 511 && hand.writeDiag.txBytes == 41);
    CHECK(Hand_Step(&hand, goals, compute) == HAND_STEP_IDLE && writes == 1 && hand.fault.source == HAND_FAULT_NONE);
    corrupt = true;
    CHECK(!cycle(1) && hand.fault.source == HAND_FAULT_READ && hand.fault.dxlResult == DXL_ERR_CRC);
    CHECK(hand.fault.dxlDiag.receivedMask == 255 && computes == 1 && writes == 1);
    CHECK(stop(HAND_ERROR_SERVO_READ));
    CHECK(quietCalls == 1 && hand.stop.zeroCurrentSent && hand.stop.zeroCurrentMask == 511);
    CHECK(hand.status.errorCode == HAND_ERROR_SERVO_READ && hand.status.dxlDetail == HAND_DETAIL_DXL_CRC);
    CHECK(hand.status.stopFlags == 0x0e00 && !hand.stop.torqueOffMask && !goalRaw[1] && torque[1]);
    Hand_Fail(&hand, HAND_FAULT_CAN_TX, DXL_OK);
    Hand_FailFingerControl(&hand, 2, FINGER_INVALID_MODE);
    CHECK(hand.fault.fingerResult == FINGER_OK);
    CHECK(hand.fault.source == HAND_FAULT_READ && hand.fault.dxlResult == DXL_ERR_CRC);
    CHECK(hand.fault.dxlDiag.result == DXL_ERR_CRC && !f.orderingFault);
    CHECK(stop(HAND_ERROR_SERVO_READ));
    CHECK(!cycle(1) && !stops && zeroWrites == 1 && computes == 1 && !Hand_Enable(&hand));

    CHECK(setup() && Hand_Prepare(&hand, false));
    rejectEnable = 4;
    CHECK(!Hand_Enable(&hand) && hand.torqueOnMask == 7 && hand.fault.source == HAND_FAULT_ENABLE);
    CHECK(hand.startupMotorId == 4 && !Hand_Enable(&hand) && hand.startupMotorId == 4);
    CHECK(stop(HAND_ERROR_SERVO_ENABLE));
    CHECK(hand.stop.torqueOffMask == 511 && stops == 1);

    CHECK(setup());
    drive = 8;
    CHECK(!Hand_Prepare(&hand, true) && hand.fault.source == HAND_FAULT_CONFIG && !settingWrites);
    CHECK(setup() && Hand_Prepare(&hand, true));
    CHECK(!cycle(2) && hand.timing.missed == 1 && !computes && !writes);
    CHECK(stop(HAND_ERROR_CONTROL_DEADLINE) && hand.stop.torqueOffMask == 511 && !f.orderingFault);
    CHECK(setup() && Hand_Prepare(&hand, true));
    slowCompute = HAND_PERIOD_US - HAND_WRITE_US - HAND_GUARD_US;
    CHECK(!cycle(1) && hand.fault.source == HAND_FAULT_COMPUTE && !writes);
    CHECK(hand.status.errorCode == HAND_ERROR_CONTROL_DEADLINE && hand.fault.fingerResult == FINGER_OK);
    CHECK(setup() && Hand_Prepare(&hand, true));
    interruptCompute = true;
    CHECK(!cycle(1) && hand.fault.dxlResult == DXL_ERR_DEADLINE && !writes);
    CHECK(setup() && Hand_Prepare(&hand, true));
    canFault = true;
    CHECK(!cycle(1) && hand.fault.source == HAND_FAULT_CAN_RX && !writes);
    CHECK(stop(HAND_ERROR_CAN_RX) && hand.stop.torqueOffSent && hand.stop.torqueOffMask == 511);
    CHECK(setup() && Hand_Prepare(&hand, true));
    Hand_Fail(&hand, HAND_FAULT_CAN_TX, DXL_OK);
    CHECK(stop(HAND_ERROR_CAN_TX) && hand.stop.torqueOffSent && hand.stop.torqueOffMask == 511);
    CHECK(setup() && Hand_Prepare(&hand, true));
    Hand_Fail(&hand, HAND_FAULT_CAN_START, DXL_OK);
    CHECK(stop(HAND_ERROR_CAN_START) && hand.stop.torqueOffSent && hand.stop.torqueOffMask == 511);
    CHECK(setup() && Hand_Prepare(&hand, true));
    DXL_OnUartError(&f.bus, 8);
    CHECK(Hand_CheckAndLatchFaults(&hand) && hand.fault.dxlResult == DXL_ERR_UART && hand.fault.dxlDiag.uartError == 8);
    CHECK(stop(HAND_ERROR_SERVO_READ) && hand.stop.torqueOffSent && hand.stop.torqueOffMask == 511);
    CHECK(setup() && Hand_Prepare(&hand, true));
    badGoal = true;
    CHECK(!cycle(1) && hand.fault.source == HAND_FAULT_WRITE && hand.fault.dxlResult == DXL_ERR_LIMIT && !writes);
    CHECK(stop(HAND_ERROR_CURRENT_LIMIT) && hand.stop.torqueOffSent && hand.stop.torqueOffMask == 511);
    CHECK(setup() && Hand_Prepare(&hand, true));
    corrupt = busyWire = true;
    CHECK(!cycle(1));
    CHECK(stop(HAND_ERROR_SERVO_READ));
    CHECK(quietCalls == 1 && !hand.stop.torqueOffSent && !stops && !hand.stop.torqueOffMask);

    CHECK(setup() && Hand_Prepare(&hand, true));
    alert = 7;
    CHECK(!cycle(1) && hand.fault.dxlResult == DXL_ERR_HW_ALERT && !writes);
    CHECK(stop(HAND_ERROR_SERVO_ALERT));
    CHECK(hand.fault.hardwareStatusMask == 0x40 && hand.fault.hardwareStatus[6] == 4);
    CHECK(stops == 1 && !f.orderingFault && hand.fault.dxlDiag.deviceError[6] == 0x80);

    CHECK(setup());
    oldFirmware = 0;
    CHECK(Hand_Prepare(&hand, true) && hand.readMode == DXL_FAST_SYNC_READ);
    CHECK(Hand_Enable(&hand) && Hand_ReadInitialFeedback(&hand) && cycle(1));
    CHECK(!standardReads && fastReads == 4 && hand.readDiag.rxBytes == 134);
    CHECK(hand.feedback.axis[0].position_deg == 180.0f && hand.feedback.axis[8].rawCurrent == 9);
    CHECK(hand.feedback.axis[0].current_mA == XM430_MA_PER_UNIT && !f.orderingFault);
    corrupt = true;
    hand.feedback.axis[0].rawPosition = 77;
    CHECK(!cycle(1) && hand.fault.dxlResult == DXL_ERR_CRC && !hand.readDiag.receivedMask);
    CHECK(hand.feedback.axis[0].rawPosition == 77 && computes == 1 && writes == 1);
    CHECK(stop(HAND_ERROR_SERVO_READ));
    CHECK(hand.stop.zeroCurrentMask == 511 && !stops && !f.orderingFault);

    CHECK(setup() && Hand_Prepare(&hand, true) && Hand_Enable(&hand) && Hand_ReadInitialFeedback(&hand));
    ignoreGroupZero = 7;
    goalRaw[7] = 123;
    Hand_Fail(&hand, HAND_FAULT_CAN_RX, DXL_OK);
    CHECK(stop(HAND_ERROR_CAN_RX) && zeroRetries == 1 && !stops && hand.stop.zeroCurrentMask == 511);
    CHECK(!goalRaw[7] && torque[7] && !f.orderingFault);

    CHECK(setup() && Hand_Prepare(&hand, true) && Hand_Enable(&hand) && Hand_ReadInitialFeedback(&hand));
    ignoreZero = 7;
    goalRaw[7] = 123;
    Hand_Fail(&hand, HAND_FAULT_CAN_TX, DXL_OK);
    CHECK(stop(HAND_ERROR_CAN_TX) && zeroRetries == 1 && stops == 1 && hand.stop.fallbackUsed);
    CHECK(hand.stop.zeroCurrentMask == 63 && hand.stop.torqueOffMask == 511 && !f.orderingFault);
    CHECK(hand.status.errorCode == HAND_ERROR_CAN_TX && hand.status.stopFlags == 0x17ff);

    CHECK(setup() && Hand_Prepare(&hand, true) && Hand_Enable(&hand) && Hand_ReadInitialFeedback(&hand));
    hand.buttonPressed = pressed_during_compute;
    ignoreZero = 7;
    goalRaw[7] = 123;
    CHECK(!cycle(1) && computes == 1 && !writes && hand.status.state == HAND_STATE_STOPPING);
    CHECK(hand.fault.source == HAND_FAULT_BUTTON && hand.status.dxlDetail == HAND_DETAIL_NONE);
    Hand_Fail(&hand, HAND_FAULT_CAN_RX, DXL_OK);
    CHECK(stop(HAND_ERROR_BUTTON) && hand.stop.fallbackUsed && hand.status.stopFlags == 0x17ff);
    CHECK(zeroWrites == 1 && stops == 1 && !f.orderingFault);

    CHECK(setup() && Hand_Prepare(&hand, true) && Hand_Enable(&hand) && Hand_ReadInitialFeedback(&hand));
    failGoalRead = 2;
    Hand_FailFingerControl(&hand, 1, FINGER_INVALID_MODE);
    CHECK(stop(HAND_ERROR_CONTROL_INVALID) && hand.stop.fallbackUsed && hand.stop.torqueOffMask == 511 && quietCalls == 1);
    CHECK(hand.stop.zeroCurrentMask == 1 && hand.status.errorCode == HAND_ERROR_CONTROL_INVALID);

    CHECK(setup() && Hand_Prepare(&hand, true) && Hand_Enable(&hand) && Hand_ReadInitialFeedback(&hand));
    axes[2].currentLimitKnown = false;
    Hand_Fail(&hand, HAND_FAULT_WRITE, DXL_ERR_LIMIT);
    CHECK(stop(HAND_ERROR_CURRENT_LIMIT) && !zeroWrites && hand.stop.fallbackUsed && hand.stop.torqueOffMask == 511);
    CHECK(hand.stop.zeroCurrentWriteResult == DXL_ERR_LIMIT && hand.status.errorCode == HAND_ERROR_CURRENT_LIMIT);

    CHECK(setup() && Hand_Prepare(&hand, true) && Hand_Enable(&hand) && Hand_ReadInitialFeedback(&hand));
    alert = 7;
    CHECK(!cycle(1) && hand.status.errorCode == HAND_ERROR_SERVO_ALERT);
    CHECK(stop(HAND_ERROR_SERVO_ALERT) && !zeroWrites && stops == 1 && hand.fault.hardwareStatusMask == 64);

    CHECK(setup());
    torque[3] = 1;
    CHECK(Hand_Prepare(&hand, true) && !torque[3] && !f.orderingFault);
    CHECK(setup());
    torque[3] = 1;
    goalRaw[3] = 4;
    CHECK(!Hand_Prepare(&hand, true) && hand.fault.source == HAND_FAULT_CONFIG && goalRaw[3] == 4);
    CHECK(stop(HAND_ERROR_SERVO_CONFIG) && !torque[3] && !zeroWrites);

    CHECK(setup());
    oldFirmware = 0;
    corrupt = true;
    mode[2] = 3;
    CHECK(!Hand_Prepare(&hand, true) && hand.fault.source == HAND_FAULT_INIT && hand.fault.dxlResult == DXL_ERR_CRC);
    CHECK(fastReads == 1 && !standardReads && !settingWrites && !writes);

    CHECK(setup());
    badModel = 7;
    CHECK(!Hand_Prepare(&hand, true) && hand.startupMotorId == 7 && hand.fault.dxlResult == DXL_ERR_UNSUPPORTED);
    CHECK(!settingWrites && !writes && !standardReads && !fastReads);
    torque[9] = 1;
    CHECK(stop(HAND_ERROR_SERVO_INIT));
    CHECK(!hand.stop.torqueOffSent && hand.stop.torqueOffMask == (511 - 64) && !torque[9] && !f.orderingFault);

    CHECK(setup());
    missing = 4;
    CHECK(!Hand_Prepare(&hand, true) && hand.startupMotorId == 4 && hand.fault.dxlResult == DXL_ERR_RX_TIMEOUT);
    CHECK(!settingWrites && !writes);
    torque[7] = 1;
    CHECK(stop(HAND_ERROR_SERVO_INIT));
    CHECK(!hand.stop.torqueOffSent && hand.stop.torqueOffMask == (511 - 8) && !torque[7] && !f.orderingFault);

    CHECK(setup());
    oldFirmware = 0;
    CHECK(Hand_Prepare(&hand, false) && standardReads == 2 && !fastReads);

    FingerController *observer = &test_finger.controller;
    observer->est_z2[0] = 1.0f;
    observer->est_z3[0] = -2.0f;
    HandAxisFeedback a = {.position_deg = 40.0f, .velocity_rpm = 300.0f, .current_mA = -12.0f};
    Finger_UpdateJoint(&test_finger, 0, a.position_deg, a.current_mA, HAND_PERIOD_US * 1.0e-6f, true);
    CHECK(test_finger.finger.cur_q_dot[0] == 0 && test_finger.finger.prev_q[0] == test_finger.finger.cur_q[0]);
    CHECK(test_finger.finger.cur_current[0] == -12.0f && fabsf(test_finger.finger.cur_q[0] - 0.5235987f) < 1e-5f);
    CHECK(observer->est_z1[0] == test_finger.finger.cur_q[0]);
    CHECK(observer->est_z2[0] == 0.0f && observer->est_z3[0] == 0.0f);
    observer->est_z2[0] = 1.0f;
    observer->est_z3[0] = -2.0f;
    a.position_deg += 1.0f;
    Finger_UpdateJoint(&test_finger, 0, a.position_deg, a.current_mA, HAND_PERIOD_US * 1.0e-6f, false);
    CHECK(fabsf(test_finger.finger.cur_q_dot[0] - 0.7700f) < 0.001f);
    CHECK(observer->est_z2[0] == 1.0f && observer->est_z3[0] == -2.0f);
    test_finger.finger.sensors.contact_f_num = 6;
    float input[6] = {1, 2, 3, 4, 5, 6};
    CHECK(!computeProjF_4x3_FR(&test_finger.finger, &test_finger.controller, input));
    for (int i = 0; i < 3; ++i)
        test_finger.finger.hand_jacobian[i][i] = 1;
    CHECK(computeProjF_4x3_FR(&test_finger.finger, &test_finger.controller, input));
    CHECK(test_finger.controller.f_cmd_proj[2] == 3 && test_finger.controller.f_cmd_proj[5] == 0);
    return 0;
}
