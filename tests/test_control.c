#include "fake.h"
#include "hand_control.h"
#include "finger_control.h"
#include <math.h>

static HandControl hand;
static ServoXM4340 axes[9];
static Finger finger = {.joint_num = 3, .homing_offset = {10.0f}, .vel_filter_alpha = {0.85f}};
static FingerController controller;
static float goals[9];
static unsigned computes, writes, stops, quietCalls, slowCompute, settingWrites;
static uint8_t torque[10], mode[10], delay[10], drive, rejectEnable, alert;
static bool corrupt, busyWire, interruptCompute, badGoal, canFault, readDone;

static void respond(const uint8_t *tx, uint16_t size)
{
    f.size = 0;
    uint8_t id = tx[4];
    uint8_t data[10] = {0};
    if (tx[7] == INSTRUCTION_PING) {
        fake_status(id, 0, (uint8_t[]){0xfc, 3, 44}, 3);
    } else if (tx[7] == INSTRUCTION_READ) {
        switch (tx[8]) {
        case StatusReturnLevel_ADDR_LB: data[0] = 2; break;
        case TorqueEnable_ADDR_LB: data[0] = torque[id]; break;
        case HardwareErrorStatus_ADDR_LB:
            if (!stops)
                f.orderingFault = true;
            fake_status(id, 0x80, (uint8_t[]){4}, 1);
            return;
        case OperatingMode_ADDR_LB: data[0] = mode[id]; break;
        case ReturnDelayTime_ADDR_LB: data[0] = delay[id]; data[1] = drive; data[2] = mode[id]; break;
        case CurrentLimit_ADDR_LB: data[0] = 100; break;
        case GoalCurrent_ADDR_LB: break;
        default: f.orderingFault = true;
        }
        fake_status(id, 0, data, tx[10]);
    } else if (tx[7] == INSTRUCTION_WRITE) {
        switch (tx[8]) {
        case TorqueEnable_ADDR_LB:
            if (id != rejectEnable || tx[10] == 0)
                torque[id] = tx[10];
            break;
        case OperatingMode_ADDR_LB: mode[id] = tx[10]; ++settingWrites; break;
        case ReturnDelayTime_ADDR_LB: delay[id] = tx[10]; ++settingWrites; break;
        case GoalCurrent_ADDR_LB:
            if (torque[id] || dxl_u16(tx + 10) != 0)
                f.orderingFault = true;
            break;
        default: f.orderingFault = true;
        }
        fake_status(id, 0, NULL, 0);
    } else if (tx[7] == INSTRUCTION_SYNC_READ) {
        if (size != 23 || tx[8] != 126 || tx[10] != 10)
            f.orderingFault = true;
        for (int i = 1; i <= 9; ++i) {
            data[0] = (uint8_t)i;
            data[7] = 8;
            fake_status(i, i == alert ? 0x80 : 0, data, 10);
        }
        if (corrupt)
            f.reply[f.size - 1] ^= 1;
        readDone = true;
    } else if (tx[7] == INSTRUCTION_SYNC_WRITE && tx[8] == GoalCurrent_ADDR_LB) {
        if (!computes || readDone || size != 41 || dxl_u16(tx + 13) != 0xfffe)
            f.orderingFault = true;
        ++writes;
    } else if (tx[7] == INSTRUCTION_SYNC_WRITE && tx[8] == TorqueEnable_ADDR_LB) {
        ++stops;
        for (int i = 0; i < 9; ++i) {
            if (tx[12 + i * 2] != i + 1 || tx[13 + i * 2] != 0)
                f.orderingFault = true;
            torque[i + 1] = tx[13 + i * 2];
        }
    } else
        f.orderingFault = true;
}

static bool quiet(void)
{
    ++quietCalls;
    return !busyWire;
}

static void compute(const DXL_FeedbackFrame *frame, float *output)
{
    if (!readDone || frame->count != 9 || frame->axis[8].rawCurrent != 9 || f.rx.State)
        f.orderingFault = true;
    readDone = false;
    ++computes;
    output[0] = badGoal ? NAN : -5.38f;
    f.now += slowCompute;
    if (interruptCompute)
        Hand_Tick(&hand, hand.scheduledUs + HAND_PERIOD_US);
    if (canFault)
        hand.irqFault = HAND_CAN_RX;
}

static bool setup(void)
{
    fake_init();
    hand = (HandControl){.bus = &f.bus};
    f.step = 8;
    f.respond = respond;
    computes = writes = stops = quietCalls = slowCompute = settingWrites = 0;
    corrupt = busyWire = interruptCompute = badGoal = canFault = readDone = false;
    drive = rejectEnable = alert = 0;
    for (int i = 0; i < 9; ++i) {
        torque[i + 1] = mode[i + 1] = delay[i + 1] = 0;
        DXL_InitServo(&axes[i], i + 1, &f.uart, &f.gpio, 1);
    }
    return DXL_AttachBus(&f.bus, axes, 9, fake_now) == DXL_OK;
}

static bool cycle(unsigned periods)
{
    f.now = hand.scheduledUs + HAND_PERIOD_US * periods;
    Hand_Tick(&hand, f.now);
    return Hand_Step(&hand, goals, compute);
}

int main(void)
{
    CHECK(setup());
    mode[3] = 3;
    delay[5] = 250;
    CHECK(Hand_Prepare(&hand, true) && settingWrites == 2 && !f.bus.fastSyncRead);
    CHECK(Hand_Enable(&hand) && hand.torqueOnMask == 0x1ff);
    CHECK(Hand_FirstFrame(&hand) && !f.orderingFault);
    readDone = false;
    hand.scheduledUs = UINT32_MAX - 750;
    hand.sequence = hand.consumed = UINT32_MAX;
    CHECK(cycle(1) && hand.completed == 1 && computes == 1 && writes == 1);
    CHECK(hand.readDiag.receivedMask == 511 && hand.writeDiag.txBytes == 41);
    CHECK(!Hand_Step(&hand, goals, compute) && writes == 1 && hand.fault == HAND_OK);
    corrupt = true;
    CHECK(!cycle(1) && hand.fault == HAND_READ && hand.result == DXL_ERR_CRC);
    CHECK(hand.faultDiag.receivedMask == 255 && computes == 1 && writes == 1);
    Hand_StopTorque(&hand, quiet);
    CHECK(quietCalls == 1 && hand.stopSent && hand.torqueOffMask == 511);
    CHECK(hand.faultDiag.result == DXL_ERR_CRC && !f.orderingFault);
    Hand_StopTorque(&hand, quiet);
    CHECK(!cycle(1) && stops == 1 && computes == 1 && !Hand_Enable(&hand));

    CHECK(setup() && Hand_Prepare(&hand, false));
    rejectEnable = 4;
    CHECK(!Hand_Enable(&hand) && hand.torqueOnMask == 7 && hand.fault == HAND_ENABLE);
    Hand_StopTorque(&hand, quiet);
    CHECK(hand.torqueOffMask == 511 && stops == 1);

    CHECK(setup());
    drive = 8;
    CHECK(!Hand_Prepare(&hand, true) && hand.fault == HAND_CONFIG && !settingWrites);
    CHECK(setup() && Hand_Prepare(&hand, true));
    CHECK(!cycle(2) && hand.missed == 1 && !computes && !writes);
    CHECK(setup() && Hand_Prepare(&hand, true));
    slowCompute = HAND_PERIOD_US - HAND_WRITE_US - HAND_GUARD_US;
    CHECK(!cycle(1) && hand.fault == HAND_COMPUTE && !writes);
    CHECK(setup() && Hand_Prepare(&hand, true));
    interruptCompute = true;
    CHECK(!cycle(1) && hand.result == DXL_ERR_DEADLINE && !writes);
    CHECK(setup() && Hand_Prepare(&hand, true));
    canFault = true;
    CHECK(!cycle(1) && hand.fault == HAND_CAN_RX && !writes);
    CHECK(setup() && Hand_Prepare(&hand, true));
    badGoal = true;
    CHECK(!cycle(1) && hand.fault == HAND_WRITE && hand.result == DXL_ERR_LIMIT && !writes);
    CHECK(setup() && Hand_Prepare(&hand, true));
    corrupt = busyWire = true;
    CHECK(!cycle(1));
    Hand_StopTorque(&hand, quiet);
    CHECK(quietCalls == 1 && !hand.stopSent && !stops && !hand.torqueOffMask);

    CHECK(setup() && Hand_Prepare(&hand, true));
    alert = 7;
    CHECK(!cycle(1) && hand.result == DXL_ERR_HW_ALERT && !writes);
    Hand_StopTorque(&hand, quiet);
    CHECK(hand.hardwareStatusMask == 0x40 && axes[6].HardwareErrorStatus == 4);
    CHECK(stops == 1 && !f.orderingFault && hand.faultDiag.deviceError[6] == 0x80);

    DXL_AxisFeedback a = {.position_deg = 40.0f, .velocity_rpm = 300.0f, .current_mA = -12.0f};
    Hand_UpdateJoint(&finger, 0, &a, true);
    CHECK(finger.cur_q_dot[0] == 0 && finger.prev_q[0] == finger.cur_q[0]);
    CHECK(finger.cur_current[0] == -12.0f && fabsf(finger.cur_q[0] - 0.5235987f) < 1e-5f);
    a.position_deg += 1.0f;
    Hand_UpdateJoint(&finger, 0, &a, false);
    CHECK(fabsf(finger.cur_q_dot[0] - 0.7700f) < 0.001f);
    finger.sensors.contact_f_num = 6;
    float input[6] = {1, 2, 3, 4, 5, 6};
    CHECK(!computeProjF_4x3_FR(&finger, &controller, input));
    for (int i = 0; i < 3; ++i)
        finger.hand_jacobian[i][i] = 1;
    CHECK(computeProjF_4x3_FR(&finger, &controller, input));
    CHECK(controller.f_cmd_proj[2] == 3 && controller.f_cmd_proj[5] == 0);
    return 0;
}
