/* Replay the original CAN inputs against the actual controller and trajectory code. */
#include "replay_adapter.h"
#include "finger_model_08.h"
#include "my_can_table.h"
#include "app_can_codec.h"
#include <math.h>
#include <string.h>

#define SEND(id, ...) send((CAN_Frame){id, 8, {__VA_ARGS__}})
static HandFeedback samples;
/* Original control and motor baselines, Arm GNU 15.3.1 at -O2. CAN uses unsigned unit bytes. */
static uint32_t trace = 2166136261u;
static uint32_t packetTrace = 2166136261u;

static void check_current(const uint8_t *tx, uint16_t size)
{
    if (size != 41)
        f.orderingFault = true;
    for (unsigned i = 0; i < size; ++i)
        packetTrace = (packetTrace ^ tx[i]) * 16777619u;
}

/* Hash only named outputs, never pointers, padding or uninitialized fields. */
static void observe(const void *data, size_t size)
{
    const uint8_t *p = data;
    while (size--)
        trace = (trace ^ *p++) * 16777619u;
}
#define RECORD(x) observe(&(x), sizeof(x))

static void tick(void)
{
    Hand_Compute(&hand_control, &samples, goal_current_list);
    for (int i = 0; i < FINGER_NUM; ++i) {
        const FingerSystem *s = hand_model_08.fingers[i];
        const FingerController *c = &s->controller;
        RECORD(s->finger.cur_q);
        RECORD(s->finger.cur_q_dot);
        RECORD(c->tau_d);
        RECORD(c->p_cmd);
        RECORD(c->est_z1);
        RECORD(c->est_z2);
        RECORD(c->est_z3);
        RECORD(c->f_cmd_proj);
        RECORD(c->warning_code);
        for (int j = 0; j < s->finger.joint_num; ++j) {
            RECORD(c->traj_intp[j].q_cmd);
            RECORD(c->traj_intp[j].q_dot_cmd);
            RECORD(c->traj_intp[j].q_dot2_cmd);
            RECORD(c->traj_intp[j].traj_progress);
        }
    }
    RECORD(goal_current_list);
    if (Hand_WriteCurrents(&hand_control, goal_current_list, DXL_TimeoutMs(10)) != DXL_OK)
        f.orderingFault = true;
}

static int check_empty(void)
{
    FingerController *c = &hand_model_08.fingers[0]->controller;
    float held[3];
    SEND(15, 1);
    for (int j = 0; j < 3; ++j) {
        TrajectoryInterpolator *t = &c->traj_intp[j];
        CHECK(!t->queue_is_enabled && t->queue.count == 0);
        held[j] = t->q_cmd;
    }
    SEND(4, 1);
    CHECK(hand_control.status.warningFlags & HAND_WARN_FINGER);
    for (int j = 0; j < 3; ++j) {
        CHECK(c->traj_intp[j].queue_is_enabled);
        CHECK(c->warning_code[j] == WARNING_NO_TRAJ_IN_QUEUE);
    }
    tick();
    for (int j = 0; j < 3; ++j) {
        TrajectoryInterpolator *t = &c->traj_intp[j];
        CHECK(!t->queue_is_enabled && t->q_cmd == held[j]);
        CHECK(t->q_dot_cmd == 0 && t->q_dot2_cmd == 0);
    }
    return 0;
}

static int check_report_controls(void)
{
    CAN_Frame tx;
    /* Only Ping carries hand status, including the unbound status fallback. */
    HandStatus status = {.state = HAND_STATE_DEGRADED, .warningFlags = 0x8021};
    for (int bound = 0; bound <= 1; ++bound) {
        AppCan_Init(&app_can, &hand_model_08, bound ? &status : NULL, &tx_queue, finger_report);
        SEND(0, 0);
        CHECK(pop(&tx) && tx.id == 101 && tx.data[0] == (bound ? 1 : 4));
        CHECK(tx.data[3] == (bound ? 0x21 : 0) && tx.data[4] == (bound ? 0x80 : 0));
        SEND(12, 1, 100);
        for (int i = 0; i < 20; ++i) report_tick();
        report();
        CHECK(pop(&tx) && tx.id == 102 && tx.dlc == 8);
        CHECK(!tx.data[5] && !tx.data[6] && !tx.data[7]);
    }

    AppCan_Init(&app_can, &hand_model_08, &hand_control.status, &tx_queue, finger_report);
    CHECK(!finger_report[2].finger_state.enabled);
    SEND(12, 1, 10);  /* Thumb state at 10 Hz. */
    SEND(13, 2, 20);  /* Index joints at 20 Hz. */
    SEND(14, 4, 10);  /* Middle sensor pose at 10 Hz. */
    CHECK(finger_report[0].finger_state.frequency_hz == 10.0f);
    CHECK(finger_report[1].joint_state.frequency_hz == 20.0f);
    CHECK(finger_report[2].sensor_pose.frequency_hz == 10.0f);

    for (int tick_index = 1; tick_index <= 200; ++tick_index) {
        report_tick();
        report();
        if (tick_index == 200)
            CHECK(pop(&tx) && tx.id == 102 && tx.data[0] == 0);
        if (tick_index == 100 || tick_index == 200) {
            for (int j = 0; j < 3; ++j)
                CHECK(pop(&tx) && tx.id == 103 && tx.data[0] == 1 && tx.data[1] == j);
        }
        if (tick_index == 200) {
            CHECK(pop(&tx) && tx.id == 104 && tx.data[0] == 2);
            CHECK(pop(&tx) && tx.id == 105 && tx.data[0] == 2);
        }
        CHECK(!pop(&tx));
    }

    /* Each subscription replaces the full mask for just one report type. */
    report_tick();
    SEND(12, 6, 50);
    report_tick();
    CHECK(!finger_report[0].finger_state.enabled);
    CHECK(finger_report[0].finger_state.tick_count == 1);
    CHECK(finger_report[0].finger_state.frequency_hz == 10.0f);
    CHECK(finger_report[1].finger_state.tick_count == 1);
    CHECK(finger_report[2].finger_state.tick_count == 1);
    CHECK(finger_report[1].joint_state.tick_count == 2);
    CHECK(finger_report[2].sensor_pose.tick_count == 2);
    SEND(12, 6, 100);
    CHECK(finger_report[1].finger_state.tick_count == 0);
    CHECK(finger_report[2].finger_state.frequency_hz == 100.0f);

    /* A failed enqueue still consumes the period of every due finger. */
    for (int i = 0; i < 20; ++i) report_tick();
    for (int i = 0; i < CAN_FIFO_SIZE - 1; ++i)
        CHECK(CAN_Queue_Push(&tx_queue, &(CAN_Frame){0}));
    CHECK(!AppCan_QueueReports(&app_can, REPORT_FINGER));
    CHECK(app_can.health.txDropCount == 2); /* One failed push per due finger. */
    CHECK(!finger_report[1].finger_state.tick_count && !finger_report[2].finger_state.tick_count);
    CHECK(finger_report[1].joint_state.tick_count == 22);
    CAN_Queue_Init(&tx_queue);
    return 0;
}

static int check_unit_bytes(void)
{
    /* All 256 encoded levels must round-trip, including the upper half. */
    for (unsigned n = 0; n <= UINT8_MAX; ++n) {
        float value = n * CAN_UNIT_BYTE_RESOLUTION;
        CAN_Frame f = AppCan_EncodeFinger(1, (HandFingerState){.maxStall = value});
        CAN_Frame j = AppCan_EncodeJoint(1, 2, (HandJointState){.progress = value, .stall = 1.0f - value});
        CHECK(f.id == 102 && f.dlc == 8 && f.data[3] == n);
        CHECK(!f.data[5] && !f.data[6] && !f.data[7]);
        CHECK(j.id == 103 && j.dlc == 8 && j.data[2] == n && j.data[5] == UINT8_MAX - n);
    }

    const float values[] = {-0.1f, 0.0f, 0.1f, 0.5f, 0.8f, 0.9f, 1.0f, 1.1f};
    const uint8_t bytes[] = {0, 0, 26, 128, 204, 230, 255, 255};
    for (size_t i = 0; i < sizeof bytes; ++i) {
        CAN_Frame f = AppCan_EncodeFinger(1, (HandFingerState){.maxStall = values[i]});
        CAN_Frame j = AppCan_EncodeJoint(1, 2, (HandJointState){
            .progress = values[i], .stall = values[i], .warnings = 0x80ff});
        CHECK(f.data[3] == bytes[i] && j.data[2] == bytes[i] && j.data[5] == bytes[i]);
        CHECK(j.data[6] == 0xff && j.data[7] == 0x80);
    }
    return 0;
}

/* Defaults belong to the finger, even when a different model reorders the fingers. */
static int check_finger_tuning(void)
{
    HandModel reordered = {.fingers = {&middle_sys, &thumb_sys, &index_sys}};
    Hand_InitControllers(&reordered);
    CHECK(thumb_sys.controller.K_d[0] == 650.0f && thumb_sys.controller.D_d[0] == 27.0f);
    CHECK(index_sys.controller.K_d[0] == 1000.0f && index_sys.controller.D_d[0] == 45.0f);
    CHECK(middle_sys.controller.K_d[0] == 1100.0f && middle_sys.controller.D_d[0] == 40.0f);
    CHECK(index_sys.controller.ffd_acc[2] == 0.01f && middle_sys.controller.bl_cycle[0] == 4);

    /* A Watch edit survives mode changes until explicit initialization. */
    FingerController *c = &thumb_sys.controller;
    c->K_d[0] = 700.0f;
    c->control_mode_buffer = FINGER_POS_CTRL;
    Finger_ApplyMode(&thumb_sys);
    CHECK(c->control_mode == FINGER_POS_CTRL && c->K_d[0] == 700.0f);
    c->control_mode_buffer = FINGER_IDLE;
    Finger_ApplyMode(&thumb_sys);
    CHECK(c->control_mode == FINGER_IDLE && c->K_d[0] == 700.0f);
    CHECK(thumb_sys.tuning->K_d[0] == 650.0f);
    Hand_InitControllers(&reordered);
    CHECK(c->K_d[0] == 650.0f);
    return 0;
}

/* Check the wire bytes against the host protocol, independent of enum layout. */
static int check_status_encoding(void)
{
    HandStatus status = {
        .state = HAND_STATE_HALTED,
        .errorCode = HAND_ERROR_DXL_CONSECUTIVE,
        .dxlDetail = HAND_DETAIL_DXL_CRC,
        .warningFlags = HAND_WARN_DXL_CRC,
        .stopFlags = HAND_STOP_ZERO_ATTEMPTED | HAND_STOP_ZERO_SENT | HAND_STOP_ZERO_CONFIRMED
    };
    const uint8_t expected[8] = {3, 1, 2, 1, 0, 13, 0, 14};
    CAN_Frame event = AppCan_EncodeStatus(status, true);
    CAN_Frame ping = AppCan_EncodeStatus(status, false);
    CHECK(event.id == 100 && event.dlc == 8 && !memcmp(event.data, expected, 8));
    CHECK(ping.id == 101 && ping.dlc == 8 && !memcmp(ping.data, expected, 8));

    /* A finger failure carries no DXL detail, even after a torque-off fallback. */
    status = (HandStatus){
        .state = HAND_STATE_HALTED,
        .errorCode = HAND_ERROR_CONTROL_INVALID,
        .dxlDetail = HAND_DETAIL_NONE,
        .stopFlags = HAND_STOP_ZERO_ATTEMPTED | HAND_STOP_ZERO_SENT |
                     HAND_STOP_FALLBACK_USED | HAND_STOP_TORQUE_OFF_MASK
    };
    const uint8_t controlError[8] = {3, 2, 4, 0, 0, 0, 0xff, 0x17};
    event = AppCan_EncodeStatus(status, true);
    ping = AppCan_EncodeStatus(status, false);
    CHECK(event.id == 100 && event.dlc == 8 && !memcmp(event.data, controlError, 8));
    CHECK(ping.id == 101 && ping.dlc == 8 && !memcmp(ping.data, controlError, 8));

    const uint8_t fingerState[8] = {1, 1, 1, 128, 5, 0, 0, 0};
    CAN_Frame finger = AppCan_EncodeFinger(1, (HandFingerState){
        .mode = FINGER_POS_CTRL, .completed = true, .maxStall = 0.5f, .warningMask = 5
    });
    CHECK(finger.id == 102 && finger.dlc == 8 && !memcmp(finger.data, fingerState, 8));
    return 0;
}

static int check_finger_warnings(void)
{
    CAN_Frame tx;
    FingerController *thumb = &hand_model_08.fingers[0]->controller;
    FingerController *middle = &hand_model_08.fingers[2]->controller;
    SEND(15, 7);
    for (int n = 0; n <= TRAJ_FIFO_SIZE; ++n) SEND(3, 0, 0, 1, 0, 1);
    CHECK(thumb->warning_code[0] == WARNING_TRAJECTORY_QUEUE_FULL);
    CHECK(hand_control.status.warningFlags == HAND_WARN_FINGER);
    send((CAN_Frame){.id = CANID_FINGER_MODE, .dlc = 1});
    CHECK(hand_control.status.warningFlags == (HAND_WARN_CAN_INVALID | HAND_WARN_FINGER));
    SEND(0, 0);
    CHECK(pop(&tx) && tx.id == 101 && tx.data[0] == HAND_STATE_RUNNING);
    CHECK(dxl_u16(tx.data+1) == HAND_ERROR_NONE && dxl_u16(tx.data+3) == 0x00a0);
    CHECK(hand_control.status.warningFlags == dxl_u16(tx.data+3));

    /* ID 15 bit 7 clears only latched hand events. */
    SEND(15, CAN_CLEAR_HAND_WARNING);
    CHECK(hand_control.status.warningFlags == HAND_WARN_FINGER && thumb->warning_code[0]);
    SEND(0, 0);
    CHECK(pop(&tx) && tx.id == 101 && dxl_u16(tx.data+3) == HAND_WARN_FINGER);

    middle->warning_code[2] = WARNING_TRAJ_ABORTED;
    SEND(15, 1);
    CHECK(!thumb->warning_code[0] && middle->warning_code[2] == WARNING_TRAJ_ABORTED);
    CHECK(hand_control.status.warningFlags == HAND_WARN_FINGER);
    SEND(0, 0);
    CHECK(pop(&tx) && tx.id == 101 && dxl_u16(tx.data+3) == 0x0080);
    SEND(12, 4, 100);
    SEND(13, 4, 100);
    for (int i = 0; i < 20; ++i) report_tick();
    report();
    CHECK(pop(&tx) && tx.id == 102 && tx.data[0] == 2 && tx.data[4] == 4);
    CHECK(!tx.data[5] && !tx.data[6] && !tx.data[7]);
    for (int j = 0; j < 3; ++j) {
        CHECK(pop(&tx) && tx.id == 103 && tx.data[0] == 2 && tx.data[1] == j);
        CHECK(dxl_u16(tx.data+6) == (j == 2 ? WARNING_TRAJ_ABORTED : 0));
    }
    SEND(15, 4);
    CHECK(!middle->warning_code[2] && !hand_control.status.warningFlags);
    SEND(0, 0);
    CHECK(pop(&tx) && tx.id == 101 && !dxl_u16(tx.data+3));

    thumb->warning_code[1] = WARNING_NO_TRAJ_IN_QUEUE;
    middle->warning_code[2] = WARNING_TRAJ_ABORTED;
    hand_control.status.warningFlags = HAND_WARN_DXL_CRC | HAND_WARN_FINGER;
    SEND(15, 0x87);
    CHECK(!thumb->warning_code[1] && !middle->warning_code[2] && !hand_control.status.warningFlags);
    SEND(0, 0);
    CHECK(pop(&tx) && tx.id == 101 && !dxl_u16(tx.data+3));

    /* Encoding uses the saved snapshot. Only a refresh consults the model. */
    HandStatus previous = {.warningFlags = 0x8081};
    tx = AppCan_BuildStatus(&hand_model_08, &previous, false);
    CHECK(dxl_u16(tx.data+3) == 0x8081);
    unsigned spare = Hand_JointCount(&hand_model_08, 0);
    if (spare < MAX_JOINT_NUM)
        thumb->warning_code[spare] = 1;
    Hand_RefreshFingerWarning(&hand_model_08, &previous);
    CHECK(previous.warningFlags == 0x8001);
    if (spare < MAX_JOINT_NUM)
        thumb->warning_code[spare] = 0;
    thumb->warning_code[1] = 0x0100;
    hand_control.status.warningFlags = HAND_WARN_DXL_CRC;
    Hand_RefreshFingerWarning(&hand_model_08, &hand_control.status);
    CHECK(hand_control.status.warningFlags == (HAND_WARN_DXL_CRC | HAND_WARN_FINGER));
    tx = AppCan_BuildStatus(&hand_model_08, NULL, false);
    CHECK(tx.data[0] == HAND_STATE_INITIALIZING && dxl_u16(tx.data+3) == HAND_WARN_FINGER);
    SEND(0, 0);
    CHECK(pop(&tx) && tx.id == 101 && dxl_u16(tx.data+3) == hand_control.status.warningFlags);
    SEND(15, 1);
    CHECK(hand_control.status.warningFlags == HAND_WARN_DXL_CRC);
    SEND(15, CAN_CLEAR_HAND_WARNING);
    return 0;
}

int main(void)
{
    int status_result = check_status_encoding();
    if (status_result) return status_result;
    int unit_result = check_unit_bytes();
    if (unit_result) return unit_result;
    for (int i = 0; i < FINGER_NUM; ++i)
        for (int j = 0; j < 3; ++j)
            samples.axis[3*i+j].position_deg = hand_model_08.fingers[i]->finger.homing_offset[j] + (float)(10+j);
    CHECK(initialize(&samples));
    tick();
    SEND(0, 0);
    SEND(10, 0, 0, 0xae, 0xd9, 0, 0);
    SEND(11, 7, 3, 0xfe, 4, 0x80);
    for (int i = 0; i < FINGER_NUM; ++i) {
        SEND(1, i, 1);
        CHECK(hand_model_08.fingers[i]->controller.control_mode == FINGER_IDLE);
        CHECK(hand_model_08.fingers[i]->controller.stalled_thrld_tau_m == -512.0f);
    }
    SEND(2, 7);
    tick();
    samples.axis[0].position_deg += 0.5f;
    tick();
    FingerController *c = &hand_model_08.fingers[0]->controller;
    TrajectoryInterpolator *t = &c->traj_intp[0];
    CHECK(t->q_cmd != hand_model_08.fingers[0]->finger.cur_q[0]);
    int rc = check_empty();
    if (rc) return rc;
    for (int i = 0; i < FINGER_NUM; ++i)
        for (int j = 0; j < 3; ++j)
            SEND(3, i, j, 1, 0, 200-j, 0, 0xff, 0xff);
    SEND(4, 7);
    tick();
    CHECK(t->queue_is_enabled && !t->queue.count && t->q_dot_cmd != 0);
    float before = t->q_cmd;
    SEND(4, 7);
    tick();
    CHECK(t->queue_is_enabled && t->q_cmd > before);
    for (int k = 0; k < 32; ++k) tick();
    CHECK(t->q_cmd == 200 * CAN_POS_RESOLUTION && !t->queue_is_enabled);
    rc = check_empty();
    if (rc) return rc;
    SEND(3, 0, 0, 2, 0, 120, 0);
    SEND(4, 1);
    tick();
    tick();
    before = t->q_cmd;
    SEND(4, 0);
    tick();
    CHECK(t->q_cmd == before);
    rc = check_empty();
    if (rc) return rc;
    /* Mixed position and force control. Select all six wrench components. */
    SEND(5, 0, 63, 2, 0, 0xff, 0xff, 3, 0);
    SEND(6, 0, 63, 1, 0, 0xfe, 0xff, 5, 0);
    SEND(7, 0, 100, 0, 20, 0, 0xf6, 0xff);
    SEND(8, 0, 0xe8, 3, 0x18, 0xfc, 0, 0);
    CHECK(c->f_cmd_buffer[3] == 10.0f && c->f_cmd_buffer[4] == -10.0f);
    CHECK(c->f_cmd_org[3] == 0);
    SEND(9, 1);
    SEND(1, 0, 2);
    SEND(2, 1);
    for (int k = 0; k < 8; ++k) {
        samples.axis[k].position_deg += 0.25f;
        tick();
    }
    CHECK(c->control_mode == FINGER_FORCE_CTRL && c->f_ramp_torque.ramping);
    CHECK(hand_control.fault.source == HAND_FAULT_NONE);
    for (unsigned j = 0; j < HAND_AXIS_COUNT; ++j) CHECK(isfinite(goal_current_list[j]));
    SEND(1, 0, 0);
    SEND(2, 1);
    tick();
    CHECK(!c->f_ramp_torque.ramping && c->f_cmd_org[3] == 0);
    CHECK(trace == 0xc00571b0u);
    CHECK(writes == 52 && !f.orderingFault && packetTrace == 0xd0a0a037u);
    SEND(12, 7, 100);
    SEND(13, 7, 100);
    SEND(14, 7, 100);
    for (int k = 0; k < 19; ++k) report_tick();
    report();
    CAN_Frame tx;
    CHECK(pop(&tx) && tx.id == 101 && tx.dlc == 8);
    RECORD(tx.data);
    CHECK(!pop(&tx));
    report_tick();
    report();
    for (int n = 0; n < 18; ++n) {
        CHECK(pop(&tx) && tx.dlc == 8);
        CHECK(tx.id == (n < 3 ? 102u : n < 12 ? 103u : 104u + n % 2));
        RECORD(tx.data);
    }
    CHECK(!pop(&tx));
    /* Only ID 103 B2 for the six finished joints changed from 127 to 255. */
    CHECK(trace == 0x1d3e8513u);
    const float levels[][3] = {{.4f,.1f,.2f},{.1f,.4f,.2f},{.1f,.2f,.4f},
                               {.1f,.1f,.1f},{0,0,0},{.9f,.2f,.3f}};
    const uint8_t bytes[] = {102,102,102,26,0,230};
    SEND(13, 0);
    SEND(14, 0);
    for (int i = 0; i < FINGER_NUM; ++i) {
        SEND(12, 1 << i, 100);
        for (size_t n = 0; n < sizeof bytes; ++n) {
            memcpy(hand_model_08.fingers[i]->controller.stalled_level, levels[n], sizeof levels[n]);
            for (int k = 0; k < 20; ++k) report_tick();
            report();
            CHECK(pop(&tx) && !pop(&tx) && tx.id == 102 && tx.data[0] == i);
            CHECK(tx.data[3] == bytes[n]);
        }
    }
    rc = check_finger_warnings();
    if (rc) return rc;

    /* Entering position mode with an invalid first point uses measured q. */
    SEND(1, 0, 1);
    SEND(2, 1);
    SEND(1, 0, 0);
    SEND(2, 1);
    CHECK(!t->queue.count);
    SEND(3, 0, 0, 0, 0, 100);
    SEND(4, 1);
    SEND(1, 0, 1);
    SEND(2, 1);
    CHECK(!t->queue_is_enabled && !t->queue.count);
    CHECK(t->end_point.pos == hand_model_08.fingers[0]->finger.cur_q[0]);
    CHECK(c->warning_code[0] & WARNING_NO_TRAJ_IN_QUEUE);
    CHECK(hand_control.status.warningFlags == HAND_WARN_FINGER);

    /* A direction reversal substitutes two backlash compensation cycles. */
    static const Finger one = {.joint_num = 1};
    static FingerController test = {.control_mode = FINGER_POS_CTRL,
        .tau_d = {100}, .bl_cycle = {2}, .bl_current = {50}};
    Hand_ComputeGoalCurrent(&one, &test);
    CHECK(test.goal_current[0] == 100.0f * 0.571428f);
    test.tau_d[0] = -100;
    Hand_ComputeGoalCurrent(&one, &test);
    CHECK(test.dir_changed[0] && test.goal_current[0] == -50 && test.bl_cntr[0] == 1);
    Hand_ComputeGoalCurrent(&one, &test);
    CHECK(test.goal_current[0] == -50 && test.bl_state[0] == BL_STATE_NORMAL);
    Hand_ComputeGoalCurrent(&one, &test);
    CHECK(test.goal_current[0] == -100.0f * 0.571428f);

    /* Out-of-range targets and unknown IDs are ignored. */
    SEND(3, 0, 255, 1);
    SEND(1, 255, 2);
    SEND(255, 1);
    CHECK(!t->queue.count && c->control_mode_buffer == FINGER_POS_CTRL);
    CHECK(hand_control.fault.source == HAND_FAULT_NONE && CAN_Queue_IsEmpty(&tx_queue));
    SEND(15, 7);
    rc = check_report_controls();
    if (rc) return rc;
    for (int i = 0; i < CAN_FIFO_SIZE; ++i)
        SEND(0, 0);
    CHECK(CAN_Queue_IsFull(&tx_queue) && app_can.health.txDropCount == 3);
    CHECK(hand_control.fault.source == HAND_FAULT_NONE && (hand_control.status.warningFlags & HAND_WARN_CAN_TX_DROP));
    SEND(15, CAN_CLEAR_HAND_WARNING);
    CHECK(!hand_control.status.warningFlags && app_can.health.txDropCount == 3);
    app_can.health.txDropCount = app_can.health.invalidFrameCount = UINT32_MAX;
    SEND(0, 0);
    CHECK(AppCan_ProcessFrame(&app_can, &(CAN_Frame){.id = CANID_PING_REQ, .dlc = 1}));
    CHECK(app_can.health.txDropCount == UINT32_MAX && app_can.health.invalidFrameCount == UINT32_MAX);
    AppCan_Init(&app_can, &hand_model_08, &hand_control.status, &tx_queue, finger_report);
    CHECK(!app_can.health.txDropCount && !app_can.health.invalidFrameCount);
    return check_finger_tuning();
}
