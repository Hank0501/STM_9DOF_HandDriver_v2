/* Real foreground, hand, CAN queues, controllers and DXL protocol. Only the
 * board and the nine devices are replaced, including a tick during CAN TX. */
#include "app.h"
#include "app_can.h"
#include "app_port.h"
#include "hand_control.h"
#include "fake_servos.h"
#include "hand_model_08.h"
#include "my_can_table.h"

/* Inspect the same objects a debugger sees, without exposing them in app.h. */
extern HandControlContext hand_control;
extern AppCanContext app_can;
extern CAN_Queue can_tx_queue;
extern FingerReportControl finger_report[FINGER_NUM];
static uint32_t scheduledUs;
static unsigned stage, sent;
static bool injectTick, rejectTx, button, mailboxBusy;
static uint32_t lastId;
static CAN_Frame diagFrame, lastFrame;
static bool haveFrame, bootFault, diagnosticStarted, busOff, rxOverrun;
static unsigned quietCalls;
static unsigned recoveryLedWrites, haltedLedWrites, haltedLedPolls;
static bool recoveryLedOn;
static unsigned expectedStopStage = 6;
static uint16_t expectedEnabled = HAND_ALL_AXES;
static unsigned buttonSamples;

static void tick(void)
{
    scheduledUs += HAND_PERIOD_US;
    f.now = scheduledUs;
    App_OnControlTick(f.now);
}

static void check_current(const uint8_t *tx, uint16_t size)
{
    /* After bus recovery, PD11 must stay on through the first fresh write. */
    if (recoveryLedOn != (hand_control.status.state == HAND_STATE_DEGRADED))
        f.orderingFault = true;
    if (!readDone || size != 41 || tx[4] != 254 || dxl_u16(tx + 10) != 2 ||
        dxl_u16(tx + 39) != updateCRC(0, tx, 39))
        f.orderingFault = true;
    /* All axes are idle in both cycles. Check every ID and both current bytes. */
    for (int i = 0; i < 9; ++i)
        if (tx[12 + 3*i] != i+1 || dxl_u16(tx + 13 + 3*i) != 0)
            f.orderingFault = true;
    readDone = false;
}

DXL_Bus *Board_Init(DXL_BusConfig *config)
{
    stage = 1;
    *config = servo_config();
    return &f.bus;
}

/* Observe the simulated devices through their registers, not App internals. */
static uint16_t enabled_mask(void)
{
    uint16_t mask = 0;
    for (unsigned i = 0; i < HAND_AXIS_COUNT; ++i)
        if (torque[i + 1])
            mask |= (uint16_t)(1u << i);
    return mask;
}

bool Board_ConfigureCAN(void)
{
    if (stage != 1 || fastReads != 2 || enabled_mask())
        f.orderingFault = true;
    stage = 2;
    return true;
}

void Board_WaitStartupMs(uint32_t ms)
{
    if (stage == 2 && ms == 500 && enabled_mask() == 0)
        stage = 3;
    else if (stage == 3 && ms == 100 && enabled_mask() == 511 && fastReads == 2)
        stage = 4;
    else
        f.orderingFault = true;
#ifdef TEST_BUTTON_WAIT
    if (ms == TEST_BUTTON_WAIT)
        button = true;
#endif
}

bool Board_StartCAN(void)
{
    if (stage != 4 || fastReads != 3)
        f.orderingFault = true;
    stage = 5;
    return true;
}

bool Board_StartTimers(uint32_t controlPeriodUs)
{
    if (stage != 5 || controlPeriodUs != HAND_PERIOD_US)
        f.orderingFault = true;
    stage = 6;
    scheduledUs = f.now;
    App_OnControlStart(scheduledUs);
    return true;
}

bool Board_ButtonPressed(void)
{
    ++buttonSamples;
#ifdef TEST_BUTTON_ENABLE
    if (stage == 3 && enabled_mask() == 7)
        button = true;
#endif
    return button;
}
bool Board_CanBusOff(void) { return busOff; }
bool Board_CanRxOverrun(void) { return rxOverrun; }
bool Board_SampleBusQuiet(void) { return true; }
bool Board_StartDiagnosticCAN(void)
{
    if (haltedLedWrites != 1)
        f.orderingFault = true;
    diagnosticStarted = true;
    return true;
}
bool Board_ReadDiagnostic(CAN_Frame *frame)
{
    if (!haveFrame) return false;
    haveFrame = false;
    *frame = diagFrame;
    return true;
}
bool Board_CanSend(void) { return !mailboxBusy; }
bool Board_BusQuiet(void) { ++quietCalls; return true; }

bool Board_Send(CAN_Frame *frame)
{
    if (frame->dlc != 8 || (stage != 6 && stage != 7))
        f.orderingFault = true;
    if (stage == 7 && haltedLedWrites != 1)
        f.orderingFault = true;
    if (stage == 7 && expectedStopStage == 6 && (zeroWrites != 1 || hand_control.stop.zeroCurrentMask != 511))
        f.orderingFault = true;
    lastFrame = *frame;
    ++sent;
    lastId = frame->id;
    if (injectTick) {
        injectTick = false;
        tick();
    }
    return !rejectTx;
}

void Board_StopIO(void)
{
    if (stage != expectedStopStage || stops || enabled_mask() != expectedEnabled ||
        hand_control.status.state != HAND_STATE_STOPPING)
        f.orderingFault = true;
    stage = 7;
    stoppingHand = true;
}

void Board_SetRecoveryLed(bool on)
{
    if (hand_control.status.state != (on ? HAND_STATE_DEGRADED : HAND_STATE_RUNNING) || on == recoveryLedOn)
        f.orderingFault = true;
    recoveryLedOn = on;
    ++recoveryLedWrites;
}

void Board_StartHaltedLeds(void)
{
    if (stage != 7 || hand_control.status.state != HAND_STATE_HALTED || haltedLedWrites)
        f.orderingFault = true;
    ++haltedLedWrites;
}

void Board_PollHaltedLeds(void)
{
    if (hand_control.status.state != HAND_STATE_HALTED || haltedLedWrites != 1)
        f.orderingFault = true;
    ++haltedLedPolls;
}

void Board_Fatal(void)
{
    if (stage != 7 || stops != 1 || enabled_mask() != 0)
        f.orderingFault = true;
    stage = 8;
}

#if defined(TEST_BUTTON_BOOT) || defined(TEST_BUTTON_ENABLE) || defined(TEST_BUTTON_WAIT) || \
    defined(TEST_BUTTON_RUNNING) || defined(TEST_BUTTON_DEGRADED)
static int check_button_stop(uint8_t warnings)
{
    bool startup = expectedStopStage != 6;
    uint16_t flags = startup ? 0x01ff : 0x0e00;
    const uint8_t expected[8] = {3, 1, 6, warnings, 0, 0, (uint8_t)flags, (uint8_t)(flags >> 8)};
    CHECK(stage == 7 && !f.orderingFault && diagnosticStarted == startup);
    CHECK(hand_control.status.state == HAND_STATE_HALTED && haltedLedWrites == 1);
    CHECK(hand_control.fault.source == HAND_FAULT_BUTTON && hand_control.fault.dxlResult == DXL_OK);
    CHECK(hand_control.status.errorCode == HAND_ERROR_BUTTON && hand_control.status.warningFlags == warnings);
    CHECK(stops == (unsigned)startup && zeroWrites == (unsigned)!startup);
    CHECK(enabled_mask() == (startup ? 0 : HAND_ALL_AXES));
    CHECK(sent == 1 && lastId == CANID_HAND_ERROR_RESP && !memcmp(lastFrame.data, expected, 8));
    uint32_t transactions = f.txCalls;
    button = false;
    diagFrame = (CAN_Frame){CANID_CLEAR_WARNING, 1, {CAN_CLEAR_HAND_WARNING}};
    haveFrame = true;
    tick();
    App_Poll();
    CHECK(!haveFrame && sent == 1 && hand_control.status.state == HAND_STATE_HALTED);
    button = true;
    diagFrame = (CAN_Frame){CANID_PING_REQ, 0, {0}};
    haveFrame = true;
    App_Poll();
    CHECK(sent == 2 && lastId == CANID_PING_RESP && !memcmp(lastFrame.data, expected, 8));
    CHECK(f.txCalls == transactions && haltedLedWrites == 1 && !f.orderingFault);
    CHECK(haltedLedPolls == 2);
    return 0;
}
#endif

int main(void)
{
#ifdef TEST_BUTTON_MONITOR
    CHECK(APP_BUTTON_ESTOP_ENABLE == 0);
    button = true; /* Held from reset through normal control and a TX fault. */
#elif defined(TEST_BOOT_FAULT)
    bootFault = true;
    missing = 4;
    mailboxBusy = true;
    expectedStopStage = 1;
    expectedEnabled = 0;
#elif defined(TEST_BUTTON_BOOT)
    button = true;
    expectedStopStage = 1;
    expectedEnabled = 0;
#elif defined(TEST_BUTTON_WAIT)
    expectedStopStage = TEST_BUTTON_WAIT == 500 ? 3 : 4;
    expectedEnabled = TEST_BUTTON_WAIT == 500 ? 0 : HAND_ALL_AXES;
#elif defined(TEST_BUTTON_ENABLE)
    expectedStopStage = 3;
    expectedEnabled = 7;
#endif
    CHECK(hand_control.status.state == HAND_STATE_INITIALIZING);
    AppCanHealth *health = &app_can.health;
    CHECK(!health->started && !health->faultEventPending);
    App_Init();
#if defined(TEST_BUTTON_BOOT) || defined(TEST_BUTTON_ENABLE) || defined(TEST_BUTTON_WAIT)
    CHECK(!writes && fastReads == (expectedStopStage == 1 ? 0u : 2u));
    return check_button_stop(0);
#endif
    if (bootFault) {
        CHECK(stage == 7 && !f.orderingFault && diagnosticStarted && !sent);
        CHECK(haltedLedWrites == 1 && !recoveryLedWrites);
        CHECK(health->started && health->faultEventPending && health->faultDetail == CAN_DETAIL_NONE);
        CHECK(hand_control.status.state == HAND_STATE_HALTED && hand_control.startupMotorId == 4);
        CHECK(!zeroWrites && !writes && stops == 1 && hand_control.stop.torqueOffMask == 503);
        mailboxBusy = false;
        App_Poll();
        CHECK(sent == 1 && lastId == 100 && dxl_u16(lastFrame.data+1) == HAND_ERROR_SERVO_INIT);
        CHECK(!health->faultEventPending);
        CHECK(dxl_u16(lastFrame.data+6) == 503 && lastFrame.data[5] == 7);
        diagFrame = (CAN_Frame){0, 0, {0}};
        haveFrame = true;
        App_Poll();
        CHECK(sent == 2 && lastId == 101 && !writes && !f.orderingFault);
        return 0;
    }
    CHECK(stage == 6 && !f.orderingFault && !standardReads && !settingWrites);
    CHECK(health->started && !health->faultEventPending && !health->txWaiting);
    CHECK(!health->txDropCount && !health->invalidFrameCount && health->faultDetail == CAN_DETAIL_NONE);
    CHECK(hand_control.status.state == HAND_STATE_RUNNING && enabled_mask() == 511);
    CHECK(hand_control.status.errorCode == HAND_ERROR_NONE && !hand_control.status.warningFlags);
#ifdef TEST_BUTTON_MONITOR
    CHECK(button && buttonSamples);
    buttonSamples = 0;
#endif
    CHECK(app_can.status == &hand_control.status);
    CHECK(hand_control.model == &hand_model_08 && app_can.model == hand_control.model);
    CHECK(app_can.tx_queue == &can_tx_queue && app_can.reports == finger_report);
    CAN_Frame ping = {CANID_PING_REQ, 8, {0}};
#ifdef TEST_BUTTON_RUNNING
    CHECK(App_OnCanRx(&ping));
    tick();
    button = true;
    App_Poll();
    CHECK(!writes && fastReads == 3); /* No normal read or Ping response before the stop. */
    return check_button_stop(0);
#elif defined(TEST_BUTTON_DEGRADED)
    /* Recovery requires a previous successful output that is safe to hold. */
    tick();
    App_Poll();
    CHECK(writes == 1 && hand_control.dxlComm.previousAllowed);
    corrupt = true;
    tick();
    App_Poll();
    CHECK(hand_control.status.state == HAND_STATE_DEGRADED && hand_control.dxlComm.recoveryPending);
    corrupt = false;
    button = true;
    App_Poll();
    CHECK(!hand_control.dxlComm.recoveryCount && fastReads == 5 && writes == 1);
    return check_button_stop(HAND_WARN_DXL_CRC);
#endif
    /* Mode markers at slots 4 and 5 distinguish the per-poll RX budget. */
    CAN_Frame marker = {CANID_FINGER_MODE, 8, {0, FINGER_POS_CTRL}};
    for (unsigned i = 0; i < 3; ++i)
        CHECK(App_OnCanRx(&ping));
    CHECK(App_OnCanRx(&marker));
    marker.data[0] = 1;
    CHECK(App_OnCanRx(&marker));
    CHECK(App_OnCanRx(&ping));
    CHECK(App_OnCanRx(&ping));
    tick();
    App_Poll();
    CHECK(writes == 1 && !sent);
#ifdef TEST_BUTTON_MONITOR
    CHECK(buttonSamples && hand_control.status.state == HAND_STATE_RUNNING);
    CHECK(hand_control.fault.source == HAND_FAULT_NONE && !hand_control.status.warningFlags);
#endif
    CHECK(hand_model_08.fingers[0]->controller.control_mode_buffer == FINGER_IDLE);
    mailboxBusy = true;
    App_Poll();
    CHECK(!sent && hand_model_08.fingers[0]->controller.control_mode_buffer == FINGER_POS_CTRL);
    CHECK(health->txWaiting && health->txWaitStartUs == f.now);
    CHECK(hand_model_08.fingers[1]->controller.control_mode_buffer == FINGER_IDLE);
    /* All five Pongs are now eligible. Only three can leave in this poll. */
    mailboxBusy = false;
    App_Poll();
    CHECK(sent == 3 && lastId == CANID_PING_RESP);
    CHECK(hand_model_08.fingers[1]->controller.control_mode_buffer == FINGER_POS_CTRL);
    injectTick = true;
    App_Poll();
    CHECK(sent == 4 && writes == 1);
    CHECK(health->txWaiting && health->txWaitStartUs == f.now);
    App_Poll();
    CHECK(writes == 2 && sent == 4);
    App_Poll();
    CHECK(sent == 5 && !f.orderingFault);
    CHECK(!recoveryLedWrites && !haltedLedWrites);
    CHECK(!health->txWaiting);
#if defined(TEST_CAN_PRESSURE)
    mailboxBusy = true;
    for (unsigned i = 0; i < CAN_FIFO_SIZE - 1; ++i)
        CHECK(CAN_Queue_Push(&can_tx_queue, &ping));
    CHECK(App_OnCanRx(&ping));
    App_Poll();
    CHECK(hand_control.status.warningFlags == HAND_WARN_CAN_TX_DROP && hand_control.fault.source == HAND_FAULT_NONE);
    CHECK(health->txDropCount == 1 && health->txWaiting && health->faultDetail == CAN_DETAIL_NONE);
    uint32_t waitStartUs = health->txWaitStartUs;
    CHECK(sent == 5 && !stops && !zeroWrites);
    for (unsigned i = 0; i < 60; ++i) {
        tick();
        App_Poll();
        bool stalled = f.now - waitStartUs >= 100000u;
        App_Poll();
        CHECK((health->faultDetail == CAN_DETAIL_TX_STALLED) == stalled);
    }
    CHECK(hand_control.status.errorCode == HAND_ERROR_CAN_TX && sent == 5 && zeroWrites == 1);
    CHECK(health->txWaitStartUs == waitStartUs && health->faultDetail == CAN_DETAIL_TX_STALLED);
    CHECK(health->faultEventPending && health->txDropCount == 1);
    mailboxBusy = false;
    App_Poll();
    CHECK(sent == 6 && lastId == 100 && CAN_Queue_IsFull(&can_tx_queue));
    CHECK(!health->faultEventPending && health->txDropCount == 1);
    CHECK(lastFrame.data[3] == HAND_WARN_CAN_TX_DROP && !f.orderingFault);
    return 0;
#elif defined(TEST_BUS_OFF)
    busOff = true;
    App_OnCanRxFault(CAN_DETAIL_RX_READ_FAILED); /* Bus-off is latched before polling IRQs. */
    tick();
    App_Poll();
    CHECK(writes == 2 && zeroWrites == 1 && sent == 5 && hand_control.status.state == HAND_STATE_HALTED);
    CHECK(hand_control.status.errorCode == HAND_ERROR_CAN_BUS_OFF && !f.orderingFault);
    CHECK(haltedLedWrites == 1 && !recoveryLedWrites);
    CHECK(health->faultDetail == CAN_DETAIL_NONE && health->faultEventPending);
    App_Poll();
    CHECK(haltedLedPolls == 1 && haltedLedWrites == 1 && sent == 5 && !f.orderingFault);
    return 0;
#elif defined(TEST_CAN_RX_IRQ) || defined(TEST_CAN_RX_OVERRUN)
#ifdef TEST_CAN_RX_IRQ
    AppCanFaultDetail expectedDetail = TEST_CAN_RX_IRQ;
    App_OnCanRxFault(expectedDetail);
    CHECK(hand_control.pendingIrqFault == HAND_FAULT_CAN_RX && hand_control.fault.source == HAND_FAULT_NONE);
    CHECK(health->faultDetail == expectedDetail);
    /* A subsequent overrun must not replace the first RX detail. */
    rxOverrun = expectedDetail == CAN_DETAIL_RX_QUEUE_FULL;
#else
    AppCanFaultDetail expectedDetail = CAN_DETAIL_RX_FIFO_OVERRUN;
    rxOverrun = true;
#endif
    App_Poll();
    CHECK(hand_control.status.state == HAND_STATE_HALTED && hand_control.fault.source == HAND_FAULT_CAN_RX);
    CHECK(hand_control.status.errorCode == HAND_ERROR_CAN_RX && health->faultDetail == expectedDetail);
    CHECK(!hand_control.dxlComm.totalReadErrors && !hand_control.dxlComm.recoveryPending);
    CHECK(!health->txDropCount && !health->invalidFrameCount && !f.orderingFault);
    CHECK(lastId == CANID_HAND_ERROR_RESP && dxl_u16(lastFrame.data+1) == 0x0501 && !lastFrame.data[5]);
    return 0;
#elif defined(TEST_FIRST_CRC)
    corrupt = true;
    tick();
    App_Poll();
    CHECK(writes == 2 && !hand_control.dxlComm.recoveryPending && zeroWrites == 1);
    CHECK(haltedLedWrites == 1 && !recoveryLedWrites);
    CHECK(health->faultDetail == CAN_DETAIL_NONE);
    CHECK(lastId == CANID_HAND_ERROR_RESP && lastFrame.data[0] == HAND_STATE_HALTED);
    CHECK(dxl_u16(lastFrame.data+1) == HAND_ERROR_SERVO_READ && lastFrame.data[5] == 13);
    CHECK(hand_control.stop.zeroCurrentMask == HAND_ALL_AXES && !f.orderingFault);
    return 0;
#elif defined(TEST_CRC_RECOVERY)
    {
        corrupt = true;
        tick();
        App_Poll();
        CHECK(hand_control.dxlComm.recoveryPending && !quietCalls && writes == 2);
        CHECK(recoveryLedOn && recoveryLedWrites == 1 && !haltedLedWrites);
        CHECK(App_OnCanRx(&ping));
        f.now += 500;
        App_Poll();
        CHECK(sent == 5 && hand_control.dxlComm.quietUs >= 500);
        CHECK(recoveryLedOn && recoveryLedWrites == 1 && !haltedLedWrites);
        corrupt = false;
        tick();
        App_Poll();
        CHECK(writes == 3 && hand_control.dxlComm.recoveryCount == 1 && !quietCalls);
        CHECK(!recoveryLedOn && recoveryLedWrites == 2 && !haltedLedWrites);
        App_Poll();
        CHECK(sent == 6 && lastId == 101 && lastFrame.data[3] == 9 && lastFrame.data[0] == 0);
        corrupt = true;
        tick();
        App_Poll();
        CHECK(hand_control.dxlComm.recoveryPending && writes == 3 && !quietCalls);
        CHECK(recoveryLedOn && recoveryLedWrites == 3 && !haltedLedWrites);
        tick();
        App_Poll();
        HandErrorCode expected = HAND_ERROR_DXL_CONSECUTIVE;
        if (HAND_DXL_MAX_CONSECUTIVE_ERRORS == 2) {
            CHECK(hand_control.dxlComm.recoveryPending && hand_control.dxlComm.consecutiveErrors == 2);
            CHECK(recoveryLedOn && recoveryLedWrites == 3 && !haltedLedWrites);
            CHECK(writes == 3 && sent == 6 && !zeroWrites && !quietCalls);
            /* Two missed reads leave too little time for the next tick.
             * Poll at the age boundary without injecting a third error. */
            f.now = hand_control.dxlComm.lastValidFeedbackUs + HAND_DXL_MAX_STALE_US;
            App_Poll();
            expected = HAND_ERROR_DXL_STALE;
        }
        CHECK(lastId == 100 && lastFrame.data[0] == HAND_STATE_HALTED && lastFrame.data[5] == 13);
        CHECK(dxl_u16(lastFrame.data+1) == expected && lastFrame.data[3] == 9);
        /* A fatal step or stale feedback goes straight to all LEDs on. */
        CHECK(haltedLedWrites == 1 && recoveryLedOn && recoveryLedWrites == 3);
        CHECK(sent == 7 && writes == 3 && zeroWrites == 1 && quietCalls == 1 && !f.orderingFault);
        CHECK(hand_control.dxlComm.windowErrors == 3 && hand_control.stop.zeroCurrentMask == 511);
        return 0;
    }
#endif

    CAN_Frame sub = {CANID_SETTING_RESP_FINGER_STATE, 8, {1, 100}};
    CHECK(App_OnCanRx(&sub));
    App_Poll();
    for (unsigned i = 0; i < 19; ++i)
        App_OnReportTick();
    App_Poll();
    CHECK(sent == 5);
    CHECK(finger_report[0].finger_state.tick_count == 19);
    CHECK(!finger_report[0].joint_state.enabled && !finger_report[1].finger_state.enabled);
    App_OnReportTick();
    App_Poll();
    CHECK(finger_report[0].finger_state.tick_count == 0);
    CHECK(sent == 6 && lastId == CANID_FINGER_STATE_RESP);
    CHECK(!hand_control.status.warningFlags);
    CHECK(!stops && enabled_mask() == 511);
    CHECK(!lastFrame.data[5] && !lastFrame.data[6] && !lastFrame.data[7]);
    CAN_Frame clear = {CANID_CLEAR_WARNING, 1, {CAN_CLEAR_HAND_WARNING}};
    CHECK(App_OnCanRx(&clear));
    App_Poll();
    CHECK(!hand_control.status.warningFlags);
    marker.dlc = 1;
    CHECK(App_OnCanRx(&marker));
    App_Poll();
    CHECK(hand_control.status.warningFlags == HAND_WARN_CAN_INVALID);
    CHECK(health->invalidFrameCount == 1);
    CHECK(App_OnCanRx(&clear));
    App_Poll();
    CHECK(!hand_control.status.warningFlags && health->invalidFrameCount == 1);
    /* Trigger the buffered index mode with no trajectory, before any Ping. */
    CAN_Frame enable = {CANID_JOINT_POS_CMD_ENABLE, 1, {2}};
    CAN_Frame trigger = {CANID_FINGER_MODE_TRIG, 1, {2}};
    CHECK(App_OnCanRx(&enable) && App_OnCanRx(&trigger));
    App_Poll();
    CHECK(hand_model_08.fingers[1]->controller.warning_code[2] == WARNING_NO_TRAJ_IN_QUEUE);
    CHECK(hand_control.status.warningFlags == HAND_WARN_FINGER);
    rejectTx = true;
    CHECK(App_OnCanRx(&ping));
    App_Poll();
    CHECK(sent == 8 && !stops && hand_control.fault.source == HAND_FAULT_CAN_TX);
    CHECK(health->faultDetail == CAN_DETAIL_TX_SUBMIT_FAILED && !health->faultEventPending);
    CHECK(!health->txDropCount);
    CHECK(hand_control.status.warningFlags == HAND_WARN_FINGER);
    CHECK(dxl_u16(lastFrame.data+3) == hand_control.status.warningFlags);
    CHECK(!lastFrame.data[5]);
    CHECK(lastId == CANID_HAND_ERROR_RESP && lastFrame.data[0] == HAND_STATE_HALTED);
    CHECK(dxl_u16(lastFrame.data+1) == HAND_ERROR_CAN_TX && dxl_u16(lastFrame.data+6) == 0x0e00);
    CHECK(stage == 7 && hand_control.status.state == HAND_STATE_HALTED && enabled_mask() == 511);
    CHECK(zeroWrites == 1 && !f.orderingFault);
    CAN_Frame event = lastFrame;
    button = true; /* A later press must not replace the original TX fault. */
    rejectTx = false; /* ID 100 was lost, the master can query repeatedly. */
    for (uint32_t id = 1; id <= 15; ++id) {
        diagFrame = (CAN_Frame){id, 8, {7,2,3,4,5,6,7,8}};
        haveFrame = true;
        App_Poll();
    }
    tick();
    CHECK(App_OnCanRx(&marker));
    diagFrame = (CAN_Frame){0, 1, {0}};
    haveFrame = true;
    App_Poll();
    CHECK(sent == 8 && writes == 2);
    for (unsigned i = 0; i < 2; ++i) {
        diagFrame = (CAN_Frame){0, i ? 8 : 0, {0}};
        haveFrame = true;
        App_Poll();
        CHECK(lastId == CANID_PING_RESP && !memcmp(lastFrame.data, event.data, 8));
        CHECK(dxl_u16(lastFrame.data+3) == hand_control.status.warningFlags);
    }
    CHECK(sent == 10 && writes == 2 && zeroWrites == 1 && !stops && !f.orderingFault);
    CHECK(haltedLedWrites == 1 && !recoveryLedWrites);
    CHECK(health->faultDetail == CAN_DETAIL_TX_SUBMIT_FAILED && health->invalidFrameCount == 1);
    CHECK(enabled_mask() == 511 && hand_control.fault.source == HAND_FAULT_CAN_TX);
    return 0;
}
