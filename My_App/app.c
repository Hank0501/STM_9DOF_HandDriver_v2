#include "app.h"
#include "app_port.h"
#include "app_can.h"
#include "my_can_table.h"

#include "hand_control.h"
#include "hand_xm430.h"
#include "hand_model_08.h"

#define CAN_RX_BUDGET 4u
#define CAN_TX_BUDGET 3u
#define HAND_TRY_FAST_SYNC_READ true
#define CAN_TX_STALL_US 100000u

/* App owns these objects. Keep the symbols accessible in the debugger. */
HandControlContext hand_control = {
  .model = &hand_model_08,
  .status = {.state = HAND_STATE_INITIALIZING}
};
DXL_Device myServoList[HAND_AXIS_COUNT];

CAN_Queue can_rx_queue;
CAN_Queue can_tx_queue;
AppCanContext app_can;
FingerReportControl finger_report[FINGER_NUM];

float goal_current_list[HAND_AXIS_COUNT];
volatile int time_pass;

static void halt_on_fault(void);

/* One pass of the terminal loop in main(). Never dispatch normal commands
 * or touch the DXL bus here. Even a failed notification leaves Ping usable. */
static void service_halted_can(void)
{
  AppCanHealth *health = &app_can.health;
  if (!health->started || Board_CanBusOff())
    return;
  CAN_Frame frame;
  if (health->faultEventPending && Board_CanSend()) {
    health->faultEventPending = false;
    frame = AppCan_BuildStatus(hand_control.model, &hand_control.status, true);
    (void)Board_Send(&frame);
  }
  if (Board_ReadDiagnostic(&frame) && frame.id == CANID_PING_REQ &&
      (frame.dlc == 0 || frame.dlc == 8) && Board_CanSend()) {
    frame = AppCan_BuildStatus(hand_control.model, &hand_control.status, false);
    (void)Board_Send(&frame);
  }
}

void App_Init(void)
{
  DXL_BusConfig busConfig;
  hand_control.sampleQuiet = Board_SampleBusQuiet;
  hand_control.buttonPressed = Board_ButtonStopRequested;
  hand_control.bus = Board_Init(&busConfig);
  if (!Hand_Attach(&hand_control, &busConfig, myServoList) ||
      !Hand_Prepare(&hand_control, HAND_TRY_FAST_SYNC_READ)) {
    halt_on_fault();
    return;
  }

  Hand_ApplyFeedback(hand_control.model, &hand_control.feedback, true);
  Hand_InitControllers(hand_control.model);
  AppCan_Init(&app_can, hand_control.model, &hand_control.status, &can_tx_queue, finger_report);
  CAN_Queue_Init(&can_rx_queue);
  CAN_Queue_Init(&can_tx_queue);
  if (!Board_ConfigureCAN()) {
    Hand_Fail(&hand_control, HAND_FAULT_CAN_START, DXL_OK);
    halt_on_fault();
    return;
  }
  Board_WaitStartupMs(500);

  if (Hand_CheckAndLatchFaults(&hand_control) || !Hand_Enable(&hand_control)) {
    halt_on_fault();
    return;
  }
  Board_WaitStartupMs(100);

  // Reseed position, observer and velocity history after the startup delays.
  if (!Hand_ReadInitialFeedback(&hand_control)) {
    halt_on_fault();
    return;
  }
  Hand_ApplyFeedback(hand_control.model, &hand_control.feedback, true);

  app_can.health.started = Board_StartCAN();
  if (!app_can.health.started)
  {
    Hand_Fail(&hand_control, HAND_FAULT_CAN_START, DXL_OK);
    halt_on_fault();
    return;
  }
  if (!Board_StartTimers(HAND_PERIOD_US)) {
    Hand_Fail(&hand_control, HAND_FAULT_TIMER, DXL_OK);
    halt_on_fault();
    return;
  }
  if (Hand_CheckAndLatchFaults(&hand_control)) {
    halt_on_fault();
    return;
  }
  hand_control.status.state = HAND_STATE_RUNNING;
}

void App_OnControlStart(uint32_t nowUs)
{
  hand_control.timing.scheduledUs = nowUs;
}

void App_OnControlTick(uint32_t nowUs)
{
  Hand_Tick(&hand_control, nowUs);
}

void App_OnReportTick(void)
{
  AppReport_Tick(finger_report);
}

bool App_OnCanRx(CAN_Frame *frame)
{
  return CAN_Queue_Push(&can_rx_queue, frame);
}

void App_OnCanRxFault(AppCanFaultDetail detail)
{
  if (app_can.health.faultDetail == CAN_DETAIL_NONE)
    app_can.health.faultDetail = detail;
  hand_control.pendingIrqFault = HAND_FAULT_CAN_RX;
}

/* Keep the detail of the first latched fault, even if the TX timeout is also due. */
static void fail_can_tx(AppCanFaultDetail detail)
{
  if (hand_control.fault.source != HAND_FAULT_NONE)
    return;
  app_can.health.faultDetail = detail;
  Hand_Fail(&hand_control, HAND_FAULT_CAN_TX, DXL_OK);
}

void App_Poll(void)
{
  if (hand_control.status.state == HAND_STATE_HALTED) {
    Board_PollHaltedLeds();
    service_halted_can();
    return;
  }
  if (Board_CanBusOff())
    Hand_Fail(&hand_control, HAND_FAULT_CAN_BUS_OFF, DXL_OK);
  AppCanHealth *health = &app_can.health;
  if (Board_CanRxOverrun()) {
    if (health->faultDetail == CAN_DETAIL_NONE)
      health->faultDetail = CAN_DETAIL_RX_FIFO_OVERRUN;
    Hand_Fail(&hand_control, HAND_FAULT_CAN_RX, DXL_OK);
  }
  if (Hand_CheckAndLatchFaults(&hand_control)) {
    halt_on_fault();
    return;
  }

  if (Hand_IsControlDue(&hand_control))
  {
    HandRunState previousState = hand_control.status.state;
    HandStepResult step = Hand_Step(&hand_control, goal_current_list, Hand_Compute);
    if (step == HAND_STEP_FATAL) {
      halt_on_fault();
      return;
    }
    /* The bus can recover before a complete control step restores RUNNING. */
    if (hand_control.status.state != previousState)
      Board_SetRecoveryLed(hand_control.status.state == HAND_STATE_DEGRADED);
    if (step == HAND_STEP_OK)
      time_pass = (int)(hand_control.timing.elapsedUs / 100u);
    return;
  }
  if (hand_control.dxlComm.recoveryPending) {
    /* Hold commands in the RX queue until fresh feedback is available. */
    Hand_MonitorDxlRecovery(&hand_control);
    if (Hand_CheckAndLatchFaults(&hand_control))
      halt_on_fault();
    return;
  }

  // Service bounded CAN work and yield to a tick between messages.
  CAN_Frame rx_frame;
  for (unsigned n = 0; n < CAN_RX_BUDGET && !Hand_IsControlDue(&hand_control) &&
       !Hand_CheckAndLatchFaults(&hand_control) && CAN_Queue_Pop(&can_rx_queue, &rx_frame); ++n)
  {
    if (!AppCan_ProcessFrame(&app_can, &rx_frame))
      hand_control.status.warningFlags |= HAND_WARN_CAN_TX_DROP;
  }
  for (int report = 0; report < REPORT_COUNT; ++report) {
    if (Hand_CheckAndLatchFaults(&hand_control)) {
      halt_on_fault();
      return;
    }
    if (Hand_IsControlDue(&hand_control))
      return;
    if (!AppCan_QueueReports(&app_can, (HandReportType)report))
      hand_control.status.warningFlags |= HAND_WARN_CAN_TX_DROP;
  }

  for (unsigned n = 0; n < CAN_TX_BUDGET && !Hand_IsControlDue(&hand_control) &&
       !Hand_CheckAndLatchFaults(&hand_control) && Board_CanSend(); ++n)
  {
    CAN_Frame tx_frame;
    if (!CAN_Queue_Pop(&can_tx_queue, &tx_frame))
      break;
    if (!Board_Send(&tx_frame)) {
      fail_can_tx(CAN_DETAIL_TX_SUBMIT_FAILED);
      break;
    }
    health->txWaiting = false;
  }
  if (!CAN_Queue_IsEmpty(&can_tx_queue)) {
    uint32_t now = DXL_NowUs(hand_control.bus);
    if (!health->txWaiting)
      health->txWaitStartUs = now;
    else if (now - health->txWaitStartUs >= CAN_TX_STALL_US)
      fail_can_tx(CAN_DETAIL_TX_STALLED);
    health->txWaiting = true;
  }
  if (Hand_CheckAndLatchFaults(&hand_control))
    halt_on_fault();
}

/* Called only from the foreground. Preserve the first fault before the stop
 * transactions overwrite the bus diagnostics. Restart requires a reset. */
static void halt_on_fault(void)
{
  Board_StopIO();
  /* Discard a concurrent RX indication if a different fault was latched first. */
  AppCanHealth *health = &app_can.health;
  if (hand_control.fault.source != HAND_FAULT_CAN_RX && hand_control.fault.source != HAND_FAULT_CAN_TX)
    health->faultDetail = CAN_DETAIL_NONE;
  Hand_StopOnFault(&hand_control, Board_BusQuiet);
  Board_StartHaltedLeds();
  if (!health->started)
    health->started = Board_StartDiagnosticCAN();
  if (!health->started) {
    Board_Fatal();
    return;
  }
  health->faultEventPending = true;
  service_halted_can();
}
