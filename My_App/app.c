#include "app.h"
#include "app_port.h"
#include "app_can.h"
#include "app_can_codec.h"
#include "my_can_table.h"
#include "hand_control.h"
#include "hand_xm430.h"
#include "hand_model_08.h"

#define CAN_RX_BUDGET 4u
#define CAN_TX_BUDGET 3u
#define HAND_TRY_FAST_SYNC_READ true
#define CAN_TX_STALL_US 100000u

/* App owns these objects. Keep the symbols accessible in the debugger. */
HandControlState hand_control = {.model = &hand_model_08};
DXL_Device myServoList[HAND_AXIS_COUNT];

CAN_Queue can_rx_queue;
CAN_Queue can_tx_queue;
AppCanContext app_can;
FingerReportControl finger_report[FINGER_NUM];

float goal_current_list[HAND_AXIS_COUNT];
uint16_t hand_error_code;
volatile int time_pass;

static void halt_on_fault(void);
static bool canStarted, eventPending, buttonSeen, txWaiting;
static uint32_t txWaitStart;

/* One pass of the terminal loop in main(). Never dispatch normal commands
 * or touch the DXL bus here. Even a failed notification leaves Ping usable. */
static void fault_poll(void)
{
  if (!canStarted || Board_CanBusOff())
    return;
  CAN_Frame frame;
  if (eventPending && Board_CanSend()) {
    eventPending = false;
    frame = AppCan_EncodeStatus(hand_control.status, true);
    (void)Board_Send(&frame);
  }
  if (Board_ReadDiagnostic(&frame) && frame.id == CANID_PING_REQ &&
      (frame.dlc == 0 || frame.dlc == 8) && Board_CanSend()) {
    frame = AppCan_EncodeStatus(hand_control.status, false);
    (void)Board_Send(&frame);
  }
}

void App_Init(void)
{
  DXL_BusConfig busConfig;
  hand_control.status.state = HAND_STATE_INITIALIZING;
  hand_control.sampleQuiet = Board_SampleBusQuiet;
  hand_control.bus = Board_Init(&busConfig);
  if (!Hand_Attach(&hand_control, &busConfig, myServoList) ||
      !Hand_Prepare(&hand_control, HAND_TRY_FAST_SYNC_READ)) {
    halt_on_fault();
    return;
  }

  Hand_ApplyFeedback(hand_control.model, &hand_control.feedback, true);
  Hand_InitControllers(hand_control.model);
  AppCan_Init(&app_can, hand_control.model, &can_tx_queue, finger_report);
  app_can.status = &hand_control.status;
  CAN_Queue_Init(&can_rx_queue);
  CAN_Queue_Init(&can_tx_queue);
  if (!Board_ConfigureCAN()) {
    Hand_Fail(&hand_control, HAND_FAULT_CAN_START, DXL_OK);
    halt_on_fault();
    return;
  }
  Board_DelayMs(500);

  if (!Hand_Enable(&hand_control)) {
    halt_on_fault();
    return;
  }
  Board_DelayMs(100);

  // Reseed position, observer and velocity history after the startup delays.
  if (!Hand_ReadInitialFeedback(&hand_control)) {
    halt_on_fault();
    return;
  }
  Hand_ApplyFeedback(hand_control.model, &hand_control.feedback, true);

  canStarted = Board_StartCAN();
  if (!canStarted)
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
  hand_control.status.state = HAND_STATE_RUNNING;
}

void App_OnControlStart(uint32_t nowUs)
{
  hand_control.scheduledUs = nowUs;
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

void App_OnCanRxFault(void)
{
  hand_control.pendingIrqFault = HAND_FAULT_CAN_RX;
}

void App_Poll(void)
{
  if (hand_control.status.state == HAND_STATE_HALTED) {
    fault_poll();
    return;
  }
  if (Board_CanBusOff())
    Hand_Fail(&hand_control, HAND_FAULT_CAN_BUS_OFF, DXL_OK);
  if (Board_CanRxOverrun())
    Hand_Fail(&hand_control, HAND_FAULT_CAN_RX, DXL_OK);
  if (Hand_PollFaults(&hand_control)) {
    halt_on_fault();
    return;
  }

  // Retain the existing button status indication (the input is noisy).
  if (!buttonSeen && Board_ButtonPressed()) {
    buttonSeen = true;
    hand_error_code |= ERR_EXCEPTION_BUTTON_PRESSED;
    hand_control.status.warningFlags |= HAND_WARN_BUTTON;
  }

  if (hand_control.sequence != hand_control.consumed)
  {
    HandStepResult step = Hand_Step(&hand_control, goal_current_list, Hand_Compute);
    if (step == HAND_STEP_FATAL)
      halt_on_fault();
    else if (step == HAND_STEP_OK)
      time_pass = (int)(hand_control.elapsedUs / 100u);
    return;
  }
  if (hand_control.comm.pending) {
    /* Hold commands in the RX queue until fresh feedback is available. */
    Hand_ObserveRecovery(&hand_control);
    if (Hand_PollFaults(&hand_control))
      halt_on_fault();
    return;
  }

  // Service bounded CAN work and yield to a tick between messages.
  CAN_Frame rx_frame;
  for (unsigned n = 0; n < CAN_RX_BUDGET && hand_control.sequence == hand_control.consumed &&
       !Hand_PollFaults(&hand_control) && CAN_Queue_Pop(&can_rx_queue, &rx_frame); ++n)
  {
    if (!AppCan_ProcessFrame(&app_can, &rx_frame))
      hand_control.status.warningFlags |= HAND_WARN_CAN_TX_DROP;
  }
  for (int report = 0; report < REPORT_COUNT; ++report) {
    if (hand_control.sequence != hand_control.consumed || Hand_PollFaults(&hand_control))
      return;
    if (!AppCan_QueueReports(&app_can, (HandReportType)report))
      hand_control.status.warningFlags |= HAND_WARN_CAN_TX_DROP;
  }

  for (unsigned n = 0; n < CAN_TX_BUDGET && hand_control.sequence == hand_control.consumed &&
       !Hand_PollFaults(&hand_control) && Board_CanSend(); ++n)
  {
    CAN_Frame tx_frame;
    if (!CAN_Queue_Pop(&can_tx_queue, &tx_frame))
      break;
    if (!Board_Send(&tx_frame)) {
      Hand_Fail(&hand_control, HAND_FAULT_CAN_TX, DXL_OK);
      break;
    }
    txWaiting = false;
  }
  if (!CAN_Queue_IsEmpty(&can_tx_queue)) {
    uint32_t now = DXL_NowUs(hand_control.bus);
    if (!txWaiting)
      txWaitStart = now;
    else if (now - txWaitStart >= CAN_TX_STALL_US)
      Hand_Fail(&hand_control, HAND_FAULT_CAN_TX, DXL_OK);
    txWaiting = true;
  }
  if (Hand_PollFaults(&hand_control))
    halt_on_fault();
}

/* Called only from the foreground. Preserve the first fault before the stop
 * transactions overwrite the bus diagnostics. Restart requires a reset. */
static void halt_on_fault(void)
{
  Board_StopIO();
  Hand_StopOnFault(&hand_control, &hand_error_code, Board_BusQuiet);
  if (!canStarted)
    canStarted = Board_StartDiagnosticCAN();
  if (!canStarted) {
    Board_Fatal();
    return;
  }
  eventPending = true;
  fault_poll();
}
