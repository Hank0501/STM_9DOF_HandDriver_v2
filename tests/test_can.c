/* Exercise the real main.c board services and callbacks with RAM-backed timers. */
#include "app.h"
#include "app_port.h"
#include "dxl_port_stm32.h"
#include "can.h"
#include "tim.h"
#include "usart.h"

#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
CAN_HandleTypeDef hcan1;
TIM_HandleTypeDef htim2, htim6, htim7, htim13;
UART_HandleTypeDef huart6;
static TIM_TypeDef timer2, timer6, timer7;
static CAN_TypeDef canRegs;
static USART_TypeDef uartRegs;
static DMA_HandleTypeDef rxDMA, txDMA;
static DMA_Stream_TypeDef rxStream, txStream;
static bool remote, aborted;
static DXL_Bus *servo;
static uint32_t origin, tick, uartError;
static unsigned reportTicks, txComplete, rxStopped, rxFaults, timerStage;
static AppCanFaultDetail rxDetail;
static bool rejectRx;
static CAN_Queue queue;
static CAN_FilterTypeDef filter;
static CAN_TxHeaderTypeDef header;
static unsigned available, notifications;
static bool started, failed;
static uint32_t nowMs, pressMs;
static unsigned delayCalls;
extern volatile bool exc_btn_isPressed;
static uint8_t payload[8];
static unsigned ledWriteCount, ledToggleCount;
static struct {
    uint16_t pins;
    GPIO_PinState level;
} ledWrites[3];

void App_OnControlStart(uint32_t nowUs) { origin = nowUs; }
void App_OnControlTick(uint32_t nowUs) { tick = nowUs; }
void App_OnReportTick(void) { ++reportTicks; }
bool App_OnCanRx(CAN_Frame *frame) { return CAN_Queue_Push(&queue, frame); }
void App_OnCanRxFault(AppCanFaultDetail detail) { ++rxFaults; rxDetail = detail; }

void DXL_OnTxComplete(DXL_Bus *bus)
{
    if (bus != servo) failed = true;
    ++txComplete;
}

void DXL_OnUartError(DXL_Bus *bus, uint32_t error)
{
    if (bus != servo) failed = true;
    uartError = error;
}

void DXL_OnRxStopped(DXL_Bus *bus)
{
    if (bus != servo) failed = true;
    ++rxStopped;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState level)
{
    if (port != GPIOD || ledWriteCount >= 3) {
        failed = true;
        return;
    }
    ledWrites[ledWriteCount].pins = pins;
    ledWrites[ledWriteCount].level = level;
    ++ledWriteCount;
}

void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pins)
{
    if (port != GPIOD || pins != (GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14))
        failed = true;
    ++ledToggleCount;
}

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *config)
{
    (void)port;
    (void)config;
    /* Only the terminal Error_Handler path reconfigures LED outputs. */
    failed = true;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    if (port != GPIOA || pin != GPIO_PIN_0) failed = true;
    return nowMs == pressMs ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

HAL_TickFreqTypeDef HAL_GetTickFreq(void) { return HAL_TICK_FREQ_1KHZ; }
uint32_t HAL_GetTick(void) { return nowMs++; }

void HAL_Delay(uint32_t ms)
{
    if (ms != (delayCalls == 0 ? 500u : 100u))
        failed = true;
    ++delayCalls;
    HAL_GPIO_EXTI_Callback(GPIO_PIN_0); /* An edge during the blocking delay. */
    nowMs += ms;
}

HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *timer)
{
    if (timer == &htim2 && timerStage == 0)
        timerStage = 1;
    else if (timer == &htim13 && timerStage == 2)
        timerStage = 3;
    else
        return HAL_ERROR;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *timer)
{
    if (timer == &htim7 && timerStage == 1)
        timerStage = 2;
    else if (timer == &htim6 && timerStage == 3 && origin == 123 && !timer6.CNT)
        timerStage = 4;
    else
        return HAL_ERROR;
    timer->Instance->DIER |= TIM_IT_UPDATE;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *can, const CAN_FilterTypeDef *value)
{
    filter = *value;
    return can == &hcan1 ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *can)
{
    started = can == &hcan1;
    return started ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t boxes)
{
    aborted = can == &hcan1 && boxes == 7;
    return HAL_OK;
}

DXL_BusState DXL_GetBusState(const DXL_Bus *bus)
{
    return (DXL_BusState){.stopping = bus->stopping};
}

HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *can, uint32_t flags)
{
    if (can != &hcan1 || !started) return HAL_ERROR;
    notifications |= flags;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef *can, uint32_t flags)
{
    if (can != &hcan1) return HAL_ERROR;
    notifications &= ~flags;
    return HAL_OK;
}

uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef *can, uint32_t fifo)
{
    return can == &hcan1 && fifo == CAN_RX_FIFO0 ? available : 0;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo,
                                       CAN_RxHeaderTypeDef *h, uint8_t *data)
{
    if (rejectRx || can != &hcan1 || fifo != CAN_RX_FIFO0 || !available) return HAL_ERROR;
    h->IDE = available == 2 ? CAN_ID_EXT : CAN_ID_STD;
    h->RTR = remote ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    h->StdId = available;
    h->ExtId = 0x12345;
    h->DLC = 8;
    memset(data, available--, 8);
    return HAL_OK;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *can)
{
    return can == &hcan1;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *h,
                                       const uint8_t *data, uint32_t *mailbox)
{
    *mailbox = 0;
    header = *h;
    memcpy(payload, data, 8);
    return can == &hcan1 ? HAL_OK : HAL_ERROR;
}

int main(void)
{
    CAN_Queue_Init(&queue);
    hcan1.Instance = &canRegs;
    huart6.Instance = &uartRegs;
    huart6.hdmarx = &rxDMA;
    huart6.hdmatx = &txDMA;
    rxDMA.Instance = &rxStream;
    txDMA.Instance = &txStream;
    htim2.Instance = &timer2;
    htim6.Instance = &timer6;
    htim7.Instance = &timer7;
    timer2.CNT = 123;
    timer6.CNT = 17;
    timer6.ARR = 1699;
    HAL_UART_TxCpltCallback(&huart6);
    CHECK(!txComplete);
    DXL_BusConfig cfg;
    servo = Board_Init(&cfg);
    CHECK(servo && timerStage == 1 && cfg.nowUs() == 123);
    CHECK(cfg.recoveryMode == DXL_RECOVERY_MANUAL);
    huart6.gState = huart6.RxState = HAL_UART_STATE_READY;
    uartRegs.SR = USART_SR_TC;
    CHECK(Board_SampleBusQuiet());
    uartRegs.SR |= USART_SR_RXNE;
    CHECK(!Board_SampleBusQuiet());
    uartRegs.SR = USART_SR_TC;
    rxStream.CR = DMA_SxCR_EN;
    CHECK(!Board_SampleBusQuiet());
    rxStream.CR = 0;
    servo->stopping = true;
    CHECK(!Board_SampleBusQuiet());
    servo->stopping = false;
    CHECK(!Board_CanBusOff() && !Board_CanRxOverrun());
    canRegs.ESR = CAN_ESR_BOFF;
    canRegs.RF0R = CAN_RF0R_FOVR0;
    CHECK(Board_CanBusOff() && Board_CanRxOverrun());
    canRegs.ESR = canRegs.RF0R = 0;
    CHECK(!failed && cfg.uart == &huart6 && cfg.port == GPIOD && cfg.pin == GPIO_PIN_15);
    CHECK(Board_ConfigureCAN() && filter.FilterBank == 0 && filter.SlaveStartFilterBank == 14);
    CHECK(filter.FilterScale == CAN_FILTERSCALE_16BIT && filter.FilterMode == CAN_FILTERMODE_IDMASK);
    CHECK(filter.FilterFIFOAssignment == CAN_FILTER_FIFO0 && filter.FilterActivation == ENABLE);
    CHECK(!filter.FilterMaskIdHigh && !filter.FilterMaskIdLow && !filter.FilterIdHigh && !filter.FilterIdLow);
    CHECK(Board_StartCAN() && notifications == CAN_IT_RX_FIFO0_MSG_PENDING);

    CHECK(Board_StartTimers(1700) && timerStage == 4 && origin == 123);
    timer2.CNT = 1823;
    HAL_TIM_PeriodElapsedCallback(&htim2);
    CHECK(!tick && !reportTicks);
    HAL_TIM_PeriodElapsedCallback(&htim6);
    CHECK(tick == 1823 && !reportTicks);
    HAL_TIM_PeriodElapsedCallback(&htim7);
    CHECK(reportTicks == 1);
    nowMs = UINT32_MAX - 50;
    pressMs = 200;
    HAL_GPIO_EXTI_Callback(GPIO_PIN_1);
    CHECK(!Board_ButtonPressed());
#if APP_BUTTON_ESTOP_ENABLE
    Board_WaitStartupMs(100);
    CHECK(nowMs == 51 && !Board_ButtonPressed());
    Board_WaitStartupMs(500);
    CHECK(!delayCalls && nowMs == pressMs && exc_btn_isPressed);
#else
    nowMs = 0;
    Board_WaitStartupMs(500);
    CHECK(delayCalls == 1 && nowMs == 500 && exc_btn_isPressed);
    Board_WaitStartupMs(100);
    CHECK(delayCalls == 2 && nowMs == 600 && !failed && !Board_ButtonStopRequested());
    exc_btn_isPressed = false;
    nowMs = pressMs; /* Held at reset, without an EXTI edge. */
    CHECK(!Board_ButtonStopRequested() && exc_btn_isPressed);
#endif
    ++nowMs;
    CHECK(Board_ButtonPressed()); /* A sampled high stays latched after release. */
    exc_btn_isPressed = false; /* Simulate reset before the edge-only case. */
    CHECK(!Board_ButtonPressed());
    HAL_GPIO_EXTI_Callback(GPIO_PIN_0);
    CHECK(Board_ButtonPressed());
    CHECK(Board_ButtonStopRequested() == APP_BUTTON_ESTOP_ENABLE);

    UART_HandleTypeDef other = {0};
    HAL_UART_TxCpltCallback(&other);
    HAL_UART_AbortReceiveCpltCallback(&other);
    CHECK(!txComplete && !rxStopped);
    huart6.ErrorCode = 8;
    HAL_UART_TxCpltCallback(&huart6);
    HAL_UART_ErrorCallback(&huart6);
    HAL_UART_AbortReceiveCpltCallback(&huart6);
    CHECK(txComplete == 1 && uartError == 8 && rxStopped == 1 && !failed);

    available = 4;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    CHECK(available == 1 && queue.head == 2 && !rxFaults);
    CAN_Frame msg;
    for (unsigned i = 4; i >= 3; --i) {
        CHECK(CAN_Queue_Pop(&queue, &msg));
        CHECK(msg.id == i && msg.dlc == 8 && msg.data[7] == i);
    }
    msg.id = 103;
    CHECK(Board_CanSend() && Board_Send(&msg));
    CHECK(header.StdId == 103 && header.IDE == CAN_ID_STD && header.RTR == CAN_RTR_DATA);
    CHECK(header.DLC == 8 && !header.TransmitGlobalTime && !memcmp(msg.data, payload, 8));
    for (unsigned i = 0; i < CAN_FIFO_SIZE - 1; ++i)
        CHECK(CAN_Queue_Push(&queue, &msg));
    CHECK(CAN_Queue_IsFull(&queue));
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    CHECK(rxFaults == 1 && !notifications && !available);
    CHECK(rxDetail == CAN_DETAIL_RX_QUEUE_FULL);
    CAN_Queue_Init(&queue);
    CHECK(Board_StartCAN());
    rejectRx = true;
    available = 1;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    CHECK(rxFaults == 2 && !notifications && CAN_Queue_IsEmpty(&queue));
    CHECK(rxDetail == CAN_DETAIL_RX_READ_FAILED);
    CHECK(Board_StartCAN());
    canRegs.RF0R = CAN_RF0R_FOVR0;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    CHECK(rxFaults == 3 && !notifications && available == 1);
    CHECK(rxDetail == CAN_DETAIL_RX_FIFO_OVERRUN);
    canRegs.RF0R = 0;
    CHECK(Board_StartCAN());
    Board_StopIO();
    CHECK(aborted && Board_StartDiagnosticCAN());
    rejectRx = false;
    available = 3;
    CHECK(Board_ReadDiagnostic(&msg) && msg.id == 3);
    CHECK(!Board_ReadDiagnostic(&msg));
    remote = true;
    CHECK(!Board_ReadDiagnostic(&msg));
    CHECK(!notifications && !(timer6.DIER & TIM_IT_UPDATE) && !(timer7.DIER & TIM_IT_UPDATE));
    CHECK(!ledWriteCount);
    Board_SetRecoveryLed(true);
    CHECK(ledWriteCount == 1);
    CHECK(ledWrites[0].pins == GPIO_PIN_11 && ledWrites[0].level == GPIO_PIN_SET);
    Board_SetRecoveryLed(false);
    CHECK(ledWriteCount == 2);
    CHECK(ledWrites[1].pins == GPIO_PIN_11 && ledWrites[1].level == GPIO_PIN_RESET);
    const unsigned previousDelays = delayCalls;
    const uint32_t startMs = UINT32_MAX - 100u;
    nowMs = startMs;
    Board_StartHaltedLeds();
    CHECK(ledWriteCount == 3 && ledWrites[2].level == GPIO_PIN_SET);
    CHECK(ledWrites[2].pins == (GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14));
    nowMs = startMs + 249u;
    Board_PollHaltedLeds();
    CHECK(!ledToggleCount);
    Board_PollHaltedLeds(); /* HAL_GetTick increments nowMs after each read. */
    CHECK(ledToggleCount == 1);
    nowMs = startMs + 499u;
    Board_PollHaltedLeds();
    CHECK(ledToggleCount == 1);
    Board_PollHaltedLeds();
    CHECK(ledToggleCount == 2 && ledWriteCount == 3 && delayCalls == previousDelays);
    CHECK(!failed);
    return 0;
}
