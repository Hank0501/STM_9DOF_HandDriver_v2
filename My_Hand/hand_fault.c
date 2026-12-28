#include "hand_fault.h"
#include "hand_xm430.h"
#include "hand_model.h"

static uint16_t error_code(HandFault stage, DXL_Result result)
{
    if (result == DXL_ERR_HW_ALERT) return HAND_ERROR_SERVO_ALERT;
    if (result == DXL_ERR_LIMIT) return HAND_ERROR_CURRENT_LIMIT;
    if (result == DXL_ERR_DEADLINE && stage >= HAND_SCHEDULE && stage <= HAND_WRITE)
        return HAND_ERROR_CONTROL_DEADLINE;
    switch (stage) {
    case HAND_INIT: return HAND_ERROR_SERVO_INIT;
    case HAND_CONFIG: return HAND_ERROR_SERVO_CONFIG;
    case HAND_ENABLE: return HAND_ERROR_SERVO_ENABLE;
    case HAND_SCHEDULE: return HAND_ERROR_CONTROL_DEADLINE;
    case HAND_READ: return HAND_ERROR_SERVO_READ;
    case HAND_WRITE: return HAND_ERROR_SERVO_WRITE;
    case HAND_CAN_RX: return HAND_ERROR_CAN_RX;
    case HAND_CAN_TX: return HAND_ERROR_CAN_TX;
    case HAND_CAN_START: return HAND_ERROR_CAN_START;
    case HAND_CAN_OFF: return HAND_ERROR_CAN_BUS_OFF;
    case HAND_TIMER: return HAND_ERROR_TIMER;
    default: return HAND_ERROR_CONTROL_INVALID;
    }
}

/* Wire values are independent of the library's enum ordering. */
static uint8_t detail_code(DXL_Result result)
{
    static const uint8_t codes[] = {
        [DXL_OK] = 0, [DXL_MORE] = 1, [DXL_ERR_INVALID_PARAM] = 2, [DXL_ERR_BUSY] = 3,
        [DXL_ERR_TX_START] = 4, [DXL_ERR_TX_TIMEOUT] = 5, [DXL_ERR_RX_START] = 6,
        [DXL_ERR_RX_TIMEOUT] = 7, [DXL_ERR_UART] = 8, [DXL_ERR_DMA] = 9,
        [DXL_ERR_DMA_STOP] = 10, [DXL_ERR_HEADER] = 11, [DXL_ERR_LENGTH] = 12,
        [DXL_ERR_CRC] = 13, [DXL_ERR_ID] = 14, [DXL_ERR_DUPLICATE_ID] = 15,
        [DXL_ERR_BUFFER_FULL] = 16, [DXL_ERR_INSTRUCTION] = 17, [DXL_ERR_DEVICE] = 18,
        [DXL_ERR_HW_ALERT] = 19, [DXL_ERR_DEADLINE] = 20, [DXL_ERR_RECOVERY] = 21,
        [DXL_ERR_UNSUPPORTED] = 22, [DXL_ERR_LIMIT] = 23
    };
    return (unsigned)result < DXL_ARRAY_SIZE(codes) ? codes[result] : 255u;
}

/* Only the foreground commits a fault. Preserve its diagnostics across stop I/O. */
static void latch(HandControlState *h, HandFault fault, DXL_Result result, uint16_t code)
{
    if (h->fault != HAND_OK)
        return;
    h->fault = fault;
    h->result = result;
    h->status.error = code;
    h->status.state = HAND_STOPPING;
    h->status.detail = detail_code(result);
    DXL_GetLastDiag(h->bus, &h->faultDiag);
    h->faultDiag.uartError |= DXL_GetBusState(h->bus).uartError;
}

void Hand_Fail(HandControlState *h, HandFault fault, DXL_Result result)
{
    latch(h, fault, result, error_code(fault, result));
}

bool Hand_ModesAllowed(const HandControlState *h)
{
    if (!HAND_COMM_MODE_MASK || !h->model)
        return false;
    for (unsigned i = 0; i < FINGER_NUM; ++i) {
        unsigned mode = (unsigned)h->model->fingers[i]->controller.control_mode;
        if (mode > FINGER_FORCE_CTRL || !(HAND_COMM_MODE_MASK & (1u << mode)))
            return false;
    }
    return true;
}

static void expire_errors(HandCommHealth *c, uint32_t now)
{
    while (c->windowErrors &&
           now - c->window[c->oldest] >= HAND_COMM_WINDOW_MS * 1000u) {
        c->oldest = (c->oldest + 1u) % DXL_ARRAY_SIZE(c->window);
        --c->windowErrors;
    }
}

static bool stale(HandControlState *h, uint32_t now)
{
    if (now - h->comm.lastValidFeedbackUs < HAND_COMM_MAX_STALE_US &&
        now - h->comm.lastOutputUs < HAND_COMM_MAX_STALE_US)
        return false;
    latch(h, HAND_READ, h->comm.lastErrorDiag.result, HAND_ERROR_COMM_STALE);
    return true;
}

/* Poll in the foreground during the unused part of a skipped period. A
 * pending UART byte resets the quiet interval even if TIM6 has already fired. */
void Hand_ObserveRecovery(HandControlState *h)
{
    HandCommHealth *c = &h->comm;
    if (!c->pending || Hand_CheckFault(h))
        return;
    bool quiet = h->sampleQuiet && h->sampleQuiet();
    uint32_t now = DXL_NowUs(h->bus);
    if (!quiet) {
        c->lastActivityUs = now;
        c->quietObserved = false;
    } else if (!c->quietObserved) {
        c->quietSinceUs = now;
        c->quietObserved = true;
    }
    c->quietUs = quiet ? now - c->quietSinceUs : 0;
    (void)stale(h, now);
}

bool Hand_RecoverFeedback(HandControlState *h, uint32_t end)
{
    HandCommHealth *c = &h->comm;
    Hand_ObserveRecovery(h);
    if (Hand_CheckFault(h))
        return false;
    DXL_Result rc = DXL_ERR_RECOVERY;
    if (c->quietObserved && c->quietUs >= HAND_COMM_QUIET_US && Hand_ModesAllowed(h))
        rc = DXL_RecoverBus(h->bus, DXL_DeadlineUs(end));
    if (rc != DXL_OK) {
        latch(h, HAND_READ, rc, HAND_ERROR_COMM_RECOVERY);
        return false;
    }
    c->pending = false;
    return true;
}

/* Count a whole transaction once. Never skip a write, startup failure,
 * missed schedule, UART fault or unsuccessful DMA cleanup. */
bool Hand_OnReadError(HandControlState *h, DXL_Result rc, uint32_t now)
{
    HandCommHealth *c = &h->comm;
    c->lastErrorDiag = h->readDiag;
    c->lastErrorUs = now;
    if (c->totalErrors < UINT32_MAX) ++c->totalErrors;
    if (rc == DXL_ERR_CRC) {
        h->status.warnings |= HAND_WARN_DXL_CRC;
        ++c->crcErrors;
    } else if (rc == DXL_ERR_RX_TIMEOUT) {
        h->status.warnings |= HAND_WARN_DXL_RX_TIMEOUT;
        ++c->timeoutErrors;
    } else if (rc == DXL_ERR_HEADER || rc == DXL_ERR_LENGTH) {
        h->status.warnings |= HAND_WARN_DXL_FRAME;
        ++c->frameErrors;
    }
    expire_errors(c, now);
    c->window[(c->oldest + c->windowErrors) % DXL_ARRAY_SIZE(c->window)] = now;
    ++c->windowErrors;
    ++c->consecutiveErrors;
    if (Hand_CheckFault(h))
        return false;
    if (h->sequence != h->consumed) {
        Hand_Fail(h, HAND_SCHEDULE, DXL_ERR_DEADLINE);
        return false;
    }
    if ((rc != DXL_ERR_CRC && !(HAND_COMM_ALLOW_TIMEOUT && rc == DXL_ERR_RX_TIMEOUT)) ||
        (rc == DXL_ERR_CRC && h->readMode == DXL_FAST_SYNC_READ &&
         h->readDiag.rxBytes != h->readDiag.minRxBytes) ||
        (rc == DXL_ERR_CRC && DXL_DeadlineReached(now, h->scheduledUs + HAND_READ_US)) ||
        !h->controlReady || !c->previousAllowed || !Hand_ModesAllowed(h) ||
        !h->sampleQuiet || h->readDiag.rxStopResult != DXL_OK || h->readDiag.uartError ||
        !DXL_GetBusState(h->bus).recoveryRequired) {
        Hand_Fail(h, HAND_READ, rc);
        return false;
    }
    if (c->consecutiveErrors > HAND_COMM_MAX_CONSECUTIVE_ERRORS)
        latch(h, HAND_READ, rc, HAND_ERROR_COMM_CONSECUTIVE);
    else if (c->windowErrors > HAND_COMM_MAX_WINDOW_ERRORS)
        latch(h, HAND_READ, rc, HAND_ERROR_COMM_FREQUENT);
    else if (!stale(h, now)) {
        c->pending = true;
        c->quietObserved = false;
        h->status.state = HAND_DEGRADED;
        Hand_ObserveRecovery(h);
    }
    return !Hand_CheckFault(h);
}

bool Hand_RecordFeedback(HandControlState *h, uint32_t now)
{
    HandCommHealth *c = &h->comm;
    expire_errors(c, now);
    if (c->consecutiveErrors && stale(h, now))
        return false;
    c->sampleUs = now - c->lastValidFeedbackUs;
    if (h->completed && c->sampleUs > c->maxSampleUs)
        c->maxSampleUs = c->sampleUs;
    c->lastValidFeedbackUs = now;
    return true;
}

bool Hand_CheckFault(HandControlState *h)
{
    HandFault pending = h->irqFault;
    if (pending != HAND_OK)
        Hand_Fail(h, pending, DXL_OK);
    if (DXL_GetBusState(h->bus).uartError)
        Hand_Fail(h, HAND_READ, DXL_ERR_UART);
    return h->fault != HAND_OK;
}

void Hand_StopOnFault(HandControlState *h, uint16_t *summary, bool (*quiet)(void))
{
    if (h->fault == HAND_OK)
        Hand_Fail(h, HAND_INIT, DXL_ERR_INVALID_PARAM);
    if (h->fault == HAND_CAN_RX || h->fault == HAND_CAN_OFF)
        *summary |= ERR_CAN_RX_QUEUE_FULL;
    else if (h->fault == HAND_CAN_TX)
        *summary |= ERR_CAN_TX_QUEUE_FULL;
    else if (h->fault == HAND_CAN_START)
        *summary |= ERR_CAN_START;
    else if (h->result == DXL_ERR_HW_ALERT)
        *summary |= ERR_SERVO_SHUTDOWN;
    else if (h->result == DXL_ERR_DEADLINE || h->fault == HAND_SCHEDULE)
        *summary |= ERR_CONTROL_DEADLINE;
    else
        *summary |= ERR_SERVO_RX_FAIL;

    Hand_StopTorque(h, quiet);
    h->status.stopStatus = h->torqueOffMask |
        (h->zeroAttempted ? 0x0200u : 0u) |
        (h->zeroCurrentSent ? 0x0400u : 0u) |
        (h->zeroCurrentMask == HAND_ALL_AXES ? 0x0800u : 0u) |
        (h->fallbackUsed ? 0x1000u : 0u);
    h->status.state = HAND_HALTED;
}
