#include "hand_fault.h"
#include "hand_xm430.h"
#include "hand_model.h"

_Static_assert((HAND_ALL_AXES & ~HAND_STOP_TORQUE_OFF_MASK) == 0u,
               "CAN stop flags must have a torque-off bit for each axis");

static bool is_control_stage(HandFaultSource source)
{
    return source == HAND_FAULT_SCHEDULE || source == HAND_FAULT_READ ||
           source == HAND_FAULT_COMPUTE || source == HAND_FAULT_WRITE;
}

static HandErrorCode error_code(HandFaultSource source, DXL_Result result)
{
    if (result == DXL_ERR_HW_ALERT) return HAND_ERROR_SERVO_ALERT;
    if (result == DXL_ERR_LIMIT) return HAND_ERROR_CURRENT_LIMIT;
    if (result == DXL_ERR_DEADLINE && is_control_stage(source))
        return HAND_ERROR_CONTROL_DEADLINE;
    switch (source) {
    case HAND_FAULT_NONE: return HAND_ERROR_NONE;
    case HAND_FAULT_INIT: return HAND_ERROR_SERVO_INIT;
    case HAND_FAULT_CONFIG: return HAND_ERROR_SERVO_CONFIG;
    case HAND_FAULT_ENABLE: return HAND_ERROR_SERVO_ENABLE;
    case HAND_FAULT_SCHEDULE: return HAND_ERROR_CONTROL_DEADLINE;
    case HAND_FAULT_READ: return HAND_ERROR_SERVO_READ;
    case HAND_FAULT_COMPUTE: return HAND_ERROR_CONTROL_INVALID;
    case HAND_FAULT_WRITE: return HAND_ERROR_SERVO_WRITE;
    case HAND_FAULT_CAN_RX: return HAND_ERROR_CAN_RX;
    case HAND_FAULT_CAN_TX: return HAND_ERROR_CAN_TX;
    case HAND_FAULT_CAN_START: return HAND_ERROR_CAN_START;
    case HAND_FAULT_CAN_BUS_OFF: return HAND_ERROR_CAN_BUS_OFF;
    case HAND_FAULT_TIMER: return HAND_ERROR_TIMER;
    default: return HAND_ERROR_CONTROL_INVALID;
    }
}

static HandDetailCode detail_code(DXL_Result result)
{
    switch (result) {
    case DXL_OK: return HAND_DETAIL_NONE;
    case DXL_MORE: return HAND_DETAIL_DXL_MORE;
    case DXL_ERR_INVALID_PARAM: return HAND_DETAIL_DXL_INVALID_PARAM;
    case DXL_ERR_BUSY: return HAND_DETAIL_DXL_BUSY;
    case DXL_ERR_TX_START: return HAND_DETAIL_DXL_TX_START;
    case DXL_ERR_TX_TIMEOUT: return HAND_DETAIL_DXL_TX_TIMEOUT;
    case DXL_ERR_RX_START: return HAND_DETAIL_DXL_RX_START;
    case DXL_ERR_RX_TIMEOUT: return HAND_DETAIL_DXL_RX_TIMEOUT;
    case DXL_ERR_UART: return HAND_DETAIL_DXL_UART;
    case DXL_ERR_DMA: return HAND_DETAIL_DXL_DMA;
    case DXL_ERR_DMA_STOP: return HAND_DETAIL_DXL_DMA_STOP;
    case DXL_ERR_HEADER: return HAND_DETAIL_DXL_HEADER;
    case DXL_ERR_LENGTH: return HAND_DETAIL_DXL_LENGTH;
    case DXL_ERR_CRC: return HAND_DETAIL_DXL_CRC;
    case DXL_ERR_ID: return HAND_DETAIL_DXL_ID;
    case DXL_ERR_DUPLICATE_ID: return HAND_DETAIL_DXL_DUPLICATE_ID;
    case DXL_ERR_BUFFER_FULL: return HAND_DETAIL_DXL_BUFFER_FULL;
    case DXL_ERR_INSTRUCTION: return HAND_DETAIL_DXL_INSTRUCTION;
    case DXL_ERR_DEVICE: return HAND_DETAIL_DXL_DEVICE;
    case DXL_ERR_HW_ALERT: return HAND_DETAIL_DXL_HW_ALERT;
    case DXL_ERR_DEADLINE: return HAND_DETAIL_DXL_DEADLINE;
    case DXL_ERR_RECOVERY: return HAND_DETAIL_DXL_RECOVERY;
    case DXL_ERR_UNSUPPORTED: return HAND_DETAIL_DXL_UNSUPPORTED;
    case DXL_ERR_LIMIT: return HAND_DETAIL_DXL_LIMIT;
    }
    return HAND_DETAIL_UNKNOWN;
}

/* Only the foreground commits a fault. Preserve its diagnostics across stop I/O. */
static bool latch(HandControlContext *h, HandFaultSource source,
                  DXL_Result result, HandErrorCode code)
{
    if (source == HAND_FAULT_NONE || h->fault.source != HAND_FAULT_NONE)
        return false;
    h->fault.source = source;
    h->fault.dxlResult = result;
    h->status.errorCode = code;
    h->status.state = HAND_STATE_STOPPING;
    h->status.dxlDetail = detail_code(result);
    DXL_GetLastDiag(h->bus, &h->fault.dxlDiag);
    h->fault.dxlDiag.uartError |= DXL_GetBusState(h->bus).uartError;
    return true;
}

void Hand_Fail(HandControlContext *h, HandFaultSource source, DXL_Result result)
{
    latch(h, source, result, error_code(source, result));
}

void Hand_FailFingerControl(HandControlContext *h, uint8_t fingerIndex, FingerResult result)
{
    if (result != FINGER_OK && latch(h, HAND_FAULT_COMPUTE, DXL_OK, HAND_ERROR_CONTROL_INVALID)) {
        h->fault.fingerIndex = fingerIndex;
        h->fault.fingerResult = result;
    }
}

bool Hand_ModesAllowed(const HandControlContext *h)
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

static bool stale(HandControlContext *h, uint32_t now)
{
    if (now - h->comm.lastValidFeedbackUs < HAND_COMM_MAX_STALE_US &&
        now - h->comm.lastOutputUs < HAND_COMM_MAX_STALE_US)
        return false;
    latch(h, HAND_FAULT_READ, h->comm.lastErrorDiag.result, HAND_ERROR_COMM_STALE);
    return true;
}

/* Poll in the foreground during the unused part of a skipped period. A
 * pending UART byte resets the quiet interval even if TIM6 has already fired. */
void Hand_ObserveRecovery(HandControlContext *h)
{
    HandCommHealth *c = &h->comm;
    if (!c->pending || Hand_PollFaults(h))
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

bool Hand_RecoverFeedback(HandControlContext *h, uint32_t end)
{
    HandCommHealth *c = &h->comm;
    Hand_ObserveRecovery(h);
    if (Hand_PollFaults(h))
        return false;
    DXL_Result rc = DXL_ERR_RECOVERY;
    if (c->quietObserved && c->quietUs >= HAND_COMM_QUIET_US && Hand_ModesAllowed(h))
        rc = DXL_RecoverBus(h->bus, DXL_DeadlineUs(end));
    if (rc != DXL_OK) {
        latch(h, HAND_FAULT_READ, rc, HAND_ERROR_COMM_RECOVERY);
        return false;
    }
    c->pending = false;
    return true;
}

/* Count a whole transaction once. Never skip a write, startup failure,
 * missed schedule, UART fault or unsuccessful DMA cleanup. */
bool Hand_OnReadError(HandControlContext *h, DXL_Result rc, uint32_t now)
{
    HandCommHealth *c = &h->comm;
    c->lastErrorDiag = h->readDiag;
    c->lastErrorUs = now;
    if (c->totalErrors < UINT32_MAX) ++c->totalErrors;
    if (rc == DXL_ERR_CRC) {
        h->status.warningFlags |= HAND_WARN_DXL_CRC;
        ++c->crcErrors;
    } else if (rc == DXL_ERR_RX_TIMEOUT) {
        h->status.warningFlags |= HAND_WARN_DXL_RX_TIMEOUT;
        ++c->timeoutErrors;
    } else if (rc == DXL_ERR_HEADER || rc == DXL_ERR_LENGTH) {
        h->status.warningFlags |= HAND_WARN_DXL_FRAME;
        ++c->frameErrors;
    }
    expire_errors(c, now);
    c->window[(c->oldest + c->windowErrors) % DXL_ARRAY_SIZE(c->window)] = now;
    ++c->windowErrors;
    ++c->consecutiveErrors;
    if (Hand_PollFaults(h))
        return false;
    if (Hand_IsControlDue(h)) {
        Hand_Fail(h, HAND_FAULT_SCHEDULE, DXL_ERR_DEADLINE);
        return false;
    }
    if ((rc != DXL_ERR_CRC && !(HAND_COMM_ALLOW_TIMEOUT && rc == DXL_ERR_RX_TIMEOUT)) ||
        (rc == DXL_ERR_CRC && h->readMode == DXL_FAST_SYNC_READ &&
         h->readDiag.rxBytes != h->readDiag.minRxBytes) ||
        (rc == DXL_ERR_CRC && DXL_DeadlineReached(now, h->timing.scheduledUs + HAND_READ_US)) ||
        !h->controlReady || !c->previousAllowed || !Hand_ModesAllowed(h) ||
        !h->sampleQuiet || h->readDiag.rxStopResult != DXL_OK || h->readDiag.uartError ||
        !DXL_GetBusState(h->bus).recoveryRequired) {
        Hand_Fail(h, HAND_FAULT_READ, rc);
        return false;
    }
    if (c->consecutiveErrors > HAND_COMM_MAX_CONSECUTIVE_ERRORS)
        latch(h, HAND_FAULT_READ, rc, HAND_ERROR_COMM_CONSECUTIVE);
    else if (c->windowErrors > HAND_COMM_MAX_WINDOW_ERRORS)
        latch(h, HAND_FAULT_READ, rc, HAND_ERROR_COMM_FREQUENT);
    else if (!stale(h, now)) {
        c->pending = true;
        c->quietObserved = false;
        h->status.state = HAND_STATE_DEGRADED;
        Hand_ObserveRecovery(h);
    }
    return !Hand_PollFaults(h);
}

bool Hand_RecordFeedback(HandControlContext *h, uint32_t now)
{
    HandCommHealth *c = &h->comm;
    expire_errors(c, now);
    if (c->consecutiveErrors && stale(h, now))
        return false;
    c->sampleUs = now - c->lastValidFeedbackUs;
    if (h->timing.completed && c->sampleUs > c->maxSampleUs)
        c->maxSampleUs = c->sampleUs;
    c->lastValidFeedbackUs = now;
    return true;
}

bool Hand_PollFaults(HandControlContext *h)
{
    HandFaultSource pending = h->pendingIrqFault;
    if (pending != HAND_FAULT_NONE)
        Hand_Fail(h, pending, DXL_OK);
    if (DXL_GetBusState(h->bus).uartError)
        Hand_Fail(h, HAND_FAULT_READ, DXL_ERR_UART);
    return h->fault.source != HAND_FAULT_NONE;
}

static uint16_t stop_flags(const HandStopRecord *stop)
{
    return (stop->torqueOffMask & HAND_STOP_TORQUE_OFF_MASK) |
        (stop->zeroCurrentAttempted ? HAND_STOP_ZERO_ATTEMPTED : 0u) |
        (stop->zeroCurrentSent ? HAND_STOP_ZERO_SENT : 0u) |
        (stop->zeroCurrentMask == HAND_ALL_AXES ? HAND_STOP_ZERO_CONFIRMED : 0u) |
        (stop->fallbackUsed ? HAND_STOP_FALLBACK_USED : 0u);
}

void Hand_StopOnFault(HandControlContext *h, bool (*quiet)(void))
{
    if (h->fault.source == HAND_FAULT_NONE)
        Hand_Fail(h, HAND_FAULT_INIT, DXL_ERR_INVALID_PARAM);
    Hand_TryStopMotors(h, quiet);
    h->status.stopFlags = stop_flags(&h->stop);
    h->status.state = HAND_STATE_HALTED;
}
