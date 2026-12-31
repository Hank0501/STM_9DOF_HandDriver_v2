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
    case HAND_FAULT_BUTTON: return HAND_ERROR_BUTTON;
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
    if (!HAND_DXL_MODE_MASK || !h->model)
        return false;
    for (unsigned i = 0; i < FINGER_NUM; ++i) {
        unsigned mode = (unsigned)h->model->fingers[i]->controller.control_mode;
        if (mode > FINGER_FORCE_CTRL || !(HAND_DXL_MODE_MASK & (1u << mode)))
            return false;
    }
    return true;
}

static void expire_errors(HandDxlCommHealth *dxlComm, uint32_t now)
{
    while (dxlComm->windowErrors &&
           now - dxlComm->window[dxlComm->oldest] >= HAND_DXL_WINDOW_MS * 1000u) {
        dxlComm->oldest = (dxlComm->oldest + 1u) % DXL_ARRAY_SIZE(dxlComm->window);
        --dxlComm->windowErrors;
    }
}

static bool stale(HandControlContext *h, uint32_t now)
{
    if (now - h->dxlComm.lastValidFeedbackUs < HAND_DXL_MAX_STALE_US &&
        now - h->dxlComm.lastOutputUs < HAND_DXL_MAX_STALE_US)
        return false;
    latch(h, HAND_FAULT_READ, h->dxlComm.lastErrorDiag.result, HAND_ERROR_DXL_STALE);
    return true;
}

/* Poll in the foreground during the unused part of a skipped period. A
 * pending UART byte resets the quiet interval even if TIM6 has already fired. */
void Hand_MonitorDxlRecovery(HandControlContext *h)
{
    HandDxlCommHealth *dxlComm = &h->dxlComm;
    if (!dxlComm->recoveryPending || Hand_CheckAndLatchFaults(h))
        return;
    bool quiet = h->sampleQuiet && h->sampleQuiet();
    uint32_t now = DXL_NowUs(h->bus);
    if (!quiet) {
        dxlComm->lastActivityUs = now;
        dxlComm->quietObserved = false;
    } else if (!dxlComm->quietObserved) {
        dxlComm->quietSinceUs = now;
        dxlComm->quietObserved = true;
    }
    dxlComm->quietUs = quiet ? now - dxlComm->quietSinceUs : 0;
    (void)stale(h, now);
}

bool Hand_TryRecoverDxlBus(HandControlContext *h, uint32_t end)
{
    HandDxlCommHealth *dxlComm = &h->dxlComm;
    Hand_MonitorDxlRecovery(h);
    if (Hand_CheckAndLatchFaults(h))
        return false;
    DXL_Result rc = DXL_ERR_RECOVERY;
    if (dxlComm->quietObserved && dxlComm->quietUs >= HAND_DXL_QUIET_US && Hand_ModesAllowed(h))
        rc = DXL_RecoverBus(h->bus, DXL_DeadlineUs(end));
    if (rc != DXL_OK) {
        latch(h, HAND_FAULT_READ, rc, HAND_ERROR_DXL_RECOVERY);
        return false;
    }
    dxlComm->recoveryPending = false;
    return true;
}

/* Count a whole transaction once. Never skip a write, startup failure,
 * missed schedule, UART fault or unsuccessful DMA cleanup. */
bool Hand_OnReadError(HandControlContext *h, DXL_Result rc, uint32_t now)
{
    HandDxlCommHealth *dxlComm = &h->dxlComm;
    dxlComm->lastErrorDiag = h->readDiag;
    dxlComm->lastErrorUs = now;
    if (dxlComm->totalReadErrors < UINT32_MAX) ++dxlComm->totalReadErrors;
    if (rc == DXL_ERR_CRC) {
        h->status.warningFlags |= HAND_WARN_DXL_CRC;
        ++dxlComm->crcErrors;
    } else if (rc == DXL_ERR_RX_TIMEOUT) {
        h->status.warningFlags |= HAND_WARN_DXL_RX_TIMEOUT;
        ++dxlComm->timeoutErrors;
    } else if (rc == DXL_ERR_HEADER || rc == DXL_ERR_LENGTH) {
        h->status.warningFlags |= HAND_WARN_DXL_FRAME;
        ++dxlComm->frameErrors;
    }
    expire_errors(dxlComm, now);
    dxlComm->window[(dxlComm->oldest + dxlComm->windowErrors) % DXL_ARRAY_SIZE(dxlComm->window)] = now;
    ++dxlComm->windowErrors;
    ++dxlComm->consecutiveErrors;
    if (Hand_CheckAndLatchFaults(h))
        return false;
    if (Hand_IsControlDue(h)) {
        Hand_Fail(h, HAND_FAULT_SCHEDULE, DXL_ERR_DEADLINE);
        return false;
    }
    if ((rc != DXL_ERR_CRC && !(HAND_DXL_ALLOW_TIMEOUT && rc == DXL_ERR_RX_TIMEOUT)) ||
        (rc == DXL_ERR_CRC && h->readMode == DXL_FAST_SYNC_READ &&
         h->readDiag.rxBytes != h->readDiag.minRxBytes) ||
        (rc == DXL_ERR_CRC && DXL_DeadlineReached(now, h->timing.scheduledUs + HAND_READ_US)) ||
        !h->controlReady || !dxlComm->previousAllowed || !Hand_ModesAllowed(h) ||
        !h->sampleQuiet || h->readDiag.rxStopResult != DXL_OK || h->readDiag.uartError ||
        !DXL_GetBusState(h->bus).recoveryRequired) {
        Hand_Fail(h, HAND_FAULT_READ, rc);
        return false;
    }
    if (dxlComm->consecutiveErrors > HAND_DXL_MAX_CONSECUTIVE_ERRORS)
        latch(h, HAND_FAULT_READ, rc, HAND_ERROR_DXL_CONSECUTIVE);
    else if (dxlComm->windowErrors > HAND_DXL_MAX_WINDOW_ERRORS)
        latch(h, HAND_FAULT_READ, rc, HAND_ERROR_DXL_FREQUENT);
    else if (!stale(h, now)) {
        dxlComm->recoveryPending = true;
        dxlComm->quietObserved = false;
        h->status.state = HAND_STATE_DEGRADED;
        Hand_MonitorDxlRecovery(h);
    }
    return !Hand_CheckAndLatchFaults(h);
}

bool Hand_RecordFeedback(HandControlContext *h, uint32_t now)
{
    HandDxlCommHealth *dxlComm = &h->dxlComm;
    expire_errors(dxlComm, now);
    if (dxlComm->consecutiveErrors && stale(h, now))
        return false;
    dxlComm->sampleUs = now - dxlComm->lastValidFeedbackUs;
    if (h->timing.completed && dxlComm->sampleUs > dxlComm->maxSampleUs)
        dxlComm->maxSampleUs = dxlComm->sampleUs;
    dxlComm->lastValidFeedbackUs = now;
    return true;
}

bool Hand_CheckAndLatchFaults(HandControlContext *h)
{
    if (h->buttonPressed && h->buttonPressed())
        Hand_Fail(h, HAND_FAULT_BUTTON, DXL_OK);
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
