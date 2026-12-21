#include "hand_control.h"

static uint32_t now_us(const HandControl *h)
{
    return h->bus->nowUs();
}

void Hand_Fail(HandControl *h, HandFault fault, DXL_Result result)
{
    if (h->fault != HAND_OK)
        return;
    h->fault = fault;
    h->result = result;
    h->faultDiag = *DXL_GetLastDiag(h->bus);
    h->faultDiag.uartError |= h->bus->uartError;
}

bool Hand_CheckFault(HandControl *h)
{
    HandFault pending = h->irqFault;
    if (pending != HAND_OK)
        Hand_Fail(h, pending, DXL_OK);
    if (h->bus->uartError)
        Hand_Fail(h, HAND_READ, DXL_ERR_UART);
    return h->fault != HAND_OK;
}

static bool startup_failed(HandControl *h, HandFault stage)
{
    DXL_Result rc = DXL_GetLastDiag(h->bus)->result;
    Hand_Fail(h, stage, rc == DXL_OK ? DXL_ERR_DEVICE : rc);
    return false;
}

bool Hand_Prepare(HandControl *h, bool tryFast)
{
    DXL_Bus *b = h->bus;
    if (Hand_CheckFault(h))
        return false;
    DXL_Result rc = DXL_ProbeFeedbackUntil(b, tryFast, now_us(h) + HAND_BOOT_TIMEOUT_US);
    if (rc != DXL_OK) {
        Hand_Fail(h, HAND_INIT, rc);
        return false;
    }

    /* Check the entire hand before changing any EEPROM settings. Drive Mode
     * bit 3 could enable torque when writing a goal during initialization. */
    for (int i = 0; i < b->count; ++i) {
        volatile ServoXM4340 *s = &b->servos[i];
        h->startupId = s->ID;
        if (Hand_CheckFault(h) || !s->CurrentLimitKnown || !s->CurrentLimit ||
            (s->DriveMode & 0x08u) || !getServo_TorqueENA(s, HAND_IO_TIMEOUT_MS) ||
            s->TorqueENA != TORQUE_DISABLE)
            return startup_failed(h, HAND_CONFIG);
    }
    for (int i = 0; i < b->count; ++i) {
        volatile ServoXM4340 *s = &b->servos[i];
        h->startupId = s->ID;
        if (Hand_CheckFault(h))
            return false;
        if (s->OperatingMode != Current_CtrlMode &&
            (!setServo_OperatingMode(s, Current_CtrlMode, HAND_IO_TIMEOUT_MS) ||
             !getServo_OperatingMode(s, HAND_IO_TIMEOUT_MS) || s->OperatingMode != Current_CtrlMode))
            return startup_failed(h, HAND_CONFIG);
        if (s->ReturnDelay != 0 &&
            (!setServo_ReturnDelayTime(s, 0, HAND_IO_TIMEOUT_MS) ||
             !getServo_ReturnDelayTime(s, HAND_IO_TIMEOUT_MS) || s->ReturnDelay != 0))
            return startup_failed(h, HAND_CONFIG);
        /* Changing Operating Mode can reset Goal Current to Current Limit. */
        if (!setServo_GoalCurrent(s, 0.0f, HAND_IO_TIMEOUT_MS) ||
            !getServo_GoalCurrent(s, HAND_IO_TIMEOUT_MS) || s->GoalCurrent != 0)
            return startup_failed(h, HAND_CONFIG);
    }
    h->startupId = 0;
    return Hand_FirstFrame(h);
}

bool Hand_Enable(HandControl *h)
{
    for (int i = 0; i < h->bus->count; ++i) {
        volatile ServoXM4340 *s = &h->bus->servos[i];
        h->startupId = s->ID;
        if (Hand_CheckFault(h) || !setServo_TorqueENA(s, TORQUE_ENABLE, HAND_IO_TIMEOUT_MS) ||
            !getServo_TorqueENA(s, HAND_IO_TIMEOUT_MS) || s->TorqueENA != TORQUE_ENABLE)
            return startup_failed(h, HAND_ENABLE);
        h->torqueOnMask |= (uint16_t)(1u << i);
    }
    h->startupId = 0;
    return !Hand_CheckFault(h);
}

bool Hand_FirstFrame(HandControl *h)
{
    if (Hand_CheckFault(h))
        return false;
    DXL_Result rc = DXL_ReadFeedbackUntil(h->bus, &h->frame, now_us(h) + HAND_IO_TIMEOUT_MS * 1000u);
    h->readDiag = *DXL_GetLastDiag(h->bus);
    if (rc != DXL_OK)
        Hand_Fail(h, HAND_READ, rc);
    return !Hand_CheckFault(h);
}

void Hand_UpdateJoint(volatile Finger *f, int j, const DXL_AxisFeedback *a, bool seed)
{
    float q = (a->position_deg - f->homing_offset[j]) * 0.01745329f;
    float raw = seed ? 0.0f : (q - f->prev_q[j]) / (HAND_PERIOD_US * 1.0e-6f);
    float alpha = f->vel_filter_alpha[j];
    f->cur_q[j] = q;
    f->cur_current[j] = a->current_mA;
    f->cur_q_dot[j] = seed ? 0.0f : alpha * f->cur_q_dot[j] +
                      (1.0f - alpha) * 0.5f * (raw + f->prev_q_dot_raw[j]);
    f->cur_q_dot_raw[j] = raw;
    f->prev_q_dot_raw[j] = raw;
    f->prev_q[j] = q;
}

/* TIM6 publishes the scheduled edge, including coalesced periods. Only the
 * ISR updates these two fields once the timer has started. */
void Hand_Tick(HandControl *h, uint32_t now)
{
    uint32_t periods = (now - h->scheduledUs) / HAND_PERIOD_US;
    if (periods == 0)
        periods = 1;
    h->scheduledUs += periods * HAND_PERIOD_US;
    h->sequence += periods;
}

static bool on_time(HandControl *h, HandFault stage, uint32_t deadline)
{
    if (Hand_CheckFault(h))
        return false;
    if (h->sequence != h->consumed || dxl_expired(now_us(h), deadline)) {
        Hand_Fail(h, stage, DXL_ERR_DEADLINE);
        return false;
    }
    return true;
}

bool Hand_Step(HandControl *h, float *goals, HandCompute compute)
{
    uint32_t seq, start;
    if (Hand_CheckFault(h))
        return false;
    do {
        seq = h->sequence;
        start = h->scheduledUs;
    } while (seq != h->sequence);
    uint32_t due = seq - h->consumed;
    if (!due)
        return false;
    h->consumed = seq;
    h->latenessUs = now_us(h) - start;
    h->elapsedUs = h->latenessUs;
    h->readUs = h->computeUs = h->writeUs = 0;
    h->writeDiag = (DXL_Diag){0};
    h->readDiag = (DXL_Diag){0};
    uint32_t readEnd = start + HAND_READ_US;
    uint32_t txEnd = start + HAND_PERIOD_US - HAND_GUARD_US;
    uint32_t writeStart = txEnd - HAND_WRITE_US;
    if (due > 1) {
        h->missed += due - 1;
        Hand_Fail(h, HAND_SCHEDULE, DXL_ERR_DEADLINE);
        return false;
    }
    if (!on_time(h, HAND_SCHEDULE, readEnd))
        return false;

    uint32_t t = now_us(h);
    DXL_Result rc = DXL_ReadFeedbackUntil(h->bus, &h->frame, readEnd);
    h->readUs = now_us(h) - t;
    h->elapsedUs = t + h->readUs - start;
    h->readDiag = *DXL_GetLastDiag(h->bus);
    if (rc != DXL_OK)
        Hand_Fail(h, HAND_READ, rc);
    if (!on_time(h, HAND_READ, readEnd))
        return false;

    t = now_us(h);
    compute(&h->frame, goals);
    h->computeUs = now_us(h) - t;
    h->elapsedUs = t + h->computeUs - start;
    if (!on_time(h, HAND_COMPUTE, writeStart))
        return false;

    t = now_us(h);
    rc = DXL_WriteGoalCurrentUntil(h->bus, goals, h->bus->count, txEnd);
    h->writeUs = now_us(h) - t;
    h->writeDiag = *DXL_GetLastDiag(h->bus);
    if (rc != DXL_OK)
        Hand_Fail(h, HAND_WRITE, rc);
    h->elapsedUs = now_us(h) - start;
    if (h->elapsedUs > h->maxElapsedUs)
        h->maxElapsedUs = h->elapsedUs;
    if (!on_time(h, HAND_WRITE, txEnd))
        return false;
    ++h->completed;
    return true;
}

static bool bus_ready(DXL_Bus *b, bool (*quiet)(void))
{
    if (!b->recoveryRequired && !b->uartError)
        return true;
    return quiet() && DXL_RecoverBus(b) == DXL_OK;
}

/* Foreground only, outside the control budget. Release the whole group first,
 * then verify each axis independently. Never resume the normal controller. */
void Hand_StopTorque(HandControl *h, bool (*quiet)(void))
{
    static uint32_t off[SERVO_MAX_COUNT];
    DXL_Bus *b = h->bus;
    if (h->fault == HAND_OK || h->stopAttempted || !b->servos)
        return;
    h->stopAttempted = true;
    if (!bus_ready(b, quiet))
        return;
    setServo_SyncWrite(b->servos, b->count, TorqueEnable_ADDR_LB, TorqueEnable_ADDR_HB,
                       TorqueEnable_ByteSize, off);
    h->stopSent = b->diag.result == DXL_OK && b->diag.txBytes != 0;
    for (int i = 0; i < b->count; ++i) {
        volatile ServoXM4340 *s = &b->servos[i];
        if (!bus_ready(b, quiet))
            break;
        if (!getServo_TorqueENA(s, HAND_IO_TIMEOUT_MS) || s->TorqueENA != TORQUE_DISABLE) {
            if (!bus_ready(b, quiet))
                break;
            (void)setServo_TorqueENA(s, TORQUE_DISABLE, HAND_IO_TIMEOUT_MS);
            if (!bus_ready(b, quiet))
                break;
            if (!getServo_TorqueENA(s, HAND_IO_TIMEOUT_MS) || s->TorqueENA != TORQUE_DISABLE)
                continue;
        }
        h->torqueOffMask |= (uint16_t)(1u << i);
    }
    /* Read live alert details only after attempting to stop all axes. */
    for (int i = 0; i < b->count; ++i) {
        if (!(h->faultDiag.deviceError[i] & 0x80u))
            continue;
        if (!bus_ready(b, quiet))
            break;
        if (getServo_HardwareErrorStatus(&b->servos[i], HAND_IO_TIMEOUT_MS))
            h->hardwareStatusMask |= (uint16_t)(1u << i);
    }
}
