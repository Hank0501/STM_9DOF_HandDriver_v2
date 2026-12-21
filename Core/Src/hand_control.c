#include "hand_control.h"

static uint32_t now_us(const HandControl *h)
{
    return DXL_NowUs(h->bus);
}

void Hand_Fail(HandControl *h, HandFault fault, DXL_Result result)
{
    if (h->fault != HAND_OK)
        return;
    h->fault = fault;
    h->result = result;
    DXL_GetLastDiag(h->bus, &h->faultDiag);
    h->faultDiag.uartError |= DXL_GetBusState(h->bus).uartError;
}

bool Hand_CheckFault(HandControl *h)
{
    HandFault pending = h->irqFault;
    if (pending != HAND_OK)
        Hand_Fail(h, pending, DXL_OK);
    if (DXL_GetBusState(h->bus).uartError)
        Hand_Fail(h, HAND_READ, DXL_ERR_UART);
    return h->fault != HAND_OK;
}

static bool failed(HandControl *h, HandFault stage, DXL_Result rc)
{
    Hand_Fail(h, stage, rc == DXL_OK ? DXL_ERR_DEVICE : rc);
    return false;
}

typedef struct {
    uint8_t mode, delay;
} StartupSettings;

static DXL_Result inspect_device(DXL_Device *d, StartupSettings *settings, DXL_Time end)
{
    DXL_DeviceInfo info;
    DXL_Result rc = DXL_Ping(d, &info, end);
    if (rc != DXL_OK)
        return rc;
    if (info.modelNumber != XM430_W350_MODEL && info.modelNumber != XM430_W210_MODEL)
        return DXL_ERR_UNSUPPORTED;

    uint8_t level, drive;
    bool enabled;
    float limit;
    rc = XM430_ReadStatusReturnLevel(d, &level, end);
    if (rc != DXL_OK || !level)
        return rc == DXL_OK ? DXL_ERR_UNSUPPORTED : rc;
    rc = XM430_ReadDriveMode(d, &drive, end);
    if (rc != DXL_OK)
        return rc;
    rc = XM430_ReadOperatingMode(d, &settings->mode, end);
    if (rc != DXL_OK)
        return rc;
    rc = XM430_ReadReturnDelayTime(d, &settings->delay, end);
    if (rc != DXL_OK)
        return rc;
    rc = XM430_ReadCurrentLimit(d, &limit, end);
    if (rc != DXL_OK)
        return rc;
    rc = XM430_ReadTorqueEnable(d, &enabled, end);
    if (rc != DXL_OK)
        return rc;
    /* Drive Mode bit 3 can enable torque when a goal is written. */
    return enabled || (drive & 8u) || limit <= 0 ? DXL_ERR_DEVICE : DXL_OK;
}

static DXL_Result configure_device(DXL_Device *d, StartupSettings settings)
{
    DXL_Time timeout = DXL_TimeoutMs(HAND_IO_TIMEOUT_MS);
    DXL_Result rc;
    if (settings.mode != XM430_MODE_CURRENT) {
        rc = XM430_WriteOperatingMode(d, XM430_MODE_CURRENT, timeout);
        if (rc != DXL_OK)
            return rc;
        rc = XM430_ReadOperatingMode(d, &settings.mode, timeout);
        if (rc != DXL_OK || settings.mode != XM430_MODE_CURRENT)
            return rc == DXL_OK ? DXL_ERR_DEVICE : rc;
        float limit;
        rc = XM430_ReadCurrentLimit(d, &limit, timeout);
        if (rc != DXL_OK || limit <= 0)
            return rc == DXL_OK ? DXL_ERR_LIMIT : rc;
    }
    if (settings.delay != 0) {
        rc = XM430_WriteReturnDelayTime(d, 0, timeout);
        if (rc != DXL_OK)
            return rc;
        rc = XM430_ReadReturnDelayTime(d, &settings.delay, timeout);
        if (rc != DXL_OK || settings.delay != 0)
            return rc == DXL_OK ? DXL_ERR_DEVICE : rc;
    }
    /* Changing Operating Mode can reset Goal Current to Current Limit. */
    rc = XM430_WriteGoalCurrent(d, 0.0f, timeout);
    if (rc != DXL_OK)
        return rc;
    float goal;
    rc = XM430_ReadGoalCurrent(d, &goal, timeout);
    return rc == DXL_OK && goal != 0.0f ? DXL_ERR_DEVICE : rc;
}

bool Hand_Prepare(HandControl *h, bool tryFast)
{
    if (Hand_CheckFault(h))
        return false;
    if (h->group.count != HAND_AXIS_COUNT || h->group.bus != h->bus)
        return failed(h, HAND_INIT, DXL_ERR_INVALID_PARAM);

    StartupSettings settings[HAND_AXIS_COUNT];
    DXL_Time end = DXL_DeadlineUs(now_us(h) + HAND_BOOT_TIMEOUT_US);
    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        h->startupId = d->info.id;
        if (Hand_CheckFault(h))
            return false;
        DXL_Result rc = inspect_device(d, &settings[i], end);
        if (rc != DXL_OK)
            return failed(h, rc == DXL_ERR_DEVICE ? HAND_CONFIG : HAND_INIT, rc);
        if (!XM430_SupportsFastSyncRead(d))
            tryFast = false;
    }
    /* Test this group's actual payload before any EEPROM changes. */
    h->startupId = 0;
    h->readMode = tryFast ? DXL_FAST : DXL_STANDARD;
    DXL_Result rc = Hand_ReadFeedback(&h->group, h->readMode, &h->frame, end);
    if (rc != DXL_OK)
        return failed(h, HAND_INIT, rc);

    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        h->startupId = d->info.id;
        if (Hand_CheckFault(h))
            return false;
        rc = configure_device(d, settings[i]);
        if (rc != DXL_OK)
            return failed(h, HAND_CONFIG, rc);
    }
    h->startupId = 0;
    return Hand_FirstFrame(h);
}

bool Hand_Enable(HandControl *h)
{
    DXL_Time timeout = DXL_TimeoutMs(HAND_IO_TIMEOUT_MS);
    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        h->startupId = d->info.id;
        if (Hand_CheckFault(h))
            return false;
        DXL_Result rc = XM430_WriteTorqueEnable(d, true, timeout);
        if (rc != DXL_OK)
            return failed(h, HAND_ENABLE, rc);
        bool enabled;
        rc = XM430_ReadTorqueEnable(d, &enabled, timeout);
        if (rc != DXL_OK || !enabled)
            return failed(h, HAND_ENABLE, rc);
        h->torqueOnMask |= (uint16_t)(1u << i);
    }
    h->startupId = 0;
    return !Hand_CheckFault(h);
}

bool Hand_FirstFrame(HandControl *h)
{
    if (Hand_CheckFault(h))
        return false;
    DXL_Result rc = Hand_ReadFeedback(&h->group, h->readMode, &h->frame,
                                      DXL_TimeoutMs(HAND_IO_TIMEOUT_MS));
    DXL_GetLastDiag(h->bus, &h->readDiag);
    if (rc != DXL_OK)
        Hand_Fail(h, HAND_READ, rc);
    return !Hand_CheckFault(h);
}

void Hand_UpdateJoint(volatile Finger *f, int j, const HandAxisFeedback *a, bool seed)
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
    if (h->sequence != h->consumed || DXL_DeadlineReached(now_us(h), deadline)) {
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
    DXL_Result rc = Hand_ReadFeedback(&h->group, h->readMode, &h->frame, DXL_DeadlineUs(readEnd));
    h->readUs = now_us(h) - t;
    h->elapsedUs = t + h->readUs - start;
    DXL_GetLastDiag(h->bus, &h->readDiag);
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
    rc = XM430_SyncWriteGoalCurrent(&h->group, goals, HAND_AXIS_COUNT, DXL_DeadlineUs(txEnd));
    h->writeUs = now_us(h) - t;
    DXL_GetLastDiag(h->bus, &h->writeDiag);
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
    DXL_BusState state = DXL_GetBusState(b);
    if (!state.recoveryRequired && !state.uartError)
        return true;
    return quiet() && DXL_RecoverBus(b, DXL_TimeoutMs(HAND_IO_TIMEOUT_MS)) == DXL_OK;
}

/* A failed preflight can leave part of the group unidentified. Recheck only
 * those devices, then release the recognized subset without assuming that a
 * different model uses the XM430 torque register. Keep the original mask order. */
static void stop_partial_group(HandControl *h, bool (*quiet)(void), const bool *off)
{
    DXL_Device *available[HAND_AXIS_COUNT];
    size_t count = 0;
    DXL_Time time = DXL_TimeoutMs(HAND_IO_TIMEOUT_MS);
    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        if (!d->identified) {
            DXL_DeviceInfo info;
            if (!bus_ready(h->bus, quiet))
                return;
            if (DXL_Ping(d, &info, time) != DXL_OK)
                continue;
        }
        if (d->info.modelNumber == XM430_W350_MODEL || d->info.modelNumber == XM430_W210_MODEL)
            available[count++] = d;
    }
    DXL_Group subset;
    if (count && DXL_GroupInit(&subset, available, count) == DXL_OK && bus_ready(h->bus, quiet)) {
        DXL_Result rc = XM430_SyncWriteTorqueEnable(&subset, off, count, time);
        h->stopSent = rc == DXL_OK && count == HAND_AXIS_COUNT;
    }
}

/* Foreground only. The first failure is latched even if stop or recovery fails. */
void Hand_StopTorque(HandControl *h, bool (*quiet)(void))
{
    static const bool off[HAND_AXIS_COUNT] = {false};
    DXL_Bus *b = h->bus;
    DXL_Time timeout = DXL_TimeoutMs(HAND_IO_TIMEOUT_MS);
    if (h->fault == HAND_OK || h->stopAttempted || h->group.count != HAND_AXIS_COUNT)
        return;
    h->stopAttempted = true;
    if (!bus_ready(b, quiet))
        return;
    DXL_Result rc = XM430_SyncWriteTorqueEnable(&h->group, off, DXL_ARRAY_SIZE(off), timeout);
    h->stopSent = rc == DXL_OK;
    if (rc == DXL_ERR_UNSUPPORTED)
        stop_partial_group(h, quiet, off);
    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        if (!bus_ready(b, quiet))
            break;
        bool enabled;
        if (XM430_ReadTorqueEnable(d, &enabled, timeout) != DXL_OK || enabled) {
            if (!bus_ready(b, quiet))
                break;
            (void)XM430_WriteTorqueEnable(d, false, timeout);
            if (!bus_ready(b, quiet))
                break;
            if (XM430_ReadTorqueEnable(d, &enabled, timeout) != DXL_OK || enabled)
                continue;
        }
        h->torqueOffMask |= (uint16_t)(1u << i);
    }
    /* Single-device startup diagnostics use slot zero. Group errors follow
     * the hand's member order. Inspect alerts only after the stop attempt. */
    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        if (h->startupId && h->startupId != d->info.id)
            continue;
        if (!(h->faultDiag.deviceError[h->startupId ? 0 : i] & 0x80u))
            continue;
        if (!bus_ready(b, quiet))
            break;
        if (XM430_ReadHardwareErrorStatus(d, &h->hardwareStatus[i], timeout) == DXL_OK)
            h->hardwareStatusMask |= (uint16_t)(1u << i);
    }
}
