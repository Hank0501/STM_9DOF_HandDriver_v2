#include "hand_xm430.h"
#include "hand_model.h"

bool Hand_Attach(HandControlContext *h, const DXL_BusConfig *config, DXL_Device devices[HAND_AXIS_COUNT])
{
    DXL_Device *members[HAND_AXIS_COUNT];
    DXL_Result rc = DXL_BusInit(h->bus, config);
    for (size_t i = 0; i < HAND_AXIS_COUNT && rc == DXL_OK; ++i) {
        members[i] = &devices[i];
        rc = DXL_DeviceInit(members[i], h->bus, h->model->axes[i].id);
    }
    if (rc == DXL_OK)
        rc = DXL_GroupInit(&h->group, members, DXL_ARRAY_SIZE(members));
    if (rc != DXL_OK)
        Hand_Fail(h, HAND_FAULT_INIT, rc);
    return rc == DXL_OK;
}

static bool failed(HandControlContext *h, HandFaultSource source, DXL_Result rc)
{
    Hand_Fail(h, source, rc == DXL_OK ? DXL_ERR_DEVICE : rc);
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
    /* After an MCU-only reset a zero-current halt can leave torque enabled.
     * Never adopt a live nonzero goal or write EEPROM with torque enabled. */
    if ((drive & 8u) || limit <= 0)
        return DXL_ERR_DEVICE;
    if (enabled) {
        if (settings->mode != XM430_MODE_CURRENT)
            return DXL_ERR_DEVICE;
        float goal;
        rc = XM430_ReadGoalCurrent(d, &goal, end);
        if (rc != DXL_OK || goal != 0.0f)
            return rc == DXL_OK ? DXL_ERR_DEVICE : rc;
        rc = XM430_WriteTorqueEnable(d, false, end);
        if (rc != DXL_OK)
            return rc;
        rc = XM430_ReadTorqueEnable(d, &enabled, end);
        if (rc != DXL_OK || enabled)
            return rc == DXL_OK ? DXL_ERR_DEVICE : rc;
    }
    return DXL_OK;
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

bool Hand_Prepare(HandControlContext *h, bool tryFast)
{
    if (Hand_CheckAndLatchFaults(h))
        return false;
    if (h->group.count != HAND_AXIS_COUNT || h->group.bus != h->bus)
        return failed(h, HAND_FAULT_INIT, DXL_ERR_INVALID_PARAM);

    StartupSettings settings[HAND_AXIS_COUNT];
    DXL_Time end = DXL_DeadlineUs(DXL_NowUs(h->bus) + HAND_BOOT_TIMEOUT_US);
    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        h->startupMotorId = d->info.id;
        if (Hand_CheckAndLatchFaults(h))
            return false;
        DXL_Result rc = inspect_device(d, &settings[i], end);
        if (rc != DXL_OK)
            return failed(h, rc == DXL_ERR_DEVICE ? HAND_FAULT_CONFIG : HAND_FAULT_INIT, rc);
        if (!XM430_SupportsFastSyncRead(d))
            tryFast = false;
    }
    /* Test this group's actual payload before any EEPROM changes. */
    h->startupMotorId = 0;
    h->readMode = tryFast ? DXL_FAST_SYNC_READ : DXL_SYNC_READ;
    DXL_Result rc = Hand_ReadFeedback(&h->group, h->readMode, &h->feedback, end);
    if (rc != DXL_OK)
        return failed(h, HAND_FAULT_INIT, rc);

    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        h->startupMotorId = d->info.id;
        if (Hand_CheckAndLatchFaults(h))
            return false;
        rc = configure_device(d, settings[i]);
        if (rc != DXL_OK)
            return failed(h, HAND_FAULT_CONFIG, rc);
    }
    h->startupMotorId = 0;
    return Hand_ReadInitialFeedback(h);
}

bool Hand_Enable(HandControlContext *h)
{
    /* A second call after a failure must preserve the startup motor ID. */
    if (h->fault.source != HAND_FAULT_NONE)
        return false;
    DXL_Time timeout = DXL_TimeoutMs(HAND_IO_TIMEOUT_MS);
    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        h->startupMotorId = d->info.id;
        if (Hand_CheckAndLatchFaults(h))
            return false;
        DXL_Result rc = XM430_WriteTorqueEnable(d, true, timeout);
        if (rc != DXL_OK)
            return failed(h, HAND_FAULT_ENABLE, rc);
        bool enabled;
        rc = XM430_ReadTorqueEnable(d, &enabled, timeout);
        if (rc != DXL_OK || !enabled)
            return failed(h, HAND_FAULT_ENABLE, rc);
        h->torqueOnMask |= (uint16_t)(1u << i);
    }
    h->startupMotorId = 0;
    return !Hand_CheckAndLatchFaults(h);
}

DXL_Result Hand_ReadFeedback(DXL_Group *group, DXL_ReadMode mode, HandFeedback *feedback,
                             DXL_Time time)
{
    if (!group || group->count != HAND_AXIS_COUNT || !feedback)
        return DXL_ERR_INVALID_PARAM;

    uint8_t raw[HAND_AXIS_COUNT * HAND_FEEDBACK_BYTES];
    DXL_Result rc = DXL_SyncReadBlock(group, mode, XM430_ADDR_PRESENT_CURRENT,
                                      HAND_FEEDBACK_BYTES, raw, sizeof raw, time);
    if (rc != DXL_OK)
        return rc;

    /* The hand selects 126..135. No state is published on a partial bus read. */
    for (size_t i = 0; i < group->count; ++i) {
        const uint8_t *p = raw + i * HAND_FEEDBACK_BYTES;
        HandAxisFeedback *a = &feedback->axis[i];
        a->rawCurrent = DXL_DecodeInt16(p);
        a->rawVelocity = DXL_DecodeInt32(p + 2);
        a->rawPosition = DXL_DecodeInt32(p + 6);
        a->current_mA = XM430_CurrentToMilliAmp(a->rawCurrent);
        a->velocity_rpm = XM430_VelocityToRPM(a->rawVelocity);
        a->position_deg = XM430_PositionToDegree(a->rawPosition);
    }
    return DXL_OK;
}

bool Hand_ReadInitialFeedback(HandControlContext *h)
{
    if (Hand_CheckAndLatchFaults(h))
        return false;
    DXL_Result rc = Hand_ReadFeedback(&h->group, h->readMode, &h->feedback,
                                      DXL_TimeoutMs(HAND_IO_TIMEOUT_MS));
    DXL_GetLastDiag(h->bus, &h->readDiag);
    if (rc != DXL_OK)
        Hand_Fail(h, HAND_FAULT_READ, rc);
    if (!Hand_CheckAndLatchFaults(h) && h->torqueOnMask == HAND_ALL_AXES) {
        h->controlReady = true;
        h->dxlComm.lastValidFeedbackUs = DXL_NowUs(h->bus);
    }
    return !Hand_CheckAndLatchFaults(h);
}

DXL_Result Hand_WriteCurrents(HandControlContext *h, const float *goals, DXL_Time end)
{
    return XM430_SyncWriteGoalCurrent(&h->group, goals, HAND_AXIS_COUNT, end);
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
static void stop_partial_group(HandControlContext *h, bool (*quiet)(void), const bool *off)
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
        h->stop.torqueOffSent = rc == DXL_OK && count == HAND_AXIS_COUNT;
    }
}

/* Sync Write has no ACK. Only a subsequent read of register 102 confirms a
 * zero command. On a communication failure promptly escalate to torque off. */
static bool try_zero_current(HandControlContext *h, DXL_Time timeout)
{
    static const float zero[HAND_AXIS_COUNT] = {0};
    HandStopRecord *stop = &h->stop;
    stop->zeroCurrentAttempted = true;
    stop->zeroCurrentWriteResult = Hand_WriteCurrents(h, zero, timeout);
    stop->zeroCurrentSent = stop->zeroCurrentWriteResult == DXL_OK;
    if (!stop->zeroCurrentSent)
        return false;
    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        float goal;
        if (XM430_ReadGoalCurrent(d, &goal, timeout) != DXL_OK)
            return false;
        if (goal != 0.0f) {
            if (XM430_WriteGoalCurrent(d, 0.0f, timeout) != DXL_OK ||
                XM430_ReadGoalCurrent(d, &goal, timeout) != DXL_OK || goal != 0.0f)
                return false;
        }
        stop->zeroCurrentMask |= (uint16_t)(1u << i);
    }
    return stop->zeroCurrentMask == HAND_ALL_AXES;
}

/* Foreground only. The first failure is latched even if stop or recovery fails. */
void Hand_TryStopMotors(HandControlContext *h, bool (*quiet)(void))
{
    static const bool off[HAND_AXIS_COUNT] = {false};
    DXL_Bus *b = h->bus;
    DXL_Time timeout = DXL_TimeoutMs(HAND_IO_TIMEOUT_MS);
    HandFaultRecord *fault = &h->fault;
    HandStopRecord *stop = &h->stop;
    if (fault->source == HAND_FAULT_NONE || stop->attempted || h->group.count != HAND_AXIS_COUNT)
        return;
    stop->attempted = true;
    if (!bus_ready(b, quiet))
        return;
    bool alert = fault->dxlResult == DXL_ERR_HW_ALERT;
    for (size_t i = 0; i < h->group.count; ++i)
        alert |= (fault->dxlDiag.deviceError[i] & 0x80u) != 0;
    if (h->controlReady && h->torqueOnMask == HAND_ALL_AXES && !alert &&
        fault->dxlResult != DXL_ERR_DEVICE && fault->dxlResult != DXL_ERR_UNSUPPORTED) {
        if (try_zero_current(h, timeout))
            return;
        stop->fallbackUsed = true;
        if (!bus_ready(b, quiet))
            return;
    }
    DXL_Result rc = XM430_SyncWriteTorqueEnable(&h->group, off, DXL_ARRAY_SIZE(off), timeout);
    stop->torqueOffSent = rc == DXL_OK;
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
        stop->torqueOffMask |= (uint16_t)(1u << i);
    }
    /* Single-device startup diagnostics use slot zero. Group errors follow
     * the hand's member order. Inspect alerts only after the stop attempt. */
    for (size_t i = 0; i < h->group.count; ++i) {
        DXL_Device *d = h->group.members[i];
        if (h->startupMotorId && h->startupMotorId != d->info.id)
            continue;
        if (!(fault->dxlDiag.deviceError[h->startupMotorId ? 0 : i] & 0x80u))
            continue;
        if (!bus_ready(b, quiet))
            break;
        if (XM430_ReadHardwareErrorStatus(d, &fault->hardwareStatus[i], timeout) == DXL_OK)
            fault->hardwareStatusMask |= (uint16_t)(1u << i);
    }
}
