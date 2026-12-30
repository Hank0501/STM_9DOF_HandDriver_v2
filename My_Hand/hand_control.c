#include "hand_control.h"
#include "hand_command.h"
#include "hand_xm430.h"
#include "hand_model.h"
#include <math.h>
#include <string.h>

/* Initialize only after the first feedback sample has seeded the joints. */
void Hand_InitControllers(HandModel *model)
{
    const float control_period_s = (HAND_PERIOD_US / 1000.0f) / 1000.0f;
    memset(model->gravity, 0, sizeof model->gravity);
    for (int i = 0; i < FINGER_NUM; ++i)
        Finger_InitController(model->fingers[i], control_period_s);
}

/* Control scheduling and deadlines. */

static uint32_t now_us(const HandControlContext *h)
{
    return DXL_NowUs(h->bus);
}

/* TIM6 publishes the scheduled edge, including coalesced periods. Only the
 * ISR updates these two fields once the timer has started. */
void Hand_Tick(HandControlContext *h, uint32_t now)
{
    uint32_t periods = (now - h->timing.scheduledUs) / HAND_PERIOD_US;
    if (periods == 0)
        periods = 1;
    h->timing.scheduledUs += periods * HAND_PERIOD_US;
    h->timing.sequence += periods;
}

static bool on_time(HandControlContext *h, HandFaultSource source, uint32_t deadline)
{
    if (Hand_CheckAndLatchFaults(h))
        return false;
    if (Hand_IsControlDue(h) || DXL_DeadlineReached(now_us(h), deadline)) {
        Hand_Fail(h, source, DXL_ERR_DEADLINE);
        return false;
    }
    return true;
}

HandStepResult Hand_Step(HandControlContext *h, float *goals, HandCompute compute)
{
    HandTiming *timing = &h->timing;
    uint32_t seq, start;
    if (Hand_CheckAndLatchFaults(h))
        return HAND_STEP_FATAL;
    do {
        seq = timing->sequence;
        start = timing->scheduledUs;
    } while (seq != timing->sequence);
    uint32_t due = seq - timing->consumed;
    if (!due)
        return HAND_STEP_IDLE;
    timing->consumed = seq;
    timing->latenessUs = now_us(h) - start;
    timing->elapsedUs = timing->latenessUs;
    timing->readUs = timing->computeUs = timing->writeUs = 0;
    h->writeDiag = (DXL_Diag){0};
    h->readDiag = (DXL_Diag){0};
    uint32_t readEnd = start + HAND_READ_US;
    uint32_t txEnd = start + HAND_PERIOD_US - HAND_GUARD_US;
    uint32_t writeStart = txEnd - HAND_WRITE_US;
    if (due > 1) {
        timing->missed += due - 1;
        Hand_Fail(h, HAND_FAULT_SCHEDULE, DXL_ERR_DEADLINE);
        return HAND_STEP_FATAL;
    }
    if (!on_time(h, HAND_FAULT_SCHEDULE, readEnd))
        return HAND_STEP_FATAL;
    HandDxlCommHealth *dxlComm = &h->dxlComm;
    if (dxlComm->recoveryPending) {
        /* The new read must finish within both the normal period and the
         * maximum feedback gap. Reserve write time before the old goal ages out. */
        uint32_t feedbackEnd = dxlComm->lastValidFeedbackUs + HAND_DXL_MAX_STALE_US;
        uint32_t outputEnd = dxlComm->lastOutputUs + HAND_DXL_MAX_STALE_US;
        if (DXL_DeadlineReached(readEnd, feedbackEnd))
            readEnd = feedbackEnd;
        if (DXL_DeadlineReached(txEnd, outputEnd)) {
            txEnd = outputEnd;
            writeStart = txEnd - HAND_WRITE_US;
            if (DXL_DeadlineReached(readEnd, writeStart))
                readEnd = writeStart;
        }
        if (!Hand_TryRecoverDxlBus(h, readEnd))
            return HAND_STEP_FATAL;
    }

    uint32_t t = now_us(h);
    DXL_Result rc = Hand_ReadFeedback(&h->group, h->readMode, &h->feedback, DXL_DeadlineUs(readEnd));
    timing->readUs = now_us(h) - t;
    timing->elapsedUs = t + timing->readUs - start;
    DXL_GetLastDiag(h->bus, &h->readDiag);
    if (rc != DXL_OK)
        return Hand_OnReadError(h, rc, t + timing->readUs) ? HAND_STEP_SKIPPED : HAND_STEP_FATAL;
    if (!on_time(h, HAND_FAULT_READ, readEnd) || !Hand_RecordFeedback(h, t + timing->readUs))
        return HAND_STEP_FATAL;

    t = now_us(h);
    compute(h, &h->feedback, goals);
    timing->computeUs = now_us(h) - t;
    timing->elapsedUs = t + timing->computeUs - start;
    if (!on_time(h, HAND_FAULT_COMPUTE, writeStart))
        return HAND_STEP_FATAL;

    t = now_us(h);
    rc = Hand_WriteCurrents(h, goals, DXL_DeadlineUs(txEnd));
    timing->writeUs = now_us(h) - t;
    DXL_GetLastDiag(h->bus, &h->writeDiag);
    if (rc != DXL_OK)
        Hand_Fail(h, HAND_FAULT_WRITE, rc);
    timing->elapsedUs = now_us(h) - start;
    if (timing->elapsedUs > timing->maxElapsedUs)
        timing->maxElapsedUs = timing->elapsedUs;
    if (!on_time(h, HAND_FAULT_WRITE, txEnd))
        return HAND_STEP_FATAL;
    if (dxlComm->consecutiveErrors) {
        dxlComm->lastRecoverySampleUs = dxlComm->sampleUs;
        dxlComm->lastRecoveryOutputGapUs = t + timing->writeUs - dxlComm->lastOutputUs;
        ++dxlComm->recoveryCount;
        dxlComm->consecutiveErrors = 0;
        h->status.warningFlags |= HAND_WARN_DXL_RECOVERED;
        h->status.state = HAND_STATE_RUNNING;
    }
    dxlComm->lastOutputUs = t + timing->writeUs;
    dxlComm->previousPeakMa = 0.0f;
    for (unsigned i = 0; i < HAND_AXIS_COUNT; ++i)
        if (fabsf(goals[i]) > dxlComm->previousPeakMa)
            dxlComm->previousPeakMa = fabsf(goals[i]);
    dxlComm->previousAllowed = Hand_ModesAllowed(h) && dxlComm->previousPeakMa <= HAND_DXL_MAX_HOLD_MA;
    ++timing->completed;
    return HAND_STEP_OK;
}

/* Keep the order of the original whole-hand passes. */
void Hand_Compute(HandControlContext *h, const HandFeedback *feedback, float *goals)
{
    HandModel *m = h->model;
    if (h->dxlComm.consecutiveErrors)
        Hand_ApplyRecoveredFeedback(m, feedback, h->dxlComm.sampleUs);
    else
        Hand_ApplyFeedback(m, feedback, false);
    for (int i = 0; i < FINGER_NUM; ++i)
        updateFingerGravity(&m->fingers[i]->finger, m->gravity);
    for (int i = 0; i < FINGER_NUM; ++i)
        updateFingerDynamics(&m->fingers[i]->finger);
    for (int i = 0; i < FINGER_NUM; ++i) {
        FingerResult result = Finger_UpdateControl(m->fingers[i]);
        if (result != FINGER_OK) {
            /* An earlier finger may have raised a warning in this pass. */
            Hand_RefreshFingerWarning(m, &h->status);
            Hand_FailFingerControl(h, (uint8_t)i, result);
            return;
        }
    }
    Hand_RefreshFingerWarning(m, &h->status);
    for (int i = 0; i < FINGER_NUM; ++i)
        Hand_ComputeGoalCurrent(&m->fingers[i]->finger, &m->fingers[i]->controller);
    for (unsigned i = 0; i < HAND_AXIS_COUNT; ++i) {
        const HandAxis *a = &m->axes[i];
        goals[i] = m->fingers[a->finger]->controller.goal_current[a->joint];
    }
}

/* XM430-W350, mA per N-mm. Retain the original rounded constant. */
#define SERVO_KT_C1 0.571428f

void Hand_ComputeGoalCurrent(const Finger *finger, FingerController *controller)
{
  for (int i = 0; i < finger->joint_num; i++)
  {
    float tau_d = controller->tau_d[i];
    float ctrl_goal_current = tau_d * SERVO_KT_C1;
    float total_goal_current;
    int sign_tau_d = (tau_d >= 0) - (tau_d <= 0);
    float I_coulomb = 0.0f;
    if (fabsf(controller->err_q[i]) > controller->bl_ang[i])
    {
      controller->bl_trig_cntr[i] = fminf(controller->bl_trig_cntr[i] + 1, DEADZONE_TRIG_CNTR);

      if (sign_tau_d > 0)
        I_coulomb = controller->Ipos_offset[i];
      else if (sign_tau_d < 0)
        I_coulomb = controller->Ineg_offset[i];
    }

    if (controller->control_mode == FINGER_POS_CTRL)
    {
      total_goal_current = ctrl_goal_current +
                           I_coulomb * sign_tau_d +
                           controller->ffd_vel[i] * controller->traj_intp[i].q_dot_cmd +
                           controller->ffd_acc[i] * controller->traj_intp[i].q_dot2_cmd;

      controller->cur_sign[i] = (total_goal_current > 4.0f) ? 1 : ((total_goal_current < -4.0f) ? -1 : 0);
      controller->dir_changed[i] = (controller->cur_sign[i] != 0 &&
                                    controller->prev_sign[i] != 0 &&
                                    controller->cur_sign[i] != controller->prev_sign[i]);
      if (controller->cur_sign[i] != 0)
        controller->prev_sign[i] = controller->cur_sign[i];

      if (controller->dir_changed[i] &&
          controller->bl_state[i] == BL_STATE_NORMAL)
      {
        controller->bl_state[i] = BL_STATE_CROSSING;
        controller->bl_cntr[i] = controller->bl_cycle[i];
      }

      if (controller->bl_state[i] == BL_STATE_CROSSING)
      {
        controller->bl_cntr[i] -= 1;
        if (controller->bl_cntr[i] <= 0)
        {
          controller->bl_state[i] = BL_STATE_NORMAL;
        }
        controller->goal_current[i] = controller->bl_current[i] * controller->prev_sign[i];
      }
      else
        controller->goal_current[i] = total_goal_current;
    }
    else
    {
      controller->goal_current[i] = ctrl_goal_current;
    }
  }
}
