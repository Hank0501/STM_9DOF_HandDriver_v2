#include "finger_runtime.h"
#include <math.h>
#include <string.h>

#define ESO_OMEGA0 20.0f

void Finger_InitController(FingerSystem *sys, float control_period_s)
{
    const FingerTuning *tuning = sys->tuning;
    FingerController *c = &sys->controller;
    memset(c, 0, sizeof *c);
    c->control_mode = FINGER_IDLE;
    c->control_period = control_period_s;
    Finger_SetStallThresholds(sys, 0.5f, 0.5f, 0.5f, 0.5f);
    c->ESO_beta1 = 3.0f * ESO_OMEGA0;
    c->ESO_beta2 = 3.0f * ESO_OMEGA0 * ESO_OMEGA0;
    c->ESO_beta3 = ESO_OMEGA0 * ESO_OMEGA0 * ESO_OMEGA0;
    c->force_ramp_rate = 8.0f;
    c->torque_ramp_rate = 0.1f;
    for (int j = 0; j < sys->finger.joint_num; ++j) {
        c->est_z1[j] = sys->finger.cur_q[j];
        c->est_z2[j] = sys->finger.cur_q_dot[j];
        TrajectoryQueue_Init(&c->traj_intp[j].queue);
        c->K_d[j] = tuning->K_d[j];
        c->D_d[j] = tuning->D_d[j];
        c->G_i[j] = tuning->G_i[j];
        c->ffd_acc[j] = tuning->ffd_acc[j];
        c->ffd_vel[j] = tuning->ffd_vel[j];
        c->Ipos_offset[j] = tuning->Ipos_offset[j];
        c->Ineg_offset[j] = tuning->Ineg_offset[j];
        c->bl_current[j] = tuning->bl_current[j];
        c->bl_cycle[j] = tuning->bl_cycle[j];
        c->bl_ang[j] = tuning->bl_ang[j];
    }
}

void Finger_UpdateJoint(FingerSystem *sys, int j, float position_deg, float current_mA,
                        float sample_period_s, bool seed)
{
    volatile Finger *f = &sys->finger;
    float q = (position_deg - f->homing_offset[j]) * 0.01745329f;
    float raw = seed ? 0.0f : (q - f->prev_q[j]) / sample_period_s;
    float alpha = f->vel_filter_alpha[j];
    f->cur_q[j] = q;
    f->cur_current[j] = current_mA;
    f->cur_q_dot[j] = seed ? 0.0f : alpha * f->cur_q_dot[j] +
                      (1.0f - alpha) * 0.5f * (raw + f->prev_q_dot_raw[j]);
    f->cur_q_dot_raw[j] = raw;
    f->prev_q_dot_raw[j] = raw;
    f->prev_q[j] = q;
    if (seed) {
        sys->controller.est_z1[j] = sys->finger.cur_q[j];
        sys->controller.est_z2[j] = 0.0f;
        sys->controller.est_z3[j] = 0.0f;
    }
}

/* Re-anchor the observer without integrating across a missing sample. Keep
 * the filtered velocity and the raw difference over the measured interval. */
void Finger_ResyncJoint(FingerSystem *s, int j)
{
    FingerController *c = &s->controller;
    c->est_z1[j] = s->finger.cur_q[j];
    c->est_z2[j] = s->finger.cur_q_dot[j];
    c->est_z3[j] = 0.0f;
    c->est_z1_dot[j] = c->est_z1_dot_prev[j] = c->est_z2[j];
    c->est_z2_dot[j] = c->est_z2_dot_prev[j] = 0.0f;
    c->est_z3_dot[j] = c->est_z3_dot_prev[j] = 0.0f;
}

void Finger_ApplyMode(FingerSystem *s)
{
    FingerController *c = &s->controller;
    if (c->control_mode != FINGER_POS_CTRL && c->control_mode_buffer == FINGER_POS_CTRL) {
        for (int j = 0; j < s->finger.joint_num; ++j) {
            TrajectoryInterpolator *t = &c->traj_intp[j];
            TrajectoryPoint current = {.pos = s->finger.cur_q[j]};
            if (!t->queue_is_enabled) {
                t->end_point = current;
            } else if (!firstSectionUpdate(t, &current)) {
                t->queue_is_enabled = false;
                t->end_point = current;
                c->warning_code[j] |= WARNING_NO_TRAJ_IN_QUEUE;
            }
        }
    } else if (c->control_mode == FINGER_POS_CTRL && c->control_mode_buffer != FINGER_POS_CTRL) {
        for (int j = 0; j < s->finger.joint_num; ++j) {
            TrajectoryInterpolator *t = &c->traj_intp[j];
            Traj_Cancel(t);
        }
    }
    if (c->control_mode == FINGER_FORCE_CTRL && c->control_mode_buffer != FINGER_FORCE_CTRL) {
        ForceRamp_Reset(&c->f_ramp_force, 3);
        ForceRamp_Reset(&c->f_ramp_torque, 3);
        memset(c->f_cmd_buffer, 0, sizeof c->f_cmd_buffer);
        memset(c->f_cmd_org, 0, sizeof c->f_cmd_org);
        memset(c->f_cmd_proj, 0, sizeof c->f_cmd_proj);
        c->contact_f_num_force = c->contact_f_num_torque = 0;
    }
    c->control_mode = c->control_mode_buffer;
}

void Finger_EnableTrajectory(FingerSystem *s, bool enable)
{
    FingerController *c = &s->controller;
    for (int j = 0; j < s->finger.joint_num; ++j) {
        TrajectoryInterpolator *t = &c->traj_intp[j];
        if (c->control_mode == FINGER_POS_CTRL) {
            if (!t->queue_is_enabled && enable) {
                TrajectoryPoint current = {.pos = t->end_point.pos};
                if (!firstSectionUpdate(t, &current))
                    c->warning_code[j] |= WARNING_NO_TRAJ_IN_QUEUE;
            } else if (t->queue_is_enabled && !enable) {
                Traj_HoldCommand(t);
            }
        }
        /* An empty queue is resolved by the next generator tick. */
        t->queue_is_enabled = enable;
    }
}

void Finger_QueuePoint(FingerSystem *s, unsigned j, TrajectoryPoint point)
{
    if (j >= (unsigned)s->finger.joint_num)
        return;
    TrajectoryInterpolator *t = &s->controller.traj_intp[j];
    if (!Traj_Enqueue(t, &point))
        s->controller.warning_code[j] |= WARNING_TRAJECTORY_QUEUE_FULL;
}

void Finger_SetContact(FingerSystem *s, const bool basis[6], const float value[3], bool rotation)
{
    Sensor *sensor = &s->finger.sensors;
    int forces = 0, torques = 0;
    for (int j = 0; j < 6; ++j) {
        sensor->wrench_basis[j] = basis[j];
        if (j < 3)
            forces += basis[j];
        else
            torques += basis[j];
    }
    sensor->contact_f_num = forces + torques;
    s->controller.contact_f_num_force = forces;
    s->controller.contact_f_num_torque = torques;
    if (rotation) {
        float param[6];
        memcpy(param, sensor->tf_SensC.p, 3 * sizeof(float));
        memcpy(param + 3, value, 3 * sizeof(float));
        param2Transform(param, &sensor->tf_SensC);
    } else {
        memcpy(sensor->tf_SensC.p, value, 3 * sizeof(float));
    }
}

void Finger_ApplyWrench(FingerSystem *s)
{
    int n = 0;
    for (int j = 0; j < 6; ++j)
        if (s->finger.sensors.wrench_basis[j])
            s->controller.f_cmd_org[n++] = s->controller.f_cmd_buffer[j];
}

void Finger_ClearWarnings(FingerSystem *s)
{
    for (int j = 0; j < s->finger.joint_num; ++j) {
        s->controller.warning_code[j] = 0;
        s->controller.traj_intp[j].traj_progress = 0.0f;
    }
}

void Finger_SetModeBuffer(FingerSystem *s, uint8_t mode)
{
    s->controller.control_mode_buffer = mode;
}

void Finger_SetWrenchBuffer(FingerSystem *s, const float value[3], bool torque)
{
    memcpy(s->controller.f_cmd_buffer + (torque ? 3 : 0), value, 3 * sizeof(float));
}

void Finger_SetStallThresholds(FingerSystem *s, float time, float error, float velocity, float torque)
{
    s->controller.stalled_thrld_time = time;
    s->controller.stalled_thrld_err_q = error;
    s->controller.stalled_thrld_q_dot = velocity;
    s->controller.stalled_thrld_tau_m = torque;
}

float Finger_GetMaxStalledLevel(const FingerSystem *s)
{
    float maximum = s->controller.stalled_level[0];
    for (int j = 1; j < s->finger.joint_num; ++j)
        maximum = fmaxf(maximum, s->controller.stalled_level[j]);
    return maximum;
}

FingerResult Finger_UpdateControl(FingerSystem *s)
{
    FingerController *c = &s->controller;
    Finger *finger = &s->finger;
    switch (c->control_mode) {
    case FINGER_POS_CTRL:
        for (int j = 0; j < finger->joint_num; ++j) {
            TrajectoryInterpolator *t = &c->traj_intp[j];
            jointCmdGeneration(t, c->control_period);
            if (t->traj_progress < 0.9999f && t->traj_progress > 0.01f && !t->queue_is_enabled)
                c->warning_code[j] |= WARNING_TRAJ_ABORTED;
        }
        s->forward(finger, c->p_cmd);
        jointAngController_InvDym(finger, c);
        break;
    case FINGER_FORCE_CTRL: {
        ForceRamp_Update(&c->f_ramp_force, &c->f_cmd_org[0], c->force_ramp_rate,
                         c->control_period, c->contact_f_num_force);
        ForceRamp_Update(&c->f_ramp_torque, &c->f_cmd_org[c->contact_f_num_force],
                         c->torque_ramp_rate, c->control_period, c->contact_f_num_torque);
        float force_cmd[6] = {0};
        for (int j = 0; j < c->contact_f_num_force; ++j)
            force_cmd[j] = c->f_ramp_force.f_cmd[j];
        for (int j = 0; j < c->contact_f_num_torque; ++j)
            force_cmd[c->contact_f_num_force + j] = c->f_ramp_torque.f_cmd[j];
        if (!computeProjF_4x3_FR(finger, c, force_cmd))
            return FINGER_PROJECTION_FAILED;
        fingerForceCtrl_Open(finger, c);
        break;
    }
    case FINGER_IDLE:
        for (int j = 0; j < finger->joint_num; ++j)
            c->tau_d[j] = 0.0f;
        break;
    default:
        return FINGER_INVALID_MODE;
    }
    return FINGER_OK;
}
