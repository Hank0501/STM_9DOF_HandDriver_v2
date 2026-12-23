#include "finger_model_08.h"
#include "finger_config_08hand.h"
#include <math.h>

#define VEL_LPF_ALPHA 0.85f

/* Thumb */
static void thumb_fk(const Finger *finger, float end_point[3])
{
    float end[3] = {0};
    float s1 = sinf(finger->cur_q[0]);
    float c1 = cosf(finger->cur_q[0]);
    float s2 = sinf(finger->cur_q[1]);
    float c2 = cosf(finger->cur_q[1]);
    float s23 = sinf(finger->cur_q[1] + finger->cur_q[2]);
    float c23 = cosf(finger->cur_q[1] + finger->cur_q[2]);
    float temp1 = THUMB_DH_A2 * s2 + THUMB_DH_A3 * s23;
    float temp2 = THUMB_DH_A1 + THUMB_DH_A2 * c2 + THUMB_DH_A3 * c23;
    end[0] = c1 * temp2 - 0.5f * s1 * temp1;
    end[1] = s1 * temp2 + 0.5f * c1 * temp1;
    end[2] = -0.8660254 * temp1; // sqrt(3)/2 = 0.8660254
    applyTransformation(&finger->tf_PS, end, end_point);
}

static const FingerTuning thumb_tuning = {
    .K_d = {650.0f, 650.0f, 4500.0f},
    .D_d = {27.0f, 45.0f, 200.0f},
    .G_i = {0.0f, 0.0f, 0.0f},
    .ffd_acc = {0.0f, 0.0f, 0.0f},
    .ffd_vel = {17.0f, 65.0f, 20.0f},
    .Ipos_offset = {15.0f, 10.0f, 5.0f},
    .Ineg_offset = {5.0f, 10.0f, 5.0f},
    .bl_current = {50.0f, 70.0f, 60.0f},
    .bl_cycle = {2, 4, 3},
    .bl_ang = {0.02f, 0.02f, 0.01f},
};

FingerSystem thumb_sys = {
    .tuning = &thumb_tuning,
    .forward = thumb_fk,
    .finger.joint_num = THUMB_JOINT_NUM,
    .finger.homing_offset = {THUMB_HOMING_OFFSET_TMC, THUMB_HOMING_OFFSET_PIP, THUMB_HOMING_OFFSET_IP, 0.0f, 0.0f},
    .finger.joint_min_ang = {THUMB_TMC_MIN, THUMB_PIP_MIN, THUMB_IP_MIN},
    .finger.joint_max_ang = {THUMB_TMC_MAX, THUMB_PIP_MAX, THUMB_IP_MAX},
    .finger.DH_alpha = {THUMB_DH_ALPHA1, THUMB_DH_ALPHA2, THUMB_DH_ALPHA3, 0.0f, 0.0f},
    .finger.DH_d = {THUMB_DH_D1, THUMB_DH_D2, THUMB_DH_D3, 0.0f, 0.0f},
    .finger.DH_a = {THUMB_DH_A1, THUMB_DH_A2, THUMB_DH_A3, 0.0f, 0.0f},
    .finger.mass_link = {THUMB_MASS_LINK1, THUMB_MASS_LINK2, THUMB_MASS_LINK3, 0, 0},
    .finger.P_link_bdf = {{THUMB_MASS_POS_LINK1_X, THUMB_MASS_POS_LINK1_Y, THUMB_MASS_POS_LINK1_Z},
                          {THUMB_MASS_POS_LINK2_X, THUMB_MASS_POS_LINK2_Y, THUMB_MASS_POS_LINK2_Z},
                          {THUMB_MASS_POS_LINK3_X, THUMB_MASS_POS_LINK3_Y, THUMB_MASS_POS_LINK3_Z},
                          {0.0f, 0.0f, 0.0f},
                          {0.0f, 0.0f, 0.0f}},
    .finger.tf_PS.p = {THUMB_PALM_BASE_X, THUMB_PALM_BASE_Y, THUMB_PALM_BASE_Z},
    .finger.tf_PS.R = {{THUMB_PALM_BASE_R11, THUMB_PALM_BASE_R12, THUMB_PALM_BASE_R13},
                       {THUMB_PALM_BASE_R21, THUMB_PALM_BASE_R22, THUMB_PALM_BASE_R23},
                       {THUMB_PALM_BASE_R31, THUMB_PALM_BASE_R32, THUMB_PALM_BASE_R33}},
    .finger.tf_FSens.p = {THUMB_TF_FSENS_X, THUMB_TF_FSENS_Y, THUMB_TF_FSENS_Z},
    .finger.tf_FSens.R = {{THUMB_TF_FSENS_R11, THUMB_TF_FSENS_R12, THUMB_TF_FSENS_R13},
                          {THUMB_TF_FSENS_R21, THUMB_TF_FSENS_R22, THUMB_TF_FSENS_R23},
                          {THUMB_TF_FSENS_R31, THUMB_TF_FSENS_R32, THUMB_TF_FSENS_R33}},
    .finger.inertia_param = {{THUMB_LNK1_IXX, THUMB_LNK1_IYY, THUMB_LNK1_IZZ, THUMB_LNK1_IXY, THUMB_LNK1_IYZ, THUMB_LNK1_IXZ},
                             {THUMB_LNK2_IXX, THUMB_LNK2_IYY, THUMB_LNK2_IZZ, THUMB_LNK2_IXY, THUMB_LNK2_IYZ, THUMB_LNK2_IXZ},
                             {THUMB_LNK3_IXX, THUMB_LNK3_IYY, THUMB_LNK3_IZZ, THUMB_LNK3_IXY, THUMB_LNK3_IYZ, THUMB_LNK3_IXZ},
                             {0, 0, 0, 0, 0, 0},
                             {0, 0, 0, 0, 0, 0}},
    .finger.vel_filter_alpha = {VEL_LPF_ALPHA, VEL_LPF_ALPHA, VEL_LPF_ALPHA, 0, 0},
};

/* Index finger */
static void index_fk(const Finger *finger, float end_point[3])
{
    float end[3] = {0};
    float s1 = sinf(finger->cur_q[0]);
    float c1 = cosf(finger->cur_q[0]);
    float s2 = sinf(finger->cur_q[1]);
    float c2 = cosf(finger->cur_q[1]);
    float s23 = sinf(finger->cur_q[1] + finger->cur_q[2]);
    float c23 = cosf(finger->cur_q[1] + finger->cur_q[2]);
    float temp1 = INDEX_DH_A1 + INDEX_DH_A2 * c2 + INDEX_DH_A3 * c23;
    end[0] = temp1 * c1;
    end[1] = temp1 * s1;
    end[2] = INDEX_DH_A2 * s2 + INDEX_DH_A3 * s23;
    applyTransformation(&finger->tf_PS, end, end_point);
}

static const FingerTuning index_tuning = {
    .K_d = {1000.0f, 1500.0f, 19000.0f},
    .D_d = {45.0f, 80.0f, 1500.0f},
    .G_i = {0.0f, 0.0f, 0.0f},
    .ffd_acc = {0.0f, 0.0f, 0.01f},
    .ffd_vel = {35.0f, 20.0f, 15.0f},
    .Ipos_offset = {5.0f, 5.0f, 10.0f},
    .Ineg_offset = {0.0f, 0.0f, 10.0f},
    .bl_current = {65.0f, 70.0f, 60.0f},
    .bl_cycle = {3, 4, 2},
    .bl_ang = {0.025f, 0.03f, 0.01f},
};

FingerSystem index_sys = {
    .tuning = &index_tuning,
    .forward = index_fk,
    .finger.joint_num = INDEX_JOINT_NUM,
    .finger.homing_offset = {INDEX_HOMING_OFFSET_MCP, INDEX_HOMING_OFFSET_PIP, INDEX_HOMING_OFFSET_DIP, 0.0f, 0.0f},
    .finger.joint_min_ang = {INDEX_MCP_MIN, INDEX_PIP_MIN, INDEX_DIP_MIN},
    .finger.joint_max_ang = {INDEX_MCP_MAX, INDEX_PIP_MAX, INDEX_DIP_MAX},
    .finger.DH_alpha = {INDEX_DH_ALPHA1, INDEX_DH_ALPHA2, INDEX_DH_ALPHA3, 0.0f, 0.0f},
    .finger.DH_d = {INDEX_DH_D1, INDEX_DH_D2, INDEX_DH_D3, 0.0f, 0.0f},
    .finger.DH_a = {INDEX_DH_A1, INDEX_DH_A2, INDEX_DH_A3, 0.0f, 0.0f},
    .finger.mass_link = {INDEX_MASS_LINK1, INDEX_MASS_LINK2, INDEX_MASS_LINK3, 0, 0},
    .finger.P_link_bdf = {{INDEX_MASS_POS_LINK1_X, INDEX_MASS_POS_LINK1_Y, INDEX_MASS_POS_LINK1_Z},
                          {INDEX_MASS_POS_LINK2_X, INDEX_MASS_POS_LINK2_Y, INDEX_MASS_POS_LINK2_Z},
                          {INDEX_MASS_POS_LINK3_X, INDEX_MASS_POS_LINK3_Y, INDEX_MASS_POS_LINK3_Z},
                          {0.0f, 0.0f, 0.0f},
                          {0.0f, 0.0f, 0.0f}},
    .finger.tf_PS.p = {INDEX_PALM_BASE_X, INDEX_PALM_BASE_Y, INDEX_PALM_BASE_Z},
    .finger.tf_PS.R = {{INDEX_PALM_BASE_R11, INDEX_PALM_BASE_R12, INDEX_PALM_BASE_R13},
                       {INDEX_PALM_BASE_R21, INDEX_PALM_BASE_R22, INDEX_PALM_BASE_R23},
                       {INDEX_PALM_BASE_R31, INDEX_PALM_BASE_R32, INDEX_PALM_BASE_R33}},
    .finger.tf_FSens.p = {INDEX_TF_FSENS_X, INDEX_TF_FSENS_Y, INDEX_TF_FSENS_Z},
    .finger.tf_FSens.R = {{INDEX_TF_FSENS_R11, INDEX_TF_FSENS_R12, INDEX_TF_FSENS_R13},
                          {INDEX_TF_FSENS_R21, INDEX_TF_FSENS_R22, INDEX_TF_FSENS_R23},
                          {INDEX_TF_FSENS_R31, INDEX_TF_FSENS_R32, INDEX_TF_FSENS_R33}},
    .finger.inertia_param = {{INDEX_LNK1_IXX, INDEX_LNK1_IYY, INDEX_LNK1_IZZ, INDEX_LNK1_IXY, INDEX_LNK1_IYZ, INDEX_LNK1_IXZ},
                             {INDEX_LNK2_IXX, INDEX_LNK2_IYY, INDEX_LNK2_IZZ, INDEX_LNK2_IXY, INDEX_LNK2_IYZ, INDEX_LNK2_IXZ},
                             {INDEX_LNK3_IXX, INDEX_LNK3_IYY, INDEX_LNK3_IZZ, INDEX_LNK3_IXY, INDEX_LNK3_IYZ, INDEX_LNK3_IXZ},
                             {0, 0, 0, 0, 0, 0},
                             {0, 0, 0, 0, 0, 0}},
    .finger.vel_filter_alpha = {VEL_LPF_ALPHA, VEL_LPF_ALPHA, VEL_LPF_ALPHA, 0, 0},
};

/* Middle finger */
static void middle_fk(const Finger *finger, float end_point[3])
{
    float end[3] = {0};
    float s1 = sinf(finger->cur_q[0]);
    float c1 = cosf(finger->cur_q[0]);
    float s2 = sinf(finger->cur_q[1]);
    float c2 = cosf(finger->cur_q[1]);
    float s23 = sinf(finger->cur_q[1] + finger->cur_q[2]);
    float c23 = cosf(finger->cur_q[1] + finger->cur_q[2]);
    float temp1 = MIDDLE_DH_A1 + MIDDLE_DH_A2 * c2 + MIDDLE_DH_A3 * c23;
    end[0] = temp1 * c1;
    end[1] = temp1 * s1;
    end[2] = MIDDLE_DH_A2 * s2 + MIDDLE_DH_A3 * s23;
    applyTransformation(&finger->tf_PS, end, end_point);
}

static const FingerTuning middle_tuning = {
    .K_d = {1100.0f, 1500.0f, 20000.0f},
    .D_d = {40.0f, 70.0f, 1000.0f},
    .G_i = {0.0f, 0.0f, 0.0f},
    .ffd_acc = {0.0f, 0.0f, 0.0f},
    .ffd_vel = {10.0f, 2.0f, 2.0f},
    .Ipos_offset = {5.0f, 10.0f, 10.0f},
    .Ineg_offset = {5.0f, 10.0f, 2.0f},
    .bl_current = {60.0f, 50.0f, 70.0f},
    .bl_cycle = {4, 4, 2},
    .bl_ang = {0.01f, 0.02f, 0.01f},
};

FingerSystem middle_sys = {
    .tuning = &middle_tuning,
    .forward = middle_fk,
    .finger.joint_num = MIDDLE_JOINT_NUM,
    .finger.homing_offset = {MIDDLE_HOMING_OFFSET_MCP, MIDDLE_HOMING_OFFSET_PIP, MIDDLE_HOMING_OFFSET_DIP, 0.0f, 0.0f},
    .finger.joint_min_ang = {MIDDLE_MCP_MIN, MIDDLE_PIP_MIN, MIDDLE_DIP_MIN},
    .finger.joint_max_ang = {MIDDLE_MCP_MAX, MIDDLE_PIP_MAX, MIDDLE_DIP_MAX},
    .finger.DH_alpha = {MIDDLE_DH_ALPHA1, MIDDLE_DH_ALPHA2, MIDDLE_DH_ALPHA3, 0.0f, 0.0f},
    .finger.DH_d = {MIDDLE_DH_D1, MIDDLE_DH_D2, MIDDLE_DH_D3, 0.0f, 0.0f},
    .finger.DH_a = {MIDDLE_DH_A1, MIDDLE_DH_A2, MIDDLE_DH_A3, 0.0f, 0.0f},
    .finger.mass_link = {MIDDLE_MASS_LINK1, MIDDLE_MASS_LINK2, MIDDLE_MASS_LINK3, 0, 0},
    .finger.P_link_bdf = {{MIDDLE_MASS_POS_LINK1_X, MIDDLE_MASS_POS_LINK1_Y, MIDDLE_MASS_POS_LINK1_Z},
                          {MIDDLE_MASS_POS_LINK2_X, MIDDLE_MASS_POS_LINK2_Y, MIDDLE_MASS_POS_LINK2_Z},
                          {MIDDLE_MASS_POS_LINK3_X, MIDDLE_MASS_POS_LINK3_Y, MIDDLE_MASS_POS_LINK3_Z},
                          {0.0f, 0.0f, 0.0f},
                          {0.0f, 0.0f, 0.0f}},
    .finger.tf_PS.p = {MIDDLE_PALM_BASE_X, MIDDLE_PALM_BASE_Y, MIDDLE_PALM_BASE_Z},
    .finger.tf_PS.R = {{MIDDLE_PALM_BASE_R11, MIDDLE_PALM_BASE_R12, MIDDLE_PALM_BASE_R13},
                       {MIDDLE_PALM_BASE_R21, MIDDLE_PALM_BASE_R22, MIDDLE_PALM_BASE_R23},
                       {MIDDLE_PALM_BASE_R31, MIDDLE_PALM_BASE_R32, MIDDLE_PALM_BASE_R33}},
    .finger.tf_FSens.p = {MIDDLE_TF_FSENS_X, MIDDLE_TF_FSENS_Y, MIDDLE_TF_FSENS_Z},
    .finger.tf_FSens.R = {{MIDDLE_TF_FSENS_R11, MIDDLE_TF_FSENS_R12, MIDDLE_TF_FSENS_R13},
                          {MIDDLE_TF_FSENS_R21, MIDDLE_TF_FSENS_R22, MIDDLE_TF_FSENS_R23},
                          {MIDDLE_TF_FSENS_R31, MIDDLE_TF_FSENS_R32, MIDDLE_TF_FSENS_R33}},
    .finger.inertia_param = {{MIDDLE_LNK1_IXX, MIDDLE_LNK1_IYY, MIDDLE_LNK1_IZZ, MIDDLE_LNK1_IXY, MIDDLE_LNK1_IYZ, MIDDLE_LNK1_IXZ},
                             {MIDDLE_LNK2_IXX, MIDDLE_LNK2_IYY, MIDDLE_LNK2_IZZ, MIDDLE_LNK2_IXY, MIDDLE_LNK2_IYZ, MIDDLE_LNK2_IXZ},
                             {MIDDLE_LNK3_IXX, MIDDLE_LNK3_IYY, MIDDLE_LNK3_IZZ, MIDDLE_LNK3_IXY, MIDDLE_LNK3_IYZ, MIDDLE_LNK3_IXZ},
                             {0, 0, 0, 0, 0, 0},
                             {0, 0, 0, 0, 0, 0}},
    .finger.vel_filter_alpha = {VEL_LPF_ALPHA, VEL_LPF_ALPHA, VEL_LPF_ALPHA, 0, 0},
};
