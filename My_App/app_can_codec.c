#include "app_can_codec.h"
#include "my_can_table.h"
#include <math.h>

static uint16_t read_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void write_i16(uint8_t *p, int16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)((uint16_t)value >> 8);
}

static void read_vector(float out[3], const uint8_t *p, float scale)
{
    for (int j = 0; j < 3; ++j)
        out[j] = (float)(int16_t)read_u16(p + 2*j) * scale;
}

AppCanAction AppCan_Decode(const CAN_Frame *frame, AppCanMessage *m)
{
    const uint8_t *p = frame->data;
    HandCommand *cmd = &m->command;
    cmd->finger = p[0];
    cmd->mask = p[0];
    switch (frame->id) {
    case CANID_PING_REQ:
        return CAN_PING;
    case CANID_FINGER_MODE:
        cmd->kind = HAND_SET_MODE;
        cmd->data.mode = p[1];
        break;
    case CANID_FINGER_MODE_TRIG:
        cmd->kind = HAND_TRIGGER_MODE;
        break;
    case CANID_JOINT_POS_CMD:
        cmd->kind = HAND_QUEUE_POINT;
        cmd->data.point.joint = p[1];
        cmd->data.point.time = (float)read_u16(p + 2) * CAN_TIME_RESOLUTION;
        cmd->data.point.pos = (float)(int16_t)read_u16(p + 4) * CAN_POS_RESOLUTION;
        cmd->data.point.vel = (float)(int16_t)read_u16(p + 6) * CAN_VEL_RESOLUTION;
        break;
    case CANID_JOINT_POS_CMD_ENABLE:
        cmd->kind = HAND_ENABLE_TRAJECTORY;
        break;
    case CANID_FINGER_CONT_INFO_TRAN:
    case CANID_FINGER_CONT_INFO_ROT: {
        bool rot = frame->id == CANID_FINGER_CONT_INFO_ROT;
        cmd->kind = rot ? HAND_CONTACT_ROTATION : HAND_CONTACT_POSITION;
        for (int j = 0; j < 6; ++j)
            cmd->data.contact.basis[j] = (p[1] >> (5-j)) & 1u;
        read_vector(cmd->data.contact.value, p+2, rot ? CAN_TF_ROT_RESOLUTION : CAN_TF_TRANS_RESOLUTION);
        break;
    }
    case CANID_FINGER_FORCE_CMD:
        cmd->kind = HAND_SET_FORCE;
        read_vector(cmd->data.vector, p+1, CAN_FORCE_RESOLUTION);
        break;
    case CANID_FINGER_TORQUE_CMD:
        cmd->kind = HAND_SET_TORQUE;
        read_vector(cmd->data.vector, p+1, CAN_TORQUE_RESOLUTION);
        break;
    case CANID_FINGER_WRENCH_CMD_TRIG:
        cmd->kind = HAND_TRIGGER_WRENCH;
        break;
    case CANID_GRAV_IN_PALM:
        cmd->kind = HAND_GRAVITY;
        read_vector(cmd->data.vector, p, CAN_GRAV_RESOLUTION);
        break;
    case CANID_SETTING_STALLED_PARAM:
        cmd->kind = HAND_STALL_SETTINGS;
        cmd->data.stall.time = p[1] * CAN_TIME_RESOLUTION;
        cmd->data.stall.error = (int8_t)p[2] * CAN_POS_RESOLUTION * 5.0f;
        cmd->data.stall.velocity = (int8_t)p[3] * CAN_VEL_RESOLUTION;
        cmd->data.stall.torque = (int8_t)p[4] * CAN_TAUM_RESOLUTION;
        break;
    case CANID_SETTING_RESP_FINGER_STATE:
    case CANID_SETTING_RESP_JOINT_STATE:
    case CANID_SETTING_RESP_TFPSENS:
        m->report = frame->id == CANID_SETTING_RESP_FINGER_STATE ? REPORT_FINGER :
                    frame->id == CANID_SETTING_RESP_JOINT_STATE ? REPORT_JOINT : REPORT_SENSOR;
        m->frequency_hz = p[1] * CAN_RESP_FREQ_RESOLUTION;
        return CAN_SUBSCRIBE;
    case CANID_CLEAR_WARNING:
        cmd->kind = HAND_CLEAR_WARNING;
        break;
    default:
        return CAN_IGNORE;
    }
    return CAN_COMMAND;
}

/* Clamp before conversion. Multiplication keeps 0.5 exactly at 127.5. */
static uint8_t unit_byte(float value)
{
    if (!(value > 0.0f))  /* includes NaN */
        return 0;
    if (value >= 1.0f)
        return UINT8_MAX;
    return (uint8_t)roundf(value * CAN_UNIT_BYTE_SCALE);
}

CAN_Frame AppCan_EncodeStatus(HandStatus s, bool event)
{
    CAN_Frame frame = {event ? CANID_HAND_ERROR_RESP : CANID_PING_RESP, 8, {0}};
    frame.data[0] = (uint8_t)s.state;
    frame.data[1] = (uint8_t)s.errorCode;
    frame.data[2] = (uint8_t)(s.errorCode >> 8);
    frame.data[3] = (uint8_t)s.warningFlags;
    frame.data[4] = (uint8_t)(s.warningFlags >> 8);
    /* Preserve the original invalid-parameter byte for control failures.
     * The controller records FingerResult independently of DXL diagnostics. */
    frame.data[5] = s.errorCode == HAND_ERROR_CONTROL_INVALID
        ? HAND_DETAIL_DXL_INVALID_PARAM : (uint8_t)s.dxlDetail;
    frame.data[6] = (uint8_t)s.stopFlags;
    frame.data[7] = (uint8_t)(s.stopFlags >> 8);
    return frame;
}

CAN_Frame AppCan_EncodeFinger(uint8_t finger, HandFingerState s, HandStatus status)
{
    return (CAN_Frame){CANID_FINGER_STATE_RESP, 8,
        {finger, s.mode, s.completed, unit_byte(s.maxStall), s.warningMask,
         (uint8_t)status.warningFlags, (uint8_t)(status.warningFlags >> 8), (uint8_t)status.state}};
}

CAN_Frame AppCan_EncodeJoint(uint8_t finger, uint8_t joint, HandJointState s)
{
    CAN_Frame f = {CANID_JOINT_STATE_RESP, 8, {finger, joint, unit_byte(s.progress)}};
    write_i16(f.data+3, (int16_t)roundf(s.position / CAN_POS_RESOLUTION));
    f.data[5] = unit_byte(s.stall);
    f.data[6] = (uint8_t)s.warnings;
    f.data[7] = (uint8_t)(s.warnings >> 8);
    return f;
}

CAN_Frame AppCan_EncodePose(uint8_t finger, const float param[6], bool rotation)
{
    CAN_Frame f = {rotation ? CANID_TF_PSENS_ROT_RESP : CANID_TF_PSENS_TRAN_RESP, 8, {finger}};
    float scale = rotation ? CAN_TF_ROT_RESOLUTION : CAN_TF_TRANS_RESOLUTION;
    for (int j = 0; j < 3; ++j)
        write_i16(f.data + 1 + 2*j, (int16_t)(int)roundf(param[j + (rotation ? 3 : 0)] / scale));
    return f;
}
