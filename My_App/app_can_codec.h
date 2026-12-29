#ifndef APP_CAN_CODEC_H
#define APP_CAN_CODEC_H

#include "app_report.h"
#include "hand_status.h"
#include "hand_command.h"
#include "my_canbus.h"

typedef enum { CAN_IGNORE, CAN_PING, CAN_SUBSCRIBE, CAN_COMMAND } AppCanAction;
typedef struct {
    HandCommand command;
    HandReportType report;
    float frequency_hz;
} AppCanMessage;

AppCanAction AppCan_Decode(const CAN_Frame *frame, AppCanMessage *message);
CAN_Frame AppCan_EncodeStatus(HandStatus status, bool event);
CAN_Frame AppCan_EncodeFinger(uint8_t finger, HandFingerState state, HandStatus status);
CAN_Frame AppCan_EncodeJoint(uint8_t finger, uint8_t joint, HandJointState state);
CAN_Frame AppCan_EncodePose(uint8_t finger, const float param[6], bool rotation);

#endif
