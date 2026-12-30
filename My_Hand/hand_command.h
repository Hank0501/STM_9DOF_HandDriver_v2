#ifndef HAND_COMMAND_H
#define HAND_COMMAND_H

#include "hand_types.h"
#include "hand_status.h"

typedef enum {
    HAND_SET_MODE, HAND_TRIGGER_MODE, HAND_QUEUE_POINT, HAND_ENABLE_TRAJECTORY,
    HAND_CONTACT_POSITION, HAND_CONTACT_ROTATION, HAND_SET_FORCE, HAND_SET_TORQUE,
    HAND_TRIGGER_WRENCH, HAND_GRAVITY, HAND_STALL_SETTINGS, HAND_CLEAR_WARNING
} HandCommandKind;

/* Decoded physical units, independent of the wire protocol. */
typedef struct {
    HandCommandKind kind;
    uint8_t finger; /* single target */
    uint8_t mask;   /* group trigger or enable bits */
    union {
        uint8_t mode;
        struct { uint8_t joint; float time, pos, vel; } point;
        struct { bool basis[6]; float value[3]; } contact;
        float vector[3]; /* N, N-mm or m/s^2 */
        struct { float time, error, velocity, torque; } stall;
    } data;
} HandCommand;

typedef struct {
    uint8_t mode, warningMask;
    bool completed;
    float maxStall;
} HandFingerState;

typedef struct {
    float progress, position, stall;
    uint16_t warnings;
} HandJointState;

void Hand_ApplyCommand(HandModel *model, HandStatus *status, const HandCommand *cmd);
/* Refresh only HAND_WARN_FINGER after joint warnings may have changed. */
void Hand_RefreshFingerWarning(const HandModel *model, HandStatus *status);
HandFingerState Hand_GetFingerState(const HandModel *model, unsigned finger);
unsigned Hand_JointCount(const HandModel *model, unsigned finger);
HandJointState Hand_GetJointState(const HandModel *model, unsigned finger, unsigned joint);
void Hand_GetSensorPose(const HandModel *model, unsigned finger, float param[6]);

#endif
