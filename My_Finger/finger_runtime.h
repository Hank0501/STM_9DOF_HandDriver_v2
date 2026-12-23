#ifndef FINGER_RUNTIME_H
#define FINGER_RUNTIME_H

#include "finger_control.h"

typedef struct {
    FingerController controller;
    Finger finger;
    void (*forward)(const Finger *finger, float end_point[3]);
    const FingerTuning *tuning;
} FingerSystem;

typedef enum { FINGER_OK, FINGER_INVALID_MODE, FINGER_PROJECTION_FAILED } FingerResult;

/* The model supplies tuning. Only the controller is reset during initialization. */
void Finger_InitController(FingerSystem *sys, float control_period_s);
void Finger_UpdateJoint(FingerSystem *sys, int joint, float position_deg, float current_mA,
                        float sample_period_s, bool seed);

void Finger_ResyncJoint(FingerSystem *s, int j);
void Finger_ApplyMode(FingerSystem *s);
void Finger_EnableTrajectory(FingerSystem *s, bool enable);
void Finger_QueuePoint(FingerSystem *s, unsigned j, TrajectoryPoint point);
void Finger_SetContact(FingerSystem *s, const bool basis[6], const float value[3], bool rotation);
void Finger_ApplyWrench(FingerSystem *s);
void Finger_ClearWarnings(FingerSystem *s);
void Finger_SetModeBuffer(FingerSystem *s, uint8_t mode);
void Finger_SetWrenchBuffer(FingerSystem *s, const float value[3], bool torque);
void Finger_SetStallThresholds(FingerSystem *s, float time, float error, float velocity, float torque);
float Finger_GetMaxStalledLevel(const FingerSystem *s);
FingerResult Finger_UpdateControl(FingerSystem *s);

#endif
