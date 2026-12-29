#ifndef HAND_XM430_H
#define HAND_XM430_H

#include "hand_control.h"

#define HAND_FEEDBACK_BYTES 10u
#if DXL_MAX_DEVICES < HAND_AXIS_COUNT || DXL_MAX_DATA < HAND_FEEDBACK_BYTES
#error Insufficient DXL capacity for hand feedback
#endif

DXL_Result Hand_ReadFeedback(DXL_Group *group, DXL_ReadMode mode, HandFeedback *feedback,
                             DXL_Time time);

bool Hand_Attach(HandControlContext *h, const DXL_BusConfig *config, DXL_Device devices[HAND_AXIS_COUNT]);
bool Hand_Prepare(HandControlContext *h, bool tryFast);
bool Hand_Enable(HandControlContext *h);
bool Hand_ReadInitialFeedback(HandControlContext *h);
DXL_Result Hand_WriteCurrents(HandControlContext *h, const float *goals, DXL_Time end);
void Hand_TryStopMotors(HandControlContext *h, bool (*quiet)(void));

#endif
