#ifndef APP_H
#define APP_H

#include "app_can_health.h"
#include "my_canbus.h"

void App_Init(void);
void App_Poll(void);

/* Time in microseconds from the same clock used by the servo bus. */
void App_OnControlStart(uint32_t nowUs);
void App_OnControlTick(uint32_t nowUs);
void App_OnReportTick(void);

/* Copy one RX frame. On read or enqueue failure, signal the foreground. */
bool App_OnCanRx(CAN_Frame *frame);
void App_OnCanRxFault(AppCanFaultDetail detail);

#endif
