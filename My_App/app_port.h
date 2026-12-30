#ifndef APP_PORT_H
#define APP_PORT_H

#include "dxl_bus.h"
#include "my_canbus.h"

/* The board supplies a persistent bus and its wiring. App attaches the motors. */
DXL_Bus *Board_Init(DXL_BusConfig *config);
bool Board_ConfigureCAN(void);
bool Board_StartCAN(void);
bool Board_StartDiagnosticCAN(void);
bool Board_ReadDiagnostic(CAN_Frame *frame);
bool Board_CanBusOff(void);
bool Board_CanRxOverrun(void);
/* Publish the schedule origin with App_OnControlStart before enabling ticks. */
bool Board_StartTimers(uint32_t controlPeriodUs);
bool Board_CanSend(void);
bool Board_Send(CAN_Frame *frame);
bool Board_ButtonPressed(void);
void Board_DelayMs(uint32_t ms);
void Board_StopIO(void);
bool Board_BusQuiet(void);
bool Board_SampleBusQuiet(void);
void Board_TriggerRecoveryLed(void);
void Board_SetHaltedLeds(void);
void Board_Fatal(void);

#endif
