#ifndef APP_PORT_H
#define APP_PORT_H

#include "dxl_bus.h"
#include "my_canbus.h"

/* Whole-target setting. 0 is for isolated bench tests only: PA0 still
 * latches for diagnostics but cannot interrupt startup or stop motion. */
#ifndef APP_BUTTON_ESTOP_ENABLE
#define APP_BUTTON_ESTOP_ENABLE 1
#endif
_Static_assert(APP_BUTTON_ESTOP_ENABLE == 0 || APP_BUTTON_ESTOP_ENABLE == 1,
               "APP_BUTTON_ESTOP_ENABLE must be 0 or 1");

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
static inline bool Board_ButtonStopRequested(void)
{
    /* Always sample the pin, including a button held across reset. */
    return Board_ButtonPressed() && APP_BUTTON_ESTOP_ENABLE;
}
/* Only an enabled stop request can interrupt the startup delay. */
void Board_WaitStartupMs(uint32_t ms);
void Board_StopIO(void);
bool Board_BusQuiet(void);
bool Board_SampleBusQuiet(void);
void Board_SetRecoveryLed(bool on);
void Board_StartHaltedLeds(void);
void Board_PollHaltedLeds(void);
void Board_Fatal(void);

#endif
