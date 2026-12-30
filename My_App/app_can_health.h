#ifndef APP_CAN_HEALTH_H
#define APP_CAN_HEALTH_H

#include <stdbool.h>
#include <stdint.h>

/* Local diagnostics for HAND_FAULT_CAN_RX and HAND_FAULT_CAN_TX. */
typedef enum {
    CAN_DETAIL_NONE = 0,
    CAN_DETAIL_RX_FIFO_OVERRUN,
    CAN_DETAIL_RX_QUEUE_FULL,
    CAN_DETAIL_RX_READ_FAILED,
    CAN_DETAIL_TX_SUBMIT_FAILED,
    CAN_DETAIL_TX_STALLED
} AppCanFaultDetail;

typedef struct {
    bool started;
    bool faultEventPending;
    bool txWaiting;
    volatile AppCanFaultDetail faultDetail; /* RX IRQ publishes before pendingIrqFault. */
    uint32_t txWaitStartUs;
    uint32_t txDropCount;
    uint32_t invalidFrameCount;
} AppCanHealth;

#endif
