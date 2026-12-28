#ifndef FAKE_SERVOS_H
#define FAKE_SERVOS_H

#include "fake.h"
#include "my_dynamixel.h"
#include <string.h>

/* Nine simulated XM430s. The real DXL driver constructs every request. */
static uint8_t torque[10], mode[10], delay[10], drive, rejectEnable, alert;
static uint8_t oldFirmware, missing, badModel;
static uint16_t currentLimit = 100;
static unsigned fastReads, standardReads;
static bool corrupt, readDone;
static bool stoppingHand, noReply, badHeader;
static uint16_t goalRaw[10];
static uint8_t ignoreZero, ignoreGroupZero, corruptAxis, failGoalRead;
static unsigned zeroWrites, zeroRetries;
static unsigned writes, stops, settingWrites;
static void check_current(const uint8_t *tx, uint16_t size);

static void respond(const uint8_t *tx, uint16_t size)
{
    f.size = 0;
    uint8_t id = tx[4];
    uint8_t data[10] = {0};
    if (tx[7] == INSTRUCTION_PING) {
        if (id != missing)
            fake_status(id, 0, (uint8_t[]){id == badModel ? 0 : 0xfc, 3,
                                          id == oldFirmware ? 44 : 45}, 3);
    } else if (tx[7] == INSTRUCTION_READ) {
        switch (tx[8]) {
        case XM430_ADDR_STATUS_RETURN_LEVEL: data[0] = 2; break;
        case XM430_ADDR_TORQUE_ENABLE: data[0] = torque[id]; break;
        case XM430_ADDR_HARDWARE_ERROR_STATUS:
            if (!stops)
                f.orderingFault = true;
            fake_status(id, 0x80, (uint8_t[]){4}, 1);
            return;
        case XM430_ADDR_OPERATING_MODE: data[0] = mode[id]; break;
        case XM430_ADDR_RETURN_DELAY_TIME: data[0] = delay[id]; break;
        case XM430_ADDR_DRIVE_MODE: data[0] = drive; break;
        case XM430_ADDR_CURRENT_LIMIT:
            data[0] = (uint8_t)currentLimit;
            data[1] = (uint8_t)(currentLimit >> 8);
            break;
        case XM430_ADDR_GOAL_CURRENT:
            if (id == failGoalRead)
                return;
            data[0] = (uint8_t)goalRaw[id];
            data[1] = (uint8_t)(goalRaw[id] >> 8);
            break;
        default: f.orderingFault = true;
        }
        fake_status(id, 0, data, tx[10]);
    } else if (tx[7] == INSTRUCTION_WRITE) {
        switch (tx[8]) {
        case XM430_ADDR_TORQUE_ENABLE:
            if (id != rejectEnable || tx[10] == 0)
                torque[id] = tx[10];
            break;
        case XM430_ADDR_OPERATING_MODE: mode[id] = tx[10]; ++settingWrites; break;
        case XM430_ADDR_RETURN_DELAY_TIME: delay[id] = tx[10]; ++settingWrites; break;
        case XM430_ADDR_GOAL_CURRENT:
            if ((torque[id] && !stoppingHand) || dxl_u16(tx + 10) != 0)
                f.orderingFault = true;
            if (stoppingHand)
                ++zeroRetries;
            if (id != ignoreZero)
                goalRaw[id] = dxl_u16(tx + 10);
            break;
        default: f.orderingFault = true;
        }
        fake_status(id, 0, NULL, 0);
    } else if (tx[7] == INSTRUCTION_SYNC_READ || tx[7] == INSTRUCTION_FAST_SYNC_READ) {
        bool fast = tx[7] == INSTRUCTION_FAST_SYNC_READ;
        if (fast) {
            ++fastReads;
            memcpy(f.reply, (uint8_t[]){255,255,253,0,254,127,0,85}, 8);
            f.size = 8;
        } else {
            ++standardReads;
        }
        if (size != 23 || tx[8] != 126 || tx[10] != 10)
            f.orderingFault = true;
        for (int i = 1; i <= 9; ++i) {
            data[0] = (uint8_t)i;
            data[7] = 8;
            if (tx[11 + i] != (uint8_t)i)
                f.orderingFault = true;
            if (fast) {
                f.reply[f.size++] = i == alert ? 0x80 : 0;
                f.reply[f.size++] = (uint8_t)i;
                memcpy(f.reply + f.size, data, sizeof data);
                f.size += sizeof data;
                uint16_t crc = updateCRC(0, f.reply, f.size);
                f.reply[f.size++] = (uint8_t)crc;
                f.reply[f.size++] = (uint8_t)(crc >> 8);
            } else {
                fake_status(i, i == alert ? 0x80 : 0, data, 10);
                if (i == corruptAxis)
                    f.reply[f.size-1] ^= 1;
            }
        }
        if (corrupt)
            f.reply[f.size - 1] ^= 1;
        if (badHeader)
            f.reply[0] = 0;
        if (noReply)
            f.size = 0;
        readDone = true;
    } else if (tx[7] == INSTRUCTION_SYNC_WRITE && tx[8] == XM430_ADDR_GOAL_CURRENT) {
        if (stoppingHand) {
            ++zeroWrites;
            if (size != 41 || dxl_u16(tx+39) != updateCRC(0, tx, 39))
                f.orderingFault = true;
        } else {
            check_current(tx, size);
            ++writes;
        }
        for (unsigned i = 12; i + 2 < size - 2u; i += 3) {
            uint8_t target = tx[i];
            uint16_t raw = dxl_u16(tx + i + 1);
            if (target < 1 || target > 9 || (stoppingHand && (raw || target != (i-12)/3+1)))
                f.orderingFault = true;
            else if (!stoppingHand || (target != ignoreZero && target != ignoreGroupZero))
                goalRaw[target] = raw;
        }
    } else if (tx[7] == INSTRUCTION_SYNC_WRITE && tx[8] == XM430_ADDR_TORQUE_ENABLE) {
        ++stops;
        if (size != 14 + 2 * (9 - (badModel != 0) - (missing != 0)) ||
            tx[4] != 254 || dxl_u16(tx + 10) != 1)
            f.orderingFault = true;
        for (unsigned i = 12; i + 1 < size - 2u; i += 2) {
            uint8_t target = tx[i];
            if (!target || target > 9 || target == badModel || target == missing || tx[i + 1] != 0)
                f.orderingFault = true;
            else
                torque[target] = 0;
        }
    } else
        f.orderingFault = true;
}

/* The library fake routes DMA callbacks to f.bus. Let Hand_Attach do
 * the actual bus initialization for the integration tests. */
static inline DXL_BusConfig servo_config(void)
{
    fake_init();
    f.bus = (DXL_Bus){0};
    f.step = 8;
    f.respond = respond;
    return (DXL_BusConfig){&f.uart, &f.gpio, 1, fake_now, DXL_RECOVERY_MANUAL};
}

#endif
