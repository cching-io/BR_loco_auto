/*
 * crc16.c - CRC-16/CCITT-FALSE
 * No HAL here on purpose: this file also compiles and tests on a PC.
 */
#include "crc16.h"

uint16_t Crc16(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFF;                         // start value

    for (uint32_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;             // bring byte into the top 8 bits

        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;   // top bit 1: divisor fits
            else              crc = crc << 1;              // top bit 0: move on
        }
    }
    return crc;
}
