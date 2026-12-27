/*
 * crc16.h - CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final XOR)
 * Check value: Crc16("123456789", 9) == 0x29B1
 */
#ifndef INC_CRC16_H_
#define INC_CRC16_H_

#include <stdint.h>

uint16_t Crc16(const uint8_t *data, uint32_t len);

#endif /* INC_CRC16_H_ */
