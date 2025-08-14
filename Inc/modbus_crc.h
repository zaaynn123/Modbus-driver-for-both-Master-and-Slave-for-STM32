/**
 * @file    modbus_crc.h
 * @brief   CRC-16/MODBUS checksum used to protect every RTU frame.
 */
#ifndef INC_MODBUS_CRC_H_
#define INC_MODBUS_CRC_H_

#include <stdint.h>

/**
 * @brief  Compute the Modbus RTU CRC (polynomial 0xA001, initial value 0xFFFF).
 * @param  buffer         Bytes to check.
 * @param  buffer_length  Number of bytes.
 * @return CRC value. Send the low byte first, then the high byte.
 */
uint16_t crc16(const uint8_t *buffer, uint16_t buffer_length);

#endif /* INC_MODBUS_CRC_H_ */
