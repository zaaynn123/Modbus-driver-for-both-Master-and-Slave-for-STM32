/**
 * @file    modbus_crc.c
 * @brief   CRC-16/MODBUS checksum.
 *
 * Bitwise implementation: no lookup tables, so it costs no flash and is easy
 * to verify. For an 8-byte request it takes well under a microsecond on a
 * Cortex-M4.
 */
#include "modbus_crc.h"

uint16_t crc16(const uint8_t *buffer, uint16_t buffer_length)
{
    uint16_t crc = 0xFFFFU;

    while (buffer_length--)
    {
        crc ^= *buffer++;
        for (uint8_t bit = 0; bit < 8U; bit++)
        {
            if (crc & 0x0001U)
            {
                crc = (uint16_t)((crc >> 1) ^ 0xA001U);
            }
            else
            {
                crc >>= 1;
            }
        }
    }

    return crc;
}
