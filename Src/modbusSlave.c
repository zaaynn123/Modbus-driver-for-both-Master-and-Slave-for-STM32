/**
 * @file    modbusSlave.c
 * @brief   Modbus RTU slave: register tables and request handlers.
 *
 * Based on the Modbus RTU slave example by ControllersTech
 * (controllerstech.com), reworked with input validation, configurable table
 * sizes and shared helpers for the read functions.
 *
 * Frame layouts (CRC is always 2 bytes, low byte first):
 *   Read request   | ID | FC | start hi | start lo | count hi | count lo | CRC |
 *   Read reply     | ID | FC | byte count | data ...                     | CRC |
 *   Write single   | ID | FC | addr hi  | addr lo  | value hi | value lo | CRC |
 *   Write multiple | ID | FC | start    | count    | byte count | data   | CRC |
 *   Exception      | ID | FC | 0x80 | exception code                    | CRC |
 */
#include <string.h>
#include "modbusSlave.h"
#include "ModbusProtocolHandler.h"

/* Request lengths, including the 2-byte CRC */
#define FIXED_REQUEST_LEN 8U /* FC 0x01 to 0x06 */
#define MULTI_HEADER_LEN 9U  /* FC 0x0F and 0x10, without the data bytes */

/* Limits from the Modbus Application Protocol Specification V1.1b3 */
#define MAX_READ_REGS 125U
#define MAX_READ_BITS 2000U
#define MAX_WRITE_REGS 123U
#define MAX_WRITE_BITS 1968U

#define BITS_TO_BYTES(n) (((n) + 7U) / 8U)

static uint16_t Holding_Registers_Database[MODBUS_NUM_HOLDING_REGS];
static uint16_t Input_Registers_Database[MODBUS_NUM_INPUT_REGS];
static uint8_t Coils_Database[BITS_TO_BYTES(MODBUS_NUM_COILS)];
static uint8_t Inputs_Database[BITS_TO_BYTES(MODBUS_NUM_DISCRETE_INPUTS)];

uint16_t *ModbusHoldingGetterFunction(void)
{
    return Holding_Registers_Database;
}

uint16_t *ModbusInputGetterFunction(void)
{
    return Input_Registers_Database;
}

uint8_t *ModbusCoilGetterFunction(void)
{
    return Coils_Database;
}

uint8_t *ModbusDiscreteGetterFunction(void)
{
    return Inputs_Database;
}

/* ---------------------------------------------------------------------------
 * Helpers
 * ------------------------------------------------------------------------- */

static uint16_t rxWord(uint16_t offset)
{
    return (uint16_t)((RxData[offset] << 8) | RxData[offset + 1U]);
}

/** True if [start, start + count) lies inside a table of @p size entries.
 *  Written so that it cannot wrap around, whatever the master sends. */
static uint8_t rangeIsValid(uint16_t start, uint16_t count, uint16_t size)
{
    return (start < size) && (count <= (uint16_t)(size - start));
}

static void echoRequestHeader(void)
{
    /* Write replies repeat the first six bytes of the request */
    TxData[0] = SLAVE_ID;
    TxData[1] = RxData[1];
    TxData[2] = RxData[2];
    TxData[3] = RxData[3];
    TxData[4] = RxData[4];
    TxData[5] = RxData[5];
    sendData(TxData, 6);
}

void sendData(uint8_t *data, int size)
{
    uint16_t crc   = crc16(data, (uint16_t)size);
    data[size]     = (uint8_t)(crc & 0xFFU); /* CRC low byte */
    data[size + 1] = (uint8_t)(crc >> 8);    /* CRC high byte */

    ModbusProtocolTransmit(data, (uint16_t)(size + 2));
}

void modbusException(uint8_t exceptioncode)
{
    TxData[0] = RxData[0];
    TxData[1] = RxData[1] | 0x80U; /* set the MSB of the function code */
    TxData[2] = exceptioncode;
    sendData(TxData, 3);
}

/* Shared body of FC 0x03 and FC 0x04 */
static uint8_t readRegisters(const uint16_t *table, uint16_t tableSize)
{
    if (RxLength != FIXED_REQUEST_LEN)
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }

    uint16_t startAddr = rxWord(2);
    uint16_t numRegs   = rxWord(4);

    if ((numRegs < 1U) || (numRegs > MAX_READ_REGS))
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }
    if (!rangeIsValid(startAddr, numRegs, tableSize))
    {
        modbusException(ILLEGAL_DATA_ADDRESS);
        return 0;
    }

    TxData[0]     = SLAVE_ID;
    TxData[1]     = RxData[1];
    TxData[2]     = (uint8_t)(numRegs * 2U);
    uint16_t indx = 3;

    for (uint16_t i = 0; i < numRegs; i++)
    {
        uint16_t value = table[startAddr + i];
        TxData[indx++] = (uint8_t)(value >> 8);
        TxData[indx++] = (uint8_t)(value & 0xFFU);
    }

    sendData(TxData, indx);
    return 1;
}

/* Shared body of FC 0x01 and FC 0x02. Bit 0 of the first data byte holds
 * the lowest requested address. */
static uint8_t readBits(const uint8_t *table, uint16_t tableSize)
{
    if (RxLength != FIXED_REQUEST_LEN)
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }

    uint16_t startAddr = rxWord(2);
    uint16_t numBits   = rxWord(4);

    if ((numBits < 1U) || (numBits > MAX_READ_BITS))
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }
    if (!rangeIsValid(startAddr, numBits, tableSize))
    {
        modbusException(ILLEGAL_DATA_ADDRESS);
        return 0;
    }

    uint16_t byteCount = (uint16_t)BITS_TO_BYTES(numBits);
    memset(&TxData[3], 0, byteCount);

    TxData[0] = SLAVE_ID;
    TxData[1] = RxData[1];
    TxData[2] = (uint8_t)byteCount;

    for (uint16_t i = 0; i < numBits; i++)
    {
        uint16_t addr = startAddr + i;
        if ((table[addr / 8U] >> (addr % 8U)) & 0x01U)
        {
            TxData[3U + i / 8U] |= (uint8_t)(1U << (i % 8U));
        }
    }

    sendData(TxData, (int)(3U + byteCount));
    return 1;
}

/* ---------------------------------------------------------------------------
 * Request handlers
 * ------------------------------------------------------------------------- */

uint8_t readHoldingRegs(void)
{
    return readRegisters(Holding_Registers_Database, MODBUS_NUM_HOLDING_REGS);
}

uint8_t readInputRegs(void)
{
    return readRegisters(Input_Registers_Database, MODBUS_NUM_INPUT_REGS);
}

uint8_t readCoils(void)
{
    return readBits(Coils_Database, MODBUS_NUM_COILS);
}

uint8_t readInputs(void)
{
    return readBits(Inputs_Database, MODBUS_NUM_DISCRETE_INPUTS);
}

uint8_t writeHoldingRegs(void)
{
    if (RxLength < MULTI_HEADER_LEN)
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }

    uint16_t startAddr = rxWord(2);
    uint16_t numRegs   = rxWord(4);
    uint8_t byteCount  = RxData[6];

    if ((numRegs < 1U) || (numRegs > MAX_WRITE_REGS) || (byteCount != numRegs * 2U) ||
        (RxLength != MULTI_HEADER_LEN + byteCount))
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }
    if (!rangeIsValid(startAddr, numRegs, MODBUS_NUM_HOLDING_REGS))
    {
        modbusException(ILLEGAL_DATA_ADDRESS);
        return 0;
    }

    for (uint16_t i = 0; i < numRegs; i++)
    {
        Holding_Registers_Database[startAddr + i] = rxWord((uint16_t)(7U + 2U * i));
    }

    echoRequestHeader();
    return 1;
}

uint8_t writeSingleReg(void)
{
    if (RxLength != FIXED_REQUEST_LEN)
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }

    uint16_t addr = rxWord(2);
    if (addr >= MODBUS_NUM_HOLDING_REGS)
    {
        modbusException(ILLEGAL_DATA_ADDRESS);
        return 0;
    }

    Holding_Registers_Database[addr] = rxWord(4);

    echoRequestHeader();
    return 1;
}

uint8_t writeSingleCoil(void)
{
    if (RxLength != FIXED_REQUEST_LEN)
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }

    uint16_t addr  = rxWord(2);
    uint16_t value = rxWord(4);

    if (addr >= MODBUS_NUM_COILS)
    {
        modbusException(ILLEGAL_DATA_ADDRESS);
        return 0;
    }

    /* Only 0xFF00 (on) and 0x0000 (off) are legal values */
    if (value == 0xFF00U)
    {
        Coils_Database[addr / 8U] |= (uint8_t)(1U << (addr % 8U));
    }
    else if (value == 0x0000U)
    {
        Coils_Database[addr / 8U] &= (uint8_t) ~(1U << (addr % 8U));
    }
    else
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }

    echoRequestHeader();
    return 1;
}

uint8_t writeMultiCoils(void)
{
    if (RxLength < MULTI_HEADER_LEN)
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }

    uint16_t startAddr = rxWord(2);
    uint16_t numCoils  = rxWord(4);
    uint8_t byteCount  = RxData[6];

    if ((numCoils < 1U) || (numCoils > MAX_WRITE_BITS) || (byteCount != BITS_TO_BYTES(numCoils)) ||
        (RxLength != MULTI_HEADER_LEN + byteCount))
    {
        modbusException(ILLEGAL_DATA_VALUE);
        return 0;
    }
    if (!rangeIsValid(startAddr, numCoils, MODBUS_NUM_COILS))
    {
        modbusException(ILLEGAL_DATA_ADDRESS);
        return 0;
    }

    for (uint16_t i = 0; i < numCoils; i++)
    {
        uint16_t addr = startAddr + i;
        uint8_t mask  = (uint8_t)(1U << (addr % 8U));

        if ((RxData[7U + i / 8U] >> (i % 8U)) & 0x01U)
        {
            Coils_Database[addr / 8U] |= mask;
        }
        else
        {
            Coils_Database[addr / 8U] &= (uint8_t)~mask;
        }
    }

    echoRequestHeader();
    return 1;
}
