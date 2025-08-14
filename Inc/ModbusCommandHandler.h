/**
 * @file    ModbusCommandHandler.h
 * @brief   Application-level API of the Modbus RTU driver.
 *
 * This is the only header application code needs to include.
 */
#ifndef INC_MODBUSCOMMANDHANDLER_H_
#define INC_MODBUSCOMMANDHANDLER_H_

#include <stdbool.h>
#include <stdint.h>
#include "ModbusProtocolHandler.h"

/** Values for a single-coil write (FC 0x05) */
typedef enum
{
    KSINGLECOILRESET = 0x0000,
    KSINGLECOILSET   = 0xFF00,
} SingleCoilOperation;

/** Slave register tables */
typedef enum
{
    KHOLDING_REGISTER,
    KINPUT_REGISTER,
    KDISCRETE_REGISTER,
    KCOIL_REGISTER,
} ModbusRegisters;

/** Select KMODBUSMASTER or KMODBUSSLAVE and start listening. */
void ModbusCommandSelectMode(bool mode);

/**
 * Send a master request and wait for the reply, resending up to
 * MODBUS_MASTER_RETRIES times. Returns true once a valid reply arrives;
 * read it with ModbusProtocolGetResponse(). Arguments are described in
 * ModbusMasterProtocolOperation().
 */
bool ModbusCommandMasterPerform(uint8_t slaveAddress, uint8_t functionCode, uint16_t firstRegAddress,
                                uint16_t pointerNumber, const uint16_t *writeData, uint8_t byteSize);

/** Write or read one entry of the slave's own register tables. */
void ModbusCommandSetRegister(uint8_t registerType, uint8_t index, uint16_t value);
uint16_t ModbusCommandGetRegister(uint8_t registerType, uint8_t index);

#endif /* INC_MODBUSCOMMANDHANDLER_H_ */
