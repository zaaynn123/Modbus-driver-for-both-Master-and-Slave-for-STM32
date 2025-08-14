/**
 * @file    ModbusCommandHandler.c
 * @brief   Application-level API of the Modbus RTU driver.
 */
#include "ModbusCommandHandler.h"

void ModbusCommandSelectMode(bool mode)
{
    ModbusProtocolChooseMode(mode);
}

bool ModbusCommandMasterPerform(uint8_t slaveAddress, uint8_t functionCode, uint16_t firstRegAddress,
                                uint16_t pointerNumber, const uint16_t *writeData, uint8_t byteSize)
{
    for (uint8_t attempt = 0; attempt < MODBUS_MASTER_RETRIES; attempt++)
    {
        ModbusProtocolSetTransactionStatus(false);

        if (!ModbusMasterProtocolOperation(slaveAddress, functionCode, firstRegAddress, pointerNumber, writeData,
                                           byteSize))
        {
            return false; /* request does not fit in a Modbus frame */
        }

        uint32_t start = HAL_GetTick();
        while ((HAL_GetTick() - start) < MODBUS_MASTER_TIMEOUT_MS)
        {
            if (ModbusProtocolGetTransactionStatus())
            {
                ModbusProtocolSetTransactionStatus(false);
                return true;
            }
        }
    }

    return false; /* no valid reply after all retries */
}

void ModbusCommandSetRegister(uint8_t registerType, uint8_t index, uint16_t value)
{
    switch (registerType)
    {
    case KHOLDING_REGISTER:
        ModbusProtocolSetHoldingRegister(index, value);
        break;
    case KINPUT_REGISTER:
        ModbusProtocolSetInputRegister(index, value);
        break;
    case KDISCRETE_REGISTER:
        ModbusProtocolSetDiscreteRegister(index, value);
        break;
    case KCOIL_REGISTER:
        ModbusProtocolSetCoilRegister(index, value);
        break;
    default:
        break;
    }
}

uint16_t ModbusCommandGetRegister(uint8_t registerType, uint8_t index)
{
    switch (registerType)
    {
    case KHOLDING_REGISTER:
        return ModbusProtocolGetHoldingRegister(index);
    case KINPUT_REGISTER:
        return ModbusProtocolGetInputRegister(index);
    case KDISCRETE_REGISTER:
        return ModbusProtocolGetDiscreteRegister(index);
    case KCOIL_REGISTER:
        return ModbusProtocolGetCoilRegister(index);
    default:
        return 0;
    }
}
