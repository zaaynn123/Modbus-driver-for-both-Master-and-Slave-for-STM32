/**
 * @file    ModbusProtocolHandler.h
 * @brief   Modbus RTU framing over a UART: master requests, slave dispatch and
 *          access to the slave register tables.
 */
#ifndef INC_MODBUSPROTOCOLHANDLER_H_
#define INC_MODBUSPROTOCOLHANDLER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "modbus_config.h"
#include "modbusSlave.h"

/** Supported Modbus function codes */
typedef enum
{
    KFC_COIL_REGISTER_READ           = 0x01,
    KFC_DISCRETE_REGISTER_READ       = 0x02,
    KFC_HOLDING_REGISTER_READ        = 0x03,
    KFC_INPUT_REGISTER_READ          = 0x04,
    KFC_SINGLE_COIL_REGISTER_WRITE   = 0x05,
    KFC_SINGLE_REGISTER_WRITE        = 0x06,
    KFC_MULTIPLE_COIL_REGISTER_WRITE = 0x0F,
    KFC_MULTIPLE_REGISTER_WRITE      = 0x10,
} ModbusFunctionCode;

/** Operating mode */
typedef enum
{
    KMODBUSMASTER = 0,
    KMODBUSSLAVE  = 1,
} ModbusSelectMode;

/** Address used by a master to send a write to every slave at once. */
#define MODBUS_BROADCAST_ADDRESS 0U

/** Largest data block a master can write in one request (123 registers). */
#define MODBUS_MAX_WRITE_BYTES 246U

/* Frame buffers shared with the slave handlers */
extern uint8_t RxData[MODBUS_BUFFER_SIZE];
extern uint8_t TxData[MODBUS_BUFFER_SIZE];
extern volatile uint16_t RxLength; /* length of the last valid frame */

/* Mode and reception */
void ModbusProtocolChooseMode(bool mode);
void ModbusProtocolRxEventHandler(UART_HandleTypeDef *huart, uint16_t Size);
void ModbusProtocolTransmit(uint8_t *data, uint16_t length);

/* Master */
bool ModbusMasterProtocolOperation(uint8_t slaveAddress, uint8_t functionCode, uint16_t firstRegAddress,
                                   uint16_t pointerNumber, const uint16_t *writeData, uint8_t byteSize);
bool ModbusProtocolGetTransactionStatus(void);
void ModbusProtocolSetTransactionStatus(bool state);
const uint8_t *ModbusProtocolGetResponse(uint16_t *length);
bool ModbusProtocolResponseIsException(void);

/* Slave register tables */
void ModbusProtocolSetInputRegister(uint8_t index, uint16_t value);
void ModbusProtocolSetHoldingRegister(uint8_t index, uint16_t value);
void ModbusProtocolSetCoilRegister(uint8_t index, uint16_t value);
void ModbusProtocolSetDiscreteRegister(uint8_t index, uint16_t value);
bool ModbusProtocolGetCoilRegister(uint8_t index);
bool ModbusProtocolGetDiscreteRegister(uint8_t index);
uint16_t ModbusProtocolGetInputRegister(uint8_t index);
uint16_t ModbusProtocolGetHoldingRegister(uint8_t index);

/* Earlier spellings, kept so existing application code still builds */
#define ModbusProtocolGetTranscationStatus ModbusProtocolGetTransactionStatus
#define ModbusProtocolSetTranscationStatus ModbusProtocolSetTransactionStatus

#endif /* INC_MODBUSPROTOCOLHANDLER_H_ */
