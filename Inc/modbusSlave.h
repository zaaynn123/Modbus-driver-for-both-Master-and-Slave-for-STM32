/**
 * @file    modbusSlave.h
 * @brief   Modbus RTU slave: register tables and request handlers.
 *
 * Based on the Modbus RTU slave example by ControllersTech
 * (controllerstech.com), reworked with input validation, configurable table
 * sizes and shared helpers.
 */
#ifndef INC_MODBUSSLAVE_H_
#define INC_MODBUSSLAVE_H_

#include <stdint.h>
#include "modbus_config.h"
#include "modbus_crc.h"

/* Modbus exception codes */
#define ILLEGAL_FUNCTION 0x01U
#define ILLEGAL_DATA_ADDRESS 0x02U
#define ILLEGAL_DATA_VALUE 0x03U

/* Access to the slave register tables */
uint16_t *ModbusHoldingGetterFunction(void);
uint16_t *ModbusInputGetterFunction(void);
uint8_t *ModbusCoilGetterFunction(void);
uint8_t *ModbusDiscreteGetterFunction(void);

/* Request handlers. Each one reads the request from RxData, sends the reply
 * (or an exception) and returns 1 on success, 0 on exception. */
uint8_t readHoldingRegs(void);  /* FC 0x03 */
uint8_t readInputRegs(void);    /* FC 0x04 */
uint8_t readCoils(void);        /* FC 0x01 */
uint8_t readInputs(void);       /* FC 0x02 */
uint8_t writeSingleReg(void);   /* FC 0x06 */
uint8_t writeHoldingRegs(void); /* FC 0x10 */
uint8_t writeSingleCoil(void);  /* FC 0x05 */
uint8_t writeMultiCoils(void);  /* FC 0x0F */

/** Send an exception reply for the request in RxData. */
void modbusException(uint8_t exceptioncode);

/** Append the CRC to @p data and transmit @p size + 2 bytes. */
void sendData(uint8_t *data, int size);

#endif /* INC_MODBUSSLAVE_H_ */
