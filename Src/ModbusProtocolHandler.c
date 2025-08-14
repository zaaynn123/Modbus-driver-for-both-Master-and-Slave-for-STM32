/**
 * @file    ModbusProtocolHandler.c
 * @brief   Modbus RTU framing over a UART: master requests, slave dispatch and
 *          access to the slave register tables.
 *
 * Reception uses HAL_UARTEx_ReceiveToIdle_IT, so a frame ends when the line
 * goes idle. Every frame is CRC-checked before it is used.
 */
#include "ModbusProtocolHandler.h"

uint8_t RxData[MODBUS_BUFFER_SIZE];
uint8_t TxData[MODBUS_BUFFER_SIZE];
volatile uint16_t RxLength = 0;

static volatile bool ModbusTransaction = false;
static bool ModbusMode                 = KMODBUSMASTER;
static uint8_t LastSlaveAddress        = 0;
static bool SuppressReply              = false; /* set while handling a broadcast */

/* ---------------------------------------------------------------------------
 * Low level
 * ------------------------------------------------------------------------- */

static void ModbusProtocolReceiverITInit(void)
{
    while (HAL_UARTEx_ReceiveToIdle_IT(&MODBUS_UART, RxData, MODBUS_BUFFER_SIZE) != HAL_OK)
    {
    }
}

/** True if the frame is long enough and its CRC matches. */
static bool ModbusFrameIsValid(const uint8_t *frame, uint16_t length)
{
    if ((length < 4U) || (length > MODBUS_BUFFER_SIZE))
    {
        return false;
    }
    uint16_t received = (uint16_t)(frame[length - 2U] | (frame[length - 1U] << 8));
    return crc16(frame, (uint16_t)(length - 2U)) == received;
}

void ModbusProtocolTransmit(uint8_t *data, uint16_t length)
{
    if (SuppressReply)
    {
        return; /* broadcast requests are never answered */
    }

#if defined(MODBUS_RS485_DE_PORT) && defined(MODBUS_RS485_DE_PIN)
    HAL_GPIO_WritePin(MODBUS_RS485_DE_PORT, MODBUS_RS485_DE_PIN, GPIO_PIN_SET);
#endif

    HAL_UART_Transmit(&MODBUS_UART, data, length, MODBUS_TX_TIMEOUT_MS);

#if defined(MODBUS_RS485_DE_PORT) && defined(MODBUS_RS485_DE_PIN)
    HAL_GPIO_WritePin(MODBUS_RS485_DE_PORT, MODBUS_RS485_DE_PIN, GPIO_PIN_RESET);
#endif
}

/* ---------------------------------------------------------------------------
 * Mode and reception
 * ------------------------------------------------------------------------- */

/**
 * @brief Select master or slave mode and start listening on the UART.
 * @param mode KMODBUSMASTER or KMODBUSSLAVE
 */
void ModbusProtocolChooseMode(bool mode)
{
    ModbusMode = mode;
    ModbusProtocolReceiverITInit();
}

static bool ModbusIsWriteFunction(uint8_t functionCode)
{
    return (functionCode == KFC_SINGLE_COIL_REGISTER_WRITE) || (functionCode == KFC_SINGLE_REGISTER_WRITE) ||
           (functionCode == KFC_MULTIPLE_COIL_REGISTER_WRITE) || (functionCode == KFC_MULTIPLE_REGISTER_WRITE);
}

static void ModbusSlaveHandleRequest(void)
{
    switch (RxData[1])
    {
    case KFC_HOLDING_REGISTER_READ:
        readHoldingRegs();
        break;
    case KFC_INPUT_REGISTER_READ:
        readInputRegs();
        break;
    case KFC_COIL_REGISTER_READ:
        readCoils();
        break;
    case KFC_DISCRETE_REGISTER_READ:
        readInputs();
        break;
    case KFC_SINGLE_REGISTER_WRITE:
        writeSingleReg();
        break;
    case KFC_MULTIPLE_REGISTER_WRITE:
        writeHoldingRegs();
        break;
    case KFC_SINGLE_COIL_REGISTER_WRITE:
        writeSingleCoil();
        break;
    case KFC_MULTIPLE_COIL_REGISTER_WRITE:
        writeMultiCoils();
        break;
    default:
        modbusException(ILLEGAL_FUNCTION);
        break;
    }
}

/**
 * @brief Handle one received frame. Called from the UART idle-line interrupt.
 *
 * Frames with a bad CRC are dropped silently, as the specification requires.
 * In slave mode, requests for another address are ignored, and broadcast
 * writes (address 0) are carried out without a reply. In master mode, a
 * reply only counts if it comes from the slave that was addressed.
 */
void ModbusProtocolRxEventHandler(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance != MODBUS_UART.Instance)
    {
        return;
    }

    if (ModbusFrameIsValid(RxData, Size))
    {
        RxLength = Size;

        if (ModbusMode == KMODBUSMASTER)
        {
            if (RxData[0] == LastSlaveAddress)
            {
                ModbusTransaction = true;
            }
        }
        else if (RxData[0] == SLAVE_ID)
        {
            ModbusSlaveHandleRequest();
        }
        else if ((RxData[0] == MODBUS_BROADCAST_ADDRESS) && ModbusIsWriteFunction(RxData[1]))
        {
            /* Broadcast: carry out the write but send no reply, not even an
             * exception. Broadcast reads are meaningless and are ignored. */
            SuppressReply = true;
            ModbusSlaveHandleRequest();
            SuppressReply = false;
        }
    }

    ModbusProtocolReceiverITInit();
}

#if MODBUS_DEFINE_HAL_CALLBACK
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    ModbusProtocolRxEventHandler(huart, Size);
}
#endif

/* ---------------------------------------------------------------------------
 * Master
 * ------------------------------------------------------------------------- */

bool ModbusProtocolGetTransactionStatus(void)
{
    return ModbusTransaction;
}

void ModbusProtocolSetTransactionStatus(bool state)
{
    ModbusTransaction = state;
}

/**
 * @brief  Build and send one master request.
 *
 * @param slaveAddress    Slave to address (1 to 247).
 * @param functionCode    One of ModbusFunctionCode.
 * @param firstRegAddress First register or coil address (0-based).
 * @param pointerNumber   For reads and multiple writes: number of registers or
 *                        coils. For single writes: the value to write
 *                        (0xFF00 / 0x0000 for a coil).
 * @param writeData       Data for FC 0x0F and 0x10, as 16-bit words sent high
 *                        byte first. If byteSize is odd, the last byte is
 *                        taken from the low byte of the last word.
 * @param byteSize        Number of data bytes for FC 0x0F and 0x10.
 * @return false if the arguments do not fit in one Modbus frame.
 */
bool ModbusMasterProtocolOperation(uint8_t slaveAddress, uint8_t functionCode, uint16_t firstRegAddress,
                                   uint16_t pointerNumber, const uint16_t *writeData, uint8_t byteSize)
{
    LastSlaveAddress = slaveAddress;

    TxData[0] = slaveAddress;
    TxData[1] = functionCode;
    TxData[2] = (uint8_t)(firstRegAddress >> 8);
    TxData[3] = (uint8_t)(firstRegAddress & 0xFFU);
    TxData[4] = (uint8_t)(pointerNumber >> 8);
    TxData[5] = (uint8_t)(pointerNumber & 0xFFU);

    uint16_t length = 6;

    if ((functionCode == KFC_MULTIPLE_COIL_REGISTER_WRITE) || (functionCode == KFC_MULTIPLE_REGISTER_WRITE))
    {
        if ((writeData == NULL) || (byteSize == 0U) || (byteSize > MODBUS_MAX_WRITE_BYTES))
        {
            return false;
        }

        TxData[6] = byteSize;
        for (uint8_t i = 0; i < byteSize; i++)
        {
            uint16_t word    = writeData[i / 2U];
            bool lastOddByte = ((byteSize % 2U) != 0U) && (i == (uint8_t)(byteSize - 1U));
            bool useHighByte = ((i % 2U) == 0U) && !lastOddByte;
            TxData[7U + i]   = useHighByte ? (uint8_t)(word >> 8) : (uint8_t)(word & 0xFFU);
        }
        length = (uint16_t)(7U + byteSize);
    }

    uint16_t crc        = crc16(TxData, length);
    TxData[length]      = (uint8_t)(crc & 0xFFU);
    TxData[length + 1U] = (uint8_t)(crc >> 8);

    ModbusProtocolTransmit(TxData, (uint16_t)(length + 2U));
    return true;
}

/**
 * @brief  Last reply received in master mode.
 * @param  length Set to the frame length including the CRC (may be NULL).
 * @return Pointer to the frame: [0] slave ID, [1] function code, then data.
 */
const uint8_t *ModbusProtocolGetResponse(uint16_t *length)
{
    if (length != NULL)
    {
        *length = RxLength;
    }
    return RxData;
}

/** True if the last reply was an exception (function code with MSB set). */
bool ModbusProtocolResponseIsException(void)
{
    return (RxData[1] & 0x80U) != 0U;
}

/* ---------------------------------------------------------------------------
 * Slave register tables. Out-of-range indexes are ignored on write and read
 * as 0 / false.
 * ------------------------------------------------------------------------- */

static void setBit(uint8_t *table, uint16_t index, uint16_t value)
{
    uint8_t mask = (uint8_t)(1U << (index % 8U));
    if (value)
    {
        table[index / 8U] |= mask;
    }
    else
    {
        table[index / 8U] &= (uint8_t)~mask;
    }
}

static bool getBit(const uint8_t *table, uint16_t index)
{
    return ((table[index / 8U] >> (index % 8U)) & 0x01U) != 0U;
}

void ModbusProtocolSetInputRegister(uint8_t index, uint16_t value)
{
    if (index < MODBUS_NUM_INPUT_REGS)
    {
        ModbusInputGetterFunction()[index] = value;
    }
}

void ModbusProtocolSetHoldingRegister(uint8_t index, uint16_t value)
{
    if (index < MODBUS_NUM_HOLDING_REGS)
    {
        ModbusHoldingGetterFunction()[index] = value;
    }
}

void ModbusProtocolSetCoilRegister(uint8_t index, uint16_t value)
{
    if (index < MODBUS_NUM_COILS)
    {
        setBit(ModbusCoilGetterFunction(), index, value);
    }
}

void ModbusProtocolSetDiscreteRegister(uint8_t index, uint16_t value)
{
    if (index < MODBUS_NUM_DISCRETE_INPUTS)
    {
        setBit(ModbusDiscreteGetterFunction(), index, value);
    }
}

uint16_t ModbusProtocolGetInputRegister(uint8_t index)
{
    return (index < MODBUS_NUM_INPUT_REGS) ? ModbusInputGetterFunction()[index] : 0U;
}

uint16_t ModbusProtocolGetHoldingRegister(uint8_t index)
{
    return (index < MODBUS_NUM_HOLDING_REGS) ? ModbusHoldingGetterFunction()[index] : 0U;
}

bool ModbusProtocolGetCoilRegister(uint8_t index)
{
    return (index < MODBUS_NUM_COILS) ? getBit(ModbusCoilGetterFunction(), index) : false;
}

bool ModbusProtocolGetDiscreteRegister(uint8_t index)
{
    return (index < MODBUS_NUM_DISCRETE_INPUTS) ? getBit(ModbusDiscreteGetterFunction(), index) : false;
}
