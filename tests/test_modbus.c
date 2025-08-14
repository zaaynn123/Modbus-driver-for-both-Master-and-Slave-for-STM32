/**
 * Host-side tests for the Modbus RTU driver.
 *
 * The HAL is replaced by stubs that record what the driver transmits, so each
 * test feeds a request frame in and checks the exact reply bytes.
 * Build and run with:  make -C tests
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "ModbusCommandHandler.h"

/* ---------------------------------------------------------------------------
 * HAL stubs
 * ------------------------------------------------------------------------- */

static int uart1_regs;
UART_HandleTypeDef huart1 = {&uart1_regs};

static uint8_t tx_frame[MODBUS_BUFFER_SIZE];
static uint16_t tx_len;
static int tx_count;
static uint32_t fake_tick;
static int reply_on_transmit; /* master tests: slave answers this many sends from now */

static void inject_frame(const uint8_t *frame, uint16_t len);

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout)
{
    (void)huart;
    (void)Timeout;
    memcpy(tx_frame, pData, Size);
    tx_len = Size;
    tx_count++;

    if (reply_on_transmit > 0 && --reply_on_transmit == 0)
    {
        /* Simulate slave 0x11 answering a read of two holding registers */
        static const uint8_t reply[] = {0x11, 0x03, 0x04, 0x12, 0x34, 0xAB, 0xCD, 0, 0};
        uint8_t frame[sizeof reply];
        memcpy(frame, reply, sizeof reply);
        uint16_t crc            = crc16(frame, sizeof reply - 2);
        frame[sizeof reply - 2] = (uint8_t)(crc & 0xFF);
        frame[sizeof reply - 1] = (uint8_t)(crc >> 8);
        inject_frame(frame, sizeof reply);
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
    (void)huart;
    (void)pData;
    (void)Size;
    return HAL_OK;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    (void)port;
    (void)pin;
    (void)state;
}

uint32_t HAL_GetTick(void)
{
    return fake_tick += 10; /* time advances 10 ms per call */
}

/* ---------------------------------------------------------------------------
 * Test helpers
 * ------------------------------------------------------------------------- */

static int failures;
static int checks;

#define CHECK(cond)                                                                                                    \
    do                                                                                                                 \
    {                                                                                                                  \
        checks++;                                                                                                      \
        if (!(cond))                                                                                                   \
        {                                                                                                              \
            failures++;                                                                                                \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                                   \
        }                                                                                                              \
    } while (0)

static void inject_frame(const uint8_t *frame, uint16_t len)
{
    memcpy(RxData, frame, len);
    HAL_UARTEx_RxEventCallback(&huart1, len);
}

/* Build a request from the given bytes, append its CRC and deliver it. */
static void send_request(int n, ...)
{
    uint8_t frame[MODBUS_BUFFER_SIZE];
    va_list args;
    va_start(args, n);
    for (int i = 0; i < n; i++)
    {
        frame[i] = (uint8_t)va_arg(args, int);
    }
    va_end(args);

    uint16_t crc = crc16(frame, (uint16_t)n);
    frame[n]     = (uint8_t)(crc & 0xFF);
    frame[n + 1] = (uint8_t)(crc >> 8);

    tx_len   = 0;
    tx_count = 0;
    inject_frame(frame, (uint16_t)(n + 2));
}

/* True if the last transmitted frame equals the bytes given (CRC excluded)
 * and its CRC is correct. */
static int reply_is(int n, ...)
{
    if (tx_len != n + 2)
    {
        return 0;
    }
    va_list args;
    va_start(args, n);
    for (int i = 0; i < n; i++)
    {
        if (tx_frame[i] != (uint8_t)va_arg(args, int))
        {
            va_end(args);
            return 0;
        }
    }
    va_end(args);
    uint16_t crc = crc16(tx_frame, (uint16_t)n);
    return tx_frame[n] == (crc & 0xFF) && tx_frame[n + 1] == (crc >> 8);
}

/* ---------------------------------------------------------------------------
 * Tests
 * ------------------------------------------------------------------------- */

static void test_crc(void)
{
    /* Reference frame from the Modbus over Serial Line specification */
    const uint8_t frame[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x0A};
    CHECK(crc16(frame, sizeof frame) == 0xCDC5);

    const uint8_t frame2[] = {0x11, 0x03, 0x00, 0x6B, 0x00, 0x03};
    CHECK(crc16(frame2, sizeof frame2) == 0x8776);
}

static void test_slave_read_holding(void)
{
    ModbusCommandSetRegister(KHOLDING_REGISTER, 0, 0x1234);
    ModbusCommandSetRegister(KHOLDING_REGISTER, 1, 0xABCD);
    send_request(6, SLAVE_ID, 0x03, 0x00, 0x00, 0x00, 0x02);
    CHECK(reply_is(7, SLAVE_ID, 0x03, 0x04, 0x12, 0x34, 0xAB, 0xCD));
}

static void test_slave_read_input(void)
{
    ModbusCommandSetRegister(KINPUT_REGISTER, 49, 0x0102);
    send_request(6, SLAVE_ID, 0x04, 0x00, 49, 0x00, 0x01);
    CHECK(reply_is(5, SLAVE_ID, 0x04, 0x02, 0x01, 0x02));
}

static void test_slave_write_single_reg(void)
{
    send_request(6, SLAVE_ID, 0x06, 0x00, 0x05, 0xBE, 0xEF);
    CHECK(reply_is(6, SLAVE_ID, 0x06, 0x00, 0x05, 0xBE, 0xEF));
    CHECK(ModbusCommandGetRegister(KHOLDING_REGISTER, 5) == 0xBEEF);
}

static void test_slave_write_multiple_regs(void)
{
    /* Byte order matters: this is the case the old code got wrong */
    send_request(11, SLAVE_ID, 0x10, 0x00, 0x0A, 0x00, 0x02, 0x04, 0x11, 0x22, 0x33, 0x44);
    CHECK(reply_is(6, SLAVE_ID, 0x10, 0x00, 0x0A, 0x00, 0x02));
    CHECK(ModbusCommandGetRegister(KHOLDING_REGISTER, 10) == 0x1122);
    CHECK(ModbusCommandGetRegister(KHOLDING_REGISTER, 11) == 0x3344);
}

static void test_slave_write_multiple_regs_bad_byte_count(void)
{
    send_request(11, SLAVE_ID, 0x10, 0x00, 0x0A, 0x00, 0x02, 0x03, 0x11, 0x22, 0x33, 0x44);
    CHECK(reply_is(3, SLAVE_ID, 0x90, ILLEGAL_DATA_VALUE));
}

static void test_slave_single_coil(void)
{
    send_request(6, SLAVE_ID, 0x05, 0x00, 0x0D, 0xFF, 0x00);
    CHECK(reply_is(6, SLAVE_ID, 0x05, 0x00, 0x0D, 0xFF, 0x00));
    CHECK(ModbusCommandGetRegister(KCOIL_REGISTER, 13) == 1);

    send_request(6, SLAVE_ID, 0x05, 0x00, 0x0D, 0x00, 0x00);
    CHECK(ModbusCommandGetRegister(KCOIL_REGISTER, 13) == 0);

    /* Any value other than 0xFF00 / 0x0000 must be rejected */
    send_request(6, SLAVE_ID, 0x05, 0x00, 0x0D, 0x12, 0x34);
    CHECK(reply_is(3, SLAVE_ID, 0x85, ILLEGAL_DATA_VALUE));
    CHECK(ModbusCommandGetRegister(KCOIL_REGISTER, 13) == 0);
}

static void test_slave_multiple_coils_and_read_back(void)
{
    /* Write 10 coils from address 20: bits 1,0,1,1,0,0,1,1 | 1,0 */
    send_request(9, SLAVE_ID, 0x0F, 0x00, 20, 0x00, 10, 0x02, 0xCD, 0x01);
    CHECK(reply_is(6, SLAVE_ID, 0x0F, 0x00, 20, 0x00, 10));

    send_request(6, SLAVE_ID, 0x01, 0x00, 20, 0x00, 10);
    CHECK(reply_is(5, SLAVE_ID, 0x01, 0x02, 0xCD, 0x01));

    /* Unaligned read across a byte boundary: coils 22..26 */
    send_request(6, SLAVE_ID, 0x01, 0x00, 22, 0x00, 5);
    CHECK(reply_is(4, SLAVE_ID, 0x01, 0x01, 0x13));
}

static void test_slave_read_discrete(void)
{
    ModbusCommandSetRegister(KDISCRETE_REGISTER, 0, 1);
    ModbusCommandSetRegister(KDISCRETE_REGISTER, 2, 1);
    send_request(6, SLAVE_ID, 0x02, 0x00, 0x00, 0x00, 0x03);
    CHECK(reply_is(4, SLAVE_ID, 0x02, 0x01, 0x05));
}

static void test_slave_address_checks(void)
{
    /* Past the end of the table */
    send_request(6, SLAVE_ID, 0x03, 0x00, 49, 0x00, 0x02);
    CHECK(reply_is(3, SLAVE_ID, 0x83, ILLEGAL_DATA_ADDRESS));

    /* start + count wraps past 65535: the old check let this read out of bounds */
    send_request(6, SLAVE_ID, 0x03, 0xFF, 0xDC, 0x00, 0x55);
    CHECK(reply_is(3, SLAVE_ID, 0x83, ILLEGAL_DATA_ADDRESS));

    /* Quantity of zero */
    send_request(6, SLAVE_ID, 0x03, 0x00, 0x00, 0x00, 0x00);
    CHECK(reply_is(3, SLAVE_ID, 0x83, ILLEGAL_DATA_VALUE));
}

static void test_slave_ignores_bad_frames(void)
{
    /* Wrong slave address: no reply */
    send_request(6, SLAVE_ID + 1, 0x03, 0x00, 0x00, 0x00, 0x01);
    CHECK(tx_count == 0);

    /* Corrupted CRC: no reply, no change */
    uint8_t frame[] = {SLAVE_ID, 0x06, 0x00, 0x07, 0x55, 0x55, 0x00, 0x00};
    tx_count        = 0;
    inject_frame(frame, sizeof frame);
    CHECK(tx_count == 0);
    CHECK(ModbusCommandGetRegister(KHOLDING_REGISTER, 7) == 0);

    /* Too short to be a frame */
    tx_count = 0;
    inject_frame(frame, 2);
    CHECK(tx_count == 0);
}

static void test_slave_unknown_function(void)
{
    send_request(6, SLAVE_ID, 0x2B, 0x00, 0x00, 0x00, 0x01);
    CHECK(reply_is(3, SLAVE_ID, 0xAB, ILLEGAL_FUNCTION));
}

static void test_slave_broadcast(void)
{
    /* Broadcast write single register: carried out, no reply */
    send_request(6, MODBUS_BROADCAST_ADDRESS, 0x06, 0x00, 0x14, 0x0B, 0xB8);
    CHECK(tx_count == 0);
    CHECK(ModbusCommandGetRegister(KHOLDING_REGISTER, 20) == 3000);

    /* Broadcast write multiple registers */
    send_request(11, MODBUS_BROADCAST_ADDRESS, 0x10, 0x00, 0x15, 0x00, 0x02, 0x04, 0x00, 0x01, 0x00, 0x02);
    CHECK(tx_count == 0);
    CHECK(ModbusCommandGetRegister(KHOLDING_REGISTER, 21) == 1);
    CHECK(ModbusCommandGetRegister(KHOLDING_REGISTER, 22) == 2);

    /* Broadcast single coil */
    send_request(6, MODBUS_BROADCAST_ADDRESS, 0x05, 0x00, 0x1E, 0xFF, 0x00);
    CHECK(tx_count == 0);
    CHECK(ModbusCommandGetRegister(KCOIL_REGISTER, 30) == 1);

    /* Invalid broadcast write: rejected, and no exception reply either */
    send_request(6, MODBUS_BROADCAST_ADDRESS, 0x06, 0x01, 0x00, 0x00, 0x01);
    CHECK(tx_count == 0);

    /* Broadcast read: ignored */
    send_request(6, MODBUS_BROADCAST_ADDRESS, 0x03, 0x00, 0x00, 0x00, 0x01);
    CHECK(tx_count == 0);

    /* Normal addressed requests still get replies afterwards */
    send_request(6, SLAVE_ID, 0x03, 0x00, 0x14, 0x00, 0x01);
    CHECK(reply_is(5, SLAVE_ID, 0x03, 0x02, 0x0B, 0xB8));
}

static void test_register_accessors_bounds(void)
{
    ModbusCommandSetRegister(KHOLDING_REGISTER, 200, 0xFFFF); /* ignored, no overflow */
    CHECK(ModbusCommandGetRegister(KHOLDING_REGISTER, 200) == 0);
    CHECK(ModbusCommandGetRegister(KCOIL_REGISTER, 250) == 0);
}

static void test_master_requests(void)
{
    ModbusCommandSelectMode(KMODBUSMASTER);

    CHECK(ModbusMasterProtocolOperation(0x01, KFC_HOLDING_REGISTER_READ, 0x0000, 0x000A, NULL, 0));
    CHECK(reply_is(6, 0x01, 0x03, 0x00, 0x00, 0x00, 0x0A));
    CHECK(tx_frame[6] == 0xC5 && tx_frame[7] == 0xCD);

    const uint16_t values[] = {0x000A, 0x0102};
    CHECK(ModbusMasterProtocolOperation(0x11, KFC_MULTIPLE_REGISTER_WRITE, 0x0001, 2, values, 4));
    CHECK(reply_is(11, 0x11, 0x10, 0x00, 0x01, 0x00, 0x02, 0x04, 0x00, 0x0A, 0x01, 0x02));

    /* 247 data bytes would overflow the frame: rejected, nothing sent */
    static uint16_t big[124];
    tx_count = 0;
    CHECK(!ModbusMasterProtocolOperation(0x11, KFC_MULTIPLE_REGISTER_WRITE, 0, 123, big, 247));
    CHECK(tx_count == 0);
}

static void test_master_transaction(void)
{
    ModbusCommandSelectMode(KMODBUSMASTER);

    /* Slave answers the first request */
    reply_on_transmit = 1;
    tx_count          = 0;
    CHECK(ModbusCommandMasterPerform(0x11, KFC_HOLDING_REGISTER_READ, 0, 2, NULL, 0));
    CHECK(tx_count == 1);

    uint16_t len;
    const uint8_t *resp = ModbusProtocolGetResponse(&len);
    CHECK(len == 9 && resp[3] == 0x12 && resp[6] == 0xCD);
    CHECK(!ModbusProtocolResponseIsException());

    /* Slave answers only the second attempt: one retry */
    reply_on_transmit = 2;
    tx_count          = 0;
    CHECK(ModbusCommandMasterPerform(0x11, KFC_HOLDING_REGISTER_READ, 0, 2, NULL, 0));
    CHECK(tx_count == 2);

    /* Slave never answers: gives up after MODBUS_MASTER_RETRIES */
    reply_on_transmit = 0;
    tx_count          = 0;
    CHECK(!ModbusCommandMasterPerform(0x11, KFC_HOLDING_REGISTER_READ, 0, 2, NULL, 0));
    CHECK(tx_count == MODBUS_MASTER_RETRIES);

    /* A reply from a different slave does not complete the transaction */
    reply_on_transmit = 1;
    tx_count          = 0;
    CHECK(!ModbusCommandMasterPerform(0x22, KFC_HOLDING_REGISTER_READ, 0, 2, NULL, 0));
}

int main(void)
{
    struct
    {
        const char *name;
        void (*fn)(void);
    } tests[] = {
        {"CRC reference values", test_crc},
        {"Slave: read holding registers", test_slave_read_holding},
        {"Slave: read input registers", test_slave_read_input},
        {"Slave: write single register", test_slave_write_single_reg},
        {"Slave: write multiple registers", test_slave_write_multiple_regs},
        {"Slave: byte count mismatch", test_slave_write_multiple_regs_bad_byte_count},
        {"Slave: single coil", test_slave_single_coil},
        {"Slave: multiple coils and read back", test_slave_multiple_coils_and_read_back},
        {"Slave: read discrete inputs", test_slave_read_discrete},
        {"Slave: address and quantity checks", test_slave_address_checks},
        {"Slave: ignores bad frames", test_slave_ignores_bad_frames},
        {"Slave: unknown function code", test_slave_unknown_function},
        {"Slave: broadcast writes", test_slave_broadcast},
        {"Register accessors stay in bounds", test_register_accessors_bounds},
        {"Master: request framing", test_master_requests},
        {"Master: transaction, retry and timeout", test_master_transaction},
    };

    ModbusCommandSelectMode(KMODBUSSLAVE);

    for (size_t i = 0; i < sizeof tests / sizeof tests[0]; i++)
    {
        int before = failures;
        tests[i].fn();
        printf("%s  %s\n", failures == before ? "PASS" : "FAIL", tests[i].name);
    }

    printf("\n%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
