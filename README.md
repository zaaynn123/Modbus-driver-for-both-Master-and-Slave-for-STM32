# Modbus RTU driver for STM32 (master and slave)

[![tests](https://github.com/zaaynn123/Modbus-driver-for-both-Master-and-Slave-for-STM32/actions/workflows/tests.yml/badge.svg)](https://github.com/zaaynn123/Modbus-driver-for-both-Master-and-Slave-for-STM32/actions/workflows/tests.yml)

A lightweight Modbus RTU driver for STM32 microcontrollers, written in C on top of the STM32 HAL. The same code runs as a **master**, polling other devices, or as a **slave** that answers requests from a PLC, HMI or SCADA system. It works over RS-485 or a plain UART.

## Features

- Master and slave mode in one driver, selected at run time
- Eight standard function codes, listed below
- CRC check on every received frame. Corrupted frames are dropped, as the specification requires.
- Full request validation in slave mode: address range, quantity limits, byte counts and frame length, answered with the correct Modbus exception
- Master requests with reply timeout and automatic retries
- Broadcast writes (address 0): carried out by every slave without a reply, as the specification requires
- Interrupt-driven reception using UART idle-line detection, so no timer is needed to find the end of a frame
- Optional RS-485 driver-enable pin control
- Register table sizes, slave address, UART and timing set in one configuration header
- Portable across STM32 families: includes `main.h` instead of a family-specific HAL header
- Host test suite with 16 tests, run on every push by GitHub Actions

### Supported function codes

| Code | Function | Master | Slave |
|---|---|:---:|:---:|
| `0x01` | Read coils | ✓ | ✓ |
| `0x02` | Read discrete inputs | ✓ | ✓ |
| `0x03` | Read holding registers | ✓ | ✓ |
| `0x04` | Read input registers | ✓ | ✓ |
| `0x05` | Write single coil | ✓ | ✓ |
| `0x06` | Write single register | ✓ | ✓ |
| `0x0F` | Write multiple coils | ✓ | ✓ |
| `0x10` | Write multiple registers | ✓ | ✓ |

Any other code sent to the slave receives exception `0x01` (illegal function).

## Architecture

```
 Application
     │
 ModbusCommandHandler    mode selection, master transactions with retry,
     │                   access to the slave's register tables
 ModbusProtocolHandler   framing, CRC check, UART reception and
     │                   transmission, slave request dispatch
 modbusSlave             slave register tables and one handler per function code
 modbus_crc              CRC-16/MODBUS
     │
 STM32 HAL (UART)
```

```
Inc/
  modbus_config.h            all build-time settings
  ModbusCommandHandler.h     application API (the only header you need)
  ModbusProtocolHandler.h
  modbusSlave.h
  modbus_crc.h
Src/
  ModbusCommandHandler.c
  ModbusProtocolHandler.c
  modbusSlave.c
  modbus_crc.c
tests/                       host test suite with a stand-in HAL
```

## Adding the driver to a project

1. **Configure the UART in STM32CubeMX.** Set it to *Asynchronous*, with the baud rate, parity and stop bits your Modbus network uses (9600 8N1 is a common default). Under *NVIC Settings*, enable the UART **global interrupt**.
2. **Copy the files.** Copy `Inc/*.h` into `Core/Inc` and `Src/*.c` into `Core/Src`.
3. **Check `modbus_config.h`.** At minimum, set `MODBUS_UART` to your UART handle (default `huart1`) and `SLAVE_ID` (default 7).
4. **For RS-485 with a manual DE pin,** configure the pin as a GPIO output in CubeMX and define it:
   ```c
   #define MODBUS_RS485_DE_PORT GPIOA
   #define MODBUS_RS485_DE_PIN  GPIO_PIN_8
   ```
5. **Include the API** in `main.c`: `#include "ModbusCommandHandler.h"`.

The driver defines `HAL_UARTEx_RxEventCallback`. If your project already has one, set `MODBUS_DEFINE_HAL_CALLBACK` to `0` and call `ModbusProtocolRxEventHandler(huart, Size)` from your own callback.

## Usage

### Slave

```c
ModbusCommandSelectMode(KMODBUSSLAVE);

while (1)
{
    /* Publish measurements for the master to read */
    ModbusCommandSetRegister(KINPUT_REGISTER, 0, adc_reading);
    ModbusCommandSetRegister(KDISCRETE_REGISTER, 0, door_closed);

    /* React to values the master has written */
    uint16_t setpoint = ModbusCommandGetRegister(KHOLDING_REGISTER, 0);
    bool pump_on      = ModbusCommandGetRegister(KCOIL_REGISTER, 0);
}
```

Requests are answered automatically from the UART interrupt. Addresses are 0-based, so holding register 0 is the one SCADA tools show as `40001`.

### Master

```c
ModbusCommandSelectMode(KMODBUSMASTER);

/* Read 2 holding registers from slave 0x11, starting at address 0 */
if (ModbusCommandMasterPerform(0x11, KFC_HOLDING_REGISTER_READ, 0, 2, NULL, 0) &&
    !ModbusProtocolResponseIsException())
{
    uint16_t len;
    const uint8_t *reply = ModbusProtocolGetResponse(&len);
    uint16_t reg0 = (uint16_t)((reply[3] << 8) | reply[4]);
    uint16_t reg1 = (uint16_t)((reply[5] << 8) | reply[6]);
}

/* Switch on coil 13 of slave 0x11 */
ModbusCommandMasterPerform(0x11, KFC_SINGLE_COIL_REGISTER_WRITE, 13, KSINGLECOILSET, NULL, 0);

/* Write 2 holding registers starting at address 10 (4 data bytes) */
const uint16_t values[] = {1500, 250};
ModbusCommandMasterPerform(0x11, KFC_MULTIPLE_REGISTER_WRITE, 10, 2, values, 4);
```

`ModbusCommandMasterPerform` returns `false` if no valid reply arrives after `MODBUS_MASTER_RETRIES` attempts, or if the request is too large for one Modbus frame.

## Configuration

All settings are in `Inc/modbus_config.h`. Each one can also be overridden with a compiler flag such as `-DSLAVE_ID=3`.

| Setting | Default | Meaning |
|---|---|---|
| `MODBUS_UART` | `huart1` | UART handle used for Modbus |
| `SLAVE_ID` | `7` | Slave address (1 to 247) |
| `MODBUS_NUM_HOLDING_REGS` | `50` | Holding registers in the slave |
| `MODBUS_NUM_INPUT_REGS` | `50` | Input registers in the slave |
| `MODBUS_NUM_COILS` | `200` | Coils in the slave |
| `MODBUS_NUM_DISCRETE_INPUTS` | `200` | Discrete inputs in the slave |
| `MODBUS_MASTER_TIMEOUT_MS` | `1000` | Time to wait for each reply |
| `MODBUS_MASTER_RETRIES` | `3` | Attempts before a master request fails |
| `MODBUS_TX_TIMEOUT_MS` | `1000` | Timeout of one blocking transmit |
| `MODBUS_RS485_DE_PORT` / `_PIN` | not set | Optional RS-485 driver-enable pin |
| `MODBUS_DEFINE_HAL_CALLBACK` | `1` | Set to `0` to use your own UART callback |

## Testing

The `tests` folder builds the driver on a PC against a small stand-in for the HAL, feeds it real Modbus frames and checks every byte of the replies. It covers all eight function codes, exception replies, broadcast writes, CRC and address rejection, buffer limits, and master retry and timeout. The tests run with AddressSanitizer and UndefinedBehaviorSanitizer enabled.

```sh
make -C tests
```

The CRC is checked against the reference frames in the *Modbus over Serial Line* specification.

## Limitations

- Modbus **RTU** only. ASCII and TCP are not supported.
- Slave replies are sent from the UART interrupt with a blocking transmit. This is simple and fast at typical baud rates, but it keeps the interrupt busy while the reply is sent.
- The master waits for its reply in a polling loop, so the calling code blocks for up to `MODBUS_MASTER_TIMEOUT_MS × MODBUS_MASTER_RETRIES`.
- The end of a frame is detected by UART idle line rather than by the exact 3.5-character silence in the specification.
- One UART per driver instance.

## Credits

The slave request handlers began from the Modbus RTU slave example published by [ControllersTech](https://controllerstech.com). They were reworked here with input validation, configurable table sizes and shared read helpers. The master, protocol and command layers, the configuration header and the tests are original to this project.

## Licence

Released under the [MIT Licence](LICENSE).
