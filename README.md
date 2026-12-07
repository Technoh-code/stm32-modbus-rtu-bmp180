# MODBUS RTU slave on STM32L0 + BMP180

A Function Code 03 (Read Holding Registers) MODBUS RTU slave running on an STM32L0
NUCLEO. The firmware reads temperature, pressure and computed altitude from a BMP180
sensor over I2C and serves them as three 16-bit holding registers over an RS232 /
USB-to-TTL link at 9600 baud, 8 data bits, no parity, 1 stop bit.

Built as the practical component of a BEngTech Honours research project at the Durban
University of Technology (June 2026).

> **Source status**
> `firmware/Core/Src/main.c` is the application code transcribed from Annexure B of the
> project report. The original STM32CubeIDE project - HAL drivers, startup file, `.ioc`
> and CubeMX-generated initialisation - is **not** included. The code is published as a
> documented application layer, not as a drop-in buildable project. See [Build](#build).

## What it does

1. On startup, reads all 11 BMP180 calibration coefficients from the sensor EEPROM over
   I2C1.
2. Receives MODBUS frames byte-by-byte in USART1 interrupt mode.
3. After 8 bytes, validates the frame: slave address, function code, CRC, start address
   and register count.
4. On a valid FC03 request, refreshes the sensor readings, scales them to integers and
   returns them big-endian in the response frame.
5. On an invalid request, returns the appropriate MODBUS exception response.

## Hardware

| Item | Detail |
|---|---|
| MCU board | STM32L0 NUCLEO, STM32L0xx, 32 MHz internal clock |
| Sensor | BMP180, I2C 7-bit address `0x77` (HAL 8-bit address `0xEE`) |
| I2C bus | I2C1, 100 kHz, timing register `0x00707CBB` |
| I2C pins | `PB8` = SCL, `PB9` = SDA |
| Serial | USART1, 9600 8N1, interrupt receive |
| Serial pins | `PA9` = TX, `PA10` = RX |
| USB-TTL | CP2102 USB-to-UART bridge |
| Master / SCADA | QModMaster, RTU mode |
| MODBUS slave address | 13 (`0x0D`) |

Wiring and configuration details: [docs/HARDWARE.md](docs/HARDWARE.md).

## Register map

| Address | Parameter | Scaling | Type | Example |
|---|---|---|---|---|
| `0x0000` | Temperature | x100 | int16 | 2610 = 26.10 degC |
| `0x0001` | Pressure | x10 | uint16 | 10202 = 1020.2 hPa |
| `0x0002` | Altitude | x10 | uint16 | 874 = 87.4 m |

Altitude is derived from the compensated pressure with the barometric formula
`h = 44330 * (1 - (P / 101325)^0.1903)`.

## Protocol

- Function code: `0x03` only.
- Request: 8 bytes - address, FC, start address (2), register count (2), CRC (2).
- Response: address, FC, byte count, register data (2 bytes per register), CRC.
- CRC-16/MODBUS: polynomial `0xA001`, init `0xFFFF`, transmitted low byte first.
- Exceptions: `0x01` illegal function, `0x02` illegal data address, `0x03` illegal data
  value.

Example request captured during testing (read 3 registers from address 0):

```
0D 03 00 00 00 03 05 07
```

Full frame layouts and exception behaviour: [docs/PROTOCOL.md](docs/PROTOCOL.md).

## Test results

Tested with RealTerm (raw frames) and QModMaster (polling SCADA master) through a
CP2102 adapter. Decoded values from the report:

| Register | Decoded value | Unit |
|---|---|---|
| Temperature | 31.59 | degC |
| Pressure | 1022.6 | hPa |
| Altitude | 73.0 | m |

QModMaster's bus monitor showed clean request/response exchange with no reported
communication errors. The report also records that frames with corrupted CRC bytes and
frames addressed to other slaves were ignored.

> **Discrepancy:** the CRC comparison in `DecodeMessage()` is commented out in the
> published listing (`main.c`, line 351), so the current source would *not* reject a bad
> CRC. The report text describes CRC rejection as working. See
> [docs/LIMITATIONS.md](docs/LIMITATIONS.md).

Bench photo and QModMaster capture are in [`media/`](media/).

## Repository layout

```
.
├── firmware/
│   └── Core/
│       └── Src/
│           └── main.c          Application code from Annexure B
├── docs/
│   ├── HARDWARE.md             Pinout, bus settings, wiring
│   ├── PROTOCOL.md             Frame formats, CRC, exceptions
│   ├── TESTING.md              Test procedure and results
│   └── LIMITATIONS.md          Known gaps and report discrepancies
├── media/
│   ├── bench-setup.jpeg
│   └── qmodmaster-results.png
└── README.md
```

## Build

The report does not reproduce the CubeMX-generated parts of `main.c`
(`SystemClock_Config`, `MX_GPIO_Init`, `MX_I2C1_Init`, `MX_USART1_UART_Init`,
`Error_Handler`) or the HAL/startup files.

To rebuild:

1. Create an STM32CubeIDE project for the NUCLEO-L0 board (STM32L0xx).
2. Configure the clock for 32 MHz from the internal MSI oscillator.
3. Enable I2C1 at 100 kHz with 7-bit addressing; timing `0x00707CBB`.
4. Enable USART1 at 9600 8N1 with the RX interrupt enabled.
5. Generate the project, then merge the application code from
   `firmware/Core/Src/main.c` into the generated `Core/Src/main.c` - keep the generated
   init functions and the `main.h` include.
6. Build and flash with ST-LINK.

The application code assumes `hi2c1` and `huart1` are defined by CubeMX, as in the
generated file.

## Known gaps

- CRC comparison commented out in the listing (see above).
- Fixed 8-byte frame assumption; no 3.5-character inter-frame timeout.
- Blocking `HAL_Delay(5)` / `HAL_Delay(26)` sensor conversions inside request handling.
- No I2C error handling, watchdog or bus recovery.
- Debug print shares USART1 and is disabled to avoid corrupting the MODBUS stream.
- FC03 only; no coil or write-register support.
- Single fixed slave address (13).

Details and the report's own recommendations: [docs/LIMITATIONS.md](docs/LIMITATIONS.md).

## Academic context

Project report: *MODBUS RTU Slave Implementation on STM32 ARM NUCLEO using BMP180
Sensor*, Nxumalo AP ([REDACTED]), Durban University of Technology, June 2026.
