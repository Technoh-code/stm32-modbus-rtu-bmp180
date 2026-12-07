# Limitations and known gaps

These are the limits of the published firmware as written, not a judgement of the
project outcome. Several were acknowledged in the report itself.

## Source and report discrepancies

### CRC comparison is commented out

`DecodeMessage()` computes the CRC but the comparison line is commented out:

```c
//    if ((cSumL != VcSumL) || (cSumH != VcSumH)) return;
```

The report states that corrupted-CRC frames were discarded during testing. With the
listing exactly as published, a frame with a bad CRC is **not** rejected on that basis;
it continues to the address and count checks. Uncomment the line to restore the
behaviour described in the report.

### Results table hex values

Table 5.1 of the report pairs `0x0A32` with 3159 and `0x0362` with 730. Those hex
values decode to 2610 and 866. The decoded column is treated as authoritative in this
repository. See [TESTING.md](TESTING.md).

## Protocol limitations

- **Fixed frame length.** The receiver collects exactly 8 bytes. It does not parse the
  frame length, so any noise or a truncated frame leaves the parser out of sync.
- **No inter-frame timeout.** The 3.5-character MODBUS RTU silence period is not
  implemented; the report recommends adding it.
- **FC03 only.** No coils, discrete inputs, input registers or write functions.
- **Single slave address.** Address 13 is a compile-time constant.
- **No broadcast handling.**

## Real-time behaviour

- `updateHoldingRegisters()` performs blocking BMP180 conversions: `HAL_Delay(5)` for
  temperature and `HAL_Delay(26)` for pressure, plus I2C transactions. Every FC03
  request therefore blocks the main loop for roughly 31 ms plus bus time before the
  response is sent.
- UART reception is byte-by-byte in interrupt mode. The report recommends DMA for
  higher baud rates.
- The main loop polls a `CompletePacket` flag; there is no scheduler or RTOS.

## Robustness

- No I2C error handling: a missing or faulty sensor leaves the driver returning values
  based on stale or zero calibration data.
- No watchdog timer (recommended in the report).
- No bus recovery or timeout on I2C transfers beyond the HAL 100 ms timeout argument.
- Altitude uses a fixed sea-level reference of 101325 Pa, so weather-related pressure
  changes shift the result.
- Temperature is stored through a `uint16_t` cast; masters must decode register 0 as
  signed.

## Debug output

`printSensorReadings()` shares USART1 with MODBUS and is disabled. The report recommends
a dedicated debug UART so the output can stay enabled.

## Verification scope

- Bench testing only, with a single sensor and a single master.
- No long-duration soak test, no EMI/noise testing and no multi-slave bus test.
- No automated or host-side unit tests are included in the report or this repository.

## Recommendations from the report

1. Use a second UART for debug output.
2. Add FC01, FC06 and FC16.
3. Enable a hardware watchdog.
4. Move UART reception to DMA.
5. Implement the 3.5-character inter-frame timeout.
