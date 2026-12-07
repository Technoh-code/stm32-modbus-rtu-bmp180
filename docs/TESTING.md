# Testing

Testing was done on the bench with a CP2102 USB-to-UART adapter and two PC tools:
RealTerm for raw bytes and QModMaster as the MODBUS master.

## 1. Sensor verification (before the protocol layer)

`printSensorReadings()` was enabled temporarily and transmitted ASCII readings over
USART1. RealTerm displayed temperature, pressure and altitude updating roughly once per
second, consistent with ambient conditions. The print call was then commented out so it
could not corrupt the MODBUS byte stream.

## 2. Raw frame verification with RealTerm

A manual FC03 request was sent from RealTerm's Send tab:

```
0D 03 00 00 00 03 05 07
```

| Byte(s) | Meaning |
|---|---|
| `0D` | Slave address 13 |
| `03` | Read Holding Registers |
| `00 00` | Start address 0 |
| `00 03` | Read three registers |
| `05 07` | CRC |

The slave returned an 11-byte response: address, function code, byte count `06`, the
three 16-bit register values in big-endian order, and the CRC. Bytes were decoded
manually and compared against the sensor readings.

## 3. QModMaster procedure

1. Connection type: Serial (RTU).
2. COM port: the CP2102 adapter's port (for example COM8).
3. 9600 baud, 8 data bits, parity none, 1 stop bit.
4. Slave address 13.
5. Function code 03.
6. Start address 0, quantity 3.

QModMaster was set to poll continuously and the Bus Monitor was used to inspect the raw
frames.

## Results

| Register | Decoded value | Unit |
|---|---|---|
| Temperature | 31.59 | degC |
| Pressure | 1022.6 | hPa |
| Altitude | 73.0 | m |

QModMaster reported clean transmit/receive exchange with zero communication errors, and
the displayed values matched the expected scaled sensor outputs.

> **Report inconsistency:** Table 5.1 lists temperature as `0x0A32 (3159)` and altitude
> as `0x0362 (730)`. `0x0A32` is 2610, not 3159, and `0x0362` is 866, not 730. The
> decoded values in the table (31.59 degC, 73.0 m) imply `0x0C57` and `0x02DA`
> respectively. The pressure row is consistent (`0x27F2` = 10226 = 1022.6 hPa). This
> repository quotes the decoded values, not the conflicting hex column.

## Fault-response checks described in the report

- Frames with corrupted CRC bytes were reported as discarded without a response.
- Frames addressed to a slave other than 13 were ignored.
- Unsupported function codes, out-of-range addresses and zero register counts produced
  exception responses.

The CRC behaviour does not match the published source - see
[LIMITATIONS.md](LIMITATIONS.md).
