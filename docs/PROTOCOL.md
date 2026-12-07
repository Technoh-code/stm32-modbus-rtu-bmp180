# MODBUS RTU protocol implementation

## Frame format

The implementation supports Function Code `0x03` (Read Holding Registers) only, at
slave address 13 (`0x0D`), 9600 8N1.

### Request (8 bytes)

| Byte | Field |
|---|---|
| 0 | Slave address |
| 1 | Function code (`0x03`) |
| 2 | Start address high |
| 3 | Start address low |
| 4 | Register count high |
| 5 | Register count low |
| 6 | CRC low |
| 7 | CRC high |

### Response

| Byte | Field |
|---|---|
| 0 | Slave address |
| 1 | Function code (`0x03`) |
| 2 | Byte count (`register count x 2`) |
| 3..N | Register data, 2 bytes per register, big-endian |
| N+1 | CRC low |
| N+2 | CRC high |

For a three-register read the response is 11 bytes: address, FC, byte count 6, six data
bytes and two CRC bytes.

### Exception response (5 bytes)

| Byte | Field |
|---|---|
| 0 | Slave address |
| 1 | Function code with bit 7 set (`FC | 0x80`) |
| 2 | Exception code |
| 3 | CRC low |
| 4 | CRC high |

| Code | Meaning | Trigger in this firmware |
|---|---|---|
| `0x01` | Illegal function | Function code other than `0x03` |
| `0x02` | Illegal data address | Start address >= 3, or start + count > 3 |
| `0x03` | Illegal data value | Register count = 0 |

## CRC-16/MODBUS

- Polynomial: `0xA001` (reflected `0x8005`)
- Initial value: `0xFFFF`
- For each byte: XOR into the low byte, then shift right eight times, XORing with
  `0xA001` whenever the least significant bit is set.
- Transmitted low byte first, then high byte.

The helper `calculate_modbus_crc()` in `main.c` implements this and is used for both
request validation and response generation.

## Validation sequence

`DecodeMessage()` performs five checks in order:

1. **Slave address** - frames for other addresses are discarded silently.
2. **Function code** - unsupported codes return exception `0x01`.
3. **CRC** - computed over the first six bytes.
4. **Start address** - must be below `TOTAL_REGISTERS` (3).
5. **Register count** - zero returns `0x03`; a range beyond the register table returns
   `0x02`.

> The CRC comparison itself is commented out in the published listing. Check 3
> calculates the CRC but does not reject a mismatch. See
> [LIMITATIONS.md](LIMITATIONS.md).

## Register scaling

Floating-point sensor values are scaled to 16-bit integers:

| Register | Value | Scale | Example |
|---|---|---|---|
| `0x0000` | Temperature (degC) | x100, int16 | 2610 -> 26.10 degC |
| `0x0001` | Pressure (hPa) | x10, uint16 | 10202 -> 1020.2 hPa |
| `0x0002` | Altitude (m) | x10, uint16 | 874 -> 87.4 m |

Temperature is stored through a `uint16_t` cast even though the register map defines it
as `int16`; the bit pattern is preserved, but the master must decode that register as
signed.

## Example exchange

Request captured with RealTerm during testing:

```
0D 03 00 00 00 03 05 07
```

- `0D` slave 13
- `03` read holding registers
- `00 00` start address 0
- `00 03` three registers
- `05 07` CRC

The slave replies with 11 bytes: `0D 03 06` followed by the three register values and
the CRC.
