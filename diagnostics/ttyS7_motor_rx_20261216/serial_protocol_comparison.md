# Request and reply comparison

Parser in this tree. This file does not identify the device that produced the observed bytes.

## What the node sends

`read_speed_frame()` (`motor_protocol.cpp` 101–108), device id `0x01` (`motor_protocol.hpp` 16):

| Field | Value |
|---|---|
| Address | `01` |
| Function | `03` (read holding registers) |
| Register | `20 AB` |
| Quantity | `00 02` |
| CRC | `BE 2B` (fixture in `motor_pty_test.cpp`) |

On the wire: `01 03 20 AB 00 02 BE 2B` (8 bytes).

Port settings in `serial_port.cpp` 35–42: 115200, 8 data bits, no parity, 1 stop bit, RTS/CTS off. Default device path `/dev/ttyS7` (`velocity_subscriber.cpp` 50).

## What the parser accepts

`motor_protocol.hpp` line 55: device `0x01`, function `0x03`, byte count 4.

| Field | Value |
|---|---|
| Address | `01` |
| Function | `03` |
| Byte count | `04` |
| Data | 4 bytes, two int16, scale 0.1 |
| CRC | Modbus CRC16 of the first 7 bytes |

Length 9. A CRC-valid exception is `01 83` plus one code byte plus CRC (5 bytes). Anything else with at least one byte, that is not that exception, is `ShortFrame`. If that buffer is at least 9 bytes, the log label is `RX_UNEXPECTED` (`motor_protocol.cpp` 165–168 and 193–195).

## What the log contains

Each saved sample is 64 bytes (128 hex digits), class `RX_UNEXPECTED`, elapsed 9–16 ms. First bytes are `DF E9 ...`, not `01 03 04`.

Example, index 0, 2026-12-16 14:31:20 +08:

```text
DF E9 FB 39 1C FC 0E 08 08 88 C8 DF FC 5F 0A A8 FB 0F 08 08 08 18 DF E9 FB 39 ...
```

Full hex is in `rx_samples.log`. The rosout line stores the entire 64-byte buffer; these samples are not a truncated terminal paste.

Across all 814 buffers in the source log: substring `0103` = 0, `0183` = 0, `010320ab` = 0.

## Read path

`SerialPort::exchange` (`serial_port.cpp` 76–126):

1. `tcflush(TCIFLUSH)` drops bytes already queued.
2. Writes the 8-byte request.
3. `poll` / `read` until 64 bytes or 50 ms.
4. If `got == 0`, detail is `read timeout`. There is no truncated status. Filling `rx_capacity` ends the loop while the deadline may still be open (`motor_session.cpp` 89: capacity is 64).

`bytes=64` with `elapsed_ms` 9–16 therefore means the 64-byte buffer filled before 50 ms. Bytes past that buffer are not in the log. The next read flushes them.
