# robit245 `/dev/ttyS7` RX evidence

Branch `botrobot_3572`, tree `/userdata/python_cpp_convertion`. Read-only recount of a saved ROS log. This note does not name the peripheral on the port.

## Samples

Source: `/home/ubuntu/.ros/log/47d41b9e-f91a-11f1-ad20-40fdf3e52306/rosout.log`.

Ten complete lines are in `rx_samples.log`. Each `raw=` value is 128 hex characters (64 bytes). The log has no `truncated` field.

| Index | Local time (UTC+8) | Class | bytes | elapsed_ms | raw prefix |
|---|---|---|---|---|---|
| 0 | 2026-12-16 14:31:20.126 | RX_UNEXPECTED | 64 | 10 | `dfe9fb391cfc0e08...` |
| 1 | 14:31:21.128 | RX_UNEXPECTED | 64 | 11 | `dfe9fb391bfa0e08...` |
| 2 | 14:31:22.131 | RX_UNEXPECTED | 64 | 10 | `dfe9fb3a1bfb0e08...` |
| 3 | 14:31:23.137 | RX_UNEXPECTED | 64 | 11 | `dfe9fa391bfb0e08...` |
| 4 | 14:31:24.140 | RX_UNEXPECTED | 64 | 15 | `dfe9fa391bfc0e08...` |
| 100 | 14:33:01.553 | RX_UNEXPECTED | 64 | 10 | `dfe9fb391afa0e08...` |
| 400 | 14:38:05.935 | RX_UNEXPECTED | 64 | 10 | `dfe9fb391bfb0e08...` |
| 700 | 14:43:10.241 | RX_UNEXPECTED | 64 | 10 | `dfe9fb391efe0e08...` |
| 812 | 14:45:03.828 | RX_UNEXPECTED | 64 | 10 | `dfe9fb391dfd0e08...` |
| 813 | 14:45:04.831 | RX_UNEXPECTED | 64 | 10 | `dfe9fa3a1efe0e08...` |

## Recount (this file, not the earlier mid-run note)

Command and output: `evidence_sources.md`.

| Check | Result |
|---|---|
| Matching `0x20AB RX_*` lines | 814 |
| Class | 814 `RX_UNEXPECTED` |
| `bytes` | 814 times 64 |
| Hex length | 814 times 128 characters |
| `elapsed_ms` | 9 through 16 |
| Substring `0103` | 0 |
| Substring `0183` | 0 |
| Substring `010320ab` | 0 |
| Gap between `df e9` / `df f4` / `df ea` | 22 bytes in 1372 of the measured gaps; next is 23 (38) |

A mid-run count of 464 was taken while this log was still growing. It is not the count of the saved file. The 9–16 ms range and the 64-byte size still hold on all 814 lines.

`dffc5f0a` appears 1695 times. Counting `df fc` as a marker as well yields many 11-byte gaps, which is the same stream seen at half of the 22-byte spacing.

## Why the parser says RX_UNEXPECTED

The node reads register `0x20AB` with `01 03 20 AB 00 02 BE 2B` and accepts `01 03 04` plus 4 data bytes plus CRC, or a 5-byte `01 83` exception. See `serial_protocol_comparison.md`.

Observed payloads start with `DF E9` (most lines) and are 64 bytes. They fail the address / function / byte-count test in `motor_protocol.cpp` 165–168, and `raw.size() >= 9`, so `format_speed_rx_log` prints `RX_UNEXPECTED`.

Expected Modbus response: `01 03 04 ... CRC` (9 bytes), or exception `01 83 ..`.

Observed RX: `DF E9 ...` (64 bytes captured; buffer full in 9–16 ms).

No captured buffer contains `01 03`, `01 83`, or the request echo `01 03 20 AB`.

## What this does not show

- Which device is wired to `/dev/ttyS7`. In-tree docs disagree (CSV, 460800, ultrasonic). Those docs were not used as the byte source.
- Whether a Modbus reply exists outside these 64-byte windows. `exchange` stops at 64 bytes and the next call flushes the UART input.
- A current process list for the port. That was not rechecked for this package.

## WeChat summary

robit245 `/dev/ttyS7`, 115200 8N1. `velocity_subscriber` sent Modbus read `01 03 20 AB 00 02` and expected `01 03 04` (9 bytes). Saved log `/home/ubuntu/.ros/log/47d41b9e-f91a-11f1-ad20-40fdf3e52306/rosout.log` has 814 lines, 2026-12-16 14:31–14:45. Every line is `RX_UNEXPECTED bytes=64`, elapsed 9–16 ms, hex length 128. Payloads repeat about every 22 bytes and start `DF E9`, not `01 03`. Counts of `0103`, `0183`, and `010320ab` are 0. The parser is rejecting these bytes because they are not the Modbus reply it accepts. The log does not identify the device. Evidence dir: `/userdata/python_cpp_convertion/diagnostics/ttyS7_motor_rx_20261216/`.
