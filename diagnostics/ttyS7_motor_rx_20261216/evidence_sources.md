# Evidence sources

Recount date: 2026-12-16. Read-only. `/dev/ttyS7` was not opened for this package.

## Raw log

- File: `/home/ubuntu/.ros/log/47d41b9e-f91a-11f1-ad20-40fdf3e52306/rosout.log`
- Size at recount: 474325 bytes
- Node: `/velocity_subscriber`
- Log call: `NavOA_ws/src/NavOA_ros/src/velocity_subscriber.cpp` line 112 (`ROS_WARN` of `format_speed_rx_log`)
- Span: ROS stamps `1797402680.125693110` .. `1797403504.831288789`
- Local time (UTC+8): 2026-12-16 14:31:20 .. 14:45:04
- Copied samples: `rx_samples.log` in this directory (10 lines, indexes 0, 1, 2, 3, 4, 100, 400, 700, 812, 813)

The earlier note of 464 samples was a mid-run count. The saved file now contains 814 matching lines. This package uses 814.

The log has no `truncated` field. `bytes=64` is the only size field.

`/home/ubuntu/.ros/log/latest/rosout.log` also contains later `RX_UNEXPECTED` lines. It was not used for the counts below.

## Recount command

```bash
python3 - << 'PY'
import re, collections
from pathlib import Path
p = Path("/home/ubuntu/.ros/log/47d41b9e-f91a-11f1-ad20-40fdf3e52306/rosout.log")
pat = re.compile(r"0x20AB (RX_\w+) bytes=(\d+) raw=([0-9a-f]+) elapsed_ms=(\d+)")
rows = pat.findall(p.read_text(errors="replace"))
print("n", len(rows))
print("kinds", collections.Counter(r[0] for r in rows))
print("bytes", collections.Counter(int(r[1]) for r in rows))
el = [int(r[3]) for r in rows]
print("elapsed", min(el), max(el))
print("hex_len", collections.Counter(len(r[2]) for r in rows))
for n in ("0103", "0183", "010320ab"):
    print(n, sum(n in r[2] for r in rows))
gaps = collections.Counter()
for _, _, h, _ in rows:
    b = bytes.fromhex(h)
    idx = [i for i in range(len(b)-1) if b[i]==0xdf and b[i+1] in (0xe9, 0xf4, 0xea)]
    for a, c in zip(idx, idx[1:]):
        gaps[c-a] += 1
print("gaps", gaps.most_common(6))
PY
```

Result of that command on 2026-12-16:

```text
n 814
kinds {'RX_UNEXPECTED': 814}
bytes {64: 814}
elapsed 9 16
hex_len {128: 814}
0103 0
0183 0
010320ab 0
gaps [(22, 1372), (23, 38), (44, 32), (24, 20), (45, 7), (46, 2)]
```

`dffc5f0a` occurs 1695 times across those 814 payloads. Spacing of 11 bytes appears when `df fc` is counted as a marker as well as `df e9` / `df f4` / `df ea`. Both counts come from the same file.

## Source lines

| Item | Path | Lines |
|---|---|---|
| Default port `/dev/ttyS7` | `NavOA_ws/src/NavOA_ros/src/velocity_subscriber.cpp` | 50 |
| Open log "115200 8N1" | same file | 61 |
| Baud, 8N1, no RTS/CTS | `NavOA_ws/src/NavOA_ros/src/motor/serial_port.cpp` | 35–42 |
| `exchange`: flush, write, read until capacity or timeout | same file | 76–126 |
| 64-byte RX buffer, 50 ms | `NavOA_ws/src/NavOA_ros/src/motor/motor_session.cpp` | 85–102 |
| Device id `0x01` | `NavOA_ws/src/NavOA_ros/src/motor/motor_protocol.hpp` | 16 |
| Expected reply shape | same file | 55 |
| Read request `0x03` / `0x20AB` / quantity 2 | `NavOA_ws/src/NavOA_ros/src/motor/motor_protocol.cpp` | 101–108 |
| `RX_UNEXPECTED` when short-frame and `raw.size() >= 9` | same file | 165–168, 193–195 |
| Log text assembly | same file | 185–199 |
| ROS warn | `NavOA_ws/src/NavOA_ros/src/velocity_subscriber.cpp` | 102–113 |

Request bytes recorded by the PTY test, not by this serial capture: `010320ab0002be2b` in `motor_pty_test.cpp` (echo fixture around the `RX_UNEXPECTED bytes=17` expectation).
