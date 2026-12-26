# RF configuration

Set in `aerolink_config.h`. Frequency, bit rate, deviation, preamble and sync word must match on both boards.

| Setting | Value |
|---------|-------|
| Frequency | 433.5 MHz |
| Bit rate | 38.4 kbps |
| Frequency deviation | 20 kHz |
| RX bandwidth | 101 kHz |
| Preamble | 32 bits |
| Sync word | 0x7A 0x5E |
| TX power | 0 dBm (bench), 10 dBm (flight) |

If packet loss is high, check antennas, 3.3 V supply stability and the distance between boards (very close boards can overload the receiver).
