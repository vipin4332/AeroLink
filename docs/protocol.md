# Radio protocol

```
[0xA5][LEN][SEQ][TYPE][PAYLOAD 0..57][CRC_L][CRC_H]
```

CRC-16/MCRF4XX over `LEN, SEQ, TYPE, PAYLOAD`. The frame is at most 63 bytes (CC1101 FIFO).

| Type | Name | Direction | Payload |
|------|------|-----------|---------|
| 0x01 | MAV | both | MAVLink bytes |
| 0x02 | ACK | ground to air | received SEQ, RSSI, loss % |
| 0x03 | BEACON | air to ground | empty |

AIR transmits and GROUND replies immediately. GROUND never starts a transmission.

## Uplink policy

| `UPLINK_POLICY` | Behaviour |
|---|---|
| 0 | No uplink |
| 1 | Whitelist: handshake, parameter and mission reads, and (optionally) arm/disarm, mode, RTL, land, takeoff |
| 2 | Everything (bench only) |
| 3 (default) | Everything except stream-rate requests, FTP and log download |
