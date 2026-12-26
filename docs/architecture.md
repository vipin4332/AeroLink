# Architecture

One sketch runs on both boards. `NODE_ROLE` selects the behaviour at compile time.

| File | Purpose |
|------|---------|
| `AeroLink.ino` | Radio handling, AIR and GROUND logic |
| `aerolink_config.h` | Build profile, pins, RF and timing settings |
| `aerolink_core.h` | CRC, RF frame, MAVLink parser, uplink filter |
| `aerolink_flog.h` | Flight log engine |

**AIR** queues Pixhawk bytes, sends them in frames and passes accepted uplink frames back to the Pixhawk.

**GROUND** replies to each AIR frame, forwards telemetry to USB and injects link status messages between MAVLink frames.

The core and log headers do not depend on Arduino, so they can be tested on a PC.
