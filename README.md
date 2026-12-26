# AeroLink

A custom MAVLink telemetry link for Pixhawk, built with two ESP32-S3 boards and CC1101 433 MHz radios.

```
Pixhawk TELEM2 <-> ESP32-S3 (AIR) <-> CC1101  ~~ 433.5 MHz ~~  CC1101 <-> ESP32-S3 (GROUND) <-> USB <-> Mission Planner / QGroundControl
```

B.Tech (ECE) minor project, Jaypee University of Engineering & Technology, Guna.

## Features

- Two-way MAVLink v1/v2 over a half-duplex ping-pong protocol with CRC and sequence-based loss counting
- Selectable uplink filter, with `COMMAND_ACK(DENIED)` and a status message for blocked traffic
- Automatic radio recovery after TX errors, bad-packet streaks or long silence
- Link quality reported to the ground station as `STATUSTEXT`
- Flight logging to ESP32 flash (`.tlog`), with USB download tools
- Bench profile with a simulated Pixhawk, and a flight profile with build-time safety guards

## Hardware

| Qty | Part |
|----:|------|
| 2 | ESP32-S3 DevKit (N16R8) |
| 2 | CC1101 433 MHz module with antenna |
| 1 | Pixhawk flight controller (ArduPilot) |
| 2 | LED + 330 Ω resistor |

Wiring is in [hardware/wiring](hardware/wiring/README.md).

## Quick start

1. Install the Arduino IDE, the ESP32 board package and **RadioLib 7.5.0** (8.x is not supported).
2. Open `firmware/AeroLink/AeroLink.ino`.
3. Select an ESP32-S3 board, 16 MB flash and a 16 MB FATFS partition scheme. If you use the native USB port, enable *USB CDC On Boot*.
4. In `aerolink_config.h` set `NODE_ROLE` to `ROLE_AIR` and upload to the first board. Set it to `ROLE_GROUND` and upload to the second.
5. Keep `BUILD_FLIGHT 0` and open the Serial Monitor at 115200 baud. Both boards should report `link=UP`.

To connect a real Pixhawk and ground station, set `BUILD_FLIGHT 1` on both boards and connect the ground station to the GROUND board's COM port at 115200 baud.

## Safety

- **Remove the propellers for all bench tests.**
- The default `UPLINK_POLICY 3` blocks only high-bandwidth traffic. **It forwards force arm/disarm, parameter writes and reboot commands to the Pixhawk.** Use `UPLINK_POLICY 1` for a restrictive whitelist.
- The link has no encryption or authentication. Anyone with matching radio settings can receive it or transmit on it.
- This is a student project, not certified avionics. Keep an independent RC transmitter for control.

## Radio regulations

You are responsible for operating legally. India has licence-exemption rules for low-power devices in 433.05–434.79 MHz (2022). Check the current power and usage limits there, or your own country's rules, before transmitting.

## Documentation

- [Architecture](docs/architecture.md)
- [Protocol](docs/protocol.md)
- [RF configuration](docs/rf_configuration.md)
- [Flight logging](docs/flight_logging.md)
- [Testing](docs/testing.md)

## Repository layout

```
firmware/AeroLink/   Arduino sketch (one firmware for both boards)
tools/               Log download and serial logging scripts
hardware/            Wiring and parts list
docs/                Documentation
test/                PC tests for the protocol and log engine
```

## Authors

Vipin Saini and Nimisha Dhakad, under the guidance of Dr. Deepak Sharma.

## License

[MIT](LICENSE). RadioLib is a separate library with its own license.
