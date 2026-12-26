# Wiring

## CC1101 to ESP32-S3 (same on both boards)

| CC1101 | ESP32-S3 |
|--------|----------|
| VCC | 3V3 (**not 5 V**) |
| GND | GND |
| SCK | GPIO 12 |
| SO / MISO | GPIO 13 |
| SI / MOSI | GPIO 11 |
| CSN | GPIO 10 |
| GDO0 | GPIO 4 |
| GDO2 | not connected |

LED: GPIO 2 → 330 Ω → LED → GND.

## Pixhawk TELEM2 to AIR board

| Pixhawk | ESP32-S3 |
|---------|----------|
| TX | GPIO 16 (RX) |
| RX | GPIO 17 (TX) |
| GND | GND |

ArduPilot parameters: `SERIAL2_PROTOCOL = 2` (MAVLink2), `SERIAL2_BAUD = 57`. Stream rates are set with `SR2_*`.
