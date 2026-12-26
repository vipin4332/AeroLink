# Changelog

## 2.5
- A burst of bad packets no longer re-initialises the radio while the link is healthy.
- The GDO0 interrupt is detached during re-init, removing spurious interrupts and a short blind period.

## 2.4
- Flight logging to ESP32 flash with a size quota and automatic removal of old flights.

## 2.3
- `BUILD_FLIGHT` profile to switch between bench and flight settings.

## 2.2
- Feedback to the ground station for blocked uplink traffic.

## 2.1
- TX completion detected by GDO0 interrupt or SPI state.
- Configurable preamble quality threshold and automatic radio recovery.
