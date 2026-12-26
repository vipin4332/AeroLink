# Testing

## PC tests

```bash
g++ -std=c++17 test/test_core.cpp -o test/test_core && ./test/test_core
```

## Bench (propellers removed)

1. `BUILD_FLIGHT 0`, both boards on USB: confirm `link=UP` and note `lost` and `rssi`.
2. Connect the Pixhawk, set `BUILD_FLIGHT 1`: confirm the ground station connects.
3. Check arm/disarm, mode change and blocked-command messages.
4. Power off one board and confirm the link recovers when it returns.

## Recorded results (firmware v2.4)

The project tests T0 to T12 passed. Packet loss in the radio pair test (T1) was about 0.6 % (19 November 2026).
These results were recorded on v2.4, not on the current v2.5.
