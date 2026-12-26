# Flight logging

Each ARM starts a new `.tlog` in ESP32 flash. It closes a few seconds after DISARM. The oldest flights are removed when space runs low.

Requires `FLIGHT_LOG 1` and a partition scheme with a FAT or SPIFFS data partition. The partition is written raw, so anything already stored in it is overwritten.

```bash
pip install -r tools/requirements.txt
./tools/aerolog.py ls
./tools/aerolog.py get 1
```

Download only while disarmed; the radio link pauses during transfer. Close the ground station before reading the GROUND board.

`tools/portlog.py` saves a board's serial output to a file and reconnects automatically.
