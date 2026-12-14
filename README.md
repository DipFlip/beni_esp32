# beni_esp32

USB-serial to BLE **Xbox Wireless Controller** (Series X, `0x045E:0x0B13`) bridge for ESP32-C3. Lets a Mac/Linux host send stick and button inputs to an iPhone running the Mondo app to control a Beni robot over Bluetooth.

## Flash (ESP32-C3)

Requires `arduino-cli` with the `esp32:esp32` core (`>=3.3.x`):

```bash
arduino-cli lib install "ESP32-BLE-Gamepad"

FQBN="esp32:esp32:esp32c3:CDCOnBoot=cdc,FlashMode=dio,PartitionScheme=huge_app"
arduino-cli compile --fqbn "$FQBN" firmware
arduino-cli upload --fqbn "$FQBN" -p /dev/cu.usbmodem* firmware
```

## Pair & Drive

1. Keep the ESP32-C3 plugged into your computer over USB-C.
2. On iPhone, open **Settings → Bluetooth** and pair **`Xbox Wireless Controller`**.
3. Open the **Mondo** app connected to Beni (keep it in the foreground).
4. Start the local browser controller (zero Python dependencies):

```bash
python3 gamepad.py web --scale 0.9
# Open http://127.0.0.1:8765
```

Hold multiple keys simultaneously (`WASD` left stick, `IJKL` / arrows right stick, `1–4` A/B/X/Y, `Q`/`E` LB/RB, `U`/`O` LT/RT, `Space` stop), or drag the virtual sticks.

Other CLI commands:

```bash
python3 gamepad.py status                          # BLE connection & watchdog state
python3 gamepad.py nudge --ly 0.9 --duration 0.4   # short pulse, auto-centers
python3 gamepad.py sweep --stick both --scale 1.0  # circle sweep for calibration
python3 gamepad.py pair                            # disconnect peer & re-advertise
python3 gamepad.py clear-bonds                     # erase BLE bonds & reboot
```

## Python API

```python
from gamepad import Esp32Gamepad

with Esp32Gamepad() as pad:
    # Sticks: -1..+1 (+x right, +y up/forward). Keep sending faster than 300 ms.
    pad.set_state(lx=0.5, ly=0.9, rx=0.0, ry=0.0)
    pad.stop()
```

## Safety

The firmware runs a **300 ms deadman watchdog** (`WATCHDOG <ms>`): if any stick, trigger, or button is active and no serial frame arrives within 300 ms, all inputs automatically center and release. Opening/closing the serial port from `gamepad.py` clears `HUPCL` so it does not reset the ESP32-C3 or drop BLE.
