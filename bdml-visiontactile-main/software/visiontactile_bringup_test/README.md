# visiontactile integration board — bring-up test

Test code to validate a freshly built **visiontactile integration shield**
(`hardware/A01_*` / `hardware/B01_*`). It proves that everything behind the
on-board **USB2514B hub** both **enumerates** on the host and **round-trips
serial data**.

## Board recap (what we're testing)

One USB-C cable leaves the hub. Three devices feed into it:

```
  CoinFT   --UART (1 Mbaud)-->  [USB-UART bridge #1] --\
  Nano TX/RX --UART---------->  [USB-UART bridge #2] ----> [USB2514B hub] --USB-C--> HOST PC
  Camera   --native USB----------------------------/
```

So a healthy board shows up on the host as, from **one** cable:

- **2 × USB-serial COM ports** — one is the Arduino bridge, one is the CoinFT bridge
- **1 × UVC camera** — the vision sensor

Both bridges are FTDI (FT234XD) parts, so they look alike in Device Manager.
The test tells them apart by *behavior*: the Arduino answers an identify
handshake; the CoinFT bridge does not.

## Files

| File | Runs on | What it does |
|------|---------|--------------|
| `arduino_nano_bringup/arduino_nano_bringup.ino` | Arduino Nano | Prints an `#ID` banner, echoes bytes (round-trip), blinks the LED as a heartbeat. |
| `host_bringup_test.py` | Host PC | Enumerates ports + camera, identifies the Nano, round-trips both COM ports, grabs a camera frame, prints PASS/FAIL. |

## What gets checked

1. **Enumeration** — at least two USB-serial bridges appear on one cable.
2. **Arduino path** — host sends `ENQ`, gets the `#ID VT-NANO-BRINGUP ...`
   banner back (positive port ID), then round-trips a random payload
   (Nano → UART → bridge → hub → USB-C → host and back). Reports throughput.
3. **CoinFT bridge path** — round-trips the second bridge. Two modes (below).
4. **Camera** — opens a video device and grabs one frame (optional; needs OpenCV).

## Hardware-dev steps

### 1. Flash the Nano
Open `arduino_nano_bringup/arduino_nano_bringup.ino` in the Arduino IDE (or
`arduino-cli`), select **Arduino Nano**, and upload. The onboard LED should
start blinking at ~2 Hz. `BAUD` in the sketch is **115200** and must match the
host script.

### 2. Prep the CoinFT bridge (pick one)
- **Loopback (no sensor needed):** put a jumper across **TX ↔ RX** on the
  CoinFT UART header. The host will send bytes and expect them straight back.
- **Live sensor:** plug in a real CoinFT and run the host script with
  `--coinft-live` so it speaks the actual `s`/`i`/`t`/`q` protocol and counts
  the framed `0x02 … 0x03` packets.

### 3. Plug the board into the host with the USB-C cable.

### 4. Run the host test
```bash
pip install pyserial            # required
pip install opencv-python       # optional, for the camera check

python host_bringup_test.py                 # full test, CoinFT in loopback
python host_bringup_test.py --coinft-live   # real CoinFT attached
python host_bringup_test.py --list          # just enumerate and exit
python host_bringup_test.py --no-camera     # skip the camera probe
```

If auto-detection ever picks the wrong port, force them:
```bash
python host_bringup_test.py --arduino-port COM6 --coinft-port COM7
```

## Expected output (healthy board)

```
--- Serial ports seen by the host ---
  COM6      VID:PID=0403:6015  serial=D30ABC12   USB Serial (FT234XD)
  COM7      VID:PID=0403:6015  serial=D30ABC34   USB Serial (FT234XD)

--- Checks ---
  [PASS] enumeration: >=2 USB-serial bridges — found 2 FTDI-like port(s)
  [PASS] identify Arduino @ COM6 — #ID VT-NANO-BRINGUP 1.0.0 115200
  [PASS] Arduino round-trip @ COM6 — 4096 bytes echoed OK (xx.x KiB/s round-trip)
  [PASS] CoinFT bridge loopback @ COM7 — 2048 bytes echoed OK (...)
  [PASS] camera (UVC) index 0 — grabbed 640x480 frame
============================================================
  ALL CHECKS PASSED
```

## Interpreting failures

- **Only one FTDI port shows up** → hub isn't enumerating both downstream bridge
  ports, or one bridge/oscillator/LDO isn't coming up. Check 3.3 V rail and the
  hub's downstream-port strapping.
- **No `#ID` banner** → Nano not flashed, wrong baud, or the Nano↔bridge TX/RX
  is swapped/open. Confirm the LED heartbeat first.
- **Round-trip mismatch** → framing/baud error or a marginal signal on that UART
  path (check series resistors / ESD parts on the line).
- **CoinFT loopback fails** → the TX↔RX jumper isn't on, or that bridge's
  TX/RX is swapped.
- **No camera** → hub isn't enumerating the native-USB port, or OpenCV isn't
  installed (that's a `[SKIP]`, not a `[FAIL]`).

## Notes

- Opening the Arduino port toggles DTR and resets the Nano; the script waits
  ~2 s for the bootloader before talking to it. That's expected.
- The CoinFT protocol details (`s`/`i`/`t`/`q`, `0x02…0x03` framing, 24-byte
  packets) mirror `software/coin-ft-main/` — see
  `calibration/coinft_data_collection.py` for the reference host implementation.
