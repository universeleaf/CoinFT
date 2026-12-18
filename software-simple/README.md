# software-simple

The everyday way to use the visiontactile board: drive the **NeoPixel ring**,
read the **CoinFT sensor**, and look at the **camera** — three things, two files.

This assumes the board already works. If you have a *freshly assembled* board and
want to prove it does, use `software/visiontactile_bringup_test/` instead; that
kit tests and reports PASS/FAIL. Nothing here depends on it.

```
software-simple/
  software-simple.ino   # firmware for the Arduino Nano
  visiontactile.py      # host script
```

## Wiring

Everything reaches the host through one USB-C cable and the board's USB2514B hub.

| What | Pad on the shield | Notes |
|---|---|---|
| Ring data | `TP16` (Nano **D6**) | 5 V push-pull, no level shifter needed |
| Ring power | `TP15` (+5 V), `TP17` (GND) | shared USB bus power — see the warning below |
| CoinFT | `TP9` (RX), `TP10` (TX), `TP13`/`TP14` (5 V/GND) | 1 Mbaud |
| Camera | `TP1` (D-), `TP2` (D+), `TP11`/`TP12` (5 V/GND) | UVC, hub port 1 |

Keep the ring's DIN wire short, or put 330–470 Ω in series at the ring end.

## Setup

```bash
pip install pyserial numpy        # required
pip install opencv-python         # only for the camera and demo preview
```

Firmware needs the **Adafruit NeoPixel** library (Arduino IDE → Library Manager
→ "Adafruit NeoPixel"). Open `software-simple.ino`, select **Arduino Nano**,
upload. Set `NUM_PIXELS` at the top of the sketch to your ring size (default 16).

> **Flash over the Nano's own USB port, not the board's USB-C.** The shield
> leaves the USB-UART bridge's CBUS0/RTS pins unconnected, so nothing can toggle
> the Nano's RESET and the bootloader is unreachable through the board.

With the CLI bundled inside Arduino IDE 2.x:

```bash
arduino-cli compile --fqbn arduino:avr:nano software-simple
arduino-cli upload  --fqbn arduino:avr:nano -p COM5 software-simple
```

Builds to 5,792 B flash (18%) and 294 B RAM (14%).

## Host commands

```bash
python visiontactile.py list                     # what's connected
python visiontactile.py ring --color 255,0,0     # whole ring red
python visiontactile.py ring --pixel 3,0,255,0   # pixel 3 green
python visiontactile.py ring --brightness 32
python visiontactile.py ring --off
python visiontactile.py coinft --seconds 5       # stream raw counts
python visiontactile.py coinft --tare --seconds 5
python visiontactile.py camera                   # live preview, q to quit
python visiontactile.py camera --index 1
python visiontactile.py demo                     # all three at once
```

| Command | What it does |
|---|---|
| `list` | Every serial port and camera index, and which port is the Nano vs the CoinFT. |
| `ring` | `--color R,G,B`, `--pixel I,R,G,B`, `--brightness 0-255`, `--off`. Flags combine; the ring stays lit after the script exits. |
| `coinft` | Streams the 12 raw capacitance channels. `--tare` zeroes at start, `--seconds` sets the duration, `--print-hz` the display rate (the sensor itself runs ~1 kHz). |
| `camera` | Live preview window with FPS in the title bar. `q` quits. |
| `demo` | Press the sensor → the ring lights a proportional blue→red arc, with the camera preview and a level bar. `--scale` tunes sensitivity, `--no-camera` skips the video. |

`--ring-port COM6` and `--coinft-port COM7` skip auto-detection; they work
before or after the subcommand.

### Which port is which

Both USB-UART bridges on the board are FT234XD (`0403:6015`) — identical VID/PID,
identical description in Device Manager. The script tells them apart by asking:
the Nano answers `ID?` with an `#ID` banner, the CoinFT answers `q` with its
packet size. That is what `list` reports, and both probes are harmless to the
other device.

## Firmware commands

115200 8N1. One `\n`-terminated command in, exactly one reply line out. **Wait
for the reply before sending the next command** — `show()` disables interrupts
for ~30 µs per LED, and bytes that arrive in that window are lost. You can type
these straight into any serial monitor.

| Command | Reply | Meaning |
|---|---|---|
| `ID?` | `#ID VT-SIMPLE 1.0 N16` | identify this port, and report the ring size |
| `A <r> <g> <b>` | `OK` | set every pixel |
| `P <i> <r> <g> <b>` | `OK` | set pixel `i` |
| `B <0-255>` | `OK` | brightness (clamped, see below) |
| `CLR` | `OK` | all off |
| anything else | `ERR …` | |

The D13 LED blinks at 1 Hz as a heartbeat, so the board shows life even with no
host attached.

> **Brightness is capped on purpose.** `MAX_BRIGHTNESS` (default 64) limits the
> ring because it runs off USB-C VBUS shared with the hub, both bridges, the
> camera and the Nano. Sixteen LEDs at full white is ~960 mA against a 500 mA
> port budget, and a brownout drops every COM port on the board at once. Raise it
> only if the ring has its own supply.

## Troubleshooting

- **"No NeoPixel/Nano port found"** — the Nano isn't flashed with this sketch, is
  at the wrong baud, or the board isn't plugged in. Check the D13 heartbeat
  first; it runs with no host attached. Force the port with `--ring-port`.
- **"No CoinFT port found" / no response to `q`** — check the sensor's 3.3 V
  power and that TX/RX aren't swapped at `TP9`/`TP10`.
- **Ring commands return `OK` but nothing lights** — a WS2812 data line is
  write-only, so the firmware cannot tell. Check DIN is on `TP16` (not `TP22`,
  which is analog-in only and cannot drive pixels), that the ring's GND is common
  with `TP17`, and that brightness isn't 0.
- **Ring flickers, or COM ports drop when it's bright** — VBUS sag. Lower the
  brightness or power the ring separately with a common ground.
- **Camera opens the wrong device** — a laptop's built-in webcam is usually index
  0. Use `list` to see what's there, then `camera --index 1`.
- **Sensor counts look frozen** — the CoinFT only streams after `s`; the script
  sends it, but if a previous run died mid-stream, unplug and replug the cable.

## Notes

- The CoinFT here reports **raw capacitance counts**, not forces. Converting to
  N/Nm needs the calibration model in
  `software/coin-ft-main/hardware_configs/` (`CFT24_MLP.onnx` + `CFT24_norm.json`)
  and is deliberately out of scope for this folder.
- The framing used here (`0x02` + 12×uint16 LE + `0x03`) is the sensor's direct
  UART protocol, matching `coin-ft-main/calibration/coinft_data_collection.py`.
  The `0x00 0x00` header you'll see in `coin-ft-main/visualization/` is a
  *Teensy-multiplexed* stream — a different path that this board doesn't use.
- Console output is ASCII on purpose: the Windows console is cp1252 and mangles
  typographic dashes.
