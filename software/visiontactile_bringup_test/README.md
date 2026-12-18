# visiontactile integration board — bring-up + NeoPixel test

Test code for a freshly built **visiontactile integration shield**
(`hardware/A01_*`, `hardware/B01_*`). It proves that everything behind the
on-board **USB2514B hub** enumerates on the host, that both serial paths
round-trip data, and that a **NeoPixel ring on D6** takes commands over that
same path.

## Board recap (traced from the B01 PCB, not guessed)

One USB-C cable (J5) leaves the board into the hub (U2). Downstream:

| Hub port | Goes to | Lands on |
|---|---|---|
| DN1 | `TP1` (D-) / `TP2` (D+), power on `TP11`/`TP12` | camera pads |
| DN2 | `U3` FT234XD → `J2-14/15` | Nano **D0/RX**, **D1/TX** |
| DN3 | `U1` FT234XD → `TP9` (RX) / `TP10` (TX), power on `TP13`/`TP14` | CoinFT UART pads |
| DN4 | `TP19` (D-) / `TP20` (D+), power on `TP18`/`TP21` | spare 4th port |

Plus the GPIO tap this firmware uses:

| Pad | Net | Use |
|---|---|---|
| `TP16` | Nano **D6** | **NeoPixel ring DIN** |
| `TP15` / `TP17` | +5 V / GND | ring power |
| `TP22` | Nano **A7** | spare — **analog-in only**, cannot drive pixels |

So a healthy board shows the host, from **one** cable: **2 × USB-serial COM
ports** and **1 × UVC camera**. Both bridges are FT234XD (`0403:6015`) and look
identical in Device Manager — the tests tell them apart by *behavior*: the
Arduino answers an identify handshake, the CoinFT bridge does not.

### Two things about this board that shape the software

1. **There is no reset line to the Nano.** `U3`'s CBUS0 and RTS pins are
   unconnected, so DTR/RTS cannot toggle RESET. Consequences:
   - You **cannot upload sketches through the board's USB-C.** Flash the Nano
     over its own USB connector.
   - Opening the shield's COM port does **not** reset the Nano, so there is no
     boot banner to wait for. That is exactly why identification uses an
     `ENQ`/`ID?` handshake instead.
2. **The ring runs on bus power.** +5 V at `TP15` is USB-C VBUS, shared with the
   hub, both bridges, the camera and the Nano. A 16-LED ring at full white is
   ~960 mA — well past a 500 mA port budget. The firmware therefore enforces a
   current cap (`BUDGET`, default 400 mA) by scaling brightness before every
   `show()`. Leave it on unless the ring has its own supply.

## Files

| File | Runs on | What it does |
|------|---------|--------------|
| `arduino_nano_bringup/arduino_nano_bringup.ino` | Arduino Nano | Identify banner, byte echo, LED heartbeat, and the full NeoPixel command set with a current budget. |
| `vt_serial.py` | Host | Shared port discovery + `NanoClient`, plus `SimNano`/`SimCoinFT` simulators so every script runs with no hardware. |
| `host_bringup_test.py` | Host | Whole-board test: enumeration → identify → round-trip → ring → CoinFT → camera → PASS/FAIL. |
| `test_neopixel.py` | Host | Conformance + performance test for the ring firmware (47 checks). |
| `neopixel_console.py` | Host | Interactive/one-shot driver for the ring — the bench tool. |
| `read_coinft_direct.py` | Host | Talks to a bare CoinFT over any 3.3 V FTDI cable, no board needed. |

## Firmware protocol

115200 8N1. One `\n`-terminated command in, exactly one reply line out
(`OK …` / `ERR …` / `#ID …`). **Wait for the reply before sending the next
command** — `show()` masks interrupts for ~30 µs per LED and bytes arriving in
that window are lost. Request/response pacing makes that impossible.

| Command | Reply | Notes |
|---|---|---|
| `ID?` or `0x05` | `#ID VT-NANO-BRINGUP 2.0.0 115200 PIN6 N16` | port identification |
| `PING` | `OK PONG <ms>` | |
| `STAT` | `OK STAT n= b= budget= est= mode= speed= up= a7=` | `est` = estimated ring mA; `a7` = TP22 |
| `HELP` | `OK HELP …` | |
| `ECHO <n>` | `OK ECHO <n>`, n bytes verbatim, `OK ECHOEND <n>` | throughput test |
| `N <1-64>` / `B <0-255>` / `BUDGET <mA>` | `OK …` | count / brightness / current cap |
| `P <i> <r> <g> <b>` | `OK P` | stage one pixel |
| `A <r> <g> <b>` | `OK A` | stage all |
| `R <start> <cnt> <r> <g> <b>` | `OK R` | stage a range |
| `SHOW` / `CLR` | `OK SHOW <est_mA>` / `OK CLR` | latch / blank |
| `M <mode> [speed_ms] [r g b]` | `OK M <mode>` | `off solid rainbow chase comet blink breathe` |
| `FRAME <n>` | `OK FRAME <n> <est_mA>` | then send `n×3` RGB bytes + 1 XOR byte |
| `SELFTEST` | `OK SELFTEST <ms>` | blocking ~2 s visible sweep |

`FRAME` is the fast path: the host renders and streams whole frames (see
`neopixel_console.py --spin`), which is how a real application should drive it.

## Hardware-dev steps

### 1. Flash the Nano
Needs the **Adafruit NeoPixel** library (Library Manager → "Adafruit NeoPixel").
Open `arduino_nano_bringup/arduino_nano_bringup.ino`, select **Arduino Nano**,
upload **over the Nano's own USB port** (see above — the shield cannot do it).

Or with the CLI that ships inside Arduino IDE 2.x:
```bash
arduino-cli lib install "Adafruit NeoPixel"
arduino-cli compile --fqbn arduino:avr:nano arduino_nano_bringup
arduino-cli upload  --fqbn arduino:avr:nano -p COM5 arduino_nano_bringup
# older bootloader? add :cpu=atmega328old to the fqbn
```
Current build: 9,566 B flash (31%), 845 B RAM (41%).

If your ring is not 16 LEDs, either change `DEFAULT_PIXELS` in the sketch or set
it at runtime with `N <count>`.

### 2. Wire the ring
`TP16 → DIN`, `TP15 → VCC (5 V)`, `TP17 → GND`. Keep DIN short; if it is not,
put 330–470 Ω in series at the ring end. D6 is a 5 V push-pull output, so the
WS2812's V<sub>IH</sub> of 3.5 V is met with no level shifter.

### 3. Prep the CoinFT bridge (pick one)
- **Loopback (no sensor):** jumper `TP9 ↔ TP10`. Bytes come straight back.
- **Live sensor:** wire a real CoinFT to `TP9/TP10` + `TP13/TP14` and run with
  `--coinft-live` to speak the actual `s`/`i`/`t`/`q` protocol.

### 4. Plug the board into the host and run

```bash
pip install pyserial            # required
pip install opencv-python       # optional, for the camera check

python host_bringup_test.py                 # full test, CoinFT in loopback
python host_bringup_test.py --coinft-live   # real CoinFT attached
python host_bringup_test.py --visual        # + visible ring sweep
python host_bringup_test.py --list          # just enumerate and exit

python test_neopixel.py --port COM6         # deep ring test
python neopixel_console.py --auto           # interactive bench console
```

Force ports if identification picks wrong:
```bash
python host_bringup_test.py --arduino-port COM6 --coinft-port COM7
```

## No hardware yet? Run everything in simulation

`vt_serial.SimNano` is a behavioural model of the firmware — same commands,
same argument validation, same current estimate and clamp — and `SimCoinFT`
models the second bridge in loopback or live-stream mode.

```bash
python host_bringup_test.py --sim
python test_neopixel.py --sim
python neopixel_console.py --sim --spin 5
```

This exercises the host scripts end to end before the board exists. It says
**nothing** about real hardware, and every simulated result is labelled as such
(throughput numbers in particular are meaningless — the simulator models no
UART timing).

## Expected output (healthy board)

```
--- Serial ports seen by the host ---
  COM6      VID:PID=0403:6015  serial=D30ABC12   loc=1-1.2      USB Serial (FT234XD)
  COM7      VID:PID=0403:6015  serial=D30ABC34   loc=1-1.3      USB Serial (FT234XD)

--- Checks ---
  [PASS] enumeration: >=2 USB-serial bridges - found 2 FTDI-like port(s)
  [PASS] both bridges behind one hub - 2 ports share hub path 1-1.2
  [PASS] identify Arduino @ COM6 - #ID VT-NANO-BRINGUP 2.0.0 115200 PIN6 N16
  [PASS] Arduino round-trip @ COM6 - 2048 bytes echoed OK (10.8 KiB/s round-trip)
  [PASS] ring data pin @ COM6 - D6 (TP16), 16 pixels configured
  [PASS] ring current clamp @ COM6 - full white capped to ~98 mA under a 100 mA budget
  [PASS] ring FRAME push @ COM6 - 60 frames of 16 px in 0.55s (109 fps)
  [PASS] CoinFT bridge loopback @ COM7 - 2048 bytes echoed OK (10.9 KiB/s)
  [PASS] camera (UVC) index 0 - grabbed 640x480 frame
```

## Interpreting failures

- **Only one FTDI port shows up** → the hub isn't enumerating both downstream
  bridge ports, or a bridge/oscillator/LDO isn't coming up. Check the 3.3 V rail
  (D9 lit = 3.3 V present, D8 = 5 V), `Y2`'s 24 MHz clock into `XTALIN`, and
  `R6`'s pull-up on `RESET_N`.
- **`[WARN] both bridges behind one hub`** → you have two boards or a stray FTDI
  cable plugged in; force the ports explicitly.
- **No `#ID` banner** → Nano not flashed, wrong baud, or the Nano↔`U3` TX/RX
  path is open. Confirm the D13 heartbeat blink first; it runs with no host.
  Remember the shield cannot flash the Nano.
- **Round-trip mismatch** → framing/baud error or a marginal UART signal.
- **CoinFT loopback fails** → the `TP9↔TP10` jumper isn't on, or that bridge's
  TX/RX is swapped.
- **Ring commands `OK` but nothing lights** → the data line is write-only, so the
  firmware cannot tell. Check DIN on `TP16` (not `TP22`, which is analog-in
  only), ring GND common with `TP17`, brightness not 0, and the current budget
  not clamping to near-zero (`STAT` shows `est`).
- **Ring flickers or the port drops when the ring is bright** → VBUS sag. Lower
  `BUDGET`, or power the ring separately with a common ground.
- **No camera** → the hub isn't enumerating DN1, or OpenCV isn't installed
  (a `[SKIP]`, not a `[FAIL]`).

## Notes

- The CoinFT protocol (`s`/`i`/`t`/`q`, `0x02…0x03` framing, 24-byte packets)
  mirrors `software/coin-ft-main/` — see `calibration/coinft_data_collection.py`
  for the reference host implementation.
- Console output is deliberately ASCII: the Windows console is cp1252 and
  mangles typographic dashes.
