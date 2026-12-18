#!/usr/bin/env python3
"""
neopixel_console.py — drive the ring on the visiontactile shield by hand.

The bench companion to test_neopixel.py: that one asserts, this one lets you
poke. Commands go out over the same path the real application will use
(host -> USB-C -> USB2514B -> FT234XD -> Nano UART -> D6/TP16 -> ring).

  python neopixel_console.py --port COM6              # interactive
  python neopixel_console.py --port COM6 --color 255,0,0
  python neopixel_console.py --port COM6 --mode rainbow --speed 25
  python neopixel_console.py --port COM6 --spin 10    # host-driven FRAME spin
  python neopixel_console.py --sim                    # no hardware attached
  python neopixel_console.py --auto                   # find the Nano port itself

Interactive shell: type firmware commands directly (A 255 0 0, M rainbow, STAT,
...) or use the shortcuts below. Blank line repeats nothing; Ctrl-C exits and
blanks the ring.

  red / green / blue / white / off      solid colours
  dim <0-255>                           brightness
  spin [seconds]                        host-rendered comet via FRAME
  wipe <r> <g> <b>                      one pixel at a time
  demo                                  cycle every firmware mode
  ?                                     firmware HELP
"""

import argparse
import sys
import time

import vt_serial as vt
from vt_serial import NanoClient, SimNano, VtError

SHORTCUT_COLORS = {
    "red": (255, 0, 0), "green": (0, 255, 0), "blue": (0, 0, 255),
    "white": (255, 255, 255), "yellow": (255, 200, 0), "cyan": (0, 255, 255),
    "magenta": (255, 0, 255), "off": (0, 0, 0),
}


def find_nano():
    """Return the COM port that answers the '#ID' banner, or None."""
    for p in vt.ftdi_candidates(vt.list_ports()):
        try:
            client = NanoClient.open(p.device, vt.ARDUINO_BAUD)
        except Exception:
            continue
        try:
            if client.identify():
                return p.device
        finally:
            client.close()
    return None


# ---------------------------------------------------------------------------
# Host-rendered effects — the ring is a dumb display, the host computes pixels
# and pushes whole frames. This is the path a real application would use.
# ---------------------------------------------------------------------------
def spin(client, n, seconds=10.0, fps=40, tail=0.55):
    """A comet rendered on the host and streamed with FRAME."""
    t0 = time.time()
    frames = 0
    while time.time() - t0 < seconds:
        phase = (time.time() - t0) * 1.5
        pixels = []
        for i in range(n):
            # angular distance from the comet head, wrapped to [-0.5, 0.5]
            d = ((i / n) - (phase % 1.0) + 0.5) % 1.0 - 0.5
            lvl = max(0.0, 1.0 - abs(d) / tail) ** 3
            pixels.append((int(60 * lvl), int(120 * lvl), int(255 * lvl)))
        client.frame(pixels)
        frames += 1
        time.sleep(max(0.0, 1.0 / fps - 0.002))
    dt = time.time() - t0
    return frames, dt


def wipe(client, n, rgb, delay=0.05):
    client.clear()
    for i in range(n):
        client.pixel(i, *rgb)
        client.show()
        time.sleep(delay)


def demo(client, n, dwell=2.0):
    for mode in ("rainbow", "chase", "comet", "breathe", "blink"):
        print(f"  mode {mode}")
        client.mode(mode, 30, (0, 128, 255))
        time.sleep(dwell)
    client.mode("off")


# ---------------------------------------------------------------------------
def interactive(client, n):
    print("\nType firmware commands (HELP for the list) or shortcuts: "
          + ", ".join(SHORTCUT_COLORS) + ", dim <v>, spin [s], wipe r g b, demo.")
    print("Ctrl-C or 'quit' to exit.\n")
    while True:
        try:
            raw = input("ring> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if not raw:
            continue
        toks = raw.split()
        head = toks[0].lower()

        try:
            if head in ("quit", "exit", "q"):
                return
            elif head in SHORTCUT_COLORS:
                client.all(*SHORTCUT_COLORS[head])
                print(" ", client.show())
            elif head == "dim" and len(toks) == 2:
                print(" ", client.brightness(int(toks[1])))
                print(" ", client.show())
            elif head == "spin":
                secs = float(toks[1]) if len(toks) > 1 else 10.0
                frames, dt = spin(client, n, secs)
                print(f"  {frames} frames in {dt:.1f}s ({frames / dt:.0f} fps)")
            elif head == "wipe" and len(toks) == 4:
                wipe(client, n, tuple(int(v) for v in toks[1:4]))
            elif head == "demo":
                demo(client, n)
            elif head == "?":
                print(" ", client.cmd_ok("HELP"))
            else:
                print(" ", client.cmd(raw))       # straight to the firmware
        except (VtError, ValueError) as e:
            print(f"  error: {e}")


def main():
    ap = argparse.ArgumentParser(description="interactive NeoPixel ring console")
    ap.add_argument("--port", help="COM port of the Nano bridge")
    ap.add_argument("--auto", action="store_true",
                    help="auto-detect the Nano port by its #ID banner")
    ap.add_argument("--sim", action="store_true", help="no hardware; use the simulator")
    ap.add_argument("--pixels", type=int, default=None,
                    help="override the ring size (default: whatever the firmware reports)")
    ap.add_argument("--color", help="set a solid colour and exit, e.g. 255,0,0")
    ap.add_argument("--brightness", type=int, help="set brightness and exit")
    ap.add_argument("--mode", help="set an animation mode and exit")
    ap.add_argument("--speed", type=int, default=40, help="animation step time in ms")
    ap.add_argument("--spin", type=float, metavar="SECONDS",
                    help="run the host-rendered comet for N seconds and exit")
    ap.add_argument("--clear", action="store_true", help="blank the ring and exit")
    args = ap.parse_args()

    port = args.port
    if not args.sim and not port:
        if not args.auto:
            print("No --port given; searching for the Nano (same as --auto)...")
        port = find_nano()
        if not port:
            sys.exit("Could not find a port answering the '#ID' banner. Is the "
                     "Nano flashed with arduino_nano_bringup.ino? "
                     "(Use --sim to try this script without hardware.)")
        print(f"Found the Nano on {port}")

    client = (NanoClient(SimNano(pixels=args.pixels or vt.DEFAULT_PIXELS), name="SIM")
              if args.sim else NanoClient.open(port, vt.ARDUINO_BAUD))

    try:
        banner = client.identify()
        if not banner:
            sys.exit(f"{port} did not answer the identify handshake.")
        print(banner)
        n = args.pixels or client.banner_fields().get("pixels", vt.DEFAULT_PIXELS)
        if args.pixels:
            client.set_pixels(args.pixels)

        did_something = False
        if args.brightness is not None:
            print(" ", client.brightness(args.brightness)); did_something = True
        if args.color:
            rgb = [int(v) for v in args.color.replace(",", " ").split()]
            print(" ", client.all(*rgb)); print(" ", client.show())
            did_something = True
        if args.mode:
            print(" ", client.mode(args.mode, args.speed)); did_something = True
        if args.spin:
            frames, dt = spin(client, n, args.spin)
            print(f"  {frames} frames in {dt:.1f}s ({frames / dt:.0f} fps)")
            did_something = True
        if args.clear:
            print(" ", client.clear()); did_something = True

        if not did_something:
            interactive(client, n)
    except VtError as e:
        sys.exit(f"error: {e}")
    finally:
        try:
            client.mode("off")
            client.clear()
        except Exception:
            pass
        client.close()


if __name__ == "__main__":
    sys.exit(main() or 0)
