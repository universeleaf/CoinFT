#!/usr/bin/env python3
"""
test_neopixel.py — conformance + performance test for the Nano ring firmware.

Exercises every command in arduino_nano_bringup.ino over the shield's
USB-C -> USB2514B -> FT234XD -> Nano UART path: argument validation, bounds,
the current-budget clamp, binary FRAME framing and checksum, animation modes,
and sustained update rate.

  python test_neopixel.py --sim              # no hardware (default)
  python test_neopixel.py --port COM6        # real board
  python test_neopixel.py --port COM6 --visual   # also run the visible sweep

What it cannot check: whether any light actually came out. A WS2812 data line
is write-only, so the firmware's reply is the only evidence available; use
--visual (or neopixel_console.py) and your eyes for the rest.

Exit code 0 if every check passed.
"""

import argparse
import sys
import time

import vt_serial as vt
from vt_serial import NanoClient, SimNano, VtError


class Checks:
    def __init__(self):
        self.passed = 0
        self.failed = []

    def check(self, name, cond, detail=""):
        if cond:
            self.passed += 1
            print(f"  [PASS] {name}" + (f" - {detail}" if detail else ""))
        else:
            self.failed.append(name)
            print(f"  [FAIL] {name}" + (f" - {detail}" if detail else ""))
        return cond

    def info(self, name, detail):
        print(f"  [INFO] {name} - {detail}")

    def summary(self, simulated):
        total = self.passed + len(self.failed)
        print("\n" + "=" * 62)
        tag = "  (SIMULATED - no hardware involved)" if simulated else ""
        print(f"NEOPIXEL TEST SUMMARY{tag}")
        print("=" * 62)
        print(f"  {self.passed}/{total} checks passed")
        for name in self.failed:
            print(f"  [FAIL] {name}")
        print("=" * 62)
        return not self.failed


def section(title):
    print(f"\n--- {title} ---")


def run(client, c, visual=False, bench_frames=100):
    # -- identity ----------------------------------------------------------
    section("Identity and link")
    banner = client.identify()
    c.check("responds to ENQ/ID? with an #ID banner", bool(banner), banner or "")
    fields = client.banner_fields()
    c.check("banner is machine-parseable",
            {"name", "version", "baud", "pin", "pixels"} <= set(fields),
            str(fields))
    c.check("firmware drives the pin the shield breaks out (D6/TP16)",
            fields.get("pin") == vt.RING_PIN,
            f"firmware says D{fields.get('pin')}")
    n = fields.get("pixels", vt.DEFAULT_PIXELS)

    r1 = client.cmd_ok("PING")
    time.sleep(0.05)
    r2 = client.cmd_ok("PING")
    c.check("PING uptime advances",
            int(r2.split()[-1]) >= int(r1.split()[-1]), f"{r1!r} -> {r2!r}")

    c.check("HELP lists the command set", "FRAME" in client.cmd_ok("HELP"))

    st = client.stat()
    c.check("STAT reports every field",
            {"n", "b", "budget", "est", "mode", "up"} <= set(st), str(st))

    # -- argument validation ----------------------------------------------
    section("Argument validation")
    for cmd, why in [
        ("N 0",            "pixel count below range"),
        ("N 65",           "pixel count above MAX_PIXELS"),
        ("N",              "missing argument"),
        ("B 256",          "brightness above range"),
        ("B -1",           "brightness below range"),
        ("B abc",          "non-numeric argument"),
        ("BUDGET 99999",   "budget above range"),
        (f"P {n} 1 2 3",   "pixel index == count (out of range)"),
        ("P 0 1 2",        "too few colour components"),
        ("A 300 0 0",      "colour component above 255"),
        ("R 0 0 1 2 3",    "zero-length range"),
        ("M nonsense",     "unknown mode"),
        ("M",              "mode with no argument"),
        ("NOPE",           "unknown command"),
    ]:
        reply = client.cmd(cmd)
        c.check(f"rejects {cmd!r} ({why})", reply.startswith("ERR"), reply)

    reply = client.cmd("A 1 2 3")
    c.check("accepts a valid command after errors", reply.startswith("OK"), reply)

    # An overlong line must be dropped with an error, not overflow the buffer.
    client.drain()
    client.ser.write(b"A " + b"9" * 120 + b"\n")
    reply = client._readline(timeout=1.0).decode(errors="replace")
    c.check("rejects an overlong line", reply.startswith("ERR"), reply)
    client.drain()
    c.check("still alive after an overlong line",
            client.cmd("PING").startswith("OK PONG"))

    # -- state round-trip --------------------------------------------------
    section("State round-trip")
    client.set_pixels(n)
    client.brightness(64)
    client.budget(400)
    st = client.stat()
    c.check("N/B/BUDGET are readable back",
            st["n"] == n and st["b"] == 64 and st["budget"] == 400, str(st))

    client.clear()
    st = client.stat()
    c.check("CLR leaves only quiescent draw", st["est"] <= n + 1,
            f"est={st['est']} mA with n={n}")

    # Full white, generous budget: the estimate should approach ~60 mA/pixel.
    client.budget(5000)
    client.brightness(255)
    client.all(255, 255, 255)
    est_full = int(client.show().split()[-1])
    expected = n * 60
    c.check("full-white estimate is in the right ballpark",
            0.8 * expected <= est_full <= 1.2 * expected,
            f"{est_full} mA vs ~{expected} mA expected for {n} px")

    # -- the safety net ----------------------------------------------------
    section("Current budget clamp (bus-powered ring safety)")
    for budget in (50, 100, 200, 400):
        client.budget(budget)
        est = int(client.show().split()[-1])
        c.check(f"full white stays under a {budget} mA budget",
                est <= budget * 1.1 + 1, f"estimate {est} mA")

    client.budget(0)
    est = int(client.show().split()[-1])
    c.check("budget 0 disables the clamp (documented, dangerous)",
            est > 400, f"unclamped estimate {est} mA")
    client.budget(400)
    client.brightness(32)
    client.clear()

    # -- binary frame path -------------------------------------------------
    section("Binary FRAME path")
    frame = [((i * 37) % 256, (i * 73) % 256, (i * 151) % 256) for i in range(n)]
    reply = client.frame(frame)
    c.check("FRAME accepts a full-length frame", reply.startswith("OK FRAME"), reply)

    reply = client.frame(frame[: max(1, n // 2)])
    c.check("FRAME accepts a partial frame", reply.startswith("OK FRAME"), reply)

    client.drain()
    client.ser.write(f"FRAME {n}\n".encode())
    client.ser.write(bytes([1] * (n * 3)) + b"\xff")     # deliberate bad xor
    reply = client._readline(timeout=2.0).decode(errors="replace")
    c.check("FRAME rejects a bad checksum", reply.startswith("ERR"), reply)

    reply = client.cmd(f"FRAME {n + 1}")
    c.check("FRAME rejects a length above the pixel count",
            reply.startswith("ERR"), reply)

    client.drain()
    c.check("still alive after a rejected frame",
            client.cmd("PING").startswith("OK PONG"))

    # -- animation modes ---------------------------------------------------
    section("Animation modes")
    for mode in ("off", "solid", "rainbow", "chase", "comet", "blink", "breathe"):
        reply = client.mode(mode, 30, (0, 64, 255))
        c.check(f"mode {mode}", reply == f"OK M {mode}", reply)
    st = client.stat()
    c.check("STAT reflects the active mode", st["mode"] == "breathe", str(st))
    c.check("mode speed is applied", st["speed"] == 30, str(st))

    # -- throughput --------------------------------------------------------
    section("Throughput")
    ok, detail, kib = client.echo(4096)
    c.check("4096-byte round trip is byte-exact", ok, detail)
    if ok and kib:
        c.info("round-trip throughput", f"{kib:.1f} KiB/s "
               "(115200 baud full duplex tops out near 11 KiB/s each way)")

    t0 = time.time()
    for k in range(bench_frames):
        client.frame([(v[0], v[1], (v[2] + k) % 256) for v in frame])
    dt = time.time() - t0
    fps = bench_frames / dt if dt else float("inf")
    c.info("FRAME rate", f"{fps:.0f} fps for {n} pixels "
                         f"({bench_frames} frames in {dt:.2f}s)")
    c.check("frame rate is usable for animation", fps >= 20 or dt == 0,
            f"{fps:.0f} fps")

    # -- optional visual ---------------------------------------------------
    if visual:
        section("Visual sweep (watch the ring)")
        reply = client.selftest()
        c.check("SELFTEST completes", reply.startswith("OK SELFTEST"), reply)
        client.brightness(48)
        for rgb, name in [((255, 0, 0), "red"), ((0, 255, 0), "green"),
                          ((0, 0, 255), "blue")]:
            client.all(*rgb)
            client.show()
            print(f"      ring should be {name}")
            time.sleep(0.8)

    client.mode("off")
    client.clear()


def main():
    ap = argparse.ArgumentParser(description="NeoPixel firmware conformance test")
    ap.add_argument("--port", help="COM port of the Nano bridge (omit for --sim)")
    ap.add_argument("--sim", action="store_true",
                    help="run against the firmware simulator (default if no --port)")
    ap.add_argument("--pixels", type=int, default=vt.DEFAULT_PIXELS,
                    help="ring size for --sim")
    ap.add_argument("--visual", action="store_true",
                    help="also run visible sweeps (needs a ring attached)")
    ap.add_argument("--frames", type=int, default=100,
                    help="frames for the FRAME-rate benchmark")
    args = ap.parse_args()

    sim = args.sim or not args.port
    print("=" * 62)
    print("NeoPixel firmware test" + ("  [SIMULATED]" if sim else f"  [{args.port}]"))
    print("=" * 62)

    c = Checks()
    client = (NanoClient(SimNano(pixels=args.pixels), name="SIM")
              if sim else NanoClient.open(args.port, vt.ARDUINO_BAUD))
    try:
        run(client, c, visual=args.visual and not sim, bench_frames=args.frames)
    except VtError as e:
        c.check("test run completed", False, str(e))
    finally:
        client.close()

    return 0 if c.summary(simulated=sim) else 1


if __name__ == "__main__":
    sys.exit(main())
