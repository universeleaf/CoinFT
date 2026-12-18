#!/usr/bin/env python3
"""
visiontactile board bring-up — host-side test
==============================================

Proves the visiontactile integration shield comes up correctly from the host's
point of view: everything behind the USB2514B hub ENUMERATES, every serial path
ROUND-TRIPS data, and the NeoPixel ring on D6 responds to commands.

Board topology (one USB-C cable out of the hub, traced from the B01 PCB):

    U2 USB2514B  DN1 -> TP1/TP2   (+TP11/TP12 5V/GND)  -> camera pads
                 DN2 -> U3 FT234XD -> J2-14/15         -> Nano D0/RX, D1/TX
                 DN3 -> U1 FT234XD -> TP9/TP10         -> CoinFT UART pads
                 DN4 -> TP19/TP20  (+TP18/TP21)        -> spare 4th port
    Nano D6 -> TP16 (+TP15/TP17 5V/GND)                -> NeoPixel ring DIN

So a healthy board shows the host, on one cable:
    * 2x USB-serial COM ports (both FTDI 0403:6015 — told apart by behaviour)
    * 1x UVC camera

What this script checks
-----------------------
  [1] ENUMERATION : every serial port, whether >=2 FTDI bridges are present,
                    and whether they share a USB hub (they must — same U2).
  [2] ARDUINO     : identifies the Nano's port (ENQ / 'ID?' -> '#ID' banner),
                    then round-trips a random payload and reports throughput.
  [3] NEOPIXEL    : firmware state, pixel-count and brightness commands, the
                    current-budget clamp, binary FRAME push and its frame rate,
                    plus an optional visual sweep (--visual).
  [4] COINFT PORT : the second bridge. Two modes:
                      - loopback (default): TX<->RX jumper across TP9/TP10;
                      - --coinft-live: real sensor, speaks the s/i/t/q protocol.
  [5] CAMERA      : (optional, needs opencv-python) opens a video device and
                    grabs one frame.

Usage
-----
  python host_bringup_test.py                 # full test, CoinFT in loopback
  python host_bringup_test.py --coinft-live   # real CoinFT attached
  python host_bringup_test.py --visual        # + run the ring's SELFTEST sweep
  python host_bringup_test.py --list          # just enumerate and exit
  python host_bringup_test.py --no-camera     # skip the camera probe
  python host_bringup_test.py --sim           # no hardware: run against the
                                              # firmware simulator (self-test
                                              # of this script; proves nothing
                                              # about a real board)

  python host_bringup_test.py --arduino-port COM6 --coinft-port COM7
                                              # force ports if ID goes wrong

Note: the shield does not wire DTR/RTS to the Nano's RESET, so opening the port
does NOT reset it and no bootloader wait is needed. If you are instead plugged
into the Nano's own USB connector, pass --boot-wait 2.0.

Requires: pyserial   |   Optional: opencv-python (camera check)
"""

import argparse
import sys
import time

import vt_serial as vt
from vt_serial import (ARDUINO_BAUD, COINFT_LIVE_BAUD, COINFT_LOOPBACK_BAUD,
                       NanoClient, SimCoinFT, SimNano, VtError)

PASS = "[PASS]"
FAIL = "[FAIL]"
WARN = "[WARN]"
SKIP = "[SKIP]"


class Report:
    def __init__(self):
        self.results = []

    def add(self, name, status, detail=""):
        self.results.append((name, status, detail))
        # ASCII separator: the Windows console is cp1252 and mangles em-dashes.
        print(f"  {status} {name}" + (f" - {detail}" if detail else ""))

    def ok(self):
        return all(s != FAIL for _, s, _ in self.results)

    def summary(self, simulated=False):
        print("\n" + "=" * 62)
        print("BRING-UP SUMMARY" + ("  (SIMULATED - no hardware involved)"
                                    if simulated else ""))
        print("=" * 62)
        for name, status, detail in self.results:
            print(f"  {status} {name}" + (f" - {detail}" if detail else ""))
        n_fail = sum(1 for _, s, _ in self.results if s == FAIL)
        n_warn = sum(1 for _, s, _ in self.results if s == WARN)
        print("-" * 62)
        verdict = ("ALL CHECKS PASSED" if self.ok()
                   else f"{n_fail} CHECK(S) FAILED")
        if n_warn:
            verdict += f", {n_warn} warning(s)"
        print(f"  {verdict}")
        print("=" * 62)


# ---------------------------------------------------------------------------
# [1] Enumeration
# ---------------------------------------------------------------------------
def enumerate_ports(report, sim=False):
    print("\n--- Serial ports seen by the host ---")
    if sim:
        print("  SIM-NANO   (simulated Nano bridge)")
        print("  SIM-COINFT (simulated CoinFT bridge)")
        report.add("enumeration", SKIP, "simulated")
        return []

    ports = vt.list_ports()
    if not ports:
        print("  (none)")
    for p in ports:
        print(vt.port_row(p))

    candidates = vt.ftdi_candidates(ports)
    report.add("enumeration: >=2 USB-serial bridges",
               PASS if len(candidates) >= 2 else FAIL,
               f"found {len(candidates)} FTDI-like port(s)")

    if len(candidates) >= 2:
        groups = vt.hub_groups(candidates)
        biggest = max(groups.values(), key=len)
        if len(biggest) >= 2:
            report.add("both bridges behind one hub", PASS,
                       f"{len(biggest)} ports share hub path "
                       f"{biggest[0].location or '?'}")
        else:
            report.add("both bridges behind one hub", WARN,
                       "bridges report different hub paths — two boards "
                       "plugged in, or a stray FTDI cable?")
    return candidates


# ---------------------------------------------------------------------------
# [2] Identify the Nano
# ---------------------------------------------------------------------------
def identify_arduino(candidates, report, boot_wait=0.0):
    """Probe each FTDI port; the one that answers '#ID' is the Nano.

    Returns (arduino_port, [other_ports]). Ports that fail to open are dropped
    from the candidate list rather than being reported as CoinFT candidates.
    """
    others = []
    for p in candidates:
        try:
            client = NanoClient.open(p.device, ARDUINO_BAUD)
        except Exception as e:
            report.add(f"open {p.device}", FAIL, str(e))
            continue
        try:
            if boot_wait:
                time.sleep(boot_wait)
            banner = client.identify()
            if banner:
                report.add(f"identify Arduino @ {p.device}", PASS, banner)
                others += [q.device for q in candidates
                           if q.device != p.device and q.device not in others]
                return p.device, others
            others.append(p.device)
        finally:
            client.close()
    return None, others


# ---------------------------------------------------------------------------
# [3] NeoPixel ring
# ---------------------------------------------------------------------------
def ring_checks(client, report, port_label, visual=False, bench_frames=60):
    """Exercise the ring command surface. Safe with no ring attached: every
    check verifies the firmware's reply, not photons — a WS2812 line is
    write-only, so 'the ring lit up' can only be confirmed by eye (--visual).
    """
    try:
        fields = client.banner_fields()
        n = fields.get("pixels", vt.DEFAULT_PIXELS)
        pin = fields.get("pin", vt.RING_PIN)
        if pin != vt.RING_PIN:
            report.add(f"ring data pin @ {port_label}", WARN,
                       f"firmware drives D{pin}, shield breaks out "
                       f"D{vt.RING_PIN} on TP16")
        else:
            report.add(f"ring data pin @ {port_label}", PASS,
                       f"D{pin} (TP16), {n} pixels configured")

        st = client.stat()
        report.add(f"ring STAT @ {port_label}", PASS,
                   f"n={st.get('n')} b={st.get('b')} budget={st.get('budget')}mA "
                   f"mode={st.get('mode')} uptime={st.get('up', 0) / 1000:.1f}s")

        # Round-trip a couple of settings.
        client.set_pixels(n)
        client.brightness(32)
        st = client.stat()
        if st.get("b") != 32:
            report.add(f"ring brightness set @ {port_label}", FAIL,
                       f"asked for 32, STAT says {st.get('b')}")
        else:
            report.add(f"ring brightness set @ {port_label}", PASS, "B 32 accepted")

        # The current budget is the safety net for a bus-powered ring: ask for
        # full white at full brightness under a 100 mA cap and confirm the
        # firmware scales itself down instead of browning out the hub.
        client.all(255, 255, 255)
        client.brightness(255)
        client.budget(100)
        reply = client.show()
        est = int(reply.split()[-1])
        if est <= 110:
            report.add(f"ring current clamp @ {port_label}", PASS,
                       f"full white capped to ~{est} mA under a 100 mA budget")
        else:
            report.add(f"ring current clamp @ {port_label}", FAIL,
                       f"estimate {est} mA exceeds the 100 mA budget")
        client.budget(400)
        client.brightness(32)
        client.clear()

        # Binary frame push + sustained frame rate.
        wheel = [((i * 37) % 256, (i * 73) % 256, (i * 151) % 256) for i in range(n)]
        client.frame(wheel)
        t0 = time.time()
        for k in range(bench_frames):
            client.frame([(v[0], v[1], (v[2] + k) % 256) for v in wheel])
        dt = time.time() - t0
        fps = bench_frames / dt if dt > 0 else float("inf")
        report.add(f"ring FRAME push @ {port_label}", PASS,
                   f"{bench_frames} frames of {n} px in {dt:.2f}s ({fps:.0f} fps)")

        # A corrupted frame must be rejected, not half-displayed.
        client.drain()
        client.ser.write(f"FRAME {n}\n".encode())
        client.ser.write(bytes([1] * (n * 3)) + b"\xff")   # xor is 1 or 0, not 0xFF
        bad = client._readline(timeout=2.0).decode(errors="replace")
        report.add(f"ring FRAME checksum rejected @ {port_label}",
                   PASS if bad.startswith("ERR") else FAIL, bad or "(no reply)")

        # Animation modes.
        for mode in ("rainbow", "chase", "comet", "breathe"):
            client.mode(mode, 40, (0, 0, 255))
        st = client.stat()
        report.add(f"ring modes @ {port_label}", PASS,
                   f"off/solid/rainbow/chase/comet/blink/breathe; now {st.get('mode')}")

        bad = client.cmd("M nonsense")
        report.add(f"ring rejects bad mode @ {port_label}",
                   PASS if bad.startswith("ERR") else FAIL, bad)

        if visual:
            print("      (watch the ring: red/green/blue/white sweep)")
            reply = client.selftest()
            report.add(f"ring SELFTEST @ {port_label}", PASS, reply)
            report.add("ring visual confirmation", WARN,
                       "confirm by eye — a WS2812 line gives no feedback")

        client.mode("off")
        client.clear()

    except VtError as e:
        report.add(f"ring checks @ {port_label}", FAIL, str(e))


# ---------------------------------------------------------------------------
# [4] CoinFT bridge
# ---------------------------------------------------------------------------
def coinft_loopback(transport, report, label, n=2048):
    """TX<->RX jumper on TP9/TP10: bytes must come straight back."""
    import random
    payload = bytes(random.getrandbits(7) | 0x20 for _ in range(n))
    t0 = time.time()
    transport.reset_input_buffer()
    transport.write(payload)
    got = b""
    while len(got) < n and (time.time() - t0) < 5.0:
        chunk = transport.read(n - len(got))
        if chunk:
            got += chunk
    dt = time.time() - t0
    if got == payload:
        rate = (n / dt) / 1024.0 if dt > 0 else float("inf")
        report.add(f"CoinFT bridge loopback @ {label}", PASS,
                   f"{n} bytes echoed OK ({rate:.1f} KiB/s)")
    else:
        first = next((i for i in range(min(len(got), n)) if got[i] != payload[i]),
                     len(got))
        report.add(f"CoinFT bridge loopback @ {label}", FAIL,
                   f"sent {n} B, got {len(got)} B, first diff @ byte {first}")


def coinft_live(transport, report, label, seconds=2.0):
    """Speak the real CoinFT protocol: 'q' -> packet size, 's' -> stream."""
    try:
        transport.write(b"i"); time.sleep(0.1); transport.reset_input_buffer()
        transport.write(b"q"); time.sleep(0.05)
        p_raw = transport.read(1)
        if not p_raw:
            report.add(f"CoinFT protocol @ {label}", FAIL, "no response to 'q'")
            return
        packet_size = p_raw[0] - 1
        channels = (packet_size - 1) // 2
        report.add(f"CoinFT handshake @ {label}", PASS,
                   f"packet_size={packet_size} ({channels} channels)")

        transport.reset_input_buffer()
        transport.write(b"s")
        good = bad = 0
        t0 = time.time()
        while time.time() - t0 < seconds:
            if transport.read(1) == b"\x02":
                data = transport.read(packet_size)
                if data and len(data) == packet_size and data[-1] == 0x03:
                    good += 1
                else:
                    bad += 1
        transport.write(b"i")
        rate = good / seconds
        if good == 0:
            status = FAIL
        elif bad:
            status = WARN
        else:
            status = PASS
        report.add(f"CoinFT stream @ {label}", status,
                   f"{good} good / {bad} bad packets ({rate:.0f} Hz)")
    finally:
        try:
            transport.write(b"i")
        except Exception:
            pass


# ---------------------------------------------------------------------------
# [5] Camera
# ---------------------------------------------------------------------------
def camera_probe(report, max_index=4, sim=False):
    if sim:
        report.add("camera (UVC)", SKIP, "simulated run")
        return
    try:
        import cv2
    except ImportError:
        report.add("camera (UVC)", SKIP, "opencv-python not installed")
        return
    for idx in range(max_index):
        cap = cv2.VideoCapture(idx)
        if cap.isOpened():
            ok, frame = cap.read()
            w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            fps = cap.get(cv2.CAP_PROP_FPS)
            cap.release()
            if ok and frame is not None:
                report.add(f"camera (UVC) index {idx}", PASS,
                           f"grabbed {frame.shape[1]}x{frame.shape[0]} frame "
                           f"(reports {w}x{h} @ {fps:.0f} fps)")
                return
        cap.release()
    report.add("camera (UVC)", FAIL, "no readable video device found")


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="visiontactile board bring-up test")
    ap.add_argument("--list", action="store_true",
                    help="just enumerate ports/cameras and exit")
    ap.add_argument("--coinft-live", action="store_true",
                    help="a real CoinFT is attached; use its s/i/t/q protocol")
    ap.add_argument("--no-camera", action="store_true", help="skip the camera probe")
    ap.add_argument("--no-ring", action="store_true", help="skip the NeoPixel checks")
    ap.add_argument("--visual", action="store_true",
                    help="also run the ring's blocking SELFTEST sweep")
    ap.add_argument("--sim", action="store_true",
                    help="run against the firmware simulator (no hardware)")
    ap.add_argument("--boot-wait", type=float, default=0.0,
                    help="seconds to wait after opening the port; only needed "
                         "when connected via the Nano's OWN USB, which resets "
                         "it (the shield has no reset line)")
    ap.add_argument("--pixels", type=int, default=vt.DEFAULT_PIXELS,
                    help="ring size for --sim (real firmware reports its own)")
    ap.add_argument("--arduino-port", help="force the Arduino COM port")
    ap.add_argument("--coinft-port", help="force the CoinFT bridge COM port")
    args = ap.parse_args()

    print("=" * 62)
    print("visiontactile integration board - bring-up test"
          + ("  [SIMULATED]" if args.sim else ""))
    print("=" * 62)

    report = Report()
    candidates = enumerate_ports(report, sim=args.sim)

    if not args.no_camera or args.list:
        print("\n--- Camera probe ---")
        camera_probe(report, sim=args.sim)
    if args.list:
        return 0

    print("\n--- Checks ---")

    # --- Arduino path ----------------------------------------------------
    if args.sim:
        client = NanoClient(SimNano(pixels=args.pixels), name="SIM-NANO")
        banner = client.identify()
        report.add("identify Arduino @ SIM-NANO", PASS if banner else FAIL,
                   banner or "simulator did not answer")
        arduino_port, coinft_port = "SIM-NANO", "SIM-COINFT"
    else:
        arduino_port = args.arduino_port
        coinft_port = args.coinft_port
        others = []
        if arduino_port is None:
            arduino_port, others = identify_arduino(candidates, report,
                                                    args.boot_wait)
        if coinft_port is None:
            if others:
                coinft_port = others[0]
            else:
                coinft_port = next((p.device for p in candidates
                                    if p.device != arduino_port), None)
        client = None
        if arduino_port:
            try:
                client = NanoClient.open(arduino_port, ARDUINO_BAUD)
                if args.boot_wait:
                    time.sleep(args.boot_wait)
                client.identify()
            except Exception as e:
                report.add(f"open {arduino_port}", FAIL, str(e))
                client = None
        else:
            report.add("identify Arduino", FAIL,
                       "no port answered '#ID' - is the Nano flashed with "
                       "arduino_nano_bringup.ino at 115200?")

    if client:
        ok, detail, _ = client.echo(2048)
        report.add(f"Arduino round-trip @ {arduino_port}",
                   PASS if ok else FAIL,
                   detail + (" (simulated, timing meaningless)" if args.sim else ""))

        if not args.no_ring:
            ring_checks(client, report, arduino_port, visual=args.visual)
        client.close()

    # --- CoinFT path -----------------------------------------------------
    if args.sim:
        transport = SimCoinFT(mode="live" if args.coinft_live else "loopback")
        if args.coinft_live:
            coinft_live(transport, report, "SIM-COINFT", seconds=0.3)
        else:
            coinft_loopback(transport, report, "SIM-COINFT")
    elif coinft_port:
        baud = COINFT_LIVE_BAUD if args.coinft_live else COINFT_LOOPBACK_BAUD
        try:
            import serial
            with serial.Serial(coinft_port, baud, timeout=0.2) as ser:
                if args.coinft_live:
                    coinft_live(ser, report, coinft_port)
                else:
                    coinft_loopback(ser, report, coinft_port)
        except Exception as e:
            report.add(f"CoinFT bridge @ {coinft_port}", FAIL, str(e))
    else:
        report.add("CoinFT bridge", SKIP,
                   "second bridge not found (only one FTDI port enumerated?)")

    report.summary(simulated=args.sim)
    return 0 if report.ok() else 1


if __name__ == "__main__":
    sys.exit(main())
