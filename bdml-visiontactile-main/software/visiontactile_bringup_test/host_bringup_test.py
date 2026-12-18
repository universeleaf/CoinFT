#!/usr/bin/env python3
"""
visiontactile board bring-up — host-side test
==============================================

Proves the visiontactile integration shield brings up correctly from the host's
point of view: everything behind the USB2514B hub ENUMERATES, and each serial
path ROUND-TRIPS data.

Board topology (one USB-C cable out of the hub):

    CoinFT  --UART(1 Mbaud)--> [USB-UART bridge] --\
    Nano TX/RX --UART-------> [USB-UART bridge] ----> [USB2514B hub] --USB-C--> HOST
    Camera  --native USB------------------------/

So the host should see, on one cable:
    * 2x USB-serial COM ports  (one = Arduino bridge, one = CoinFT bridge)
    * 1x UVC camera            (the vision sensor)

What this script checks
-----------------------
  [1] ENUMERATION : lists every serial port + (optionally) camera devices, and
                    confirms at least the two expected COM ports are present.
  [2] ARDUINO     : positively identifies the Nano's COM port (ENQ -> "#ID..."
                    banner from arduino_nano_bringup.ino), then round-trips a
                    random payload and reports throughput.
  [3] COINFT PORT : verifies the second bridge round-trips. Two modes:
                      - loopback (default): put a TX<->RX jumper on the CoinFT
                        UART header; bytes come straight back.
                      - --coinft-live: a real CoinFT is attached; speak its
                        s/i/t/q protocol and count framed 0x02..0x03 packets.
  [4] CAMERA      : (optional, needs opencv-python) opens a video device and
                    grabs one frame to confirm the UVC path.

Usage
-----
  python host_bringup_test.py                 # full auto test, CoinFT in loopback
  python host_bringup_test.py --coinft-live   # real CoinFT attached
  python host_bringup_test.py --list          # just enumerate and exit
  python host_bringup_test.py --no-camera     # skip the camera probe

Requires: pyserial   (pip install pyserial)
Optional: opencv-python for the camera check   (pip install opencv-python)
"""

import argparse
import random
import string
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("ERROR: pyserial is required.  Install with:  pip install pyserial")

# ---------------------------------------------------------------------------
# Config — keep in sync with arduino_nano_bringup.ino
# ---------------------------------------------------------------------------
ARDUINO_BAUD = 115200          # matches BAUD in the .ino
COINFT_LOOPBACK_BAUD = 115200  # any rate works for a TX<->RX jumper loopback
COINFT_LIVE_BAUD = 1_000_000   # real CoinFT protocol rate
ENQ = b"\x05"                  # host -> Nano: "identify"
BANNER_SENTINEL = b"#ID"       # start of the Nano's identity line
FTDI_VID = 0x0403             # FTDI (FT234XD) — both bridges are FTDI parts
NANO_BOOT_WAIT_S = 2.0        # DTR on open resets the Nano; wait for bootloader

PASS = "[PASS]"
FAIL = "[FAIL]"
SKIP = "[SKIP]"


# ---------------------------------------------------------------------------
# Small reporting helper
# ---------------------------------------------------------------------------
class Report:
    def __init__(self):
        self.results = []  # (name, status, detail)

    def add(self, name, status, detail=""):
        self.results.append((name, status, detail))
        print(f"  {status} {name}" + (f" — {detail}" if detail else ""))

    def ok(self):
        return all(s != FAIL for _, s, _ in self.results)

    def summary(self):
        print("\n" + "=" * 60)
        print("BRING-UP SUMMARY")
        print("=" * 60)
        for name, status, detail in self.results:
            print(f"  {status} {name}" + (f" — {detail}" if detail else ""))
        print("-" * 60)
        verdict = "ALL CHECKS PASSED" if self.ok() else "ONE OR MORE CHECKS FAILED"
        print(f"  {verdict}")
        print("=" * 60)


# ---------------------------------------------------------------------------
# [1] Enumeration
# ---------------------------------------------------------------------------
def list_serial_ports():
    ports = list(serial.tools.list_ports.comports())
    print("\n--- Serial ports seen by the host ---")
    if not ports:
        print("  (none)")
    for p in ports:
        vid = f"{p.vid:04X}" if p.vid is not None else "----"
        pid = f"{p.pid:04X}" if p.pid is not None else "----"
        print(f"  {p.device:<8}  VID:PID={vid}:{pid}  "
              f"serial={p.serial_number or '?':<12}  {p.description}")
    return ports


def ftdi_candidates(ports):
    """Ports that look like one of the board's FTDI USB-UART bridges."""
    out = []
    for p in ports:
        desc = (p.description or "").lower()
        if p.vid == FTDI_VID or "ftdi" in desc or "usb serial" in desc:
            out.append(p)
    return out


# ---------------------------------------------------------------------------
# [2] Arduino identify + round-trip
# ---------------------------------------------------------------------------
def read_banner(ser, timeout_s=3.0):
    """Read lines until we see the '#ID ...' banner or time out."""
    deadline = time.time() + timeout_s
    buf = b""
    while time.time() < deadline:
        chunk = ser.read(64)
        if chunk:
            buf += chunk
            if BANNER_SENTINEL in buf:
                # return the line containing the sentinel
                idx = buf.find(BANNER_SENTINEL)
                line = buf[idx:].split(b"\n", 1)[0].strip()
                return line
    return None


def identify_arduino(candidates, report):
    """Probe each FTDI port with ENQ; the one that answers '#ID' is the Nano."""
    arduino = None
    others = []
    for p in candidates:
        try:
            ser = serial.Serial(p.device, ARDUINO_BAUD, timeout=0.3)
        except Exception as e:
            report.add(f"open {p.device}", FAIL, str(e))
            continue
        try:
            time.sleep(NANO_BOOT_WAIT_S)      # let the Nano finish resetting
            ser.reset_input_buffer()
            ser.write(ENQ)
            banner = read_banner(ser)
            if banner and BANNER_SENTINEL in banner:
                arduino = p.device
                report.add(f"identify Arduino @ {p.device}", PASS,
                           banner.decode(errors="replace"))
                ser.close()
                # everything else FTDI is a CoinFT-bridge candidate
                others = [q.device for q in candidates if q.device != p.device]
                return arduino, others
            else:
                others.append(p.device)
        finally:
            if ser.is_open:
                ser.close()
    return arduino, [p.device for p in candidates] if arduino is None else others


def round_trip(port, baud, n=4096, label="round-trip"):
    """Send n random bytes, expect them echoed back byte-for-byte."""
    payload = bytes(random.choices(
        [ord(c) for c in (string.ascii_letters + string.digits)], k=n))
    with serial.Serial(port, baud, timeout=2.0) as ser:
        time.sleep(NANO_BOOT_WAIT_S if baud == ARDUINO_BAUD else 0.2)
        ser.reset_input_buffer()
        t0 = time.time()
        ser.write(payload)
        got = b""
        while len(got) < n and (time.time() - t0) < 5.0:
            got += ser.read(n - len(got))
        dt = time.time() - t0
    if got == payload:
        rate = (n / dt) / 1024.0 if dt > 0 else float("inf")
        return True, f"{n} bytes echoed OK ({rate:.1f} KiB/s round-trip)"
    # find first mismatch for a useful message
    m = next((i for i in range(min(len(got), n)) if got[i] != payload[i]), len(got))
    return False, f"mismatch: sent {n} B, got {len(got)} B, first diff @ byte {m}"


# ---------------------------------------------------------------------------
# [3] CoinFT bridge — loopback or live protocol
# ---------------------------------------------------------------------------
def coinft_loopback(port, report):
    ok, detail = round_trip(port, COINFT_LOOPBACK_BAUD, n=2048, label="loopback")
    report.add(f"CoinFT bridge loopback @ {port}", PASS if ok else FAIL, detail)


def coinft_live(port, report, seconds=2.0):
    """Speak the real CoinFT protocol: 'q' -> packet size, 's' -> stream."""
    try:
        ser = serial.Serial(port, COINFT_LIVE_BAUD, timeout=0.2)
    except Exception as e:
        report.add(f"open CoinFT @ {port}", FAIL, str(e))
        return
    try:
        ser.write(b"i"); time.sleep(0.1); ser.reset_input_buffer()
        ser.write(b"q"); time.sleep(0.05)
        p_raw = ser.read(1)
        if not p_raw:
            report.add(f"CoinFT protocol @ {port}", FAIL, "no response to 'q'")
            return
        packet_size = p_raw[0] - 1
        report.add(f"CoinFT handshake @ {port}", PASS,
                   f"packet_size={packet_size} ({(packet_size - 1) // 2} channels)")

        ser.reset_input_buffer()
        ser.write(b"s")
        good, bad = 0, 0
        t0 = time.time()
        while time.time() - t0 < seconds:
            if ser.read(1) == b"\x02":                    # start byte
                data = ser.read(packet_size)
                if data and data[-1] == 0x03:             # end byte
                    good += 1
                else:
                    bad += 1
        ser.write(b"i")
        rate = good / seconds
        status = PASS if good > 0 and bad == 0 else (FAIL if good == 0 else PASS)
        report.add(f"CoinFT stream @ {port}", status,
                   f"{good} good / {bad} bad packets ({rate:.0f} Hz)")
    finally:
        if ser.is_open:
            ser.write(b"i")
            ser.close()


# ---------------------------------------------------------------------------
# [4] Camera (optional)
# ---------------------------------------------------------------------------
def camera_probe(report, max_index=4):
    try:
        import cv2
    except ImportError:
        report.add("camera (UVC)", SKIP, "opencv-python not installed")
        return
    found = False
    for idx in range(max_index):
        cap = cv2.VideoCapture(idx)
        if cap.isOpened():
            ok, frame = cap.read()
            cap.release()
            if ok and frame is not None:
                h, w = frame.shape[:2]
                report.add(f"camera (UVC) index {idx}", PASS, f"grabbed {w}x{h} frame")
                found = True
                break
        cap.release()
    if not found:
        report.add("camera (UVC)", FAIL, "no readable video device found")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="visiontactile board bring-up test")
    ap.add_argument("--list", action="store_true",
                    help="just enumerate ports/cameras and exit")
    ap.add_argument("--coinft-live", action="store_true",
                    help="a real CoinFT is attached; use its s/i/t/q protocol")
    ap.add_argument("--no-camera", action="store_true", help="skip the camera probe")
    ap.add_argument("--arduino-port", help="force the Arduino COM port")
    ap.add_argument("--coinft-port", help="force the CoinFT bridge COM port")
    args = ap.parse_args()

    print("=" * 60)
    print("visiontactile integration board — bring-up test")
    print("=" * 60)

    report = Report()

    # [1] Enumeration
    ports = list_serial_ports()
    if not args.no_camera or args.list:
        print("\n--- Camera probe ---")
        camera_probe(report)
    if args.list:
        return 0

    print("\n--- Checks ---")
    candidates = ftdi_candidates(ports)
    report.add("enumeration: >=2 USB-serial bridges",
               PASS if len(candidates) >= 2 else FAIL,
               f"found {len(candidates)} FTDI-like port(s)")

    # [2] Arduino
    arduino_port = args.arduino_port
    coinft_port = args.coinft_port
    if arduino_port is None:
        arduino_port, others = identify_arduino(candidates, report)
        if coinft_port is None and others:
            coinft_port = others[0]

    if arduino_port:
        ok, detail = round_trip(arduino_port, ARDUINO_BAUD, label="Arduino echo")
        report.add(f"Arduino round-trip @ {arduino_port}", PASS if ok else FAIL, detail)
    else:
        report.add("identify Arduino", FAIL,
                   "no port answered the '#ID' banner — is the Nano flashed?")

    # [3] CoinFT bridge
    if coinft_port:
        if args.coinft_live:
            coinft_live(coinft_port, report)
        else:
            coinft_loopback(coinft_port, report)
    else:
        report.add("CoinFT bridge", SKIP,
                   "second bridge not found (only one FTDI port?)")

    report.summary()
    return 0 if report.ok() else 1


if __name__ == "__main__":
    sys.exit(main())
