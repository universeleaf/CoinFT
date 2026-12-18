#!/usr/bin/env python3
"""
visiontactile.py - simple host-side control for the visiontactile board.

Three things, one script:

  1. NeoPixel ring  - via the Nano running software-simple.ino (115200 text
                      commands over the board's USB-UART bridge).
  2. CoinFT sensor  - direct UART at 1 Mbaud through the other bridge, raw
                      12-channel capacitance counts.
  3. Camera         - the UVC device on the hub's first downstream port.

Everything arrives on one USB-C cable via the board's USB2514B hub. Both
USB-UART bridges are FT234XD (0403:6015) and are indistinguishable by VID/PID,
so this script identifies them by behaviour: the Nano answers 'ID?' with an
'#ID' banner, the CoinFT answers 'q' with its packet size.

Usage
-----
  python visiontactile.py list                     # what's connected
  python visiontactile.py ring --color 255,0,0     # whole ring red
  python visiontactile.py ring --pixel 3,0,255,0   # pixel 3 green
  python visiontactile.py ring --brightness 32
  python visiontactile.py ring --off
  python visiontactile.py coinft --seconds 5       # stream raw counts
  python visiontactile.py coinft --tare --seconds 5
  python visiontactile.py camera                   # live preview, q to quit
  python visiontactile.py demo                     # all three at once

Ports are auto-detected; override with --ring-port COM6 / --coinft-port COM7.

Requires: pyserial, numpy      (pip install pyserial numpy)
Optional: opencv-python        (camera + demo preview)
"""

import argparse
import collections
import sys
import threading
import time

import numpy as np
import serial
import serial.tools.list_ports

RING_BAUD = 115200
COINFT_BAUD = 1_000_000        # CoinFT PSoC native rate
COINFT_CHANNELS = 12
FTDI_VID = 0x0403
START_BYTE = 0x02
END_BYTE = 0x03


# ---------------------------------------------------------------------------
# NeoPixel ring - talks to software-simple.ino
# ---------------------------------------------------------------------------
class Ring:
    """One command per call, each waits for the firmware's 'OK'.

    The firmware calls show() inside every command, which masks interrupts for
    ~30 us per LED; bytes arriving in that window are lost. Waiting for the
    reply before sending the next command makes that impossible.
    """

    def __init__(self, port, timeout=0.5):
        self.port = port
        self.ser = serial.Serial(port, RING_BAUD, timeout=timeout)
        self.pixels = 16
        # A wrong-baud probe (e.g. the CoinFT 'q' query hitting this port) can
        # leave garbage in the firmware's line buffer with no newline, which
        # would corrupt our first command. A bare '\n' flushes it: the firmware
        # discards the partial line (blank lines get no reply), and we drain
        # whatever ERR that produced before talking.
        self.ser.write(b"\n")
        time.sleep(0.05)
        self.ser.reset_input_buffer()
        banner = self._cmd("ID?", expect="#ID")
        for tok in banner.split():
            if tok.startswith("N") and tok[1:].isdigit():
                self.pixels = int(tok[1:])

    def _cmd(self, text, expect="OK"):
        self.ser.reset_input_buffer()
        self.ser.write((text + "\n").encode())
        reply = self.ser.readline().decode(errors="replace").strip()
        if not reply:
            raise RuntimeError(f"{self.port}: no reply to {text!r}")
        if not reply.startswith(expect):
            raise RuntimeError(f"{self.port}: {text!r} -> {reply}")
        return reply

    def all(self, r, g, b):        return self._cmd(f"A {r} {g} {b}")
    def pixel(self, i, r, g, b):   return self._cmd(f"P {i} {r} {g} {b}")
    def brightness(self, v):       return self._cmd(f"B {v}")
    def clear(self):               return self._cmd("CLR")

    def close(self):
        if self.ser.is_open:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        try:
            self.clear()
        except Exception:
            pass
        self.close()


# ---------------------------------------------------------------------------
# CoinFT - direct UART, same protocol as coin-ft-main/calibration/
# ---------------------------------------------------------------------------
class CoinFT:
    """Raw 12-channel capacitance counts (NOT forces).

    Protocol: 'i' idle, 's' stream, 't' tare (on-sensor), 'q' query packet size.
    A stream frame is 0x02 + 12x uint16 LE + 0x03.
    """

    def __init__(self, port, timeout=0.1):
        self.port = port
        self.ser = serial.Serial(port, COINFT_BAUD, timeout=timeout)
        self.ser.write(b"i")
        time.sleep(0.1)
        self.ser.reset_input_buffer()
        self.ser.write(b"q")
        time.sleep(0.05)
        raw = self.ser.read(1)
        if not raw:
            raise RuntimeError(
                f"{port}: no response to 'q' - check the CoinFT is powered "
                "from TP13/TP14, its data wires are on TP9/TP10, and that "
                "TX/RX aren't swapped")
        self.packet_size = raw[0] - 1                  # 25: 24 data + end byte
        self.channels = (self.packet_size - 1) // 2    # 12
        self.offset = np.zeros(self.channels)
        self._buf = bytearray()
        self._frames = collections.deque()

    def start(self):
        self._buf.clear()
        self._frames.clear()
        self.ser.reset_input_buffer()
        self.ser.write(b"s")

    def stop(self):
        try:
            self.ser.write(b"i")
        except Exception:
            pass

    def _pump(self):
        """Drain the OS buffer and parse every complete frame out of it.

        With a 1 ms bridge latency timer the stream arrives as 1-2 byte
        dribbles; reading it a byte at a time costs thousands of thread
        wakeups a second, which shows up as GIL pressure against whatever
        else the process is doing (the camera loop). One drain per call
        keeps wakeups at roughly the frame rate.
        """
        n = self.ser.in_waiting
        data = self.ser.read(n if n else 1)      # blocks only when empty
        if data:
            self._buf.extend(data)
        buf, i, size = self._buf, 0, 1 + self.packet_size
        while len(buf) - i >= size:
            if buf[i] != START_BYTE or buf[i + size - 1] != END_BYTE:
                i += 1                           # lost sync: scan forward
                continue
            counts = np.frombuffer(bytes(buf[i + 1:i + size - 1]),
                                   dtype="<u2").astype(float)
            self._frames.append(counts)
            i += size
        del buf[:i]

    def read(self):
        """Next frame as a float array, or None if none arrived in time."""
        if not self._frames:
            self._pump()
        if self._frames:
            return self._frames.popleft() - self.offset
        return None

    def tare(self, samples=200, timeout=5.0):
        """Average N frames into a zero offset. Assumes nothing is touching it."""
        self.offset = np.zeros(self.channels)
        acc, deadline = [], time.time() + timeout
        while len(acc) < samples and time.time() < deadline:
            frame = self.read()
            if frame is not None:
                acc.append(frame)
        if not acc:
            raise RuntimeError(f"{self.port}: no frames to tare from")
        self.offset = np.mean(acc, axis=0)
        return len(acc)

    def close(self):
        self.stop()
        if self.ser.is_open:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class CoinFTReader(threading.Thread):
    """Drains the sensor in the background, keeping only the newest frame.

    The CoinFT streams at up to 360 Hz. A 30 fps display loop reading it
    inline would let the OS buffer back up and fall further behind every frame,
    so the reader runs flat out and the display just samples `latest`.
    """

    def __init__(self, sensor):
        super().__init__(daemon=True)
        self.sensor = sensor
        self.latest = None
        self.frames = 0
        self._stop = threading.Event()

    def run(self):
        while not self._stop.is_set():
            frame = self.sensor.read()
            if frame is not None:
                self.latest = frame
                self.frames += 1

    def stop(self):
        self._stop.set()
        self.join(timeout=1.0)


class RingWriter(threading.Thread):
    """Applies arc redraws off the main loop.

    Each pixel is a full command round trip (tens of ms through the bridge's
    USB latency timer), so a whole-ring redraw inline stalls camera grabs and
    lets the frame queue back up - that reads as video lag. The main loop just
    posts the newest wanted state; this thread draws the latest one and skips
    anything that got superseded while it was drawing.
    """

    def __init__(self, ring, glow=0):
        super().__init__(daemon=True)
        self.ring = ring
        self.glow = glow          # idle pixels stay dim white: on a camera-in-
        self._want = None         # housing build the ring is the illumination,
        self._wake = threading.Event()   # and a dark scene makes auto-exposure
        self._done = threading.Event()   # crawl (~10 fps at 1/10 s shutter)

    def set_arc(self, lit, level):
        self._want = (lit, level)
        self._wake.set()

    def run(self):
        drawn = None
        while not self._done.is_set():
            if not self._wake.wait(timeout=0.1):
                continue
            self._wake.clear()
            want = self._want
            if want is None or want[0] == drawn:
                continue
            lit, level = want
            r, b = int(255 * level), int(255 * (1 - level))
            try:
                g = self.glow
                for i in range(self.ring.pixels):
                    if i < lit:
                        self.ring.pixel(i, r, 0, b)
                    else:
                        self.ring.pixel(i, g, g, g)
                drawn = lit
            except Exception:
                pass                    # a ring hiccup shouldn't kill the demo

    def stop(self):
        self._done.set()
        self._wake.set()
        self.join(timeout=2.0)


# ---------------------------------------------------------------------------
# Camera
# ---------------------------------------------------------------------------
def _import_cv2():
    try:
        import cv2
    except ImportError:
        sys.exit("This needs OpenCV.  Install it with:  pip install opencv-python")
    return cv2


class Camera:
    """Opens with the default backend, falls back to DirectShow.

    On Windows the default is MSMF, and some UVC cameras enumerate under it
    but fail their first ReadSample with 0x80070006 (invalid handle) - and
    isOpened() still returns True right up until that first read. So a
    backend only counts as working after a real test grab succeeds.
    """

    def __init__(self, index=0, exposure=None, size=None):
        self.cv2 = _import_cv2()
        self.index = index
        self.exposure = exposure
        self.size = size
        self.cap = self._open(index)

    def _open(self, index):
        cv2 = self.cv2
        for backend in (cv2.CAP_ANY, cv2.CAP_DSHOW):
            cap = cv2.VideoCapture(index, backend)
            if not cap.isOpened():
                cap.release()
                continue
            # Uncompressed 1080p30 does not fit in USB 2.0 bandwidth, so a
            # raw-format negotiation silently lands at single-digit fps: ask
            # for MJPG. Keep the driver-side queue at one frame so a slow
            # display loop shows the newest frame, not a growing backlog.
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if self.size:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
            if self.exposure is not None:
                # Manual exposure: auto-exposure in a dim scene stretches the
                # shutter past the frame period, capping fps at 1/shutter and
                # blurring motion. DirectShow takes log2 seconds: -6 = 1/64 s.
                cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0)
                cap.set(cv2.CAP_PROP_EXPOSURE, self.exposure)
            for _ in range(5):                 # give the stream time to start
                ok, _ = cap.read()
                if ok:
                    return cap
                time.sleep(0.1)
            cap.release()
        raise RuntimeError(
            f"video device {index} opens but delivers no frames (tried "
            "default and DirectShow backends). Check Windows Settings -> "
            "Privacy & security -> Camera -> 'Let desktop apps access your "
            "camera', and try the Windows Camera app to test the device.")

    @property
    def info(self):
        w = int(self.cap.get(self.cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(self.cv2.CAP_PROP_FRAME_HEIGHT))
        fps = self.cap.get(self.cv2.CAP_PROP_FPS)
        return f"{w}x{h} @ {fps:.0f} fps"

    def read(self):
        ok, frame = self.cap.read()
        return frame if ok else None

    def close(self):
        self.cap.release()
        try:
            self.cv2.destroyAllWindows()
        except Exception:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class CameraReader(threading.Thread):
    """Grabs frames flat out, keeping only the newest.

    cap.read() blocks until the next frame boundary: calling it inline puts a
    hard 33 ms wait in the display loop, and arriving a few ms late means
    waiting for the frame after - which is exactly how a 30 fps camera turns
    into 15. Grabbing here lets the display loop run at its own pace.
    """

    def __init__(self, cam):
        super().__init__(daemon=True)
        self.cam = cam
        self.latest = None
        self.frames = 0
        self._stop = threading.Event()

    def run(self):
        while not self._stop.is_set():
            frame = self.cam.read()
            if frame is None:
                break                    # device gone; the demo loop notices
            self.latest = frame
            self.frames += 1

    def stop(self):
        self._stop.set()
        self.join(timeout=2.0)


# ---------------------------------------------------------------------------
# Port discovery
# ---------------------------------------------------------------------------
def candidate_ports():
    out = []
    for p in serial.tools.list_ports.comports():
        desc = (p.description or "").lower()
        if p.vid == FTDI_VID or "ftdi" in desc or "usb serial" in desc:
            out.append(p)
    return out


def probe_ring(device):
    """True if this port answers the firmware's identify handshake."""
    try:
        with serial.Serial(device, RING_BAUD, timeout=0.4) as ser:
            ser.write(b"\n")            # flush any half-line a previous
            time.sleep(0.05)            # wrong-baud probe left behind
            ser.reset_input_buffer()
            ser.write(b"ID?\n")
            deadline = time.time() + 1.0
            while time.time() < deadline:
                line = ser.readline()
                if line.startswith(b"#ID"):
                    return True
                if not line:
                    break
    except Exception:
        pass
    return False


def probe_coinft(device):
    """Packet size if this port answers the CoinFT's 'q' query, else None."""
    try:
        with serial.Serial(device, COINFT_BAUD, timeout=0.2) as ser:
            ser.write(b"i")
            time.sleep(0.1)
            ser.reset_input_buffer()
            ser.write(b"q")
            time.sleep(0.05)
            raw = ser.read(1)
            ser.write(b"i")
            if raw and 8 <= raw[0] <= 64:
                return raw[0] - 1
    except Exception:
        pass
    return None


def find_ports(ring_port=None, coinft_port=None, verbose=False):
    """Identify which FTDI port is which. Explicit arguments win."""
    if ring_port and coinft_port:
        return ring_port, coinft_port
    for p in candidate_ports():
        if p.device in (ring_port, coinft_port):
            continue
        if ring_port is None and probe_ring(p.device):
            ring_port = p.device
            if verbose:
                print(f"  {p.device}: Nano / NeoPixel ring")
            continue
        if coinft_port is None and probe_coinft(p.device) is not None:
            coinft_port = p.device
            if verbose:
                print(f"  {p.device}: CoinFT sensor")
    return ring_port, coinft_port


def open_ring(args):
    port = args.ring_port or find_ports(coinft_port=args.coinft_port)[0]
    if not port:
        sys.exit("No NeoPixel/Nano port found. Is the Nano flashed with "
                 "software-simple.ino and the board plugged in? "
                 "(You can force it with --ring-port COM6.)")
    return Ring(port)


def open_coinft(args):
    port = args.coinft_port or find_ports(ring_port=args.ring_port)[1]
    if not port:
        sys.exit("No CoinFT port found. Is the sensor wired to TP9/TP10 and "
                 "powered? (You can force it with --coinft-port COM7.)")
    return CoinFT(port)


# ---------------------------------------------------------------------------
# Subcommands
# ---------------------------------------------------------------------------
def cmd_list(args):
    print("Serial ports:")
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("  (none)")
    for p in ports:
        vid = f"{p.vid:04X}" if p.vid is not None else "----"
        pid = f"{p.pid:04X}" if p.pid is not None else "----"
        print(f"  {p.device:<8} VID:PID={vid}:{pid}  {p.description}")

    if ports:
        print("\nIdentifying (both bridges look identical, so we ask them):")
        ring_port, coinft_port = find_ports(verbose=True)
        if not ring_port and not coinft_port:
            print("  (nothing answered - wrong board, or the Nano isn't flashed)")

    print("\nCameras:")
    try:
        import cv2
    except ImportError:
        print("  (install opencv-python to probe video devices)")
        return 0
    found = False
    for idx in range(args.max_camera_index):
        cap = cv2.VideoCapture(idx)
        if cap.isOpened():
            w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            print(f"  index {idx}: {w}x{h}")
            found = True
        cap.release()
    if not found:
        print("  (none)")
    return 0


def cmd_ring(args):
    # Not a `with` block on purpose: whatever we set should still be lit after
    # the script exits. Use --off to blank it.
    ring = open_ring(args)
    try:
        print(f"Ring on {ring.port}, {ring.pixels} pixels")
        if args.brightness is not None:
            ring.brightness(args.brightness)
            print(f"  brightness {args.brightness}")
        if args.off:
            ring.clear()
            print("  cleared")
        if args.color:
            r, g, b = _ints(args.color, 3, "--color")
            ring.all(r, g, b)
            print(f"  all pixels -> ({r}, {g}, {b})")
        if args.pixel:
            i, r, g, b = _ints(args.pixel, 4, "--pixel")
            ring.pixel(i, r, g, b)
            print(f"  pixel {i} -> ({r}, {g}, {b})")
        if not any((args.brightness is not None, args.off, args.color, args.pixel)):
            print("  nothing to do - try --color 255,0,0 (see --help)")
    finally:
        ring.close()
    return 0


def _parse_res(text):
    if not text:
        return None
    try:
        w, h = text.lower().split("x")
        return int(w), int(h)
    except ValueError:
        sys.exit(f"--res: expected WxH like 1280x720, got {text!r}")


def _ints(text, count, flag):
    try:
        vals = [int(v) for v in text.replace(",", " ").split()]
    except ValueError:
        sys.exit(f"{flag}: expected {count} numbers, got {text!r}")
    if len(vals) != count:
        sys.exit(f"{flag}: expected {count} numbers, got {len(vals)}")
    return vals


def cmd_coinft(args):
    with open_coinft(args) as sensor:
        print(f"CoinFT on {sensor.port}: {sensor.channels} channels, "
              f"packet_size={sensor.packet_size}")
        sensor.start()
        if args.tare:
            n = sensor.tare(args.tare_samples)
            print(f"Tared on {n} samples - readings are now relative to rest.")
        print(f"Streaming for {args.seconds:.0f}s (Ctrl+C to stop)...")

        t0 = time.time()
        count = bad = 0
        last_print = 0.0
        try:
            while time.time() - t0 < args.seconds:
                frame = sensor.read()
                if frame is None:
                    bad += 1
                    continue
                count += 1
                # The sensor runs up to 360 Hz; printing every frame is just a
                # blur, so throttle the display and report the true rate below.
                now = time.time()
                if now - last_print >= 1.0 / args.print_hz:
                    last_print = now
                    print("  " + " ".join(f"{v:7.0f}" for v in frame))
        except KeyboardInterrupt:
            print("\ninterrupted")
        dt = time.time() - t0
        print(f"\n{count} frames in {dt:.1f}s ({count / dt:.0f} Hz), "
              f"{bad} dropped/partial")
    return 0


def cmd_camera(args):
    cv2 = _import_cv2()
    with Camera(args.index, exposure=args.exposure,
                size=_parse_res(args.res)) as cam:
        print(f"Camera {args.index}: {cam.info} - press q to quit")
        title = f"visiontactile camera {args.index}"
        frames, t0 = 0, time.time()
        while True:
            frame = cam.read()
            if frame is None:
                print("Frame grab failed - device unplugged?")
                break
            frames += 1
            dt = time.time() - t0
            if dt >= 1.0:
                cv2.setWindowTitle(title, f"{title}  {frames / dt:.0f} fps")
                frames, t0 = 0, time.time()
            cv2.imshow(title, frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    return 0


def cmd_demo(args):
    """All three at once: press the sensor, the ring responds, camera runs."""
    ring_port, coinft_port = find_ports(args.ring_port, args.coinft_port)

    ring = writer = sensor = reader = cam = camgrab = None
    cv2 = None
    try:
        if ring_port:
            ring = Ring(ring_port)
            ring.brightness(args.brightness)
            writer = RingWriter(ring, glow=args.glow)
            writer.start()
            writer.set_arc(0, 0.0)      # light the idle glow before the camera
            time.sleep(0.5)             # opens, so auto-exposure settles lit
            print(f"Ring on {ring.port}, {ring.pixels} pixels")
        else:
            print("No ring found - continuing without it.")

        if coinft_port:
            sensor = CoinFT(coinft_port)
            sensor.start()
            print(f"CoinFT on {sensor.port} - taring, keep hands off...")
            sensor.tare(args.tare_samples)
            reader = CoinFTReader(sensor)
            reader.start()
            print("  tared.")
        else:
            print("No CoinFT found - continuing without it.")

        if not args.no_camera:
            try:
                cam = Camera(args.index, exposure=args.exposure,
                             size=_parse_res(args.res))
                cv2 = _import_cv2()
                camgrab = CameraReader(cam)
                camgrab.start()
                print(f"Camera {args.index}: {cam.info}")
            except (RuntimeError, SystemExit) as e:
                print(f"No camera ({e}) - continuing without it.")
                cam = None

        if not any((ring, sensor, cam)):
            sys.exit("Nothing to demo - no ring, no sensor, no camera.")

        print(f"\nPress the sensor. q (or Ctrl+C) to quit.  "
              f"full-scale = {args.scale:.0f} counts\n")

        title = "visiontactile demo"
        t0 = time.time()
        fps_t0, fps_n = time.time(), 0
        shown = 0
        while True:
            level = 0.0
            if reader is not None and reader.latest is not None:
                # One number for "how hard is it being pressed": mean absolute
                # deviation from the tared rest state across all 12 channels.
                level = float(np.mean(np.abs(reader.latest))) / args.scale
                level = min(max(level, 0.0), 1.0)

            # Ring: blue (rest) -> red (pressed), lighting a proportional arc.
            # Drawn by RingWriter so the serial round trips never stall the
            # camera loop; posting the wanted state is effectively free.
            if writer is not None:
                writer.set_arc(int(round(level * ring.pixels)), level)

            if cam is not None:
                if not camgrab.is_alive():
                    print("Frame grab failed - device unplugged?")
                    break
                if camgrab.latest is None:
                    time.sleep(0.02)             # still warming up
                    continue
                if camgrab.frames == shown:
                    # No new frame yet: keep the UI alive without burning CPU
                    # repainting a 1080p image the camera hasn't replaced.
                    if cv2.waitKey(5) & 0xFF == ord("q"):
                        break
                    continue
                shown = camgrab.frames
                # Overlay on a copy: `latest` stays live in the grab thread,
                # and repainting the same array smears the text.
                frame = camgrab.latest.copy()
                now = time.time()
                if now - fps_t0 >= 1.0:
                    fps = (camgrab.frames - fps_n) / (now - fps_t0)
                    cv2.setWindowTitle(title, f"{title}  camera {fps:.0f} fps")
                    fps_t0, fps_n = now, camgrab.frames
                bar = int(level * (frame.shape[1] - 20))
                cv2.rectangle(frame, (10, 10), (10 + bar, 30),
                              (int(255 * (1 - level)), 0, int(255 * level)), -1)
                cv2.putText(frame, f"level {level:.2f}", (10, 55),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                cv2.imshow(title, frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            else:
                # No camera: pace the loop and print instead of drawing.
                time.sleep(0.05)
                if time.time() - t0 > 0.2:
                    t0 = time.time()
                    bar = "#" * int(level * 40)
                    print(f"\r  level {level:4.2f} |{bar:<40}|", end="", flush=True)

    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        print()
        if reader is not None:
            reader.stop()
            print(f"CoinFT delivered {reader.frames} frames")
        if sensor is not None:
            sensor.close()
        if camgrab is not None:
            camgrab.stop()
        if writer is not None:
            writer.stop()
        if ring is not None:
            try:
                ring.clear()
            except Exception:
                pass
            ring.close()
        if cam is not None:
            cam.close()
    return 0


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(
        description="simple control for the visiontactile board "
                    "(NeoPixel ring, CoinFT sensor, camera)")
    ap.add_argument("--ring-port", help="COM port of the Nano (skip auto-detect)")
    ap.add_argument("--coinft-port", help="COM port of the CoinFT (skip auto-detect)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    def add_port_flags(p):
        # Same flags again on the subparser, so they work in either position
        # (people naturally type them after the subcommand). SUPPRESS keeps an
        # absent subcommand flag from clobbering one given before it.
        p.add_argument("--ring-port", default=argparse.SUPPRESS,
                       help="COM port of the Nano (skip auto-detect)")
        p.add_argument("--coinft-port", default=argparse.SUPPRESS,
                       help="COM port of the CoinFT (skip auto-detect)")

    p = sub.add_parser("list", help="show serial ports and cameras")
    p.add_argument("--max-camera-index", type=int, default=4)
    p.set_defaults(func=cmd_list)

    p = sub.add_parser("ring", help="control the NeoPixel ring")
    add_port_flags(p)
    p.add_argument("--color", metavar="R,G,B", help="set every pixel")
    p.add_argument("--pixel", metavar="I,R,G,B", help="set one pixel")
    p.add_argument("--brightness", type=int, metavar="0-255",
                   help="firmware clamps this to MAX_BRIGHTNESS (bus power)")
    p.add_argument("--off", action="store_true", help="blank the ring")
    p.set_defaults(func=cmd_ring)

    p = sub.add_parser("coinft", help="stream raw sensor counts")
    add_port_flags(p)
    p.add_argument("--seconds", type=float, default=5.0)
    p.add_argument("--tare", action="store_true", help="zero at start")
    p.add_argument("--tare-samples", type=int, default=200)
    p.add_argument("--print-hz", type=float, default=10.0,
                   help="display rate; the sensor streams up to 360 Hz")
    p.set_defaults(func=cmd_coinft)

    p = sub.add_parser("camera", help="live camera preview")
    p.add_argument("--index", type=int, default=0)
    p.add_argument("--exposure", type=float, default=None, metavar="LOG2S",
                   help="manual exposure, log2 seconds: -6 = 1/64 s. "
                        "Caps blur and unlocks fps in dim scenes; needs "
                        "enough light to compensate")
    p.add_argument("--res", metavar="WxH",
                   help="capture resolution, e.g. 1280x720 (default: native)")
    p.set_defaults(func=cmd_camera)

    p = sub.add_parser("demo", help="sensor -> ring, with the camera running")
    add_port_flags(p)
    p.add_argument("--index", type=int, default=0, help="camera index")
    p.add_argument("--no-camera", action="store_true")
    p.add_argument("--scale", type=float, default=200.0,
                   help="counts of mean deviation that map to full scale")
    p.add_argument("--brightness", type=int, default=32)
    p.add_argument("--glow", type=int, default=24, metavar="0-255",
                   help="idle white level on unpressed pixels, so the ring "
                        "keeps the camera scene lit (0 = off)")
    p.add_argument("--exposure", type=float, default=None, metavar="LOG2S",
                   help="manual camera exposure, log2 seconds: -6 = 1/64 s")
    p.add_argument("--res", metavar="WxH",
                   help="capture resolution, e.g. 1280x720 (default: native)")
    p.add_argument("--tare-samples", type=int, default=200)
    p.set_defaults(func=cmd_demo)

    args = ap.parse_args()
    try:
        return args.func(args)
    except serial.SerialException as e:
        sys.exit(f"Serial error: {e}")
    except RuntimeError as e:
        sys.exit(f"Error: {e}")


if __name__ == "__main__":
    sys.exit(main())
