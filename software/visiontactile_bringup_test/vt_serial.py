#!/usr/bin/env python3
"""
vt_serial.py — shared plumbing for the visiontactile bring-up scripts.

Provides three things:

  1. Port discovery helpers that understand the board's topology (two
     indistinguishable FT234XD bridges behind one USB2514B hub).
  2. NanoClient — a request/response client for the Nano firmware in
     arduino_nano_bringup/. One command, one reply line; the client never
     pipelines, because NeoPixel show() masks interrupts for ~30 us per LED
     and bytes that arrive during that window are lost.
  3. Simulators — SimNano and SimCoinFT implement enough of the pyserial
     Serial API to run every script in this folder with no hardware attached
     (--sim). Useful for developing host code ahead of the board build, and
     for regression-testing the scripts themselves.

Simulated results are always labelled: they say nothing about real hardware.
"""

from __future__ import annotations

import random
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover - environment guard
    serial = None

# ---------------------------------------------------------------------------
# Config — keep in sync with arduino_nano_bringup.ino
# ---------------------------------------------------------------------------
ARDUINO_BAUD = 115200          # BAUD in the .ino
COINFT_LOOPBACK_BAUD = 115200  # any rate works for a TX<->RX jumper
COINFT_LIVE_BAUD = 1_000_000   # CoinFT PSoC native rate
ENQ = b"\x05"                  # host -> Nano: "identify", no newline needed
BANNER_SENTINEL = b"#ID"
FTDI_VID = 0x0403              # both bridges are FTDI FT234XD
FT234XD_PID = 0x6015

RING_PIN = 6                   # TP16 on the shield
DEFAULT_PIXELS = 16

CMD_TIMEOUT = 1.0              # seconds to wait for a reply line


class VtError(RuntimeError):
    """Protocol- or link-level failure talking to the board."""


# ---------------------------------------------------------------------------
# Port discovery
# ---------------------------------------------------------------------------
def list_ports():
    if serial is None:
        return []
    return list(serial.tools.list_ports.comports())


def port_row(p) -> str:
    vid = f"{p.vid:04X}" if p.vid is not None else "----"
    pid = f"{p.pid:04X}" if p.pid is not None else "----"
    return (f"  {p.device:<8}  VID:PID={vid}:{pid}  "
            f"serial={p.serial_number or '?':<12}  loc={p.location or '?':<14}  "
            f"{p.description}")


def ftdi_candidates(ports):
    """Ports that look like one of the board's FT234XD bridges."""
    out = []
    for p in ports:
        desc = (p.description or "").lower()
        if p.vid == FTDI_VID or "ftdi" in desc or "usb serial" in desc:
            out.append(p)
    return out


def hub_groups(ports):
    """Group ports by the USB hub path they hang off.

    pyserial's `location` looks like '1-1.4:1.0' (Linux) or
    'Port_#0002.Hub_#0003' (Windows). Two bridges on this board must share a
    hub, because they are both downstream ports of the same USB2514B. If they
    do not, you are looking at two separate boards or an unrelated FTDI cable.
    """
    groups: dict[str, list] = {}
    for p in ports:
        loc = p.location or "?"
        key = loc.rsplit(".", 1)[0] if "." in loc else loc
        groups.setdefault(key, []).append(p)
    return groups


# ---------------------------------------------------------------------------
# Nano client
# ---------------------------------------------------------------------------
class NanoClient:
    """Request/response client for the Nano bring-up firmware."""

    def __init__(self, transport, name="?"):
        self.ser = transport
        self.name = name
        self.banner = None

    # -- lifecycle ---------------------------------------------------------
    @classmethod
    def open(cls, port, baud=ARDUINO_BAUD, timeout=0.3):
        if serial is None:
            raise VtError("pyserial is required: pip install pyserial")
        return cls(serial.Serial(port, baud, timeout=timeout), name=port)

    def close(self):
        if getattr(self.ser, "is_open", False):
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # -- raw line I/O ------------------------------------------------------
    def _readline(self, timeout=CMD_TIMEOUT) -> bytes:
        deadline = time.time() + timeout
        buf = b""
        while time.time() < deadline:
            ch = self.ser.read(1)
            if not ch:
                continue
            if ch == b"\n":
                return buf.strip()
            if ch != b"\r":
                buf += ch
        return b""

    def drain(self):
        """Discard anything the device sent unsolicited (e.g. a boot banner)."""
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass

    def cmd(self, text, timeout=CMD_TIMEOUT, drain=True, retries=1) -> str:
        """Send one command, return its single reply line as str.

        Retries once on silence. An animation's show() masks interrupts for
        ~30 us per LED; a command whose first bytes land inside that window is
        mangled and answered with ERR, or lost outright. Every command here is
        an idempotent set-operation, so resending is safe.
        """
        for attempt in range(retries + 1):
            if drain:
                self.drain()
            self.ser.write((text + "\n").encode())
            reply = self._readline(timeout).decode(errors="replace")
            if reply:
                return reply
        raise VtError(f"no reply to {text!r} within {timeout:.1f}s "
                      f"({retries + 1} attempt(s))")

    def cmd_ok(self, text, timeout=CMD_TIMEOUT) -> str:
        reply = self.cmd(text, timeout)
        if not reply.startswith("OK"):
            raise VtError(f"{text!r} -> {reply}")
        return reply

    # -- protocol ----------------------------------------------------------
    def identify(self, timeout=1.5):
        """Return the '#ID ...' banner, or None. Tries ENQ then 'ID?'.

        Note the shield gives the Nano no reset line, so the device does NOT
        reboot when the port opens and there is no boot banner to wait for.
        Asking is the only reliable way to tell the two FTDI ports apart.
        """
        for probe in (ENQ, b"ID?\n"):
            self.drain()
            self.ser.write(probe)
            deadline = time.time() + timeout
            while time.time() < deadline:
                line = self._readline(timeout=0.4)
                if line.startswith(BANNER_SENTINEL):
                    self.banner = line.decode(errors="replace")
                    return self.banner
        return None

    def banner_fields(self) -> dict:
        """Parse '#ID VT-NANO-BRINGUP 2.0.0 115200 PIN6 N16' into a dict."""
        if not self.banner:
            return {}
        parts = self.banner.split()
        out = {}
        if len(parts) >= 4:
            out["name"], out["version"], out["baud"] = parts[1], parts[2], parts[3]
        for tok in parts[4:]:
            if tok.startswith("PIN"):
                out["pin"] = int(tok[3:])
            elif tok.startswith("N"):
                out["pixels"] = int(tok[1:])
        return out

    def stat(self) -> dict:
        """STAT -> dict of the firmware's live state."""
        reply = self.cmd_ok("STAT")
        out = {}
        for tok in reply.split()[2:]:          # skip 'OK STAT'
            if "=" in tok:
                k, v = tok.split("=", 1)
                out[k] = int(v) if v.lstrip("-").isdigit() else v
        return out

    def echo(self, n=2048, timeout=6.0):
        """ECHO <n>: byte-level round trip. Returns (ok, detail, kib_per_s)."""
        payload = bytes(random.getrandbits(7) | 0x20 for _ in range(n))
        self.drain()
        self.ser.write(f"ECHO {n}\n".encode())
        head = self._readline(timeout=1.0).decode(errors="replace")
        if not head.startswith("OK ECHO"):
            return False, f"bad ECHO header: {head!r}", 0.0

        t0 = time.time()
        self.ser.write(payload)
        got = b""
        while len(got) < n and (time.time() - t0) < timeout:
            chunk = self.ser.read(n - len(got))
            if chunk:
                got += chunk
        dt = time.time() - t0
        tail = self._readline(timeout=1.0).decode(errors="replace")

        if got != payload:
            first = next((i for i in range(min(len(got), n)) if got[i] != payload[i]),
                         len(got))
            return False, (f"mismatch: sent {n} B, got {len(got)} B, "
                           f"first diff @ byte {first} (tail={tail!r})"), 0.0
        rate = (n / dt) / 1024.0 if dt > 0 else float("inf")
        return True, f"{n} bytes echoed OK ({rate:.1f} KiB/s round-trip)", rate

    def frame(self, rgb, timeout=2.0) -> str:
        """FRAME: push a full RGB frame as binary. rgb is [(r,g,b), ...]."""
        n = len(rgb)
        data = bytearray()
        for r, g, b in rgb:
            data += bytes((r & 0xFF, g & 0xFF, b & 0xFF))
        xor = 0
        for byte in data:
            xor ^= byte
        data.append(xor)
        self.drain()
        self.ser.write(f"FRAME {n}\n".encode())
        self.ser.write(bytes(data))
        reply = self._readline(timeout).decode(errors="replace")
        if not reply.startswith("OK FRAME"):
            raise VtError(f"FRAME {n} -> {reply!r}")
        return reply

    # -- convenience -------------------------------------------------------
    def set_pixels(self, n):      return self.cmd_ok(f"N {n}")
    def brightness(self, v):      return self.cmd_ok(f"B {v}")
    def budget(self, ma):         return self.cmd_ok(f"BUDGET {ma}")
    def all(self, r, g, b):       return self.cmd_ok(f"A {r} {g} {b}")
    def pixel(self, i, r, g, b):  return self.cmd_ok(f"P {i} {r} {g} {b}")
    def show(self):               return self.cmd_ok("SHOW")
    def clear(self):              return self.cmd_ok("CLR")
    def mode(self, name, speed=None, rgb=None):
        parts = ["M", name]
        if speed is not None:
            parts.append(str(speed))
        if rgb is not None:
            parts += [str(v) for v in rgb]
        return self.cmd_ok(" ".join(parts))
    def selftest(self):           return self.cmd_ok("SELFTEST", timeout=8.0)


# ---------------------------------------------------------------------------
# Simulators — enough of the pyserial API for these scripts
# ---------------------------------------------------------------------------
class _SimBase:
    """Minimal pyserial-alike: write() feeds a parser, read() drains output."""

    def __init__(self):
        self.out = bytearray()
        self.is_open = True
        self.timeout = 0.3

    # pyserial API surface used by this package
    def read(self, n=1):
        if not self.out:
            return b""
        take = self.out[:n]
        del self.out[:n]
        return bytes(take)

    @property
    def in_waiting(self):
        return len(self.out)

    def reset_input_buffer(self):
        self.out.clear()

    def reset_output_buffer(self):
        pass

    def close(self):
        self.is_open = False

    def write(self, data):
        raise NotImplementedError


class SimNano(_SimBase):
    """Behavioural model of arduino_nano_bringup.ino.

    Mirrors the firmware's command surface, argument validation, current
    estimate and brightness clamp, so host-side logic can be exercised without
    hardware. It does NOT model UART timing, so throughput numbers from --sim
    are meaningless by construction and are reported as such.
    """

    MODES = ("off", "solid", "rainbow", "chase", "comet", "blink", "breathe")
    MAX_PIXELS = 64
    LINE_MAX = 72          # LINE_MAX in the .ino

    def __init__(self, pixels=DEFAULT_PIXELS, fw="2.0.0", flaky=0.0):
        super().__init__()
        self.n = pixels
        self.fw = fw
        self.flaky = flaky            # probability a reply is dropped
        self.bright = 40
        self.budget_ma = 400
        self.mode = "solid"
        self.speed = 40
        self.buf = [[0, 0, 0] for _ in range(self.MAX_PIXELS)]
        self.est = 0
        self.t0 = time.time()
        self.line = b""
        self.echo_left = 0
        self.frame_want = 0
        self.frame_buf = bytearray()
        self.frames_shown = 0
        self._emit(self._banner())

    # -- helpers -----------------------------------------------------------
    def _banner(self):
        return (f"#ID VT-NANO-BRINGUP {self.fw} {ARDUINO_BAUD} "
                f"PIN{RING_PIN} N{self.n}")

    def _emit(self, text):
        if self.flaky and random.random() < self.flaky:
            return                      # simulate a lost reply
        self.out += (text + "\r\n").encode()

    def _uptime_ms(self):
        return int((time.time() - self.t0) * 1000)

    def _estimate(self, bright):
        total = sum(sum(px) for px in self.buf[:self.n])
        return (total * bright * 20) // (255 * 255) + self.n

    def _render(self):
        eff = self.bright
        if self.budget_ma > 0:
            est = self._estimate(eff)
            if est > self.budget_ma:
                quiescent = self.n
                lit = max(est - quiescent, 1)
                headroom = max(self.budget_ma - quiescent, 0)
                eff = (eff * headroom) // lit
        self.est = self._estimate(eff)
        self.frames_shown += 1

    def _ints(self, toks, specs):
        """Parse toks against [(lo, hi), ...]; return list or None."""
        if len(toks) < len(specs):
            return None
        out = []
        for tok, (lo, hi) in zip(toks, specs):
            try:
                v = int(tok)
            except ValueError:
                return None
            if not (lo <= v <= hi):
                return None
            out.append(v)
        return out

    # -- transport ---------------------------------------------------------
    def write(self, data):
        for byte in bytes(data):
            if self.frame_want:
                self.frame_buf.append(byte)
                if len(self.frame_buf) == self.frame_want:
                    self._finish_frame()
                continue
            if self.echo_left:
                self.out.append(byte)
                self.echo_left -= 1
                if self.echo_left == 0:
                    self._emit(f"OK ECHOEND {self._echo_n}")
                continue
            if byte == 0x05:
                self._emit(self._banner())
                continue
            if byte == 0x0D:
                continue
            if byte == 0x0A:
                self._handle(self.line.decode(errors="replace"))
                self.line = b""
                continue
            if len(self.line) >= self.LINE_MAX - 1:
                self.line = b""             # same overflow behaviour as the .ino
                self._emit("ERR line too long")
                continue
            self.line += bytes((byte,))
        return len(data)

    def _finish_frame(self):
        n = self.frame_n
        data = self.frame_buf[:-1]
        xor = 0
        for b in data:
            xor ^= b
        if xor != self.frame_buf[-1]:
            self._emit("ERR CRC")
        else:
            for i in range(n):
                self.buf[i] = list(data[i * 3:i * 3 + 3])
            self.mode = "solid"
            self._render()
            self._emit(f"OK FRAME {n} {self.est}")
        self.frame_want = 0
        self.frame_buf = bytearray()

    # -- commands ----------------------------------------------------------
    def _handle(self, line):
        toks = line.split()
        if not toks:
            return
        cmd, args = toks[0].upper(), toks[1:]

        if cmd in ("ID?", "ID"):
            self._emit(self._banner())

        elif cmd == "PING":
            self._emit(f"OK PONG {self._uptime_ms()}")

        elif cmd == "STAT":
            self._emit(f"OK STAT n={self.n} b={self.bright} "
                       f"budget={self.budget_ma} est={self.est} mode={self.mode} "
                       f"speed={self.speed} up={self._uptime_ms()} a7=512")

        elif cmd == "HELP":
            self._emit("OK HELP ID? PING STAT ECHO N B BUDGET P A R SHOW CLR "
                       "M FRAME SELFTEST")

        elif cmd == "ECHO":
            v = self._ints(args, [(0, 32767)])
            if v is None:
                self._emit("ERR ECHO <n>")
            else:
                self._echo_n = v[0]
                self.echo_left = v[0]
                self._emit(f"OK ECHO {v[0]}")
                if v[0] == 0:
                    self._emit("OK ECHOEND 0")

        elif cmd == "N":
            v = self._ints(args, [(1, self.MAX_PIXELS)])
            if v is None:
                self._emit("ERR N <1..64>")
            else:
                self.n = v[0]; self._render(); self._emit(f"OK N {self.n}")

        elif cmd == "B":
            v = self._ints(args, [(0, 255)])
            if v is None:
                self._emit("ERR B <0..255>")
            else:
                self.bright = v[0]; self._render(); self._emit(f"OK B {self.bright}")

        elif cmd == "BUDGET":
            v = self._ints(args, [(0, 5000)])
            if v is None:
                self._emit("ERR BUDGET <mA>")
            else:
                self.budget_ma = v[0]; self._render()
                self._emit(f"OK BUDGET {self.budget_ma}")

        elif cmd == "P":
            v = self._ints(args, [(0, self.n - 1), (0, 255), (0, 255), (0, 255)])
            if v is None:
                self._emit("ERR P <i> <r> <g> <b>")
            else:
                self.buf[v[0]] = v[1:]; self.mode = "solid"; self._emit("OK P")

        elif cmd == "A":
            v = self._ints(args, [(0, 255)] * 3)
            if v is None:
                self._emit("ERR A <r> <g> <b>")
            else:
                for i in range(self.n):
                    self.buf[i] = list(v)
                self.mode = "solid"; self._emit("OK A")

        elif cmd == "R":
            v = self._ints(args, [(0, self.n - 1), (1, self.n)] + [(0, 255)] * 3)
            if v is None:
                self._emit("ERR R <start> <cnt> <r> <g> <b>")
            else:
                for i in range(v[0], min(v[0] + v[1], self.n)):
                    self.buf[i] = list(v[2:])
                self.mode = "solid"; self._emit("OK R")

        elif cmd == "SHOW":
            self._render(); self._emit(f"OK SHOW {self.est}")

        elif cmd == "CLR":
            self.buf = [[0, 0, 0] for _ in range(self.MAX_PIXELS)]
            self.mode = "off"; self._render(); self._emit("OK CLR")

        elif cmd == "M":
            if not args or args[0].lower() not in self.MODES:
                self._emit("ERR unknown mode" if args else "ERR M needs a mode")
            else:
                self.mode = args[0].lower()
                rest = self._ints(args[1:], [(1, 10000)])
                if rest:
                    self.speed = rest[0]
                self._emit(f"OK M {self.mode}")

        elif cmd == "FRAME":
            v = self._ints(args, [(1, self.n)])
            if v is None:
                self._emit("ERR FRAME <1..n>")
            else:
                self.frame_n = v[0]
                self.frame_want = v[0] * 3 + 1
                self.frame_buf = bytearray()

        elif cmd == "SELFTEST":
            self._render(); self._emit("OK SELFTEST 1800")

        else:
            self._emit("ERR unknown command (try HELP)")


class SimCoinFT(_SimBase):
    """Model of the CoinFT bridge port.

    mode='loopback' — a TX<->RX jumper on TP9/TP10: everything comes back.
    mode='live'     — a real sensor: responds to q/s/i/t and streams
                      0x02 + 12x uint16 LE + 0x03 frames.
    """

    PACKET_SIZE = 25            # 24 data bytes + end byte
    CHANNELS = 12

    def __init__(self, mode="loopback"):
        super().__init__()
        self.mode = mode
        self.streaming = False
        self.tick = 0

    def write(self, data):
        if self.mode == "loopback":
            self.out += bytes(data)
            return len(data)
        for byte in bytes(data):
            ch = bytes((byte,))
            if ch == b"q":
                self.out.append(self.PACKET_SIZE + 1)
            elif ch == b"s":
                self.streaming = True
            elif ch == b"i":
                self.streaming = False
            elif ch == b"t":
                pass                       # tare, silent
        return len(data)

    def read(self, n=1):
        if self.mode == "live" and self.streaming and len(self.out) < n:
            self._push_frame()
        return super().read(n)

    def _push_frame(self):
        self.tick += 1
        self.out.append(0x02)
        for c in range(self.CHANNELS):
            val = 30000 + int(2000 * ((self.tick + c * 7) % 50) / 50)
            self.out += val.to_bytes(2, "little")
        self.out.append(0x03)


# ---------------------------------------------------------------------------
def open_nano(port=None, sim=False, pixels=DEFAULT_PIXELS, baud=ARDUINO_BAUD):
    """Open a NanoClient against real hardware or the simulator."""
    if sim:
        return NanoClient(SimNano(pixels=pixels), name="SIM")
    if not port:
        raise VtError("no port given (and --sim not set)")
    return NanoClient.open(port, baud)
