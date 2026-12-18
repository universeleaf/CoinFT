"""
Bringup test for HighTorque HTDW-5047-36-NE over an mjcanfd-usb-1x (Windows).

What it does:
  1. Pings the motor and reads back position, velocity, torque
  2. Enables the motor
  3. Streams velocity commands at TX_HZ (target 1 kHz), optionally shaping the
     velocity as a slow sine so you can see the stream actually driving motion
  4. Prints per-second stats: achieved command rate, adapter acks, rx frames,
     and the latest motor status
  5. Stops and disables the motor (also on Ctrl+C)

Prereqs:
  pip install pyserial

Transport: the mjcanfd-usb-1x enumerates as a virtual COM port and speaks the
mjbots fdcanusb line protocol ("can ext <ID> <HEXDATA> <flags>" to send,
"rcv <ID> <HEXDATA> <flags>" on receive, commands acked with "OK").
Frames are sent as classic CAN (no FD, no bitrate switch) at the adapter's
configured nominal bitrate (1 Mbps default).

For the high-rate stream we do NOT wait for each "OK" ack (that round trip
caps the rate near USB latency); acks and motor replies are drained
asynchronously and counted, so a falling ack rate or ERR lines show up in the
per-second stats instead of silently stalling the loop.

Protocol reference: Seeed HighTorque wiki. All frames use extended ID
0x8000 | motor_id (high bit set = motor replies). Data is little endian int16.
Units: position 0.0001 turns/LSB, velocity 0.00025 turns/s/LSB.
Torque counts convert to Nm as k*counts + d (5047_36: k=0.004563, d=-0.493257).
"""

import math
import sys
import time

import serial

# ---------------- Config ----------------
PORT = "COM7"
MOTOR_ID = 2              # this unit answers at 2 (factory default is 1); 127 = broadcast

TX_HZ = 1000.0            # target command stream rate
VEL_AMP_RPS = 0.05        # velocity amplitude (output rotations per second)
VEL_MOD_HZ = 0.5          # sine-modulate velocity at this rate; None = constant VEL_AMP_RPS
TORQUE_LIMIT_COUNTS = 300 # int16 torque counts, keeps it gentle for bringup
RUN_SECONDS = 6.0

VEL_LSB = 0.00025         # turns/s per count
POS_LSB = 0.0001          # turns per count
TQE_K = 0.004563          # 5047_36 int16 torque slope (Nm per count)
TQE_D = -0.493257         # 5047_36 int16 torque offset (Nm)
# ----------------------------------------

HEX_DIGITS = set("0123456789abcdefABCDEF")


class Frame:
    def __init__(self, arbitration_id, data):
        self.arbitration_id = arbitration_id
        self.data = data


class FdcanusbBus:
    """fdcanusb-protocol driver over a CDC ACM serial port.

    Reads are non-blocking and buffered: pump() ingests whatever the adapter
    has sent (acks, errors, received frames) without waiting, which lets the
    transmit side run at kHz rates.
    """

    def __init__(self, port):
        # Baud rate is ignored by the CDC ACM device but required by pyserial.
        self.ser = serial.Serial(port, 115200, timeout=0)
        self._linebuf = b""
        self._rx_frames = []
        self.ok_count = 0
        self.err_count = 0
        self.last_err = None
        self.last_status = None       # (pos, vel, tqe)
        self.last_status_time = 0.0

    # ----- receive path -----

    def pump(self):
        """Ingest everything the adapter has sent so far. Never blocks."""
        n = self.ser.in_waiting
        if n:
            self._linebuf += self.ser.read(n)
            while True:
                nl = self._linebuf.find(b"\n")
                if nl < 0:
                    break
                line = self._linebuf[:nl].decode("ascii", errors="replace").strip()
                self._linebuf = self._linebuf[nl + 1:]
                self._handle_line(line)

    def _handle_line(self, line):
        if line.startswith("rcv "):
            frame = self._parse_rcv(line)
            d = frame.data
            if len(d) >= 8 and d[0] == 0x27 and d[1] == 0x01:
                self.last_status = (
                    int.from_bytes(d[2:4], "little", signed=True) * POS_LSB,
                    int.from_bytes(d[4:6], "little", signed=True) * VEL_LSB,
                    int.from_bytes(d[6:8], "little", signed=True) * TQE_K + TQE_D,
                )
                self.last_status_time = time.perf_counter()
            self._rx_frames.append(frame)
        elif line == "OK":
            self.ok_count += 1
        elif line:
            self.err_count += 1
            self.last_err = line

    @staticmethod
    def _parse_rcv(line):
        # "rcv <HEXID> <HEXDATA> <flags>", but the data field is omitted for
        # zero-length frames, so the first flag can land in its position.
        parts = line.split()
        arb = int(parts[1], 16)
        data = b""
        if len(parts) > 2:
            tok = parts[2]
            if len(tok) % 2 == 0 and all(c in HEX_DIGITS for c in tok):
                data = bytes.fromhex(tok)
        return Frame(arb, data)

    def recv(self, timeout):
        """Return the next received Frame, or None after timeout seconds."""
        deadline = time.perf_counter() + timeout
        while True:
            self.pump()
            if self._rx_frames:
                return self._rx_frames.pop(0)
            if time.perf_counter() >= deadline:
                return None
            time.sleep(0.001)

    # ----- transmit path -----

    @staticmethod
    def _frame_cmd(arbitration_id, data):
        # "bf" = disable bitrate switching + disable FD format (classic CAN 2.0);
        # this firmware wants the flags concatenated, not space separated.
        return f"can ext {arbitration_id:X} {bytes(data).hex()} bf\n".encode("ascii")

    def send_nowait(self, arbitration_id, data):
        """Queue one frame without waiting for the ack (for high-rate streams)."""
        self.ser.write(self._frame_cmd(arbitration_id, data))

    def send(self, arbitration_id, data):
        """Send one frame and wait for the OK ack (for setup/teardown commands)."""
        acks_before = self.ok_count
        errs_before = self.err_count
        self.ser.write(self._frame_cmd(arbitration_id, data))
        deadline = time.perf_counter() + 0.5
        while time.perf_counter() < deadline:
            self.pump()
            if self.err_count > errs_before:
                raise RuntimeError(f"fdcanusb error response: {self.last_err!r}")
            if self.ok_count > acks_before:
                return
            time.sleep(0.001)
        raise RuntimeError("adapter did not ack the send (no OK)")

    def shutdown(self):
        self.ser.close()


def send(bus, data):
    bus.send(0x8000 | MOTOR_ID, data)


def drain(bus):
    """Throw away any stale frames in the receive buffer."""
    while bus.recv(timeout=0.005) is not None:
        pass


def read_status(bus):
    """Query position/velocity/torque (registers 0x01..0x03 as int16)."""
    drain(bus)
    send(bus, [0x17, 0x01])
    deadline = time.perf_counter() + 0.2
    while time.perf_counter() < deadline:
        msg = bus.recv(timeout=0.05)
        if msg is None:
            continue
        d = msg.data
        if len(d) >= 8 and d[0] == 0x27 and d[1] == 0x01:
            pos = int.from_bytes(d[2:4], "little", signed=True) * POS_LSB
            vel = int.from_bytes(d[4:6], "little", signed=True) * VEL_LSB
            tqe = int.from_bytes(d[6:8], "little", signed=True) * TQE_K + TQE_D
            return pos, vel, tqe
    return None


def velocity_cmd(vel_rps, tqe_limit_counts):
    """Normal mode, speed + torque control. pos = 0x8000 means position unlimited."""
    vel_counts = int(round(vel_rps / VEL_LSB))
    vel_b = vel_counts.to_bytes(2, "little", signed=True)
    tqe_b = int(tqe_limit_counts).to_bytes(2, "little", signed=True)
    return bytes([0x07, 0x07, 0x00, 0x80]) + vel_b + tqe_b


def stop_motor(bus):
    """Stop and disable. Motor goes limp."""
    send(bus, [0x01, 0x00, 0x00])


def stream_velocity(bus):
    """Stream velocity commands at TX_HZ for RUN_SECONDS, printing stats each second."""
    period = 1.0 / TX_HZ
    arb = 0x8000 | MOTOR_ID

    t0 = time.perf_counter()
    next_send = t0
    next_print = t0 + 1.0
    sent = 0
    sent_at_print = 0
    ok_at_print = bus.ok_count
    overruns = 0

    while True:
        now = time.perf_counter()
        t = now - t0
        if t >= RUN_SECONDS:
            break

        if now >= next_send:
            if VEL_MOD_HZ:
                vel = VEL_AMP_RPS * math.sin(2.0 * math.pi * VEL_MOD_HZ * t)
            else:
                vel = VEL_AMP_RPS
            bus.send_nowait(arb, velocity_cmd(vel, TORQUE_LIMIT_COUNTS))
            sent += 1
            next_send += period
            if now - next_send > 0.05:
                # More than 50 periods behind: resync instead of bursting.
                overruns += 1
                next_send = now

        bus.pump()

        if now >= next_print:
            tx_hz = (sent - sent_at_print) / 1.0
            ack_hz = (bus.ok_count - ok_at_print) / 1.0
            if bus.last_status is not None:
                pos, vel_meas, tqe = bus.last_status
                status_txt = (f"pos={pos:+.4f} turns  vel={vel_meas:+.4f} rps  "
                              f"tqe={tqe:+.2f} Nm")
            else:
                status_txt = "no status yet"
            err_txt = f"  ERRS={bus.err_count} last={bus.last_err!r}" if bus.err_count else ""
            print(f"  t={t:4.1f}s  tx={tx_hz:5.0f} Hz  ack={ack_hz:5.0f} Hz  "
                  f"{status_txt}{err_txt}")
            sent_at_print = sent
            ok_at_print = bus.ok_count
            next_print += 1.0

        # Sleep only when comfortably early; stay busy near the deadline.
        if next_send - time.perf_counter() > 0.0005:
            time.sleep(0.0002)

    elapsed = time.perf_counter() - t0
    # Let the last acks trickle in before the summary.
    settle = time.perf_counter() + 0.2
    while time.perf_counter() < settle:
        bus.pump()
        time.sleep(0.005)
    print(f"Stream done: {sent} commands in {elapsed:.2f} s "
          f"= {sent / elapsed:.0f} Hz average (target {TX_HZ:.0f} Hz), "
          f"{bus.ok_count} acks, {bus.err_count} errors, {overruns} overrun resyncs")


def main():
    print(f"Opening {PORT}...")
    try:
        bus = FdcanusbBus(PORT)
    except serial.SerialException as e:
        print(f"Could not open {PORT}: {e}")
        print("Check the adapter is plugged in and no other program has the port open.")
        sys.exit(1)

    try:
        # 1. Ping: read status once to confirm the motor is alive
        print(f"Pinging motor ID {MOTOR_ID}...")
        status = read_status(bus)
        if status is None:
            print("No response from motor. Check:")
            print("  - 24V supply is on")
            print("  - CANH/CANL not swapped, GND common with adapter")
            print("  - 120 ohm termination present")
            print("  - motor ID is actually 2 (try the broadcast/scan tools if unsure)")
            sys.exit(1)
        pos, vel, tqe = status
        print(f"Motor alive. pos={pos:+.4f} turns  vel={vel:+.4f} rps  tqe={tqe:+.2f} Nm")

        # 2. Enable
        print("Enabling motor...")
        send(bus, [0x01, 0x00, 0x01])
        time.sleep(0.2)

        # 3. High-rate stream
        mod_txt = (f"sine +/-{VEL_AMP_RPS} rps at {VEL_MOD_HZ} Hz" if VEL_MOD_HZ
                   else f"constant {VEL_AMP_RPS} rps")
        print(f"Streaming velocity commands at {TX_HZ:.0f} Hz ({mod_txt}) "
              f"for {RUN_SECONDS} s (Ctrl+C to stop)...")
        stream_velocity(bus)

        print("Done. Stopping motor.")

    except KeyboardInterrupt:
        print("\nInterrupted. Stopping motor.")
    finally:
        try:
            stop_motor(bus)
            time.sleep(0.1)
        finally:
            bus.shutdown()


if __name__ == "__main__":
    main()
