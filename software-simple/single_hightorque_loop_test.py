#!/usr/bin/env python3
"""Single HighTorque motor 1 kHz loop test.

Default mode is a local simulation.  Use --live for an mjcanfd-usb adapter.
Live motion requires both --enable and --allow-motion.  The protocol is the
HighTorque protocol used by cantestv1.py, not the moteus motor protocol.
"""

import argparse
import math
import time

try:
    import serial
except ImportError:
    serial = None


VEL_LSB = 0.00025
POS_LSB = 0.0001
TQE_K = 0.004563
TQE_D = -0.493257
HEX_DIGITS = set("0123456789abcdefABCDEF")


def clamp(value, low, high):
    return max(low, min(high, value))


def velocity_cmd(velocity_rps, torque_limit):
    velocity_counts = int(clamp(round(velocity_rps / VEL_LSB), -32768, 32767))
    torque_limit = int(clamp(torque_limit, -32768, 32767))
    return (
        bytes([0x07, 0x07, 0x00, 0x80])
        + velocity_counts.to_bytes(2, "little", signed=True)
        + torque_limit.to_bytes(2, "little", signed=True)
    )


def status_query():
    return bytes([0x17, 0x01])


def enable_cmd():
    return bytes([0x01, 0x00, 0x01])


def stop_cmd():
    return bytes([0x01, 0x00, 0x00])


def percentile(values, ratio):
    if not values:
        return 0.0
    values = sorted(values)
    return values[int(round((len(values) - 1) * ratio))]


class HighTorqueBus:
    """HighTorque line protocol over an mjcanfd-usb virtual COM port."""

    def __init__(self, port, motor_id):
        if serial is None:
            raise RuntimeError("pyserial is not installed; run: pip install pyserial")
        self.motor_id = motor_id
        self.ser = serial.Serial(
            port=port,
            baudrate=115200,
            timeout=0,
            write_timeout=0.002,
        )
        self.linebuf = b""
        self.status = None
        self.status_time = 0.0
        self.status_count = 0
        self.rcv_count = 0
        self.rcv_by_id = {}
        self.last_rcv = None
        self.debug_rx_lines = 0
        self.tx_frames = 0
        self.ack_count = 0
        self.error_count = 0
        self.last_error = None

    def frame_line(self, data):
        arbitration_id = 0x8000 | self.motor_id
        return f"can ext {arbitration_id:X} {bytes(data).hex()} bf\n".encode("ascii")

    def send_batch(self, commands):
        payload = b"".join(self.frame_line(data) for data in commands)
        if not payload:
            return
        written = self.ser.write(payload)
        if written != len(payload):
            raise RuntimeError(f"partial serial write: {written}/{len(payload)} bytes")
        self.tx_frames += len(commands)

    @staticmethod
    def parse_rcv_line(line):
        parts = line.split()
        if len(parts) < 2:
            return None
        try:
            arbitration_id = int(parts[1], 16)
        except ValueError:
            return None
        data = b""
        if len(parts) >= 3:
            token = parts[2]
            if token.lower() != "bf" and len(token) % 2 == 0 and all(c in HEX_DIGITS for c in token):
                data = bytes.fromhex(token)
        return arbitration_id, data

    def handle_line(self, line):
        if line == "OK":
            self.ack_count += 1
            return
        if line.startswith("rcv "):
            parsed = self.parse_rcv_line(line)
            if parsed is None:
                return
            arbitration_id, data = parsed
            self.rcv_count += 1
            # HighTorque CAN IDs encode source in the high byte and
            # destination in the low byte.  A response from motor 2 to host
            # 0 therefore appears as 0x0200, not 0x8002.
            response_id = (arbitration_id >> 8) & 0x7F
            self.rcv_by_id[response_id] = self.rcv_by_id.get(response_id, 0) + 1
            self.last_rcv = (arbitration_id, data)
            if self.debug_rx_lines < 10:
                print(
                    f"  RX rcv id=0x{arbitration_id:X} "
                    f"data={data.hex() or '<empty>'}"
                )
                self.debug_rx_lines += 1
            if response_id != self.motor_id:
                return
            if len(data) >= 8 and data[:2] == bytes([0x27, 0x01]):
                self.status = (
                    int.from_bytes(data[2:4], "little", signed=True) * POS_LSB,
                    int.from_bytes(data[4:6], "little", signed=True) * VEL_LSB,
                    int.from_bytes(data[6:8], "little", signed=True) * TQE_K + TQE_D,
                )
                self.status_time = time.perf_counter()
                self.status_count += 1
            return
        if line:
            self.error_count += 1
            self.last_error = line

    def pump(self):
        count = self.ser.in_waiting
        if count <= 0:
            return
        self.linebuf += self.ser.read(count)
        while True:
            newline = self.linebuf.find(b"\n")
            if newline < 0:
                return
            raw = self.linebuf[:newline]
            self.linebuf = self.linebuf[newline + 1:]
            self.handle_line(raw.decode("ascii", errors="replace").strip())

    def wait_for_acks(self, count, timeout=0.5):
        initial_ack = self.ack_count
        initial_error = self.error_count
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            self.pump()
            if self.error_count > initial_error:
                return False
            if self.ack_count - initial_ack >= count:
                return True
            time.sleep(0.001)
        return False

    def probe_status(self, timeout=0.5):
        """Send one status query, matching cantestv1.py's startup probe."""
        before = self.status_count
        self.send_batch([status_query()])
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            self.pump()
            if self.status_count > before:
                return self.status
            time.sleep(0.001)
        return None

    def close(self):
        self.ser.close()


class SimBus:
    """Host-side simulation for timing and command logic checks."""

    def __init__(self):
        self.status = (0.0, 0.0, 0.0)
        self.status_time = 0.0
        self.status_count = 0
        self.rcv_count = 0
        self.rcv_by_id = {}
        self.last_rcv = None
        self.commanded_velocity = 0.0
        self.enabled = False
        self.pending_status = False
        self.tx_frames = 0
        self.ack_count = 0
        self.error_count = 0
        self.last_error = None
        self.last_update = time.perf_counter()

    def integrate(self, now):
        dt = clamp(now - self.last_update, 0.0, 0.05)
        self.last_update = now
        pos, velocity, torque = self.status
        target = self.commanded_velocity if self.enabled else 0.0
        alpha = clamp(dt / 0.02, 0.0, 1.0)
        velocity += (target - velocity) * alpha
        self.status = (pos + velocity * dt, velocity, torque)

    def send_batch(self, commands):
        now = time.perf_counter()
        self.integrate(now)
        for data in commands:
            self.tx_frames += 1
            self.ack_count += 1
            if data[:2] == bytes([0x17, 0x01]):
                self.pending_status = True
            elif data[:2] == bytes([0x01, 0x00]):
                self.enabled = len(data) >= 3 and data[2] == 1
            elif data[:2] == bytes([0x07, 0x07]) and len(data) >= 8:
                counts = int.from_bytes(data[4:6], "little", signed=True)
                self.commanded_velocity = counts * VEL_LSB

    def pump(self):
        now = time.perf_counter()
        self.integrate(now)
        if self.pending_status:
            self.status_time = now
            self.status_count += 1
            self.pending_status = False

    def close(self):
        pass


def make_velocity_command(bus, args):
    target = args.target_rps
    if bus.status is not None:
        target += args.kp * (target - bus.status[1])
    return velocity_cmd(clamp(target, -args.max_rps, args.max_rps), args.torque_limit)


def run_loop(bus, args):
    period = 1.0 / args.loop_hz
    status_period = 1.0 / args.status_hz if args.status_hz > 0 else math.inf
    start = time.perf_counter()
    next_tick = start
    next_status = start
    next_report = start + 1.0
    previous_tick = None
    intervals = []
    ticks = 0
    overruns = 0

    while True:
        now = time.perf_counter()
        if now - start >= args.duration:
            break
        if now < next_tick:
            time.sleep(min(0.0002, next_tick - now))
            continue

        bus.pump()
        if previous_tick is not None:
            intervals.append(now - previous_tick)
        previous_tick = now
        ticks += 1

        commands = [make_velocity_command(bus, args)]
        if now >= next_status:
            commands.append(status_query())
            while next_status <= now:
                next_status += status_period

        bus.send_batch(commands)
        bus.pump()

        if now >= next_report:
            elapsed = max(now - start, 1e-9)
            print(
                f"t={elapsed:5.1f}s  loop={ticks / elapsed:7.1f} Hz  "
                f"tx={bus.tx_frames / elapsed:7.1f} frames/s  "
                f"acks={bus.ack_count / elapsed:7.1f}/s  "
                f"feedback={bus.status_count / elapsed:7.1f} Hz  "
                f"errors={bus.error_count}  overruns={overruns}"
            )
            next_report += 1.0

        next_tick += period
        if now - next_tick > 0.05:
            overruns += 1
            next_tick = now

    elapsed = max(time.perf_counter() - start, 1e-9)
    print("\n--- summary ---")
    print(f"loop rate       : {ticks / elapsed:.1f} Hz")
    print(f"tx frame rate   : {bus.tx_frames / elapsed:.1f} frames/s")
    print(f"ack rate        : {bus.ack_count / elapsed:.1f} /s")
    print(f"feedback rate   : {bus.status_count / elapsed:.1f} Hz")
    if hasattr(bus, "rcv_count"):
        ids = ", ".join(
            f"0x{mid:X}:{count}" for mid, count in sorted(bus.rcv_by_id.items())
        ) or "none"
        print(f"raw rcv frames  : {bus.rcv_count} ({ids})")
    print(f"errors          : {bus.error_count}")
    print(f"overrun resyncs : {overruns}")
    if intervals:
        print(
            "period          : "
            f"p50={percentile(intervals, 0.50) * 1000:.3f} ms, "
            f"p99={percentile(intervals, 0.99) * 1000:.3f} ms, "
            f"max={max(intervals) * 1000:.3f} ms"
        )
    if bus.status_time > 0:
        age = (time.perf_counter() - bus.status_time) * 1000.0
        print(f"latest feedback age: {age:.1f} ms")
    else:
        print("latest feedback age: none")


def main():
    parser = argparse.ArgumentParser(description="Single HighTorque motor 1 kHz loop test")
    parser.add_argument("--live", action="store_true", help="use the real serial adapter")
    parser.add_argument("--port", default="COM7", help="adapter COM port")
    parser.add_argument("--motor-id", type=int, default=1, help="motor ID 1..126 (127 is broadcast)")
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--loop-hz", type=float, default=1000.0)
    parser.add_argument("--status-hz", type=float, default=200.0, help="feedback query rate")
    parser.add_argument("--target-rps", type=float, default=0.0)
    parser.add_argument("--kp", type=float, default=0.5)
    parser.add_argument("--max-rps", type=float, default=0.2)
    parser.add_argument("--torque-limit", type=int, default=300)
    parser.add_argument("--enable", action="store_true", help="enable the motor")
    parser.add_argument("--allow-motion", action="store_true", help="allow nonzero live target")
    args = parser.parse_args()

    if not 1 <= args.motor_id <= 126:
        parser.error("motor-id must be in the range 1..126 (127 is broadcast)")
    if args.loop_hz <= 0 or args.status_hz < 0 or args.duration <= 0:
        parser.error("duration and loop-hz must be positive; status-hz cannot be negative")

    moving = abs(args.target_rps) > 1e-12
    if args.live and moving:
        if not args.enable:
            parser.error("nonzero live target requires --enable")
        if not args.allow_motion:
            parser.error("nonzero live target requires --allow-motion")

    if args.live:
        print(f"LIVE mode: opening {args.port}, motor ID {args.motor_id}")
        bus = HighTorqueBus(args.port, args.motor_id)
    else:
        print(f"SIMULATION mode: no serial port and no motor access (ID {args.motor_id})")
        bus = SimBus()

    try:
        if args.live:
            print("Probing motor status (same 0x17 0x01 query as cantestv1.py)...")
            status = bus.probe_status()
            if status is None:
                ids = ", ".join(
                    f"0x{mid:X}:{count}"
                    for mid, count in sorted(bus.rcv_by_id.items())
                ) or "none"
                print(
                    "WARNING: no matching status response. "
                    f"raw rcv frames={bus.rcv_count}, ids={ids}"
                )
            else:
                print(
                    f"Status OK: pos={status[0]:+.4f} turns, "
                    f"vel={status[1]:+.4f} rps, torque={status[2]:+.4f} Nm"
                )

        if args.enable:
            bus.send_batch([enable_cmd()])
            if args.live and not bus.wait_for_acks(1):
                raise RuntimeError("motor did not acknowledge enable")

        print(f"Running {args.loop_hz:.0f} Hz host loop for {args.duration:.1f} s")
        print(f"status query rate: {args.status_hz:.1f} Hz")
        run_loop(bus, args)
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        try:
            bus.send_batch([velocity_cmd(0.0, 0), stop_cmd()])
        except Exception as exc:
            print(f"shutdown warning: {exc}")
        bus.close()


if __name__ == "__main__":
    main()
