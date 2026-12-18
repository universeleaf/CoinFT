#!/usr/bin/env python3
"""Dual HighTorque motor loop test.

The default mode is a local simulation: no serial port is opened and no motor
can move.  Use --live to access an mjcanfd-usb adapter.  Live motion requires
both --enable and --allow-motion as an explicit safety guard.

This uses the HighTorque frame format already used by cantestv1.py; it is not
the moteus motor protocol.
"""

import argparse
import math
import time

try:
    import serial
except ImportError:
    serial = None


MOTOR_IDS = (3, 2)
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

    def __init__(self, port):
        if serial is None:
            raise RuntimeError("pyserial is not installed; run: pip install pyserial")
        self.ser = serial.Serial(
            port=port,
            baudrate=115200,
            timeout=0,
            write_timeout=0.002,
        )
        self.linebuf = b""
        self.status = {}
        self.status_time = {mid: 0.0 for mid in MOTOR_IDS}
        self.status_count = {mid: 0 for mid in MOTOR_IDS}
        self.rcv_count = 0
        self.rcv_by_id = {}
        self.debug_rx_lines = 0
        self.tx_frames = 0
        self.ack_count = 0
        self.error_count = 0
        self.last_error = None

    @staticmethod
    def frame_line(motor_id, data):
        arbitration_id = 0x8000 | motor_id
        return f"can ext {arbitration_id:X} {bytes(data).hex()} bf\n".encode("ascii")

    def send_batch(self, commands):
        payload = b"".join(self.frame_line(mid, data) for mid, data in commands)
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
            # HighTorque response IDs use the source address in the high
            # byte: motor 2 -> host 0 is 0x0200, motor 1 -> host 0 is 0x0100.
            motor_id = (arbitration_id >> 8) & 0x7F
            self.rcv_by_id[motor_id] = self.rcv_by_id.get(motor_id, 0) + 1
            if self.debug_rx_lines < 10:
                print(
                    f"  RX rcv id=0x{arbitration_id:X} "
                    f"data={data.hex() or '<empty>'}"
                )
                self.debug_rx_lines += 1
            if motor_id in MOTOR_IDS and len(data) >= 8 and data[:2] == bytes([0x27, 0x01]):
                self.status[motor_id] = (
                    int.from_bytes(data[2:4], "little", signed=True) * POS_LSB,
                    int.from_bytes(data[4:6], "little", signed=True) * VEL_LSB,
                    int.from_bytes(data[6:8], "little", signed=True) * TQE_K + TQE_D,
                )
                self.status_time[motor_id] = time.perf_counter()
                self.status_count[motor_id] += 1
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

    def close(self):
        self.ser.close()


class SimBus:
    """Host-side simulation for timing and command logic checks."""

    def __init__(self):
        self.status = {mid: (0.0, 0.0, 0.0) for mid in MOTOR_IDS}
        self.status_time = {mid: 0.0 for mid in MOTOR_IDS}
        self.status_count = {mid: 0 for mid in MOTOR_IDS}
        self.commanded_velocity = {mid: 0.0 for mid in MOTOR_IDS}
        self.enabled = {mid: False for mid in MOTOR_IDS}
        self.pending_status = set()
        self.tx_frames = 0
        self.ack_count = 0
        self.error_count = 0
        self.last_error = None
        self.last_update = time.perf_counter()

    def integrate(self, now):
        dt = clamp(now - self.last_update, 0.0, 0.05)
        self.last_update = now
        for mid in MOTOR_IDS:
            pos, velocity, torque = self.status[mid]
            target = self.commanded_velocity[mid] if self.enabled[mid] else 0.0
            alpha = clamp(dt / 0.02, 0.0, 1.0)
            velocity += (target - velocity) * alpha
            self.status[mid] = (pos + velocity * dt, velocity, torque)

    def send_batch(self, commands):
        now = time.perf_counter()
        self.integrate(now)
        for motor_id, data in commands:
            self.tx_frames += 1
            self.ack_count += 1
            if data[:2] == bytes([0x17, 0x01]):
                self.pending_status.add(motor_id)
            elif data[:2] == bytes([0x01, 0x00]):
                self.enabled[motor_id] = len(data) >= 3 and data[2] == 1
            elif data[:2] == bytes([0x07, 0x07]) and len(data) >= 8:
                counts = int.from_bytes(data[4:6], "little", signed=True)
                self.commanded_velocity[motor_id] = counts * VEL_LSB

    def pump(self):
        now = time.perf_counter()
        self.integrate(now)
        for mid in list(self.pending_status):
            self.status_time[mid] = now
            self.status_count[mid] += 1
            self.pending_status.remove(mid)

    def close(self):
        pass


def target_for_motor(args, motor_id):
    # Targets follow MOTOR_IDS order, so this also works for IDs such as (3, 2).
    if motor_id == MOTOR_IDS[0]:
        return args.target1_rps
    return args.target2_rps


def make_velocity_command(bus, args, motor_id):
    target = target_for_motor(args, motor_id)
    measured = bus.status.get(motor_id)
    if measured is not None:
        target += args.kp * (target - measured[1])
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

        commands = [
            (mid, make_velocity_command(bus, args, mid))
            for mid in MOTOR_IDS
        ]

        if now >= next_status:
            commands.extend((mid, status_query()) for mid in MOTOR_IDS)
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
    print(f"errors          : {bus.error_count}")
    print(f"overrun resyncs : {overruns}")
    rcv_by_id = getattr(bus, "rcv_by_id", {})
    rcv_count = getattr(bus, "rcv_count", 0)
    ids = ", ".join(
        f"0x{mid:X}:{count}" for mid, count in sorted(rcv_by_id.items())
    ) or "none"
    print(f"raw rcv frames  : {rcv_count} ({ids})")
    if intervals:
        print(
            "period          : "
            f"p50={percentile(intervals, 0.50) * 1000:.3f} ms, "
            f"p99={percentile(intervals, 0.99) * 1000:.3f} ms, "
            f"max={max(intervals) * 1000:.3f} ms"
        )
    for mid in MOTOR_IDS:
        rate = bus.status_count[mid] / elapsed
        age = "none"
        if bus.status_time[mid] > 0:
            age = f"{(time.perf_counter() - bus.status_time[mid]) * 1000:.1f} ms"
        print(f"motor {mid} feedback : {rate:.1f} Hz, latest age={age}")


def main():
    parser = argparse.ArgumentParser(description="Dual HighTorque motor 1 kHz loop test")
    parser.add_argument("--live", action="store_true", help="use the real serial adapter")
    parser.add_argument("--port", default="COM7", help="adapter COM port")
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--loop-hz", type=float, default=1000.0)
    parser.add_argument("--status-hz", type=float, default=200.0, help="query rate per motor")
    parser.add_argument("--target1-rps", type=float, default=0.0)
    parser.add_argument("--target2-rps", type=float, default=0.0)
    parser.add_argument("--kp", type=float, default=0.5)
    parser.add_argument("--max-rps", type=float, default=0.2)
    parser.add_argument("--torque-limit", type=int, default=300)
    parser.add_argument("--enable", action="store_true", help="enable both motors")
    parser.add_argument("--allow-motion", action="store_true", help="allow nonzero live targets")
    args = parser.parse_args()

    if args.loop_hz <= 0 or args.status_hz < 0 or args.duration <= 0:
        parser.error("duration and loop-hz must be positive; status-hz cannot be negative")

    moving = abs(args.target1_rps) > 1e-12 or abs(args.target2_rps) > 1e-12
    if args.live and moving:
        if not args.enable:
            parser.error("nonzero live target requires --enable")
        if not args.allow_motion:
            parser.error("nonzero live target requires --allow-motion")

    if args.live:
        print(f"LIVE mode: opening {args.port}")
        bus = HighTorqueBus(args.port)
    else:
        print("SIMULATION mode: no serial port and no motor access")
        bus = SimBus()

    try:
        if args.enable:
            bus.send_batch([(mid, enable_cmd()) for mid in MOTOR_IDS])
            if args.live and not bus.wait_for_acks(2):
                raise RuntimeError("both motors did not acknowledge enable")

        print(f"Running {args.loop_hz:.0f} Hz host loop for {args.duration:.1f} s")
        print(f"status query rate: {args.status_hz:.1f} Hz per motor")
        run_loop(bus, args)
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        try:
            bus.send_batch([(mid, velocity_cmd(0.0, 0)) for mid in MOTOR_IDS])
            bus.send_batch([(mid, stop_cmd()) for mid in MOTOR_IDS])
        except Exception as exc:
            print(f"shutdown warning: {exc}")
        bus.close()


if __name__ == "__main__":
    main()
