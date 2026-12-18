"""简单扫描 HighTorque 电机 ID，只发送状态查询，不会使电机运动。"""

import argparse
import time

import serial


def read_lines(ser, buf):
    """读取当前收到的完整行，返回 (新缓冲区, 行列表)。"""
    if ser.in_waiting:
        buf += ser.read(ser.in_waiting)
    lines = []
    while b"\n" in buf:
        line, buf = buf.split(b"\n", 1)
        lines.append(line.decode("ascii", errors="replace").strip())
    return buf, lines


def main():
    p = argparse.ArgumentParser(description="Scan HighTorque motor IDs")
    p.add_argument("--port", required=True, help="例如 COM7")
    p.add_argument("--first-id", type=int, default=1)
    p.add_argument("--last-id", type=int, default=126)
    p.add_argument("--wait", type=float, default=0.05, help="每个 ID 等待秒数")
    a = p.parse_args()
    if not (1 <= a.first_id <= a.last_id <= 126):
        p.error("ID 范围必须是 1..126")

    try:
        ser = serial.Serial(a.port, 115200, timeout=0, write_timeout=0.5)
    except serial.SerialException as exc:
        print(f"无法打开 {a.port}: {exc}")
        return 2

    buf = b""
    found = set()
    print(f"扫描 {a.port}，ID {a.first_id}..{a.last_id}")
    print("只发送 0x17 0x01 状态查询，不会使电机运动。")
    try:
        for motor_id in range(a.first_id, a.last_id + 1):
            # 查询帧：目标 ID 在低字节；bf 表示经典 CAN 格式。
            ser.reset_input_buffer()
            buf = b""
            ser.write(f"can ext {0x8000 | motor_id:X} 1701 bf\n".encode("ascii"))
            end = time.perf_counter() + a.wait
            while time.perf_counter() < end:
                buf, lines = read_lines(ser, buf)
                for line in lines:
                    parts = line.split()
                    if len(parts) < 3 or parts[0].lower() != "rcv":
                        continue
                    try:
                        response_id = (int(parts[1], 16) >> 8) & 0x7F
                        data = bytes.fromhex(parts[2])
                    except (ValueError, IndexError):
                        continue
                    if response_id == motor_id and data[:2] == b"\x27\x01":
                        if motor_id not in found:
                            found.add(motor_id)
                            print(f"找到电机 ID = {motor_id}")
                time.sleep(0.001)
    except KeyboardInterrupt:
        print("\n已停止扫描。")
    finally:
        ser.close()

    print("扫描结果:", ", ".join(map(str, sorted(found))) if found else "未找到")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
