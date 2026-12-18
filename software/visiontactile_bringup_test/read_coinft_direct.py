#!/usr/bin/env python3
"""
read_coinft_direct.py — talk to a bare CoinFT over a USB-UART bridge.

No integration board, no Teensy: just an FTDI (3.3 V!) adapter wired to the
sensor's UART pins (adapter TX->sensor RX, adapter RX->sensor TX, GND, 3V3).
The adapter shows up as a COM port; this script speaks the CoinFT's native
PSoC protocol directly.

Protocol (1 Mbaud, 8N1):
    b'i' -> idle/stop        b't' -> tare
    b's' -> start streaming   b'q' -> query, returns 1 byte = packet_size+1
    stream frame:  0x02  + 24 data bytes (12x uint16 LE)  + 0x03
    -> 12 raw capacitance counts (0..65535), NOT forces.

Usage:  python read_coinft_direct.py COM6
Requires: pyserial   (pip install pyserial)
"""
import sys
import time
import serial

BAUD = 1_000_000   # CoinFT PSoC native rate


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM6"
    ser = serial.Serial(port, BAUD, timeout=0.1)

    # 1. Make sure it's idle, then ask how big a packet is.
    ser.write(b"i"); time.sleep(0.1); ser.reset_input_buffer()
    ser.write(b"q"); time.sleep(0.02)
    p_raw = ser.read(1)
    if not p_raw:
        sys.exit("No response to 'q' - check wiring, 3.3 V power, baud, TX/RX swap.")
    packet_size = p_raw[0] - 1            # 25: 24 data bytes + 1 end byte
    num_ch = (packet_size - 1) // 2       # 12 channels
    print(f"CoinFT ready on {port}: {num_ch} channels, packet_size={packet_size}")

    # 2. Optional: zero the sensor.  ser.write(b"t"); time.sleep(0.1)

    # 3. Start streaming and print a few samples.
    ser.reset_input_buffer()
    ser.write(b"s")
    print("Streaming (Ctrl+C to stop)...")
    try:
        while True:
            if ser.read(1) != b"\x02":            # wait for start byte
                continue
            data = ser.read(packet_size)          # 24 data bytes + 0x03
            if len(data) != packet_size or data[-1] != 0x03:
                print("  (bad frame - dropped)")
                continue
            # 12 little-endian uint16 raw capacitance counts
            ch = [data[i] + 256 * data[i + 1] for i in range(0, packet_size - 1, 2)]
            print("  " + " ".join(f"{v:5d}" for v in ch))
    except KeyboardInterrupt:
        pass
    finally:
        ser.write(b"i")                            # stop the sensor
        ser.close()
        print("\nStopped.")


if __name__ == "__main__":
    main()
