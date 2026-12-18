#!/usr/bin/env python3
"""
coinft_diag.py - find out WHERE CoinFT stream bytes are being lost.

visiontactile.py showed ~197 Hz with drops where the sensor's 360 Hz maximum
was expected. That could be (a) bytes lost on the wire / in the bridge, (b) the
host stalling and overflowing a buffer, (c) the parser losing sync, or (d) the
sensor simply configured below 360 Hz. This script separates those by capturing
the raw byte stream with a drain-everything loop (no per-frame parsing there),
then analysing the capture offline.

Usage
-----
  python coinft_diag.py                    # auto-detect port, 10 s capture
  python coinft_diag.py --port COM7 --seconds 20

How to read the report
----------------------
  raw byte rate   ~9,360 B/s  -> the sensor IS sending at its 360 Hz max;
                                 any loss you see in visiontactile.py is
                                 host/parser side (fixable in software).
                  much lower  -> bytes never reached the OS. Either the
                                 sensor is configured below 360 Hz (junk will
                                 be ~0) or bytes are dying between the PSoC
                                 and the driver (junk will be high): wiring,
                                 bridge FIFO overflow, framing errors.
  junk bytes      near zero   -> stream is clean, just slower/burstier than
                                 assumed.
                  high        -> corruption/loss mid-stream -> look at the
                                 TP9/TP10 leads, grounding, and baud error.
  read stalls     >20 ms gaps in this tight loop mean the DATA arrived in
                  bursts that far apart (this loop never blocks when bytes
                  are available). Frequent 100+ ms gaps point at the sensor
                  pausing or the bridge starving, not at Python.
"""

import argparse
import statistics
import sys
import time

import serial

BAUD = 1_000_000
START_BYTE = 0x02
END_BYTE = 0x03
FRAME = 26                     # 0x02 + 12x uint16 + 0x03
NOMINAL_RATE = 9_360           # B/s at the CoinFT's 360 Hz max transmit rate


def autodetect():
    try:
        from visiontactile import find_ports
    except ImportError:
        return None
    return find_ports()[1]


def capture(port, seconds):
    ser = serial.Serial(port, BAUD, timeout=0.05)
    try:
        ser.set_buffer_size(rx_size=1 << 20)   # Windows: room for ~40 s of stream
    except Exception:
        pass

    ser.write(b"i")
    time.sleep(0.1)
    ser.reset_input_buffer()
    ser.write(b"q")
    time.sleep(0.05)
    raw = ser.read(1)
    if not raw:
        sys.exit(f"{port}: no reply to 'q' - is this the CoinFT port? "
                 "(visiontactile.py list will tell you)")
    print(f"{port}: 'q' -> packet size {raw[0]}, capturing {seconds:.0f}s of "
          "raw stream...")

    ser.reset_input_buffer()
    ser.write(b"s")

    chunks = []                # (perf_counter timestamp, bytes)
    t0 = time.perf_counter()
    deadline = t0 + seconds
    while time.perf_counter() < deadline:
        n = ser.in_waiting
        data = ser.read(n if n else 1)   # never parse here - just drain
        if data:
            chunks.append((time.perf_counter(), data))
    t1 = time.perf_counter()

    ser.write(b"i")
    ser.close()
    return chunks, t1 - t0


def analyse(chunks, dur):
    if not chunks:
        sys.exit("No bytes arrived at all. The sensor never started streaming "
                 "('s' lost?), or TX from the sensor is disconnected.")

    buf = b"".join(d for _, d in chunks)
    total = len(buf)
    rate = total / dur

    # Offline frame scan: how much of the capture is well-formed frames vs
    # junk that forces a resync. Junk here == bytes lost/corrupted upstream.
    frames = junk = 0
    i = 0
    while i + FRAME <= total:
        if buf[i] == START_BYTE and buf[i + FRAME - 1] == END_BYTE:
            frames += 1
            i += FRAME
        else:
            junk += 1
            i += 1
    junk += total - i          # unscannable tail

    times = [t for t, _ in chunks]
    gaps = [b - a for a, b in zip(times, times[1:])]
    sizes = [len(d) for _, d in chunks]

    print(f"\n--- capture: {total} bytes in {dur:.2f}s ---")
    print(f"raw byte rate    : {rate:,.0f} B/s   "
          f"(360 Hz stream = ~{NOMINAL_RATE:,} B/s -> "
          f"{100 * rate / NOMINAL_RATE:.0f}% of nominal)")
    print(f"implied frames   : {rate / FRAME:.0f} Hz from raw bytes")
    print(f"offline scan     : {frames} clean frames ({frames / dur:.0f} Hz), "
          f"{junk} junk bytes ({100 * junk / total:.1f}% of capture)")

    if gaps:
        stalls = [g for g in gaps if g > 0.020]
        print(f"read chunks      : {len(sizes)}, median {statistics.median(sizes):.0f} B, "
              f"max {max(sizes)} B")
        print(f"inter-chunk gaps : median {1e3 * statistics.median(gaps):.1f} ms, "
              f"max {1e3 * max(gaps):.0f} ms, "
              f"{len(stalls)} gaps over 20 ms")

    print("\n--- verdict hints ---")
    if rate >= 0.85 * NOMINAL_RATE and junk / total < 0.02:
        print("Bytes arrive fast and clean. The loss you saw in "
              "visiontactile.py is host-side (parser/read pattern) - a "
              "bulk-drain reader will fix it.")
    elif junk / total < 0.02:
        print("Stream is CLEAN, just below the 360 Hz max. The sensor is "
              "simply streaming at this rate - nothing is being lost. Check "
              "the CoinFT firmware's configured interrogation rate.")
    else:
        print("Bytes are being lost/corrupted BEFORE Python: suspect the "
              "TP9/TP10 leads at 1 Mbaud (shorten them, add ground return, "
              "or drop the sensor baud), bridge FIFO overflow, or sensor "
              "power dips. Re-run with the TP9->TP10 loopback jumper and a "
              "PC-side blast of test data to isolate the board path.")
    if gaps and max(gaps) > 0.100:
        print("Also: 100+ ms silences in a tight drain loop mean the sensor "
              "or bridge went quiet - watch for resets/brownouts.")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("--port", help="CoinFT COM port (default: auto-detect)")
    ap.add_argument("--seconds", type=float, default=10.0)
    args = ap.parse_args()

    port = args.port or autodetect()
    if not port:
        sys.exit("No CoinFT port found - force one with --port COM7")
    chunks, dur = capture(port, args.seconds)
    analyse(chunks, dur)


if __name__ == "__main__":
    main()
