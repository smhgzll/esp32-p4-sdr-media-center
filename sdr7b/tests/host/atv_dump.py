#!/usr/bin/env python3
"""Fetch a raw IQ recording of the board's TV receiver over the USB-UART.

    python3 atv_dump.py /dev/ttyACM0 capture.cu8 [milliseconds] [baud]

Start the TV receiver first (TV tab START, or console `atv start`). The board
captures CU8 IQ into PSRAM, prints "BINDUMP <bytes> <baud> atv <rate> <centre>
<offset>", switches its console UART to <baud> (default 3 Mbit/s), sends the
samples plus a CRC-32, and returns to 115200. A .txt file with the sample rate
and tuner frequency is written next to the capture. Decode it on the PC with
    ./atv_tool decode capture.cu8 --rate <rate> --offset <offset> --out frames
"""
import sys
import time
import zlib

import serial


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    port, out = sys.argv[1], sys.argv[2]
    ms = int(sys.argv[3]) if len(sys.argv) > 3 else 250
    baud = int(sys.argv[4]) if len(sys.argv) > 4 else 3000000

    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = 0.5
    s.dtr = False  # do not reset the board
    s.rts = False
    s.open()
    s.reset_input_buffer()
    s.write(b"\r")
    time.sleep(0.2)
    s.reset_input_buffer()
    s.write(f"atv dump {ms} {baud}\r".encode())

    hdr = None
    t_end = time.time() + 30
    while time.time() < t_end:
        line = s.readline().decode(errors="replace").strip()
        if "BINDUMP" in line:
            hdr = line[line.index("BINDUMP"):].split()
            break
        if line:
            print("board:", line)
    if not hdr or len(hdr) < 7 or hdr[3] != "atv":
        print("no BINDUMP header - is the TV receiver running?")
        return 1
    n, b = int(hdr[1]), int(hdr[2])
    rate, center, offset = int(hdr[4]), int(hdr[5]), int(hdr[6])
    print(f"receiving {n} bytes ({n / 2 / rate * 1000:.0f} ms at {rate} S/s, tuner {center / 1e6:.4f} MHz) at {b} baud")
    time.sleep(0.25)  # board switches after ~100 ms and starts sending after ~500 ms
    s.baudrate = b
    s.reset_input_buffer()
    s.timeout = 2.0
    buf = bytearray()
    t0 = time.time()
    while len(buf) < n + 4:
        chunk = s.read(n + 4 - len(buf))
        if not chunk:
            break
        buf += chunk
    dt = time.time() - t0
    s.baudrate = 115200
    time.sleep(0.5)
    tail = s.read(4096).decode(errors="replace").strip()
    s.close()
    if len(buf) < n + 4:
        print(f"short read: {len(buf)} of {n + 4} bytes")
        return 1
    crc = int.from_bytes(buf[n:n + 4], "little")
    ok = zlib.crc32(bytes(buf[:n])) == crc
    with open(out, "wb") as f:
        f.write(buf[:n])
    with open(out + ".txt", "w") as f:
        f.write(f"format cu8\nsample_rate {rate}\ncenter_hz {center}\npicture_offset_hz {offset}\n")
    print(f"{out}: {n} bytes in {dt:.1f} s, CRC {'OK' if ok else 'MISMATCH'}")
    if tail:
        print("board:", tail.splitlines()[-1])
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
