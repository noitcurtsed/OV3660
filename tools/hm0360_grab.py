#!/usr/bin/env python3
"""Read one HM0360 Bayer frame from the ESP32 console and write a PPM.

Close idf.py monitor first. The firmware dumps one frame per boot; this script
pulses RTS/DTR to reset, then waits for the header. If open alone does not
reset USB Serial/JTAG, press the board RESET button while it is waiting.

    python tools/hm0360_grab.py COM5 -o frame.ppm
    python tools/hm0360_grab.py COM5 --bayer RGGB

The Bayer flag overrides the pattern named in the frame header. BGGR matches a
HM0360-AWA with mirror and flip left off (first pixel is blue). A raw copy is
written next to the PPM so the pattern can be tried again without recapturing.
"""

import argparse
import re
import sys
import time

HEADER_RE = re.compile(
    r"HM0360 W=(\d+) H=(\d+) BAYER=([A-Z]+) BYTES=(\d+)"
)
PATTERNS = ("BGGR", "RGGB", "GRBG", "GBRG")


def debayer(raw: bytes, width: int, height: int, pattern: str) -> bytes:
    """Bilinear demosaic. pattern is the 2x2 Bayer phase, row-major from (0, 0)."""
    if pattern not in PATTERNS:
        raise ValueError(f"unknown Bayer pattern {pattern}")
    phase = {
        (0, 0): pattern[0],
        (0, 1): pattern[1],
        (1, 0): pattern[2],
        (1, 1): pattern[3],
    }

    def at(x: int, y: int) -> int:
        if x < 0:
            x = 0
        elif x >= width:
            x = width - 1
        if y < 0:
            y = 0
        elif y >= height:
            y = height - 1
        return raw[y * width + x]

    out = bytearray(width * height * 3)
    for y in range(height):
        for x in range(width):
            channel = phase[(y & 1, x & 1)]
            if channel == "G":
                g = at(x, y)
                horizontal = phase[(y & 1, (x + 1) & 1)]
                if horizontal == "R":
                    r = (at(x - 1, y) + at(x + 1, y)) // 2
                    b = (at(x, y - 1) + at(x, y + 1)) // 2
                else:
                    b = (at(x - 1, y) + at(x + 1, y)) // 2
                    r = (at(x, y - 1) + at(x, y + 1)) // 2
            elif channel == "R":
                r = at(x, y)
                g = (at(x - 1, y) + at(x + 1, y) + at(x, y - 1) + at(x, y + 1)) // 4
                b = (at(x - 1, y - 1) + at(x + 1, y - 1) + at(x - 1, y + 1) + at(x + 1, y + 1)) // 4
            else:
                b = at(x, y)
                g = (at(x - 1, y) + at(x + 1, y) + at(x, y - 1) + at(x, y + 1)) // 4
                r = (at(x - 1, y - 1) + at(x + 1, y - 1) + at(x - 1, y + 1) + at(x + 1, y + 1)) // 4
            i = (y * width + x) * 3
            out[i] = r
            out[i + 1] = g
            out[i + 2] = b
    return bytes(out)


def write_ppm(path: str, rgb: bytes, width: int, height: int) -> None:
    header = f"P6\n{width} {height}\n255\n".encode("ascii")
    with open(path, "wb") as f:
        f.write(header)
        f.write(rgb)


def read_exact(ser, nbytes: int, deadline: float) -> bytes:
    data = bytearray()
    while len(data) < nbytes:
        if time.time() > deadline:
            break
        chunk = ser.read(nbytes - len(data))
        if chunk:
            data += chunk
    return bytes(data)


def hard_reset(ser) -> None:
    """Pulse EN via RTS/DTR so the one-shot frame dump runs again.

    USB Serial/JTAG on ESP32-S3 often does not reset on open alone. If this
    still leaves the board idle, press the board RESET button while waiting.
    """
    try:
        ser.dtr = False
        ser.rts = True  # EN low
        time.sleep(0.1)
        ser.rts = False  # EN high, run
        time.sleep(0.05)
        ser.reset_input_buffer()
    except Exception as exc:
        print(f"warning: could not toggle RTS/DTR ({exc}); press RESET", file=sys.stderr)


def capture(port, baud, timeout, pattern_override, output):
    try:
        import serial
    except ImportError:
        print("pyserial is required: pip install pyserial", file=sys.stderr)
        return 1

    deadline = time.time() + timeout
    header = None
    with serial.Serial(port, baud, timeout=0.2) as ser:
        hard_reset(ser)
        print("waiting for HM0360 frame header (press RESET if this stalls)...",
              flush=True)
        buf = bytearray()
        while time.time() < deadline and header is None:
            byte = ser.read(1)
            if not byte:
                continue
            if byte == b"\n":
                line = buf.decode("ascii", "replace").strip("\r")
                buf.clear()
                match = HEADER_RE.search(line)
                if match:
                    header = match
                    break
            else:
                buf += byte
                if len(buf) > 512:
                    buf.clear()

        if header is None:
            print("timed out waiting for an HM0360 frame header", file=sys.stderr)
            print("close idf.py monitor, rerun this script, and press RESET once",
                  file=sys.stderr)
            return 1

        width = int(header.group(1))
        height = int(header.group(2))
        pattern = pattern_override or header.group(3)
        nbytes = int(header.group(4))
        if pattern not in PATTERNS:
            print(f"unsupported Bayer pattern {pattern}", file=sys.stderr)
            return 1
        if nbytes != width * height:
            print(f"header size {nbytes} does not match {width}x{height}", file=sys.stderr)
            return 1

        raw = read_exact(ser, nbytes, deadline)
        if len(raw) != nbytes:
            print(f"short frame: got {len(raw)} of {nbytes} bytes", file=sys.stderr)
            return 1

        ser.timeout = 1
        tail = ser.read(32)
        if b"HM0360_END" not in tail:
            print("warning: HM0360_END not seen after the frame", file=sys.stderr)

    raw_path = output.rsplit(".", 1)[0] + ".raw"
    with open(raw_path, "wb") as f:
        f.write(raw)
    rgb = debayer(raw, width, height, pattern)
    write_ppm(output, rgb, width, height)
    print(f"wrote {output} ({width}x{height} {pattern}) and {raw_path}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port, for example COM5")
    parser.add_argument("-o", "--output", default="hm0360.ppm", help="PPM path to write")
    parser.add_argument("--bayer", choices=PATTERNS, default=None,
                        help="Override the Bayer phase from the frame header")
    parser.add_argument("--baud", type=int, default=115200,
                        help="UART baud. USB Serial/JTAG ignores this.")
    parser.add_argument("--timeout", type=float, default=30,
                        help="Seconds to wait for the frame after open")
    args = parser.parse_args()
    return capture(args.port, args.baud, args.timeout, args.bayer, args.output)


if __name__ == "__main__":
    sys.exit(main())
