#!/usr/bin/env python3
"""Capture a multi-frame HM0360 Bayer video clip from ESP32-S3 over USB-Serial.

Writes:
  - <out>.avi       Playable uncompressed RGB24 AVI at the measured real-time FPS
  - <out>_grid.png  Contact sheet of frames across the clip
  - <out>.raw       Concatenated raw 8-bit Bayer frames

Usage:
    python tools/hm0360_clip.py COM3 -o vga_clip.avi
"""

import argparse
import re
import struct
import sys
import time
import zlib

HEADER_RE = re.compile(
    r"HM0360_CLIP W=(\d+) H=(\d+) BAYER=([A-Z]+) FRAMES=(\d+) DURATION_MS=(\d+) BYTES_PER_FRAME=(\d+)"
)
FRAME_RE = re.compile(r"HM0360_F (\d+) (\d+) ([0-9a-fA-F]{8})")


def compute_bggr_wb_gains(frames: list[bytes], w: int, h: int) -> tuple[float, float]:
    """Compute clip-wide gray-world (R_gain, B_gain) for BGGR Bayer."""
    sum_b = sum_g = sum_r = 0
    cnt_b = cnt_g = cnt_r = 0
    # Sample every 4th row for speed
    for raw in frames:
        for y in range(0, h, 4):
            row = raw[y * w:(y + 1) * w]
            sum_b += sum(row[0::2])
            sum_g += sum(row[1::2])
            cnt_b += w // 2
            cnt_g += w // 2
            if y + 1 < h:
                row2 = raw[(y + 1) * w:(y + 2) * w]
                sum_g += sum(row2[0::2])
                sum_r += sum(row2[1::2])
                cnt_g += w // 2
                cnt_r += w // 2
    avg_b = sum_b / max(cnt_b, 1)
    avg_g = sum_g / max(cnt_g, 1)
    avg_r = sum_r / max(cnt_r, 1)
    r_gain = avg_g / max(avg_r, 1.0)
    b_gain = avg_g / max(avg_b, 1.0)
    return r_gain, b_gain


def debayer_bggr_fast(raw: bytes, w: int, h: int, r_gain: float, b_gain: float) -> bytes:
    """Fast pure-Python bilinear BGGR debayer with white-balance LUTs -> RGB24."""
    r_lut = bytes(min(255, int(v * r_gain + 0.5)) for v in range(256))
    b_lut = bytes(min(255, int(v * b_gain + 0.5)) for v in range(256))

    # Build padded rows (1-pixel border replicate) to eliminate bounds checks
    rows = [None] * (h + 2)
    for y in range(h):
        row = raw[y * w:(y + 1) * w]
        rows[y + 1] = row[0:1] + row + row[-1:]
    rows[0] = rows[1]
    rows[h + 1] = rows[h]

    out = bytearray(w * h * 3)
    for y in range(h):
        prev_r = rows[y]
        curr_r = rows[y + 1]
        next_r = rows[y + 2]
        base = y * w * 3
        if (y & 1) == 0:
            # Even row: B at even x, G1 at odd x
            for x in range(0, w, 2):
                p = x + 1
                # B pixel at (x, y)
                b = b_lut[curr_r[p]]
                g = (curr_r[p - 1] + curr_r[p + 1] + prev_r[p] + next_r[p]) >> 2
                r = r_lut[(prev_r[p - 1] + prev_r[p + 1] + next_r[p - 1] + next_r[p + 1]) >> 2]
                i = base + x * 3
                out[i] = r
                out[i + 1] = g
                out[i + 2] = b
                # G1 pixel at (x+1, y)
                p2 = p + 1
                b2 = b_lut[(curr_r[p2 - 1] + curr_r[p2 + 1]) >> 1]
                g2 = curr_r[p2]
                r2 = r_lut[(prev_r[p2] + next_r[p2]) >> 1]
                out[i + 3] = r2
                out[i + 4] = g2
                out[i + 5] = b2
        else:
            # Odd row: G2 at even x, R at odd x
            for x in range(0, w, 2):
                p = x + 1
                # G2 pixel at (x, y)
                b = b_lut[(prev_r[p] + next_r[p]) >> 1]
                g = curr_r[p]
                r = r_lut[(curr_r[p - 1] + curr_r[p + 1]) >> 1]
                i = base + x * 3
                out[i] = r
                out[i + 1] = g
                out[i + 2] = b
                # R pixel at (x+1, y)
                p2 = p + 1
                b2 = b_lut[(prev_r[p2 - 1] + prev_r[p2 + 1] + next_r[p2 - 1] + next_r[p2 + 1]) >> 2]
                g2 = (curr_r[p2 - 1] + curr_r[p2 + 1] + prev_r[p2] + next_r[p2]) >> 2
                r2 = r_lut[curr_r[p2]]
                out[i + 3] = r2
                out[i + 4] = g2
                out[i + 5] = b2
    return bytes(out)


def rgb_to_bgr_bottom_up(rgb: bytes, w: int, h: int) -> bytes:
    """Convert top-down RGB24 to bottom-up BGR24 (Windows AVI BI_RGB format)."""
    stride = w * 3
    out = bytearray(stride * h)
    for y in range(h):
        src_off = (h - 1 - y) * stride
        dst_off = y * stride
        row = rgb[src_off:src_off + stride]
        # Swap R and B
        out[dst_off:dst_off + stride:3] = row[2::3]
        out[dst_off + 1:dst_off + stride:3] = row[1::3]
        out[dst_off + 2:dst_off + stride:3] = row[0::3]
    return bytes(out)


def write_avi(path: str, rgb_frames: list[bytes], w: int, h: int, fps: float) -> None:
    """Write a standard uncompressed RGB24 AVI playable in Windows Media Player / VLC."""
    nframes = len(rgb_frames)
    frame_size = w * h * 3
    fps_num = max(1, int(round(fps * 1000)))
    fps_den = 1000
    usec_per_frame = max(1, int(round(1_000_000 / max(fps, 0.1))))

    avih_data = struct.pack(
        "<IIIIIIIIIIIIII",
        usec_per_frame,
        int(frame_size * fps),  # dwMaxBytesPerSec
        0,                      # dwPaddingGranularity
        0x10,                   # AVIF_HASINDEX
        nframes,
        0,                      # dwInitialFrames
        1,                      # dwStreams
        frame_size,
        w,
        h,
        0, 0, 0, 0,
    )
    avih = b"avih" + struct.pack("<I", len(avih_data)) + avih_data

    strh_data = struct.pack(
        "<4s4sIHHIIIIIIIIhhhh",
        b"vids",
        b"DIB ",
        0, 0, 0, 0,
        fps_den,
        fps_num,
        0,
        nframes,
        frame_size,
        0xFFFFFFFF,
        0,
        0, 0, w, h,
    )
    strh = b"strh" + struct.pack("<I", len(strh_data)) + strh_data

    strf_data = struct.pack(
        "<IIIHHIIIIII",
        40,             # biSize
        w,
        h,
        1,              # biPlanes
        24,             # biBitCount
        0,              # BI_RGB
        frame_size,
        0, 0, 0, 0,
    )
    strf = b"strf" + struct.pack("<I", len(strf_data)) + strf_data

    strl_body = b"strl" + strh + strf
    strl = b"LIST" + struct.pack("<I", len(strl_body)) + strl_body

    hdrl_body = b"hdrl" + avih + strl
    hdrl = b"LIST" + struct.pack("<I", len(hdrl_body)) + hdrl_body

    movi_size = 4 + nframes * (8 + frame_size)
    idx1_entries = bytearray()
    offset = 4
    for _ in range(nframes):
        idx1_entries += struct.pack("<4sIII", b"00db", 0x10, offset, frame_size)
        offset += 8 + frame_size
    idx1 = b"idx1" + struct.pack("<I", len(idx1_entries)) + idx1_entries

    riff_size = 4 + len(hdrl) + 8 + movi_size + len(idx1)
    with open(path, "wb") as f:
        f.write(b"RIFF" + struct.pack("<I", riff_size) + b"AVI ")
        f.write(hdrl)
        f.write(b"LIST" + struct.pack("<I", movi_size) + b"movi")
        for rgb in rgb_frames:
            bgr = rgb_to_bgr_bottom_up(rgb, w, h)
            f.write(b"00db" + struct.pack("<I", frame_size))
            f.write(bgr)
        f.write(idx1)


def write_png(path: str, rgb: bytes, w: int, h: int) -> None:
    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    raw = bytearray()
    stride = w * 3
    for y in range(h):
        raw.append(0)
        raw.extend(rgb[y * stride:(y + 1) * stride])
    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(bytes(raw), 6))
    png += chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def write_contact_sheet(path: str, rgb_frames: list[bytes], w: int, h: int, cols: int = 4) -> None:
    """Write a downsampled contact sheet PNG of up to 16 evenly spaced frames."""
    max_tiles = min(len(rgb_frames), 16)
    indices = [int(i * (len(rgb_frames) - 1) / max(max_tiles - 1, 1)) for i in range(max_tiles)]
    scale = 4 if w >= 640 else 2
    tw, th = w // scale, h // scale
    rows = (max_tiles + cols - 1) // cols
    gw, gh = cols * tw, rows * th
    grid = bytearray(gw * gh * 3)

    for idx_i, fi in enumerate(indices):
        rgb = rgb_frames[fi]
        gx = (idx_i % cols) * tw
        gy = (idx_i // cols) * th
        for ty in range(th):
            sy = ty * scale
            src_row = sy * w * 3
            dst_row = ((gy + ty) * gw + gx) * 3
            for tx in range(tw):
                s = src_row + tx * scale * 3
                d = dst_row + tx * 3
                grid[d] = rgb[s]
                grid[d + 1] = rgb[s + 1]
                grid[d + 2] = rgb[s + 2]
    write_png(path, bytes(grid), gw, gh)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port, e.g. COM3")
    parser.add_argument("-o", "--output", default="vga_clip.avi", help="Output AVI path")
    parser.add_argument("--no-wb", action="store_true", help="Disable gray-world white balance")
    parser.add_argument("--timeout", type=float, default=60.0, help="Total timeout in seconds")
    args = parser.parse_args()

    import serial

    ser = serial.Serial(args.port, 115200, timeout=0.2)
    try:
        ser.set_buffer_size(rx_size=4 * 1024 * 1024, tx_size=65536)
    except Exception:
        pass
    ser.dtr = False
    ser.rts = True
    time.sleep(0.1)
    ser.rts = False
    time.sleep(0.05)
    ser.reset_input_buffer()

    print("Reset ESP32-S3; waiting for HM0360_CLIP header (recording ~2s clip)...", flush=True)
    buf = bytearray()
    deadline = time.time() + args.timeout
    header_match = None
    body_start = 0

    reconnected = False
    last_ping = 0.0
    while time.time() < deadline and header_match is None:
        if reconnected and (time.time() - last_ping) >= 0.5:
            try:
                ser.write(b"G")
                ser.flush()
            except Exception:
                pass
            last_ping = time.time()
        try:
            chunk = ser.read(4096)
        except Exception:
            chunk = b""
            # USB PHY was disabled during recording; close and wait for re-enumeration.
            try:
                ser.close()
            except Exception:
                pass
            print("  (USB disconnected during recording; waiting for COM port to re-enumerate...)", flush=True)
            import serial.tools.list_ports
            time.sleep(0.5)
            ser = None
            while time.time() < deadline and ser is None:
                if args.port not in [p.device for p in serial.tools.list_ports.comports()]:
                    time.sleep(0.1)
                    continue
                try:
                    ser = serial.Serial(args.port, 115200, timeout=0.2, write_timeout=0.5)
                    ser.dtr = True
                    ser.rts = False
                    try:
                        ser.set_buffer_size(rx_size=4 * 1024 * 1024, tx_size=65536)
                    except Exception:
                        pass
                    time.sleep(0.25)
                    ser.write(b"G")
                    ser.flush()
                    reconnected = True
                    last_ping = time.time()
                    print(f"  (Reconnected to {args.port}; sent 'G' handshake)", flush=True)
                except Exception:
                    time.sleep(0.15)
            if ser is None:
                break
            continue
        if not chunk:
            continue
        buf.extend(chunk)
        if b"USB_PHY_OFF" in buf:
            logs = buf.decode("utf-8", errors="replace")
            for line in logs.splitlines():
                if any(k in line for k in ("sensor_init", "hm0360", "dvp_spi_lcd", "E (", "W (")):
                    print("  " + line)
            buf.clear()
            try:
                ser.close()
            except Exception:
                pass
            print("  (USB PHY suspended for recording; waiting for COM port to disconnect & re-enumerate...)", flush=True)
            import serial.tools.list_ports
            t_wait_gone = time.time() + 1.5
            while time.time() < t_wait_gone:
                if args.port not in [p.device for p in serial.tools.list_ports.comports()]:
                    break
                time.sleep(0.05)
            time.sleep(0.5)
            ser = None
            while time.time() < deadline and ser is None:
                if args.port not in [p.device for p in serial.tools.list_ports.comports()]:
                    time.sleep(0.1)
                    continue
                try:
                    ser = serial.Serial(args.port, 115200, timeout=0.2, write_timeout=0.5)
                    ser.dtr = True
                    ser.rts = False
                    try:
                        ser.set_buffer_size(rx_size=4 * 1024 * 1024, tx_size=65536)
                    except Exception:
                        pass
                    time.sleep(0.25)
                    ser.write(b"G")
                    ser.flush()
                    reconnected = True
                    last_ping = time.time()
                    print(f"  (Reconnected to {args.port}; sent 'G' handshake)", flush=True)
                except Exception:
                    time.sleep(0.15)
            if ser is None:
                break
            continue
        idx = buf.find(b"HM0360_CLIP W=")
        if idx >= 0:
            nl = buf.find(b"\n", idx)
            if nl >= 0:
                logs = buf[:idx].decode("utf-8", errors="replace")
                for line in logs.splitlines():
                    if any(k in line for k in ("sensor_init", "hm0360", "dvp_spi_lcd", "E (", "W (")):
                        print("  " + line)
                hdr = buf[idx:nl].decode("ascii", errors="replace").strip()
                header_match = HEADER_RE.search(hdr)
                body_start = nl + 1

    if header_match is None:
        if ser is not None:
            ser.close()
        print("Timed out waiting for HM0360_CLIP header.", file=sys.stderr)
        print(buf.decode("utf-8", errors="replace")[-1000:], file=sys.stderr)
        return 1

    w = int(header_match.group(1))
    h = int(header_match.group(2))
    bayer = header_match.group(3)
    nframes = int(header_match.group(4))
    dur_ms = int(header_match.group(5))
    frame_bytes = int(header_match.group(6))
    total_bytes = nframes * frame_bytes
    fps = ((nframes - 1) * 1000.0 / dur_ms) if (dur_ms > 0 and nframes > 1) else 10.0

    print(f"Receiving {nframes} frames ({w}x{h} {bayer}, {dur_ms} ms, {fps:.2f} fps, {total_bytes/1e6:.2f} MB)...", flush=True)
    stream = bytearray(buf[body_start:])
    pos = 0
    frames: list[bytes] = []
    crc_ok = 0
    t_rx0 = time.time()

    def ensure_bytes(need: int) -> bool:
        while len(stream) - pos < need and time.time() < deadline:
            chunk = ser.read(max(4096, min(65536, need - (len(stream) - pos))))
            if chunk:
                stream.extend(chunk)
        return (len(stream) - pos) >= need

    for expected_idx in range(nframes):
        # Find HM0360_F line
        while time.time() < deadline:
            nl = stream.find(b"\n", pos)
            if nl >= 0:
                line = stream[pos:nl].decode("ascii", errors="replace").strip()
                pos = nl + 1
                m = FRAME_RE.search(line)
                if m:
                    fidx = int(m.group(1))
                    flen = int(m.group(2))
                    fcrc = int(m.group(3), 16)
                    break
            else:
                chunk = ser.read(4096)
                if chunk:
                    stream.extend(chunk)
        else:
            print(f"Timed out waiting for frame {expected_idx} header", file=sys.stderr)
            ser.close()
            return 1

        if not ensure_bytes(flen + 1):
            print(f"Short read on frame {fidx}", file=sys.stderr)
            ser.close()
            return 1
        fdata = bytes(stream[pos:pos + flen])
        pos += flen + 1  # skip trailing \n
        calc_crc = zlib.crc32(fdata) & 0xFFFFFFFF
        if calc_crc == fcrc:
            crc_ok += 1
        else:
            print(f"WARNING: frame {fidx} CRC mismatch (got {calc_crc:08x}, expected {fcrc:08x})", file=sys.stderr)
        frames.append(fdata)

    # Read end marker
    ensure_bytes(16)
    end_tail = bytes(stream[pos:])
    ser.close()

    t_rx = time.time() - t_rx0
    print(f"Received {len(frames)}/{nframes} frames ({crc_ok}/{nframes} CRC OK) in {t_rx:.2f} s ({total_bytes / max(t_rx, 1e-3) / 1e3:.1f} KB/s)")
    if b"HM0360_CLIP_END" not in end_tail:
        print("Warning: HM0360_CLIP_END marker not seen", file=sys.stderr)

    stem = args.output.rsplit(".", 1)[0]
    raw_path = stem + ".raw"
    with open(raw_path, "wb") as f:
        for fr in frames:
            f.write(fr)

    if args.no_wb:
        r_gain, b_gain = 1.0, 1.0
    else:
        r_gain, b_gain = compute_bggr_wb_gains(frames, w, h)
    print(f"Debayering {nframes} frames (r_gain={r_gain:.2f}, b_gain={b_gain:.2f})...", flush=True)
    t_db0 = time.time()
    rgb_frames = [debayer_bggr_fast(fr, w, h, r_gain, b_gain) for fr in frames]
    print(f"Debayered in {time.time() - t_db0:.2f} s")

    write_avi(args.output, rgb_frames, w, h, fps)
    grid_path = stem + "_grid.png"
    write_contact_sheet(grid_path, rgb_frames, w, h, cols=4)
    print(f"Wrote {args.output} ({nframes} frames @ {fps:.2f} fps), {grid_path}, and {raw_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
