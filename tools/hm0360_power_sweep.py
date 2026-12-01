#!/usr/bin/env python3
"""Automated HM0360 VGA 20 fps power sweep using Nordic PPK2 + ESP32-S3 bench console.

Connects to:
  - ESP32-S3 power-bench serial console (default COM3)
  - Nordic PPK2 in Ampere Meter mode (default COM4)

Sweeps HM0360 register knobs live, verifies FPS and all-8-bit image health,
and reports average/min/max current and power for each configuration.
"""

import argparse
import struct
import sys
import time
import zlib

import serial
from ppk2_api.ppk2_api import PPK2_API


def ppk2_open(port: str, vdd_mv: int) -> PPK2_API:
    ppk2 = PPK2_API(port, timeout=0.5)
    for _ in range(2):
        ppk2.stop_measuring()
        time.sleep(0.1)
        ppk2.ser.reset_input_buffer()
        while ppk2.ser.in_waiting:
            ppk2.ser.read(ppk2.ser.in_waiting)
            time.sleep(0.05)
    ppk2.get_modifiers()
    ppk2.use_ampere_meter()
    ppk2.set_source_voltage(vdd_mv)
    ppk2.toggle_DUT_power("ON")
    time.sleep(0.2)
    return ppk2


def ppk2_sample(ppk2: PPK2_API, duration_s: float) -> list[float]:
    ppk2.start_measuring()
    time.sleep(0.05)
    # discard first transient packet
    _ = ppk2.get_data()
    samples: list[float] = []
    t0 = time.time()
    while time.time() - t0 < duration_s:
        d = ppk2.get_data()
        if d:
            vals, _ = ppk2.get_samples(d)
            samples.extend(vals)
        time.sleep(0.005)
    ppk2.stop_measuring()
    time.sleep(0.12)
    while ppk2.ser.in_waiting:
        ppk2.ser.read(ppk2.ser.in_waiting)
        time.sleep(0.02)
    return samples


def esp_cmd(ser: serial.Serial, cmd: str, timeout: float = 2.0) -> str:
    ser.reset_input_buffer()
    ser.write((cmd.strip() + "\n").encode("ascii"))
    ser.flush()
    deadline = time.time() + timeout
    buf = bytearray()
    while time.time() < deadline:
        c = ser.read(256)
        if c:
            buf.extend(c)
            if b"\n" in buf:
                for line in buf.decode("utf-8", "replace").splitlines():
                    s = line.strip()
                    if s.startswith(("OK ", "ERR ", "STAT ", "PONG")):
                        return s
        else:
            time.sleep(0.01)
    return buf.decode("utf-8", "replace").strip()


def apply_regs(ser: serial.Serial, regs: list[tuple[int, int]], update: bool = True) -> None:
    for r, v in regs:
        resp = esp_cmd(ser, f"W {r:04x} {v:02x}")
        if not resp.startswith("OK"):
            print(f"  [warn] W {r:04x}={v:02x} -> {resp}")
    if update:
        esp_cmd(ser, "U")


def write_waveform_png(path: str, traces: list[tuple[str, list[float], tuple[int, int, int]]], max_ua: float) -> None:
    """Render a clean multi-trace current-vs-time PNG (first 120 ms, downsampled to 800 px)."""
    W, H = 840, 320
    pad_l, pad_r, pad_t, pad_b = 60, 20, 20, 35
    pw, ph = W - pad_l - pad_r, H - pad_t - pad_b
    img = bytearray([20, 22, 26] * (W * H))

    def set_px(x: int, y: int, c: tuple[int, int, int]) -> None:
        if 0 <= x < W and 0 <= y < H:
            i = (y * W + x) * 3
            img[i], img[i + 1], img[i + 2] = c

    # Grid lines (5 horizontal, 6 vertical)
    for k in range(6):
        gy = pad_t + int(ph * k / 5)
        for x in range(pad_l, pad_l + pw):
            set_px(x, gy, (48, 52, 60))
    for k in range(7):
        gx = pad_l + int(pw * k / 6)
        for y in range(pad_t, pad_t + ph):
            set_px(gx, y, (48, 52, 60))

    # Plot 120 ms (~12000 samples @ 100 kSPS)
    n_show = 12000
    for _, samples, color in traces:
        if len(samples) < 10:
            continue
        seg = samples[:min(len(samples), n_show)]
        prev_y = None
        for px in range(pw):
            i0 = int(px * len(seg) / pw)
            i1 = max(i0 + 1, int((px + 1) * len(seg) / pw))
            val = sum(seg[i0:i1]) / (i1 - i0)
            frac = max(0.0, min(1.0, val / max(max_ua, 1.0)))
            py = pad_t + ph - 1 - int(frac * (ph - 1))
            if prev_y is not None:
                y_lo, y_hi = min(prev_y, py), max(prev_y, py)
                for yy in range(y_lo, y_hi + 1):
                    set_px(pad_l + px, yy, color)
                    set_px(pad_l + px, yy + 1, color)
            else:
                set_px(pad_l + px, py, color)
            prev_y = py

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    raw = bytearray()
    for y in range(H):
        raw.append(0)
        raw.extend(img[y * W * 3:(y + 1) * W * 3])
    png = b"\x89PNG\r\n\x1a\n"
    png += chunk(b"IHDR", struct.pack(">IIBBBBB", W, H, 8, 2, 0, 0, 0))
    png += chunk(b"IDAT", zlib.compress(bytes(raw), 6))
    png += chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--esp", default="COM3")
    ap.add_argument("--ppk2", default="COM4")
    ap.add_argument("--vdd-mv", type=int, default=2800, help="Measured rail voltage in mV")
    ap.add_argument("--sample-s", type=float, default=1.2, help="PPK2 sample duration per step")
    args = ap.parse_args()

    ppk2 = ppk2_open(args.ppk2, args.vdd_mv)
    ser = serial.Serial(args.esp, 115200, timeout=0.1, write_timeout=2.0)
    ser.dtr = False
    ser.rts = True
    time.sleep(0.1)
    ser.rts = False

    # Wait for BENCH_READY
    deadline = time.time() + 8.0
    buf = bytearray()
    ready = False
    while time.time() < deadline:
        c = ser.read(512)
        if c:
            buf.extend(c)
            if b"BENCH_READY" in buf:
                ready = True
                break
        time.sleep(0.02)
    if not ready:
        # Try pinging in case board was already running
        if esp_cmd(ser, "P", timeout=1.0).startswith("PONG"):
            ready = True
    if not ready:
        print("ESP32-S3 did not report BENCH_READY:", buf.decode("utf-8", "replace"), flush=True)
        ser.close()
        return 1

    # Give AE ~1.0s to converge
    time.sleep(1.0)

    # Restore baseline helper registers
    baseline = [
        (0x0100, 0x01),
        (0x311A, 0x31),
        (0x310E, 0x7F),
        (0x310F, 0x3F),
        (0x3110, 0x47),
        (0x30A5, 0x04),
        (0x309E, 0x05),
        (0x1014, 0x0C),
        (0x2080, 0x6A),
        (0x3026, 0x03),
    ]

    tests: list[tuple[str, list[tuple[int, int]]]] = [
        ("1. Baseline (slew=7, PCLKO cont, LDO off)", baseline),
        ("2. Internal LDO ON (0x311A=0x30, verify fix)", baseline + [(0x311A, 0x30)]),
        ("3. Pad slew=3 (medium: 310E=37 310F=1B 3110=43)", baseline + [(0x310E, 0x37), (0x310F, 0x1B), (0x3110, 0x43)]),
        ("4. Pad slew=1 (low:    310E=13 310F=09 3110=41)", baseline + [(0x310E, 0x13), (0x310F, 0x09), (0x3110, 0x41)]),
        ("5. Pad slew=0 (min:    310E=01 310F=00 3110=40)", baseline + [(0x310E, 0x01), (0x310F, 0x00), (0x3110, 0x40)]),
        ("6. PCLKO line-gated (30A5=01, 309E=02)", baseline + [(0x30A5, 0x01), (0x309E, 0x02)]),
        ("7. PCLKO frame-gated (30A5=01, 309E=01)", baseline + [(0x30A5, 0x01), (0x309E, 0x01)]),
        ("8. Blanking driven-0 (310E=7E, 3110=C7)", baseline + [(0x310E, 0x7E), (0x3110, 0xC7)]),
        ("9. MD off + Premeter off (2080=00, 3026=00)", baseline + [(0x2080, 0x00), (0x3026, 0x00)]),
        ("10. Combo: slew=0 + line-gated + MD/PM off", baseline + [(0x310E, 0x01), (0x310F, 0x00), (0x3110, 0x40), (0x30A5, 0x01), (0x309E, 0x02), (0x2080, 0x00), (0x3026, 0x00)]),
        ("11. Combo: slew=1 + line-gated + MD/PM off", baseline + [(0x310E, 0x13), (0x310F, 0x09), (0x3110, 0x41), (0x30A5, 0x01), (0x309E, 0x02), (0x2080, 0x00), (0x3026, 0x00)]),
        ("12. SW Standby (0x0100=0x00, reference)", baseline + [(0x0100, 0x00)]),
    ]

    print(f"{'Configuration':<48} | {'Avg uA':>8} | {'mW':>6} | {'Min uA':>7} | {'Max uA':>8} | ESP32 Status")
    print("-" * 125)

    saved_traces = {}
    for name, regs in tests:
        apply_regs(ser, regs, update=True)
        time.sleep(0.25)
        samples = ppk2_sample(ppk2, args.sample_s)
        stat = esp_cmd(ser, "S", timeout=2.5)
        if samples:
            avg_ua = sum(samples) / len(samples)
            lo_ua = min(samples)
            hi_ua = max(samples)
            mw = (avg_ua * 1e-6) * (args.vdd_mv * 1e-3) * 1000.0
        else:
            avg_ua = lo_ua = hi_ua = mw = 0.0
        print(f"{name:<48} | {avg_ua:8.1f} | {mw:6.2f} | {lo_ua:7.1f} | {hi_ua:8.1f} | {stat}", flush=True)
        if name.startswith(("1. ", "10. ", "11. ")):
            saved_traces[name] = samples

    # Restore baseline before exit
    apply_regs(ser, baseline, update=True)
    ser.close()

    traces = []
    if "1. Baseline (slew=7, PCLKO cont, LDO off)" in saved_traces:
        traces.append(("Baseline", saved_traces["1. Baseline (slew=7, PCLKO cont, LDO off)"], (255, 110, 90)))
    if "10. Combo: slew=0 + line-gated + MD/PM off" in saved_traces:
        traces.append(("Combo slew=0", saved_traces["10. Combo: slew=0 + line-gated + MD/PM off"], (80, 220, 140)))
    if traces:
        max_ua = max(max(s[:12000]) for _, s, _ in traces) * 1.05
        write_waveform_png(r"c:\Users\bradf\ov3660\power_sweep.png", traces, max_ua)
        print(f"\nSaved 120ms current waveform comparison to power_sweep.png (red=baseline, green=combo, y_max={max_ua:.0f} uA)")

    return 0


if __name__ == "__main__":
    sys.exit(main())
