# HM0360 VGA 20 fps Power Optimization Report

**Date:** December 1, 2026  
**Sensor:** Himax HM0360 (Bayer RGB, 640×480 VGA, 8-bit parallel DVP)  
**Host / Test Platform:** ESP32-S3 (8 MB octal PSRAM, ESP-IDF v5.5.4)  
**Power Supplies:** External triple supply — `AVDD = 2.8 V`, `IOVDD = 2.8 V`, `DVDD = 1.2 V`  
**Measurement Instrument:** Nordic Semiconductor Power Profiler Kit II (PPK2), 100 kSPS, Ampere Meter mode (in series per rail)

---

## 1. Executive Summary

We profiled all three HM0360 supply rails (`IOVDD`, `AVDD`, `DVDD`) individually at **VGA 640×480 @ 20 fps** using an automated ESP32-S3 + PPK2 register/clock sweep.

By eliminating internal LDO back-leakage, minimizing DVP I/O switching energy, dividing internal I2C clock, and switching from slow continuous readout (`8 MHz` XCLK, 90% active duty) to fast burst readout with long vertical blanking (`16 MHz` XCLK, 45% active duty), we cut **total HM0360 sensor power by 53% — from `22.05 mW` down to `10.35 mW`** — with **zero image degradation**, full `50 ms` low-light exposure headroom, converged AE, and 2× less rolling-shutter skew.

| Configuration (VGA 640×480 @ ~20 fps) | `IOVDD` (`2.8 V`) | `AVDD` (`2.8 V`) | `DVDD` (`1.2 V`) | **Total Power** | Savings vs. Baseline | Image Quality / Notes |
|---|---:|---:|---:|---:|---:|---|
| **Unoptimized baseline** (`8 MHz`, LDO ON, `slew=7`, PCLKO cont.) | `12.53 mW` (`4,475 µA`) | `6.29 mW` (`2,246 µA`) | `3.23 mW` (`2,689 µA`) | **`22.05 mW`** | — | Internal LDO fights external 1.2 V DVDD |
| **`8 MHz` + `IOVDD` / `CLK_I2C` tuning** (LDO off, `slew=0`, line-gated) | `3.82 mW` (`1,365 µA`) | `6.29 mW` (`2,246 µA`) | `3.13 mW` (`2,605 µA`) | **`13.24 mW`** | `-40.0%` (`-8.81 mW`) | Full 50 ms exp, 90% readout duty |
| **Baked-in optimum: `16 MHz` Cont. + Long V-blank** (`FL=1042`, `0x0300=0x38`) | **`3.82 mW`** (`1,365 µA`) | **`2.96 mW`** (`1,059 µA`) | **`3.57 mW`** (`2,978 µA`) | **`10.35 mW`** | **`-53.1%` (`-11.70 mW`)** | **Zero degradation** (50 ms exp, `conv=1`, 20.00 fps, 24/24 CRC OK) |
| `24 MHz` Cont. + Long V-blank (`FL=1562`, `0x0300=0x38`) | `3.82 mW` (`1,365 µA`) | `~2.60 mW` (`~930 µA`) | `3.87 mW` (`3,223 µA`) | `~10.29 mW` | `-53.3%` | Virtually tied with `16 MHz`, less DVP timing margin |
| `24 MHz` Auto-Wake-Up Sleep (`0x0100=0x02`, `cnt=0x0B00`, `0x0300=0x38`) | `3.82 mW` (`1,365 µA`) | `2.26 mW` (`808 µA`) | `2.72 mW` (`2,269 µA`) | `8.80 mW` | `-60.1%` (`-13.25 mW`) | Trade-off: `14.5 ms` max exposure (darker in dim rooms), FPS varies with brightness |
| **SW Standby** (`0x0100=0x00`, `8 MHz` XCLK, registers retained) | `0.00 mW` (`0.2 µA`) | `0.01 mW` (`4.4 µA`) | `0.19 mW` (`154 µA`) | **`0.20 mW`** | — | Instant I2C resume |

---

## 2. Per-Rail Measurement Breakdown

### A. `IOVDD` (`2.8 V`) — `12.53 mW` → `3.82 mW` (`-69.5%`)
| Setting | Avg Current | Power (`2.8 V`) | V-Blank Floor | Notes |
|---|---:|---:|---:|---|
| Internal LDO ON (`0x311A=0x30`, default) | `4,474.8 µA` | `12.53 mW` | `489 µA` | Datasheet §5.1.1 warns of IOVDD leakage when external DVDD is used |
| Internal LDO OFF (`0x311A=0x31`, `slew=7`, PCLKO cont.) | `1,625.1 µA` | `4.55 mW` | `11.7 µA` | `-7.98 mW` from LDO disable alone |
| Pad `slew=3` (`310E=37`, `310F=1B`, `3110=43`) | `1,570.7 µA` | `4.40 mW` | `10.1 µA` | `bits=0xff` |
| Pad `slew=1` (`310E=13`, `310F=09`, `3110=41`) | `1,535.9 µA` | `4.30 mW` | `9.5 µA` | `bits=0xff` |
| Pad `slew=0` (`310E=01`, `310F=00`, `3110=40`) | `1,506.4 µA` | `4.22 mW` | `7.6 µA` | `-119 µA` vs `slew=7`; Solid `0xFF` & PN9 clean |
| PCLKO frame-gated (`30A5=01`, `309E=01`) | `1,568.2 µA` | `4.39 mW` | `0 µA` | Gates PCLKO during V-blank only |
| PCLKO line-gated (`30A5=01`, `309E=02`) | `1,504.8 µA` | `4.21 mW` | `0 µA` | Gates PCLKO during both H-blank and V-blank (`-120 µA`) |
| **Final combo (`slew=0` + line-gated + `3110=00`)** | **`1,364.9 µA`** | **`3.82 mW`** | **`0 µA`** | **`-0.73 mW` (`-16%`) over LDO-off baseline** |
| SW Standby (`0x0100=0x00`, `8 MHz` MCLK running) | `0.2 µA` | `0.00 mW` | `0 µA` | Zero board leakage; MCLK input pad `< 0.2 µA` |

**Where the remaining `1,365 µA` (`3.82 mW`) goes (bus decomposition via Solid `0x00`/`0xFF` tests):**
- Static / leakage / DC pull-down load: **`~0 µA`**
- `PCLKO` + `HSYNC` + `VSYNC` capacitive switching: **`447 µA` (`1.25 mW`, 33%)** → indicates **`~25 pF`** effective load per line (PCB + jumper wires + ESP32-S3 GPIO)
- `D0..D7` pixel-to-pixel capacitive switching: **`918 µA` (`2.57 mW`, 67%)**
- Because `IOVDD` is ~100% pure $C \cdot V^2 \cdot f$ bus switching, **`3.82 mW` is the software floor** for 8-bit parallel VGA @ 20 fps on a `2.8 V` bus with current trace capacitance.

---

### B. `AVDD` (`2.8 V`) — `6.29 mW` → `2.96 mW` (`-53%`, or `2.26 mW` in Auto-Sleep)
The HM0360 analog readout core draws a **~2.15 mA DC bias** whenever rows are actively being read out, drops to **`~315 µA`** during vertical blanking, and drops to **`4.4 µA`** in `Sleep1`. Clocking slowly at `8 MHz` kept the analog core active **90.2%** of the time (`45 ms / 50 ms`). Raising `XCLK` and extending `FRAME_LENGTH_LINES` ("race-to-sleep") lets each frame read out rapidly and rest in V-blank for the remainder of the `50 ms` period.

| Configuration (`AVDD @ 2.8 V`, ~20 fps VGA) | Avg Current | Power (`2.8 V`) | Inter-frame Floor (`p5`) | Active Duty |
|---|---:|---:|---:|---:|
| `8 MHz` Cont., `FL=532` (baseline) | `2,246.2 µA` | `6.29 mW` | `358 µA` | `90.2%` |
| `12 MHz` Cont., `FL=798` | `1,273.0 µA` | `3.56 mW` | `305 µA` | `60.2%` |
| **`16 MHz` Cont., `FL=1064`** | **`1,058.5 µA`** | **`2.96 mW`** | **`310 µA`** | **`45.1%`** |
| `20 MHz` Cont., `FL=1302` | `1,116.1 µA` | `3.13 mW` | `315 µA` | `36.9%` |
| `24 MHz` Cont., `FL=1280` | `941.4 µA` | `2.64 mW` | `320 µA` | `30.1%` |
| `20 MHz` Auto-Wake-Up Sleep (`0x0100=0x02, cnt=0x0780`) | `911.6 µA` | `2.55 mW` | `3.8 µA` | ~`38%` |
| `24 MHz` Auto-Wake-Up Sleep (`0x0100=0x02, cnt=0x0B00`) | `788–827 µA` | `2.21–2.31 mW` | `4.9 µA` | ~`30%` |
| SW Standby (`0x0100=0x00`) | `4.4 µA` | `0.012 mW` | `4.2 µA` | `0%` |

- Pad slew, PCLKO gating, internal LDO bit, exposure time, and analog gain had negligible effect on `AVDD`.

---

### C. `DVDD` (`1.2 V`) — `3.57 mW` at `16 MHz` Cont. (`2.72 mW` in Auto-Sleep)
| Configuration (`DVDD @ 1.2 V`, ~20 fps VGA) | Avg Current | Power (`1.2 V`) | Inter-frame Floor (`p5`) | Notes |
|---|---:|---:|---:|---|
| `8 MHz` Cont., `FL=532` (`0x0300=0x08`) | `2,689.2 µA` | `3.23 mW` | `2,446 µA` | Baseline |
| `8 MHz` Cont., `FL=532` + `CLK_I2C /8` (`0x0300=0x38`) | `2,604.8 µA` | `3.13 mW` | `2,360 µA` | `-0.10 mW` free win |
| `12 MHz` Cont., `FL=781` + `0x0300=0x38` | `2,785.5 µA` | `3.34 mW` | `959 µA` | Partial V-blank clock gating visible |
| `15 MHz` Cont., `FL=976` + `0x0300=0x38` | `2,925.4 µA` | `3.51 mW` | `1,125 µA` | `20.1 fps` |
| **`16 MHz` Cont., `FL=1042` + `0x0300=0x38`** | **`2,978–2,992 µA`** | **`3.57–3.59 mW`** | **`1,181 µA`** | **Live clip recording verified (`2,978.4 µA`)** |
| `20 MHz` Cont., `FL=1302` + `0x0300=0x38` | `3,202.7 µA` | `3.84 mW` | `1,396 µA` | `19.1–20.1 fps` |
| `24 MHz` Cont., `FL=1562` + `0x0300=0x38` | `3,223.4 µA` | `3.87 mW` | `1,613 µA` | `20.1 fps` |
| `24 MHz` Auto-Wake-Up Sleep (`0x0100=0x02`) + `0x0300=0x38` | `2,269.1 µA` | `2.72 mW` | `161 µA` | `-0.37 mW` vs `0x0300=0x08` |
| SW Standby (`0x0100=0x00`, `8 MHz` XCLK) | `154.3 µA` | `0.19 mW` | `153 µA` | Clock-dependent (`422 µA` at `24 MHz`) |

- Why **`16 MHz` Continuous** is the U-curve minimum: going from `8 → 16 MHz` saves **`-3.33 mW`** on `AVDD` while costing only **`+0.44 mW`** on `DVDD` (net `-2.89 mW`). Pushing past `16 MHz` to `24 MHz` yields diminishing `AVDD` returns (`~0.3 mW`) that are almost completely offset by higher `DVDD` V-blank clock power (`+0.3 mW`).
- Disabling AE, BLC, MD, or Premeter changed `DVDD` by `< 20 µA` each (keep AE & BLC enabled).

---

## 3. Final Firmware Settings & Verification

### Baked-In Settings (`main/example_config.h` & `components/hm0360/hm0360.c`)
- **XCLK:** `16 MHz` (`EXAMPLE_DVP_CAM_XCLK_FREQ_HZ = 16000000`)
- **Timing (exact `20.00 fps` VGA):**
  - `0x0300 = 0x38` (`CLK_I2C /8`, `PCLKO /2`, `CLK_TB /1`)
  - `0x0340/0x0341 = 0x0412` & Context-A `0x3502/0x3503 = 0x0412` (`FRAME_LENGTH_LINES = 1042`)
  - `0x0342/0x0343 = 0x0300` & Context-A `0x3504/0x3505 = 0x0300` (`LINE_LENGTH_PCK = 768`)
  - `0x2029/0x202A = 0x040E` (`max_integration = 1038` lines, preserving full `~50 ms` low-light exposure)
- **Power / I/O registers:**
  - `0x311A = 0x31` (disable internal 1.2 V LDO)
  - `0x310E = 0x01`, `0x310F = 0x00`, `0x3110 = 0x00` (minimum DVP pad slew = `0`, blanking Hi-Z)
  - `0x30A5 = 0x01`, `0x309E = 0x02` (`PCLKO` gated by line — off in both H-blank and V-blank)
  - `0x2080 = 0x00`, `0x3026 = 0x00` (motion detection and premeter off)

### Verification Video Clip (`vga_clip_10mw.avi` / `vga_clip_10mw_grid.png`)
- **Result:** `24/24` frames captured (`640×480` BGGR, `1150 ms`, **`19.99 fps`**), **`24/24` CRC OK**
- **AE:** `mean = 90`, `converge = 1`, `intg = 0x0354` (`~41 ms`), `again = 0x40`
- **Visual inspection:** Smooth, clean gradients across all 24 frames with zero bit errors, banding, or sync glitches
- **Live `DVDD` measured during clip capture:** `2,978.4 µA` (`3.57 mW @ 1.2 V`)

---

## 4. Recommendations for Future Improvements

### High-Impact Hardware / PCB Changes (Next Board Spin)
1. **Run `IOVDD` at `1.8 V` instead of `2.8 V` (with a 1.8 V-capable host or level-free CSI/DVP MCU):**
   - Capacitive I/O power scales with $V^2$: $(1.8 / 2.8)^2 = 0.41\times$.
   - Cuts `IOVDD` from **`3.82 mW` → `~1.58 mW`** (`-2.24 mW` saved), bringing total sensor power down to **`~8.1 mW`**.
   - *(Note: ESP32-S3 GPIOs run at 3.3 V with $V_{IH} \approx 2.48\text{ V}$ worst-case, so 1.8 V `IOVDD` requires either a 1.8 V MCU/ISP or an ultra-low-power 1.8 V domain.)*
2. **Minimize DVP trace capacitance (short, direct PCB routing without jumper wires):**
   - Our breadboard/jumper setup measured **`~25 pF`** per line vs. the HM0360 datasheet's `5 pF` test load.
   - Tight PCB routing (`~6–8 pF` incl. MCU pin) cuts `IOVDD` by another **3×**: combined with `1.8 V` `IOVDD`, **`IOVDD` drops to `~0.5 mW`**, bringing **total 20 fps VGA sensor power to `~7.0 mW` Continuous** (or **`~5.5 mW` in Auto-Sleep**).
3. **Evaluate 1-lane MIPI CSI-2 vs. 8-bit Parallel DVP (if targeting a MIPI-capable SoC):**
   - Datasheet p.78 shows MIPI drops `IOVDD` to `~1 µA` (`0 mW`), though `DVDD` increases by ~80% (`4.86 → 8.84 mA` at 60 fps) due to the D-PHY. At `1.8 V` + short traces, 8-bit parallel DVP actually stays **lower total power** than MIPI CSI-2 on the HM0360.
4. **Use high-efficiency buck regulators (not LDOs) for `DVDD 1.2 V` and `IOVDD 1.8 V`:**
   - Dropping `3.7 V` LiPo → `1.2 V` `DVDD` via an LDO wastes `68%` of input power (`3.57 mW` load = `11.0 mW` from battery!).
   - A high-efficiency nano-Iq buck (`~85–90%` eff. at `3 mA`) cuts battery draw for `DVDD` from `~11 mW` down to **`~4.0 mW`**.
5. **Wire `XSLEEP` (`Sleep2`) and gate `XCLK` from the MCU during idle periods:**
   - Software standby (`Sleep1`) with `8 MHz` `XCLK` draws **`0.20 mW` (`154 µA` on `DVDD`)**; stopping `XCLK` and asserting `XSLEEP` (`Sleep2`, datasheet p.78) drops total sensor standby to **`~16 µA` (`~0.03 mW`)** while retaining all registers.

### Firmware / System-Level Options
1. **Bright-light Auto-Wake-Up Sleep (`0x0100=0x02`) mode (`~8.8 mW` on current board / `~5.5 mW` on 1.8 V PCB):**
   - Saves an extra **`~1.5 mW`** (`AVDD + DVDD`) when ambient light allows `≤14.5 ms` exposure (`24 MHz` burst).
   - Recommended only after capturing & visually verifying a clip to confirm no BLC wake-up artifacts (`min=0` dark-pixel check), and ideally paired with adaptive mode switching (Continuous Long V-blank in dim light, Auto-Sleep in bright light).
2. **Dynamic resolution / framerate scaling:**
   - When full VGA 20 fps isn't required (e.g., wake-on-motion / preview), switching to **QVGA (`320×240`)** cuts active readout rows in half and `IOVDD` pixel switching by **4×**, dropping total sensor power well below **`5 mW`**.
