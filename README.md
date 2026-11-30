<div align="center">

<img src="website/assets/logo.png" alt="CapSorter Logo" width="240">

# Autonomous Bottle-Cap Sorting Machine
### Vision-Guided Cartesian Pick & Place System (100% Offline • V1 & V2 Dual-Controller Architectures)

**By Neil Shettigar, Kahan, and Shourya**  
*Main development & documentation by Neil Shettigar*

[![Live Website (Vercel)](https://img.shields.io/badge/Live_Website-capsorter.vercel.app-ff6b00?style=for-the-badge&logo=vercel&logoColor=white)](https://capsorter.vercel.app)
[![Research Paper PDF](https://img.shields.io/badge/Research_Paper-CVPR_PDF-6366f1?style=for-the-badge&logo=latex&logoColor=white)](research_paper/CapSorter_Research_Paper.pdf)
[![Hardware Bring-Up Guide](https://img.shields.io/badge/Bring--Up_Guide-Stages_0--8-00d2ff?style=for-the-badge&logo=checklist&logoColor=white)](firmware/HARDWARE_BRINGUP_GUIDE.md)
[![Technical Report PDF](https://img.shields.io/badge/Technical_Report-12--Page_PDF-10b981?style=for-the-badge&logo=adobeacrobatreader&logoColor=white)](website/Autonomous_Bottle_Cap_Sorting_Machine_Technical_Report.pdf)
[![License: MIT](https://img.shields.io/badge/License-MIT-f59e0b?style=for-the-badge)](LICENSE)

</div>

---

## 🖼️ Master Architecture Posters (V1 & V2)

| Version 1 — Teensy 4.1 + ESP32-CAM + Mega 2560 | Version 2 — Raspberry Pi Zero 2 W + 8MP IMX219 + Mega 2560 |
| :---: | :---: |
| ![V1 System Poster](website/assets/system_poster.jpg) | ![V2 System Poster](website/assets/system_poster_v2.jpg) |
| **[Explore V1 Specification (`website/v1.html`)](website/v1.html)** | **[Explore V2 Specification (`website/v2.html`)](website/v2.html)** |

---

## 📌 Executive Overview

The **Autonomous Bottle-Cap Sorting Machine** is an embedded Cartesian robotics project designed to detect, pick, and sort standard plastic beverage bottle caps (**Ø 28–32 mm**, `CAP_RADIUS_MAX_MM = 16.0 mm`) by colour anywhere across a continuous **300 × 300 mm matte dark grey / charcoal open plate** (neutral background eliminating warm wood-grain hue overlap; with an optional 10 × 10 visual reference grid), depositing them into four external color bins (**Red, Yellow, Green, Blue**) using **closed-loop bin-side re-imaging** after every pick.

The system operates **100% offline** without external laptops, Wi-Fi, or cloud connectivity. This repository documents and implements **two complete hardware architecture versions**:

- **Version 1 ([`website/v1.html`](website/v1.html))**: **Teensy 4.1 + ESP32-CAM (OV2640) + Arduino Mega 2560** — Bare-metal C++ dual-MCU + dedicated UART camera streamer architecture.
- **Version 2 ([`website/v2.html`](website/v2.html))**: **Raspberry Pi Zero 2 W (16 GB microSD) + 3.5" SPI Touch LCD (480×320 Native HUD) + 8MP Sony IMX219 160° CSI Camera + Arduino Mega 2560** — Consolidated offline Linux + Python OpenCV vision SBC with local framebuffer HMI (`5 fps` dirty-frame throttled HUD + 2-tap `RE-ARM`), powered by an always-on **`12V → 5.1V / 3A` DC-DC buck regulator** tapped from the `12V / 10A` SMPS **upstream of E-Stop Pole 1** (`2 A` branch fuse) and connected directly over Micro-USB OTG → USB-A-to-USB-B to deterministic real-time Mega motion control.

> **Engineering Status:** Pre-validation engineering firmware and technical documentation (hardware commissioning Stages 0–8 remain pending; `MEGA_CALIBRATION_VERIFIED = 0` fail-closed guard active). Static review fixes, bidirectional `0x5C`/`0x5D` CRC16 control framing, safe `STATE_UNHOMED` boot, full Mega+Pi+LCD end-to-end SIL simulations, and **55 automated validation test cases** are verified in [`firmware/tests/test_validation.py`](firmware/tests/test_validation.py). Follow the staged bench manual in [`firmware/HARDWARE_BRINGUP_GUIDE.md`](firmware/HARDWARE_BRINGUP_GUIDE.md) (Stages 0–8) before enabling autonomous motion.

---

## 🚀 Key Specifications (V1 vs. V2)

| Specification | Version 1 ([`website/v1.html`](website/v1.html)) | Version 2 ([`website/v2.html`](website/v2.html)) |
| :--- | :--- | :--- |
| **Machine Envelope** | 500 × 500 × 500 mm (2020 V-slot aluminum extrusion) | 500 × 500 × 500 mm (2020 V-slot aluminum extrusion) |
| **Sorting Workspace** | Continuous 300 × 300 mm open flat matte dark grey plate (caps anywhere; optional 10 × 10 reference grid) | Continuous 300 × 300 mm open flat matte dark grey plate (caps anywhere; optional 10 × 10 reference grid) |
| **Sorting Loop & Bump Handling** | Closed-loop bin-side re-imaging (`CMD_SCAN_WINDOW_OPEN`), chamfer blob split, X-jaw clearance peeling & clear-FOV verify park | Closed-loop bin-side re-imaging (`CMD_SCAN_WINDOW_OPEN`), OpenCV distance-transform split, X-jaw clearance peeling & clear-FOV verify park |
| **Cap Outer Diameter** | Ø 28–32 mm standard plastic bottle caps | Ø 28–32 mm standard plastic bottle caps |
| **Colours Handled** | 4 primary colours (Red, Yellow, Green, Blue) | 4 primary colours (Red, Yellow, Green, Blue) |
| **Primary Vision Processor** | **Teensy 4.1** (600 MHz ARM Cortex-M7, 1 MB SRAM) | **Raspberry Pi Zero 2 W** (4× 1.0 GHz ARM Cortex-A53, 512 MB RAM, 16 GB microSD) + **3.5" SPI Touch LCD V3.0** (480×320 Native HUD) |
| **Camera Sensor** | **ESP32-CAM** (OV2640 • 320 × 240 RGB565, PSRAM) | **8MP Sony IMX219 160° Wide-Angle CSI** (640 × 480 RGB888; USB webcam requires USB hub since OTG port drives Mega USB-B) |
| **Pi / Vision ↔ Mega Link** | Level-shifted UART1 (`115,200` baud) | **Micro-USB OTG → USB-A-to-USB-B Cable → Mega USB-B `Serial` (`/dev/capsorter_mega` @ `115,200` baud; no shifter needed)** |
| **Capture + Vision Latency** | ~1.67 s UART frame stream + ~40 ms C++ vision | **~20 ms MIPI CSI-2 DMA + ~25 ms Python OpenCV (~45 ms total)** |
| **Motion Controller** | Arduino Mega 2560 (16 MHz AVR) | Arduino Mega 2560 (16 MHz AVR) |
| **Actuation** | 2× NEMA 17 Steppers (TMC2208, 1/4 microstep, 20 steps/mm) + 2× MG90S Servos (PCA9685) | 2× NEMA 17 Steppers (TMC2208, 1/4 microstep, 20 steps/mm) + 2× MG90S Servos (PCA9685) |
| **Estimated Cycle Time** | ~5–13 s / cap (travel-dependent, pending bench timing) | ~5–13 s / cap (travel-dependent, pending bench timing) |
| **Main Power Supply** | 12V, 10A SMPS (120W, `10 A` main fuse) feeding 3 separate regulated branches (`4 A` A / `3 A` B / `2 A` C, common star ground) | 12V, 10A SMPS (`10 A` main fuse) feeding Branch A (`4 A`), Branch B `5V/5A` Buck (`3 A`), and always-on Branch C `12V → 5.1V/3A` Logic Buck upstream of E-Stop (`2 A` fuse) on common star GND |

---

## 🧠 System Architecture & Division of Responsibilities

### Version 1 Architecture (Teensy 4.1 + ESP32-CAM + Arduino Mega 2560)

```text
+---------------+      Wired UART2 (921,600 Baud)     +-------------------+
|   ESP32-CAM   | ----------------------------------> |    Teensy 4.1     |
| (Image Capture|                                     | (Vision & Planning|
|  OV2640 QVGA) | <---------------------------------- |   Cortex-M7 600M) |
+---------------+       Capture Trigger (0xAA)        +-------------------+
                                                                |
                                             Level-Shifted UART | Single-Cap Targets (0x5B),
                                             (115,200 Baud)     | READY/SCAN Handshake & 0xF0
                                                                v
                                                      +-------------------+
                                                      | Arduino Mega 2560 |
                                                      | (Motion & Safety) |
                                                      +-------------------+
                                                       /        |        \
                                     STEP/DIR Pulses  /         |         \ I2C PWM (400 kHz)
                                                     v          v          v
                                                +---------+ +-------+ +---------+
                                                | TMC2208 | | Limit | | PCA9685 |
                                                | Stepper | | &EStop| | 16-Ch   |
                                                | Drivers | |  (NC) | | 12-Bit  |
                                                +---------+ +-------+ +---------+
                                                     |                     |
                                                     v                     v
                                                2x NEMA 17             2x MG90S
                                                (X & Y Gantry)       (Z & Gripper)
```

### Version 2 Architecture (Raspberry Pi Zero 2 W + 3.5" SPI LCD + 8MP IMX219 CSI + Arduino Mega 2560)

```text
+--------------------+   2-Lane MIPI CSI-2         +-----------------------+   GPIO Pins 1-26 (SPI0/XPT2046)   +--------------------+
| 8MP Sony IMX219    | --------------------------> | Raspberry Pi Zero 2 W | <-------------------------------> | 3.5" SPI Touch LCD |
| 160° Fisheye Lens  |   640x480 RGB888 (~20 ms)   | (OS Lite + OpenCV +   |   480x320 Native RGB565 HUD       | (V3.0 ILI9486 HMI) |
|                    |                             |  4x Cortex-A53 1 GHz) |                                   +--------------------+
+--------------------+                             +-----------------------+
                                                               |
                                             Micro-USB OTG -> USB-A-to-USB-B Cable
                                             (/dev/capsorter_mega @ 115,200 Baud, No Shifter)
                                             -> Single-Cap (0x5B) & 0xF0 Heartbeat
                                                               v
                                                     +-------------------+
                                                     | Arduino Mega 2560 |
                                                     | (Motion & Safety) |
                                                     +-------------------+
                                                      /        |        \
                                    STEP/DIR Pulses  /         |         \ I2C PWM (400 kHz)
                                                    v          v          v
                                               +---------+ +-------+ +---------+
                                               | TMC2208 | | Limit | | PCA9685 |
                                               | Stepper | | &EStop| | 16-Ch   |
                                               | Drivers | |  (NC) | | 12-Bit  |
                                               +---------+ +-------+ +---------+
                                                    |                     |
                                                    v                     v
                                               2x NEMA 17             2x MG90S
                                               (X & Y Gantry)       (Z & Gripper)
```

### Subsystem Responsibilities
1. **Image Acquisition (`ESP32-CAM` in V1 / `IMX219 CSI` or `USB` in V2)**: Captures top-down frames of the 300 × 300 mm workspace with locked auto-exposure and white balance (`AeEnable=False, AwbEnable=False`) after warm-up under the diffused LED light plate, flushing stale framebuffers before every capture.
2. **Vision & Closed-Loop Planner (`Teensy 4.1` in V1 / `Raspberry Pi Zero 2 W` in V2)**: Performs lens undistortion (V2 `min_images = 12` fisheye/pinhole calibration with `cond(H_norm) ≤ 50`, Jacobian `≤ 2.5`, strict quadrilateral & mandatory `≥ 4` interior check-point verification), HSV colour segmentation, morphological filtering, touching-cap blob splitting, 3 × 3 planar homography mapping with fail-closed radial cap-height parallax compensation (`H_cam > h_cap > 0`), X-axis jaw-clearance target selection, persistent occluded obstacle memory, `~15 ms` decoupled RX polling, and guarded 250 ms heartbeat supervision (V2 background thread with `3.5 s` Pi budget / `~4.7 s` combined cutoff; V1 mid-stream pings + `REARM`; V2 timing metrics `~20 ms` CSI / `~25 ms` OpenCV are *estimated pending Stage 6 `--benchmark-hud`*).
3. **Deterministic Motion & Safety Controller (`Arduino Mega 2560`)**: Boots safely into `STATE_UNHOMED` (`CMD_STATUS_UNHOMED = 0xB7`, requiring explicit operator `CMD_REARM_HOME` `0xB4` + verified calibration `MEGA_CALIBRATION_VERIFIED = 1`), executes non-blocking **20.0 steps/mm** XY step generation (`1400 steps/s` = `70 mm/s`, `2,800` max diagonal steps/s `< 4,000` AVR ceiling, `3000 steps/s²` = `150 mm/s²`), step- and time-bounded NC switch homing (`395 mm X / 325 mm Y`, derived `23 s` timeout) + optional session-end re-zero (`REZERO_ON_SESSION_FINISH = 1`, `≤ 25 mm` offset), external RC-filtered polled X/Y/Z NC limit (`8 ms`) and Pin 25 E-stop (`4 ms`) sensing, 8-step pick-and-place choreography (`PWM_GRIP_HOLD = 370`, `Z_LIMIT_IS_OVERTRAVEL = 0` default top-retracted check, `HAS_GRIP_SENSOR` hook), 5-byte CRC16-CCITT control framing (`0x5C`/`0x5D`), and comms-loss fail-safe parking.
4. **Servo PWM Driver (`PCA9685`)**: Dedicated 16-channel 12-bit I2C PWM generator driving the Z-axis lift linkage (`CH0`) and parallel gripper jaws (`CH1`, holding torque tuned via `PWM_GRIP_HOLD = 370` + compliant TPU/spring jaws `< 250 mA`) with active-LOW Output Enable (`PIN_SERVO_OE = Pin 9`) to suppress power-on and fault twitching, paired with Pi Zero 2 W native SPI LCD HUD (`5 fps` dirty-frame throttled, 2-tap `RE-ARM`).
5. **Stepper Drivers (`2× TMC2208`)**: SilentStepStick drivers running in StealthChop2 **1/4 microstepping mode (`MS1=GND, MS2=VIO`)** with hardware 1/256 MicroPlyer interpolation and shared active-LOW hardware enable (`PIN_STEPPER_EN = Pin 8`).

---

## 🔄 Closed-Loop Bin-Side Re-Imaging & Continuous Sorting Pipeline

Because caps rest freely on an open flat **300 × 300 mm matte dark grey plate** (not trapped in mechanical pockets), lowering the parallel gripper onto one cap can nudge a neighboring cap by several millimeters. Both V1 and V2 resolve this through a **closed-loop single-cap sorting protocol**:

1. **Continuous Coordinates & Reachability Bounds**: Targets are mapped directly in continuous floating-point millimeters (`boardX_mm`, `boardY_mm`) without cell-center snapping, and checked against the gripper's safe physical picking envelope (`18.0..282.0 mm`) before dispatch via `PROTOCOL_SINGLE_MAGIC` (`0x5B`, 18 bytes, CRC16-CCITT verified), while control messages use 5-byte CRC16-CCITT frames (`0x5C` Host→Mega, `0x5D` Mega→Host).
2. **Parallel Bin-Side Re-Imaging (`CMD_SCAN_WINDOW_OPEN` `0xA5`)**: As soon as the gantry arrives over a color bin (`X = 355 mm`, completely outside the 300 × 300 mm board), the Mega pauses `120 ms` in `STATE_BIN_SETTLE` with Z raised for belt vibration to damp, then emits `CMD_SCAN_WINDOW_OPEN` (`0xA5`). The vision processor captures and processes a fresh overhead image **in parallel** with the 800 ms bin drop (`LOWER_BIN` → `RELEASE_CAP` → `RETRACT_Z`), immediately re-acquiring any cap that was bumped during the pick (with persistent retry/quarantine tracking across `PAUSED → RESUME`).
3. **Touching Same-Color Cap Separation**: When two or more caps of the same color touch (`area > 1850 px²` in V2 or `> 480 px²` in V1, or low circularity), V2 applies Euclidean distance-transform local-maxima splitting (`cv2.distanceTransform`) and V1 applies a two-pass L1 chamfer distance transform to isolate individual cap centers before 24 mm spatial NMS.
4. **Radial Cap-Height Parallax Compensation**: Because a cap's top surface (`h_cap ≈ 13 mm`) sits above the `Z = 0` calibration plane, off-axis viewing projects the cap top radially outward from the camera optical center (board corner `(300,300)` parallax `7.13–14.75 mm`, safe corner `(282,282)` parallax `6.27–12.98 mm` at `H_cam = 200..400 mm`). Both pipelines fail closed unless `camera_height_mm > cap_height_mm > 0` and apply `r_true = r_apparent × (1 - h_cap / H_cam)` (V1 projects optical center `(W/2, H/2)` through `H`).
5. **X-Axis Jaw-Footprint Clearance Peeling**: Open gripper jaws span ~44 mm along X (`43.5 mm` nominal center-to-center spacing along X; `r_check = CAP_RADIUS_MAX_MM (16.0 mm) + 1.5 mm pad = 17.5 mm` footprint). Target selection prioritizes caps with zero X-corridor neighbors (`blocked_sides = 0`), peeling cluster perimeters (`blocked_sides = 1`, where any single-side graze is re-acquired by closed-loop re-imaging) from the outside in before picking interior caps (`blocked_sides = 2`).
6. **Tool-Offset Occlusion Masking & Ghost Persistence**: During a bin-side scan at `(355, BIN_Y)`, the Y gantry beam crosses the board, occluding a `±35 mm` horizontal strip centered at **`occluded_board_y = BIN_Y - TOOL_OFFSET_Y_MM`**. Previously observed caps inside that strip persist as occluded obstacle ghosts across bin-side scans so peeling never misclassifies an occluded neighbor; once the unoccluded board appears clear, the host sends `CMD_PARK_FOR_SCAN` (`0xB5`) with `<= 1.5 s` incremental park liveness refreshes and takes a full verification scan before sending `CMD_FINISH_SESSION` (`0xB6`).
7. **3-Attempt Missed-Pick Quarantine**: If a cap remains at the same coordinates (`< 10 mm` shift) after 3 consecutive pick attempts, the planner quarantines that coordinate for the remainder of the session so a stuck or deformed cap never causes an infinite loop.

---

## ⚡ Power Distribution Tree

> **Important:** All three branches share a **common single-point star ground** (separate regulated branches for noise decoupling, **not** galvanic isolation). Verify exact part SKUs, buck converter efficiencies, wire gauges, branch fuse ratings, and servo voltage specifications before power-up.

- **Branch A (Stepper Motors — 12V Direct, `4 A` Fuse, `18 AWG`)**: Fused (`4 A`, inside `10 A` `16 AWG` main SMPS feed; routed through Pole 1 of the dual-pole hardware E-stop) feeding both TMC2208 `VMOT` pins with 100 µF low-ESR decoupling capacitors. Inspect your exact TMC2208 carrier sense resistor (`R_sense`, commonly `0.11 Ω`) and set `V_ref` using the ADI/Trinamic Rev 1.13 formula: `I_RMS = (0.325 / (R_sense + 0.03)) × (1 / √2) × (V_ref / 2.5)` (`0.75 A RMS` at `V_ref = 1.14 V, R_sense = 0.11 Ω`).
- **Branch B (MG90S Servos — `5V / 5A` Buck, `3 A` Fuse, `18–20 AWG`)**: Separate high-current buck converter (12V input switched through Pole 1 of the hardware E-stop and `3 A` branch fuse) feeding `PCA9685 V+` with a 1000 µF bulk capacitor to absorb servo stall spikes. Verify your exact MG90S servo SKU voltage rating (original TowerPro MG90S is rated at **4.8V nominal**) and PCA9685 terminal ratings.
- **Branch C (Logic — V1 `5V / 3A` Buck / V2 Always-On `12V → 5.1V / 3A` DC-DC Buck, `2 A` Fuse, `20 AWG`)**: Separate always-on `5V`/`5.1V` logic rail tapped **upstream of E-Stop Pole 1** (`2 A` branch fuse, stays energized when E-Stop Pole 1 cuts `12V` actuator power, preserving fault telemetry and preventing Pi Zero 2 W SD card corruption). In **V1**, feeds Mega `5V`, Teensy `VIN`, ESP32-CAM `5V`, and `PCA9685 VCC`. In **V2**, an always-on **`12V → 5.1V / 3A` DC-DC buck regulator** (`≤ 0.5 m` `20 AWG` Micro-USB pigtail) feeds **Pi Zero 2 W `PWR IN`** (since the 3.5" SPI LCD covers GPIO Pins 1–26), powering Pi + IMX219 CSI + 3.5" LCD and—over OTG USB-A-to-USB-B—Arduino Mega USB-B (`500 mA` polyfuse, `~0.95–1.18 A` combined peak logic draw), `TMC2208 VIO`, and `PCA9685 VCC` (eliminating USB powerbank auto-shutoff/battery faults). Leave Mega `5V`/`VIN` unpowered externally, enforce a concrete **USB backfeed guard** when flashing Mega (unplug Pi OTG, or fit a Schottky OR diode / disconnect jumper / data-only USB cable), and tie all `GND` returns to the single Common Star Ground.
- **Bidirectional Logic Level Shifter (V1 Only)**: 4-channel bidirectional level shifter (`HV = 5V`, `LV = 3.3V`) mandatory on **both TX and RX** between Arduino Mega 5V `Serial1` and V1 Teensy 4.1 UART (no 5V-tolerant pins). **Omitted in V2**, because Pi OTG communicates directly over Mega's native USB-B (`ATmega16U2` / `CH340G`) serial bridge.

---

## 🛡️ Fail-Safe Comms Recovery & Emergency Stop Protocol

- **Safe Boot (`STATE_UNHOMED`) & Fail-Closed Calibration Guard**: Mega boots into `STATE_UNHOMED` (`CMD_STATUS_UNHOMED = 0xB7`) with `PIN_STEPPER_EN` and `PIN_SERVO_OE` disabled (`HIGH`) and zero `homeAxes()` in `setup()` — neither cold power-on nor Linux USB `open()` DTR resets can move axes without explicit operator `CMD_REARM_HOME` (`0xB4`). `#define MEGA_CALIBRATION_VERIFIED 0` blocks motion (`CMD_STATUS_UNCONFIGURED = 0xB8`) until Stages 2 & 3 constants are populated and verified.
- **Hardwired Dual-Pole Emergency Stop**: Pole 1 of a latching red mushroom E-stop directly cuts 12V actuator power (Branches A & B) independently of firmware. Pole 2 connects as an NC auxiliary contact to **Mega Pin 25 (`PIN_ESTOP`)** with an external **`2.2–4.7 kΩ` pull-up + `100 nF` RC filter** so firmware immediately latches `STATE_HARD_FAULT`, disables `PIN_STEPPER_EN` (`HIGH`) and `PIN_SERVO_OE` (`HIGH`), emits `CMD_HARD_FAULT` (`0xEF`), and requires physical E-stop release plus explicit operator re-arm (`CMD_REARM_HOME` `0xB4`) and re-homing before motion can resume. Counterbalance the Z linkage against gravity drop when servo power is removed, and tune `PWM_GRIP_HOLD` (`370`) with compliant TPU/spring jaws (`< 250 mA` holding current).
- **Polled NC Limit Switches (X, Y, Z)**: Mega Pins 22 (`X`), 23 (`Y`), and 24 (`Z`) sit on ATmega2560 Port A (`PA0`–`PA2`, which has no hardware interrupts) and require external **`2.2–4.7 kΩ` pull-ups + `100 nF` RC filters**; they are polled every `loop()` pass with `millis()`-timed persistence debouncing (`4 ms` E-stop / `8 ms` NC limits), step-bounded homing seeks (`395 mm X / 325 mm Y`), and pre-homing broken-wire checks. Under default **`Z_LIMIT_IS_OVERTRAVEL = 0`**, Pin 24 acts as a top-retracted confirmation switch (set `1` only for temporary bring-up overtravel wiring).
- **UART Communication Loss (`> 1.2 s` without `0xF0` heartbeat)**: If a single scanned cap has already been dispatched and is mid-cycle on the Mega (`inActiveCapCycle`), the Mega finishes **only that one active commanded cycle** (cap possession is unverified unless optional `HAS_GRIP_SENSOR = 1` is wired; skipping any bin-side scan or subsequent caps), returns the gantry cleanly to **`(0, 0)`** (`STATE_FAILSAFE_PARKING`), disables steppers, emits `CMD_RECOVERY_HALT` (`0xEE`), and latches `STATE_FAILSAFE_HALT` until explicit operator re-arm (`CMD_REARM_HOME` `0xB4`, triggered via V2 2-tap LCD button or V1 USB Serial `REARM` / optional Pin 2 button) and re-homing. If no cycle is active, it parks directly at `(0, 0)` and halts.

---

## 📁 Repository Directory Structure

```text
CapSorter/
├── README.md                                  # Master project documentation (V1 & V2)
├── vercel.json                                # Vercel deployment config (outputDirectory: "website")
├── research_paper/                            # Conference-format technical paper & figures
│   ├── main.tex                               # Full CVPR/IEEE two-column LaTeX manuscript
│   ├── CapSorter_Research_Paper.pdf           # Compiled publication-grade research paper PDF
│   ├── references.bib                         # BibTeX bibliography
│   └── figures/                               # System diagrams, calibration, cluster & SIL plots
├── website/                                   # Standalone interactive web portal & technical dossiers
│   ├── index.html                             # V1 vs. V2 architecture selector landing portal
│   ├── v1.html                                # Version 1 engineering specification, 2D simulator & C++ vault
│   ├── v2.html                                # Version 2 engineering specification, 2D simulator & Python/C++ vault
│   ├── pdf_dossier.html                       # Printable 12-page A4 engineering dossier (Version 1)
│   ├── pdf_dossier_v2.html                    # Printable 12-page A4 engineering dossier (Version 2)
│   ├── Autonomous_Bottle_Cap_Sorting_Machine_Technical_Report.pdf
│   ├── css/style.css                          # Custom dark-mode styling & A4 print layout rules
│   ├── js/app.js                              # 2D closed-loop gantry simulator, vision pipeline & UI engine
│   └── assets/                                # High-res 4K system posters, CAD renders & brand logos
└── firmware/                                  # Embedded C/C++ & Python OpenCV firmware vault
    ├── README.md                              # Pinned toolchains, calibration CLI guide & bench checklist
    ├── HARDWARE_BRINGUP_GUIDE.md              # Step-by-step physical bench testing manual (Stages 0-8)
    ├── bringup/                               # 8 standalone staged Mega sketches & Pi vision/UART/LCD test scripts
    ├── common/packet_protocol.h               # Shared binary packet structs, opcodes & CRC16-CCITT
    ├── mega_motion/mega_motion.ino            # Arduino Mega 2560 motion FSM, homing & safety watchdog
    ├── v1_esp32cam/esp32cam_uart.ino          # ESP32-CAM OV2640 QVGA RGB565 frame streamer
    ├── v1_teensy41/teensy_vision.cpp          # Teensy 4.1 HSV vision, 4-pt DLT homography & closed-loop planner
    ├── v2_pizero2w/
    │   ├── pi_zero_vision.py                  # Pi Zero 2 W OpenCV pipeline, USB-B link & closed-loop planner
    │   ├── lcd_hud.py                         # Native 480x320 SPI LCD 16/32-bpp HUD & XPT2046 touch controller
    │   ├── 99-capsorter-mega.rules            # Persistent udev rule (/dev/capsorter_mega + -hupcl; genuine 2341/2a03 active, clones commented)
    │   ├── capsorter_vision.service           # Systemd unit for headless Pi Zero 2 W auto-start
    │   ├── fisheye_calibrate.py               # Dual-model (fisheye / pinhole) checkerboard & fiducial calibration CLI
    │   └── calibration.npz                    # Fail-closed uncalibrated placeholder archive
    └── tests/test_validation.py               # 55 automated tests for protocol, safe boot, 1/4 AVR, SIL sim, bring-up, LCD HUD & doc sync
```

---

## 📄 Comprehensive 12-Page Engineering Technical Dossiers

Publication-grade, 12-page A4 technical dossiers are included for both hardware architectures:

- 📙 **V1 Technical Report (PDF):** [`website/Autonomous_Bottle_Cap_Sorting_Machine_Technical_Report.pdf`](website/Autonomous_Bottle_Cap_Sorting_Machine_Technical_Report.pdf)
- 📙 **V1 Printable HTML Dossier:** [`website/pdf_dossier.html`](website/pdf_dossier.html) (Teensy 4.1 + ESP32-CAM + Arduino Mega 2560)
- 📘 **V2 Printable HTML Dossier:** [`website/pdf_dossier_v2.html`](website/pdf_dossier_v2.html) (Raspberry Pi Zero 2 W + 8MP IMX219 CSI + Arduino Mega 2560)

### 12-Page Dossier Structure
1. **Cover & Master System Poster**: Project identity, executive specifications, and full-bleed CAD render.
2. **System Overview & Architectural Partitioning**: Controller responsibility matrix and wired UART / CSI pipeline.
3. **Mechanical Engineering & Gantry Kinematics**: 4-axis mechanical analysis (X, Y, Z, Gripper) and continuous 300 × 300 mm workspace geometry.
4. **Embedded Computer Vision Pipeline**: Color segmentation, touching-cap splitting, fisheye/homography calibration, and clearance-first path planning.
5. **Electrical & Power Distribution Architecture**: 3-branch separate regulated power tree (common star ground), dual-pole E-stop cutoff, and bidirectional level shifting.
6. **Hardware Pinout & Wiring Interface Matrix**: Complete pin-by-pin wiring map across all controllers, TMC2208 drivers, PCA9685, limit switches, and E-stop sense.
7. **Motion Control & Closed-Loop Choreography**: 8-step kinematic pick-and-place sequence, parallel bin-side re-imaging, and comms-loss finish-and-park recovery.
8. **Comprehensive Bill of Materials (BOM)**: Categorized component inventory with specifications, quantities, and SKU verification notes.
9. **Implementation Roadmap & Milestones**: 6-stage build and integration plan with prototype reference imagery.
10. **Critical Engineering Considerations & FMEA**: TMC2208 `V_ref` calculation, servo rail decoupling, specular glare suppression, Z counterbalance, and troubleshooting.
11. **Firmware Vault — Part 1**: Wire protocol (`packet_protocol.h`) and camera acquisition / calibration utilities (`esp32cam_uart.ino` / `fisheye_calibrate.py`).
12. **Firmware Vault — Part 2 & Pre-Build Validation Gate**: Vision planner (`teensy_vision.cpp` / `pi_zero_vision.py`), Mega motion sequencer (`mega_motion.ino`), and bench validation gate.

---

## 💻 Running the Web Portal & Automated Verification Suite

### 1. Launch the Interactive Web Portal & 2D Gantry Simulator
Serve the [`website/`](website/) folder locally (or open [`website/index.html`](website/index.html) directly in any modern browser):

```bash
# Serve on http://localhost:8000
python -m http.server 8000 --directory website
```

### 2. Run the Automated Firmware & Documentation Validation Suite
Execute all **55 automated unit & end-to-end SIL tests** covering 5-byte `0x5C`/`0x5D` + 18-byte `0x5B` CRC16-CCITT protocol parity & payload resync, `STATE_UNHOMED` safe boot & `MEGA_CALIBRATION_VERIFIED` fail-closed guards, `Z_LIMIT_IS_OVERTRAVEL = 0` & `PWM_GRIP_HOLD`, `1/4` microstepping (`20 steps/mm`, `< 4,000` AVR step-rate ceiling), OpenCV `min_images = 12` fisheye/pinhole checkerboard calibration (`cond(H_norm) ≤ 50`, Jacobian `≤ 2.5`, mandatory `≥ 4` interior check points), fail-closed radial parallax compensation (`H_cam > h_cap > 0`), touching-cap splitting, X-jaw clearance peeling (`r_check = 17.5 mm`) & `TOOL_OFFSET`-shifted occluded obstacle ghosts, closed-loop bin-side re-imaging, guarded V2 background heartbeat supervision (`3.5 s` stall cutoff + `~15 ms` decoupled RX poll), `5 fps` dirty-frame SPI LCD framebuffer packing & 2-tap `RE-ARM`, step-bounded homing & session-end re-zero (`REZERO_ON_SESSION_FINISH = 1`), Stage 3 jog interlocks, V1 BFS overflow & optical-center projection guards, genuine Mega `udev` rules & `capsorter_vision.service`, mid-cap UART-cut finish-and-park-and-rearm, mid-session LCD pause persistence, staged bring-up script smoke tests, and verbatim HTML code-vault / zero-banned-claims synchronization:

```bash
python -m unittest discover -s firmware/tests -v
```

---

## 👥 Credits
- **Designed & Engineered by:** Neil Shettigar, Kahan, and Shourya
- **Lead Embedded Architecture, Firmware & Documentation:** Neil Shettigar

---

## 📄 License

This project is released under the **MIT License** — see [`LICENSE`](LICENSE) for full terms (`Copyright (c) 2026 Neil Shettigar, Kahan, and Shourya`). Third-party firmware and software dependencies remain under their respective upstream licenses.

- **Launch Video Music (`brag-output/`):** *"Happy Beats / Business Moves Vol. 12"* by **Sascha Ende** ([ende.app](https://ende.app/en)), licensed under **CC BY 4.0** (not covered by the repository's MIT license).
