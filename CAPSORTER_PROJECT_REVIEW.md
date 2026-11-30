# CapSorter — Complete Engineering Master Review Document (V1 & V2)

> **Purpose of This Document:** This is a self-contained, single-file master engineering review packet for **CapSorter (Autonomous Bottle-Cap Sorting Machine)**. It contains the complete project plan, phased build and bench bring-up roadmap, all system logics and mathematical formulations, full V1 and V2 Bills of Materials (BOM), complete electrical power architecture and pin-by-pin wiring tables, pinned toolchains and upload instructions, and **100% verbatim source code** for every firmware file and staged bench-test utility to be uploaded. It is structured so another AI Agent or senior robotics engineer can audit the entire project end-to-end without needing external repository access.

---

## Reviewer Brief & Project Snapshot

- **Project Name:** CapSorter — Autonomous Bottle-Cap Sorting Machine (Vision-Guided Cartesian Pick & Place System)
- **Authors:** Neil Shettigar, Kahan, and Shourya *(Lead System Architecture, Firmware & Documentation: Neil Shettigar)*
- **License:** MIT License (`Copyright (c) 2026 Neil Shettigar, Kahan, and Shourya`)
- **Live Interactive Portal & 2D Simulator:** `https://capsorter.vercel.app`
- **Engineering Status:** **Pre-Validation Engineering Firmware & Software-in-the-Loop (SIL) Verified.** All prior static audit remediations (12+2 issues) PLUS all **30 peer-review findings (7 High, 11 Medium, 12 Low/Docs)** are implemented and **55/55 automated tests** pass (`python -m unittest discover -s firmware/tests -v` in `~6.3 s`). Physical hardware bench validation (Stages 0–8) has **not** yet been completed (`MEGA_CALIBRATION_VERIFIED = 0` fail-closed guard active) and is mandatory before autonomous deployment.
- **Recommended Independent Review Checklist for Auditing Agent:**
  1. **Electrical & Power Safety:** Verify the 3-branch common star-ground power tree with per-branch fuses (`10 A` main `16 AWG` / `4 A` Branch A `18 AWG` / `3 A` Branch B `18–20 AWG` / `2 A` Branch C `20 AWG`), E-stop hardwired 12V cutoff on Branches A & B, V2 always-on `12V → 5.1V / 3A` DC-DC buck tapped upstream of E-Stop Pole 1 feeding Pi `PWR IN` → OTG → Mega USB-B (eliminating USB powerbank auto-shutoff; concrete USB backfeed guard when flashing Mega), V1 bidirectional 3.3V⇄5V level shifter on Teensy `Serial1`, external `2.2–4.7 kΩ + 100 nF` RC pull-ups on Mega Pins 22–25, and TMC2208 `V_ref = 1.14 V` for `0.75 A RMS` (`R_sense = 0.11 Ω`).
  2. **Deterministic Motion & Real-Time Safety (`mega_motion.ino`):** Audit the 18-state FSM starting safely in `STATE_UNHOMED` (`CMD_STATUS_UNHOMED = 0xB7`, zero `homeAxes()` in `setup()`, actuators disabled) with `#define MEGA_CALIBRATION_VERIFIED 0` (`CMD_STATUS_UNCONFIGURED = 0xB8`), TMC2208 `1/4` microstepping (`MS1=GND, MS2=VIO`, `20.0 steps/mm`, `1400 steps/s` = `70 mm/s`, `2,800` combined diagonal `< 4,000` AVR ceiling, `3000 steps/s²`, `400 steps/s` homing, `REZERO_ON_SESSION_FINISH = 1`), unified `millis()`-timed persistence debounce (`8 ms` limits / `4 ms` E-stop), default `Z_LIMIT_IS_OVERTRAVEL = 0` top-retracted check, `PWM_GRIP_HOLD = 370` (`< 250 mA` holding current), optional grip-sensor hooks (`HAS_GRIP_SENSOR`), and comms-loss finish-active-cycle-and-park latching (`STATE_FAILSAFE_HALT` → explicit 5B CRC16 `CMD_REARM_HOME` `0xB4`).
  3. **Vision, Optics & Closed-Loop Planning (`pi_zero_vision.py`, `fisheye_calibrate.py`, `teensy_vision.cpp`):** Audit fail-closed calibration guards (`min_images = 12`, `cond(H_norm) ≤ 50`, Jacobian `scale_ratio ≤ 2.5`, mandatory `≥ 4` interior check points), fail-closed radial parallax (`H_cam > h_cap > 0`, V1 projected `(W/2, H/2)` optical center), neutral matte dark grey workspace, touching same-color cap splitting (`L2` Euclidean V2 / `L1` chamfer V1), X-jaw footprint clearance peeling (`r_check = 17.5 mm`, `CAP_RADIUS_MAX_MM = 16.0 mm`), `TOOL_OFFSET`-shifted Y-bridge occlusion masking (`occluded_board_y = BIN_Y - TOOL_OFFSET_Y_MM`) with persisted occluded obstacle ghosts, clear-FOV verification parking (`0xB5`, `<= 1.5 s` park liveness refreshes), persistent retry/quarantine across `PAUSED → RESUME`, and global `<= 200` termination.
  4. **Wire Protocol & Concurrency (`packet_protocol.h`, `_GuardedHeartbeatSupervisor`, `lcd_hud.py`, `capsorter_vision.service`):** Audit CRC16-CCITT-FALSE (`0x1021`, init `0xFFFF`), 18B `0x5B` targets + 5B bidirectional `0x5C`/`0x5D` control frames (`0.43 ms`) + non-blocking `RX_DISCARD` body draining, `~15 ms` decoupled RX polling (`250 ms` heartbeat; `3.5 s` Pi budget / `~4.7 s` worst-case combined cutoff), genuine Mega (`2341`/`2a03`) `udev` rules (`-hupcl`, clones commented until serial/port pinned), `capsorter_vision.service`, and `5 fps` dirty-throttled SPI LCD HUD (`136.5 ms` @ 18 MHz) with `suspend_blit()`, `"UNHOMED"` banner, and 2-tap `RE-ARM`.

---

## Table of Contents

1. [Section 1: Entire Project Plan, Architecture & Phased Roadmap](#section-1-entire-project-plan-architecture--phased-roadmap)
2. [Section 2: System Logics, Algorithms, Kinematics, Protocol & Safety FSM](#section-2-system-logics-algorithms-kinematics-protocol--safety-fsm)
3. [Section 3: Items Used — Complete Bills of Materials (V2 & V1)](#section-3-items-used--complete-bills-of-materials-v2--v1)
4. [Section 4: Electrical Architecture, Power Tree & Complete Pin-by-Pin Wiring](#section-4-electrical-architecture-power-tree--complete-pin-by-pin-wiring)
5. [Section 5: Pinned Toolchains, OS Setup & Upload / Deployment Instructions](#section-5-pinned-toolchains-os-setup--upload--deployment-instructions)
6. [Section 6: Complete Verbatim Production Firmware to Upload (9 Core Files)](#section-6-complete-verbatim-production-firmware-to-upload-9-core-files)
7. [Section 7: Complete Verbatim Staged Hardware Bring-Up Firmware & Tools (8 Files)](#section-7-complete-verbatim-staged-hardware-bring-up-firmware--tools-8-files)
8. [Section 8: Automated SIL Verification Evidence & Pre-Build Validation Gate](#section-8-automated-sil-verification-evidence--pre-build-validation-gate)

---

## Section 1: Entire Project Plan, Architecture & Phased Roadmap

### 1.1 Executive Functional Scope
CapSorter is a **100% offline, air-gapped** vision-guided Cartesian pick-and-place robot engineered to detect, pick, and sort standard plastic beverage bottle caps (**Ø 28–32 mm**, `CAP_RADIUS_MAX_MM = 16.0 mm`, top height `h_cap ≈ 13.0 mm`) by color (**Red, Yellow, Green, Blue**) placed at **arbitrary continuous positions** anywhere on a **300 × 300 mm open flat matte dark grey / charcoal workspace** (neutral coating eliminating warm wood-grain hue overlap; no mechanical pockets; optional 10 × 10 30 mm visual reference grid). Caps are deposited into four external color bins located at `X = 355.0 mm` (`Y = 55, 130, 205, 280 mm`) using **closed-loop bin-side re-imaging** after every pick so caps nudged by descending gripper jaws are immediately re-acquired.

The project implements **two complete dual-controller hardware architectures** sharing an identical Arduino Mega 2560 deterministic motion/safety layer and bidirectional CRC16-CCITT binary wire protocol (`packet_protocol.h`):

- **Version 2 (Primary Consolidated Edge SBC Architecture):** **Raspberry Pi Zero 2 W** (16 GB microSD, Bookworm 64-bit OS Lite, `capsorter_vision.service`) + **8MP Sony IMX219 160° Wide-Angle CSI Camera** + **3.5" SPI Touch LCD V3.0** (`480×320` `5 fps` dirty-throttled native framebuffer HUD + XPT2046 resistive touch with 2-tap `RE-ARM`) + **Arduino Mega 2560 Rev3**, linked directly over **Micro-USB OTG → shielded USB-A-to-USB-B cable** (`/dev/capsorter_mega` @ `115,200` baud; no logic level shifter required) and powered on Branch C by an always-on **`12V → 5.1V / 3A` DC-DC buck regulator** tapped upstream of E-Stop Pole 1 (`2 A` fuse; eliminating USB powerbank auto-shutoff/battery faults).
- **Version 1 (Bare-Metal Dual-MCU Architecture):** **ESP32-CAM (AI-Thinker OV2640, PSRAM)** streaming `320×240` RGB565 frames over `921,600` baud UART2 to a **Teensy 4.1** (600 MHz ARM Cortex-M7, `512 KiB` DTCM + `512 KiB` RAM2 `DMAMEM`, `373.0 KiB` static RAM2 buffers = `72.9%`, zero dynamic heap allocation), communicating over a **mandatory 4-channel bidirectional 3.3V⇄5V level shifter** to **Arduino Mega 2560 `Serial1`** (`115,200` baud).

### 1.2 Side-by-Side Specification Comparison (V1 vs. V2)

| Parameter | Version 1 (Teensy 4.1 + ESP32-CAM) | Version 2 (Pi Zero 2 W + IMX219 + 3.5" LCD) |
| :--- | :--- | :--- |
| **Machine Frame Envelope** | 500 × 500 × 500 mm (2020 anodized V-slot extrusion) | 500 × 500 × 500 mm (2020 anodized V-slot extrusion) |
| **Sorting Workspace** | Continuous 300 × 300 mm open matte dark grey plate (`[18, 282] mm` safe bounds) | Continuous 300 × 300 mm open matte dark grey plate (`[18, 282] mm` safe bounds) |
| **External Color Bins** | 4 bins @ `X = 355 mm`, `Y = {55, 130, 205, 280} mm` | 4 bins @ `X = 355 mm`, `Y = {55, 130, 205, 280} mm` |
| **Cap Specification** | Ø 28–32 mm plastic bottle caps (`CAP_RADIUS_MAX_MM = 16.0 mm`, `h_cap ≈ 13 mm`) | Ø 28–32 mm plastic bottle caps (`CAP_RADIUS_MAX_MM = 16.0 mm`, `h_cap ≈ 13 mm`) |
| **Vision Processor** | Teensy 4.1 (600 MHz Cortex-M7, `373.0 KiB / 512 KiB` RAM2 `DMAMEM` = `72.9%`) | Raspberry Pi Zero 2 W (4× 1.0 GHz Cortex-A53, 512 MB RAM, 16 GB microSD, Bookworm OS Lite) |
| **Camera Sensor** | ESP32-CAM OV2640 (`320×240` RGB565, `153,600 B/frame`, locked AWB/AEC) | 8MP Sony IMX219 160° CSI (`640×480` RGB888 via `1640×1232` 2×2 full-FOV binning; or USB V4L2 webcam via hub) |
| **Local HMI** | USB Serial monitor (`REARM`) + optional Pin 2 pushbutton | 3.5" SPI Touch LCD V3.0 (`480×320`, `5 fps` dirty-throttled `/dev/fb0` + XPT2046: Pause / 2-tap Re-Arm / View) |
| **Vision ↔ Mega Link** | Teensy `Serial1` ↔ **4-Ch 3.3V⇄5V Level Shifter** ↔ Mega `Serial1` (`115,200` 8N1; `0x5B` + 5B `0x5C/0x5D` CRC16) | Pi Inner Micro-USB OTG → USB-A/B Cable → Mega USB-B `Serial` (`/dev/capsorter_mega`, `115,200` 8N1; `0x5B` + 5B `0x5C/0x5D` CRC16; **no shifter**) |
| **Capture + Vision Time** | `~1.67 s` UART2 transfer + `~40 ms` C++ (`~1.71 s` total; `+0.91 s` bin overhang) | `~20 ms` CSI + `~25 ms` OpenCV (`~45 ms` **estimated** pending Stage 6 `--benchmark-hud`; hidden in `800 ms` drop) |
| **Lens & Homography** | 4-point DLT 8×8 Gaussian elimination + projected `(W/2, H/2)` fail-closed parallax | `min_images = 12` fisheye/pinhole + `cond(H_norm) ≤ 50` + Jacobian `≤ 2.5` + mandatory `≥ 4` interior check pts + fail-closed parallax |
| **Touching-Cap Split** | Two-pass `L1` chessboard chamfer distance transform (`25.0 KiB` ROI) | Gap-preserving `L2` Euclidean `cv2.distanceTransform` + Gaussian peak detection |
| **Motion Controller** | Arduino Mega 2560 Rev3 (16 MHz AVR, `VISION_USE_USB_SERIAL = 0`, `STATE_UNHOMED` safe boot) | Arduino Mega 2560 Rev3 (16 MHz AVR, `VISION_USE_USB_SERIAL = 1`, `STATE_UNHOMED` safe boot) |
| **XY Actuation** | 2× NEMA 17 + 2× TMC2208 (`1/4` microstep, `MS1=GND, MS2=VIO`, `20.0 steps/mm`, `1400/3000/400`, `2,800 < 4,000` AVR ceiling) | 2× NEMA 17 + 2× TMC2208 (`1/4` microstep, `MS1=GND, MS2=VIO`, `20.0 steps/mm`, `1400/3000/400`, `2,800 < 4,000` AVR ceiling) |
| **Z & Gripper Actuation** | PCA9685 (`0x40`, 400 kHz I2C, Pin 9 OE) + 2× MG90S (`40 mm` Z stroke, `PWM_GRIP_HOLD = 370` `< 250 mA`, `Z_LIMIT_IS_OVERTRAVEL = 0`) | PCA9685 (`0x40`, 400 kHz I2C, Pin 9 OE) + 2× MG90S (`40 mm` Z stroke, `PWM_GRIP_HOLD = 370` `< 250 mA`, `Z_LIMIT_IS_OVERTRAVEL = 0`) |
| **Analytical Cycle Time** | `5.91–13.33 s/cap` (mean `9.85 s/cap`; SIL 12-cap ablation `10.76 s/cap`, `+0.91 s` drop + `+0.37 s` park/scan0) | `5.00–12.42 s/cap` (mean `8.94 s/cap`; SIL 12-cap ablation `9.48 s/cap`, `6.33 caps/min`) |
| **Power Architecture** | 12V/10A SMPS (`10 A` main) → Branch A (`4 A`), Branch B `5V/5A` Buck (`3 A`), always-on Branch C `5V/3A` Buck (`2 A`) on Common Star GND | 12V/10A SMPS (`10 A` main) → Branch A (`4 A`), Branch B `5V/5A` Buck (`3 A`), always-on Branch C `12V→5.1V/3A` Buck upstream of E-Stop (`2 A`) → Pi `PWR IN` → LCD/CSI/Mega USB-B on Common Star GND |

### 1.3 System Architecture Block Diagrams

#### Version 2 (Primary Consolidated Edge SBC + Native Touch HUD)
```text
+--------------------+   2-Lane MIPI CSI-2         +-----------------------+   GPIO Pins 1-26 (SPI0/XPT2046)   +--------------------+
| 8MP Sony IMX219    | --------------------------> | Raspberry Pi Zero 2 W | <-------------------------------> | 3.5" SPI Touch LCD |
| 160° Fisheye Lens  |  640x480 RGB888 (~20ms est) | (Bookworm OS Lite +   |  480x320 5fps Native Framebuffer  | (V3.0 ILI9486 HMI) |
| (22-to-15 pin FFC) |                             |  OpenCV + 4x A53 1GHz)|  (Pause / 2-tap Re-Arm / View)    +--------------------+
+--------------------+                             +-----------------------+
                                                               |
                                             Inner Micro-USB OTG -> Shielded USB-A-to-USB-B
                                             (/dev/capsorter_mega @ 115,200 8N1, -hupcl, No Shifter)
                                             -> 18B Single-Cap (0x5B), 5B Ctrl (0x5C, CRC16) & 250ms Heartbeat (0xF0)
                                             <- 5B Replies (0x5D, CRC16): 0xB7 UNHOMED, ACK/NACK, 0xA5, 0xA6, 0xEE/EF
                                                               v
                                                     +-------------------+
                                                     | Arduino Mega 2560 |
                                                     | (Motion & Safety) |
                                                     +-------------------+
                                                      /        |        \
                                    STEP/DIR/EN      /  Polled | Port A  \  400 kHz I2C + Pin 9 OE
                                    (Pins 2,3,5,6,8)v (22-25 + | RC pull) v (Pins 20,21,9)
                                               +---------+ +-------+ +---------+
                                               | 2x      | | 3x NC | | PCA9685 |
                                               | TMC2208 | | Limit | | 16-Ch   |
                                               | (1/4)   | |+E-Stop| | 12-Bit  |
                                               +---------+ +-------+ +---------+
                                                    |                     |
                                                    v                     v
                                               2x NEMA 17             2x MG90S
                                               (X & Y Gantry)      (Z-Lift & X-Jaw)
```

#### Version 1 (Bare-Metal Dual-MCU + Dedicated Camera Streamer)
```text
+---------------+   UART2 @ 921,600 (3.3V Direct)   +-------------------+
|   ESP32-CAM   | --------------------------------> |    Teensy 4.1     |
| (OV2640 QVGA  |   [0x55 0xAA Len32 RGB565 CRC16]  | (Cortex-M7 600MHz |
|  RGB565 PSRAM)| <-------------------------------- | 373.0 KiB RAM2)   |
+---------------+      Capture Trigger (0xAA)       +-------------------+
                                                              |
                                     MANDATORY 4-Ch 3.3V<->5V Bidirectional Level Shifter
                                     (Teensy Serial1 Pins 0/1 <-> Mega Serial1 Pins 18/19 @ 115,200)
                                     (18B 0x5B Targets + 5B 0x5C/0x5D CRC16 Control Frames)
                                                              v
                                                     +-------------------+
                                                     | Arduino Mega 2560 |
                                                     | (Same Motion FSM) |
                                                     +-------------------+
```

### 1.4 6-Stage Build & Integration Roadmap (V2 Primary)

| Phase | Title | Key Tasks | Exit Milestone |
| :---: | :--- | :--- | :--- |
| **Phase 1** | **Pi Zero 2 W OS Lite, 3.5" LCD & Vision Calibration** | Flash Bookworm 64-bit OS Lite (no Desktop/Chromium), enable `dtoverlay=piscreen,drm,speed=18000000,rotate=90`, attach 8MP IMX219 via 22-pin FFC, run `lcd_hud.py --demo`, calibrate `K, D, H` with `fisheye_calibrate.py` (`≥12` poses + `≥4` interior check pts). | Sub-millimeter cap `(X, Y)` coordinates computed offline (`~45 ms` est.; verify Stage 6 `--benchmark-hud`). |
| **Phase 2** | **X/Y Cartesian Gantry Build** | Assemble 500×500×500 mm 2020 V-slot frame + matte dark grey plate, Delrin V-wheels / MGN12H rails, dual NEMA 17 steppers, GT2 6 mm belts + 20T pulleys, TMC2208 (`MS1=GND, MS2=VIO` → `1/4`), RC-filtered NC switches, verify `20.0 steps/mm`, `loopMaxUs`, and homing repeatability. | Sub-millimeter repeatable XY travel across 300×300 mm board & bins (`< 4,000` AVR step ceiling). |
| **Phase 3** | **Z-Linkage & Parallel Gripper** | 3D print PETG crank-slider Z linkage (40 mm stroke) and geared parallel gripper jaws (36 mm open / 26 mm closed) with compliant TPU/spring pads; tune `PWM_GRIP_HOLD` (`< 250 mA`); wire dual MG90S to PCA9685 (`V+` on Branch B 5V/5A buck); fit Z counterbalance spring & Pin 24 top-retracted switch (`Z_LIMIT_IS_OVERTRAVEL = 0`). | Reliable pick/release of Ø28–32 mm caps without slip, thermal stall, or gravity drop on power cut. |
| **Phase 4** | **Pi OTG ↔ Mega USB-B Link & Safety Verification** | Install `99-capsorter-mega.rules` (`/dev/capsorter_mega`, `-hupcl`; genuine Mega `2341`/`2a03` active), connect Pi OTG → shielded USB-A/B → Mega USB-B (Mega `5V`/`VIN` unconnected externally; USB backfeed guard when flashing), verify `STATE_UNHOMED` safe boot, `0x5B` targets + 5B `0x5C`/`0x5D` CRC16 control frames, `--mode reject-resync-test`, 250 ms heartbeats (`~15 ms` RX poll), comms-cut finish-and-park, and 2-tap touchscreen `RE-ARM`. | Safe fault handling and explicit 2-tap operator re-arm verified under forced USB unplug and E-stop. |
| **Phase 5** | **Full Mechanical Integration & Auto-Boot** | Mount overhead IMX219 camera bracket & diffused white LED light plate, measure `TOOL_OFFSET_X/Y_MM`, `BIN_X/Y_MM`, and `H_cam`, enable `capsorter_vision.service` systemd daemon (`firmware/v2_pizero2w/capsorter_vision.service`), run multi-cap closed-loop trials. | Power-on 100% offline autonomous sorting with zero laptop or Wi-Fi (awaiting operator `RE-ARM` from `STATE_UNHOMED`). |
| **Phase 6** | **Endurance Stress Testing & Read-Only SD Protection** | Enable Raspberry Pi OverlayFS (read-only root filesystem), run 100-cycle endurance test, log Pi/TMC2208/servo thermals, verify `vcgencmd get_throttled == 0x0`, Mega `5V ≥ 4.75 V`, and Star GND `< 0.5 Ω` on always-on `5.1V/3A` Branch C buck. | Corruption-proof microSD and bench-validated industrial fault tolerance. |

### 1.5 Staged Physical Hardware Bring-Up Plan (Stages 0–8)

Never flash final autonomous firmware onto untested hardware. Follow `firmware/HARDWARE_BRINGUP_GUIDE.md` strictly in sequence:

| Stage | Subsystem Tested | Device | Code File to Upload / Run | 12V Motor Power? | Mandatory Pass Gate Before Proceeding |
| :---: | :--- | :--- | :--- | :---: | :--- |
| **0** | Power rails, Fuses (`10A/4A/3A/2A`), E-Stop Pole 1 cut, Star GND, Branch B/C Bucks (V2 always-on `5.1V/3A` / V1 Shifter), RC Pull-ups, TMC2208 `V_ref` | Bench / Multimeter | *(None — MCUs disconnected)* | Yes (tuned) | SMPS `12.0 V ± 0.3 V`; E-stop drops A & B to `0.0 V` while Branch C stays `5.10 V`; Star GND `< 0.5 Ω`; `2.2–4.7 kΩ + 100 nF` RC pull-ups; `MS1=GND, MS2=VIO` (`1/4`); `V_ref = 1.14 V` (`0.75 A`). |
| **1** | X/Y/Z NC Limit Switches & E-Stop Pole 2 | Arduino Mega 2560 | `firmware/bringup/mega_01_switches_estop/mega_01_switches_estop.ino` | **OFF** | Pins 22, 23, 24 (`Z` top-retracted), 25 all read `LOW` at rest and flip `HIGH` when clicked or unplugged. |
| **2** | Z-Axis & Parallel Gripper Servos (PCA9685) | Arduino Mega 2560 | `firmware/bringup/mega_02_servo_calibration/mega_02_servo_calibration.ino` | 5V Servo rail only | Record all 6 `PWM_*` ticks (`PWM_Z_*` + `PWM_GRIP_OPEN/HOLD/CLOSE`); verify `< 250 mA` holding current at `PWM_GRIP_HOLD` & E-stop disables `PIN_SERVO_OE`. |
| **3** | Stepper Direction, Homing, `STEPS_PER_MM`, `loopMaxUs`, `TOOL_OFFSET`, Bins | Arduino Mega 2560 | `firmware/bringup/mega_03_stepper_homing_test/mega_03_stepper_homing_test.ino` | **ON** | `x -10` / `y -10` move toward home; `dis -> go` blocks motion; `home` completes cleanly (`400 steps/s`); `loopMaxUs << 500 µs`; ruler error `< 1 mm`; record `STEPS_PER_MM_X/Y` (`20.0` nominal), `TOOL_OFFSET_X/Y_MM`, `BIN_X/Y_MM`. |
| **4** | Pi OS Lite, Camera Focus, LED Lighting & Live HSV Boxes | Pi Zero 2 W | `firmware/bringup/pi_01_camera_detect_preview.py` | **OFF** | All 4 matte dark grey board corners visible; R/Y/G/B caps reliably boxed with zero false background detections (`--web-port 8080` or `--lcd /dev/fb0`). |
| **5** | Lens Calibration (`K, D`) & Interior-Checked Homography (`H`) | Pi Zero 2 W | `firmware/bringup/pi_02_capture_and_mark_corners.py` | **OFF** | `≥12` full-FOV checkerboard images spanning all 4 corners; `RMS < 1.0 px`; `cond(H_norm) ≤ 50`, Jacobian `≤ 2.5`, mandatory `≥ 4` interior check pts; `H_cam`, `h_cap`, `tool_offset_x/y` stored in `.npz`. |
| **6** | Calibrated `(X, Y)` mm, Parallax, Splitting, Clearance & On-Pi Benchmark | Pi Zero 2 W | `firmware/bringup/pi_03_verify_mm_coordinates.py` | **OFF** | Ruler error `< ±2.5 mm` across corners; touching caps split cleanly; outer caps tagged `BLK:1` before middle `BLK:2`; edge caps `< 18 mm` marked `OUT-OF-SAFE`; `--benchmark-hud` measures real Pi latency. |
| **7** | Final Mega Upload + Direct USB-B Link + 3.5" LCD Touch | Mega + Pi Zero 2 W | `mega_motion.ino`, `pi_04_uart_link_test.py`, `pi_05_lcd_touch_test.py` | **ON** | `MEGA_CALIBRATION_VERIFIED = 1`; `ping` sees `0xB7` (`STATE_UNHOMED`), `rearm` homes to `0xB1`; `--mode reject-resync-test` passes; `single-pick` & `uart-cut-test` pass; LCD 2-tap `REARM` / `PAUSE` / `VIEW` hit cleanly. |
| **8** | Full Autonomous Closed-Loop Launch & 5 Acceptance Tests | Full System | `firmware/v2_pizero2w/pi_zero_vision.py` (or V1 Teensy + ESP32-CAM) | **ON** | All 5 physical acceptance tests pass: (1) scattered off-grid caps, (2) touching pairs & 3-cap peeling, (3) mid-cycle 30 mm neighbor nudge re-acquisition, (4) `TOOL_OFFSET`-shifted bridge occlusion reveal + taped-cap 3-attempt quarantine, (5) LCD pause/resume + USB unplug recovery + hard E-stop recovery with 2-tap `RE-ARM`. |

### 1.6 Engineering Audit & Remediation History (12+2 Initial + 30 Peer-Review Remediations)
All issues identified in the prior line-by-line audit (12+2 issues) and all **30 peer-review findings (7 High, 11 Medium, 12 Low/Docs)** in `firmware/REMEDIATION_PLAN.md` have been resolved and covered by **55 regression tests**:

- **High Severity (H1–H7):**
  - **H1:** Bidirectional 5-byte CRC16-CCITT control frames (`[0x5C][op][seq][crc16]` H→M, `[0x5D][op][seq][crc16]` M→H) + non-blocking `RX_DISCARD` draining of rejected `0x5B`/`0x5A` bodies.
  - **H2:** Safe cold boot into `STATE_UNHOMED` (`CMD_STATUS_UNHOMED = 0xB7`, actuators off, zero `homeAxes()` in `setup()`) preventing DTR/power-on auto-homing.
  - **H3:** Default `Z_LIMIT_IS_OVERTRAVEL = 0` (Pin 24 top-retracted confirmation switch) + Z mechanical counterbalance/compliance requirement.
  - **H4 (Option A):** TMC2208 **`1/4` microstepping** (`MS1=GND, MS2=VIO`, 1/256 MicroPlyer) → `20.0 steps/mm` (`0.05 mm/step`), `MAX_SPEED_STEPS = 1400.0` (`70 mm/s`, `2,800` combined diagonal `< 4,000` AVR ceiling), `ACCEL_STEPS = 3000.0` (`150 mm/s²`), `HOMING_SPEED_STEPS = 400.0` (`20 mm/s`), `REZERO_ON_SESSION_FINISH = 1` (`≤ 25 mm`), Stage 3 `loopAvgUs`/`loopMaxUs` profiler.
  - **H5:** `TOOL_OFFSET_X/Y_MM` stored in `.npz` + V1/V2 config; shifted `occluded_board_y = BIN_Y - TOOL_OFFSET_Y_MM` + persisted occluded obstacle ghosts (`build_occluded_obstacle_ghosts()` / `buildObstaclePoolWithGhosts()`).
  - **H6:** Fail-closed parallax (`camera_height_mm > cap_height_mm > 0`, `allow_zero_parallax=False` default) + V1 projected optical center `(W/2, H/2)` through `H`.
  - **H7:** Homography `cond(H_norm) ≤ 50.0`, 5-point Jacobian `scale_ratio ≤ 2.5`, mandatory `≥ 4` interior check points (`interior_check_verified`), `min_images = 12`.
- **Medium Severity (M1–M11):** **M1** `PWM_GRIP_HOLD = 370` + compliant TPU/spring jaws (`< 250 mA` Stage 2 check); **M2** rejected payload draining (`--mode reject-resync-test`); **M3** decoupled `~15 ms` RX poll (`RX_POLL_INTERVAL_S = 0.015`), honest `~4.7 s` combined stall cutoff, `<= 1.5 s` park liveness refreshes; **M4** persistent `_session_retry_records` / `_session_quarantined_zones` across `PAUSED → RESUME`; **M5** `r_check = 17.5 mm` (`CAP_RADIUS_MAX_MM 16.0 + 1.5`, `43.5 mm` X spacing); **M6** `5 fps` dirty-throttled SPI LCD HUD (`136.5 ms` @ 18 MHz), `suspend_blit()`, 2-tap `RE-ARM` (`3.0 s` window); **M7 (Option A)** always-on `12V → 5.1V / 3A` DC-DC buck upstream of E-Stop Pole 1 replaces USB powerbank; **M8** external `2.2–4.7 kΩ + 100 nF` RC pull-ups on Pins 22–25 & genuine Mega (`2341`/`2a03`) `udev` rules; **M9** per-branch fuses (`10 A / 4 A / 3 A / 2 A`) & concrete USB backfeed guards; **M10** Pi timings labeled *estimated pending Stage 6 `--benchmark-hud`*; **M11** exact corner parallax (`7.13–14.75 mm` / `6.27–12.98 mm`) & `0.43 ms` control frame latency.
- **Low & Documentation (L1–L12):** **L1** renamed `CMD_PICK_SINGLE` comments + `CMD_STATUS_UNHOMED` / `CMD_STATUS_UNCONFIGURED`; **L2** added `capsorter_vision.service`; **L3** exact Teensy DMAMEM `381,952 B = 373.0 KiB / 512 KiB RAM2` (`72.9%`); **L4** explicit `d_accel = 16.33 mm` vs `d_trap_min = 32.67 mm`; **L5** `V_ref = 1.14 V` for `0.75 A RMS` at `0.11 Ω`; **L6** `min_images = 12`; **L7** `#define MEGA_CALIBRATION_VERIFIED 0` fail-closed guard; **L8** parallax edge-loss note; **L9** neutral matte dark grey / charcoal workspace + RGB565 note; **L10** Proposition 1 strict `<= 200` global bound + V1 `1.28 s` vs `0.91 s` explanation; **L11** unified `pollDebouncedEstop()` / `pollDebouncedOvertravelLimits()`; **L12** `55/55` automated tests verified across firmware, SIL, bring-up, and docs.

---

## Section 2: System Logics, Algorithms, Kinematics, Protocol & Safety FSM

### 2.1 Mechanical Kinematics & Coordinate Frame Architecture

- **Stepper Scaling (`mega_motion.ino`):**
  Two 40 mm NEMA 17 steppers (`200 full steps/rev`) drive 20-tooth GT2 timing pulleys (`2.0 mm` pitch → `40.0 mm/rev`) via TMC2208 drivers configured for **`1/4` microstepping (`MS1=GND, MS2=VIO`; 1/256 internal MicroPlyer interpolation)**:
  $$S_{\mathrm{nom}} = \frac{200 \times 4}{20 \times 2.0\text{ mm}} = 20.0\text{ steps/mm} \quad (0.05\text{ mm/step commanded resolution})$$
- **16 MHz AVR `AccelStepper` Limits:**
  - `MAX_SPEED_STEPS = 1400.0 steps/s` per axis (`70.0 mm/s`; `2,800` combined simultaneous diagonal steps/s `< 4,000 steps/s` 16 MHz ATmega2560 `AccelStepper` ceiling)
  - `ACCEL_STEPS = 3000.0 steps/s²` (`150.0 mm/s²`; single acceleration ramp `d_accel = v²/(2a) = 16.33 mm` in `0.47 s`, full trapezoidal accel+decel minimum distance `d_trap_min = v²/a = 32.67 mm`)
  - `HOMING_SPEED_STEPS = 400.0 steps/s` (`20.0 mm/s`) + `REZERO_ON_SESSION_FINISH = 1` (`≤ 25 mm` session-end switch check)
  - Exact simultaneous XY move duration:
    $$T_{\mathrm{XY}}(\Delta x, \Delta y) = \max\big(T_{\mathrm{axis}}(|\Delta x|),\; T_{\mathrm{axis}}(|\Delta y|)\big)$$
    where $T_{\mathrm{axis}}(d) = d/v_{\max} + v_{\max}/a_{\max}$ if $d \ge v_{\max}^2/a_{\max}$, else $2\sqrt{d/a_{\max}}$.
- **Strict Coordinate-Frame Separation:**
  - `moveMachineToMm(machX, machY)` operates in **raw homed machine coordinates** `[0..370] × [0..300] mm` — used exclusively for home/clear-FOV/failsafe parking at `(0, 0)` and bench-measured external bins `BIN_X_MM[1..4]`, `BIN_Y_MM[1..4]`.
  - `moveBoardToMm(boardX, boardY)` adds physical toolhead offset `(TOOL_OFFSET_X_MM, TOOL_OFFSET_Y_MM)` to map board-space cap coordinates `[18..282] × [18..282] mm` into machine coordinates; `isValidSingleTarget()` validates both board safe bounds AND shifted machine travel bounds before returning `CMD_BATCH_ACK`.
- **PCA9685 Servo Actuation (`0x40`, 400 kHz I2C + `Wire.setWireTimeout(3000, true)`):**
  - `CH0` (Z-Axis, 40 mm vertical crank-slider): `PWM_Z_RAISED = 180` (0 mm), `PWM_Z_LOWER_PICK = 410` (~40 mm), `PWM_Z_LOWER_BIN = 320` (~25 mm).
  - `CH1` (Parallel X-axis gripper): `PWM_GRIP_OPEN = 210` (~36 mm open gap), `PWM_GRIP_CLOSE = 385` (~26 mm clamped width), **`PWM_GRIP_HOLD = 370`** (compliant TPU/spring jaw holding torque `< 250 mA` to prevent MG90S stall thermal runaway).
  - Active-LOW `PIN_SERVO_OE = Pin 9` is held `HIGH` (outputs disabled) at boot (`STATE_UNHOMED`), during homing, and on any hard fault to eliminate servo power-on twitching.

### 2.2 Embedded Computer Vision Pipeline & Mathematical Models

1. **Fail-Closed Startup Calibration Gate:**
   - **Mega (`mega_motion.ino`):** `#define MEGA_CALIBRATION_VERIFIED 0` rejects motion (`CMD_STATUS_UNCONFIGURED = 0xB8`) until Stages 2 & 3 constants are populated and verified.
   - **V2 (`pi_zero_vision.py`):** Shipped `calibration.npz` has `calibrated=False`. Startup raises `CalibrationError` if calibration is missing, uncalibrated, lacks `interior_check_verified`, lacks valid parallax geometry (`H_cam > h_cap > 0`, `allow_zero_parallax=False` default), fails `cond(H_norm) ≤ 50.0` or 5-point Jacobian `scale_ratio ≤ 2.5`, or mismatches the active `camera_type` (`picamera2_imx219` vs `usb_v4l2`) or resolution `(640, 480)`.
   - **V1 (`teensy_vision.cpp`):** Motion is blocked at startup unless `#define V1_CALIBRATION_VERIFIED 1`, `static_assert` confirms `CAMERA_HEIGHT_MM > CAP_HEIGHT_MM > 0`, AND `computeHomography4Pt()` succeeds on a strictly convex, clockwise, in-bounds quadrilateral.
2. **Intrinsic Lens Rectification (V2):**
   - **IMX219 160° CSI (`fisheye`):** Kannala-Brandt equidistant model $\theta_d = \theta(1 + k_1\theta^2 + k_2\theta^4 + k_3\theta^6 + k_4\theta^8)$ calibrated from **`min_images = 12`** (recommended 12–15) full-FOV checkerboard poses (`9×6` inner corners, `25 mm` squares, `RMS ≤ 1.0 px`), executed at runtime via precomputed `CV_16SC2` lookup tables (`cv2.remap`). *Note: Corner-spanning checkerboard coverage is mandatory to prevent peripheral $k_3, k_4$ divergence.*
   - **USB Webcam (`pinhole`):** Brown-Conrady `cv2.calibrateCamera()` + `cv2.initUndistortRectifyMap()`.
3. **3×3 Planar Homography (`H`):**
   - Maps rectified pixel coordinates $(u, v)$ to $Z=0$ matte dark grey board millimeters $(x_{\mathrm{app}}, y_{\mathrm{app}})$ using the 4 clockwise board corners `TL (0,0) → TR (300,0) → BR (300,300) → BL (0,300)`.
   - Strict quad & homography validation enforces: finite in-bounds vertices, minimum edge length (`≥ 40 px` V2 / `≥ 20 px` V1), opposite-edge ratio `[0.4, 2.5]`, positive clockwise cross products, minimum area, interior angles `[40°, 140°]`, normalized `cond(H_norm) ≤ 50.0`, 5-point Jacobian `scale_ratio ≤ 2.5`, and **mandatory `≥ 4` independent interior check points** (`--check-points-px` / `--check-points-mm`), plus stored `tool_offset_x/y_mm`.
4. **Closed-Form Radial Cap-Height Parallax Compensation:**
   - Because the colored top surface of a cap sits at elevation $h_{\mathrm{cap}} \approx 13.0\text{ mm}$ above the $Z=0$ calibration plane, an overhead camera at height $H_{\mathrm{cam}}$ projects the cap radially outward from the projected optical center $\mathbf{c}_{\mathrm{opt}} = \mathbf{H}[c_x, c_y, 1]^\top$ (V1 projects `(W/2, H/2)` through `H`) by $\Delta r = r_{\mathrm{true}} \cdot h_{\mathrm{cap}} / (H_{\mathrm{cam}} - h_{\mathrm{cap}})$ — at `H_cam = 200..400 mm`, board corner `(300,300)` (`r = 212.13 mm`) yields **`7.13–14.75 mm`** and safe corner `(282,282)` (`r = 186.68 mm`) yields **`6.27–12.98 mm`** (`r = 175 mm`: `5.88–12.17 mm`), well over `±3.0 mm` jaw tolerance.
   - Both V1 and V2 fail closed unless $H_{\mathrm{cam}} > h_{\mathrm{cap}} > 0$ and apply exact analytical inversion:
     $$\mathbf{p}_{\mathrm{true}} = \mathbf{c}_{\mathrm{opt}} + \left(1 - \frac{h_{\mathrm{cap}}}{H_{\mathrm{cam}}}\right)\left(\mathbf{p}_{\mathrm{app}} - \mathbf{c}_{\mathrm{opt}}\right)$$
5. **Color Segmentation & Touching Same-Color Cap Splitting:**
   - Neutral **matte dark grey / charcoal** workspace finish eliminates warm wood-grain hue overlap (noting V1 5-6-5 RGB565 quantization requires bench HSV check); locked AWB/AEC under uniform diffused white LED illumination; stale frames flushed before every capture.
   - Calibrated OpenCV HSV thresholds (`H ∈ [0,180]`, `S, V ∈ [0,255]`):
     - **Red (Bin 1):** `H ∈ [0, 10] ∪ [168, 180]`, `S ≥ 100`, `V ≥ 70`
     - **Yellow (Bin 2):** `H ∈ [18, 35]`, `S ≥ 110`, `V ≥ 90`
     - **Green (Bin 3):** `H ∈ [38, 85]`, `S ≥ 85`, `V ≥ 65`
     - **Blue (Bin 4):** `H ∈ [98, 132]`, `S ≥ 100`, `V ≥ 70`
   - Isolated caps pass area & circularity (`C = 4πA/P² ≥ 0.72` V2 / `≥ 0.70` V1).
   - **Merged same-color blobs** (area above single-cap ceiling or low circularity):
     - **V2:** Intersects filled contour ROI with `mask_opened` (preserving interior triangular background voids in 3- and 4-cap clusters), runs `cv2.distanceTransform(..., DIST_L2, 5)`, Gaussian smooth (`5×5`, σ=1.0), elliptical local-maxima peak detection (`> 0.45 R_px`), sub-peak suppression (`1.25 R_px`), and `22.0 mm` spatial NMS.
     - **V1:** Bounded ROI (`≤ 160×160 px`, `25.0 KiB` static `splitDistMap`), two-pass 3×3 `L1` chessboard chamfer transform, `7×7` peak extraction (`val ≥ 6 px`), area-sorted insertion sort + `22.0 mm` spatial NMS.

### 2.3 Closed-Loop Bin-Side Re-Imaging, Clearance Peeling & Termination Logic

1. **Pipelined Closed-Loop Sorting Loop:**
   - **Scan #0:** With Mega homed & `READY` at `(0, 0)`, host captures an unobstructed overhead frame (`cap0_ms` logged), detects all caps, selects the optimal first target $c^\star$, and dispatches an 18-byte `0x5B` CRC16 packet.
   - **Parallel Bin-Side Scan (`CMD_SCAN_WINDOW_OPEN` `0xA5`):** After picking $c^\star$ and arriving over its bin (`X = 355 mm`, completely outside the 300×300 mm board), Mega settles `120 ms` (`STATE_BIN_SETTLE`) with Z raised, emits 5B `0xA5`, and immediately proceeds through its `800 ms` bin drop (`LOWER_BIN` 250 ms → `RELEASE_CAP` 250 ms → `RETRACT_Z` 300 ms). The vision host captures and analyzes the fresh board image **in parallel** with the drop (V2 `~45 ms` *estimated* `≪ 800 ms`, verify on-Pi via `--benchmark-hud`; HUD yields via `suspend_blit()`).
   - **Direct Bin-to-Cap Dispatch:** When Mega emits 5B `CMD_AWAIT_NEXT` (`0xA6`), if a fresh unmasked target was found, the host dispatches it immediately from the bin without returning to `(0, 0)`.
2. **X-Axis Jaw-Footprint Clearance-First Peeling:**
   - Descending open jaws occupy two rectangles along the X-axis around target $(x_i, y_i)$:
     - Left jaw: $[x_i - 26,\; x_i - 18] \times [y_i - 10,\; y_i + 10]\text{ mm}$
     - Right jaw: $[x_i + 18,\; x_i + 26] \times [y_i - 10,\; y_i + 10]\text{ mm}$
   - Every other detected cap $j \neq i$ (including out-of-bounds, quarantined, and persisted occluded-ghost obstacles) is tested via exact 2D circle-to-rectangle distance against **`R_chk = CAP_RADIUS_MAX_MM (16.0) + 1.5 = 17.5 mm`** (`43.5 mm` nominal X center-to-center clearance for Ø 32 mm caps), yielding `blocked_sides ∈ {0, 1, 2}`.
   - Candidate selection sorts lexicographically by `(previously_retried, blocked_sides, distance_from_current_xy, -nearest_neighbor_distance)` — strictly peeling clusters from outside-in (`0 → 1 → 2`, where any single-side X-adjacent graze on `blocked=1` is re-acquired on the next bin-side scan) while minimizing travel.
3. **Tool-Offset Occlusion Masking, Obstacle Ghost Persistence & Clear-FOV Park:**
   - During a bin-side scan at `(355, BIN_Y)`, the moving Y gantry bridge spans across the board at **`occluded_board_y = BIN_Y - TOOL_OFFSET_Y_MM`**, occluding a horizontal strip `|y - occluded_board_y| ≤ 35.0 mm`. Fresh detections in this band are masked out, previously observed caps inside that masked strip persist as **occluded obstacle ghosts** across bin-side scans (eliminating the baseline `2/600` = `0.33%` double-pinch failure mode), and retry evaluation is deferred if the just-picked cap lay inside that band.
   - As soon as no unmasked graspable cap remains, the host sends 5B `CMD_PARK_FOR_SCAN` (`0xB5`, refreshing vision liveness every `<= 1.5 s` during transit) so Mega parks at `(0, 0)` and emits `0xA6`, enabling a **mandatory full unoccluded verification scan**. Only when the unoccluded scan confirms zero pickable caps does the host send `CMD_FINISH_SESSION` (`0xB6`) → `CMD_BATCH_COMPLETE` (`0xA3`).
4. **Persistent 3-Attempt Missed-Pick Quarantine & Bounded Finite Termination:**
   - Retry records (`_session_retry_records`) and quarantine zones (`_session_quarantined_zones`) persist across mid-session `PAUSED → RESUME`. If a same-color cap remains within `14.0 mm` of the just-picked coordinate on an unoccluded scan for `MAX_PICK_RETRIES = 3` attempts, that coordinate is **quarantined** for the session remainder (not counted as sorted). Combined with hard ceiling `MAX_SESSION_CYCLES = 200`, the loop is strictly guaranteed to terminate in **`≤ 200` global cycles** (and `≤ min(3 N_0, 200)` for stationary misses).

### 2.4 Inter-Controller Binary Wire Protocol (`packet_protocol.h`)

All packets run at **`115,200` baud, 8N1** and use **CRC-16/CCITT-FALSE** (polynomial `0x1021`, initial value `0xFFFF`, check vector `"123456789" → 0x29B1`):

- **Bidirectional Control Frame (`5 bytes`, `0.43 ms` tx time):**
  - Host → Mega: `[0x5C (1B)][opcode (1B)][seq (1B)][CRC16-LE (2B)]`
  - Mega → Host: `[0x5D (1B)][opcode (1B)][seq (1B)][CRC16-LE (2B)]`
  - Mega's non-blocking RX state machine (`RX_SYNC`..`RX_DISCARD`) completely drains rejected `0x5B`/`0x5A` bodies so arbitrary coordinate bytes (e.g., `0xB4`) can never act as standalone opcodes.
- **Closed-Loop Single-Target Packet (`18 bytes`, `1.56 ms` tx time):**
  `[0x5B (1B)][CapTarget (15B)][CRC16-LE (2B)]`
  Python format: `struct.pack('<B', 0x5B) + struct.pack('<BBHHffB', capId, color, pxX, pxY, boardX_mm, boardY_mm, targetBinId) + struct.pack('<H', crc16)`
- **Legacy Multi-Cap Batch Packet (`6 + 15*N bytes`, `N ≤ 100`):**
  `[BatchHeader 6B: magic=0x5A, batchId(u16), totalCaps(u8), crc16(u16)] + N × CapTarget(15B)`, paced in `32 B` chunks with `2 ms` gaps to protect the Mega's 64 B hardware RX FIFO.

| Opcode / Constant | Hex | Direction | Semantics |
| :--- | :---: | :---: | :--- |
| `FRAME_SYNC_BYTE_1 / 2` | `0x55 / 0xAA` | ESP32 → Teensy | V1 QVGA RGB565 frame sync header `[0x55, 0xAA, Len32_BE, Payload, CRC16_BE]` |
| `CMD_CAPTURE_FRAME` | `0xAA` | Teensy → ESP32 | V1 trigger fresh QVGA capture (flushes 1 stale FB first) |
| `PROTOCOL_MAGIC_BYTE` | `0x5A` | Host → Mega | Legacy multi-cap batch packet header |
| `PROTOCOL_SINGLE_MAGIC` | `0x5B` | Host → Mega | Closed-loop single-cap 18-byte target frame |
| `PROTOCOL_CTRL_H2M_MAGIC` | `0x5C` | Host → Mega | 5-byte CRC16-CCITT Host→Mega control frame sync (`0.43 ms`) |
| `PROTOCOL_CTRL_M2H_MAGIC` | `0x5D` | Mega → Host | 5-byte CRC16-CCITT Mega→Host status/event frame sync (`0.43 ms`) |
| `CMD_BATCH_ACK` | `0xA1` | Mega → Host | Packet CRC16 & reachability bounds valid; motion starting (in `0x5D`) |
| `CMD_BATCH_NACK` | `0xA2` | Mega → Host | CRC mismatch, out-of-bounds, invalid bin, or busy (`RX_DISCARD` drains body) |
| `CMD_BATCH_COMPLETE` | `0xA3` | Mega → Host | Session/batch complete & gantry parked/re-zeroed at `(0,0)` → `STATE_IDLE` |
| `CMD_CAP_PROGRESS` | `0xA4` | Mega → Host | Single cap cycle completed (resets host 25 s per-cap stall timer) |
| `CMD_SCAN_WINDOW_OPEN` | `0xA5` | Mega → Host | Settled `120 ms` at bin with Z raised; trigger parallel overhead scan now |
| `CMD_AWAIT_NEXT` | `0xA6` | Mega → Host | Bin retract or clear-FOV `(0,0)` park complete; ready for next command |
| `CMD_QUERY_STATUS` | `0xB0` | Host → Mega | Poll Mega state before starting or after re-arm (in `0x5C`) |
| `CMD_STATUS_READY` | `0xB1` | Mega → Host | Homed, fault-free, waiting in `STATE_IDLE` |
| `CMD_STATUS_BUSY` | `0xB2` | Mega → Host | Currently homing or executing an active cycle |
| `CMD_STATUS_FAULT` | `0xB3` | Mega → Host | `STATE_FAILSAFE_HALT` or `STATE_HARD_FAULT` latched |
| `CMD_REARM_HOME` | `0xB4` | Host → Mega | Explicit operator unlock/clear + full re-homing request (in `0x5C`) |
| `CMD_PARK_FOR_SCAN` | `0xB5` | Host → Mega | Park at machine `(0,0)` for unoccluded FOV scan → emits `0xA6` |
| `CMD_FINISH_SESSION` | `0xB6` | Host → Mega | Park at machine `(0,0)` + optional re-zero → emits `0xA3` → `STATE_IDLE` |
| `CMD_STATUS_UNHOMED` | `0xB7` | Mega → Host | Cold boot safe state (`STATE_UNHOMED`); actuators off until explicit `0xB4` |
| `CMD_STATUS_UNCONFIGURED` | `0xB8` | Mega → Host | Fail-closed calibration guard active (`MEGA_CALIBRATION_VERIFIED == 0`) |
| `CMD_HEARTBEAT_PING` | `0xF0` | Host → Mega | `250 ms` keep-alive pulse feeding Mega's `1,200 ms` comms watchdog (in `0x5C`) |
| `CMD_RECOVERY_HALT` | `0xEE` | Mega → Host | Comms-loss fail-safe halt latched (`STATE_FAILSAFE_HALT`) |
| `CMD_HARD_FAULT` | `0xEF` | Mega → Host | E-stop, NC limit trip, broken switch wire, or homing fault (`STATE_HARD_FAULT`) |

### 2.5 Arduino Mega 2560 Deterministic FSM, 8-Step Choreography & Safety Policy

- **All 18 `RobotState` Enum States:**
  `STATE_UNHOMED` *(safe cold boot)*, `STATE_IDLE`, `STATE_HOMING`, `STATE_MOVING_TO_CAP`, `STATE_LOWER_Z`, `STATE_GRIP_CAP`, `STATE_LIFT_Z`, `STATE_TRAVERSE_BIN`, `STATE_BIN_SETTLE`, `STATE_LOWER_BIN`, `STATE_RELEASE_CAP`, `STATE_RETRACT_Z`, `STATE_AWAIT_NEXT_TARGET`, `STATE_PARKING_FOR_SCAN`, `STATE_PARKING_HOME`, `STATE_FAILSAFE_PARKING`, `STATE_FAILSAFE_HALT`, `STATE_HARD_FAULT`.

- **8-Step Pick-and-Place Choreography (Per Cap):**

| Step | Mega State(s) | XY Gantry | Z Servo (`CH0`) | Gripper (`CH1`) | Dwell / Condition |
| :---: | :--- | :--- | :--- | :--- | :--- |
| **1** | `STATE_MOVING_TO_CAP` | Move to `boardToMachine(x, y)` | Raised (`180`) | Open (`210`) | Checks `isZSafeForXYMotion()` (`Z_LIMIT_IS_OVERTRAVEL=0` top-retracted check) |
| **2** | `STATE_LOWER_Z` | Stationary | Lower pick (`410`) | Open (`210`) | `350 ms` dwell |
| **3** | `STATE_GRIP_CAP` | Stationary | Lowered (`410`) | Close (`385`) → Hold (`370`) | `300 ms` dwell; relaxes to `PWM_GRIP_HOLD` (`< 250 mA`); `HAS_GRIP_SENSOR` check |
| **4** | `STATE_LIFT_Z` | Stationary | Raise (`180`) | Hold (`370`) | `350 ms` dwell; verifies `isZSafeForXYMotion()` + optional grip retention |
| **5** | `STATE_TRAVERSE_BIN` → `STATE_BIN_SETTLE` | Rapid move to `BIN_X/Y[bin]` (`X=355`) | Raised (`180`) | Hold (`370`) | `120 ms` stationary settle → emits 5B `CMD_SCAN_WINDOW_OPEN` (`0xA5`) |
| **6** | `STATE_LOWER_BIN` | Stationary over bin | Lower bin (`320`) | Hold (`370`) | `250 ms` dwell *(host scans board in parallel; HUD yields)* |
| **7** | `STATE_RELEASE_CAP` | Stationary over bin | Lowered (`320`) | Open (`210`) | `250 ms` dwell *(host finishes OpenCV in parallel)* |
| **8** | `STATE_RETRACT_Z` → `STATE_AWAIT_NEXT_TARGET` | Stationary over bin | Raise (`180`) | Open (`210`) | `300 ms` dwell → emits 5B `CMD_CAP_PROGRESS` (`0xA4`) + `CMD_AWAIT_NEXT` (`0xA6`) |

- **Critical Safety Invariants:**
  1. **Safe Boot (`STATE_UNHOMED`) & Fail-Closed Calibration Guard:** Mega initializes in `STATE_UNHOMED` (`CMD_STATUS_UNHOMED = 0xB7`) with `PIN_STEPPER_EN = HIGH`, `PIN_SERVO_OE = HIGH`, and zero `homeAxes()` in `setup()` so cold boot or USB DTR pulses never move axes unprompted; `#define MEGA_CALIBRATION_VERIFIED 0` blocks motion (`CMD_STATUS_UNCONFIGURED = 0xB8`) until Stages 2 & 3 calibration constants are verified.
  2. **Dual-Pole Hardwired E-Stop:** Pole 1 physically cuts 12V to Branch A (`4 A` fuse) and Branch B (`3 A` fuse) independently of firmware while always-on Branch C (`2 A` fuse) keeps logic alive. Pole 2 (NC to GND on Mega Pin 25 with external `2.2–4.7 kΩ + 100 nF` RC pull-up; `ESTOP_DEBOUNCE_MS = 4 ms` + ≥2 samples) latches `STATE_HARD_FAULT`, disables outputs, emits 5B `CMD_HARD_FAULT` (`0xEF`), and requires physical E-stop release plus explicit 5B `CMD_REARM_HOME` (`0xB4`) + full re-homing.
  3. **Polled NC Limit Switches (Port A — Pins 22, 23, 24):** ATmega2560 Port A (`PA0–PA2`) has **no external or pin-change interrupts**. Wire external `2.2–4.7 kΩ + 100 nF` RC pull-ups; unified `pollDebouncedEstop()` / `pollDebouncedOvertravelLimits()` run every `loop()` pass (`LIMIT_DEBOUNCE_MS = 8 ms` + ≥3 samples). Default `Z_LIMIT_IS_OVERTRAVEL = 0` treats Pin 24 as a top-retracted confirmation switch before XY motion.
  4. **Step- & Time-Bounded Homing + Session-End Re-Zero:** Pre-homing `+10 mm` backoff checks for broken switch wires; negative seek at `400 steps/s` (`20 mm/s`) is clamped to `MAX_HOMING_SEEK_X_MM = 395 mm` / `MAX_HOMING_SEEK_Y_MM = 325 mm` with `HOMING_TIMEOUT_MS = 23000 ms`; post-home `+3 mm` backoff verifies switches re-close (`LOW`); `REZERO_ON_SESSION_FINISH = 1` re-zeros within `≤ 25 mm` at session end.
  5. **Comms-Loss Watchdog (`COMMS_TIMEOUT_MS = 1200 ms`) & V2 Guarded Heartbeat:** V2 decouples RX polling to `~15 ms` (`RX_POLL_INTERVAL_S = 0.015`) while `_GuardedHeartbeatSupervisor` feeds 5B `0xF0` every `250 ms` under `_uart_lock` with a `3.5 s` vision liveness deadline (`~4.7 s` worst-case combined cutoff; refreshed every `<= 1.5 s` during parks). On Mega heartbeat loss (`> 1.2 s`), Mega finishes **only the single currently active commanded cap cycle**, parks at `(0, 0)` (`STATE_FAILSAFE_PARKING`), disables `PIN_STEPPER_EN = HIGH`, and latches `STATE_FAILSAFE_HALT` until explicit 5B `CMD_REARM_HOME` (`0xB4`). Returning heartbeats **never** auto-resume motion.

### 2.6 V2 Local 3.5" SPI Touch LCD HUD (`lcd_hud.py`)
- Runs natively on **Raspberry Pi OS Lite (64-bit Bookworm)** with **zero Desktop/X11/Chromium** (`<20 MB` RAM) via kernel DRM framebuffer (`dtoverlay=piscreen,drm,speed=18000000,rotate=90` → `/dev/fb0`).
- Because pushing `480×320×16 b` over 18 MHz SPI takes **`136.5 ms`** raw wire time (`7.3 fps` ceiling), `lcd_hud.py` defaults to **`5 fps` (`DEFAULT_HUD_FPS = 5.0`)** with `_needs_redraw()` dirty-frame skipping and yields SPI/CPU via **`suspend_blit()`** during active vision captures.
- Probes `/dev/fb0` via Linux `FBIOGET_VSCREENINFO` & `FBIOGET_FSCREENINFO` ioctls (with sysfs fallback) to pack BGR frames into native 16-bpp RGB565 or 32-bpp BGRA/RGBA respecting padded `line_length` row strides.
- Renders a `480×320` layout: `300×300` board canvas (`1.0 px/mm`) with detected caps, safe pick bounds, animated trapezoidal gantry/gripper position, `TOOL_OFFSET`-shifted Y-bridge occlusion band (`occluded_y_mm`), and a `160 px` right sidebar with live R/Y/G/B bin counts, explicit `"UNHOMED"` / fault banners, and 3 XPT2046 resistive touch controls (`PAUSE/RESUME`, **2-tap confirmed `RE-ARM`** within `3.0 s` window, `VIEW MODE`).

---

## Section 3: Items Used — Complete Bills of Materials (V2 & V1)

### 3.1 Version 2 Complete Bill of Materials (Primary Architecture — 19 Line Items)

| # | Component Name | Qty | Engineering Specification / SKU Notes | System Role | Status |
| :-: | :--- | :-: | :--- | :--- | :---: |
| **01** | **Raspberry Pi Zero 2 W + 16 GB microSD** | 1 | Quad-Core ARM Cortex-A53 @ 1.0 GHz, 512 MB LPDDR2, Class 10 16 GB SD (Bookworm 64-bit OS Lite) | Consolidated vision SBC, OpenCV pipeline, closed-loop planner, native SPI LCD HUD | Owned |
| **02** | **Arduino Mega 2560 Rev3** | 1 | ATmega2560 @ 16 MHz, 54 Digital I/O, 4 Hardware UARTs, USB Type-B (`ATmega16U2` or `CH340G`) | Deterministic XY stepper pulse engine, homing, polled NC limits, E-stop latch, servo choreography | Owned |
| **03** | **PCA9685 16-Channel PWM Driver** | 1 | NXP PCA9685, 12-bit 50 Hz I2C (`0x40`, 400 kHz Fast-Mode), active-LOW `OE` pin | Jitter-free hardware PWM generation for Z-axis and parallel gripper servos | Owned |
| **04** | **MG90S Metal-Gear Micro Servos** | 2 | Metal-gear micro servo (`~1.8–2.2 kg·cm`; verify SKU voltage — original TowerPro rated `4.8 V` nominal) | `CH0`: Z-axis 40 mm crank-slider lift; `CH1`: dual-finger parallel X-jaw gripper | Owned |
| **05** | **12V 10A Industrial SMPS** | 1 | 120 W switched-mode enclosed DC power supply | Primary DC bus feeding Branch A (steppers + LED) and Branch B (5V/5A Servo Buck) | Owned |
| **06** | **Diffused White LED Light Plate** | 1 | Uniform overhead shadow-free diffused white LED panel (powered from 12V SMPS side) | Stabilizes HSV color segmentation and eliminates glossy specular rings on plastic caps | Owned |
| **07** | **8MP Sony IMX219 160° Camera Module** | 1 | Sony IMX219 8MP 160° wide-angle FOV CSI module (Robu.in `~₹1,489`; alt: USB webcam via hub) | Top-down `640×480` RGB888 full-board capture into Pi Zero 2 W MIPI CSI-2 | Purchase |
| **08** | **Pi Zero 22-Pin to 15-Pin CSI Cable** | 1 | 15–30 cm FFC adapter ribbon (`0.5 mm` 22-pin Pi Zero port → `1.0 mm` 15-pin IMX219 port, `~₹69`) | Connects IMX219 camera module to Pi Zero 2 W 22-pin CSI-2 connector | Purchase |
| **09** | **NEMA 17 Stepper Motors** | 2 | 40 mm body, `1.8°/step` (200 steps/rev), `1.3 A/phase`, `~4.2 kg·cm` holding torque | X-axis carriage & Y-axis moving bridge linear actuation | Purchase |
| **10** | **TMC2208 V1.2 SilentStepStick Drivers** | 2 | Trinamic TMC2208 with aluminum heatsink (verify exact carrier `R_sense`, typically `R110 = 0.11 Ω`) | Silent StealthChop2 **`1/4` microstepping (`MS1=GND, MS2=VIO`)** + 1/256 MicroPlyer | Purchase |
| **11** | **GT2 Timing Belts & 20T Pulleys** | 2 sets | 6 mm width GT2 belt (`2 mm` pitch), 20-tooth 5 mm bore pulleys + idlers | `40.0 mm/rev` precision linear transmission (**`20.0 steps/mm`** nominal @ `1/4`) | Purchase |
| **12** | **2020 Aluminum Extrusions** | 1 set | Anodized 2020 V-slot / T-slot profiles + corner gussets & T-nuts | Rigid `500 × 500 × 500 mm` outer Cartesian gantry frame | Purchase |
| **13** | **Linear Rails or V-Wheels** | 2 sets | Delrin V-wheel gantry carriage kits or MGN12H linear rails | Low-friction X carriage and Y moving-bridge linear guidance | Purchase |
| **14** | **5V / 5A DC-DC Buck Converter** | 1 | Step-down `12V → 4.8–5.0 V`, `5A` continuous (`3 A` branch fuse, switched upstream by E-Stop Pole 1) | Dedicated Branch B servo power rail (`PCA9685 V+` + `1,000 µF` bulk cap) | Purchase |
| **15** | **Always-On `12V → 5.1V / 3A` DC-DC Buck** | 1 | Regulated step-down buck tapped upstream of E-Stop Pole 1 (`2 A` fuse) + short `≤ 0.5 m` `20 AWG` Micro-USB pigtail | Always-on Branch C logic rail into Pi `PWR IN` → 3.5" LCD + IMX219 + Mega USB-B (`~0.95–1.18 A` peak; replaces USB powerbank) | Purchase |
| **16** | **Shielded USB-A-to-USB-B Cable** | 1 | `≤ 0.5–1.0 m` ferrite-shielded Type-A Male to Type-B Male (+ optional removable `10 µF` `RESET–GND` cap) | Direct V2 `/dev/capsorter_mega` binary link from OTG adapter to Mega USB-B | Purchase |
| **17** | **NC Limit Switches & Dual-Pole E-Stop** | 3 + 1 | 3× roller-lever NC microswitches (`Z` default top-retracted) + 1× dual-pole latching NC E-Stop (`≥ 10A DC`) + external `2.2–4.7 kΩ / 100 nF` RC pull-ups | Polled RC-filtered X/Y/Z NC limits (Pins 22–24); Pole 1 hard-cuts 12V; Pole 2 signals Pin 25 | Purchase |
| **18** | **3.5" SPI Touch Screen LCD (V3.0)** | 1 | `480×320` HVGA TFT, ILI9486 SPI (verify exact IC) + XPT2046 resistive touch (26-pin header, Robu.in SKU `76167`, `~₹989`) | Local offline `5 fps` dirty-throttled gantry/cap HUD + Pause / 2-tap Re-Arm / View UI | Purchase |
| **19** | **Official Micro-USB OTG Adapter** | 1 | Raspberry Pi Official Micro-USB Male to USB-A Female OTG cable | Exposes USB-A host port from Pi Zero 2 W inner `USB` DATA port for Mega USB-B link | Purchase |

### 3.2 Version 1 Delta Components (Replaces V2 Items #01, #07, #08, #15, #16, #18, #19)

| # | Component Name | Qty | Engineering Specification | System Role in V1 |
| :-: | :--- | :-: | :--- | :--- |
| **V1-A** | **Teensy 4.1** | 1 | NXP i.MX RT1062 ARM Cortex-M7 @ 600 MHz, 1 MB SRAM (**3.3V ONLY — no 5V-tolerant pins**) | Bare-metal C++ HSV vision, L1 chamfer split, 4-pt DLT homography & closed-loop planner |
| **V1-B** | **ESP32-CAM (AI-Thinker)** | 1 | ESP32-D0WDQ6 (240 MHz) + OV2640 + external PSRAM | Top-down `320×240` RGB565 UART2 (`921,600` baud) frame streamer |
| **V1-C** | **5V / 3A Logic Buck Converter** | 1 | Step-down `12V → 5.0 V`, `3A` (always-on, bypasses E-Stop Pole 1) | Branch C regulated 5V rail powering Teensy `VIN`, ESP32-CAM `5V`, Mega `5V` pin (NOT `VIN`), PCA9685 `VCC` |
| **V1-D** | **4-Ch Bidirectional Level Shifter** | 1 | 4-channel `3.3V ⇄ 5.0V` MOSFET translator (e.g., BSS138; `LV=3.3V`, `HV=5.0V`) | **MANDATORY** on BOTH `TX1` and `RX1` between Teensy 4.1 (3.3V) and Mega `Serial1` (5V) |

### 3.3 Mandatory Mechanical, Protection & Wiring Consumables (Both Versions)
- **Workspace Plate:** `300 × 300 mm` flat plate coated in neutral **matte dark grey / charcoal** finish (replacing bare warm plywood so background grain cannot overlap yellow/red HSV hues; 4 high-contrast corner fiducials + `≥ 4` interior check-point marks) + 4 external color sorting bins (`Red, Yellow, Green, Blue`).
- **3D-Printed Parts (PETG / TPU):** Gantry carriages, Z-axis crank-slider linkage, geared dual-finger parallel gripper jaws, compliant **TPU / spring** jaw finger pads (`< 250 mA` holding current at `PWM_GRIP_HOLD`), overhead camera mount, Z-axis mechanical counterbalance spring / physical stop (guards against gravity drop when E-stop cuts servo power).
- **Decoupling, RC Noise Filtering & Per-Branch Fusing:** `2× 100 µF` low-ESR electrolytic capacitors (TMC2208 `VMOT–GND`), `1× 1,000 µF` bulk capacitor (`PCA9685 V+–GND`), `4× 2.2–4.7 kΩ` pull-up resistors + `4× 100 nF` capacitors (external RC filters on Mega Pins 22–25), inline fuses (`10 A` main `16 AWG`, `4 A` Branch A `18 AWG`, `3 A` Branch B `18–20 AWG`, `2 A` Branch C `20 AWG`), optional removable `10 µF` `RESET–GND` cap, concrete USB backfeed guard (disconnect jumper / Schottky OR diode / data-only USB cable), `22 AWG` signal wiring, star-ground terminal block.
- **Optional Future Expansion Sensors (disabled by default in firmware):**
  - Positive-end NC limit switches on Mega Pins `27` (`X_MAX`) & `28` (`Y_MAX`) → `#define ENABLE_MAX_ENDSTOPS 1`.
  - Gripper cap-presence microswitch on Mega Pin `26` (`PIN_GRIP_SENSE`, active-LOW) → `#define HAS_GRIP_SENSOR 1`.
  - V1 operator panel Re-Arm pushbutton on Teensy Pin `2` → `#define ENABLE_V1_REARM_BTN 1`.

---

## Section 4: Electrical Architecture, Power Tree & Complete Pin-by-Pin Wiring

### 4.1 Three-Branch Common Star-Ground Power Tree

> **CRITICAL TERMINOLOGY & SAFETY NOTE:** The three power branches provide **noise decoupling via separate fused regulated branches sharing a single-point Common Star Ground (`< 0.5 Ω`)** — they are **NOT** galvanically isolated.

```text
+-------------------+
| 12V / 10A SMPS    |----(+)----+--[10A Main (16AWG)]--+--[E-STOP POLE 1 (NC Latching)]--+--[4A (18AWG)]---> BRANCH A: 2x TMC2208 VMOT (+100uF ea)
|    (120 W)        |           |                      |                                 |                             + 12V Diffused LED Plate
+-------------------+           |                      |                                 +--[3A (18-20AWG)]-> BRANCH B: 5V/5A Buck (4.8-5.0V)
         |                      |                      |                                                                -> PCA9685 V+ (+1000uF)
        (-V)                    |                      |                                                                -> 2x MG90S Servo Power
         |                      |                      |
         |                      |                      +--[UPSTREAM OF E-STOP, 2A Fuse (20AWG)]--> BRANCH C (Always-On Logic):
         |                      |                           |-- V1: 12V->5V/3A Buck -> Teensy VIN, ESP32 5V, Mega 5V (NOT VIN!), PCA VCC
         |                      |                           +-- V2: 12V->5.1V/3A Buck --(<=0.5m 20AWG pigtail)--> Pi Zero 2 W PWR IN
         |                      |                                    |-- 3.5" SPI Touch LCD (Pins 1-26)
         |                      |                                    |-- 8MP IMX219 CSI Camera
         |                      |                                    +-- Inner USB OTG -> USB-A/B -> Mega USB-B (500mA polyfuse)
         |                      |                                          (Powers Mega + PCA9685 VCC + TMC2208 VIO;
         |                      |                                           LEAVE Mega 5V & VIN UNCONNECTED EXTERNALLY!)
         v
=== SINGLE-POINT COMMON STAR GROUND (< 0.5 Ohm continuity across ALL returns) ===
    Ties: 12V SMPS (-V) + Branch B/C Buck (-V) + TMC2208 GND + PCA9685 GND + Mega GND (+ V1 Teensy/ESP32/Shifter GND)
```

#### Mandatory Power-Up & Flashing Safety Rules (V2)
1. **No Dual-5V Backfeed:** Never wire an external `5V` buck or `VIN` supply to Arduino Mega `5V`, `VIN`, or DC barrel jack while Mega is connected via USB-B to the Pi Zero 2 W.
2. **Power-On Sequence & Safe Boot:** Plug Mega USB-B into the Pi OTG adapter **before** switching on `12V` SMPS (always-on Branch C trims to `5.10 V ± 0.05 V` under load). Mega boots safely into `STATE_UNHOMED` (`CMD_STATUS_UNHOMED = 0xB7`) holding `PIN_STEPPER_EN = HIGH` and `PIN_SERVO_OE = HIGH` until explicit operator `CMD_REARM_HOME` (`0xB4`).
3. **Concrete USB Backfeed Guard When Flashing:** Always turn **12V SMPS OFF** and **unplug Mega USB-B from the Pi OTG adapter** (or use a disconnect jumper / Schottky OR diode / data-only USB cable, and remove any optional `10 µF` `RESET–GND` cap) before plugging Mega into a laptop for Arduino IDE uploads.

### 4.2 TMC2208 Stepper Driver `V_ref` Calibration (ADI/Trinamic Rev 1.13)

1. Confirm microstepping straps **`MS1 = GND`** and **`MS2 = VIO`** (**`1/4` microstepping** = `20.0 steps/mm` on 20T GT2 pulley, 1/256 internal MicroPlyer).
2. Inspect exact sense resistor `R_sense` on your TMC2208 carrier PCB (typically marked `R110` = `0.11 Ω`).
3. Compute `I_RMS` and `V_ref` using the official ADI/Trinamic Rev 1.13 datasheet equation:
   $$I_{\mathrm{RMS}} = \frac{0.325\text{ V}}{R_{\mathrm{sense}} + 0.03\,\Omega} \cdot \frac{1}{\sqrt{2}} \cdot \frac{V_{\mathrm{ref}}}{2.5\text{ V}} \quad\Longleftrightarrow\quad V_{\mathrm{ref}} = I_{\mathrm{RMS}} \cdot \frac{2.5\sqrt{2}\,(R_{\mathrm{sense}} + 0.03)}{0.325}$$

| Target `I_RMS` (`R_sense = 0.11 Ω`) | Set `V_ref` (GND to Pot) | Recommended Operating Mode |
| :---: | :---: | :--- |
| `0.50 A` | `0.76 V` | Cool initial bench bring-up (recommended start) |
| `0.70 A` | `1.07 V` | Moderate NEMA 17 GT2 gantry sorting |
| `0.75 A` | **`1.14 V`** | Nominal target current (`1.1422 V`; `research_paper` baseline) |
| `0.85 A` | `1.30 V` | High torque (heatsink + thermal monitoring mandatory) |

### 4.3 Complete Pin-by-Pin Hardware Wiring Matrix

#### Table A — Version 2 Front-End Wiring (Pi Zero 2 W + IMX219 + 3.5" LCD + Direct USB-B)

| Subsystem Interface | Source Board / Pin | Destination Board / Pin | Signal / Bus | Voltage / Safety Rule |
| :--- | :--- | :--- | :--- | :--- |
| **IMX219 Camera → Pi Zero 2 W** | 15-Pin IMX219 FPC | Pi Zero 2 W 22-Pin CSI Port | 2-Lane MIPI CSI-2 + I2C | `1.8V/3.3V`; requires 22-to-15 pin Pi Zero FFC cable |
| **Branch C Buck → Pi Zero 2 W** | Always-on `12V→5.1V/3A` Buck (`2 A` fuse, `≤0.5 m` `20 AWG` pigtail) | Pi Micro-USB **`PWR IN`** | Always-On Branch C `5.1V` DC Logic | Tapped upstream of E-Stop Pole 1; LCD covers GPIO Pins 1–26; verify `vcgencmd get_throttled == 0x0` |
| **Pi Zero 2 W ⇄ 3.5" Touch LCD** | GPIO Header Pins `1–26` | 3.5" LCD V3.0 26-Pin Header | SPI0 ILI9486 (verify exact IC; `MOSI 10, SCLK 11, CE0 8, RS 24, RST 25`) + XPT2046 (`MISO 9, CE1 7, IRQ 17`) | `3.3V` SPI / `5V` BL; Bookworm `dtoverlay=piscreen,drm,speed=18000000,rotate=90` (`136.5 ms` → `5 fps` HUD) |
| **Pi Zero 2 W ⇄ Mega 2560** | Pi Inner Micro-USB **`USB`** DATA | Official OTG → Shielded USB-A/B → Mega **USB-B** | Direct USB Serial `/dev/capsorter_mega` @ `115,200` 8N1 (`0x5B` + 5B `0x5C/0x5D` CRC16) | `5V` USB + `D+/D-`; **No shifter needed**; `VISION_USE_USB_SERIAL=1`; genuine Mega `2341`/`2a03` udev `-hupcl`; `dtr=False`; backfeed guard when flashing |
| **Common Star Ground** | Mega `GND`, PCA9685 `GND`, TMC2208 `GND` | 12V SMPS `-V` & Branch B/C Buck `-V` Star Point | Shared `0V` Reference | Must measure `< 0.5 Ω`; leave Mega `5V` & `VIN` unconnected externally |

#### Table B — Version 1 Front-End Wiring (ESP32-CAM + Teensy 4.1 + Level Shifter)

| Subsystem Interface | Source Board / Pin | Destination Board / Pin | Signal / Bus | Voltage / Safety Rule |
| :--- | :--- | :--- | :--- | :--- |
| **Branch C 5V/3A Buck → V1 Logic** | Buck `5V+` (`2 A` fuse) & `GND` | ESP32-CAM `5V`, Teensy `VIN`, Mega `5V` pin, PCA9685 `VCC` | Regulated 5.0V Logic (always-on, upstream of E-Stop Pole 1) | Feed Mega `5V` pin (NOT `VIN`); enforce concrete USB backfeed guard (jumper / Schottky OR / data-only cable); tie Star GND |
| **ESP32-CAM → Teensy 4.1** | ESP32 `GPIO13 (TX2)` | Teensy `Pin 7 (RX2)` | UART2 `921,600` baud RGB565 stream | `3.3V` Direct; PSRAM required; disable SD card; remove `GPIO0–GND` jumper after flash |
| **Teensy 4.1 → ESP32-CAM** | Teensy `Pin 8 (TX2)` | ESP32 `GPIO14 (RX2)` | Capture trigger (`0xAA`) | `3.3V` Direct |
| **Level Shifter Reference** | Teensy `3.3V` & Mega `5V` | Shifter `LV`, `HV`, `GND` | Bidirectional MOSFET Reference | Both `LV-GND` and `HV-GND` tied to Star GND |
| **Teensy 4.1 → Mega 2560** | Teensy `Pin 1 (TX1)` | Shifter `LV1 → HV1` → Mega `Pin 19 (RX1)` | `115,200` baud `0x5B`/`0x5A` targets & 5B `0x5C` control/pings | `3.3V → 5.0V` shifted; `VISION_USE_USB_SERIAL=0` on Mega |
| **Mega 2560 → Teensy 4.1** | Mega `Pin 18 (TX1)` | Shifter `HV2 → LV2` → Teensy `Pin 0 (RX1)` | 5B `0x5D` CRC16 ACK/NACK/Scan/Fault replies | **MANDATORY `5.0V → 3.3V` shift! Teensy 4.1 has ZERO 5V-tolerant pins!** |
| **Optional V1 Re-Arm Button** | Momentary NO button to GND | Teensy `Pin 2` (`PIN_V1_REARM_BTN`) | Active-LOW `INPUT_PULLUP` | Optional (`ENABLE_V1_REARM_BTN = 1`); USB Serial `REARM` is always active |

#### Table C — Shared Arduino Mega 2560 Motion, Servo, Limit & Safety Wiring (Identical in V1 & V2)

| Subsystem Interface | Mega 2560 Pin | Destination Pin | Signal / Bus | Voltage / Safety Rule |
| :--- | :--- | :--- | :--- | :--- |
| **X-Axis Stepper Driver** | `Pin 2` (`PIN_X_STEP`), `Pin 5` (`PIN_X_DIR`) | TMC2208_X `STEP`, `DIR` | `5.0V` Digital (`20 steps/mm`, `1.4 kHz` max) | `MS1=GND, MS2=VIO` (`1/4`); `VMOT=12V` (`4 A` fuse) + `100 µF`; `VIO=5V` |
| **Y-Axis Stepper Driver** | `Pin 3` (`PIN_Y_STEP`), `Pin 6` (`PIN_Y_DIR`) | TMC2208_Y `STEP`, `DIR` | `5.0V` Digital (`20 steps/mm`, `1.4 kHz` max) | `MS1=GND, MS2=VIO` (`1/4`); `VMOT=12V` (`4 A` fuse) + `100 µF`; `VIO=5V` |
| **Shared Stepper Enable** | `Pin 8` (`PIN_STEPPER_EN`) | Both TMC2208 `EN` pins | Active-LOW (`5.0V`) | Held `HIGH` (disabled) in `STATE_UNHOMED`, halt, and fault |
| **PCA9685 I2C + OE** | `Pin 20` (`SDA`), `Pin 21` (`SCL`), `Pin 9` (`PIN_SERVO_OE`) | PCA9685 (`0x40`) `SDA`, `SCL`, `OE` | `400 kHz` I2C + Active-LOW OE | `VCC=5V` logic; `V+=4.8–5.0V` Branch B Buck (`3 A` fuse) + `1,000 µF`; `OE=HIGH` at boot/fault |
| **Z-Axis Servo** | PCA9685 `CH0` | MG90S #1 Signal | `50 Hz` 12-bit PWM (`V+` power) | Ticks: `180` Raised, `410` Pick, `320` Bin (tune in Stage 2; fit Z counterbalance) |
| **Gripper Servo** | PCA9685 `CH1` | MG90S #2 Signal | `50 Hz` 12-bit PWM (`V+` power) | Ticks: `210` Open (36 mm), `385` Close, `370` `PWM_GRIP_HOLD` (`< 250 mA` compliant jaws) |
| **X / Y / Z NC Limit Switches** | `Pin 22` (`X`), `Pin 23` (`Y`), `Pin 24` (`Z`) | NC Microswitches (`COM` → Star GND) | **External `2.2–4.7 kΩ` + `100 nF` RC** (Port A, polled) | `LOW` = closed/normal, `HIGH` = triggered or broken wire; `8 ms` debounce; **`Z_LIMIT_IS_OVERTRAVEL = 0` default** |
| **Dual-Pole E-Stop Aux Sense** | `Pin 25` (`PIN_ESTOP`) | E-Stop Pole 2 NC (`COM` → Star GND) | **External `2.2–4.7 kΩ` + `100 nF` RC** (polled) | Pole 1 hard-cuts 12V Branches A & B; Pole 2 `4 ms` debounce latches `STATE_HARD_FAULT` |
| **Optional Grip Sensor** | `Pin 26` (`PIN_GRIP_SENSE`) | Gripper microswitch to GND | Active-LOW `INPUT_PULLUP` | Disabled (`HAS_GRIP_SENSOR = 0`) by default until fitted |
| **Optional Max Endstops** | `Pin 27` (`X_MAX`), `Pin 28` (`Y_MAX`) | Positive-end NC switches to GND | External `2.2–4.7 kΩ` + `100 nF` RC | Disabled (`ENABLE_MAX_ENDSTOPS = 0`) by default until fitted |

---

## Section 5: Pinned Toolchains, OS Setup & Upload / Deployment Instructions

### 5.1 Pinned Software & Toolchain Baseline

| Target Board | Core / OS Runtime | Required Pinned Libraries |
| :--- | :--- | :--- |
| **Arduino Mega 2560 (V1 & V2)** | `arduino:avr` **1.8.6** (Arduino IDE 2.3.x / CLI) | `AccelStepper` **1.64**, `Adafruit PWM Servo Driver Library` **3.0.2** |
| **Raspberry Pi Zero 2 W (V2)** | Raspberry Pi OS **Lite** Bookworm (64-bit, Python 3.11) | `python3-opencv` 4.x, `python3-numpy` 1.24+, `python3-serial` 3.5, `python3-picamera2` 0.3.x |
| **ESP32-CAM (V1)** | `arduino-esp32` **2.0.17** (Board: *AI Thinker ESP32-CAM*, **PSRAM: Enabled**) | Bundled `esp32-camera` 2.0.x |
| **Teensy 4.1 (V1)** | Teensyduino **1.59** (Arduino IDE 2.3.x / CLI) | Standard Teensy core |

### 5.2 Quick Upload & Deployment Commands

1. **Arduino Mega 2560 Upload Notes:**
   - Ensure `#define VISION_USE_USB_SERIAL 1` for **V2** (default) or `0` for **V1**, confirm `#define Z_LIMIT_IS_OVERTRAVEL 0` for Pin 24 top-retracted switch, and set `#define MEGA_CALIBRATION_VERIFIED 1` once Stages 2 & 3 constants are entered.
   - Paste your bench-measured Stage 2 & Stage 3 constants (`PWM_Z_*`, `PWM_GRIP_OPEN/HOLD/CLOSE`, `STEPS_PER_MM_X/Y` `20.0f` nominal @ `1/4`, `TOOL_OFFSET_X/Y_MM`, `BIN_X/Y_MM`).
   - If compiling inside Arduino IDE directly from `mega_motion/`, copy `firmware/common/packet_protocol.h` into `firmware/mega_motion/` and update `#include "../common/packet_protocol.h"` to `#include "packet_protocol.h"` (or keep relative layout when building with Arduino CLI).
   - **Disconnect Mega USB-B from Pi Zero 2 W (concrete USB backfeed guard), turn 12V SMPS OFF, and remove any `10 µF` `RESET–GND` cap before flashing from a laptop.**

2. **Raspberry Pi Zero 2 W (V2) Setup Commands:**
   ```bash
   sudo apt update
   sudo apt install -y python3-opencv python3-numpy python3-serial python3-picamera2
   sudo usermod -aG dialout,video,input $USER
   sudo cp firmware/v2_pizero2w/99-capsorter-mega.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   sudo cp firmware/v2_pizero2w/capsorter_vision.service /etc/systemd/system/
   sudo systemctl daemon-reload
   ```
   Edit `/boot/firmware/config.txt` (Bookworm OS Lite — do **NOT** install Desktop/Chromium or legacy `LCD-show`/`fbcp`):
   ```ini
   dtparam=spi=on
   # Comment out vc4-kms-v3d if 3.5" SPI LCD is the sole display:
   #dtoverlay=vc4-kms-v3d
   dtoverlay=piscreen,drm,speed=18000000,rotate=90
   ```
   Reboot, verify `vcgencmd get_throttled` returns `throttled=0x0` on the always-on `5.1V/3A` Branch C buck, and verify `/dev/capsorter_mega` and `/dev/fb0` exist.

3. **V2 Calibration & Autonomous Launch Commands:**
   ```bash
   # Calibrate 8MP IMX219 160-deg CSI camera (min_images >= 12 + mandatory >= 4 interior check points):
   python3 firmware/v2_pizero2w/fisheye_calibrate.py \
     --camera-type picamera2_imx219 --lens-model fisheye \
     --checkerboard-glob "calib_csi/*.png" --pattern 9x6 --square-mm 25 \
     --corners "uTL,vTL;uTR,vTR;uBR,vBR;uBL,vBL" \
     --check-points-px "uC0,vC0;uC1,vC1;uC2,vC2;uC3,vC3" \
     --check-points-mm "100,100;200,100;200,200;100,200" \
     --camera-height-mm 350 --cap-height-mm 13 \
     --tool-offset-x 0 --tool-offset-y 0 \
     --out /home/pi/capsorter/calibration_csi_imx219.npz

   # Launch autonomous V2 closed-loop sorter with native 5 fps 3.5" SPI Touch LCD HUD:
   python3 firmware/v2_pizero2w/pi_zero_vision.py \
     --calib /home/pi/capsorter/calibration_csi_imx219.npz \
     --camera-type picamera2_imx219 \
     --serial-port auto \
     --enable-lcd --fb-device /dev/fb0
   ```

---

## Section 6: Complete Verbatim Production Firmware to Upload (9 Core Files)

Every file below is embedded **100% verbatim** from the workspace repository for exact line-by-line review.

### 6.1 Shared Binary Protocol & CRC16 Header (`packet_protocol.h`)

- **Repository Path:** `firmware/common/packet_protocol.h`
- **Target Device / Role:** Shared by Arduino Mega 2560 (V1 & V2), Teensy 4.1 (V1), ESP32-CAM (V1); mirrored identically in `pi_zero_vision.py` (V2)
- **Length:** 125 lines
- **Upload / Execution Notes:** Place alongside sketch folder (`../common/packet_protocol.h`, or copy into Arduino IDE sketch folder and change include to `"packet_protocol.h"`).

```cpp
// =========================================================================
// packet_protocol.h - Shared Inter-Controller Wire Definitions (V1 & V2)
// Ensures Type Safety, CRC16-CCITT Checking, Framed Control & Supervision
// Python Packing Formats:
//   ControlFrame: struct.pack('<BBBH', magic, opcode, seq, crc16)           [5B]
//                 magic = 0x5C (Host->Mega) or 0x5D (Mega->Host); CRC over first 3B
//   SingleTarget: struct.pack('<B', 0x5B) + CapTarget[15B] + struct.pack('<H', crc16) [18B]
//   BatchHeader : struct.pack('<BHBH', magic, batchId, totalCaps, crc16)    [6B]
//   CapTarget   : struct.pack('<BBHHffB', id, color, pxX, pxY, x_mm, y_mm, bin) [15B]
// =========================================================================
#ifndef PACKET_PROTOCOL_H
#define PACKET_PROTOCOL_H

#include <stdint.h>

// Shared Batch Capacity & Continuous Board Reachability Limits
#define MAX_BATCH_CAPS         100    // Maximum CapTarget entries accepted in one legacy batch
#define BOARD_SIZE_MM          300.0f // Continuous 300x300 mm open flat sorting workspace
#define CAP_DIAMETER_NOM_MM     30.0f // Nominal beverage bottle cap outer diameter (28-32 mm)
#define CAP_RADIUS_MAX_MM       16.0f // Worst-case Ø32 mm bottle cap radius for jaw clearance checks
#define SAFE_PICK_MIN_X_MM      18.0f // Min safe cap center X (keeps rim inside plate & clear of X-home)
#define SAFE_PICK_MAX_X_MM     282.0f // Max safe cap center X (keeps rim inside 300 mm plate)
#define SAFE_PICK_MIN_Y_MM      18.0f // Min safe cap center Y (keeps rim inside plate & clear of Y-home)
#define SAFE_PICK_MAX_Y_MM     282.0f // Max safe cap center Y (keeps rim inside 300 mm plate)

// Frame, Control, Legacy Batch & Closed-Loop Single-Target Magic Bytes
#define FRAME_SYNC_BYTE_1       0x55
#define FRAME_SYNC_BYTE_2       0xAA
#define PROTOCOL_MAGIC_BYTE     0x5A  // Legacy multi-cap batch packet header
#define PROTOCOL_SINGLE_MAGIC   0x5B  // Closed-loop single-cap target: [0x5B][CapTarget 15B][CRC16 2B]
#define PROTOCOL_CTRL_H2M_MAGIC 0x5C  // Framed 5B CRC16 Host -> Mega control command
#define PROTOCOL_CTRL_M2H_MAGIC 0x5D  // Framed 5B CRC16 Mega -> Host status/reply packet

// Inter-Controller Command, Handshake & Supervision Opcodes
// All Host <-> Mega control opcodes below travel inside 5B CRC16 ControlFrames (0x5C / 0x5D).
#define CMD_CAPTURE_FRAME       0xAA  // Teensy -> ESP32-CAM: Trigger fresh QVGA capture
#define CMD_BATCH_ACK           0xA1  // Mega -> Vision Host: Packet CRC16 & bounds valid, starting motion
#define CMD_BATCH_NACK          0xA2  // Mega -> Vision Host: CRC16 mismatch, out-of-bounds target, or busy
#define CMD_BATCH_COMPLETE      0xA3  // Mega -> Vision Host: Session/batch finished & gantry parked at (0,0)
#define CMD_CAP_PROGRESS        0xA4  // Mega -> Vision Host: One cap cycle completed (resets stall timer)
#define CMD_SCAN_WINDOW_OPEN    0xA5  // Mega -> Vision Host: Stationary at bin (Z raised, settled); capture fresh frame now
#define CMD_AWAIT_NEXT          0xA6  // Mega -> Vision Host: Bin retract (or clear-FOV park) complete; ready for next command

#define CMD_QUERY_STATUS        0xB0  // Vision Host -> Mega: Query readiness/unhomed/fault state
#define CMD_STATUS_READY        0xB1  // Mega -> Vision Host: Homed, fault-free, ready in STATE_IDLE
#define CMD_STATUS_BUSY         0xB2  // Mega -> Vision Host: Homing or actively executing a session/batch
#define CMD_STATUS_FAULT        0xB3  // Mega -> Vision Host: Fail-safe halt or hard fault latched
#define CMD_REARM_HOME          0xB4  // Vision Host -> Mega: Explicit operator re-arm & re-home request (CRC16 framed!)
#define CMD_PARK_FOR_SCAN       0xB5  // Vision Host -> Mega: Move to clear-FOV (0,0) and emit CMD_AWAIT_NEXT
#define CMD_FINISH_SESSION      0xB6  // Vision Host -> Mega: Park at (0,0), optional home re-zero, emit CMD_BATCH_COMPLETE -> STATE_IDLE
#define CMD_STATUS_UNHOMED      0xB7  // Mega -> Vision Host: Booted unhomed (actuators disabled; requires explicit CMD_REARM_HOME)
#define CMD_STATUS_UNCONFIGURED 0xB8  // Mega -> Vision Host: MEGA_CALIBRATION_VERIFIED=0 (fail-closed until bench calibrated)

#define CMD_HEARTBEAT_PING      0xF0  // Vision Host -> Mega: 250ms keep-alive pulse during active session/batch
#define CMD_RECOVERY_HALT       0xEE  // Mega -> Vision Host: Comms-loss fail-safe halt latched
#define CMD_HARD_FAULT          0xEF  // Mega -> Vision Host: E-stop, NC limit trip, or homing fault

enum CapColor : uint8_t {
  COLOR_NONE   = 0x00,
  COLOR_RED    = 0x01,
  COLOR_YELLOW = 0x02,
  COLOR_GREEN  = 0x03,
  COLOR_BLUE   = 0x04
};

#pragma pack(push, 1)
// 5 bytes packed: bidirectional CRC16-protected control & reply frame
struct ControlFrame {
  uint8_t  magic;        // PROTOCOL_CTRL_H2M_MAGIC (0x5C) or PROTOCOL_CTRL_M2H_MAGIC (0x5D)
  uint8_t  opcode;       // CMD_* opcode
  uint8_t  seq;          // Monotonic 0..255 sequence byte
  uint16_t crc16;        // CRC16-CCITT over {magic, opcode, seq} (3 bytes)
};

// 15 bytes packed
struct CapTarget {
  uint8_t  capId;        // 1..100 sequential ID in batch
  uint8_t  color;        // CapColor enum (1=Red, 2=Yellow, 3=Green, 4=Blue)
  uint16_t pixelX;       // Detected image centroid u (px)
  uint16_t pixelY;       // Detected image centroid v (px)
  float    boardX_mm;    // Homography-mapped physical board X (0.0 - 300.0 mm)
  float    boardY_mm;    // Homography-mapped physical board Y (0.0 - 300.0 mm)
  uint8_t  targetBinId;  // Assigned disposal bin index (1..4)
};

// 6 bytes packed
struct BatchHeader {
  uint8_t  magic;        // Must equal PROTOCOL_MAGIC_BYTE (0x5A)
  uint16_t batchId;      // Monotonic batch counter
  uint8_t  totalCaps;    // Number of CapTarget structs following header (1..MAX_BATCH_CAPS)
  uint16_t crc16;        // CRC16-CCITT (poly 0x1021, init 0xFFFF) over CapTarget payload
};
#pragma pack(pop)

// Shared CRC16-CCITT-FALSE implementation (Polynomial 0x1021, Initial 0xFFFF)
static inline uint16_t computeCRC16(const uint8_t* data, uint32_t length) {
  uint16_t crc = 0xFFFF;
  for (uint32_t i = 0; i < length; i++) {
    crc ^= ((uint16_t)data[i] << 8);
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x8000) {
        crc = (crc << 1) ^ 0x1021;
      } else {
        crc = (crc << 1);
      }
    }
  }
  return crc;
}

static inline ControlFrame makeControlFrame(uint8_t magic, uint8_t opcode, uint8_t seq) {
  ControlFrame f;
  f.magic  = magic;
  f.opcode = opcode;
  f.seq    = seq;
  f.crc16  = computeCRC16((const uint8_t*)&f, 3);
  return f;
}

static inline bool verifyControlFrame(const ControlFrame& f, uint8_t expectedMagic) {
  if (f.magic != expectedMagic) return false;
  return computeCRC16((const uint8_t*)&f, 3) == f.crc16;
}

#endif
```

### 6.2 Arduino Mega 2560 Motion & Fail-Safe Sequencer (`mega_motion.ino`)

- **Repository Path:** `firmware/mega_motion/mega_motion.ino`
- **Target Device / Role:** Arduino Mega 2560 Rev3 (V1 & V2)
- **Length:** 1286 lines
- **Upload / Execution Notes:** Compile with `arduino:avr 1.8.6`, `AccelStepper 1.64`, `Adafruit PWM Servo Driver 3.0.2`. Keep `VISION_USE_USB_SERIAL 1` for V2 (USB-B) or set `0` for V1 (`Serial1`), `Z_LIMIT_IS_OVERTRAVEL 0` for Pin 24 top-retracted switch, enter Stage 2/3 constants (`PWM_GRIP_HOLD`, `20.0` nominal @ `1/4`), then set `MEGA_CALIBRATION_VERIFIED 1`.

```cpp
// =========================================================================
// Arduino Mega 2560 - Motion & Fail-Safe Sequencer (V1 & V2)
// Status: Pre-Validation Engineering Firmware (requires physical bench tests)
// Hardware: ATmega2560 @ 16 MHz | 2x TMC2208 Steppers | PCA9685 Servos
// Wiring:
//   V2 (VISION_USE_USB_SERIAL = 1, default):
//     Pi Zero 2 W Inner Micro-USB OTG -> Shielded USB-A-to-USB-B Cable -> Mega USB-B (Serial @ 115,200 8N1)
//     ASCII debug logs are muted (or routed to Serial1 if ENABLE_AUX_SERIAL1_DEBUG=1)
//     so printable bytes never collide with binary packet_protocol.h frames.
//   V1 (VISION_USE_USB_SERIAL = 0):
//     Teensy 4.1 Serial1 <-> 5V/3.3V Shifter <-> Mega Serial1 (Pin 19 RX1, Pin 18 TX1 @ 115,200)
//     ASCII debug logs remain active on USB-B Serial Monitor.
//   X Stepper (TMC2208, 1/4 MS1=GND MS2=VIO): STEP = Pin 2, DIR = Pin 5, EN = Pin 8 (Active LOW)
//   Y Stepper (TMC2208, 1/4 MS1=GND MS2=VIO): STEP = Pin 3, DIR = Pin 6, EN = Pin 8 (Active LOW)
//   Limit Switches (NC to GND, external 2.2-4.7k pull-up + 100nF RC filter, polled in loop - Port A has no ISR):
//     X Home = Pin 22, Y Home = Pin 23, Z Retracted-Home = Pin 24
//   E-Stop Auxiliary Contact (NC to GND, external pull-up + 100nF RC filter): Pin 25
//     Primary E-stop pole MUST hard-cut 12V actuator power (Branch A + Branch B)
//     independently of firmware. Pin 25 latches STATE_HARD_FAULT & prevents
//     unexpected motion on E-stop release until explicit framed CMD_REARM_HOME.
//   PCA9685 Servo Driver (I2C 0x40): SDA = Pin 20, SCL = Pin 21, OE = Pin 9
// =========================================================================
#include <math.h>
#include <string.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <AccelStepper.h>
#include "../common/packet_protocol.h"

// FAIL-CLOSED BENCH CALIBRATION GUARD:
// Complete Stages 0-3 (firmware/HARDWARE_BRINGUP_GUIDE.md), paste your measured
// PWM_*, STEPS_PER_MM_*, TOOL_OFFSET_*_MM, and BIN_*_MM values below, verify
// physical motion on the bench, and ONLY THEN set MEGA_CALIBRATION_VERIFIED to 1.
#ifndef MEGA_CALIBRATION_VERIFIED
  #define MEGA_CALIBRATION_VERIFIED 0
#endif

// Vision Host Transport Selector:
//   1 = CapSorter V2 (Pi Zero 2 W direct over Mega USB-B Serial; default)
//   0 = CapSorter V1 (Teensy 4.1 over 3.3V/5V Shifter to Mega Serial1 Pins 18/19)
#ifndef VISION_USE_USB_SERIAL
  #define VISION_USE_USB_SERIAL 1
#endif

#if VISION_USE_USB_SERIAL
  #define VISION_SERIAL Serial
  // Set to 1 ONLY if attaching a spare USB-TTL debug monitor to Mega Pins 18/19
  #define ENABLE_AUX_SERIAL1_DEBUG 0
  #if ENABLE_AUX_SERIAL1_DEBUG
    #define DBG_PRINT(...)   Serial1.print(__VA_ARGS__)
    #define DBG_PRINTLN(...) Serial1.println(__VA_ARGS__)
  #else
    #define DBG_PRINT(...)   do {} while (0)
    #define DBG_PRINTLN(...) do {} while (0)
  #endif
#else
  #define VISION_SERIAL Serial1
  #define DBG_PRINT(...)   Serial.print(__VA_ARGS__)
  #define DBG_PRINTLN(...) Serial.println(__VA_ARGS__)
#endif

// Pin Definitions
#define PIN_X_STEP          2
#define PIN_X_DIR           5
#define PIN_Y_STEP          3
#define PIN_Y_DIR           6
#define PIN_STEPPER_EN      8   // Active LOW enable shared by both TMC2208 drivers
#define PIN_SERVO_OE        9   // Active LOW PCA9685 Output Enable (HIGH = outputs disabled)
#define PIN_X_HOME         22   // NC switch to GND: LOW = closed/normal, HIGH = open/triggered
#define PIN_Y_HOME         23   // NC switch to GND: LOW = closed/normal, HIGH = open/triggered
#define PIN_Z_HOME         24   // NC switch to GND: Z retracted-home confirmation (mode 0, default)
#define PIN_ESTOP          25   // NC auxiliary pole of latching E-stop to GND: HIGH = E-stop active

// Hardware Feature Configuration
// Z_LIMIT_IS_OVERTRAVEL:
//   0 (default, REQUIRED for verified XY clearance): Pin 24 is an NC retracted-home confirmation
//      switch mounted at the Z top stop (opens HIGH when Z physically reaches 0 mm retracted stop).
//   1 (opt-in legacy): Pin 24 is an overtravel-only switch (LOW=safe, HIGH=fault); does NOT prove Z raised!
#ifndef Z_LIMIT_IS_OVERTRAVEL
  #define Z_LIMIT_IS_OVERTRAVEL 0
#endif
#if Z_LIMIT_IS_OVERTRAVEL
  #warning "Z_LIMIT_IS_OVERTRAVEL=1 disables physical Z-retracted confirmation before XY moves! Install a top-retracted switch (mode 0) before autonomous runs."
#endif

#define ENABLE_MAX_ENDSTOPS      0   // Set to 1 if positive-end NC limit switches are fitted
#define PIN_X_MAX               27   // Optional positive-end X NC limit switch to GND
#define PIN_Y_MAX               28   // Optional positive-end Y NC limit switch to GND
#define HAS_GRIP_SENSOR          0   // Set to 1 ONLY if physical cap-presence/grip sensor is fitted
#define PIN_GRIP_SENSE          26   // Optional active-LOW cap-presence sensor input
#define REZERO_ON_SESSION_FINISH 1   // Gently re-touch X/Y home switches at end of session to clear open-loop drift

// Credible 16 MHz AVR Dual-Axis Kinematics (Bench Verification Required):
// Nominal scaling: 200 steps/rev * 4 microsteps (TMC2208 MS1=GND, MS2=VIO + 1/256 MicroPlyer)
//                  / 40.0 mm GT2 20T pulley = 20.0 steps/mm (0.05 mm/step commanded resolution).
// 1400 steps/s per axis = 70.0 mm/s -> 2800 combined steps/s on diagonal moves (comfortably inside
// the ~4000 steps/s single-loop 16 MHz AVR AccelStepper timing budget alongside safety polling).
// 3000 steps/s^2 = 150.0 mm/s^2 (single-ramp accel distance d_accel = v^2/(2a) = 16.33 mm;
// full trapezoidal accel+decel minimum distance d_trap_min = v^2/a = 32.67 mm).
#define STEPS_PER_MM_X       20.0f
#define STEPS_PER_MM_Y       20.0f
#define MAX_SPEED_STEPS    1400.0f // 70.0 mm/s per axis (2800 combined steps/s diagonal)
#define ACCEL_STEPS        3000.0f // 150.0 mm/s^2 smooth GT2 belt acceleration
#define HOMING_SPEED_STEPS  400.0f // 20.0 mm/s homing seek speed
#define MAX_TRAVEL_X_MM     370.0f // 300 mm board + bin zone (software clamp; guard mechanically!)
#define MAX_TRAVEL_Y_MM     300.0f // 300 mm board travel (software clamp; guard mechanically!)

// Physical Toolhead Offset (mm) from Homed Machine (0,0) to Board (0,0) Fiducial Corner.
// MUST be measured in Stage 3 and mirrored in V2 calibration .npz / V1 teensy_vision.cpp.
#define TOOL_OFFSET_X_MM      0.0f
#define TOOL_OFFSET_Y_MM      0.0f

// PCA9685 50Hz (12-bit, 4096 ticks / 20ms) Servo Pulse Counts (tune in Stage 2; verify MG90S SKU!)
// MECHANICAL COMPLIANCE REQUIRED: Fit compliant TPU jaw pads or spring-loaded finger flexure so
// PWM_GRIP_HOLD grips 28-32 mm caps securely WITHOUT continuous servo stall current (< 250 mA).
#define SERVO_Z_CH            0
#define SERVO_GRIPPER_CH      1
#define PWM_Z_RAISED        180    // 0 mm (retracted overhead clearance against Z-retract switch)
#define PWM_Z_LOWER_PICK    410    // ~40 mm (lowered onto cap on board; compliant Z linkage required)
#define PWM_Z_LOWER_BIN     320    // ~25 mm (lowered into bin opening)
#define PWM_GRIP_OPEN       210    // ~36 mm jaw gap (open)
#define PWM_GRIP_CLOSE      385    // ~26 mm initial clamp tick (tune with compliant pads in Stage 2)
#define PWM_GRIP_HOLD       370    // Relaxed transit hold tick to prevent sustained MG90S stall heating

// Safety, Homing Bounds, Debounce & Watchdog Timeouts
// Bounded homing seek: X <= 395 mm (370 + 25 mm margin), Y <= 325 mm (300 + 25 mm margin).
// Worst-case X seek duration: 395 mm / 20 mm/s = 19.75 s -> derived 23 s timeout.
#define HOMING_SEEK_MARGIN_MM   25.0f
#define MAX_HOMING_SEEK_X_MM    (MAX_TRAVEL_X_MM + HOMING_SEEK_MARGIN_MM)
#define MAX_HOMING_SEEK_Y_MM    (MAX_TRAVEL_Y_MM + HOMING_SEEK_MARGIN_MM)
#define MAX_HOMING_SEEK_X_STEPS ((long)(MAX_HOMING_SEEK_X_MM * STEPS_PER_MM_X))
#define MAX_HOMING_SEEK_Y_STEPS ((long)(MAX_HOMING_SEEK_Y_MM * STEPS_PER_MM_Y))
#define REZERO_MAX_SEEK_MM      25.0f
#define REZERO_MAX_SEEK_X_STEPS ((long)(REZERO_MAX_SEEK_MM * STEPS_PER_MM_X))
#define REZERO_MAX_SEEK_Y_STEPS ((long)(REZERO_MAX_SEEK_MM * STEPS_PER_MM_Y))
#define ESTOP_DEBOUNCE_MS        4UL  // Continuous active duration before software fault latch (Pole 1 cuts 12V)
#define LIMIT_DEBOUNCE_MS        8UL  // Continuous open-circuit duration rejecting contact bounce & EMI
#define BIN_SETTLE_MS          120UL  // Stationary XY settle at bin (Z raised) before bin-side camera shutter
#define COMMS_TIMEOUT_MS      1200UL  // 1.2 s without framed 0xF0 heartbeat triggers fail-safe halt
#define HOMING_TIMEOUT_MS    23000UL  // Derived from bounded X seek (19.75 s) + 3.25 s margin
#define BACKOFF_TIMEOUT_MS    3000UL  // 3.0 s max duration for pre-check / switch-release / re-zero
#define RX_FRAME_TIMEOUT_MS    250UL  // Inter-byte timeout resetting partial/corrupted RX frames

AccelStepper stepperX(AccelStepper::DRIVER, PIN_X_STEP, PIN_X_DIR);
AccelStepper stepperY(AccelStepper::DRIVER, PIN_Y_STEP, PIN_Y_DIR);
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

// External Sorting Bin Coordinates (machine mm) for Bins 1..4 (Red, Yellow, Green, Blue)
const float BIN_X_MM[5] = { 0.0f, 355.0f, 355.0f, 355.0f, 355.0f };
const float BIN_Y_MM[5] = { 0.0f,  55.0f, 130.0f, 205.0f, 280.0f };

enum RobotState : uint8_t {
  STATE_UNHOMED,
  STATE_IDLE,
  STATE_HOMING,
  STATE_MOVING_TO_CAP,
  STATE_LOWER_Z,
  STATE_GRIP_CAP,
  STATE_LIFT_Z,
  STATE_TRAVERSE_BIN,
  STATE_BIN_SETTLE,
  STATE_LOWER_BIN,
  STATE_RELEASE_CAP,
  STATE_RETRACT_Z,
  STATE_AWAIT_NEXT_TARGET,
  STATE_PARKING_FOR_SCAN,
  STATE_PARKING_HOME,
  STATE_FAILSAFE_PARKING,
  STATE_FAILSAFE_HALT,
  STATE_HARD_FAULT
};

enum RxParseState : uint8_t {
  RX_SYNC,
  RX_CTRL_BODY,
  RX_SINGLE_BODY,
  RX_BATCH_HDR,
  RX_BATCH_BODY,
  RX_DISCARD
};

RobotState    currentState          = STATE_UNHOMED;
CapTarget     batchQueue[MAX_BATCH_CAPS];
CapTarget     currentCap;
uint8_t       batchTotal            = 0;
uint8_t       currentIdx            = 0;
bool          closedLoopMode        = false;
bool          isHomed               = false;
bool          hasInFlightCap        = false;
bool          capPossessionVerified = false;
bool          commsFaultLatched     = false;
uint8_t       limitFaultCount       = 0;
uint8_t       estopFaultCount       = 0;
unsigned long limitOpenSinceMs      = 0;
unsigned long estopHighSinceMs      = 0;
unsigned long stateTimerMs          = 0;
unsigned long lastHeartbeatMs       = 0;
uint8_t       txCtrlSeq             = 0;

// Non-blocking framed RX parser state (drains rejected payloads completely so no body byte acts as opcode)
RxParseState  rxState               = RX_SYNC;
uint8_t       rxBuf[sizeof(CapTarget) + 2]; // Holds ControlFrame(5B), SingleTarget(17B), or BatchHeader(6B)
uint16_t      rxExpected            = 0;
uint16_t      rxReceived            = 0;
uint16_t      rxDiscardRemaining    = 0;
unsigned long rxLastByteMs          = 0;
BatchHeader   rxPendingBatchHdr;

void sendCtrlReply(uint8_t opcode) {
  ControlFrame f = makeControlFrame(PROTOCOL_CTRL_M2H_MAGIC, opcode, txCtrlSeq++);
  VISION_SERIAL.write((const uint8_t*)&f, sizeof(ControlFrame));
}

bool isEstopActiveRaw() {
  return digitalRead(PIN_ESTOP) == HIGH;
}

bool isAxisLimitOpen(uint8_t pin) {
  return digitalRead(pin) == HIGH;
}

// Unified timed-persistence E-Stop debounce (4 ms + >= 2 samples) used in runtime, homing & delays
bool pollDebouncedEstop() {
  unsigned long nowMs = millis();
  if (isEstopActiveRaw()) {
    if (estopFaultCount == 0) {
      estopHighSinceMs = nowMs;
    }
    if (estopFaultCount < 255) estopFaultCount++;
    if (estopFaultCount >= 2 && (nowMs - estopHighSinceMs >= ESTOP_DEBOUNCE_MS)) {
      return true;
    }
  } else {
    estopFaultCount  = 0;
    estopHighSinceMs = 0;
  }
  return false;
}

bool isAnyOvertravelLimitOpen() {
  if (isAxisLimitOpen(PIN_X_HOME) || isAxisLimitOpen(PIN_Y_HOME)) {
    return true;
  }
#if Z_LIMIT_IS_OVERTRAVEL
  if (isAxisLimitOpen(PIN_Z_HOME)) {
    return true;
  }
#endif
#if ENABLE_MAX_ENDSTOPS
  if (isAxisLimitOpen(PIN_X_MAX) || isAxisLimitOpen(PIN_Y_MAX)) {
    return true;
  }
#endif
  return false;
}

bool pollDebouncedOvertravelLimits() {
  unsigned long nowMs = millis();
  if (isAnyOvertravelLimitOpen()) {
    if (limitFaultCount == 0) {
      limitOpenSinceMs = nowMs;
    }
    if (limitFaultCount < 255) limitFaultCount++;
    if (limitFaultCount >= 3 && (nowMs - limitOpenSinceMs >= LIMIT_DEBOUNCE_MS)) {
      return true;
    }
  } else {
    limitFaultCount  = 0;
    limitOpenSinceMs = 0;
  }
  return false;
}

bool isZSafeForXYMotion() {
#if !Z_LIMIT_IS_OVERTRAVEL
  // Default Mode 0 (Retracted-confirmation): NC switch opens (HIGH) ONLY when Z physically hits top stop
  return digitalRead(PIN_Z_HOME) == HIGH;
#else
  // Legacy Mode 1 (Overtravel-only): verifies Pin 24 overtravel circuit is closed (LOW);
  // NOTE: does NOT physically prove the Z servo reached its raised position.
  return !isAxisLimitOpen(PIN_Z_HOME);
#endif
}

const __FlashStringHelper *zUnsafeReason() {
#if !Z_LIMIT_IS_OVERTRAVEL
  return F("Z-axis retracted-home switch (Pin 24) not confirmed before XY travel");
#else
  return F("Z overtravel circuit open before XY travel (overtravel-only mode)");
#endif
}

bool isCapVerifiedHeld() {
#if HAS_GRIP_SENSOR
  return hasInFlightCap && (digitalRead(PIN_GRIP_SENSE) == LOW);
#else
  // Without physical cap-presence or grip-force sensing, grip cannot be verified
  return false;
#endif
}

bool isValidSingleTarget(const CapTarget &cap) {
  if (!isfinite(cap.boardX_mm) || !isfinite(cap.boardY_mm)) return false;
  if (cap.boardX_mm < SAFE_PICK_MIN_X_MM || cap.boardX_mm > SAFE_PICK_MAX_X_MM) return false;
  if (cap.boardY_mm < SAFE_PICK_MIN_Y_MM || cap.boardY_mm > SAFE_PICK_MAX_Y_MM) return false;
  float machX = cap.boardX_mm + TOOL_OFFSET_X_MM;
  float machY = cap.boardY_mm + TOOL_OFFSET_Y_MM;
  if (machX < 0.0f || machX > MAX_TRAVEL_X_MM) return false;
  if (machY < 0.0f || machY > MAX_TRAVEL_Y_MM) return false;
  if (cap.targetBinId < 1 || cap.targetBinId > 4) return false;
  return true;
}

// Raw homed machine-space move (used for (0,0) clear-FOV/home/failsafe parking and bin poses)
void moveMachineToMm(float machX_mm, float machY_mm) {
  float targetX = constrain(machX_mm, 0.0f, MAX_TRAVEL_X_MM);
  float targetY = constrain(machY_mm, 0.0f, MAX_TRAVEL_Y_MM);
  stepperX.moveTo(lroundf(targetX * STEPS_PER_MM_X));
  stepperY.moveTo(lroundf(targetY * STEPS_PER_MM_Y));
}

// Board-space move (applies bench-measured TOOL_OFFSET_X/Y_MM for cap pickup coordinates)
void moveBoardToMm(float boardX_mm, float boardY_mm) {
  moveMachineToMm(boardX_mm + TOOL_OFFSET_X_MM, boardY_mm + TOOL_OFFSET_Y_MM);
}

bool isGantryAtTarget() {
  return (stepperX.distanceToGo() == 0 && stepperY.distanceToGo() == 0);
}

void replyStatusQuery() {
#if !MEGA_CALIBRATION_VERIFIED
  sendCtrlReply(CMD_STATUS_UNCONFIGURED);
#else
  if (currentState == STATE_UNHOMED) {
    sendCtrlReply(CMD_STATUS_UNHOMED);
  } else if (currentState == STATE_IDLE && isHomed && !commsFaultLatched && !isEstopActiveRaw()) {
    sendCtrlReply(CMD_STATUS_READY);
  } else if (currentState == STATE_FAILSAFE_HALT || currentState == STATE_HARD_FAULT) {
    sendCtrlReply(CMD_STATUS_FAULT);
  } else {
    sendCtrlReply(CMD_STATUS_BUSY);
  }
#endif
}

void triggerHardFault(const __FlashStringHelper *reason) {
  stepperX.setSpeed(0.0f);
  stepperY.setSpeed(0.0f);
  stepperX.moveTo(stepperX.currentPosition());
  stepperY.moveTo(stepperY.currentPosition());
  digitalWrite(PIN_STEPPER_EN, HIGH); // Disable stepper coils immediately
  digitalWrite(PIN_SERVO_OE, HIGH);   // Disable PCA9685 PWM outputs (no commanded fault motion)
  closedLoopMode        = false;
  isHomed               = false;
  hasInFlightCap        = false;
  capPossessionVerified = false;
  batchTotal            = 0;
  currentIdx            = 0;
  currentState          = STATE_HARD_FAULT;
  sendCtrlReply(CMD_HARD_FAULT);
  DBG_PRINT(F("[HARD_FAULT] "));
  DBG_PRINTLN(reason);
}

// Forward declaration for homing serial servicing
void pollVisionHostPackets(bool duringHoming);

bool waitServicedDelayMs(unsigned long durationMs) {
  unsigned long start = millis();
  while (millis() - start < durationMs) {
    if (pollDebouncedEstop()) {
      triggerHardFault(F("E-Stop active during servo settle"));
      return false;
    }
    pollVisionHostPackets(true);
  }
  return true;
}

void homeAxes() {
#if !MEGA_CALIBRATION_VERIFIED
  sendCtrlReply(CMD_STATUS_UNCONFIGURED);
  DBG_PRINTLN(F("[BLOCKED] MEGA_CALIBRATION_VERIFIED=0. Complete Stages 2-3 before homing."));
  return;
#endif

  currentState          = STATE_HOMING;
  closedLoopMode        = false;
  isHomed               = false;
  hasInFlightCap        = false;
  capPossessionVerified = false;
  commsFaultLatched     = false;
  limitFaultCount       = 0;
  estopFaultCount       = 0;
  limitOpenSinceMs      = 0;
  estopHighSinceMs      = 0;
  batchTotal            = 0;
  currentIdx            = 0;

  // 0. Refuse homing start if hardwired E-stop auxiliary contact is active or Z overtravel is open
  if (isEstopActiveRaw()) {
    triggerHardFault(F("E-Stop active at homing start"));
    return;
  }
#if Z_LIMIT_IS_OVERTRAVEL
  if (isAxisLimitOpen(PIN_Z_HOME)) {
    triggerHardFault(F("Z overtravel switch open or broken wire at homing start"));
    return;
  }
#endif

  // 1. Retract Z-axis and open gripper cleanly before energizing XY steppers
  pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
  pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_OPEN);
  digitalWrite(PIN_SERVO_OE, LOW);    // Enable PCA9685 outputs after latching safe PWM
  if (!waitServicedDelayMs(450UL)) return;

  if (!isZSafeForXYMotion()) {
    triggerHardFault(zUnsafeReason());
    return;
  }

  digitalWrite(PIN_STEPPER_EN, LOW);  // Enable TMC2208 drivers (Active LOW)
  stepperX.setMinPulseWidth(2);
  stepperY.setMinPulseWidth(2);
  stepperX.setMaxSpeed(600.0f);
  stepperY.setMaxSpeed(600.0f);
  stepperX.setAcceleration(600.0f);
  stepperY.setAcceleration(600.0f);

  // 2. Broken NC Wire Pre-Check: Back off ONLY the axis whose switch already reads HIGH
  bool xInitiallyHigh = isAxisLimitOpen(PIN_X_HOME);
  bool yInitiallyHigh = isAxisLimitOpen(PIN_Y_HOME);
  if (xInitiallyHigh || yInitiallyHigh) {
    stepperX.setCurrentPosition(0);
    stepperY.setCurrentPosition(0);
    stepperX.moveTo(xInitiallyHigh ? lroundf(10.0f * STEPS_PER_MM_X) : 0L);
    stepperY.moveTo(yInitiallyHigh ? lroundf(10.0f * STEPS_PER_MM_Y) : 0L);
    unsigned long preStart = millis();
    while (!isGantryAtTarget()) {
      if (pollDebouncedEstop()) {
        triggerHardFault(F("E-Stop triggered during pre-homing backoff"));
        return;
      }
#if ENABLE_MAX_ENDSTOPS
      if (isAxisLimitOpen(PIN_X_MAX) || isAxisLimitOpen(PIN_Y_MAX)) {
        triggerHardFault(F("Positive-end limit tripped during pre-homing backoff"));
        return;
      }
#endif
      if (millis() - preStart > BACKOFF_TIMEOUT_MS) {
        triggerHardFault(F("Pre-homing backoff timeout"));
        return;
      }
      stepperX.run();
      stepperY.run();
      pollVisionHostPackets(true);
    }
    // If switch STILL reads HIGH after +10 mm backoff, NC wire is broken/unplugged or stuck!
    if (isAxisLimitOpen(PIN_X_HOME) || isAxisLimitOpen(PIN_Y_HOME)) {
      triggerHardFault(F("X/Y NC home switch stuck open or wire broken"));
      return;
    }
  }

  // 3. Step- & time-bounded seek to X & Y Normally-Closed home switches at 20 mm/s
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  unsigned long homeStartMs = millis();
  while (!isAxisLimitOpen(PIN_X_HOME) || !isAxisLimitOpen(PIN_Y_HOME)) {
    if (pollDebouncedEstop()) {
      triggerHardFault(F("E-Stop triggered during homing seek"));
      return;
    }
    if (!isZSafeForXYMotion()) {
      triggerHardFault(zUnsafeReason());
      return;
    }
    if (labs(stepperX.currentPosition()) > MAX_HOMING_SEEK_X_STEPS) {
      triggerHardFault(F("Homing X seek exceeded MAX_HOMING_SEEK_X_MM (395 mm): switch/belt fault"));
      return;
    }
    if (labs(stepperY.currentPosition()) > MAX_HOMING_SEEK_Y_STEPS) {
      triggerHardFault(F("Homing Y seek exceeded MAX_HOMING_SEEK_Y_MM (325 mm): switch/belt fault"));
      return;
    }
    if (millis() - homeStartMs > HOMING_TIMEOUT_MS) {
      triggerHardFault(F("Homing seek timeout (>23s): stall, belt slip, or switch failure"));
      return;
    }
    if (!isAxisLimitOpen(PIN_X_HOME)) {
      stepperX.setSpeed(-HOMING_SPEED_STEPS);
      stepperX.runSpeed();
    }
    if (!isAxisLimitOpen(PIN_Y_HOME)) {
      stepperY.setSpeed(-HOMING_SPEED_STEPS);
      stepperY.runSpeed();
    }
    pollVisionHostPackets(true);
  }

  // 4. Back off 3.0 mm off switches and VERIFY switches re-close (LOW) within timeout
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  stepperX.moveTo(lroundf(3.0f * STEPS_PER_MM_X));
  stepperY.moveTo(lroundf(3.0f * STEPS_PER_MM_Y));
  unsigned long releaseStartMs = millis();
  while (!isGantryAtTarget()) {
    if (pollDebouncedEstop()) {
      triggerHardFault(F("E-Stop triggered during homing switch release"));
      return;
    }
    if (millis() - releaseStartMs > BACKOFF_TIMEOUT_MS) {
      triggerHardFault(F("Homing switch release backoff timeout"));
      return;
    }
    stepperX.run();
    stepperY.run();
    pollVisionHostPackets(true);
  }
  if (isAxisLimitOpen(PIN_X_HOME) || isAxisLimitOpen(PIN_Y_HOME)) {
    triggerHardFault(F("X/Y home switch did not re-close after 3mm backoff"));
    return;
  }

  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);

  // 5. Restore operating speed (1400 steps/s = 70 mm/s @ 1/4) & acceleration (3000 steps/s^2 = 150 mm/s^2)
  stepperX.setMaxSpeed(MAX_SPEED_STEPS);
  stepperX.setAcceleration(ACCEL_STEPS);
  stepperY.setMaxSpeed(MAX_SPEED_STEPS);
  stepperY.setAcceleration(ACCEL_STEPS);

  // Reset RX parser cleanly before declaring READY
  while (VISION_SERIAL.available() > 0) {
    VISION_SERIAL.read();
  }
  rxState            = RX_SYNC;
  rxReceived         = 0;
  rxDiscardRemaining = 0;

  isHomed         = true;
  lastHeartbeatMs = millis();
  currentState    = STATE_IDLE;
  sendCtrlReply(CMD_STATUS_READY);
  DBG_PRINTLN(F("[READY] Homing complete. Gantry at (0, 0)."));
}

// Bounded end-of-session switch re-zero from machine (0, 0) to eliminate cumulative open-loop drift
bool rezeroAtHomeSwitches() {
  if (!isZSafeForXYMotion()) {
    triggerHardFault(zUnsafeReason());
    return false;
  }
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  unsigned long startMs = millis();
  while (!isAxisLimitOpen(PIN_X_HOME) || !isAxisLimitOpen(PIN_Y_HOME)) {
    if (pollDebouncedEstop()) {
      triggerHardFault(F("E-Stop triggered during session-end re-zero"));
      return false;
    }
    if (!isZSafeForXYMotion()) {
      triggerHardFault(zUnsafeReason());
      return false;
    }
    if (labs(stepperX.currentPosition()) > REZERO_MAX_SEEK_X_STEPS ||
        labs(stepperY.currentPosition()) > REZERO_MAX_SEEK_Y_STEPS) {
      triggerHardFault(F("Session-end re-zero exceeded 25 mm bound: belt slip or switch fault"));
      return false;
    }
    if (millis() - startMs > BACKOFF_TIMEOUT_MS) {
      triggerHardFault(F("Session-end re-zero timeout"));
      return false;
    }
    if (!isAxisLimitOpen(PIN_X_HOME)) {
      stepperX.setSpeed(-HOMING_SPEED_STEPS);
      stepperX.runSpeed();
    }
    if (!isAxisLimitOpen(PIN_Y_HOME)) {
      stepperY.setSpeed(-HOMING_SPEED_STEPS);
      stepperY.runSpeed();
    }
    pollVisionHostPackets(true);
  }

  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  stepperX.setMaxSpeed(600.0f);
  stepperY.setMaxSpeed(600.0f);
  stepperX.setAcceleration(600.0f);
  stepperY.setAcceleration(600.0f);
  stepperX.moveTo(lroundf(3.0f * STEPS_PER_MM_X));
  stepperY.moveTo(lroundf(3.0f * STEPS_PER_MM_Y));
  unsigned long relStart = millis();
  while (!isGantryAtTarget()) {
    if (pollDebouncedEstop()) {
      triggerHardFault(F("E-Stop triggered during session-end re-zero release"));
      return false;
    }
    if (millis() - relStart > BACKOFF_TIMEOUT_MS) {
      triggerHardFault(F("Session-end re-zero release timeout"));
      return false;
    }
    stepperX.run();
    stepperY.run();
    pollVisionHostPackets(true);
  }
  if (isAxisLimitOpen(PIN_X_HOME) || isAxisLimitOpen(PIN_Y_HOME)) {
    triggerHardFault(F("Home switch did not re-close after session-end re-zero"));
    return false;
  }

  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  stepperX.setMaxSpeed(MAX_SPEED_STEPS);
  stepperX.setAcceleration(ACCEL_STEPS);
  stepperY.setMaxSpeed(MAX_SPEED_STEPS);
  stepperY.setAcceleration(ACCEL_STEPS);
  return true;
}

void handleControlOpcode(uint8_t opcode, bool duringHoming) {
  // 1. Explicit Host Readiness Query
  if (opcode == CMD_QUERY_STATUS) {
    if (duringHoming) {
      sendCtrlReply(CMD_STATUS_BUSY);
    } else {
      replyStatusQuery();
    }
    return;
  }

  // 2. Heartbeat Keep-Alive Ping (never auto-clears faults or initiates motion!)
  if (opcode == CMD_HEARTBEAT_PING) {
    lastHeartbeatMs = millis();
    return;
  }

  if (duringHoming) {
    if (opcode == CMD_PARK_FOR_SCAN || opcode == CMD_FINISH_SESSION) {
      sendCtrlReply(CMD_BATCH_NACK);
    }
    return;
  }

  // 3. Explicit CRC16-Verified Operator Re-Arm & Home Command (from UNHOMED, FAILSAFE_HALT, or HARD_FAULT)
  if (opcode == CMD_REARM_HOME) {
#if !MEGA_CALIBRATION_VERIFIED
    sendCtrlReply(CMD_STATUS_UNCONFIGURED);
    return;
#else
    if (currentState == STATE_UNHOMED ||
        currentState == STATE_FAILSAFE_HALT ||
        currentState == STATE_HARD_FAULT) {
      if (isEstopActiveRaw()) {
        DBG_PRINTLN(F("[REARM_REJECTED] Release physical E-Stop before re-arming."));
        sendCtrlReply(CMD_STATUS_FAULT);
        return;
      }
      DBG_PRINTLN(F("[REARM] Valid CRC16 re-arm accepted; starting full home."));
      homeAxes();
    } else {
      replyStatusQuery();
    }
    return;
#endif
  }

  // 4. Closed-Loop Clear-FOV Park Command (move gantry to machine (0,0) for unobstructed scan)
  if (opcode == CMD_PARK_FOR_SCAN) {
#if !MEGA_CALIBRATION_VERIFIED
    sendCtrlReply(CMD_STATUS_UNCONFIGURED);
    return;
#endif
    if ((currentState != STATE_AWAIT_NEXT_TARGET && currentState != STATE_IDLE) ||
        !isHomed || commsFaultLatched || isEstopActiveRaw()) {
      sendCtrlReply(CMD_BATCH_NACK);
      return;
    }
    if (!isZSafeForXYMotion()) {
      triggerHardFault(zUnsafeReason());
      return;
    }
    closedLoopMode  = true;
    lastHeartbeatMs = millis();
    moveMachineToMm(0.0f, 0.0f);
    currentState    = STATE_PARKING_FOR_SCAN;
    return;
  }

  // 5. Closed-Loop Session Finish Command (park at (0,0), optional home re-zero, emit COMPLETE -> IDLE)
  if (opcode == CMD_FINISH_SESSION) {
#if !MEGA_CALIBRATION_VERIFIED
    sendCtrlReply(CMD_STATUS_UNCONFIGURED);
    return;
#endif
    if ((currentState != STATE_AWAIT_NEXT_TARGET && currentState != STATE_IDLE) ||
        !isHomed || commsFaultLatched || isEstopActiveRaw()) {
      sendCtrlReply(CMD_BATCH_NACK);
      return;
    }
    if (!isZSafeForXYMotion()) {
      triggerHardFault(zUnsafeReason());
      return;
    }
    closedLoopMode  = false;
    lastHeartbeatMs = millis();
    moveMachineToMm(0.0f, 0.0f);
    currentState    = STATE_PARKING_HOME;
    return;
  }
}

void handleCompletedSingleTarget() {
#if !MEGA_CALIBRATION_VERIFIED
  sendCtrlReply(CMD_STATUS_UNCONFIGURED);
  return;
#endif
  bool canAccept = (currentState == STATE_IDLE || currentState == STATE_AWAIT_NEXT_TARGET);
  if (!canAccept || !isHomed || commsFaultLatched || isEstopActiveRaw()) {
    sendCtrlReply(CMD_BATCH_NACK);
    return;
  }

  CapTarget rxCap;
  memcpy(&rxCap, rxBuf, sizeof(CapTarget));
  uint16_t rxCrc   = (uint16_t)rxBuf[sizeof(CapTarget)] | ((uint16_t)rxBuf[sizeof(CapTarget) + 1] << 8);
  uint16_t calcCrc = computeCRC16((const uint8_t*)&rxCap, sizeof(CapTarget));
  if (calcCrc != rxCrc || !isValidSingleTarget(rxCap)) {
    sendCtrlReply(CMD_BATCH_NACK);
    return;
  }

  if (!isZSafeForXYMotion()) {
    triggerHardFault(zUnsafeReason());
    return;
  }

  // Valid closed-loop target! Move directly from current pose (0,0 or bin) to cap
  closedLoopMode        = true;
  batchTotal            = 1;
  currentIdx            = 0;
  currentCap            = rxCap;
  hasInFlightCap        = false;
  capPossessionVerified = false;
  commsFaultLatched     = false;
  lastHeartbeatMs       = millis();
  sendCtrlReply(CMD_BATCH_ACK);

  moveBoardToMm(currentCap.boardX_mm, currentCap.boardY_mm);
  currentState = STATE_MOVING_TO_CAP;
}

void handleCompletedLegacyBatch() {
#if !MEGA_CALIBRATION_VERIFIED
  sendCtrlReply(CMD_STATUS_UNCONFIGURED);
  return;
#endif
  if (currentState != STATE_IDLE || !isHomed || commsFaultLatched || isEstopActiveRaw()) {
    sendCtrlReply(CMD_BATCH_NACK);
    return;
  }

  uint16_t payloadBytes = (uint16_t)rxPendingBatchHdr.totalCaps * sizeof(CapTarget);
  uint16_t calcCrc = computeCRC16((const uint8_t*)batchQueue, payloadBytes);
  if (calcCrc != rxPendingBatchHdr.crc16) {
    sendCtrlReply(CMD_BATCH_NACK);
    return;
  }
  for (uint8_t i = 0; i < rxPendingBatchHdr.totalCaps; i++) {
    if (!isValidSingleTarget(batchQueue[i])) {
      sendCtrlReply(CMD_BATCH_NACK);
      return;
    }
  }
  if (!isZSafeForXYMotion()) {
    triggerHardFault(zUnsafeReason());
    return;
  }

  closedLoopMode        = false;
  batchTotal            = rxPendingBatchHdr.totalCaps;
  currentIdx            = 0;
  hasInFlightCap        = false;
  capPossessionVerified = false;
  commsFaultLatched     = false;
  lastHeartbeatMs       = millis();
  sendCtrlReply(CMD_BATCH_ACK);

  currentCap = batchQueue[0];
  moveBoardToMm(currentCap.boardX_mm, currentCap.boardY_mm);
  currentState = STATE_MOVING_TO_CAP;
}

// Non-blocking framed RX parser:
// - NEVER executes bare single-byte commands (eliminating stray 0xB4 auto-rearm from payload bytes!)
// - ALWAYS drains rejected 0x5B (17B) and 0x5A (header+payload) bodies via RX_DISCARD without stalling steppers.
void pollVisionHostPackets(bool duringHoming) {
  unsigned long nowMs = millis();
  if (rxState != RX_SYNC && (nowMs - rxLastByteMs > RX_FRAME_TIMEOUT_MS)) {
    if (rxState == RX_SINGLE_BODY || rxState == RX_BATCH_HDR || rxState == RX_BATCH_BODY) {
      if (!duringHoming && (currentState == STATE_IDLE || currentState == STATE_AWAIT_NEXT_TARGET)) {
        sendCtrlReply(CMD_BATCH_NACK);
      }
    }
    rxState            = RX_SYNC;
    rxReceived         = 0;
    rxDiscardRemaining = 0;
  }

  // Cap bytes serviced per loop pass during active stepping to bound loop latency
  uint8_t budget = duringHoming ? 8 : 16;
  while (VISION_SERIAL.available() > 0 && budget-- > 0) {
    uint8_t b = (uint8_t)VISION_SERIAL.read();
    rxLastByteMs = millis();

    switch (rxState) {
      case RX_SYNC:
        if (b == PROTOCOL_CTRL_H2M_MAGIC) {
          rxBuf[0]   = b;
          rxReceived = 1;
          rxExpected = sizeof(ControlFrame);
          rxState    = RX_CTRL_BODY;
        } else if (b == PROTOCOL_SINGLE_MAGIC) {
          bool canAccept = (!duringHoming &&
                            (currentState == STATE_IDLE || currentState == STATE_AWAIT_NEXT_TARGET) &&
                            isHomed && !commsFaultLatched && !isEstopActiveRaw());
#if !MEGA_CALIBRATION_VERIFIED
          canAccept = false;
#endif
          if (!canAccept) {
            sendCtrlReply(CMD_BATCH_NACK);
            rxDiscardRemaining = sizeof(CapTarget) + 2; // Drain full 17B body so zero bytes leak to RX_SYNC
            rxState            = RX_DISCARD;
          } else {
            rxReceived = 0;
            rxExpected = sizeof(CapTarget) + 2;
            rxState    = RX_SINGLE_BODY;
          }
        } else if (b == PROTOCOL_MAGIC_BYTE) {
          rxBuf[0]   = b;
          rxReceived = 1;
          rxExpected = sizeof(BatchHeader);
          rxState    = RX_BATCH_HDR;
        }
        // Any stray/unknown byte outside a valid frame magic is cleanly ignored!
        break;

      case RX_DISCARD:
        if (rxDiscardRemaining > 0) {
          rxDiscardRemaining--;
        }
        if (rxDiscardRemaining == 0) {
          rxState = RX_SYNC;
        }
        break;

      case RX_CTRL_BODY:
        rxBuf[rxReceived++] = b;
        if (rxReceived >= rxExpected) {
          ControlFrame cf;
          memcpy(&cf, rxBuf, sizeof(ControlFrame));
          rxState    = RX_SYNC;
          rxReceived = 0;
          if (verifyControlFrame(cf, PROTOCOL_CTRL_H2M_MAGIC)) {
            handleControlOpcode(cf.opcode, duringHoming);
          }
        }
        break;

      case RX_SINGLE_BODY:
        rxBuf[rxReceived++] = b;
        if (rxReceived >= rxExpected) {
          rxState    = RX_SYNC;
          rxReceived = 0;
          handleCompletedSingleTarget();
        }
        break;

      case RX_BATCH_HDR:
        rxBuf[rxReceived++] = b;
        if (rxReceived >= rxExpected) {
          memcpy(&rxPendingBatchHdr, rxBuf, sizeof(BatchHeader));
          rxReceived = 0;
          bool hdrValid = (rxPendingBatchHdr.totalCaps >= 1 &&
                           rxPendingBatchHdr.totalCaps <= MAX_BATCH_CAPS);
          bool canAccept = (!duringHoming && hdrValid &&
                            currentState == STATE_IDLE && isHomed &&
                            !commsFaultLatched && !isEstopActiveRaw());
#if !MEGA_CALIBRATION_VERIFIED
          canAccept = false;
#endif
          if (!canAccept) {
            sendCtrlReply(CMD_BATCH_NACK);
            if (hdrValid) {
              rxDiscardRemaining = (uint16_t)rxPendingBatchHdr.totalCaps * sizeof(CapTarget);
              rxState            = RX_DISCARD;
            } else {
              rxState = RX_SYNC;
            }
          } else {
            rxExpected = (uint16_t)rxPendingBatchHdr.totalCaps * sizeof(CapTarget);
            rxState    = RX_BATCH_BODY;
          }
        }
        break;

      case RX_BATCH_BODY:
        ((uint8_t*)batchQueue)[rxReceived++] = b;
        if (rxReceived >= rxExpected) {
          rxState    = RX_SYNC;
          rxReceived = 0;
          handleCompletedLegacyBatch();
        }
        break;
    }
  }
}

void checkRuntimeSafetyInputs() {
  if (currentState == STATE_HOMING || currentState == STATE_HARD_FAULT) return;

  // Priority 1: Auxiliary NC E-Stop contact (timed persistence >= ESTOP_DEBOUNCE_MS + >= 2 samples)
  if (pollDebouncedEstop()) {
    triggerHardFault(F("Physical E-Stop auxiliary contact open"));
    return;
  }

  // While UNHOMED (actuators disabled at boot), do not fault on unhomed switch positions
  if (currentState == STATE_UNHOMED) return;

  // Priority 2: Polled NC limit switches for X, Y (and Z when overtravel mode)
  if (pollDebouncedOvertravelLimits()) {
    triggerHardFault(F("Runtime X/Y/Z NC limit switch open or broken wire"));
  }
}

bool checkCommunicationLoss() {
  if (currentState == STATE_UNHOMED || currentState == STATE_IDLE ||
      currentState == STATE_HOMING || currentState == STATE_FAILSAFE_PARKING ||
      currentState == STATE_FAILSAFE_HALT || currentState == STATE_HARD_FAULT ||
      commsFaultLatched) {
    return false;
  }
  return (millis() - lastHeartbeatMs > COMMS_TIMEOUT_MS);
}

void executeSafeCommsLossPolicy() {
  commsFaultLatched = true;
  sendCtrlReply(CMD_RECOVERY_HALT);

  // If a single scanned cap has already been dispatched and is currently in its
  // active pick-and-place cycle, finish ONLY that active commanded cycle,
  // then park cleanly at (0, 0) via STATE_FAILSAFE_PARKING and latch halt.
  bool inActiveCapCycle = (currentState == STATE_MOVING_TO_CAP ||
                           currentState == STATE_LOWER_Z ||
                           currentState == STATE_GRIP_CAP ||
                           currentState == STATE_LIFT_Z ||
                           currentState == STATE_TRAVERSE_BIN ||
                           currentState == STATE_BIN_SETTLE ||
                           currentState == STATE_LOWER_BIN ||
                           currentState == STATE_RELEASE_CAP ||
                           currentState == STATE_RETRACT_Z);
  if (inActiveCapCycle) {
    batchTotal = 0; // Do not start any further queued caps after this one
#if HAS_GRIP_SENSOR
    DBG_PRINTLN(F("[COMMS_LOSS] Finishing active verified pick-place cycle, then parking at (0,0) to halt."));
#else
    DBG_PRINTLN(F("[COMMS_LOSS] Finishing active commanded pick-place cycle (cap possession unverified without HAS_GRIP_SENSOR), then parking at (0,0) to halt."));
#endif
    return;
  }

  pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
  pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_OPEN);
  if (!isZSafeForXYMotion()) {
    triggerHardFault(zUnsafeReason());
    return;
  }
  closedLoopMode        = false;
  hasInFlightCap        = false;
  capPossessionVerified = false;
  batchTotal            = 0;
  currentIdx            = 0;
  moveMachineToMm(0.0f, 0.0f);
  currentState          = STATE_FAILSAFE_PARKING;
  DBG_PRINTLN(F("[COMMS_LOSS] No active cycle; parking at (0,0) then latching fail-safe halt."));
}

void executeMotionStateMachine() {
  switch (currentState) {
    case STATE_UNHOMED:
    case STATE_IDLE:
    case STATE_HOMING:
    case STATE_AWAIT_NEXT_TARGET:
    case STATE_FAILSAFE_HALT:
    case STATE_HARD_FAULT:
      break;

    // Step 01: Traverse to Cap (X, Y) with Z raised and Gripper open
    case STATE_MOVING_TO_CAP:
      if (isGantryAtTarget()) {
        pca.setPWM(SERVO_Z_CH, 0, PWM_Z_LOWER_PICK);
        stateTimerMs = millis();
        currentState = STATE_LOWER_Z;
      }
      break;

    // Step 02: Lower Z linkage (~40 mm) over cap
    case STATE_LOWER_Z:
      if (millis() - stateTimerMs >= 350) {
        pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_CLOSE);
        stateTimerMs = millis();
        currentState = STATE_GRIP_CAP;
      }
      break;

    // Step 03: Clamp Gripper jaws (then relax to PWM_GRIP_HOLD to prevent MG90S stall heating)
    case STATE_GRIP_CAP:
      if (millis() - stateTimerMs >= 300) {
#if HAS_GRIP_SENSOR
        hasInFlightCap = true;
        if (isCapVerifiedHeld()) {
          capPossessionVerified = true;
          pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_HOLD);
          pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
          stateTimerMs = millis();
          currentState = STATE_LIFT_Z;
        } else {
          hasInFlightCap        = false;
          capPossessionVerified = false;
          pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_OPEN);
          pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
          stateTimerMs = millis();
          currentState = STATE_RETRACT_Z;
          DBG_PRINTLN(F("[GRIP_MISS] Cap-presence sensor not triggered; skipping bin drop."));
        }
#else
        hasInFlightCap        = true; // Commanded grip cycle active (physical cap possession UNVERIFIED)
        capPossessionVerified = false;
        pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_HOLD);
        pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
        stateTimerMs = millis();
        currentState = STATE_LIFT_Z;
#endif
      }
      break;

    // Step 04: Lift Z linkage back to 0 mm overhead clearance & confirm retracted switch before XY move
    case STATE_LIFT_Z:
      if (millis() - stateTimerMs >= 350) {
        if (!isZSafeForXYMotion()) {
          triggerHardFault(zUnsafeReason());
          return;
        }
#if HAS_GRIP_SENSOR
        if (!isCapVerifiedHeld()) {
          hasInFlightCap        = false;
          capPossessionVerified = false;
          pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_OPEN);
          stateTimerMs = millis();
          currentState = STATE_RETRACT_Z;
          DBG_PRINTLN(F("[GRIP_SLIP] Cap-presence lost during Z lift; aborting bin transit."));
          return;
        }
#endif
        uint8_t binId = currentCap.targetBinId;
        if (binId < 1 || binId > 4) binId = 1;
        moveMachineToMm(BIN_X_MM[binId], BIN_Y_MM[binId]);
        currentState = STATE_TRAVERSE_BIN;
      }
      break;

    // Step 05: Traverse to designated color bin; pause briefly to settle before bin-side capture
    case STATE_TRAVERSE_BIN:
      if (isGantryAtTarget()) {
        if (closedLoopMode && !commsFaultLatched) {
          stateTimerMs = millis();
          currentState = STATE_BIN_SETTLE;
        } else {
          pca.setPWM(SERVO_Z_CH, 0, PWM_Z_LOWER_BIN);
          stateTimerMs = millis();
          currentState = STATE_LOWER_BIN;
        }
      }
      break;

    // Step 05b: Stationary 120 ms XY settle at bin (Z raised) -> trigger pipelined camera scan
    case STATE_BIN_SETTLE:
      if (commsFaultLatched || (millis() - stateTimerMs >= BIN_SETTLE_MS)) {
        if (!commsFaultLatched) {
          sendCtrlReply(CMD_SCAN_WINDOW_OPEN);
        }
        pca.setPWM(SERVO_Z_CH, 0, PWM_Z_LOWER_BIN);
        stateTimerMs = millis();
        currentState = STATE_LOWER_BIN;
      }
      break;

    // Step 06: Lower Z partially (~25 mm) into bin opening (in parallel with vision analysis!)
    case STATE_LOWER_BIN:
      if (millis() - stateTimerMs >= 250) {
        pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_OPEN);
        stateTimerMs = millis();
        currentState = STATE_RELEASE_CAP;
      }
      break;

    // Step 07: Release Gripper jaws (cap drops into bin)
    case STATE_RELEASE_CAP:
      if (millis() - stateTimerMs >= 250) {
        hasInFlightCap        = false;
        capPossessionVerified = false;
        pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
        stateTimerMs = millis();
        currentState = STATE_RETRACT_Z;
      }
      break;

    // Step 08: Retract Z to 0 mm, emit progress pulse, await next closed-loop target or finish
    case STATE_RETRACT_Z:
      if (millis() - stateTimerMs >= 300) {
        if (!isZSafeForXYMotion()) {
          triggerHardFault(zUnsafeReason());
          return;
        }

        sendCtrlReply(CMD_CAP_PROGRESS);

        if (commsFaultLatched) {
          sendCtrlReply(CMD_RECOVERY_HALT);
          closedLoopMode = false;
          batchTotal     = 0;
          currentIdx     = 0;
          moveMachineToMm(0.0f, 0.0f);
          currentState   = STATE_FAILSAFE_PARKING;
          return;
        }

        if (closedLoopMode) {
          batchTotal = 0;
          currentIdx = 0;
          sendCtrlReply(CMD_AWAIT_NEXT);
          currentState = STATE_AWAIT_NEXT_TARGET;
          return;
        }

        currentIdx++;
        if (currentIdx < batchTotal) {
          currentCap = batchQueue[currentIdx];
          moveBoardToMm(currentCap.boardX_mm, currentCap.boardY_mm);
          currentState = STATE_MOVING_TO_CAP;
        } else {
          moveMachineToMm(0.0f, 0.0f);
          currentState = STATE_PARKING_HOME;
        }
      }
      break;

    // Clear-FOV verification park (gantry clears bridge off board, stays in active session)
    case STATE_PARKING_FOR_SCAN:
      if (isGantryAtTarget()) {
        sendCtrlReply(CMD_AWAIT_NEXT);
        currentState = STATE_AWAIT_NEXT_TARGET;
      }
      break;

    case STATE_PARKING_HOME:
      if (isGantryAtTarget()) {
#if REZERO_ON_SESSION_FINISH
        if (!rezeroAtHomeSwitches()) {
          return; // triggerHardFault already latched
        }
#endif
        closedLoopMode = false;
        batchTotal     = 0;
        currentIdx     = 0;
        sendCtrlReply(CMD_BATCH_COMPLETE);
        currentState = STATE_IDLE;
      }
      break;

    case STATE_FAILSAFE_PARKING:
      if (isGantryAtTarget()) {
        digitalWrite(PIN_STEPPER_EN, HIGH);
        closedLoopMode        = false;
        isHomed               = false;
        hasInFlightCap        = false;
        capPossessionVerified = false;
        batchTotal            = 0;
        currentIdx            = 0;
        currentState          = STATE_FAILSAFE_HALT;
        sendCtrlReply(CMD_RECOVERY_HALT);
        DBG_PRINTLN(F("[COMMS_LOSS] Parked at (0,0) & halted. Explicit CRC16 re-arm & re-home required."));
      }
      break;
  }
}

void setup() {
  // Keep actuators strictly DISABLED during power-up and USB/DTR resets!
  pinMode(PIN_SERVO_OE, OUTPUT);
  digitalWrite(PIN_SERVO_OE, HIGH);

  pinMode(PIN_STEPPER_EN, OUTPUT);
  digitalWrite(PIN_STEPPER_EN, HIGH);

  pinMode(PIN_X_HOME, INPUT_PULLUP);
  pinMode(PIN_Y_HOME, INPUT_PULLUP);
  pinMode(PIN_Z_HOME, INPUT_PULLUP);
  pinMode(PIN_ESTOP,  INPUT_PULLUP);

#if ENABLE_MAX_ENDSTOPS
  pinMode(PIN_X_MAX, INPUT_PULLUP);
  pinMode(PIN_Y_MAX, INPUT_PULLUP);
#endif
#if HAS_GRIP_SENSOR
  pinMode(PIN_GRIP_SENSE, INPUT_PULLUP);
#endif

  VISION_SERIAL.begin(115200);
#if !VISION_USE_USB_SERIAL
  Serial.begin(115200);   // V1 USB Debug Monitor
#elif ENABLE_AUX_SERIAL1_DEBUG
  Serial1.begin(115200);  // Optional V2 AUX TTL Debug Monitor (Pins 18/19)
#endif

  DBG_PRINTLN(F("=== CapSorter Mega Motion Controller (Pre-Validation) ==="));
  DBG_PRINT(F("Nominal Scale (1/4 microstep, steps/mm): X=")); DBG_PRINT(STEPS_PER_MM_X);
  DBG_PRINT(F(" Y=")); DBG_PRINTLN(STEPS_PER_MM_Y);
  DBG_PRINT(F("Tool Offset (mm): dX=")); DBG_PRINT(TOOL_OFFSET_X_MM);
  DBG_PRINT(F(" dY=")); DBG_PRINTLN(TOOL_OFFSET_Y_MM);
#if !MEGA_CALIBRATION_VERIFIED
  DBG_PRINTLN(F("[FAIL-CLOSED] MEGA_CALIBRATION_VERIFIED=0: motion inhibited until bench values are set."));
#endif
#if Z_LIMIT_IS_OVERTRAVEL
  DBG_PRINTLN(F("[WARN] Z_LIMIT_IS_OVERTRAVEL=1: Pin 24 verifies overtravel circuit only (not Z retracted position)."));
#else
  DBG_PRINTLN(F("[INFO] Z_LIMIT_IS_OVERTRAVEL=0: Pin 24 verifies physical Z top-retracted confirmation."));
#endif

  Wire.begin();
  pca.begin();
  Wire.setClock(400000);            // Re-assert 400 kHz Fast-Mode I2C after pca.begin()
  Wire.setWireTimeout(3000, true);  // 3 ms AVR I2C bus timeout + auto-reset prevents EMI lockup
  pca.setPWMFreq(50);               // 50 Hz analog servo PWM

  // SAFE BOOT POLICY (H2/M1): NEVER auto-home in setup()!
  // Logic rails power up before 12V SMPS, and Linux serial open may assert DTR.
  // Stay safely in STATE_UNHOMED (actuators disabled) until explicit CRC16 CMD_REARM_HOME.
  isHomed      = false;
  currentState = STATE_UNHOMED;
#if MEGA_CALIBRATION_VERIFIED
  sendCtrlReply(CMD_STATUS_UNHOMED);
  DBG_PRINTLN(F("[UNHOMED] Boot complete (actuators disabled). Turn 12V ON & send CRC16 CMD_REARM_HOME to home."));
#else
  sendCtrlReply(CMD_STATUS_UNCONFIGURED);
#endif
}

void loop() {
  // 1. Poll E-stop auxiliary contact and X/Y/Z NC limit switches (timed persistence debounce)
  checkRuntimeSafetyInputs();

  // 2. Step only when actively homed/moving and fault-free
  if (currentState != STATE_UNHOMED &&
      currentState != STATE_HARD_FAULT &&
      currentState != STATE_FAILSAFE_HALT) {
    stepperX.run();
    stepperY.run();
  }

  // 3. Poll framed host control commands, single targets, legacy batches & heartbeats
  pollVisionHostPackets(false);

  // 4. Execute non-blocking 8-step pick-and-place state machine
  executeMotionStateMachine();

  // 5. Watchdog: latch fail-safe halt if UART heartbeat drops during active motion
  if (checkCommunicationLoss()) {
    executeSafeCommsLossPolicy();
  }
}
```

### 6.3 Raspberry Pi Zero 2 W Vision & Closed-Loop Planner (`pi_zero_vision.py`)

- **Repository Path:** `firmware/v2_pizero2w/pi_zero_vision.py`
- **Target Device / Role:** Raspberry Pi Zero 2 W (V2 — Bookworm 64-bit OS Lite)
- **Length:** 1892 lines
- **Upload / Execution Notes:** Run on Pi Zero 2 W after installing `99-capsorter-mega.rules`, `capsorter_vision.service`, and generating validated calibration `.npz` via Stage 5 / `fisheye_calibrate.py`.

```python
#!/usr/bin/env python3
# =========================================================================
# Raspberry Pi Zero 2 W - Autonomous CapSorter Vision & Closed-Loop Planner (V2)
# Status: Pre-Validation Engineering Firmware (requires bench calibration)
# Hardware: Quad-Core Cortex-A53 @ 1 GHz | 512 MB RAM | 16 GB microSD
# Display:  3.5" SPI Touch LCD V3.0 (480x320, GPIO Pins 1-26 -> /dev/fb0 HUD)
# Camera:   8MP Sony IMX219 160-deg CSI Camera (top-center, looking straight down)
# Link:     Micro-USB OTG -> USB-A-to-USB-B Cable -> Arduino Mega USB-B Serial (/dev/capsorter_mega @ 115200)
# =========================================================================
import argparse
import glob
import math
import os
import struct
import sys
import threading
import time
import cv2
import numpy as np

try:
    import serial
    HAS_PYSERIAL = True
    SERIAL_EXCEPTIONS = (serial.SerialException, OSError)
except ImportError:
    serial = None
    HAS_PYSERIAL = False
    SERIAL_EXCEPTIONS = (OSError,)

DEFAULT_SERIAL_PORT = "auto"

try:
    from picamera2 import Picamera2
    HAS_PICAMERA2 = True
except ImportError:
    HAS_PICAMERA2 = False

# Protocol Constants (must match firmware/common/packet_protocol.h identically)
MAX_BATCH_CAPS          = 100
PROTOCOL_MAGIC_BYTE     = 0x5A
PROTOCOL_SINGLE_MAGIC   = 0x5B
PROTOCOL_CTRL_H2M_MAGIC = 0x5C
PROTOCOL_CTRL_M2H_MAGIC = 0x5D
CMD_BATCH_ACK           = 0xA1
CMD_BATCH_NACK          = 0xA2
CMD_BATCH_COMPLETE      = 0xA3
CMD_CAP_PROGRESS        = 0xA4
CMD_SCAN_WINDOW_OPEN    = 0xA5
CMD_AWAIT_NEXT          = 0xA6
CMD_QUERY_STATUS        = 0xB0
CMD_STATUS_READY        = 0xB1
CMD_STATUS_BUSY         = 0xB2
CMD_STATUS_FAULT        = 0xB3
CMD_REARM_HOME          = 0xB4
CMD_PARK_FOR_SCAN       = 0xB5
CMD_FINISH_SESSION      = 0xB6
CMD_STATUS_UNHOMED      = 0xB7
CMD_STATUS_UNCONFIGURED = 0xB8
CMD_HEARTBEAT_PING      = 0xF0
CMD_RECOVERY_HALT       = 0xEE
CMD_HARD_FAULT          = 0xEF

COLOR_RED, COLOR_YELLOW, COLOR_GREEN, COLOR_BLUE = 1, 2, 3, 4

# Continuous 300x300 mm Open Flat Sorting Workspace & Gripper Geometry (verify on bench)
BOARD_SIZE_MM             = 300.0
CAP_RADIUS_MM             = 15.0   # Nominal beverage cap radius (28-32 mm diameter)
CAP_RADIUS_MAX_MM         = 16.0   # Worst-case Ø32 mm bottle cap radius for jaw clearance checks
MIN_CAP_SEPARATION_MM     = 22.0   # Distinguishes touching 28 mm caps while merging split blobs
SAFE_PICK_MIN_X_MM        = 18.0   # Keeps cap rim on plate & carriage clear of X-home switch
SAFE_PICK_MAX_X_MM        = 282.0
SAFE_PICK_MIN_Y_MM        = 18.0   # Keeps cap rim on plate & carriage clear of Y-home switch
SAFE_PICK_MAX_Y_MM        = 282.0

# Parallel Gripper Jaw Footprint (jaws open along X-axis; configurable to "Y")
GRIPPER_JAW_AXIS          = "X"
JAW_INNER_HALF_MM         = 18.0   # Open jaw inner gap = 36 mm (+/-18 mm from center)
JAW_OUTER_HALF_MM         = 26.0   # Outer jaw finger face reaches +/-26 mm along jaw axis
JAW_WIDTH_HALF_MM         = 10.0   # Finger pad half-width perpendicular to jaw axis
JAW_CLEARANCE_PAD_MM      = 1.5    # Extra safety margin around neighboring cap rims (r_check = 17.5 mm)

# Overhead Camera Bridge Occlusion & Closed-Loop Retry Protection
BRIDGE_OCCLUSION_HALF_MM  = 35.0   # Masked horizontal Y strip when bridge sits at BIN_Y (0 disables)
MISSED_PICK_RADIUS_MM     = 14.0   # Same-color cap still within 14 mm after pick => missed attempt
MAX_PICK_RETRIES          = 3      # Quarantine stuck/ungraspable cap zone after 3 failed attempts
MAX_SESSION_CYCLES        = 200    # Hard safety bound on closed-loop pick cycles per session

# Supervision Timeouts (dynamic batch ceiling + per-cap stall timer + guarded vision heartbeat)
HEARTBEAT_INTERVAL_S     = 0.25
RX_POLL_INTERVAL_S       = 0.015 # Decoupled 15 ms RX polling for low-latency 0xA5 / 0xA6 response
READY_POLL_INTERVAL_S    = 0.5
MAX_SINGLE_CAP_S         = 25.0  # Reset whenever Mega emits CMD_CAP_PROGRESS / CMD_AWAIT_NEXT
PER_CAP_BUDGET_S         = 18.0  # Worst-case cap cycle + margin
BATCH_OVERHEAD_S         = 30.0  # Parking & handshake margin
MAX_VISION_STAGE_STALL_S = 3.5   # Hard liveness budget: if vision freezes >3.5s, stop heartbeating so Mega halts!
BIN_DROP_BUDGET_MS       = 800.0 # Warn when capture + OpenCV exceeds bin-drop parallel hiding window

DEFAULT_CALIB_PATHS = {
    "picamera2_imx219": "/home/pi/capsorter/calibration_csi_imx219.npz",
    "usb_v4l2":         "/home/pi/capsorter/calibration_usb.npz",
}

# Bin Coordinates (mm) outside 300x300 mm sorting board
BIN_COORDS = {
    COLOR_RED:    (355.0, 55.0,  1),
    COLOR_YELLOW: (355.0, 130.0, 2),
    COLOR_GREEN:  (355.0, 205.0, 3),
    COLOR_BLUE:   (355.0, 280.0, 4),
}

# HSV Thresholds for Diffused LED Top Illumination (verify on bench under target lighting)
HSV_RANGES = {
    COLOR_RED:    [((0, 100, 70), (10, 255, 255)), ((168, 100, 70), (180, 255, 255))],
    COLOR_YELLOW: [((18, 110, 90), (35, 255, 255))],
    COLOR_GREEN:  [((38, 85, 65),  (85, 255, 255))],
    COLOR_BLUE:   [((98, 100, 70), (132, 255, 255))],
}


class CalibrationError(RuntimeError):
    """Raised when camera calibration is missing, malformed, unverified, or mismatched."""


class _GuardedHeartbeatSupervisor:
    """
    Dedicated guarded background heartbeat thread for V2 closed-loop sessions.

    Prevents transient camera capture or OpenCV spikes (>1.2 s) from spuriously
    tripping Mega's UART comms watchdog while refusing blind heartbeating:
      - The main vision thread MUST refresh a bounded liveness deadline before
        each capture/detect stage (<= max_stall_s, default 3.5 s).
      - If the main thread genuinely stalls past that deadline, this thread
        immediately stops sending CMD_HEARTBEAT_PING (0xF0) and sets
        vision_stalled=True so Mega executes its safe park-and-halt policy.
      - Any serial I/O failure sets link_lost=True and stops immediately.
    """

    def __init__(
        self,
        controller,
        interval_s: float = HEARTBEAT_INTERVAL_S,
        max_stall_s: float = MAX_VISION_STAGE_STALL_S,
        clock=time.monotonic,
    ):
        self.controller = controller
        self.interval_s = max(0.02, float(interval_s))
        self.max_stall_s = max(0.1, float(max_stall_s))
        self.clock = clock
        self._stop_evt = threading.Event()
        self._state_lock = threading.Lock()
        self._liveness_deadline = self.clock() + self.max_stall_s
        self._thread = None
        self.vision_stalled = False
        self.link_lost = False
        self.pings_sent = 0

    def refresh_liveness(self, budget_s: float = None):
        budget = self.max_stall_s if budget_s is None else max(0.1, float(budget_s))
        with self._state_lock:
            self._liveness_deadline = self.clock() + budget

    def _run(self):
        while not self._stop_evt.is_set():
            with self._state_lock:
                deadline = self._liveness_deadline
            if self.clock() > deadline:
                self.vision_stalled = True
                print(
                    f"[WATCHDOG] Vision main thread exceeded {self.max_stall_s:.2f}s liveness budget; "
                    "stopping heartbeat so Mega enters fail-safe halt.",
                    file=sys.stderr,
                )
                self._stop_evt.set()
                return
            try:
                self.controller._send_ctrl_cmd(CMD_HEARTBEAT_PING)
                self.pings_sent += 1
            except SERIAL_EXCEPTIONS:
                self.link_lost = True
                self.controller._close_serial()
                self._stop_evt.set()
                return
            self._stop_evt.wait(self.interval_s)

    def start(self):
        if self._thread is not None:
            return
        self.refresh_liveness()
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run, name="mega_guarded_heartbeat", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None


def open_serial_no_dtr(port: str, baudrate: int = 115200, timeout: float = 0.5):
    """
    Opens the Arduino Mega USB-B serial interface while clearing DTR/RTS prior
    to open() when supported by pyserial, avoiding spurious ATmega2560 resets.
    Falls back cleanly for minimal Serial mocks in unit tests.
    """
    if not HAS_PYSERIAL or serial is None:
        raise RuntimeError("pyserial is not installed")
    try:
        ser = serial.Serial()
    except TypeError:
        ser = None
    if ser is not None and hasattr(ser, "open"):
        ser.port = port
        ser.baudrate = baudrate
        ser.timeout = timeout
        if hasattr(ser, "dtr"):
            ser.dtr = False
        if hasattr(ser, "rts"):
            ser.rts = False
        ser.open()
        return ser
    ser = serial.Serial(port, baudrate=baudrate, timeout=timeout)
    try:
        if hasattr(ser, "dtr"):
            ser.dtr = False
        if hasattr(ser, "rts"):
            ser.rts = False
    except Exception:
        pass
    return ser


def resolve_serial_port(
    port_spec: str = DEFAULT_SERIAL_PORT,
    exists_fn=os.path.exists,
    glob_fn=glob.glob,
) -> str:
    """
    Resolves the Arduino Mega USB-B serial interface path.
    In 'auto' mode, prefers the persistent udev symlink (/dev/capsorter_mega)
    for Arduino Mega 2560 USB-B (ATmega16U2 / CH340G), then /dev/serial/by-id/*,
    /dev/ttyACM*, /dev/ttyUSB*, falling back to /dev/serial0 if none are present.
    """
    if port_spec and port_spec != "auto":
        return str(port_spec)

    if exists_fn("/dev/capsorter_mega"):
        return "/dev/capsorter_mega"

    by_id = sorted(glob_fn("/dev/serial/by-id/*"))
    preferred_tokens = (
        "arduino", "2341", "2a03", "mega",
        "ch340", "ch9102", "ch343", "cp210",
        "1a86", "10c4", "0403", "ftdi", "silicon_labs", "wch",
    )
    for path in by_id:
        low = os.path.basename(path).lower()
        if any(tok in low for tok in preferred_tokens):
            return path
    if by_id:
        return by_id[0]

    for pattern in ("/dev/ttyACM*", "/dev/ttyUSB*"):
        matches = sorted(glob_fn(pattern))
        if matches:
            return matches[0]

    return "/dev/serial0"


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def pack_ctrl_frame(opcode: int, seq: int = 0, magic: int = PROTOCOL_CTRL_H2M_MAGIC) -> bytes:
    """
    Packs a 5-byte CRC16-CCITT bidirectional control frame:
      [magic (0x5C H->M or 0x5D M->H)][opcode][seq][crc16_lo][crc16_hi]
    """
    hdr = struct.pack("<BBB", magic & 0xFF, opcode & 0xFF, seq & 0xFF)
    return hdr + struct.pack("<H", crc16_ccitt(hdr))


def unpack_ctrl_frame(frame: bytes, expected_magic: int = PROTOCOL_CTRL_M2H_MAGIC):
    """
    Validates a 5-byte CRC16-CCITT control frame and returns (opcode, seq),
    or None if magic/length/CRC16 fails.
    """
    if len(frame) != 5 or frame[0] != (expected_magic & 0xFF):
        return None
    expected_crc = struct.unpack_from("<H", frame, 3)[0]
    if crc16_ccitt(frame[:3]) != expected_crc:
        return None
    return (frame[1], frame[2])


def load_and_validate_calibration(
    calib_file: str,
    expected_camera_type: str,
    expected_size: tuple,
    allow_zero_parallax: bool = False,
) -> dict:
    """
    Fail-closed calibration loader. Refuses missing files, uncalibrated placeholders,
    mismatched camera types (e.g. CSI calibration on USB webcam), resolution mismatches,
    malformed/non-finite matrices, or missing parallax height configuration.
    """
    if not calib_file or not os.path.isfile(calib_file):
        raise CalibrationError(
            f"Calibration file not found: '{calib_file}'. "
            f"Run fisheye_calibrate.py for camera_type='{expected_camera_type}' before enabling motion."
        )

    try:
        cal = np.load(calib_file, allow_pickle=False)
    except Exception as exc:
        raise CalibrationError(f"Failed to read calibration archive '{calib_file}': {exc}") from exc

    required = ("K", "D", "H", "camera_type", "lens_model", "image_size", "calibrated")
    missing = [k for k in required if k not in cal.files]
    if missing:
        raise CalibrationError(
            f"Calibration file '{calib_file}' is missing required keys {missing}. "
            "Re-generate with fisheye_calibrate.py."
        )

    is_calibrated = bool(np.asarray(cal["calibrated"]).item())
    if not is_calibrated:
        raise CalibrationError(
            f"Calibration file '{calib_file}' is marked uncalibrated (calibrated=False). "
            "Motion inhibited until real checkerboard + fiducial calibration is completed."
        )

    cal_camera_type = str(np.asarray(cal["camera_type"]).item())
    if cal_camera_type != expected_camera_type:
        raise CalibrationError(
            f"Calibration camera_type mismatch: file has '{cal_camera_type}', "
            f"but active camera is '{expected_camera_type}'. Use a calibration file "
            "captured on this exact camera and lens."
        )

    lens_model = str(np.asarray(cal["lens_model"]).item())
    if lens_model not in ("fisheye", "pinhole"):
        raise CalibrationError(f"Unsupported lens_model '{lens_model}' in '{calib_file}'.")

    cal_size = tuple(int(v) for v in np.asarray(cal["image_size"]).reshape(-1))
    if cal_size != tuple(expected_size):
        raise CalibrationError(
            f"Calibration image_size {cal_size} does not match configured capture size {tuple(expected_size)}."
        )

    try:
        K = np.asarray(cal["K"], dtype=np.float64).reshape((3, 3))
        H = np.asarray(cal["H"], dtype=np.float64).reshape((3, 3))
        D = np.asarray(cal["D"], dtype=np.float64).reshape((-1, 1))
    except ValueError as exc:
        raise CalibrationError(f"Invalid matrix dimensions in '{calib_file}': {exc}") from exc

    if lens_model == "fisheye" and D.shape != (4, 1):
        raise CalibrationError(f"Fisheye distortion vector D must have shape (4, 1), got {D.shape}.")
    if lens_model == "pinhole" and D.shape[0] < 4:
        raise CalibrationError(f"Pinhole distortion vector D must have >=4 coefficients, got {D.shape}.")

    if not (np.all(np.isfinite(K)) and np.all(np.isfinite(D)) and np.all(np.isfinite(H))):
        raise CalibrationError(f"Calibration matrices in '{calib_file}' contain NaN or Inf values.")
    if abs(np.linalg.det(H)) < 1e-12:
        raise CalibrationError(f"Homography matrix H in '{calib_file}' is singular.")

    camera_height_mm = (
        float(np.asarray(cal["camera_height_mm"]).item())
        if "camera_height_mm" in cal.files else 0.0
    )
    cap_height_mm = (
        float(np.asarray(cal["cap_height_mm"]).item())
        if "cap_height_mm" in cal.files else 13.0
    )
    tool_offset_x_mm = (
        float(np.asarray(cal["tool_offset_x_mm"]).item())
        if "tool_offset_x_mm" in cal.files else 0.0
    )
    tool_offset_y_mm = (
        float(np.asarray(cal["tool_offset_y_mm"]).item())
        if "tool_offset_y_mm" in cal.files else 0.0
    )
    if not (
        math.isfinite(camera_height_mm)
        and math.isfinite(cap_height_mm)
        and math.isfinite(tool_offset_x_mm)
        and math.isfinite(tool_offset_y_mm)
    ):
        raise CalibrationError(f"Non-finite parallax heights or tool offsets in '{calib_file}'.")

    if not allow_zero_parallax and not (camera_height_mm > cap_height_mm > 0.0):
        raise CalibrationError(
            f"Parallax configuration invalid in '{calib_file}': "
            f"camera_height_mm ({camera_height_mm:.1f}) must exceed cap_height_mm ({cap_height_mm:.1f}) > 0. "
            "Re-run fisheye_calibrate.py with measured --camera-height-mm (e.g. 250-380 mm)."
        )

    return {
        "K": K,
        "D": D,
        "H": H,
        "camera_type": cal_camera_type,
        "lens_model": lens_model,
        "image_size": cal_size,
        "camera_height_mm": camera_height_mm,
        "cap_height_mm": cap_height_mm,
        "tool_offset_x_mm": tool_offset_x_mm,
        "tool_offset_y_mm": tool_offset_y_mm,
    }


def _circle_intersects_rect(cx: float, cy: float, radius: float, x0: float, y0: float, x1: float, y1: float) -> bool:
    """Exact 2D circle vs axis-aligned rectangle intersection check."""
    nearest_x = min(max(cx, x0), x1)
    nearest_y = min(max(cy, y0), y1)
    dx = cx - nearest_x
    dy = cy - nearest_y
    return (dx * dx + dy * dy) < (radius * radius)


class PiZeroVisionController:
    def __init__(
        self,
        calib_file: str = None,
        serial_port: str = DEFAULT_SERIAL_PORT,
        camera_type: str = None,
        width: int = 640,
        height: int = 480,
        init_hardware: bool = True,
        bridge_occlusion_half_mm: float = BRIDGE_OCCLUSION_HALF_MM,
        jaw_axis: str = GRIPPER_JAW_AXIS,
        camera_height_mm: float = None,
        cap_height_mm: float = None,
        tool_offset_x_mm: float = None,
        tool_offset_y_mm: float = None,
        allow_zero_parallax: bool = False,
        state_callback=None,
        hud_suspend_callback=None,
    ):
        self.width = int(width)
        self.height = int(height)
        self.batch_id = 1
        self.serial_port_spec = serial_port
        self.resolved_serial_port = resolve_serial_port(serial_port)
        self.state_callback = state_callback
        self.hud_suspend_callback = hud_suspend_callback
        self.paused = False
        self.bridge_occlusion_half_mm = max(0.0, float(bridge_occlusion_half_mm))
        self.jaw_axis = str(jaw_axis).upper()
        if self.jaw_axis not in ("X", "Y"):
            raise ValueError(f"Unsupported jaw_axis '{jaw_axis}'; expected 'X' or 'Y'")

        self.kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self.kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

        # Resolve active camera type explicitly before loading calibration
        if camera_type is None:
            self.camera_type = "picamera2_imx219" if HAS_PICAMERA2 else "usb_v4l2"
        else:
            if camera_type not in DEFAULT_CALIB_PATHS:
                raise ValueError(f"Unsupported camera_type '{camera_type}'")
            self.camera_type = camera_type

        resolved_calib = calib_file or DEFAULT_CALIB_PATHS[self.camera_type]

        # Fail-closed calibration check (NO silent fallback to hard-coded matrices)
        defer_parallax_check = (camera_height_mm is not None) or (cap_height_mm is not None)
        cal = load_and_validate_calibration(
            calib_file=resolved_calib,
            expected_camera_type=self.camera_type,
            expected_size=(self.width, self.height),
            allow_zero_parallax=bool(allow_zero_parallax or defer_parallax_check),
        )
        self.K = cal["K"]
        self.D = cal["D"]
        self.H = cal["H"]
        self.H_inv = np.linalg.inv(self.H)
        self.lens_model = cal["lens_model"]
        self.camera_height_mm = (
            float(camera_height_mm) if camera_height_mm is not None else cal["camera_height_mm"]
        )
        self.cap_height_mm = (
            float(cap_height_mm) if cap_height_mm is not None else cal["cap_height_mm"]
        )
        self.tool_offset_x_mm = (
            float(tool_offset_x_mm) if tool_offset_x_mm is not None else cal["tool_offset_x_mm"]
        )
        self.tool_offset_y_mm = (
            float(tool_offset_y_mm) if tool_offset_y_mm is not None else cal["tool_offset_y_mm"]
        )
        if not (math.isfinite(self.tool_offset_x_mm) and math.isfinite(self.tool_offset_y_mm)):
            raise CalibrationError("tool_offset_x_mm and tool_offset_y_mm must be finite numbers.")
        if not allow_zero_parallax and not (self.camera_height_mm > self.cap_height_mm > 0.0):
            raise CalibrationError(
                f"Parallax configuration invalid: camera_height_mm ({self.camera_height_mm:.1f}) "
                f"must exceed cap_height_mm ({self.cap_height_mm:.1f}) > 0."
            )

        # Derive scale (px/mm) and camera optical center on the board for parallax & Watershed splitting
        self.px_per_mm = self._estimate_px_per_mm()
        self.expected_cap_radius_px = CAP_RADIUS_MM * self.px_per_mm
        self.cam_center_board_mm = self._estimate_optical_center_board_mm()

        # Precompute undistortion lookup maps using the validated camera's lens model
        if self.lens_model == "fisheye":
            self.map1, self.map2 = cv2.fisheye.initUndistortRectifyMap(
                self.K, self.D, np.eye(3, dtype=np.float64), self.K,
                (self.width, self.height), cv2.CV_16SC2,
            )
        else:
            self.map1, self.map2 = cv2.initUndistortRectifyMap(
                self.K, self.D, None, self.K,
                (self.width, self.height), cv2.CV_16SC2,
            )

        self.uart = None
        self._uart_lock = threading.Lock()
        self._tx_seq = 0
        self._rx_buf = bytearray()
        self.last_mega_status = None
        self._last_pick_missed = False
        self._session_retry_records = []
        self._session_quarantined_zones = []
        self.picam2 = None
        self.usb_cam = None

        if init_hardware:
            if HAS_PYSERIAL:
                self.reconnect_serial()
            if self.camera_type == "picamera2_imx219":
                if not HAS_PICAMERA2:
                    raise RuntimeError("picamera2_imx219 requested, but Picamera2 is not installed.")
                self.picam2 = Picamera2()
                # raw={"size": (1640, 1232)} forces full-sensor 2x2 binning on IMX219 before
                # ISP downscaling to 640x480, preserving wide FOV.
                # In Picamera2/DRM naming, "RGB888" outputs 24-bit [B, G, R] matching OpenCV BGR.
                cfg = self.picam2.create_still_configuration(
                    main={"size": (self.width, self.height), "format": "RGB888"},
                    raw={"size": (1640, 1232)},
                )
                self.picam2.configure(cfg)
                self.picam2.start()
                time.sleep(0.8)  # Warm up sensor under diffused LED light plate
                # Capture converged AE/AWB metadata so disabling auto-loops preserves
                # true white balance & exposure instead of resetting ColourGains to (1,1).
                meta = self.picam2.capture_metadata()
                lock_ctrls = {"AeEnable": False, "AwbEnable": False}
                if "ExposureTime" in meta:
                    lock_ctrls["ExposureTime"] = int(meta["ExposureTime"])
                if "AnalogueGain" in meta:
                    lock_ctrls["AnalogueGain"] = float(meta["AnalogueGain"])
                if "ColourGains" in meta and len(meta["ColourGains"]) == 2:
                    lock_ctrls["ColourGains"] = (
                        float(meta["ColourGains"][0]),
                        float(meta["ColourGains"][1]),
                    )
                self.picam2.set_controls(lock_ctrls)
            else:
                self.usb_cam = cv2.VideoCapture(0)
                if not self.usb_cam.isOpened():
                    raise RuntimeError("Failed to open USB camera device 0.")
                self.usb_cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                self.usb_cam.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                self.usb_cam.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)

    def _estimate_px_per_mm(self) -> float:
        pts_mm = np.array([[[150.0, 150.0]], [[170.0, 150.0]], [[150.0, 170.0]]], dtype=np.float32)
        uv = cv2.perspectiveTransform(pts_mm, self.H_inv).reshape(3, 2)
        dx = float(np.linalg.norm(uv[1] - uv[0])) / 20.0
        dy = float(np.linalg.norm(uv[2] - uv[0])) / 20.0
        scale = 0.5 * (dx + dy)
        return scale if (math.isfinite(scale) and scale > 0.2) else 1.5

    def _estimate_optical_center_board_mm(self) -> tuple:
        cx_px, cy_px = float(self.K[0, 2]), float(self.K[1, 2])
        pt = np.array([[[cx_px, cy_px]]], dtype=np.float32)
        mapped = cv2.perspectiveTransform(pt, self.H)[0][0]
        bx, by = float(mapped[0]), float(mapped[1])
        if math.isfinite(bx) and math.isfinite(by) and -50.0 <= bx <= 350.0 and -50.0 <= by <= 350.0:
            return (bx, by)
        return (BOARD_SIZE_MM * 0.5, BOARD_SIZE_MM * 0.5)

    def apply_parallax_correction(self, x_mm: float, y_mm: float) -> tuple:
        """
        Compensates outward radial parallax caused by cap height (h_cap ~ 13 mm)
        relative to the Z=0 calibrated board plane when viewed from overhead H_cam.
        Disabled automatically if camera_height_mm <= cap_height_mm or <= 0.
        """
        if self.camera_height_mm > self.cap_height_mm > 0.0:
            scale = 1.0 - (self.cap_height_mm / self.camera_height_mm)
            cx, cy = self.cam_center_board_mm
            return (cx + (x_mm - cx) * scale, cy + (y_mm - cy) * scale)
        return (x_mm, y_mm)

    def undistort_frame(self, raw_bgr: np.ndarray) -> np.ndarray:
        return cv2.remap(raw_bgr, self.map1, self.map2, interpolation=cv2.INTER_LINEAR)

    def capture_rectified_frame(self) -> np.ndarray:
        if self.picam2 is not None:
            raw = self.picam2.capture_array("main")
        elif self.usb_cam is not None:
            for _ in range(4):
                self.usb_cam.grab()
            ok, raw = self.usb_cam.read()
            if not ok:
                raise RuntimeError("USB camera frame acquisition failed")
        else:
            raise RuntimeError("No active camera hardware initialized")
        if raw.shape[1] != self.width or raw.shape[0] != self.height:
            raise CalibrationError(
                f"Captured frame size {(raw.shape[1], raw.shape[0])} does not match "
                f"calibrated resolution {(self.width, self.height)}."
            )
        return self.undistort_frame(raw)

    def _split_touching_cap_contour(self, cnt: np.ndarray, binary_mask: np.ndarray) -> list:
        """
        Separates merged contours of 2+ touching same-color caps (pairs, triangles,
        grids) using Euclidean distance transform + local peak extraction while
        preserving interior plywood gaps between touching caps.
        """
        x, y, w, h = cv2.boundingRect(cnt)
        pad = 2
        contour_roi = np.zeros((h + 2 * pad, w + 2 * pad), dtype=np.uint8)
        shifted = cnt - np.array([[[x - pad, y - pad]]], dtype=cnt.dtype)
        cv2.drawContours(contour_roi, [shifted], -1, 255, cv2.FILLED)

        # Intersect with actual binary_mask so interior gaps (e.g. center of 3 touching caps) remain 0
        roi = np.zeros_like(contour_roi)
        roi[pad:pad + h, pad:pad + w] = binary_mask[y:y + h, x:x + w]
        roi = cv2.bitwise_and(roi, contour_roi)

        dist = cv2.distanceTransform(roi, cv2.DIST_L2, 5)
        dist_smooth = cv2.GaussianBlur(dist, (5, 5), 1.0)

        min_peak_val = max(4.0, 0.45 * self.expected_cap_radius_px)
        k_size = max(5, int(round(self.expected_cap_radius_px * 0.55)) | 1)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_size, k_size))
        dilated = cv2.dilate(dist_smooth, kernel)

        peak_mask = ((dist_smooth >= dilated - 1e-4) & (dist >= min_peak_val)).astype(np.uint8)
        num_labels, _, _, centroids = cv2.connectedComponentsWithStats(peak_mask)

        peaks = []
        for lbl in range(1, num_labels):
            px, py = float(centroids[lbl][0]), float(centroids[lbl][1])
            ix = min(max(int(round(px)), 0), dist.shape[1] - 1)
            iy = min(max(int(round(py)), 0), dist.shape[0] - 1)
            r_val = float(dist[iy, ix])
            if r_val >= min_peak_val:
                peaks.append((px + x - pad, py + y - pad, r_val))

        # Suppress secondary sub-peaks closer than 1.25 * expected_cap_radius_px
        peaks.sort(key=lambda p: p[2], reverse=True)
        min_sep_px = max(8.0, 1.25 * self.expected_cap_radius_px)
        kept = []
        for u, v, r_val in peaks:
            if any(math.hypot(u - ku, v - kv) < min_sep_px for ku, kv, _ in kept):
                continue
            kept.append((u, v, math.pi * r_val * r_val))
        return kept

    def deduplicate_spatial_nms(self, candidates: list) -> list:
        sorted_cands = sorted(candidates, key=lambda c: c.get("_area", 0.0), reverse=True)
        accepted = []
        for cand in sorted_cands:
            if any(
                math.hypot(cand["boardX_mm"] - a["boardX_mm"],
                           cand["boardY_mm"] - a["boardY_mm"]) < MIN_CAP_SEPARATION_MM
                for a in accepted
            ):
                continue
            item = {k: v for k, v in cand.items() if k != "_area"}
            item["capId"] = len(accepted) + 1
            accepted.append(item)
        return accepted[:MAX_BATCH_CAPS]

    def detect_caps(self, rectified_bgr: np.ndarray, occluded_y_mm: float = None) -> list:
        """
        Detects bottle caps at arbitrary continuous (X, Y) coordinates on the 300x300 mm
        board, splitting touching same-color clusters, compensating radial cap-height
        parallax, masking the gantry bridge band during bin-side scans, and tagging
        safe mechanical reachability (`in_safe_bounds`).
        """
        hsv = cv2.cvtColor(rectified_bgr, cv2.COLOR_BGR2HSV)
        candidates = []

        nominal_area = math.pi * (self.expected_cap_radius_px ** 2)
        min_cap_area = max(350.0, 0.32 * nominal_area)
        max_single_area = max(2400.0, 1.65 * nominal_area)

        for color_id, ranges in HSV_RANGES.items():
            mask = np.zeros((self.height, self.width), dtype=np.uint8)
            for lower, upper in ranges:
                mask |= cv2.inRange(hsv, np.array(lower, dtype=np.uint8), np.array(upper, dtype=np.uint8))

            mask_opened = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel_open)
            mask_closed = cv2.morphologyEx(mask_opened, cv2.MORPH_CLOSE, self.kernel_close)
            contours, _ = cv2.findContours(mask_closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < min_cap_area:
                    continue
                perim = cv2.arcLength(cnt, True)
                circularity = (4.0 * math.pi * area) / (perim * perim + 1e-5)

                extracted = []
                if area <= max_single_area and circularity >= 0.72:
                    M = cv2.moments(cnt)
                    if M["m00"] > 0:
                        extracted.append((M["m10"] / M["m00"], M["m01"] / M["m00"], area))
                else:
                    # Merged same-color cluster or distorted silhouette -> distance-transform split
                    extracted.extend(self._split_touching_cap_contour(cnt, mask_opened))

                for u, v, est_area in extracted:
                    pt = np.array([[[u, v]]], dtype=np.float32)
                    board_pt = cv2.perspectiveTransform(pt, self.H)[0][0]
                    x_mm, y_mm = self.apply_parallax_correction(float(board_pt[0]), float(board_pt[1]))

                    if not (0.0 <= x_mm <= BOARD_SIZE_MM and 0.0 <= y_mm <= BOARD_SIZE_MM):
                        continue

                    # Ignore detections inside horizontal gantry bridge occlusion strip at bin
                    if (
                        occluded_y_mm is not None
                        and self.bridge_occlusion_half_mm > 0.0
                        and abs(y_mm - occluded_y_mm) <= self.bridge_occlusion_half_mm
                    ):
                        continue

                    in_safe = (
                        SAFE_PICK_MIN_X_MM <= x_mm <= SAFE_PICK_MAX_X_MM
                        and SAFE_PICK_MIN_Y_MM <= y_mm <= SAFE_PICK_MAX_Y_MM
                    )
                    _, _, bin_id = BIN_COORDS[color_id]
                    candidates.append({
                        "capId": 0,
                        "color": color_id,
                        "pixelX": int(round(u)),
                        "pixelY": int(round(v)),
                        "boardX_mm": x_mm,
                        "boardY_mm": y_mm,
                        "targetBinId": bin_id,
                        "in_safe_bounds": in_safe,
                        "_area": est_area,
                    })
        return self.deduplicate_spatial_nms(candidates)

    def count_jaw_collisions(self, target_cap: dict, all_caps: list) -> tuple:
        """
        Evaluates how many sides (0, 1, or 2) of the descending open parallel gripper
        jaws collide with neighboring caps along `self.jaw_axis`, using worst-case
        Ø32 mm cap radius (CAP_RADIUS_MAX_MM + JAW_CLEARANCE_PAD_MM = 17.5 mm).
        Returns (blocked_sides, min_neighbor_dist_mm).
        """
        tx, ty = target_cap["boardX_mm"], target_cap["boardY_mm"]
        r_check = CAP_RADIUS_MAX_MM + JAW_CLEARANCE_PAD_MM
        neg_blocked = False
        pos_blocked = False
        min_dist = 1e9

        for other in all_caps:
            if other is target_cap:
                continue
            ox, oy = other["boardX_mm"], other["boardY_mm"]
            d = math.hypot(ox - tx, oy - ty)
            if d < 1e-3:
                continue
            if d < min_dist:
                min_dist = d

            if self.jaw_axis == "X":
                if not neg_blocked and _circle_intersects_rect(
                    ox, oy, r_check,
                    tx - JAW_OUTER_HALF_MM, ty - JAW_WIDTH_HALF_MM,
                    tx - JAW_INNER_HALF_MM, ty + JAW_WIDTH_HALF_MM,
                ):
                    neg_blocked = True
                if not pos_blocked and _circle_intersects_rect(
                    ox, oy, r_check,
                    tx + JAW_INNER_HALF_MM, ty - JAW_WIDTH_HALF_MM,
                    tx + JAW_OUTER_HALF_MM, ty + JAW_WIDTH_HALF_MM,
                ):
                    pos_blocked = True
            else:
                if not neg_blocked and _circle_intersects_rect(
                    ox, oy, r_check,
                    tx - JAW_WIDTH_HALF_MM, ty - JAW_OUTER_HALF_MM,
                    tx + JAW_WIDTH_HALF_MM, ty - JAW_INNER_HALF_MM,
                ):
                    neg_blocked = True
                if not pos_blocked and _circle_intersects_rect(
                    ox, oy, r_check,
                    tx - JAW_WIDTH_HALF_MM, ty + JAW_INNER_HALF_MM,
                    tx + JAW_WIDTH_HALF_MM, ty + JAW_OUTER_HALF_MM,
                ):
                    pos_blocked = True

        return (int(neg_blocked) + int(pos_blocked), min_dist)

    def build_occluded_obstacle_ghosts(
        self,
        prev_caps: list,
        occluded_y_mm: float,
        exclude_target: dict = None,
    ) -> list:
        """
        Persists previously observed caps currently hidden beneath the Y-bridge
        occlusion strip as non-pickable obstacle ghosts so caps adjacent to the
        band boundary are never blindly picked into hidden neighbors (H5).
        """
        if (
            occluded_y_mm is None
            or self.bridge_occlusion_half_mm <= 0.0
            or not prev_caps
        ):
            return []
        ghosts = []
        for c in prev_caps:
            if abs(c["boardY_mm"] - occluded_y_mm) > self.bridge_occlusion_half_mm:
                continue
            if (
                exclude_target is not None
                and c["color"] == exclude_target["color"]
                and math.hypot(
                    c["boardX_mm"] - exclude_target["boardX_mm"],
                    c["boardY_mm"] - exclude_target["boardY_mm"],
                ) <= MISSED_PICK_RADIUS_MM
            ):
                continue
            g = dict(c)
            g["in_safe_bounds"] = False
            g["occluded_obstacle"] = True
            ghosts.append(g)
        return ghosts

    def clear_quarantine(self):
        """Resets persistent session retry & quarantine records (on COMPLETE or operator RE-ARM)."""
        self._session_retry_records.clear()
        self._session_quarantined_zones.clear()

    def select_next_cap(
        self,
        detected_caps: list,
        cur_xy: tuple = (0.0, 0.0),
        retry_records: list = None,
        quarantined_zones: list = None,
        obstacle_caps: list = None,
    ):
        """
        Clearance-first / outermost-first pick selector:
          1. Excludes caps outside safe mechanical reach (`in_safe_bounds == False`),
             occluded obstacle ghosts, and quarantined unpickable spots, while STILL
             checking all visible + occluded caps as physical obstacles.
          2. Priority order: (retry_penalty, blocked_sides, travel_dist, -min_neighbor_dist).
             Picks completely clear caps first, peels clusters from outside in, and
             minimizes Cartesian travel from the current bin.
        """
        retry_records = retry_records or []
        quarantined_zones = quarantined_zones or []
        all_obstacles = obstacle_caps if obstacle_caps is not None else detected_caps
        cur_x, cur_y = float(cur_xy[0]), float(cur_xy[1])

        scored = []
        for cap in detected_caps:
            if cap.get("occluded_obstacle", False) or not cap.get("in_safe_bounds", True):
                continue
            cx, cy, col = cap["boardX_mm"], cap["boardY_mm"], cap["color"]
            if any(
                q["color"] == col and math.hypot(cx - q["x"], cy - q["y"]) <= MISSED_PICK_RADIUS_MM
                for q in quarantined_zones
            ):
                continue

            retry_penalty = 1 if any(
                r["color"] == col and r["count"] > 0
                and math.hypot(cx - r["x"], cy - r["y"]) <= MISSED_PICK_RADIUS_MM
                for r in retry_records
            ) else 0

            blocked_sides, min_neighbor = self.count_jaw_collisions(cap, all_obstacles)
            travel = math.hypot(cx - cur_x, cy - cur_y)
            scored.append(((retry_penalty, blocked_sides, travel, -min_neighbor), blocked_sides, cap))

        if not scored:
            return None

        scored.sort(key=lambda item: item[0])
        _, blocked_sides, best = scored[0]
        chosen = dict(best)
        chosen["blocked_sides"] = blocked_sides
        return chosen

    def _update_retry_state(
        self,
        last_target: dict,
        detected_caps: list,
        retry_records: list,
        quarantined_zones: list,
        occluded_y_mm: float = None,
    ) -> bool:
        """
        Checks whether `last_target` is still sitting at its previous location on an
        unoccluded region of the fresh scan. Quarantines spots after MAX_PICK_RETRIES.
        Returns True if `last_target` was visibly evaluated (not occluded), False otherwise.
        """
        if last_target is None:
            return False
        tx, ty, col = last_target["boardX_mm"], last_target["boardY_mm"], last_target["color"]

        # Do not judge pick outcome while last_target sits inside the masked bridge strip
        if (
            occluded_y_mm is not None
            and self.bridge_occlusion_half_mm > 0.0
            and abs(ty - occluded_y_mm) <= self.bridge_occlusion_half_mm
        ):
            return False

        already_quarantined = any(
            q["color"] == col and math.hypot(q["x"] - tx, q["y"] - ty) <= MISSED_PICK_RADIUS_MM
            for q in quarantined_zones
        )
        if already_quarantined:
            return True

        still_present = any(
            c["color"] == col and math.hypot(c["boardX_mm"] - tx, c["boardY_mm"] - ty) <= MISSED_PICK_RADIUS_MM
            for c in detected_caps
        )
        self._last_pick_missed = bool(still_present)

        rec = next(
            (r for r in retry_records
             if r["color"] == col and math.hypot(r["x"] - tx, r["y"] - ty) <= MISSED_PICK_RADIUS_MM),
            None,
        )

        if still_present:
            if rec is None:
                rec = {"x": tx, "y": ty, "color": col, "count": 1}
                retry_records.append(rec)
            else:
                rec["x"], rec["y"] = tx, ty
                rec["count"] += 1
            if rec["count"] >= MAX_PICK_RETRIES:
                quarantined_zones.append({"x": tx, "y": ty, "color": col, "attempts": rec["count"]})
                print(
                    f"[WARN] Cap (color={col}) at ({tx:.1f}, {ty:.1f}) mm still present after "
                    f"{rec['count']} attempts; quarantining spot for this session.",
                    file=sys.stderr,
                )
        elif rec is not None:
            retry_records.remove(rec)
        return True

    def optimize_path(self, caps: list) -> list:
        """Legacy greedy path optimizer (retained for offline tools & unit tests)."""
        ordered, remaining = [], [dict(c) for c in caps]
        cur_x, cur_y = 0.0, 0.0
        seq_id = 1
        while remaining:
            remaining.sort(key=lambda c: math.hypot(c["boardX_mm"] - cur_x, c["boardY_mm"] - cur_y))
            nxt = remaining.pop(0)
            nxt["capId"] = seq_id
            seq_id += 1
            ordered.append(nxt)
            cur_x, cur_y, _ = BIN_COORDS[nxt["color"]]
        return ordered

    def pack_single_target_packet(self, cap: dict) -> bytes:
        """
        Packs an 18-byte CRC16-verified closed-loop single-target packet:
          [0x5B][CapTarget: <BBHHffB (15B)][CRC16: <H (2B)]
        """
        payload = struct.pack(
            "<BBHHffB",
            int(cap.get("capId", 1)) & 0xFF,
            int(cap["color"]) & 0xFF,
            int(cap["pixelX"]) & 0xFFFF,
            int(cap["pixelY"]) & 0xFFFF,
            float(cap["boardX_mm"]),
            float(cap["boardY_mm"]),
            int(cap["targetBinId"]) & 0xFF,
        )
        crc = crc16_ccitt(payload)
        return bytes([PROTOCOL_SINGLE_MAGIC]) + payload + struct.pack("<H", crc)

    def pack_batch_packet(self, ordered_caps: list) -> bytes:
        if not (1 <= len(ordered_caps) <= MAX_BATCH_CAPS):
            raise ValueError(f"Batch size must be in 1..{MAX_BATCH_CAPS}, got {len(ordered_caps)}")
        payload = bytearray()
        for c in ordered_caps:
            # Matches struct CapTarget: <BBHHffB (15 bytes packed)
            payload += struct.pack(
                "<BBHHffB",
                c["capId"], c["color"], c["pixelX"], c["pixelY"],
                c["boardX_mm"], c["boardY_mm"], c["targetBinId"],
            )
        crc = crc16_ccitt(bytes(payload))
        # Matches struct BatchHeader: <BHBH (6 bytes packed)
        header = struct.pack("<BHBH", PROTOCOL_MAGIC_BYTE, self.batch_id, len(ordered_caps), crc)
        self.batch_id = ((self.batch_id + 1) & 0xFFFF) or 1
        return header + bytes(payload)

    def _emit_hud(self, event: str, payload: dict = None):
        if self.state_callback is not None:
            try:
                self.state_callback(event, payload or {})
            except Exception:
                pass

    def _close_serial(self):
        with self._uart_lock:
            self._rx_buf.clear()
            if self.uart is not None:
                try:
                    if hasattr(self.uart, "close"):
                        self.uart.close()
                except Exception:
                    pass
                self.uart = None

    def _uart_write(self, data: bytes):
        with self._uart_lock:
            if self.uart is None:
                raise OSError("Serial port closed")
            self.uart.write(data)
            self.uart.flush()

    def _send_ctrl_cmd(self, opcode: int, reset_rx: bool = False):
        """Sends a 5-byte CRC16-CCITT Host->Mega control frame (0x5C)."""
        with self._uart_lock:
            if self.uart is None:
                raise OSError("Serial port closed")
            if reset_rx:
                self._rx_buf.clear()
                self.uart.reset_input_buffer()
            self._tx_seq = (self._tx_seq + 1) & 0xFF
            frame = pack_ctrl_frame(opcode, self._tx_seq, PROTOCOL_CTRL_H2M_MAGIC)
            self.uart.write(frame)
            self.uart.flush()

    def _pop_one_rx_reply_locked(self):
        """Extracts at most one CRC16-verified 5B Mega->Host (0x5D) reply from self._rx_buf."""
        while self._rx_buf:
            if self._rx_buf[0] != PROTOCOL_CTRL_M2H_MAGIC:
                del self._rx_buf[0]
                continue
            if len(self._rx_buf) < 5:
                return None
            parsed = unpack_ctrl_frame(bytes(self._rx_buf[:5]), PROTOCOL_CTRL_M2H_MAGIC)
            if parsed is None:
                # Corrupted frame / bit flip -> shift 1 byte to resync
                del self._rx_buf[0]
                continue
            del self._rx_buf[:5]
            return parsed[0]
        return None

    def _drain_ctrl_replies(self) -> list:
        """Non-blocking read & CRC16 validation of all pending 5B Mega->Host (0x5D) replies."""
        with self._uart_lock:
            if self.uart is None:
                return []
            avail = self.uart.in_waiting
            if avail > 0:
                chunk = self.uart.read(avail)
                if chunk:
                    self._rx_buf.extend(chunk)
            replies = []
            while True:
                op = self._pop_one_rx_reply_locked()
                if op is None:
                    break
                replies.append(op)
            return replies

    def _read_one_ctrl_reply(self, max_reads: int = 8):
        """Reads at most one CRC16-verified 5B Mega->Host (0x5D) reply without consuming later frames."""
        with self._uart_lock:
            if self.uart is None:
                raise OSError("Serial port closed")
            op = self._pop_one_rx_reply_locked()
            if op is not None:
                return op
            for _ in range(max_reads):
                need = max(1, 5 - len(self._rx_buf))
                chunk = self.uart.read(need)
                if not chunk:
                    return None
                self._rx_buf.extend(chunk)
                op = self._pop_one_rx_reply_locked()
                if op is not None:
                    return op
            return None

    def reconnect_serial(self) -> bool:
        """
        (Re-)opens the direct Arduino Mega USB-B serial connection
        (Micro-USB OTG -> USB-A-to-USB-B) at 115,200 baud with DTR/RTS suppressed.
        Note: Linux cdc_acm may still assert DTR on initial open(); Mega's STATE_UNHOMED
        safe boot guarantees zero motor actuation on reset until explicit framed RE-ARM.
        """
        if not HAS_PYSERIAL:
            return False
        self._close_serial()
        self.resolved_serial_port = resolve_serial_port(self.serial_port_spec)
        try:
            new_uart = open_serial_no_dtr(self.resolved_serial_port, baudrate=115200, timeout=0.5)
            with self._uart_lock:
                self.uart = new_uart
                self._rx_buf.clear()
            self._emit_hud("SERIAL_OPEN", {"serial_port": self.resolved_serial_port, "link_status": "WAIT_MEGA"})
            return True
        except SERIAL_EXCEPTIONS as exc:
            print(f"[UART] Failed to open '{self.resolved_serial_port}': {exc}", file=sys.stderr)
            self._close_serial()
            self._emit_hud("LINK_LOST", {"serial_port": self.resolved_serial_port, "reason": "MEGA USB OFFLINE"})
            return False

    def send_rearm_home(self) -> bool:
        """Sends explicit CRC16-framed CMD_REARM_HOME (0x5C/0xB4) triggered by operator confirmation."""
        try:
            self._send_ctrl_cmd(CMD_REARM_HOME, reset_rx=True)
            self.clear_quarantine()
            self._emit_hud("REARMING", {})
            return True
        except SERIAL_EXCEPTIONS:
            self._close_serial()
            self._emit_hud("LINK_LOST", {"reason": "MEGA USB DISCONNECT"})
            return False

    def write_paced_uart(self, packet: bytes, chunk_size: int = 32, sleep_fn=time.sleep):
        # Pace in 32-byte chunks with 2 ms pause so Mega's 64-byte RX ring buffer never overflows
        for offset in range(0, len(packet), chunk_size):
            self._uart_write(packet[offset:offset + chunk_size])
            if offset + chunk_size < len(packet):
                sleep_fn(0.002)

    def wait_for_mega_ready(
        self,
        timeout_s: float = None,
        poll_interval_s: float = READY_POLL_INTERVAL_S,
        clock=time.monotonic,
        sleep_fn=time.sleep,
    ) -> bool:
        """
        Explicit CRC16-framed READY/UNHOMED/UNCONFIGURED/BUSY/FAULT startup handshake.
        Never transmits motion data until Mega reports framed CMD_STATUS_READY (0xB1).
        """
        if self.uart is None:
            return False

        start_t = clock()
        last_poll_t = -1e9
        try:
            while timeout_s is None or (clock() - start_t < timeout_s):
                now = clock()
                if now - last_poll_t >= poll_interval_s:
                    self._send_ctrl_cmd(CMD_QUERY_STATUS, reset_rx=True)
                    last_poll_t = now

                for resp in self._drain_ctrl_replies():
                    self.last_mega_status = resp
                    if resp == CMD_STATUS_READY:
                        self._emit_hud("READY", {"serial_port": self.resolved_serial_port})
                        return True
                    if resp == CMD_STATUS_UNHOMED:
                        print(
                            "[SAFE BOOT] Mega is in STATE_UNHOMED (actuators disabled). "
                            "Verify 12V SMPS ON & clear workspace, then confirm RE-ARM & HOME.",
                            file=sys.stderr,
                        )
                        self._emit_hud(
                            "UNHOMED",
                            {"serial_port": self.resolved_serial_port, "reason": "12V ON -> 2x TAP RE-ARM"},
                        )
                        return False
                    if resp == CMD_STATUS_UNCONFIGURED:
                        print(
                            "[CONFIG FAULT] Mega compiled with MEGA_CALIBRATION_VERIFIED=0. "
                            "Complete Stages 2-3 calibration and re-flash Mega before enabling motion.",
                            file=sys.stderr,
                        )
                        self._emit_hud("FAULT", {"reason": "MEGA CAL_VERIFIED=0"})
                        return False
                    if resp in (CMD_STATUS_FAULT, CMD_HARD_FAULT, CMD_RECOVERY_HALT):
                        print(
                            f"[FAULT] Mega reported status 0x{resp:02X}; "
                            "motion inhibited until operator clears fault & re-arms.",
                            file=sys.stderr,
                        )
                        self._emit_hud("FAULT", {"reason": f"MEGA FAULT 0x{resp:02X}"})
                        return False
                    # CMD_STATUS_BUSY: keep polling until Mega finishes homing

                sleep_fn(0.015)
        except SERIAL_EXCEPTIONS as exc:
            print(f"[UART] Serial link error during READY poll: {exc}", file=sys.stderr)
            self._close_serial()
            self._emit_hud("LINK_LOST", {"reason": "MEGA USB DISCONNECT"})
            return False
        return False

    def _send_single_target_with_ack(self, cap: dict, sleep_fn=time.sleep) -> str:
        packet = self.pack_single_target_packet(cap)
        try:
            for _ in range(3):
                with self._uart_lock:
                    if self.uart is None:
                        raise OSError("Serial port closed")
                    self._rx_buf.clear()
                    self.uart.reset_input_buffer()
                    self.uart.write(packet)
                    self.uart.flush()
                code = self._read_one_ctrl_reply()
                if code is not None:
                    if code == CMD_BATCH_ACK:
                        return "ACK"
                    if code in (
                        CMD_HARD_FAULT, CMD_RECOVERY_HALT, CMD_STATUS_FAULT,
                        CMD_STATUS_UNHOMED, CMD_STATUS_UNCONFIGURED,
                    ):
                        return "FAULT"
                sleep_fn(0.05)
        except SERIAL_EXCEPTIONS as exc:
            print(f"[UART] Mega USB disconnect during target send: {exc}", file=sys.stderr)
            self._close_serial()
            return "LINK_LOST"
        return "NACK"

    def _await_opcode_with_heartbeat(
        self,
        target_opcode: int,
        timeout_s: float = MAX_SINGLE_CAP_S,
        clock=time.monotonic,
        sleep_fn=time.sleep,
        hb_sup=None,
        max_vision_stall_s: float = MAX_VISION_STAGE_STALL_S,
        heartbeat_interval_s: float = HEARTBEAT_INTERVAL_S,
        poll_interval_s: float = RX_POLL_INTERVAL_S,
    ) -> str:
        start_t = clock()
        last_hb_t = -1e9
        poll_step = min(max(0.002, float(poll_interval_s)), max(0.01, float(heartbeat_interval_s)))
        try:
            while True:
                now = clock()
                if hb_sup is not None:
                    # Incremental liveness refresh (<= 1.5 s) rather than a 25 s blind ticket (M3)
                    hb_sup.refresh_liveness(min(float(max_vision_stall_s), 1.5))
                    if hb_sup.link_lost:
                        return "LINK_LOST"
                    if hb_sup.vision_stalled:
                        return "VISION_STALL"
                elif now - last_hb_t >= heartbeat_interval_s:
                    self._send_ctrl_cmd(CMD_HEARTBEAT_PING)
                    last_hb_t = now

                for resp in self._drain_ctrl_replies():
                    if resp == target_opcode:
                        return "OK"
                    if resp in (
                        CMD_RECOVERY_HALT, CMD_HARD_FAULT, CMD_STATUS_FAULT,
                        CMD_STATUS_UNHOMED, CMD_STATUS_UNCONFIGURED,
                    ):
                        return "FAULT"

                if clock() - start_t > timeout_s:
                    return "TIMEOUT"

                sleep_fn(poll_step)
        except SERIAL_EXCEPTIONS as exc:
            print(f"[UART] Mega USB disconnect awaiting 0x{target_opcode:02X}: {exc}", file=sys.stderr)
            self._close_serial()
            return "LINK_LOST"

    def run_closed_loop_sort_session(
        self,
        capture_fn=None,
        clock=time.monotonic,
        sleep_fn=time.sleep,
        max_cycles: int = MAX_SESSION_CYCLES,
        enable_bg_heartbeat: bool = None,
        max_vision_stall_s: float = MAX_VISION_STAGE_STALL_S,
        heartbeat_interval_s: float = HEARTBEAT_INTERVAL_S,
        rx_poll_interval_s: float = RX_POLL_INTERVAL_S,
    ) -> dict:
        """
        Executes a full closed-loop sorting session:
          1. Captures Scan #0 at unobstructed (0, 0).
          2. Sends one clearance-ranked CapTarget at a time via PROTOCOL_SINGLE_MAGIC (0x5B).
          3. On Mega framed CMD_SCAN_WINDOW_OPEN (0xA5) at the color bin, captures & analyzes
             the fresh board IN PARALLEL with the bin drop while a guarded background
             heartbeat thread maintains Mega's 1.2 s UART watchdog (stopping automatically
             if vision stalls beyond max_vision_stall_s). Previously observed caps inside the
             tool-offset-shifted bridge strip are retained as non-pickable obstacle ghosts.
          4. On framed CMD_AWAIT_NEXT (0xA6), immediately dispatches the next cap from the bin,
             or executes framed CMD_PARK_FOR_SCAN (0xB5) for an unobstructed clear-FOV check
             before terminating cleanly with framed CMD_FINISH_SESSION (0xB6).
        """
        if self.uart is None:
            return {
                "status": "NACK", "picked": 0, "scans": 0, "quarantined": [],
                "out_of_bounds_seen": 0, "max_vision_ms": 0.0,
            }

        cap_source = capture_fn or self.capture_rectified_frame
        # Persist retry & quarantine memory across PAUSED -> RESUME (cleared on COMPLETE or RE-ARM)
        retry_records = self._session_retry_records
        quarantined_zones = self._session_quarantined_zones
        scans = 0
        picked = 0
        out_of_bounds_seen = 0
        max_vision_ms = 0.0
        total_bg_heartbeats = 0
        poll_step = min(max(0.002, float(rx_poll_interval_s)), max(0.01, float(heartbeat_interval_s)))

        use_bg_hb = (
            (clock is time.monotonic and sleep_fn is time.sleep)
            if enable_bg_heartbeat is None
            else bool(enable_bg_heartbeat)
        )
        hb_sup = None

        def _stop_hb():
            nonlocal hb_sup, total_bg_heartbeats
            if hb_sup is not None:
                hb_sup.stop()
                total_bg_heartbeats += hb_sup.pings_sent
                hb_sup = None

        def _detect_with_hud_yield(frame_img, occluded_y_mm):
            if self.hud_suspend_callback is not None:
                try:
                    self.hud_suspend_callback(True)
                except Exception:
                    pass
            try:
                return self.detect_caps(frame_img, occluded_y_mm=occluded_y_mm)
            finally:
                if self.hud_suspend_callback is not None:
                    try:
                        self.hud_suspend_callback(False)
                    except Exception:
                        pass

        def _capture_and_detect_timed(occluded_y_mm):
            nonlocal scans, out_of_bounds_seen, max_vision_ms
            if hb_sup is not None:
                hb_sup.refresh_liveness(max_vision_stall_s)
            t0 = clock()
            frame_img = cap_source()
            t1 = clock()
            scans += 1
            if hb_sup is not None:
                hb_sup.refresh_liveness(max_vision_stall_s)
            else:
                self._send_ctrl_cmd(CMD_HEARTBEAT_PING)
            detected_caps = _detect_with_hud_yield(frame_img, occluded_y_mm=occluded_y_mm)
            t2 = clock()
            cap_ms = max(0.0, (t1 - t0) * 1000.0)
            det_ms = max(0.0, (t2 - t1) * 1000.0)
            total_ms = cap_ms + det_ms
            if total_ms > max_vision_ms:
                max_vision_ms = total_ms
            if total_ms > BIN_DROP_BUDGET_MS:
                print(
                    f"[VISION TIMING] Frame #{scans} took {total_ms:.1f} ms "
                    f"(capture={cap_ms:.1f} ms, detect={det_ms:.1f} ms > {BIN_DROP_BUDGET_MS:.0f} ms bin budget)",
                    file=sys.stderr,
                )
            out_of_bounds_seen += sum(1 for c in detected_caps if not c.get("in_safe_bounds", True))
            if hb_sup is not None:
                hb_sup.refresh_liveness(max_vision_stall_s)
            return frame_img, detected_caps

        def _make_result(status_str: str) -> dict:
            active_pings = hb_sup.pings_sent if hb_sup is not None else 0
            return {
                "status": status_str,
                "picked": picked,
                "scans": scans,
                "quarantined": [dict(q) for q in quarantined_zones],
                "out_of_bounds_seen": out_of_bounds_seen,
                "max_vision_ms": round(max_vision_ms, 2),
                "bg_heartbeats_sent": total_bg_heartbeats + active_pings,
            }

        # Scan #0: Unobstructed full-board scan while parked at (0, 0) (Mega is IDLE)
        self._emit_hud("SCAN_INITIAL", {"scans": scans})
        t0 = clock()
        frame = cap_source()
        t1 = clock()
        scans += 1
        caps = _detect_with_hud_yield(frame, occluded_y_mm=None)
        t2 = clock()
        cap0_ms = max(0.0, (t1 - t0) * 1000.0)
        det0_ms = max(0.0, (t2 - t1) * 1000.0)
        total0_ms = cap0_ms + det0_ms
        max_vision_ms = max(max_vision_ms, total0_ms)
        if total0_ms > BIN_DROP_BUDGET_MS:
            print(
                f"[VISION TIMING] Scan #0 took {total0_ms:.1f} ms "
                f"(capture={cap0_ms:.1f} ms, detect={det0_ms:.1f} ms)",
                file=sys.stderr,
            )
        out_of_bounds_seen += sum(1 for c in caps if not c.get("in_safe_bounds", True))
        known_board_caps = list(caps)
        self._emit_hud(
            "SCAN_INITIAL",
            {"caps": caps, "scans": scans, "quarantined": quarantined_zones, "cam_frame": frame},
        )
        next_cap = self.select_next_cap(
            caps, (0.0, 0.0), retry_records, quarantined_zones, obstacle_caps=known_board_caps
        )

        if next_cap is None:
            self._emit_hud("SESSION_COMPLETE", {"caps": caps, "picked": 0, "scans": scans})
            res = _make_result("COMPLETE")
            self.clear_quarantine()
            return res

        try:
            for _ in range(max_cycles):
                _stop_hb()

                ack_status = self._send_single_target_with_ack(next_cap, sleep_fn=sleep_fn)
                if ack_status != "ACK":
                    self._emit_hud(
                        "LINK_LOST" if ack_status == "LINK_LOST" else "FAULT",
                        {"reason": f"DISPATCH {ack_status}"},
                    )
                    return _make_result(ack_status)

                if use_bg_hb:
                    hb_sup = _GuardedHeartbeatSupervisor(
                        self,
                        interval_s=heartbeat_interval_s,
                        max_stall_s=max_vision_stall_s,
                        clock=clock,
                    )
                    hb_sup.start()

                last_target = next_cap
                bin_x, bin_y, _ = BIN_COORDS[last_target["color"]]
                # Convert Mega machine-frame bin pose to board frame using calibrated TOOL_OFFSET (H5)
                occluded_board_y = bin_y - self.tool_offset_y_mm
                bin_board_xy = (bin_x - self.tool_offset_x_mm, occluded_board_y)
                self._emit_hud("TARGET_DISPATCHED", {"target": last_target, "scans": scans, "picked": picked})
                cycle_start = clock()
                last_hb_t = -1e9
                scanned_at_bin = False
                retry_evaluated = False
                self._last_pick_missed = False
                await_received = False
                candidate_next = None

                while not await_received:
                    now = clock()
                    if hb_sup is not None:
                        hb_sup.refresh_liveness(max_vision_stall_s)
                        if hb_sup.link_lost:
                            self._emit_hud("LINK_LOST", {"reason": "MEGA USB DISCONNECT"})
                            return _make_result("LINK_LOST")
                        if hb_sup.vision_stalled:
                            self._emit_hud("FAULT", {"reason": "VISION STALL WATCHDOG"})
                            return _make_result("VISION_STALL")
                    elif now - last_hb_t >= heartbeat_interval_s:
                        self._send_ctrl_cmd(CMD_HEARTBEAT_PING)
                        last_hb_t = now

                    for resp in self._drain_ctrl_replies():
                        if resp == CMD_SCAN_WINDOW_OPEN and not scanned_at_bin:
                            # Pipelined capture while Mega lowers/drops/retracts at color bin
                            self._emit_hud(
                                "SCAN_WINDOW_OPEN",
                                {"bin_y": bin_y, "occluded_y_mm": occluded_board_y},
                            )
                            fresh, fresh_caps = _capture_and_detect_timed(occluded_y_mm=occluded_board_y)
                            scanned_at_bin = True
                            if hb_sup is not None and hb_sup.vision_stalled:
                                self._emit_hud("FAULT", {"reason": "VISION STALL WATCHDOG"})
                                return _make_result("VISION_STALL")
                            if hb_sup is not None and hb_sup.link_lost:
                                self._emit_hud("LINK_LOST", {"reason": "MEGA USB DISCONNECT"})
                                return _make_result("LINK_LOST")
                            retry_evaluated = self._update_retry_state(
                                last_target, fresh_caps, retry_records, quarantined_zones,
                                occluded_y_mm=occluded_board_y,
                            )
                            occluded_ghosts = self.build_occluded_obstacle_ghosts(
                                known_board_caps, occluded_board_y, exclude_target=last_target
                            )
                            known_board_caps = list(fresh_caps) + occluded_ghosts
                            self._emit_hud(
                                "SCAN_WINDOW_OPEN",
                                {
                                    "bin_y": bin_y,
                                    "occluded_y_mm": occluded_board_y,
                                    "caps": fresh_caps,
                                    "scans": scans,
                                    "quarantined": quarantined_zones,
                                    "cam_frame": fresh,
                                },
                            )
                            candidate_next = self.select_next_cap(
                                fresh_caps, bin_board_xy, retry_records, quarantined_zones,
                                obstacle_caps=known_board_caps,
                            )
                            # If the best visible cap is double-pinched while outer caps hide under bridge,
                            # trigger clear-FOV verification park to peel from outside-in cleanly.
                            if (
                                candidate_next is not None
                                and candidate_next.get("blocked_sides", 0) >= 2
                                and occluded_ghosts
                            ):
                                candidate_next = None
                        elif resp == CMD_CAP_PROGRESS:
                            cycle_start = clock()
                        elif resp == CMD_AWAIT_NEXT:
                            await_received = True
                            break
                        elif resp in (
                            CMD_RECOVERY_HALT, CMD_HARD_FAULT, CMD_STATUS_FAULT,
                            CMD_STATUS_UNHOMED, CMD_STATUS_UNCONFIGURED,
                        ):
                            self._emit_hud("FAULT", {"reason": f"MEGA FAULT 0x{resp:02X}"})
                            return _make_result("FAULT")

                    if await_received:
                        break

                    if clock() - cycle_start > MAX_SINGLE_CAP_S:
                        print("[TIMEOUT] Mega stopped responding during closed-loop cap cycle.", file=sys.stderr)
                        self._emit_hud("TIMEOUT", {"reason": "CYCLE TIMEOUT"})
                        return _make_result("TIMEOUT")

                    sleep_fn(poll_step)

                # Fallback capture if Mega signaled AWAIT_NEXT without prior SCAN_WINDOW_OPEN
                if not scanned_at_bin:
                    fresh, fresh_caps = _capture_and_detect_timed(occluded_y_mm=occluded_board_y)
                    if hb_sup is not None and hb_sup.vision_stalled:
                        self._emit_hud("FAULT", {"reason": "VISION STALL WATCHDOG"})
                        return _make_result("VISION_STALL")
                    if hb_sup is not None and hb_sup.link_lost:
                        self._emit_hud("LINK_LOST", {"reason": "MEGA USB DISCONNECT"})
                        return _make_result("LINK_LOST")
                    retry_evaluated = self._update_retry_state(
                        last_target, fresh_caps, retry_records, quarantined_zones,
                        occluded_y_mm=occluded_board_y,
                    )
                    occluded_ghosts = self.build_occluded_obstacle_ghosts(
                        known_board_caps, occluded_board_y, exclude_target=last_target
                    )
                    known_board_caps = list(fresh_caps) + occluded_ghosts
                    self._emit_hud(
                        "AWAIT_NEXT",
                        {
                            "at_xy": (bin_x, bin_y),
                            "caps": fresh_caps,
                            "scans": scans,
                            "quarantined": quarantined_zones,
                            "cam_frame": fresh,
                        },
                    )
                    candidate_next = self.select_next_cap(
                        fresh_caps, bin_board_xy, retry_records, quarantined_zones,
                        obstacle_caps=known_board_caps,
                    )
                    if (
                        candidate_next is not None
                        and candidate_next.get("blocked_sides", 0) >= 2
                        and occluded_ghosts
                    ):
                        candidate_next = None

                if not self._last_pick_missed:
                    picked += 1
                    self._emit_hud("CAP_SORTED", {"color": last_target["color"], "picked": picked})
                self._emit_hud("AWAIT_NEXT", {"at_xy": (bin_x, bin_y), "picked": picked})

                # Honor operator LCD PAUSE cleanly between caps by parking at (0,0) into STATE_IDLE
                # Note: quarantine & retry records are intentionally preserved across PAUSE -> RESUME (M4).
                if self.paused:
                    _stop_hb()
                    self._emit_hud("FINISH_SESSION", {})
                    self._send_ctrl_cmd(CMD_FINISH_SESSION)
                    done_res = self._await_opcode_with_heartbeat(
                        CMD_BATCH_COMPLETE, timeout_s=MAX_SINGLE_CAP_S, clock=clock, sleep_fn=sleep_fn,
                        heartbeat_interval_s=heartbeat_interval_s, poll_interval_s=rx_poll_interval_s,
                    )
                    final_status = "PAUSED" if done_res == "OK" else done_res
                    self._emit_hud(
                        "PAUSED" if final_status == "PAUSED" else (
                            "LINK_LOST" if final_status == "LINK_LOST" else "FAULT"
                        ),
                        {"picked": picked, "scans": scans, "reason": final_status},
                    )
                    return _make_result(final_status)

                if candidate_next is not None:
                    next_cap = candidate_next
                    continue

                # 0 clear graspable caps outside bridge band -> clear-FOV verification park at (0,0)
                self._emit_hud("PARK_FOR_SCAN", {})
                self._send_ctrl_cmd(CMD_PARK_FOR_SCAN)
                park_res = self._await_opcode_with_heartbeat(
                    CMD_AWAIT_NEXT, timeout_s=MAX_SINGLE_CAP_S, clock=clock, sleep_fn=sleep_fn,
                    hb_sup=hb_sup, max_vision_stall_s=max_vision_stall_s,
                    heartbeat_interval_s=heartbeat_interval_s, poll_interval_s=rx_poll_interval_s,
                )
                if park_res != "OK":
                    self._emit_hud(
                        "LINK_LOST" if park_res == "LINK_LOST" else "FAULT",
                        {"reason": f"PARK {park_res}"},
                    )
                    return _make_result(park_res)

                self._emit_hud("AWAIT_NEXT", {"at_xy": (0.0, 0.0)})
                verify_frame, verify_caps = _capture_and_detect_timed(occluded_y_mm=None)
                if hb_sup is not None and hb_sup.vision_stalled:
                    self._emit_hud("FAULT", {"reason": "VISION STALL WATCHDOG"})
                    return _make_result("VISION_STALL")
                if hb_sup is not None and hb_sup.link_lost:
                    self._emit_hud("LINK_LOST", {"reason": "MEGA USB DISCONNECT"})
                    return _make_result("LINK_LOST")
                if not retry_evaluated:
                    self._update_retry_state(
                        last_target, verify_caps, retry_records, quarantined_zones, occluded_y_mm=None
                    )
                known_board_caps = list(verify_caps)
                self._emit_hud(
                    "AWAIT_NEXT",
                    {
                        "at_xy": (0.0, 0.0),
                        "caps": verify_caps,
                        "scans": scans,
                        "quarantined": quarantined_zones,
                        "cam_frame": verify_frame,
                    },
                )
                revealed = self.select_next_cap(
                    verify_caps, (0.0, 0.0), retry_records, quarantined_zones,
                    obstacle_caps=known_board_caps,
                )
                if revealed is not None:
                    next_cap = revealed
                    continue

                # Confirmed empty (or only quarantined/out-of-bounds caps remain) -> finish cleanly
                _stop_hb()
                self._emit_hud("FINISH_SESSION", {})
                self._send_ctrl_cmd(CMD_FINISH_SESSION)
                done_res = self._await_opcode_with_heartbeat(
                    CMD_BATCH_COMPLETE, timeout_s=MAX_SINGLE_CAP_S, clock=clock, sleep_fn=sleep_fn,
                    heartbeat_interval_s=heartbeat_interval_s, poll_interval_s=rx_poll_interval_s,
                )
                final_status = "COMPLETE" if done_res == "OK" else done_res
                self._emit_hud(
                    "SESSION_COMPLETE" if final_status == "COMPLETE" else (
                        "LINK_LOST" if final_status == "LINK_LOST" else "FAULT"
                    ),
                    {"caps": verify_caps, "picked": picked, "scans": scans, "reason": final_status},
                )
                res = _make_result(final_status)
                if final_status == "COMPLETE":
                    self.clear_quarantine()
                return res

            # Reached hard cycle limit -> park safely
            _stop_hb()
            self._emit_hud("FINISH_SESSION", {})
            self._send_ctrl_cmd(CMD_FINISH_SESSION)
            self._await_opcode_with_heartbeat(
                CMD_BATCH_COMPLETE, timeout_s=MAX_SINGLE_CAP_S, clock=clock, sleep_fn=sleep_fn,
                heartbeat_interval_s=heartbeat_interval_s, poll_interval_s=rx_poll_interval_s,
            )
            self._emit_hud("SESSION_COMPLETE", {"picked": picked, "scans": scans})
            return _make_result("MAX_CYCLES")
        except SERIAL_EXCEPTIONS as exc:
            print(f"[UART] Mega USB link dropped mid-session: {exc}", file=sys.stderr)
            self._close_serial()
            self._emit_hud("LINK_LOST", {"reason": "MEGA USB DISCONNECT"})
            return _make_result("LINK_LOST")
        finally:
            _stop_hb()

    def transmit_batch_and_supervise(
        self,
        ordered_caps: list,
        clock=time.monotonic,
        sleep_fn=time.sleep,
    ) -> str:
        """
        Legacy open-loop batch transmitter (retained for offline tools & protocol tests).
        Transmits a CRC16-verified batch and maintains framed 250 ms heartbeat pings
        for the entire batch duration.

        Returns one of: "COMPLETE", "NACK", "FAULT", "TIMEOUT", "LINK_LOST".
        """
        if not ordered_caps or self.uart is None:
            return "NACK"
        packet = self.pack_batch_packet(ordered_caps)

        try:
            ack_received = False
            for _ in range(3):
                with self._uart_lock:
                    self._rx_buf.clear()
                    self.uart.reset_input_buffer()
                self.write_paced_uart(packet, sleep_fn=sleep_fn)
                code = self._read_one_ctrl_reply()
                if code is not None:
                    if code == CMD_BATCH_ACK:
                        ack_received = True
                        break
                    if code in (
                        CMD_HARD_FAULT, CMD_RECOVERY_HALT, CMD_STATUS_FAULT,
                        CMD_STATUS_UNHOMED, CMD_STATUS_UNCONFIGURED,
                    ):
                        return "FAULT"
                sleep_fn(0.05)

            if not ack_received:
                return "NACK"

            start_t = clock()
            last_progress_t = start_t
            last_hb_t = -1e9
            max_total_s = len(ordered_caps) * PER_CAP_BUDGET_S + BATCH_OVERHEAD_S

            while True:
                now = clock()
                if now - last_hb_t >= HEARTBEAT_INTERVAL_S:
                    self._send_ctrl_cmd(CMD_HEARTBEAT_PING)
                    last_hb_t = now

                for resp in self._drain_ctrl_replies():
                    if resp == CMD_CAP_PROGRESS:
                        last_progress_t = clock()
                    elif resp == CMD_BATCH_COMPLETE:
                        return "COMPLETE"
                    elif resp in (
                        CMD_RECOVERY_HALT, CMD_HARD_FAULT, CMD_STATUS_FAULT,
                        CMD_STATUS_UNHOMED, CMD_STATUS_UNCONFIGURED,
                    ):
                        return "FAULT"

                now = clock()
                if (now - last_progress_t > MAX_SINGLE_CAP_S) or (now - start_t > max_total_s):
                    print(
                        "[TIMEOUT] Mega stopped reporting progress or exceeded dynamic batch ceiling.",
                        file=sys.stderr,
                    )
                    return "TIMEOUT"
                sleep_fn(RX_POLL_INTERVAL_S)
        except SERIAL_EXCEPTIONS as exc:
            print(f"[UART] Mega USB link dropped during batch supervision: {exc}", file=sys.stderr)
            self._close_serial()
            return "LINK_LOST"


def main():
    parser = argparse.ArgumentParser(description="CapSorter V2 Raspberry Pi Zero 2 W Closed-Loop Vision Controller")
    parser.add_argument("--calib", help="Path to validated camera calibration .npz file")
    parser.add_argument("--camera-type", choices=("picamera2_imx219", "usb_v4l2"))
    parser.add_argument(
        "--serial-port", default=DEFAULT_SERIAL_PORT,
        help="Mega USB-B serial port or 'auto' (prefers /dev/capsorter_mega -> /dev/ttyACM* -> /dev/ttyUSB* -> /dev/serial0)",
    )
    parser.add_argument("--bridge-occlusion-mm", type=float, default=BRIDGE_OCCLUSION_HALF_MM)
    parser.add_argument("--jaw-axis", choices=("X", "Y"), default=GRIPPER_JAW_AXIS)
    parser.add_argument("--camera-height-mm", type=float, default=None, help="Override camera height above board (mm)")
    parser.add_argument("--cap-height-mm", type=float, default=None, help="Override nominal bottle cap height (mm)")
    parser.add_argument("--tool-offset-x", type=float, default=None, help="Override Mega TOOL_OFFSET_X_MM")
    parser.add_argument("--tool-offset-y", type=float, default=None, help="Override Mega TOOL_OFFSET_Y_MM")
    parser.add_argument("--enable-lcd", action="store_true", help="Enable native 480x320 3.5-inch SPI LCD HUD")
    parser.add_argument("--fb-device", default="/dev/fb0", help="Framebuffer device for 3.5-inch SPI LCD (default: /dev/fb0)")
    parser.add_argument("--touch-device", default="auto", help="XPT2046 evdev input path or 'auto'")
    parser.add_argument("--touch-swap-xy", action="store_true", help="Swap XPT2046 X/Y touch axes")
    parser.add_argument("--touch-invert-x", action="store_true", help="Invert XPT2046 X touch axis")
    parser.add_argument("--touch-invert-y", action="store_true", help="Invert XPT2046 Y touch axis")
    args = parser.parse_args()

    hud = None
    if args.enable_lcd:
        from lcd_hud import CapSorterLCDHUD
        hud = CapSorterLCDHUD(
            fb_device=args.fb_device,
            touch_device=args.touch_device,
            touch_swap_xy=args.touch_swap_xy,
            touch_invert_x=args.touch_invert_x,
            touch_invert_y=args.touch_invert_y,
        )

    try:
        controller = PiZeroVisionController(
            calib_file=args.calib,
            serial_port=args.serial_port,
            camera_type=args.camera_type,
            init_hardware=True,
            bridge_occlusion_half_mm=args.bridge_occlusion_mm,
            jaw_axis=args.jaw_axis,
            camera_height_mm=args.camera_height_mm,
            cap_height_mm=args.cap_height_mm,
            tool_offset_x_mm=args.tool_offset_x,
            tool_offset_y_mm=args.tool_offset_y,
            state_callback=hud.update_state if hud is not None else None,
            hud_suspend_callback=hud.suspend_blit if hud is not None else None,
        )
    except CalibrationError as exc:
        print(f"[FAIL-CLOSED CALIBRATION ERROR] {exc}", file=sys.stderr)
        sys.exit(2)

    if hud is not None:
        hud.on_pause_toggle = lambda is_paused: setattr(controller, "paused", bool(is_paused))
        hud.on_rearm = controller.send_rearm_home
        hud.start()

    print(f"[V2] Using Mega serial link: {controller.resolved_serial_port} @ 115200 baud")
    print("[V2] Waiting for Arduino Mega framed CMD_STATUS_READY handshake (confirm RE-ARM & HOME after 12V ON)...")
    try:
        while not controller.wait_for_mega_ready(timeout_s=5.0):
            if controller.uart is None:
                controller.reconnect_serial()
            print("[V2] Mega not READY (unhomed, homing, fault latched, or Mega USB offline); retrying...")
            time.sleep(1.0)
        print("[V2] Mega READY. Starting closed-loop bin-side re-imaging vision loop.")

        while True:
            if controller.paused:
                time.sleep(0.25)
                continue

            if controller.uart is None:
                controller.reconnect_serial()
                time.sleep(1.0)
                continue

            if not controller.wait_for_mega_ready(timeout_s=2.0):
                print("[V2] Mega unavailable, unhomed, or faulted; waiting for operator re-arm & READY...")
                time.sleep(1.0)
                continue

            result = controller.run_closed_loop_sort_session()
            if result["status"] == "LINK_LOST":
                print(
                    "[V2] Mega USB link dropped mid-session; reopening serial port & waiting for operator re-arm...",
                    file=sys.stderr,
                )
                controller.reconnect_serial()
                time.sleep(1.0)
            elif result["status"] == "PAUSED":
                print(
                    f"[V2] Session paused cleanly at (0,0) after {result['picked']} cap(s) "
                    f"(quarantined zones retained: {len(result['quarantined'])}). "
                    "Tap RESUME on LCD to continue."
                )
                time.sleep(0.5)
            elif result["status"] != "COMPLETE":
                print(
                    f"[V2] Session ended with status={result['status']} "
                    f"(picked={result['picked']}, scans={result['scans']}). "
                    "Inhibiting new scans until Mega is READY.",
                    file=sys.stderr,
                )
                time.sleep(1.0)
            elif result["picked"] > 0:
                print(
                    f"[V2] Session COMPLETE: picked={result['picked']}, scans={result['scans']}, "
                    f"quarantined={len(result['quarantined'])}."
                )
            time.sleep(0.5)
    finally:
        if hud is not None:
            hud.stop()


if __name__ == "__main__":
    main()
```

### 6.4 Raspberry Pi Zero 2 W 3.5" SPI Touch LCD Native HUD (`lcd_hud.py`)

- **Repository Path:** `firmware/v2_pizero2w/lcd_hud.py`
- **Target Device / Role:** Raspberry Pi Zero 2 W + 3.5" ILI9486/XPT2046 SPI Touch LCD V3.0 (V2)
- **Length:** 1043 lines
- **Upload / Execution Notes:** Imported by `pi_zero_vision.py --enable-lcd` (5 fps dirty-throttled, `suspend_blit()`, 2-tap `RE-ARM`) or run standalone with `--demo`.

```python
#!/usr/bin/env python3
# =========================================================================
# lcd_hud.py - Lightweight 480x320 Native SPI LCD HUD for Pi Zero 2 W (V2)
# Target:   3.5" RPi LCD V3.0 (ILI9486 SPI + XPT2046 Touch, 480x320 HVGA)
# OS Stack: Raspberry Pi OS Lite 64-bit Bookworm (NO Desktop / NO Chromium)
# Driver:   dtoverlay=piscreen,drm,speed=18000000,rotate=90 -> /dev/fb0 (RGB565)
# Purpose:  Mirrors CapSorter web simulator (live caps, animated gantry &
#           gripper motion, bin counts, fault banners & tactile Re-Arm)
#           in <20 MB RAM without ever blocking the 250 ms Mega heartbeat.
# =========================================================================
import argparse
from dataclasses import dataclass
import glob
import math
import os
import select
import struct
import threading
import time
import cv2
import numpy as np

try:
    import fcntl
except ImportError:
    fcntl = None

FBIOGET_VSCREENINFO = 0x4600
FBIOGET_FSCREENINFO = 0x4602

LCD_WIDTH  = 480
LCD_HEIGHT = 320


@dataclass
class FramebufferInfo:
    width: int = LCD_WIDTH
    height: int = LCD_HEIGHT
    bpp: int = 16
    line_length: int = LCD_WIDTH * 2
    red_offset: int = 11
    red_len: int = 5
    green_offset: int = 5
    green_len: int = 6
    blue_offset: int = 0
    blue_len: int = 5

BOARD_SIZE_MM             = 300.0
SAFE_PICK_MIN_MM          = 18.0
SAFE_PICK_MAX_MM          = 282.0
CAP_RADIUS_MM             = 15.0
JAW_INNER_HALF_MM         = 18.0
JAW_OUTER_HALF_MM         = 26.0
JAW_WIDTH_HALF_MM         = 10.0
BRIDGE_OCCLUSION_HALF_MM  = 35.0

# Kinematic parameters matching firmware/mega_motion/mega_motion.ino
MEGA_MAX_SPEED_MM_S = 70.0
MEGA_ACCEL_MM_S2    = 150.0
PICK_LOWER_S        = 0.35
PICK_GRIP_S         = 0.30
PICK_LIFT_S         = 0.35
BIN_SETTLE_S        = 0.12
BIN_LOWER_S         = 0.25
BIN_RELEASE_S       = 0.25
BIN_RETRACT_S       = 0.30

# Layout geometry (480x320 landscape: left 300x300 board @ 1.0 px/mm + right 168 px sidebar)
BOARD_X0   = 6
BOARD_Y0   = 10
BOARD_PX   = 300
SIDEBAR_X0 = 314
SIDEBAR_W  = LCD_WIDTH - SIDEBAR_X0 - 6  # 160 px

# CapColor enum (matches packet_protocol.h / pi_zero_vision.py)
COLOR_RED, COLOR_YELLOW, COLOR_GREEN, COLOR_BLUE = 1, 2, 3, 4

# BGR color palette (OpenCV native order)
COL_BG        = (20, 13, 10)
COL_PANEL     = (34, 22, 17)
COL_BORDER    = (68, 52, 42)
COL_BOARD_BG  = (30, 21, 15)
COL_GRID      = (54, 42, 33)
COL_SAFE_LINE = (80, 135, 65)
COL_CYAN      = (255, 210, 0)
COL_ORANGE    = (0, 107, 255)
COL_EMERALD   = (129, 185, 16)
COL_AMBER     = (36, 191, 251)
COL_RED_ALERT = (68, 68, 239)
COL_WHITE     = (248, 245, 240)
COL_MUTED     = (158, 145, 132)

CAP_BGR = {
    COLOR_RED:    (58, 58, 239),
    COLOR_YELLOW: (20, 198, 238),
    COLOR_GREEN:  (125, 192, 22),
    COLOR_BLUE:   (246, 130, 59),
}
CAP_LABEL = {
    COLOR_RED:    "R",
    COLOR_YELLOW: "Y",
    COLOR_GREEN:  "G",
    COLOR_BLUE:   "B",
}
BIN_Y_BY_COLOR = {
    COLOR_RED:    55.0,
    COLOR_YELLOW: 130.0,
    COLOR_GREEN:  205.0,
    COLOR_BLUE:   280.0,
}

# Resistive Touch Button Hitboxes (x0, y0, x1, y1) in 480x320 screen space
TOUCH_BUTTONS = {
    "pause": (SIDEBAR_X0, 212, SIDEBAR_X0 + SIDEBAR_W, 244),
    "rearm": (SIDEBAR_X0, 250, SIDEBAR_X0 + SIDEBAR_W, 282),
    "view":  (SIDEBAR_X0, 288, SIDEBAR_X0 + SIDEBAR_W, 314),
}

# Operator safety guard: RE-ARM requires two taps within 3.0 s (prevents accidental homing)
REARM_CONFIRM_WINDOW_S = 3.0
DEFAULT_HUD_FPS        = 5.0   # Matches 18 MHz SPI wire time (136.5 ms/frame = 7.3 fps ceiling)


def compute_axis_move_time(distance_mm: float) -> float:
    """Exact trapezoidal/triangular profile duration matching Mega AccelStepper."""
    d = abs(float(distance_mm))
    if d <= 1e-6:
        return 0.0
    v = MEGA_MAX_SPEED_MM_S
    a = MEGA_ACCEL_MM_S2
    d_ramp = (v * v) / a
    if d >= d_ramp:
        return (d / v) + (v / a)
    return 2.0 * math.sqrt(d / a)


def compute_xy_move_time(dx_mm: float, dy_mm: float) -> float:
    return max(compute_axis_move_time(dx_mm), compute_axis_move_time(dy_mm))


def _smoothstep(u: float) -> float:
    u = min(1.0, max(0.0, float(u)))
    return u * u * (3.0 - 2.0 * u)


def bgr_to_rgb565_bytes(bgr: np.ndarray) -> bytes:
    """
    Packs a 480x320x3 BGR uint8 OpenCV image into little-endian RGB565 bytes
    for 16-bpp Linux framebuffer (/dev/fb0 or /dev/fb1) writes (307,200 B).
    """
    if bgr.shape[:2] != (LCD_HEIGHT, LCD_WIDTH):
        bgr = cv2.resize(bgr, (LCD_WIDTH, LCD_HEIGHT), interpolation=cv2.INTER_AREA)
    b = bgr[:, :, 0].astype(np.uint16)
    g = bgr[:, :, 1].astype(np.uint16)
    r = bgr[:, :, 2].astype(np.uint16)
    rgb565 = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
    return np.ascontiguousarray(rgb565, dtype="<u2").tobytes()


def bgr_to_bgra32_bytes(bgr: np.ndarray) -> bytes:
    """
    Packs a 480x320x3 BGR uint8 OpenCV image into little-endian XRGB8888/BGRA32 bytes
    for 32-bpp DRM fbdev emulation (/dev/fb0) writes (614,400 B).
    """
    if bgr.shape[:2] != (LCD_HEIGHT, LCD_WIDTH):
        bgr = cv2.resize(bgr, (LCD_WIDTH, LCD_HEIGHT), interpolation=cv2.INTER_AREA)
    bgra = cv2.cvtColor(bgr, cv2.COLOR_BGR2BGRA)
    return np.ascontiguousarray(bgra, dtype=np.uint8).tobytes()


def probe_framebuffer_info(fb_device: str) -> FramebufferInfo:
    """
    Queries true Linux fbdev resolution, bits-per-pixel, row stride (line_length),
    and RGB/BGR bitfield offsets via FBIOGET_VSCREENINFO / FBIOGET_FSCREENINFO,
    falling back gracefully to sysfs and packed 480x320 RGB565 defaults.
    """
    info = FramebufferInfo()
    if not fb_device:
        return info

    # 1. Preferred: direct Linux fbdev ioctl query
    if fcntl is not None and os.path.exists(fb_device):
        try:
            with open(fb_device, "rb") as fb:
                vbuf = bytearray(160)
                fcntl.ioctl(fb.fileno(), FBIOGET_VSCREENINFO, vbuf, True)
                xres, yres = struct.unpack_from("<II", vbuf, 0)
                bpp = struct.unpack_from("<I", vbuf, 24)[0]
                r_off, r_len, _ = struct.unpack_from("<III", vbuf, 36)
                g_off, g_len, _ = struct.unpack_from("<III", vbuf, 48)
                b_off, b_len, _ = struct.unpack_from("<III", vbuf, 60)

                fbuf = bytearray(80)
                fcntl.ioctl(fb.fileno(), FBIOGET_FSCREENINFO, fbuf, True)
                fix_fmt = "@16sLIIIIHHHI"
                line_len = struct.unpack_from(fix_fmt, fbuf, 0)[-1]

                if xres > 0 and yres > 0 and bpp in (16, 32):
                    min_stride = xres * (bpp // 8)
                    return FramebufferInfo(
                        width=int(xres),
                        height=int(yres),
                        bpp=int(bpp),
                        line_length=max(int(line_len), min_stride),
                        red_offset=int(r_off),
                        red_len=int(r_len) or (8 if bpp == 32 else 5),
                        green_offset=int(g_off),
                        green_len=int(g_len) or (8 if bpp == 32 else 6),
                        blue_offset=int(b_off),
                        blue_len=int(b_len) or (8 if bpp == 32 else 5),
                    )
        except (OSError, struct.error, ValueError):
            pass

    # 2. Secondary fallback: Linux sysfs attributes
    fb_name = os.path.basename(fb_device)
    sys_dir = f"/sys/class/graphics/{fb_name}"
    try:
        with open(os.path.join(sys_dir, "bits_per_pixel"), "r", encoding="utf-8") as fh:
            val = int(fh.read().strip())
            if val in (16, 32):
                info.bpp = val
                if val == 32:
                    info.red_offset, info.red_len = 16, 8
                    info.green_offset, info.green_len = 8, 8
                    info.blue_offset, info.blue_len = 0, 8
    except (OSError, ValueError):
        pass
    try:
        with open(os.path.join(sys_dir, "virtual_size"), "r", encoding="utf-8") as fh:
            w_s, h_s = fh.read().strip().split(",")
            w_i, h_i = int(w_s), int(h_s)
            if w_i > 0 and h_i > 0:
                info.width, info.height = w_i, h_i
    except (OSError, ValueError):
        pass
    min_stride = info.width * (info.bpp // 8)
    info.line_length = min_stride
    try:
        with open(os.path.join(sys_dir, "stride"), "r", encoding="utf-8") as fh:
            st_i = int(fh.read().strip())
            if st_i >= min_stride:
                info.line_length = st_i
    except (OSError, ValueError):
        pass
    return info


def pack_bgr_for_framebuffer(bgr: np.ndarray, fb_info: FramebufferInfo) -> bytes:
    """
    Resizes if needed, packs BGR uint8 pixels according to the framebuffer's exact
    bpp and red/green/blue bitfield offsets/lengths, and pads each scanline to
    fb_info.line_length bytes so padded DRM/SPI strides never skew or corrupt pixels.
    """
    w = int(fb_info.width)
    h = int(fb_info.height)
    if bgr.shape[:2] != (h, w):
        bgr = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA)

    b_u8 = bgr[:, :, 0]
    g_u8 = bgr[:, :, 1]
    r_u8 = bgr[:, :, 2]

    if fb_info.bpp == 32:
        bytes_per_px = 4
        r_shift = max(0, 8 - fb_info.red_len)
        g_shift = max(0, 8 - fb_info.green_len)
        b_shift = max(0, 8 - fb_info.blue_len)
        packed = (
            ((r_u8.astype(np.uint32) >> r_shift) << fb_info.red_offset)
            | ((g_u8.astype(np.uint32) >> g_shift) << fb_info.green_offset)
            | ((b_u8.astype(np.uint32) >> b_shift) << fb_info.blue_offset)
        )
        # Preserve opaque alpha byte in whichever 8-bit lane is unused (typically bit 24)
        used_offsets = {fb_info.red_offset, fb_info.green_offset, fb_info.blue_offset}
        for alpha_off in (24, 0):
            if alpha_off not in used_offsets:
                packed |= np.uint32(0xFF) << alpha_off
                break
        row_bytes_arr = np.ascontiguousarray(packed, dtype="<u4").view(np.uint8).reshape(h, w * bytes_per_px)
    elif fb_info.bpp == 16:
        bytes_per_px = 2
        r_shift = max(0, 8 - fb_info.red_len)
        g_shift = max(0, 8 - fb_info.green_len)
        b_shift = max(0, 8 - fb_info.blue_len)
        packed = (
            ((r_u8.astype(np.uint16) >> r_shift) << fb_info.red_offset)
            | ((g_u8.astype(np.uint16) >> g_shift) << fb_info.green_offset)
            | ((b_u8.astype(np.uint16) >> b_shift) << fb_info.blue_offset)
        )
        row_bytes_arr = np.ascontiguousarray(packed, dtype="<u2").view(np.uint8).reshape(h, w * bytes_per_px)
    else:
        raise ValueError(f"Unsupported framebuffer bpp={fb_info.bpp}; expected 16 or 32.")

    row_width_bytes = w * bytes_per_px
    stride = max(int(fb_info.line_length), row_width_bytes)
    if stride > row_width_bytes:
        padded = np.zeros((h, stride), dtype=np.uint8)
        padded[:, :row_width_bytes] = row_bytes_arr
        return padded.tobytes()
    return row_bytes_arr.tobytes()


def hit_test_touch_button(x_px: int, y_px: int):
    """Returns button id ('pause', 'rearm', 'view') if (x_px, y_px) hits a button."""
    for name, (x0, y0, x1, y1) in TOUCH_BUTTONS.items():
        if x0 <= x_px <= x1 and y0 <= y_px <= y1:
            return name
    return None


class KinematicGantryPredictor:
    """
    Predicts continuous real-time gantry (X, Y), Z-state, and gripper state
    anchored to Mega's actual UART milestone opcodes (CMD_BATCH_ACK,
    CMD_SCAN_WINDOW_OPEN, CMD_CAP_PROGRESS, CMD_AWAIT_NEXT, CMD_BATCH_COMPLETE)
    so the 3.5" LCD animates smoothly with zero extra AVR serial overhead.
    """

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.z_state = "RAISED"       # RAISED | LOWER_PICK | LOWER_BIN
        self.gripper_state = "OPEN"   # OPEN | CLOSED
        self.held_color = None
        self.phase = "IDLE"
        self.occluded_y_mm = None
        self.scan_flash_until = 0.0

        self._seg_start_t = 0.0
        self._seg_dur = 0.0
        self._start_xy = (0.0, 0.0)
        self._target_xy = (0.0, 0.0)
        self._pick_xy = None
        self._bin_xy = None
        self._pick_color = None
        self._t_to_cap = 0.0
        self._t_to_bin = 0.0

    def start_pick_cycle(self, target_x: float, target_y: float, color: int, now: float):
        """Anchored when Mega acknowledges PROTOCOL_SINGLE_MAGIC (0x5B -> 0xA1)."""
        self.update(now)
        bin_y = BIN_Y_BY_COLOR.get(color, 130.0)
        self._start_xy = (self.x, self.y)
        self._pick_xy = (float(target_x), float(target_y))
        self._bin_xy = (355.0, bin_y)
        self._pick_color = color
        self._t_to_cap = max(0.15, compute_xy_move_time(self._pick_xy[0] - self.x, self._pick_xy[1] - self.y))
        self._t_to_bin = max(0.15, compute_xy_move_time(self._bin_xy[0] - self._pick_xy[0], self._bin_xy[1] - self._pick_xy[1]))
        self._seg_start_t = now
        self.phase = "PICK_CYCLE"
        self.occluded_y_mm = None

    def mark_bin_scan_window(self, bin_y: float, now: float, occluded_y_mm: float = None):
        """Anchored on Mega CMD_SCAN_WINDOW_OPEN (0xA5): stationary at bin, dropping cap."""
        self.x = 355.0
        self.y = float(bin_y)
        self.z_state = "LOWER_BIN"
        self.gripper_state = "CLOSED"
        self.held_color = self._pick_color
        self.phase = "BIN_DROP"
        self.occluded_y_mm = float(bin_y if occluded_y_mm is None else occluded_y_mm)
        self.scan_flash_until = now + 0.45
        self._seg_start_t = now

    def mark_await_next(self, at_xy: tuple, now: float):
        """Anchored on Mega CMD_AWAIT_NEXT (0xA6)."""
        self.x, self.y = float(at_xy[0]), float(at_xy[1])
        self.z_state = "RAISED"
        self.gripper_state = "OPEN"
        self.held_color = None
        self.phase = "AWAIT_NEXT"
        self.occluded_y_mm = None

    def start_park(self, now: float, for_scan: bool = True):
        """Anchored on CMD_PARK_FOR_SCAN (0xB5) or CMD_FINISH_SESSION (0xB6)."""
        self.update(now)
        self._start_xy = (self.x, self.y)
        self._target_xy = (0.0, 0.0)
        self._seg_dur = max(0.15, compute_xy_move_time(self.x, self.y))
        self._seg_start_t = now
        self.z_state = "RAISED"
        self.gripper_state = "OPEN"
        self.held_color = None
        self.occluded_y_mm = None
        self.phase = "PARKING_SCAN" if for_scan else "PARKING_HOME"

    def mark_idle(self, now: float):
        self.x, self.y = 0.0, 0.0
        self.z_state = "RAISED"
        self.gripper_state = "OPEN"
        self.held_color = None
        self.occluded_y_mm = None
        self.phase = "IDLE"

    def mark_fault(self, label: str, now: float):
        self.update(now)
        self.phase = label
        self.occluded_y_mm = None

    def update(self, now: float) -> dict:
        dt = max(0.0, now - self._seg_start_t)

        if self.phase == "PICK_CYCLE" and self._pick_xy is not None:
            t1 = self._t_to_cap
            t2 = t1 + PICK_LOWER_S
            t3 = t2 + PICK_GRIP_S
            t4 = t3 + PICK_LIFT_S
            t5 = t4 + self._t_to_bin

            if dt < t1:
                u = _smoothstep(dt / t1)
                self.x = self._start_xy[0] + (self._pick_xy[0] - self._start_xy[0]) * u
                self.y = self._start_xy[1] + (self._pick_xy[1] - self._start_xy[1]) * u
                self.z_state = "RAISED"
                self.gripper_state = "OPEN"
                self.held_color = None
            elif dt < t2:
                self.x, self.y = self._pick_xy
                self.z_state = "LOWER_PICK"
                self.gripper_state = "OPEN"
                self.held_color = None
            elif dt < t3:
                self.x, self.y = self._pick_xy
                self.z_state = "LOWER_PICK"
                self.gripper_state = "CLOSED"
                self.held_color = self._pick_color
            elif dt < t4:
                self.x, self.y = self._pick_xy
                self.z_state = "RAISED"
                self.gripper_state = "CLOSED"
                self.held_color = self._pick_color
            elif dt < t5:
                u = _smoothstep((dt - t4) / self._t_to_bin)
                self.x = self._pick_xy[0] + (self._bin_xy[0] - self._pick_xy[0]) * u
                self.y = self._pick_xy[1] + (self._bin_xy[1] - self._pick_xy[1]) * u
                self.z_state = "RAISED"
                self.gripper_state = "CLOSED"
                self.held_color = self._pick_color
            else:
                self.x, self.y = self._bin_xy
                self.z_state = "RAISED"
                self.gripper_state = "CLOSED"
                self.held_color = self._pick_color

        elif self.phase == "BIN_DROP":
            if dt < BIN_LOWER_S:
                self.z_state = "LOWER_BIN"
                self.gripper_state = "CLOSED"
                self.held_color = self._pick_color
            elif dt < BIN_LOWER_S + BIN_RELEASE_S:
                self.z_state = "LOWER_BIN"
                self.gripper_state = "OPEN"
                self.held_color = None
            else:
                self.z_state = "RAISED"
                self.gripper_state = "OPEN"
                self.held_color = None

        elif self.phase in ("PARKING_SCAN", "PARKING_HOME"):
            u = _smoothstep(dt / max(0.05, self._seg_dur))
            self.x = self._start_xy[0] + (self._target_xy[0] - self._start_xy[0]) * u
            self.y = self._start_xy[1] + (self._target_xy[1] - self._start_xy[1]) * u

        return {
            "x": self.x,
            "y": self.y,
            "z": self.z_state,
            "gripper": self.gripper_state,
            "held_color": self.held_color,
            "phase": self.phase,
            "occluded_y_mm": self.occluded_y_mm,
            "scan_flash": now < self.scan_flash_until,
        }


class CapSorterLCDHUD:
    """
    Non-blocking 480x320 framebuffer HUD & resistive-touch operator interface.
    Safe for read-only OverlayFS (zero disk writes) and 512 MB Pi Zero 2 W RAM.
    """

    def __init__(
        self,
        fb_device: str = "/dev/fb0",
        touch_device: str = "auto",
        fps: float = DEFAULT_HUD_FPS,
        on_pause_toggle=None,
        on_rearm=None,
        touch_cal: tuple = (200, 3900, 200, 3900),
        touch_swap_xy: bool = False,
        touch_invert_x: bool = False,
        touch_invert_y: bool = False,
    ):
        self.fb_device = fb_device
        self.touch_device = touch_device
        self.frame_interval_s = 1.0 / max(1.0, float(fps))
        self.on_pause_toggle = on_pause_toggle
        self.on_rearm = on_rearm
        self.touch_cal = tuple(float(v) for v in touch_cal)
        self.touch_swap_xy = bool(touch_swap_xy)
        self.touch_invert_x = bool(touch_invert_x)
        self.touch_invert_y = bool(touch_invert_y)
        self._fb_info = probe_framebuffer_info(self.fb_device)
        self._fb_bpp = self._fb_info.bpp

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._blit_suspended = threading.Event()
        self._dirty = True
        self._rearm_armed_until = 0.0
        self._render_thread = None
        self._touch_thread = None

        self.predictor = KinematicGantryPredictor()
        self.view_mode = "MAP"  # "MAP" | "CAM"
        self.paused = False
        self.state = {
            "controller_state": "BOOTING",
            "link_status": "WAIT_MEGA",
            "serial_port": "auto",
            "caps": [],
            "active_target": None,
            "quarantined": [],
            "bin_counts": {COLOR_RED: 0, COLOR_YELLOW: 0, COLOR_GREEN: 0, COLOR_BLUE: 0},
            "scans": 0,
            "picked": 0,
            "fault_banner": "",
            "cam_thumb": None,
        }

    def suspend_blit(self, paused: bool):
        """
        Pauses SPI framebuffer blitting while OpenCV is actively running detect_caps()
        to eliminate CPU/GIL contention on Pi Zero 2 W (M10).
        """
        if paused:
            self._blit_suspended.set()
        else:
            self._blit_suspended.clear()

    def update_state(self, event: str, payload: dict = None, now: float = None):
        """Thread-safe update called from PiZeroVisionController milestones."""
        payload = payload or {}
        t = time.monotonic() if now is None else float(now)

        with self._lock:
            self._dirty = True
            if "serial_port" in payload:
                self.state["serial_port"] = str(payload["serial_port"])
            if "link_status" in payload:
                self.state["link_status"] = str(payload["link_status"])
            if "caps" in payload:
                self.state["caps"] = [dict(c) for c in payload["caps"]]
            if "quarantined" in payload:
                self.state["quarantined"] = [dict(q) for q in payload["quarantined"]]
            if "scans" in payload:
                self.state["scans"] = int(payload["scans"])
            if "picked" in payload:
                self.state["picked"] = int(payload["picked"])
            if "cam_frame" in payload and payload["cam_frame"] is not None:
                self.state["cam_thumb"] = cv2.resize(
                    payload["cam_frame"], (BOARD_PX, BOARD_PX), interpolation=cv2.INTER_AREA
                )

            if event == "READY":
                self.state["controller_state"] = "READY"
                self.state["link_status"] = "ONLINE"
                self.state["fault_banner"] = ""
                self.state["active_target"] = None
                self.predictor.mark_idle(t)
            elif event == "UNHOMED":
                self.state["controller_state"] = "UNHOMED"
                self.state["link_status"] = "ONLINE"
                self.state["fault_banner"] = payload.get("reason", "12V ON -> 2x TAP RE-ARM")
                self.state["active_target"] = None
                self.predictor.mark_idle(t)
            elif event == "SCAN_INITIAL":
                self.state["controller_state"] = "SCANNING"
                self.predictor.scan_flash_until = t + 0.35
            elif event == "TARGET_DISPATCHED":
                tgt = payload.get("target")
                self.state["active_target"] = dict(tgt) if tgt else None
                self.state["controller_state"] = "PICKING"
                if tgt:
                    self.predictor.start_pick_cycle(tgt["boardX_mm"], tgt["boardY_mm"], tgt["color"], t)
            elif event == "SCAN_WINDOW_OPEN":
                bin_y = float(payload.get("bin_y", 130.0))
                occ_y = payload.get("occluded_y_mm", bin_y)
                self.state["controller_state"] = "BIN_SCAN"
                self.predictor.mark_bin_scan_window(bin_y, t, occluded_y_mm=float(occ_y))
            elif event == "CAP_SORTED":
                col = payload.get("color")
                if col in self.state["bin_counts"]:
                    self.state["bin_counts"][col] += 1
            elif event == "AWAIT_NEXT":
                at_xy = payload.get("at_xy", (self.predictor.x, self.predictor.y))
                self.predictor.mark_await_next(at_xy, t)
                self.state["controller_state"] = "AWAIT_NEXT"
            elif event == "PARK_FOR_SCAN":
                self.state["controller_state"] = "VERIFY_PARK"
                self.predictor.start_park(t, for_scan=True)
            elif event == "FINISH_SESSION":
                self.state["controller_state"] = "PARKING"
                self.state["active_target"] = None
                self.predictor.start_park(t, for_scan=False)
            elif event == "SESSION_COMPLETE":
                self.state["controller_state"] = "IDLE"
                self.state["active_target"] = None
                self.predictor.mark_idle(t)
            elif event == "PAUSED":
                self.state["controller_state"] = "PAUSED"
                self.state["active_target"] = None
                self.predictor.mark_idle(t)
            elif event == "REARMING":
                self.state["controller_state"] = "HOMING"
                self.state["fault_banner"] = ""
            elif event in ("FAULT", "LINK_LOST", "TIMEOUT"):
                self.state["controller_state"] = event
                self.state["link_status"] = "OFFLINE" if event == "LINK_LOST" else "FAULT"
                self.state["fault_banner"] = payload.get("reason", event)
                self.predictor.mark_fault(event, t)

    def handle_touch_px(self, x_px: int, y_px: int, now: float = None):
        """
        Dispatches a calibrated (x_px, y_px) tap to HUD buttons.
        RE-ARM requires two taps within REARM_CONFIRM_WINDOW_S (3.0 s) so a stray
        resistive touch never triggers physical gantry homing unexpectedly (L10).
        """
        t = time.monotonic() if now is None else float(now)
        btn = hit_test_touch_button(x_px, y_px)
        if btn == "pause":
            with self._lock:
                self._rearm_armed_until = 0.0
                self.paused = not self.paused
                self._dirty = True
                paused_now = self.paused
            if self.on_pause_toggle is not None:
                self.on_pause_toggle(paused_now)
        elif btn == "rearm":
            fire_rearm = False
            with self._lock:
                if t <= self._rearm_armed_until:
                    self._rearm_armed_until = 0.0
                    fire_rearm = True
                else:
                    self._rearm_armed_until = t + REARM_CONFIRM_WINDOW_S
                self._dirty = True
            if fire_rearm and self.on_rearm is not None:
                self.on_rearm()
        elif btn == "view":
            with self._lock:
                self._rearm_armed_until = 0.0
                self.view_mode = "CAM" if self.view_mode == "MAP" else "MAP"
                self._dirty = True
        return btn

    def render_frame_bgr(self, now: float = None) -> np.ndarray:
        """Renders a complete 480x320 BGR frame (usable headless in tests)."""
        t = time.monotonic() if now is None else float(now)
        img = np.full((LCD_HEIGHT, LCD_WIDTH, 3), COL_BG, dtype=np.uint8)

        with self._lock:
            pose = self.predictor.update(t)
            rearm_armed = (t <= self._rearm_armed_until)
            self._dirty = False
            st = {
                "controller_state": self.state["controller_state"],
                "link_status": self.state["link_status"],
                "serial_port": self.state["serial_port"],
                "caps": list(self.state["caps"]),
                "active_target": dict(self.state["active_target"]) if self.state["active_target"] else None,
                "quarantined": list(self.state["quarantined"]),
                "bin_counts": dict(self.state["bin_counts"]),
                "scans": self.state["scans"],
                "picked": self.state["picked"],
                "fault_banner": self.state["fault_banner"],
                "cam_thumb": self.state["cam_thumb"],
                "view_mode": self.view_mode,
                "paused": self.paused,
                "rearm_armed": rearm_armed,
            }

        # 1. Left 300x300 Workspace Panel (1.0 px/mm)
        if st["view_mode"] == "CAM" and st["cam_thumb"] is not None:
            img[BOARD_Y0:BOARD_Y0 + BOARD_PX, BOARD_X0:BOARD_X0 + BOARD_PX] = st["cam_thumb"]
        else:
            cv2.rectangle(
                img, (BOARD_X0, BOARD_Y0), (BOARD_X0 + BOARD_PX, BOARD_Y0 + BOARD_PX), COL_BOARD_BG, -1
            )
            # 10x10 reference grid (30 mm pitch)
            for mm in range(30, 300, 30):
                cv2.line(img, (BOARD_X0 + mm, BOARD_Y0), (BOARD_X0 + mm, BOARD_Y0 + BOARD_PX), COL_GRID, 1)
                cv2.line(img, (BOARD_X0, BOARD_Y0 + mm), (BOARD_X0 + BOARD_PX, BOARD_Y0 + mm), COL_GRID, 1)
            # Safe pick reachability box (18..282 mm)
            cv2.rectangle(
                img,
                (BOARD_X0 + int(SAFE_PICK_MIN_MM), BOARD_Y0 + int(SAFE_PICK_MIN_MM)),
                (BOARD_X0 + int(SAFE_PICK_MAX_MM), BOARD_Y0 + int(SAFE_PICK_MAX_MM)),
                COL_SAFE_LINE, 1,
            )

        cv2.rectangle(
            img, (BOARD_X0, BOARD_Y0), (BOARD_X0 + BOARD_PX, BOARD_Y0 + BOARD_PX), COL_BORDER, 1
        )

        # Bridge occlusion strip during bin-side re-scan
        if pose["occluded_y_mm"] is not None:
            y_top = max(0, int(round(pose["occluded_y_mm"] - BRIDGE_OCCLUSION_HALF_MM)))
            y_bot = min(BOARD_PX, int(round(pose["occluded_y_mm"] + BRIDGE_OCCLUSION_HALF_MM)))
            overlay = img[BOARD_Y0 + y_top:BOARD_Y0 + y_bot, BOARD_X0:BOARD_X0 + BOARD_PX].copy()
            cv2.rectangle(overlay, (0, 0), (BOARD_PX, max(1, y_bot - y_top)), (20, 60, 110), -1)
            cv2.addWeighted(
                overlay, 0.35,
                img[BOARD_Y0 + y_top:BOARD_Y0 + y_bot, BOARD_X0:BOARD_X0 + BOARD_PX], 0.65,
                0.0,
                img[BOARD_Y0 + y_top:BOARD_Y0 + y_bot, BOARD_X0:BOARD_X0 + BOARD_PX],
            )

        # Draw quarantined spots
        for q in st["quarantined"]:
            qx = BOARD_X0 + int(round(q["x"]))
            qy = BOARD_Y0 + int(round(q["y"]))
            cv2.circle(img, (qx, qy), 14, COL_RED_ALERT, 1)
            cv2.line(img, (qx - 6, qy - 6), (qx + 6, qy + 6), COL_RED_ALERT, 1)
            cv2.line(img, (qx + 6, qy - 6), (qx - 6, qy + 6), COL_RED_ALERT, 1)

        # Draw detected bottle caps at continuous (X, Y) mm coordinates
        active = st["active_target"]
        for cap in st["caps"]:
            cx = BOARD_X0 + int(round(cap["boardX_mm"]))
            cy = BOARD_Y0 + int(round(cap["boardY_mm"]))
            col_bgr = CAP_BGR.get(cap["color"], COL_WHITE)
            cv2.circle(img, (cx, cy), int(CAP_RADIUS_MM), col_bgr, -1)
            ring_col = COL_WHITE if cap.get("in_safe_bounds", True) else COL_RED_ALERT
            cv2.circle(img, (cx, cy), int(CAP_RADIUS_MM), ring_col, 1)

        # Highlight active pick target + X-jaw descent corridors
        if active is not None:
            tx = BOARD_X0 + int(round(active["boardX_mm"]))
            ty = BOARD_Y0 + int(round(active["boardY_mm"]))
            cv2.circle(img, (tx, ty), 18, COL_CYAN, 2)
            # Left & right open jaw footprint boxes (+/-18..26 mm along X)
            cv2.rectangle(
                img,
                (tx - int(JAW_OUTER_HALF_MM), ty - int(JAW_WIDTH_HALF_MM)),
                (tx - int(JAW_INNER_HALF_MM), ty + int(JAW_WIDTH_HALF_MM)),
                COL_CYAN, 1,
            )
            cv2.rectangle(
                img,
                (tx + int(JAW_INNER_HALF_MM), ty - int(JAW_WIDTH_HALF_MM)),
                (tx + int(JAW_OUTER_HALF_MM), ty + int(JAW_WIDTH_HALF_MM)),
                COL_CYAN, 1,
            )

        # Scan flash line when camera captures
        if pose["scan_flash"]:
            cv2.rectangle(
                img, (BOARD_X0 + 1, BOARD_Y0 + 1), (BOARD_X0 + BOARD_PX - 1, BOARD_Y0 + BOARD_PX - 1), COL_CYAN, 2
            )

        # Draw Animated Moving Y-Bridge & X-Carriage + Parallel Gripper
        gx_clamped = min(BOARD_PX, max(0, int(round(pose["x"]))))
        gy_clamped = min(BOARD_PX, max(0, int(round(pose["y"]))))
        gy_px = BOARD_Y0 + gy_clamped
        gx_px = BOARD_X0 + gx_clamped

        # Y-Bridge horizontal beam spanning the board
        cv2.line(img, (BOARD_X0, gy_px), (BOARD_X0 + BOARD_PX, gy_px), (120, 130, 145), 3)
        cv2.line(img, (BOARD_X0, gy_px), (BOARD_X0 + BOARD_PX, gy_px), COL_CYAN, 1)

        # Carriage & parallel jaws (visible over board, or indicator arrow when over bin at X=355)
        if pose["x"] <= 305.0:
            jaw_gap = 12 if pose["gripper"] == "CLOSED" else 18
            if pose["held_color"] is not None:
                cv2.circle(img, (gx_px, gy_px), 13, CAP_BGR.get(pose["held_color"], COL_WHITE), -1)
            car_col = COL_ORANGE if pose["z"] != "RAISED" else COL_CYAN
            cv2.rectangle(img, (gx_px - 10, gy_px - 10), (gx_px + 10, gy_px + 10), car_col, 2)
            # Two parallel gripper jaw fingers
            cv2.rectangle(img, (gx_px - jaw_gap - 5, gy_px - 8), (gx_px - jaw_gap, gy_px + 8), COL_WHITE, -1)
            cv2.rectangle(img, (gx_px + jaw_gap, gy_px - 8), (gx_px + jaw_gap + 5, gy_px + 8), COL_WHITE, -1)
        else:
            # Gantry is at external color bin (X = 355 mm)
            cv2.circle(img, (BOARD_X0 + BOARD_PX - 6, gy_px), 6, COL_EMERALD, -1)

        # Fault / safe-boot UNHOMED banner overlay on workspace
        if st["fault_banner"]:
            is_unhomed = (st["controller_state"] == "UNHOMED")
            bg_col = (24, 62, 108) if is_unhomed else (22, 22, 120)
            bd_col = COL_AMBER if is_unhomed else COL_RED_ALERT
            title = "UNHOMED / SAFE" if is_unhomed else "HALT / FAULT"
            cv2.rectangle(img, (BOARD_X0 + 12, BOARD_Y0 + 122), (BOARD_X0 + 288, BOARD_Y0 + 178), bg_col, -1)
            cv2.rectangle(img, (BOARD_X0 + 12, BOARD_Y0 + 122), (BOARD_X0 + 288, BOARD_Y0 + 178), bd_col, 2)
            cv2.putText(
                img, title, (BOARD_X0 + 66 if is_unhomed else BOARD_X0 + 82, BOARD_Y0 + 145),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, COL_WHITE, 2, cv2.LINE_AA,
            )
            cv2.putText(
                img, st["fault_banner"][:28], (BOARD_X0 + 22, BOARD_Y0 + 168),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, COL_AMBER if not is_unhomed else COL_WHITE, 1, cv2.LINE_AA,
            )

        # 2. Right Telemetry, Bins & Touch Control Sidebar (160x300)
        cv2.rectangle(img, (SIDEBAR_X0, 10), (SIDEBAR_X0 + SIDEBAR_W, 206), COL_PANEL, -1)
        cv2.rectangle(img, (SIDEBAR_X0, 10), (SIDEBAR_X0 + SIDEBAR_W, 206), COL_BORDER, 1)

        cv2.putText(img, "CAPSORTER V2", (SIDEBAR_X0 + 8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.48, COL_CYAN, 1, cv2.LINE_AA)
        link_col = COL_EMERALD if st["link_status"] == "ONLINE" else COL_RED_ALERT
        cv2.circle(img, (SIDEBAR_X0 + SIDEBAR_W - 12, 23), 5, link_col, -1)

        # 4 Color Bin Count Chips
        bin_w = (SIDEBAR_W - 16) // 4
        for idx, cid in enumerate((COLOR_RED, COLOR_YELLOW, COLOR_GREEN, COLOR_BLUE)):
            bx0 = SIDEBAR_X0 + 6 + idx * (bin_w + 1)
            by0 = 38
            cv2.rectangle(img, (bx0, by0), (bx0 + bin_w - 2, by0 + 36), COL_BG, -1)
            cv2.rectangle(img, (bx0, by0), (bx0 + bin_w - 2, by0 + 36), CAP_BGR[cid], 1)
            cv2.putText(img, CAP_LABEL[cid], (bx0 + 11, by0 + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.40, CAP_BGR[cid], 1, cv2.LINE_AA)
            cv2.putText(
                img, str(st["bin_counts"].get(cid, 0)), (bx0 + 10, by0 + 31),
                cv2.FONT_HERSHEY_SIMPLEX, 0.44, COL_WHITE, 1, cv2.LINE_AA,
            )

        # Telemetry rows
        rows = [
            ("ST",   "PAUSED" if st["paused"] else st["controller_state"][:11], COL_AMBER if st["paused"] else COL_CYAN),
            ("XY",   f"{pose['x']:5.1f},{pose['y']:5.1f}", COL_WHITE),
            ("Z",    pose["z"], COL_ORANGE if pose["z"] != "RAISED" else COL_EMERALD),
            ("GRIP", pose["gripper"], COL_ORANGE if pose["gripper"] == "CLOSED" else COL_WHITE),
            ("CAPS", f"{len(st['caps'])}  SC:{st['scans']}", COL_WHITE),
            ("TTL",  os.path.basename(st["serial_port"])[:14], link_col),
        ]
        y_row = 96
        for k, v, v_col in rows:
            cv2.putText(img, k, (SIDEBAR_X0 + 8, y_row), cv2.FONT_HERSHEY_SIMPLEX, 0.38, COL_MUTED, 1, cv2.LINE_AA)
            v_scale = 0.34 if len(v) > 12 else 0.39
            cv2.putText(img, v, (SIDEBAR_X0 + 48, y_row), cv2.FONT_HERSHEY_SIMPLEX, v_scale, v_col, 1, cv2.LINE_AA)
            y_row += 18

        # 3 Tactile Resistive Touch Buttons (RE-ARM uses 2-tap confirmation to prevent stray homing)
        rearm_label = "CONFIRM RE-ARM?" if st["rearm_armed"] else "RE-ARM & HOME"
        rearm_border = COL_AMBER if st["rearm_armed"] else COL_ORANGE
        rearm_fill = (24, 62, 108) if st["rearm_armed"] else COL_PANEL
        btn_specs = [
            ("pause", "RESUME" if st["paused"] else "PAUSE SORT", COL_AMBER if st["paused"] else COL_CYAN, COL_PANEL),
            ("rearm", rearm_label, rearm_border, rearm_fill),
            ("view",  f"VIEW: {st['view_mode']}", COL_EMERALD, COL_PANEL),
        ]
        for key, label, border_col, fill_col in btn_specs:
            x0, y0, x1, y1 = TOUCH_BUTTONS[key]
            cv2.rectangle(img, (x0, y0), (x1, y1), fill_col, -1)
            cv2.rectangle(img, (x0, y0), (x1, y1), border_col, 2 if (key == "rearm" and st["rearm_armed"]) else 1)
            cv2.putText(
                img, label, (x0 + 10 if len(label) > 13 else x0 + 14, y0 + (y1 - y0) // 2 + 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.41 if len(label) > 13 else 0.43, COL_WHITE, 1, cv2.LINE_AA,
            )

        return img

    def _detect_fb_bpp(self) -> int:
        self._fb_info = probe_framebuffer_info(self.fb_device)
        return self._fb_info.bpp

    def _blit_framebuffer(self, frame_bgr: np.ndarray):
        payload = pack_bgr_for_framebuffer(frame_bgr, self._fb_info)
        try:
            with open(self.fb_device, "r+b", buffering=0) as fb:
                fb.seek(0)
                fb.write(payload)
        except OSError:
            with open(self.fb_device, "wb") as fb:
                fb.write(payload)

    def _needs_redraw(self, now: float) -> bool:
        """Skips redundant SPI blits when gantry is stationary and HUD state has not changed."""
        with self._lock:
            if self._dirty:
                return True
            if self.predictor.phase in ("PICK_CYCLE", "BIN_DROP", "PARKING_SCAN", "PARKING_HOME"):
                return True
            if now < self.predictor.scan_flash_until:
                return True
            if self._rearm_armed_until > 0.0:
                if now <= self._rearm_armed_until:
                    return True
                # Confirmation window expired -> redraw once to clear amber CONFIRM state
                self._rearm_armed_until = 0.0
                return True
            return False

    def _render_loop(self):
        while not self._stop_evt.is_set():
            if self._blit_suspended.is_set():
                self._stop_evt.wait(0.02)
                continue
            t0 = time.monotonic()
            if self._needs_redraw(t0):
                try:
                    frame = self.render_frame_bgr(now=t0)
                    if not self._blit_suspended.is_set() and self.fb_device and os.path.exists(self.fb_device):
                        self._blit_framebuffer(frame)
                except OSError:
                    pass
            elapsed = time.monotonic() - t0
            self._stop_evt.wait(max(0.01, self.frame_interval_s - elapsed))

    def _find_touch_input_device(self):
        if self.touch_device and self.touch_device != "auto":
            return self.touch_device
        for path in sorted(glob.glob("/sys/class/input/event*/device/name")):
            try:
                with open(path, "r", encoding="utf-8") as fh:
                    name = fh.read().strip().lower()
                if any(tok in name for tok in ("ads7846", "xpt2046", "touch")):
                    ev_name = path.split("/")[4]
                    return f"/dev/input/{ev_name}"
            except OSError:
                continue
        return None

    def _touch_loop(self):
        """
        Reads Linux evdev input_event structs directly from XPT2046 (/dev/input/event*)
        with zero external dependencies (EV_ABS=3, EV_KEY=1, BTN_TOUCH=330).
        """
        dev_path = self._find_touch_input_device()
        if not dev_path or not os.path.exists(dev_path):
            return
        # 64-bit Linux struct input_event: (timeval sec:q, usec:q, type:H, code:H, value:i) = 24B
        ev_fmt = "llHHi"
        ev_size = struct.calcsize(ev_fmt)
        raw_x, raw_y = 2048, 2048
        try:
            fd = os.open(dev_path, os.O_RDONLY | os.O_NONBLOCK)
        except OSError:
            return
        try:
            while not self._stop_evt.is_set():
                rlist, _, _ = select.select([fd], [], [], 0.2)
                if not rlist:
                    continue
                try:
                    data = os.read(fd, ev_size * 16)
                except BlockingIOError:
                    continue
                except OSError:
                    break
                for off in range(0, len(data) - (len(data) % ev_size), ev_size):
                    _, _, ev_type, code, value = struct.unpack(ev_fmt, data[off:off + ev_size])
                    if ev_type == 3:  # EV_ABS
                        if code == 0:    # ABS_X
                            raw_x = value
                        elif code == 1:  # ABS_Y
                            raw_y = value
                    elif ev_type == 1 and code == 330 and value == 0:  # BTN_TOUCH release
                        ax, ay = (raw_y, raw_x) if self.touch_swap_xy else (raw_x, raw_y)
                        x_min, x_max, y_min, y_max = self.touch_cal
                        nx = (ax - x_min) / max(1.0, (x_max - x_min))
                        ny = (ay - y_min) / max(1.0, (y_max - y_min))
                        if self.touch_invert_x:
                            nx = 1.0 - nx
                        if self.touch_invert_y:
                            ny = 1.0 - ny
                        px = int(min(LCD_WIDTH - 1, max(0, nx * LCD_WIDTH)))
                        py = int(min(LCD_HEIGHT - 1, max(0, ny * LCD_HEIGHT)))
                        self.handle_touch_px(px, py)
        finally:
            os.close(fd)

    def start(self):
        if self._render_thread is not None:
            return
        self._stop_evt.clear()
        self._render_thread = threading.Thread(target=self._render_loop, name="lcd_hud_render", daemon=True)
        self._render_thread.start()
        self._touch_thread = threading.Thread(target=self._touch_loop, name="lcd_hud_touch", daemon=True)
        self._touch_thread.start()

    def stop(self):
        self._stop_evt.set()
        if self._render_thread is not None:
            self._render_thread.join(timeout=1.0)
            self._render_thread = None
        if self._touch_thread is not None:
            self._touch_thread.join(timeout=1.0)
            self._touch_thread = None


def main():
    parser = argparse.ArgumentParser(description="CapSorter V2 3.5-inch SPI LCD Native HUD (480x320)")
    parser.add_argument("--fb-device", default="/dev/fb0", help="Linux framebuffer device (default: /dev/fb0)")
    parser.add_argument("--touch-device", default="auto", help="XPT2046 evdev input path or 'auto'")
    parser.add_argument("--touch-swap-xy", action="store_true", help="Swap XPT2046 X/Y touch axes")
    parser.add_argument("--touch-invert-x", action="store_true", help="Invert XPT2046 X touch axis")
    parser.add_argument("--touch-invert-y", action="store_true", help="Invert XPT2046 Y touch axis")
    parser.add_argument("--demo", action="store_true", help="Run standalone animated demo loop on LCD")
    parser.add_argument("--snapshot", help="Write one 480x320 PNG preview frame and exit")
    args = parser.parse_args()

    hud = CapSorterLCDHUD(
        fb_device=args.fb_device,
        touch_device=args.touch_device,
        touch_swap_xy=args.touch_swap_xy,
        touch_invert_x=args.touch_invert_x,
        touch_invert_y=args.touch_invert_y,
    )
    demo_caps = [
        {"capId": 1, "color": COLOR_RED,    "boardX_mm": 64.0,  "boardY_mm": 72.0,  "in_safe_bounds": True},
        {"capId": 2, "color": COLOR_YELLOW, "boardX_mm": 195.0, "boardY_mm": 98.0,  "in_safe_bounds": True},
        {"capId": 3, "color": COLOR_GREEN,  "boardX_mm": 115.0, "boardY_mm": 212.0, "in_safe_bounds": True},
        {"capId": 4, "color": COLOR_BLUE,   "boardX_mm": 248.0, "boardY_mm": 236.0, "in_safe_bounds": True},
    ]
    hud.update_state("READY", {"caps": demo_caps, "serial_port": "/dev/capsorter_mega", "scans": 1})
    hud.update_state("TARGET_DISPATCHED", {"target": demo_caps[0], "caps": demo_caps})

    if args.snapshot:
        frame = hud.render_frame_bgr(now=time.monotonic() + 0.8)
        cv2.imwrite(args.snapshot, frame)
        print(f"[OK] Saved 480x320 HUD snapshot -> {args.snapshot}")
        return

    if args.demo:
        print(f"[HUD] Running 480x320 demo on {args.fb_device} (Ctrl+C to exit)...")
        hud.start()
        try:
            idx = 0
            while True:
                tgt = demo_caps[idx % len(demo_caps)]
                hud.update_state("TARGET_DISPATCHED", {"target": tgt, "caps": demo_caps, "scans": idx + 1})
                time.sleep(3.2)
                hud.update_state("SCAN_WINDOW_OPEN", {"bin_y": BIN_Y_BY_COLOR[tgt["color"]]})
                time.sleep(0.85)
                hud.update_state("CAP_SORTED", {"color": tgt["color"]})
                idx += 1
        except KeyboardInterrupt:
            pass
        finally:
            hud.stop()


if __name__ == "__main__":
    main()
```

### 6.5 Raspberry Pi Zero 2 W Camera Intrinsic & Homography Calibrator (`fisheye_calibrate.py`)

- **Repository Path:** `firmware/v2_pizero2w/fisheye_calibrate.py`
- **Target Device / Role:** Raspberry Pi Zero 2 W (V2 Calibration CLI)
- **Length:** 552 lines
- **Upload / Execution Notes:** Run with `≥ 12` full-FOV checkerboard images, 4 corner coordinates, mandatory `≥ 4` interior check points, `--camera-height-mm`, `--cap-height-mm`, and `--tool-offset-x/y` to produce a validated `.npz` archive.

```python
#!/usr/bin/env python3
# =========================================================================
# fisheye_calibrate.py - Camera Intrinsic & 4-Corner Homography Utility (V2)
# Status: Pre-Validation Engineering Utility
#
# Calibrates EACH exact camera, lens, resolution, and mounting setup:
#   - 8MP IMX219 160-deg CSI camera: --camera-type picamera2_imx219 --lens-model fisheye
#   - Standard USB webcam:           --camera-type usb_v4l2 --lens-model pinhole
#
# Derives real K and D from checkerboard images (no hard-coded defaults),
# validates RMS reprojection error, computes 3x3 board homography H from
# measured rectified fiducial corners, and saves validated metadata to .npz.
# =========================================================================
import argparse
import datetime
import glob
import json
import os
import cv2
import numpy as np

VALID_CAMERA_TYPES = ("picamera2_imx219", "usb_v4l2")
VALID_LENS_MODELS = ("fisheye", "pinhole")

# Physical 300x300 mm Sorting Board Fiducial Corners (in millimeters)
BOARD_CORNERS_MM = np.array([
    [0.0,   0.0],     # Top-Left Marker (Origin)
    [300.0, 0.0],     # Top-Right Marker
    [300.0, 300.0],   # Bottom-Right Marker
    [0.0,   300.0],   # Bottom-Left Marker
], dtype=np.float32)


def calibrate_intrinsics_from_checkerboards(
    image_paths: list,
    pattern_size: tuple = (9, 6),
    square_size_mm: float = 25.0,
    lens_model: str = "fisheye",
    min_images: int = 12,
    max_reproj_err: float = 1.0,
):
    """
    Computes camera intrinsic matrix K and distortion coefficients D from
    real checkerboard images using either OpenCV's fisheye or pinhole model.
    Returns (K, D, image_size, rms_error_px).
    """
    if lens_model not in VALID_LENS_MODELS:
        raise ValueError(f"Unsupported lens_model '{lens_model}'; expected one of {VALID_LENS_MODELS}")
    if not image_paths:
        raise ValueError("No checkerboard images provided for intrinsic calibration.")

    cols, rows = int(pattern_size[0]), int(pattern_size[1])
    objp = np.zeros((1, cols * rows, 3), np.float32)
    objp[0, :, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_size_mm)

    objpoints = []
    imgpoints = []
    image_size = None
    subpix_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)

    for path in sorted(image_paths):
        img = cv2.imread(path)
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape[:2]
        if image_size is None:
            image_size = (w, h)
        elif image_size != (w, h):
            raise ValueError(
                f"Inconsistent image resolution in {path}: got {(w, h)}, expected {image_size}"
            )

        found, corners = cv2.findChessboardCorners(
            gray, (cols, rows),
            cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_FAST_CHECK + cv2.CALIB_CB_NORMALIZE_IMAGE,
        )
        if not found:
            continue

        refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), subpix_criteria)
        if lens_model == "fisheye":
            objpoints.append(objp.astype(np.float64))
            imgpoints.append(refined.reshape(1, -1, 2).astype(np.float64))
        else:
            objpoints.append(objp.reshape(-1, 3).astype(np.float32))
            imgpoints.append(refined.astype(np.float32))

    if len(objpoints) < min_images:
        raise RuntimeError(
            f"Only {len(objpoints)} valid checkerboard images found; need at least {min_images}."
        )

    if lens_model == "fisheye":
        K = np.zeros((3, 3), dtype=np.float64)
        D = np.zeros((4, 1), dtype=np.float64)
        rvecs = [np.zeros((1, 1, 3), dtype=np.float64) for _ in objpoints]
        tvecs = [np.zeros((1, 1, 3), dtype=np.float64) for _ in objpoints]
        flags = (
            cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC
            + cv2.fisheye.CALIB_FIX_SKEW
        )
        rms, K, D, _, _ = cv2.fisheye.calibrate(
            objpoints, imgpoints, image_size, K, D, rvecs, tvecs,
            flags, (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6),
        )
        D = np.asarray(D, dtype=np.float64).reshape((4, 1))
    else:
        rms, K, D, _, _ = cv2.calibrateCamera(
            objpoints, imgpoints, image_size, None, None
        )
        K = np.asarray(K, dtype=np.float64).reshape((3, 3))
        D = np.asarray(D, dtype=np.float64).reshape((-1, 1))

    if not np.isfinite(rms) or rms > max_reproj_err:
        raise RuntimeError(
            f"Intrinsic calibration RMS reprojection error {rms:.4f} px exceeds limit {max_reproj_err:.4f} px."
        )

    return K, D, image_size, float(rms)


def compute_homography_from_fiducials(
    rectified_pixel_corners: np.ndarray,
    max_corner_err_mm: float = 1.0,
    image_size: tuple = None,
    check_points_px: np.ndarray = None,
    check_points_mm: np.ndarray = None,
    max_check_err_mm: float = 2.5,
    require_check_points: bool = True,
    min_check_points: int = 4,
    max_cond: float = 50.0,
    max_scale_ratio: float = 2.5,
) -> np.ndarray:
    """
    Computes 3x3 planar homography matrix H mapping rectified image pixels
    (u, v) to physical sorting board coordinates (X_mm, Y_mm) after validating:
      1. Strict quadrilateral geometry (bounds, convexity, clockwise winding,
         minimum area, side ratios, interior angles, TL->TR->BR->BL orientation).
      2. Normalized homography conditioning (cond(H_norm) <= max_cond) and local
         projective Jacobian scale ratio across board center & corners.
      3. Mandatory independent interior check-point accuracy (since a 4-point
         homography fits its own 4 corners tautologically with ~0 residual).
    """
    rect_pts = np.asarray(rectified_pixel_corners, dtype=np.float32).reshape((4, 2))
    if not np.all(np.isfinite(rect_pts)):
        raise ValueError("Rectified fiducial pixel corners contain non-finite values.")

    # 1. Image bounds check (if image dimensions are known)
    if image_size is not None:
        img_w, img_h = float(image_size[0]), float(image_size[1])
        if img_w <= 0 or img_h <= 0:
            raise ValueError(f"Invalid image_size={image_size}")
        if (
            np.any(rect_pts[:, 0] < 0.0)
            or np.any(rect_pts[:, 0] >= img_w)
            or np.any(rect_pts[:, 1] < 0.0)
            or np.any(rect_pts[:, 1] >= img_h)
        ):
            raise ValueError(
                f"Fiducial corners fall outside image bounds {image_size}: {rect_pts.tolist()}"
            )

    # 2. Edge lengths, strict convexity, and clockwise winding (in image coords: +u right, +v down)
    edges = np.roll(rect_pts, -1, axis=0) - rect_pts
    edge_lens = np.linalg.norm(edges, axis=1)
    if float(np.min(edge_lens)) < 40.0:
        raise ValueError(
            f"Degenerate fiducial quadrilateral: shortest edge is {float(np.min(edge_lens)):.1f} px (<40 px)."
        )
    horiz_ratio = float(edge_lens[0] / edge_lens[2])
    vert_ratio = float(edge_lens[1] / edge_lens[3])
    if not (0.4 <= horiz_ratio <= 2.5 and 0.4 <= vert_ratio <= 2.5):
        raise ValueError(
            f"Fiducial quadrilateral has extreme perspective/edge-length distortion "
            f"(top/bottom={horiz_ratio:.2f}, right/left={vert_ratio:.2f})."
        )

    cross_z = []
    for i in range(4):
        e1 = edges[i]
        e2 = edges[(i + 1) % 4]
        cross_z.append(float(e1[0] * e2[1] - e1[1] * e2[0]))

    if not cv2.isContourConvex(rect_pts) or any(c == 0.0 for c in cross_z):
        raise ValueError(
            "Fiducial quadrilateral is non-convex or self-intersecting (bow-tie/crossed clicks)."
        )
    if any(c < 0.0 for c in cross_z):
        if all(c < 0.0 for c in cross_z):
            raise ValueError(
                "Fiducial corners have counter-clockwise/mirrored winding; expected clockwise TL->TR->BR->BL."
            )
        raise ValueError(
            "Fiducial quadrilateral is concave or self-intersecting (bow-tie/crossed clicks)."
        )

    # 3. Signed area & interior angle sanity (reject slivers / near-collinear quads)
    u = rect_pts[:, 0].astype(np.float64)
    v = rect_pts[:, 1].astype(np.float64)
    area_px2 = 0.5 * float(np.sum(u * np.roll(v, -1) - np.roll(u, -1) * v))
    min_area = 2500.0
    if image_size is not None:
        min_area = max(min_area, 0.05 * float(image_size[0]) * float(image_size[1]))
    if area_px2 < min_area:
        raise ValueError(
            f"Fiducial quadrilateral area {area_px2:.1f} px^2 is too small (min {min_area:.1f} px^2)."
        )

    for i in range(4):
        v_prev = rect_pts[(i - 1) % 4] - rect_pts[i]
        v_next = rect_pts[(i + 1) % 4] - rect_pts[i]
        cos_ang = float(np.dot(v_prev, v_next) / (np.linalg.norm(v_prev) * np.linalg.norm(v_next)))
        ang_deg = float(np.degrees(np.arccos(np.clip(cos_ang, -1.0, 1.0))))
        if not (40.0 <= ang_deg <= 140.0):
            raise ValueError(
                f"Fiducial corner #{i + 1} interior angle {ang_deg:.1f} deg outside [40, 140] deg."
            )

    # 4. Spatial TL/TR/BR/BL ordering consistency (rejects 90/180/270-degree rotated corner sequences)
    v_top_mid = 0.5 * (v[0] + v[1])
    v_bot_mid = 0.5 * (v[2] + v[3])
    u_left_mid = 0.5 * (u[0] + u[3])
    u_right_mid = 0.5 * (u[1] + u[2])
    if not (
        v_top_mid < v_bot_mid - 10.0
        and u_left_mid < u_right_mid - 10.0
        and u[0] < u[1]
        and u[3] < u[2]
        and v[0] < v[3]
        and v[1] < v[2]
    ):
        raise ValueError(
            "Fiducial corner order is rotated or inconsistent; expected TL -> TR -> BR -> BL."
        )

    H, _ = cv2.findHomography(rect_pts, BOARD_CORNERS_MM, method=0)
    if H is None or not np.all(np.isfinite(H)) or abs(np.linalg.det(H)) < 1e-12:
        raise ValueError("Degenerate fiducial corners produced a singular homography matrix.")

    H = H.astype(np.float64)

    # 4b. Normalized conditioning & projective Jacobian scale consistency across the board
    px_scale = max(1.0, float(np.mean(edge_lens)))
    px_center = np.mean(rect_pts, axis=0)
    T_src = np.array([
        [1.0 / px_scale, 0.0, -px_center[0] / px_scale],
        [0.0, 1.0 / px_scale, -px_center[1] / px_scale],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    T_dst = np.array([
        [1.0 / 300.0, 0.0, -0.5],
        [0.0, 1.0 / 300.0, -0.5],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    H_norm = T_dst @ H @ np.linalg.inv(T_src)
    cond_val = float(np.linalg.cond(H_norm))
    if not np.isfinite(cond_val) or cond_val > max_cond:
        raise ValueError(
            f"Ill-conditioned homography (cond={cond_val:.2f} > {max_cond:.1f}); re-capture fiducials."
        )

    # Check local area scale (|det(J)|) at 4 corners + quad centroid to reject projective blowup
    probe_pts = np.vstack([rect_pts, px_center.reshape(1, 2)]).astype(np.float64)
    local_scales = []
    for pu, pv in probe_pts:
        w = H[2, 0] * pu + H[2, 1] * pv + H[2, 2]
        if abs(w) < 1e-9:
            raise ValueError("Homography vanishes (w ~ 0) inside workspace.")
        x_m = (H[0, 0] * pu + H[0, 1] * pv + H[0, 2]) / w
        y_m = (H[1, 0] * pu + H[1, 1] * pv + H[1, 2]) / w
        dx_du = (H[0, 0] - x_m * H[2, 0]) / w
        dx_dv = (H[0, 1] - x_m * H[2, 1]) / w
        dy_du = (H[1, 0] - y_m * H[2, 0]) / w
        dy_dv = (H[1, 1] - y_m * H[2, 1]) / w
        jac_det = abs(dx_du * dy_dv - dx_dv * dy_du)
        if not np.isfinite(jac_det) or jac_det <= 0.0:
            raise ValueError("Degenerate homography Jacobian inside workspace.")
        local_scales.append(float(np.sqrt(jac_det)))
    scale_ratio = max(local_scales) / min(local_scales)
    if scale_ratio > max_scale_ratio:
        raise ValueError(
            f"Excessive projective scale variation across board ({scale_ratio:.2f}x > {max_scale_ratio:.2f}x)."
        )

    mapped = cv2.perspectiveTransform(rect_pts.reshape(1, 4, 2), H).reshape(4, 2)
    max_err = float(np.max(np.linalg.norm(mapped - BOARD_CORNERS_MM, axis=1)))
    if max_err > max_corner_err_mm:
        raise RuntimeError(
            f"Homography corner mapping error {max_err:.4f} mm exceeds limit {max_corner_err_mm:.4f} mm."
        )

    # 5. Mandatory independent interior check-point verification (4-corner fit alone is tautological!)
    if check_points_px is None and check_points_mm is None:
        if require_check_points:
            raise ValueError(
                f"Independent interior check points (>= {min_check_points} points, e.g. center + 4 quadrants or 5x5 grid) "
                "are required because a 4-point homography fits its own corners exactly. "
                "Provide --check-points-px and --check-points-mm."
            )
    else:
        if check_points_px is None or check_points_mm is None:
            raise ValueError("Provide both check_points_px and check_points_mm together.")
        chk_px = np.asarray(check_points_px, dtype=np.float32).reshape((-1, 2))
        chk_mm = np.asarray(check_points_mm, dtype=np.float64).reshape((-1, 2))
        if chk_px.shape != chk_mm.shape or chk_px.shape[0] < (min_check_points if require_check_points else 1):
            raise ValueError(
                f"check_points_px and check_points_mm must match and provide at least "
                f"{min_check_points if require_check_points else 1} interior check point(s)."
            )
        if not (np.all(np.isfinite(chk_px)) and np.all(np.isfinite(chk_mm))):
            raise ValueError("Interior check points contain non-finite values.")
        mapped_chk = cv2.perspectiveTransform(chk_px.reshape(1, -1, 2), H).reshape(-1, 2)
        max_chk_err = float(np.max(np.linalg.norm(mapped_chk - chk_mm, axis=1)))
        if max_chk_err > max_check_err_mm:
            raise RuntimeError(
                f"Interior check-point mapping error {max_chk_err:.3f} mm exceeds limit {max_check_err_mm:.3f} mm."
            )

    return H


def save_validated_calibration(
    out_path: str,
    K: np.ndarray,
    D: np.ndarray,
    H: np.ndarray,
    camera_type: str,
    lens_model: str,
    image_size: tuple,
    reprojection_error_px: float,
    camera_height_mm: float = 0.0,
    cap_height_mm: float = 13.0,
    tool_offset_x_mm: float = 0.0,
    tool_offset_y_mm: float = 0.0,
    interior_check_verified: bool = True,
    allow_zero_parallax: bool = False,
):
    if camera_type not in VALID_CAMERA_TYPES:
        raise ValueError(f"Unsupported camera_type '{camera_type}'")
    if lens_model not in VALID_LENS_MODELS:
        raise ValueError(f"Unsupported lens_model '{lens_model}'")

    cam_h = float(camera_height_mm)
    cap_h = float(cap_height_mm)
    tox = float(tool_offset_x_mm)
    toy = float(tool_offset_y_mm)
    if not all(np.isfinite([cam_h, cap_h, tox, toy])):
        raise ValueError("camera_height_mm, cap_height_mm, and tool_offset_x/y_mm must be finite.")
    if not allow_zero_parallax and not (cam_h > cap_h and cap_h > 0.0):
        raise ValueError(
            f"Fail-closed parallax guard: camera_height_mm ({cam_h:.1f}) must be > cap_height_mm ({cap_h:.1f} > 0). "
            "Measure overhead lens height H_cam (typically 220-450 mm) and pass --camera-height-mm."
        )

    out_dir = os.path.dirname(out_path)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    timestamp = datetime.datetime.now(datetime.timezone.utc).isoformat()
    np.savez(
        out_path,
        K=np.asarray(K, dtype=np.float64).reshape((3, 3)),
        D=np.asarray(D, dtype=np.float64).reshape((-1, 1)),
        H=np.asarray(H, dtype=np.float64).reshape((3, 3)),
        camera_type=np.array(camera_type),
        lens_model=np.array(lens_model),
        image_size=np.array([int(image_size[0]), int(image_size[1])], dtype=np.int32),
        reprojection_error_px=np.array(float(reprojection_error_px), dtype=np.float64),
        camera_height_mm=np.array(cam_h, dtype=np.float64),
        cap_height_mm=np.array(cap_h, dtype=np.float64),
        tool_offset_x_mm=np.array(tox, dtype=np.float64),
        tool_offset_y_mm=np.array(toy, dtype=np.float64),
        interior_check_verified=np.array(bool(interior_check_verified), dtype=bool),
        calibrated=np.array(True, dtype=bool),
        calibrated_utc=np.array(timestamp),
    )
    print(
        f"[OK] Saved validated calibration ({camera_type}, {lens_model}, "
        f"{image_size[0]}x{image_size[1]}, RMS={reprojection_error_px:.4f} px, "
        f"H_cam={cam_h:.1f} mm, h_cap={cap_h:.1f} mm, "
        f"tool_offset=({tox:.1f},{toy:.1f}) mm, interior_ok={interior_check_verified}) -> {out_path}"
    )


def save_uncalibrated_placeholder(out_path: str):
    """Writes an explicitly uncalibrated placeholder so runtime fails closed until bench calibrated."""
    out_dir = os.path.dirname(out_path)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    np.savez(
        out_path,
        K=np.eye(3, dtype=np.float64),
        D=np.zeros((4, 1), dtype=np.float64),
        H=np.eye(3, dtype=np.float64),
        camera_type=np.array("uncalibrated_placeholder"),
        lens_model=np.array("uncalibrated"),
        image_size=np.array([0, 0], dtype=np.int32),
        reprojection_error_px=np.array(float("nan"), dtype=np.float64),
        calibrated=np.array(False, dtype=bool),
        calibrated_utc=np.array(""),
    )


def _parse_points_list_arg(points_str: str) -> np.ndarray:
    pairs = [p.strip() for p in points_str.split(";") if p.strip()]
    if not pairs:
        raise ValueError("Expected one or more semicolon-separated 'x,y' point pairs.")
    pts = []
    for p in pairs:
        x_str, y_str = p.split(",")
        pts.append([float(x_str.strip()), float(y_str.strip())])
    return np.array(pts, dtype=np.float32)


def _parse_corners_arg(corners_str: str) -> np.ndarray:
    pts = _parse_points_list_arg(corners_str)
    if pts.shape != (4, 2):
        raise ValueError("Expected 4 semicolon-separated 'u,v' corners (TL;TR;BR;BL).")
    return pts


def main():
    parser = argparse.ArgumentParser(
        description="Calibrate V2 camera intrinsics (checkerboard) and 4-corner board homography."
    )
    parser.add_argument("--camera-type", required=True, choices=VALID_CAMERA_TYPES)
    parser.add_argument("--lens-model", required=True, choices=VALID_LENS_MODELS)
    parser.add_argument(
        "--checkerboard-glob", required=True,
        help="Glob pattern of checkerboard calibration images (e.g. 'calib_imgs/*.png')",
    )
    parser.add_argument(
        "--pattern", default="9x6",
        help="Inner checkerboard corner counts as COLSxROWS (default: 9x6)",
    )
    parser.add_argument(
        "--square-mm", type=float, default=25.0,
        help="Physical checkerboard square edge length in mm (default: 25.0)",
    )
    parser.add_argument(
        "--corners",
        help="Rectified board fiducial corners as 'u0,v0;u1,v1;u2,v2;u3,v3' (TL;TR;BR;BL)",
    )
    parser.add_argument(
        "--corners-json",
        help="Path to JSON file containing a 4x2 list of rectified fiducial pixel corners",
    )
    parser.add_argument(
        "--min-images", type=int, default=12,
        help="Minimum valid full-FOV checkerboard images required (default: 12)",
    )
    parser.add_argument(
        "--max-reproj-err", type=float, default=1.0,
        help="Maximum allowed RMS reprojection error in pixels (default: 1.0)",
    )
    parser.add_argument(
        "--camera-height-mm", type=float, default=0.0,
        help="Measured overhead camera lens height above board plane in mm (REQUIRED > cap-height-mm for parallax)",
    )
    parser.add_argument(
        "--cap-height-mm", type=float, default=13.0,
        help="Nominal bottle-cap height in mm used with --camera-height-mm parallax compensation (default: 13.0)",
    )
    parser.add_argument(
        "--tool-offset-x", type=float, default=0.0,
        help="Measured Stage 3 TOOL_OFFSET_X_MM synced with mega_motion.ino (default: 0.0)",
    )
    parser.add_argument(
        "--tool-offset-y", type=float, default=0.0,
        help="Measured Stage 3 TOOL_OFFSET_Y_MM synced with mega_motion.ino (default: 0.0)",
    )
    parser.add_argument(
        "--check-points-px",
        help="Mandatory >=4 independent interior rectified check points 'u0,v0;u1,v1;...' (e.g. center + 4 quadrants)",
    )
    parser.add_argument(
        "--check-points-mm",
        help="Known physical board coordinates 'x0,y0;x1,y1;...' matching --check-points-px",
    )
    parser.add_argument(
        "--max-check-err-mm", type=float, default=2.5,
        help="Maximum allowed interior check-point mapping error in mm (default: 2.5)",
    )
    parser.add_argument(
        "--allow-unchecked-homography", action="store_true",
        help="Test-only override allowing 4-corner homography without independent interior check points",
    )
    parser.add_argument(
        "--allow-zero-parallax", action="store_true",
        help="Test-only override allowing camera-height-mm <= cap-height-mm (disables parallax compensation)",
    )
    parser.add_argument(
        "--out",
        help="Output .npz path (defaults to calibration_csi_imx219.npz or calibration_usb.npz)",
    )
    args = parser.parse_args()

    if bool(args.corners) == bool(args.corners_json):
        parser.error("Provide exactly one of --corners or --corners-json with measured fiducials.")

    cols, rows = (int(x) for x in args.pattern.lower().split("x"))
    image_paths = sorted(glob.glob(args.checkerboard_glob))
    K, D, image_size, rms = calibrate_intrinsics_from_checkerboards(
        image_paths=image_paths,
        pattern_size=(cols, rows),
        square_size_mm=args.square_mm,
        lens_model=args.lens_model,
        min_images=args.min_images,
        max_reproj_err=args.max_reproj_err,
    )

    if args.corners:
        corners_px = _parse_corners_arg(args.corners)
    else:
        with open(args.corners_json, "r", encoding="utf-8") as fh:
            corners_px = np.array(json.load(fh), dtype=np.float32)

    check_px = _parse_points_list_arg(args.check_points_px) if args.check_points_px else None
    check_mm = _parse_points_list_arg(args.check_points_mm) if args.check_points_mm else None

    H = compute_homography_from_fiducials(
        corners_px,
        image_size=image_size,
        check_points_px=check_px,
        check_points_mm=check_mm,
        max_check_err_mm=args.max_check_err_mm,
        require_check_points=not args.allow_unchecked_homography,
    )
    default_out = (
        "calibration_csi_imx219.npz"
        if args.camera_type == "picamera2_imx219"
        else "calibration_usb.npz"
    )
    save_validated_calibration(
        out_path=args.out or default_out,
        K=K, D=D, H=H,
        camera_type=args.camera_type,
        lens_model=args.lens_model,
        image_size=image_size,
        reprojection_error_px=rms,
        camera_height_mm=args.camera_height_mm,
        cap_height_mm=args.cap_height_mm,
        tool_offset_x_mm=args.tool_offset_x,
        tool_offset_y_mm=args.tool_offset_y,
        interior_check_verified=(check_px is not None and len(check_px) >= 4),
        allow_zero_parallax=args.allow_zero_parallax,
    )


if __name__ == "__main__":
    main()
```

### 6.6 Raspberry Pi Zero 2 W Persistent Mega USB-B Udev Rule (`99-capsorter-mega.rules`)

- **Repository Path:** `firmware/v2_pizero2w/99-capsorter-mega.rules`
- **Target Device / Role:** Raspberry Pi Zero 2 W `/etc/udev/rules.d/99-capsorter-mega.rules` (V2)
- **Length:** 29 lines
- **Upload / Execution Notes:** Active rules match genuine Arduino Mega VID/PIDs (`2341:0042`, `2341:0010`, `2a03:0042`); uncomment & pin `ATTRS{serial}`/`KERNELS` only for clone bridges. Reload with `udevadm control --reload-rules && udevadm trigger`.

```udev
# CapSorter V2 Persistent Arduino Mega USB-B Serial Symlink (/dev/capsorter_mega)
# Install on Raspberry Pi Zero 2 W (Bookworm OS Lite):
#   sudo cp 99-capsorter-mega.rules /etc/udev/rules.d/
#   sudo udevadm control --reload-rules && sudo udevadm trigger
#
# By default, ONLY genuine Arduino Mega 2560 Rev3/R2 (ATmega16U2 -> /dev/ttyACM*)
# VID/PIDs are matched so unrelated USB-serial adapters (CP2102/FTDI/CH340) are
# never hijacked. If you use a CH340G/FTDI/CP2102 Mega clone, uncomment ONLY your
# matching line below and pin ATTRS{serial} (or KERNELS USB port) from:
#   udevadm info -a -n /dev/ttyUSB0 | grep -E 'idVendor|idProduct|serial|KERNELS'
#
# Note: clearing HUPCL helps avoid close()-time DTR drops, though Linux cdc_acm may
# still assert DTR on initial open(); Mega's STATE_UNHOMED safe boot guarantees zero
# motor actuation on USB reconnect until explicit CRC16-framed CMD_REARM_HOME.

# Genuine Arduino Mega 2560 Rev3 / R2 & Arduino Srl (ATmega16U2)
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0042", SYMLINK+="capsorter_mega", GROUP="dialout", MODE="0660", RUN+="/bin/stty -F /dev/%k -hupcl"
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0010", SYMLINK+="capsorter_mega", GROUP="dialout", MODE="0660", RUN+="/bin/stty -F /dev/%k -hupcl"
SUBSYSTEM=="tty", ATTRS{idVendor}=="2a03", ATTRS{idProduct}=="0042", SYMLINK+="capsorter_mega", GROUP="dialout", MODE="0660", RUN+="/bin/stty -F /dev/%k -hupcl"

# --- Optional Clone Mega 2560 Templates (uncomment ONE and pin ATTRS{serial} or KERNELS!) ---
# CH340G Mega Clone (replace KERNELS=="1-1.2" or add ATTRS{serial}=="YOUR_SERIAL"):
# SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", KERNELS=="1-1", SYMLINK+="capsorter_mega", GROUP="dialout", MODE="0660", RUN+="/bin/stty -F /dev/%k -hupcl"
# SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", ATTRS{serial}=="YOUR_SERIAL", SYMLINK+="capsorter_mega", GROUP="dialout", MODE="0660", RUN+="/bin/stty -F /dev/%k -hupcl"
# SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="YOUR_SERIAL", SYMLINK+="capsorter_mega", GROUP="dialout", MODE="0660", RUN+="/bin/stty -F /dev/%k -hupcl"

# FTDI FT232R & Silicon Labs CP2102 / CP2102N (must pin ATTRS{serial}):
# SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", ATTRS{serial}=="YOUR_SERIAL", SYMLINK+="capsorter_mega", GROUP="dialout", MODE="0660", RUN+="/bin/stty -F /dev/%k -hupcl"
# SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="YOUR_SERIAL", SYMLINK+="capsorter_mega", GROUP="dialout", MODE="0660", RUN+="/bin/stty -F /dev/%k -hupcl"
```

### 6.7 Raspberry Pi Zero 2 W Systemd Service Unit (`capsorter_vision.service`)

- **Repository Path:** `firmware/v2_pizero2w/capsorter_vision.service`
- **Target Device / Role:** Raspberry Pi Zero 2 W `/etc/systemd/system/capsorter_vision.service` (V2)
- **Length:** 36 lines
- **Upload / Execution Notes:** Install to `/etc/systemd/system/`, verify paths and `--calib` archive, then run `sudo systemctl daemon-reload && sudo systemctl enable capsorter_vision.service`.

```ini
# =========================================================================
# capsorter_vision.service - CapSorter V2 Headless Autostart systemd Unit
# Target: Raspberry Pi Zero 2 W (64-bit Raspberry Pi OS Lite, Bookworm)
#
# Installation:
#   sudo cp /home/pi/capsorter/capsorter_vision.service /etc/systemd/system/
#   sudo systemctl daemon-reload
#   sudo systemctl enable --now capsorter_vision.service
#   journalctl -u capsorter_vision.service -f
#
# Notes:
#   - Safe to run under read-only OverlayFS (zero disk writes during sorting).
#   - Mega boots into STATE_UNHOMED with actuators disabled; after turning ON
#     the 12V SMPS and verifying a clear workspace, double-tap RE-ARM & HOME
#     on the 3.5" SPI LCD to home and start autonomous sorting.
# =========================================================================
[Unit]
Description=CapSorter V2 Closed-Loop Vision & 3.5-inch SPI LCD HUD
After=local-fs.target systemd-udevd.service
Wants=systemd-udevd.service

[Service]
Type=simple
User=pi
Group=dialout
SupplementaryGroups=video input render
WorkingDirectory=/home/pi/capsorter
Environment=PYTHONUNBUFFERED=1
ExecStart=/usr/bin/python3 /home/pi/capsorter/pi_zero_vision.py --serial-port auto --enable-lcd --fb-device /dev/fb0 --touch-device auto
Restart=on-failure
RestartSec=3
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
```

### 6.8 ESP32-CAM OV2640 Frame Streamer (`esp32cam_uart.ino` — V1 Only)

- **Repository Path:** `firmware/v1_esp32cam/esp32cam_uart.ino`
- **Target Device / Role:** AI-Thinker ESP32-CAM with PSRAM (V1 Only)
- **Length:** 136 lines
- **Upload / Execution Notes:** Compile with `arduino-esp32 2.0.17`, Board: `AI Thinker ESP32-CAM`, **PSRAM: Enabled**. Remove `GPIO0–GND` jumper after flashing.

```cpp
// =========================================================================
// ESP32-CAM (AI-Thinker OV2640) - High-Speed Frame Streamer (V1)
// Status: Pre-Validation Engineering Firmware
// Pinned Target SDK: arduino-esp32 2.0.17 (esp32-camera 2.0.x), PSRAM Enabled
// Pure Image Acquisition (Zero Network Overhead, 32-Bit Length + CRC16-CCITT)
// Wiring: GPIO13 (TX2) -> Teensy Pin 7 (RX2) | GPIO14 (RX2) <- Teensy Pin 8 (TX2)
// =========================================================================
#include <Arduino.h>
#include "esp_camera.h"
#include <HardwareSerial.h>
#include "../common/packet_protocol.h"

HardwareSerial TeensySerial(2); // UART2 (RX=GPIO14, TX=GPIO13)

void haltCameraInitFault(const char *msg) {
  Serial.print(F("[ESP32-CAM ERROR] "));
  Serial.println(msg);
  while (true) {
    delay(1000);
  }
}

void setup() {
  Serial.begin(115200); // USB/UART0 boot diagnostics

  // RGB565 QVGA uses 320 * 240 * 2 = 153,600 bytes/frame (307,200 bytes for 2 FBs).
  // AI-Thinker ESP32-CAM requires external PSRAM for double-buffered RGB565 capture.
  if (!psramFound()) {
    haltCameraInitFault("PSRAM not detected; enable PSRAM in Board Tools for RGB565 fb_count=2.");
  }

  // Zero-initialize full camera_config_t so no driver field holds stack garbage
  camera_config_t config = {};
  config.ledc_channel  = LEDC_CHANNEL_0;
  config.ledc_timer    = LEDC_TIMER_0;
  config.pin_d0        = 5;
  config.pin_d1        = 18;
  config.pin_d2        = 19;
  config.pin_d3        = 21;
  config.pin_d4        = 36;
  config.pin_d5        = 39;
  config.pin_d6        = 34;
  config.pin_d7        = 35;
  config.pin_xclk      = 0;
  config.pin_pclk      = 22;
  config.pin_vsync     = 25;
  config.pin_href      = 23;
  config.pin_sccb_sda  = 26;
  config.pin_sccb_scl  = 27;
  config.pin_pwdn      = 32;
  config.pin_reset     = -1;
  config.xclk_freq_hz  = 20000000;
  config.pixel_format  = PIXFORMAT_RGB565;    // Raw 16-bit color (320x240x2 = 153,600 bytes)
  config.frame_size    = FRAMESIZE_QVGA;      // 320x240
  config.jpeg_quality  = 12;                  // Explicitly initialized for driver safety
  config.fb_count      = 2;
  config.fb_location   = CAMERA_FB_IN_PSRAM;  // Explicitly allocate framebuffers in PSRAM
  config.grab_mode     = CAMERA_GRAB_LATEST;  // Always capture freshest frame on trigger
  config.sccb_i2c_port = 0;                   // Explicitly select I2C port 0

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[ESP32-CAM ERROR] esp_camera_init failed: 0x%x\n", (unsigned int)err);
    haltCameraInitFault("Camera initialization failed.");
  }

  // 1. Allow AWB, AEC, and AGC to converge under diffused LED light plate for 800 ms
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_gain_ctrl(s, 1);
    delay(800);

    // Flush 2 warm-up frames
    for (int i = 0; i < 2; i++) {
      camera_fb_t *warmFb = esp_camera_fb_get();
      if (warmFb) esp_camera_fb_return(warmFb);
      delay(50);
    }

    // 2. Lock AWB, Exposure, and Gain so colored caps do not shift hue balance
    s->set_whitebal(s, 0);
    s->set_awb_gain(s, 0);
    s->set_exposure_ctrl(s, 0);
    s->set_gain_ctrl(s, 0);
  }

  TeensySerial.begin(921600, SERIAL_8N1, 14, 13);
  Serial.println(F("[ESP32-CAM READY] Streaming QVGA RGB565 on UART2 @ 921600 baud."));
}

void loop() {
  if (TeensySerial.available() > 0) {
    uint8_t cmd = (uint8_t)TeensySerial.read();
    if (cmd == CMD_CAPTURE_FRAME) {
      // Flush 1 buffered frame (fb_count=2) so bin-side scans never return a stale
      // exposure captured while the gantry carriage was still crossing the board.
      camera_fb_t *staleFb = esp_camera_fb_get();
      if (staleFb) esp_camera_fb_return(staleFb);

      camera_fb_t *fb = esp_camera_fb_get();
      if (fb) {
        uint32_t frameLen = (uint32_t)fb->len; // Expected 153,600 bytes (32-bit length)
        uint16_t crc16    = computeCRC16(fb->buf, frameLen);

        // 1. Send 6-byte Frame Header: [0x55, 0xAA, Len3, Len2, Len1, Len0]
        uint8_t header[6] = {
          FRAME_SYNC_BYTE_1,
          FRAME_SYNC_BYTE_2,
          (uint8_t)((frameLen >> 24) & 0xFF),
          (uint8_t)((frameLen >> 16) & 0xFF),
          (uint8_t)((frameLen >> 8)  & 0xFF),
          (uint8_t)(frameLen & 0xFF)
        };
        TeensySerial.write(header, 6);

        // 2. Stream raw RGB565 framebuffer bytes in 4 KB chunks with yield() for WDT safety
        const uint32_t CHUNK_BYTES = 4096;
        for (uint32_t offset = 0; offset < frameLen; offset += CHUNK_BYTES) {
          uint32_t n = (frameLen - offset < CHUNK_BYTES) ? (frameLen - offset) : CHUNK_BYTES;
          TeensySerial.write(fb->buf + offset, n);
          yield();
        }

        // 3. Send 2-byte CRC16-CCITT trailer [CrcHigh, CrcLow]
        TeensySerial.write((uint8_t)((crc16 >> 8) & 0xFF));
        TeensySerial.write((uint8_t)(crc16 & 0xFF));
        TeensySerial.flush();

        esp_camera_fb_return(fb);
      }
    }
  }
}
```

### 6.9 Teensy 4.1 Embedded Vision & Closed-Loop Planner (`teensy_vision.cpp` — V1 Only)

- **Repository Path:** `firmware/v1_teensy41/teensy_vision.cpp`
- **Target Device / Role:** Teensy 4.1 ARM Cortex-M7 @ 600 MHz (V1 Only — 3.3V ONLY)
- **Length:** 1346 lines
- **Upload / Execution Notes:** Compile with `Teensyduino 1.59`. Measure 4 corner fiducials, update `BOARD_FIDUCIALS_PX`, `CAMERA_HEIGHT_MM`, and `TOOL_OFFSET_X/Y_MM`, verify accuracy, then set `V1_CALIBRATION_VERIFIED` to `1`.

```cpp
// =========================================================================
// Teensy 4.1 - Embedded Vision & Closed-Loop Bin-Side Planner (V1)
// Status: Pre-Validation Engineering Firmware (requires bench calibration)
// Hardware: ARM Cortex-M7 @ 600 MHz | 512 KiB DTCM + 512 KiB DMAMEM (RAM2) | 3.3V ONLY
// Wiring:
//   Serial2 (Pin 7 RX2, Pin 8 TX2) <-> ESP32-CAM UART2 (921,600 baud, 3.3V)
//   Serial1 (Pin 0 RX1, Pin 1 TX1) <-> Bidirectional 3.3V/5V Shifter <-> Mega Serial1 (115,200)
// =========================================================================
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "../common/packet_protocol.h"

#define FRAME_WIDTH               320
#define FRAME_HEIGHT              240
#define FRAME_PIXELS              (FRAME_WIDTH * FRAME_HEIGHT)
#define FRAME_BYTES               (FRAME_PIXELS * 2) // 153,600 bytes RGB565
#define BFS_QUEUE_SIZE            8192               // 32 KiB ring queue; overflow explicitly rejected
#define SPLIT_ROI_MAX             160                // Max ROI dim for merged same-color split (25.6 KB DMAMEM)

// Continuous 300x300 mm Open Flat Sorting Workspace & X-Axis Gripper Geometry
#define CAP_RADIUS_MM             15.0f   // Nominal cap radius (28-32 mm diameter)
#define MIN_CAP_SEP_MM            22.0f   // Spatial NMS radius (distinguishes touching 28 mm caps)
#define GRIPPER_JAW_AXIS_X        1       // 1 = jaws open along X-axis, 0 = Y-axis
#define JAW_INNER_HALF_MM         18.0f   // Open jaw inner gap = 36 mm (+/-18 mm)
#define JAW_OUTER_HALF_MM         26.0f   // Outer jaw finger reach (+/-26 mm along jaw axis)
#define JAW_WIDTH_HALF_MM         10.0f   // Jaw pad half-width perpendicular to jaw axis
#define JAW_CLEARANCE_PAD_MM      1.5f    // Extra clearance around Ø32 mm neighbor rims (rCheck = 17.5 mm)

// Overhead Camera Bridge Occlusion, Frame Alignment, Parallax & Retry Quarantine Guard
#define BRIDGE_OCCLUSION_HALF_MM  35.0f   // Masked horizontal Y band around occludedBoardY (0 disables)
#define TOOL_OFFSET_X_MM          0.0f    // MUST match mega_motion.ino calibrated TOOL_OFFSET_X_MM
#define TOOL_OFFSET_Y_MM          0.0f    // MUST match mega_motion.ino calibrated TOOL_OFFSET_Y_MM
#define CAMERA_HEIGHT_MM          0.0f    // MUST set measured lens height (> CAP_HEIGHT_MM) before V1_CALIBRATION_VERIFIED=1
#define CAP_HEIGHT_MM             13.0f   // Nominal cap top height above board plane (mm)
#define MISSED_PICK_RADIUS_MM     14.0f   // Same-color cap still within 14 mm => missed attempt
#define MAX_PICK_RETRIES          3       // Quarantine stuck/unpickable spot after 3 failed attempts
#define MAX_RETRY_RECORDS         MAX_BATCH_CAPS
#define MAX_SESSION_CYCLES        200

// Optional Physical Operator Re-Arm Pushbutton (active-LOW to GND, INPUT_PULLUP)
// USB Serial command "REARM\n" is always active regardless of this flag.
#define ENABLE_V1_REARM_BTN       0
#define PIN_V1_REARM_BTN          2
#define V1_REARM_BTN_DEBOUNCE_MS  50UL
#define MEGA_REARM_WAIT_MS        28000UL // Bounded homing (23 s) + settle margin

// Supervision & Handshake Timeouts
#define READY_POLL_INTERVAL_MS    500UL
#define HEARTBEAT_INTERVAL_MS     250UL
#define MAX_SINGLE_CAP_MS       25000UL  // Per-cap stall watchdog (reset on progress/await)
#define PER_CAP_BUDGET_MS       18000UL  // Worst-case cap cycle + margin for legacy batch mode
#define BATCH_OVERHEAD_MS       30000UL  // Homing/parking & handshake margin

// FAIL-CLOSED CALIBRATION GUARD:
// Measure the 4 board corner fiducials (Top-Left, Top-Right, Bottom-Right, Bottom-Left),
// measured CAMERA_HEIGHT_MM (> CAP_HEIGHT_MM), and TOOL_OFFSET_X/Y_MM matching Mega,
// verify mapped interior test-grid accuracy across board edges, and ONLY THEN set to 1.
#define V1_CALIBRATION_VERIFIED  0

static_assert(
  !V1_CALIBRATION_VERIFIED || ((CAMERA_HEIGHT_MM) > (CAP_HEIGHT_MM) && (CAP_HEIGHT_MM) > 0.0f),
  "Fail-closed parallax guard: set measured CAMERA_HEIGHT_MM > CAP_HEIGHT_MM before V1_CALIBRATION_VERIFIED=1"
);

const float BOARD_FIDUCIALS_MM[4][2] = {
  {   0.0f,   0.0f },  // Top-Left (Origin)
  { 300.0f,   0.0f },  // Top-Right
  { 300.0f, 300.0f },  // Bottom-Right
  {   0.0f, 300.0f }   // Bottom-Left
};

// Placeholder fiducial pixel coordinates — MUST be replaced with bench measurements
const float BOARD_FIDUCIALS_PX[4][2] = {
  {  16.0f,  16.0f },  // Top-Left fiducial (u, v)
  { 304.0f,  16.0f },  // Top-Right fiducial (u, v)
  { 304.0f, 224.0f },  // Bottom-Right fiducial (u, v)
  {  16.0f, 224.0f }   // Bottom-Left fiducial (u, v)
};

// Allocate large buffers in Teensy 4.1 DMAMEM (381,952 B = 373.0 KiB / 512 KiB RAM2 = 72.9%)
DMAMEM uint8_t  serial2RxBuf[16384]; // 16 KB DMA RX buffer prevents 921,600 baud drops
DMAMEM uint8_t  imageBuffer[FRAME_BYTES];
DMAMEM uint8_t  rawMask[FRAME_PIXELS];
DMAMEM uint8_t  colorMask[FRAME_PIXELS];
DMAMEM uint32_t bfsQueue[BFS_QUEUE_SIZE];
DMAMEM uint8_t  splitDistMap[SPLIT_ROI_MAX * SPLIT_ROI_MAX];

struct RetryZone {
  float   x_mm;
  float   y_mm;
  uint8_t color;
  uint8_t attempts;
  bool    quarantined;
};

struct MegaLinkFlags {
  bool     active;
  bool     gotProgress;
  bool     gotAwaitNext;
  bool     gotFault;
  uint32_t lastPingMs;
};

CapTarget detectedCaps[MAX_BATCH_CAPS];
uint32_t  detectedAreas[MAX_BATCH_CAPS];
bool      detectedSafe[MAX_BATCH_CAPS];
uint8_t   capCount       = 0;

// Persistent occluded obstacle memory across bin-side scans (H5)
CapTarget knownBoardCaps[MAX_BATCH_CAPS];
uint8_t   knownBoardCount = 0;
CapTarget obstaclePool[MAX_BATCH_CAPS];

uint16_t  currentBatchId = 1;
float     H[9]           = {0};
float     camCenterBoardX = BOARD_SIZE_MM * 0.5f;
float     camCenterBoardY = BOARD_SIZE_MM * 0.5f;
bool      homographyOk   = false;
bool      megaFaulted    = false;
bool      megaUnhomed    = false;

// Framed 5-byte CRC16 Mega control link state (0x5C Host->Mega, 0x5D Mega->Host)
uint8_t   megaTxSeq      = 0;
uint8_t   megaRxBuf[16];
uint8_t   megaRxLen      = 0;

RetryZone retryZones[MAX_RETRY_RECORDS];
uint8_t   retryZoneCount = 0;
String    usbCmdBuf      = "";
uint32_t  rearmBtnLowMs  = 0;
bool      rearmBtnArmed  = true;

// External Sorting Bin Coordinates (mm)
const float BIN_X_MM[5] = { 0.0f, 355.0f, 355.0f, 355.0f, 355.0f };
const float BIN_Y_MM[5] = { 0.0f,  55.0f, 130.0f, 205.0f, 280.0f };

enum BatchExecResult : uint8_t {
  EXEC_COMPLETE,
  EXEC_FAULT_HALT,
  EXEC_TIMEOUT,
  EXEC_CAPTURE_FAULT
};

// Solve 3x3 planar homography H (h8 = 1) from 4 fiducial point pairs using
// 8x8 Gaussian elimination with partial pivoting (rejects invalid quad geometry or singular matrix).
bool computeHomography4Pt(const float srcPx[4][2], const float dstMm[4][2], float outH[9]) {
  // 0. Validate finite bounds, strict convexity, clockwise winding, and TL->TR->BR->BL order
  double signedArea2 = 0.0;
  for (int i = 0; i < 4; i++) {
    double u = srcPx[i][0], v = srcPx[i][1];
    if (!isfinite(u) || !isfinite(v)) return false;
    if (u < 0.0 || u >= (double)FRAME_WIDTH || v < 0.0 || v >= (double)FRAME_HEIGHT) return false;
    int j = (i + 1) % 4;
    int k = (i + 2) % 4;
    double e1x = srcPx[j][0] - u;
    double e1y = srcPx[j][1] - v;
    double e2x = srcPx[k][0] - srcPx[j][0];
    double e2y = srcPx[k][1] - srcPx[j][1];
    double edgeLen = hypot(e1x, e1y);
    if (edgeLen < 20.0) return false;
    // In image coords (+u right, +v down), clockwise TL->TR->BR->BL yields positive cross products
    if ((e1x * e2y - e1y * e2x) <= 0.0) return false;
    signedArea2 += (u * srcPx[j][1] - srcPx[j][0] * v);
  }
  if ((0.5 * signedArea2) < 1000.0) return false;
  if (!(srcPx[0][0] < srcPx[1][0] && srcPx[3][0] < srcPx[2][0] &&
        srcPx[0][1] < srcPx[3][1] && srcPx[1][1] < srcPx[2][1])) {
    return false;
  }

  double A[8][9];
  for (int i = 0; i < 4; i++) {
    double u = srcPx[i][0], v = srcPx[i][1];
    double x = dstMm[i][0], y = dstMm[i][1];

    A[2 * i][0] = u;  A[2 * i][1] = v;  A[2 * i][2] = 1.0;
    A[2 * i][3] = 0;  A[2 * i][4] = 0;  A[2 * i][5] = 0;
    A[2 * i][6] = -u * x; A[2 * i][7] = -v * x; A[2 * i][8] = x;

    A[2 * i + 1][0] = 0;  A[2 * i + 1][1] = 0;  A[2 * i + 1][2] = 0;
    A[2 * i + 1][3] = u;  A[2 * i + 1][4] = v;  A[2 * i + 1][5] = 1.0;
    A[2 * i + 1][6] = -u * y; A[2 * i + 1][7] = -v * y; A[2 * i + 1][8] = y;
  }

  for (int col = 0; col < 8; col++) {
    int pivot = col;
    double maxVal = fabs(A[col][col]);
    for (int row = col + 1; row < 8; row++) {
      double v = fabs(A[row][col]);
      if (v > maxVal) {
        maxVal = v;
        pivot = row;
      }
    }
    if (maxVal < 1e-10) return false;
    if (pivot != col) {
      for (int c = col; c < 9; c++) {
        double tmp = A[col][c];
        A[col][c] = A[pivot][c];
        A[pivot][c] = tmp;
      }
    }
    double div = A[col][col];
    for (int c = col; c < 9; c++) A[col][c] /= div;
    for (int row = 0; row < 8; row++) {
      if (row == col) continue;
      double factor = A[row][col];
      for (int c = col; c < 9; c++) A[row][c] -= factor * A[col][c];
    }
  }

  for (int i = 0; i < 8; i++) {
    if (!isfinite(A[i][8])) return false;
    outH[i] = (float)A[i][8];
  }
  outH[8] = 1.0f;
  return true;
}

void clearMegaRxBuffer() {
  while (Serial1.available() > 0) Serial1.read();
  megaRxLen = 0;
}

void sendMegaCtrlCmd(uint8_t opcode, bool flushRx = false) {
  if (flushRx) clearMegaRxBuffer();
  ControlFrame f = makeControlFrame(PROTOCOL_CTRL_H2M_MAGIC, opcode, ++megaTxSeq);
  Serial1.write((const uint8_t *)&f, sizeof(ControlFrame));
  Serial1.flush();
}

// Non-blocking CRC16-verified 5B Mega->Host (0x5D) reply extractor with 1-byte resync.
bool pollMegaCtrlReply(uint8_t *outOpcode) {
  while (Serial1.available() > 0 && megaRxLen < sizeof(megaRxBuf)) {
    megaRxBuf[megaRxLen++] = (uint8_t)Serial1.read();
  }
  while (megaRxLen > 0) {
    if (megaRxBuf[0] != PROTOCOL_CTRL_M2H_MAGIC) {
      memmove(megaRxBuf, megaRxBuf + 1, --megaRxLen);
      continue;
    }
    if (megaRxLen < sizeof(ControlFrame)) {
      return false;
    }
    ControlFrame f;
    memcpy(&f, megaRxBuf, sizeof(ControlFrame));
    if (verifyControlFrame(f, PROTOCOL_CTRL_M2H_MAGIC)) {
      *outOpcode = f.opcode;
      megaRxLen -= sizeof(ControlFrame);
      if (megaRxLen > 0) {
        memmove(megaRxBuf, megaRxBuf + sizeof(ControlFrame), megaRxLen);
      }
      return true;
    }
    // CRC16 mismatch -> discard 1 byte and resync
    memmove(megaRxBuf, megaRxBuf + 1, --megaRxLen);
  }
  return false;
}

bool isMegaFaultReply(uint8_t resp) {
  return (resp == CMD_RECOVERY_HALT || resp == CMD_HARD_FAULT ||
          resp == CMD_STATUS_FAULT || resp == CMD_STATUS_UNCONFIGURED);
}

void serviceMegaLinkDuringStream(MegaLinkFlags *flags) {
  if (!flags || !flags->active) return;
  uint32_t now = millis();
  if (now - flags->lastPingMs >= HEARTBEAT_INTERVAL_MS) {
    sendMegaCtrlCmd(CMD_HEARTBEAT_PING);
    flags->lastPingMs = now;
  }
  uint8_t resp = 0;
  while (pollMegaCtrlReply(&resp)) {
    if (resp == CMD_CAP_PROGRESS) {
      flags->gotProgress = true;
    } else if (resp == CMD_AWAIT_NEXT) {
      flags->gotAwaitNext = true;
    } else if (resp == CMD_STATUS_UNHOMED) {
      megaUnhomed = true;
      flags->gotFault = true;
    } else if (isMegaFaultReply(resp)) {
      flags->gotFault = true;
      megaFaulted = true;
    }
  }
}

bool readBytesWithTimeout(
  HardwareSerial &port,
  uint8_t *dest,
  uint32_t len,
  uint32_t timeoutMs,
  MegaLinkFlags *linkFlags = nullptr
) {
  uint32_t startMs = millis();
  uint32_t idx = 0;
  while (idx < len) {
    serviceMegaLinkDuringStream(linkFlags);
    if (linkFlags && linkFlags->gotFault) return false;
    if (port.available() > 0) {
      dest[idx++] = (uint8_t)port.read();
    } else if (millis() - startMs > timeoutMs) {
      return false;
    }
  }
  return true;
}

bool waitForMegaReady(uint32_t timeoutMs) {
  uint32_t startMs = millis();
  uint32_t lastPollMs = 0;
  while (timeoutMs == 0 || (millis() - startMs < timeoutMs)) {
    if (lastPollMs == 0 || (millis() - lastPollMs >= READY_POLL_INTERVAL_MS)) {
      sendMegaCtrlCmd(CMD_QUERY_STATUS, true);
      lastPollMs = millis();
    }
    uint8_t resp = 0;
    while (pollMegaCtrlReply(&resp)) {
      if (resp == CMD_STATUS_READY) {
        megaFaulted = false;
        megaUnhomed = false;
        return true;
      }
      if (resp == CMD_STATUS_UNHOMED) {
        megaUnhomed = true;
        Serial.println(F("[TEENSY] Mega in STATE_UNHOMED (actuators disabled). Turn 12V ON & send 'REARM'."));
        return false;
      }
      if (resp == CMD_STATUS_UNCONFIGURED) {
        megaFaulted = true;
        Serial.println(F("[TEENSY] Mega reports MEGA_CALIBRATION_VERIFIED=0; complete bench calibration first."));
        return false;
      }
      if (isMegaFaultReply(resp)) {
        megaFaulted = true;
        Serial.println(F("[TEENSY] Mega reports FAULT/HALT; motion inhibited until operator re-arm."));
        return false;
      }
    }
    delay(10);
  }
  return false;
}

bool receiveFrameWithHeartbeat(uint8_t *buf, uint32_t expectedBytes, MegaLinkFlags *linkFlags) {
  uint32_t startMs = millis();
  uint8_t prev = 0;
  bool synced = false;
  while (millis() - startMs < 2500) {
    serviceMegaLinkDuringStream(linkFlags);
    if (linkFlags && linkFlags->gotFault) return false;
    if (Serial2.available() > 0) {
      uint8_t b = (uint8_t)Serial2.read();
      if (prev == FRAME_SYNC_BYTE_1 && b == FRAME_SYNC_BYTE_2) {
        synced = true;
        break;
      }
      prev = b;
    }
  }
  if (!synced) return false;

  uint8_t lenBytes[4];
  if (!readBytesWithTimeout(Serial2, lenBytes, 4, 500, linkFlags)) return false;
  uint32_t frameLen = ((uint32_t)lenBytes[0] << 24) |
                      ((uint32_t)lenBytes[1] << 16) |
                      ((uint32_t)lenBytes[2] << 8)  |
                      ((uint32_t)lenBytes[3]);
  if (frameLen != expectedBytes) return false;

  // Read full RGB565 payload (153,600 B @ 921,600 baud ~ 1.67 s) while heartbeating Mega!
  if (!readBytesWithTimeout(Serial2, buf, expectedBytes, 3000, linkFlags)) return false;

  uint8_t crcBytes[2];
  if (!readBytesWithTimeout(Serial2, crcBytes, 2, 500, linkFlags)) return false;
  uint16_t rxCrc = ((uint16_t)crcBytes[0] << 8) | crcBytes[1];
  return (computeCRC16(buf, expectedBytes) == rxCrc);
}

uint8_t classifyRgb565Pixel(uint16_t pixel) {
  uint8_t r = (uint8_t)(((pixel >> 11) & 0x1F) * 255 / 31);
  uint8_t g = (uint8_t)(((pixel >> 5)  & 0x3F) * 255 / 63);
  uint8_t b = (uint8_t)((pixel & 0x1F) * 255 / 31);

  uint8_t cmax = max(r, max(g, b));
  uint8_t cmin = min(r, min(g, b));
  uint8_t delta = cmax - cmin;

  if (cmax < 60 || delta == 0) return COLOR_NONE;
  uint8_t s = (uint8_t)(((uint16_t)delta * 255) / cmax);
  if (s < 70) return COLOR_NONE;

  // Compute Hue in [0..180] matching OpenCV convention
  int16_t h = 0;
  if (cmax == r) {
    h = (30 * (int16_t)(g - b)) / delta;
  } else if (cmax == g) {
    h = 60 + (30 * (int16_t)(b - r)) / delta;
  } else {
    h = 120 + (30 * (int16_t)(r - g)) / delta;
  }
  if (h < 0) h += 180;

  if ((h < 10 || h > 168) && s > 95)  return COLOR_RED;
  if (h >= 18 && h <= 35  && s > 95)  return COLOR_YELLOW;
  if (h >= 38 && h <= 85  && s > 75)  return COLOR_GREEN;
  if (h >= 98 && h <= 132 && s > 85)  return COLOR_BLUE;
  return COLOR_NONE;
}

void cleanColorMask3x3() {
  // Pass 1: Speckle removal & glare-hole fill (3x3 majority + 5-neighbor close)
  memset(colorMask, COLOR_NONE, FRAME_PIXELS);
  for (uint16_t y = 1; y < FRAME_HEIGHT - 1; y++) {
    for (uint16_t x = 1; x < FRAME_WIDTH - 1; x++) {
      uint32_t idx = (uint32_t)y * FRAME_WIDTH + x;
      uint8_t center = rawMask[idx];
      uint8_t counts[5] = {0, 0, 0, 0, 0};
      for (int8_t dy = -1; dy <= 1; dy++) {
        for (int8_t dx = -1; dx <= 1; dx++) {
          uint8_t c = rawMask[(uint32_t)(y + dy) * FRAME_WIDTH + (x + dx)];
          if (c <= 4) counts[c]++;
        }
      }
      if (center != COLOR_NONE && counts[center] >= 4) {
        colorMask[idx] = center;
      } else if (center == COLOR_NONE) {
        for (uint8_t col = 1; col <= 4; col++) {
          if (counts[col] >= 5) {
            colorMask[idx] = col;
            break;
          }
        }
      }
    }
  }
}

void updateOpticalCenterBoardMm() {
  // Project true image center (FRAME_WIDTH/2, FRAME_HEIGHT/2) through H instead of assuming (150, 150) (H6)
  float u = FRAME_WIDTH * 0.5f;
  float v = FRAME_HEIGHT * 0.5f;
  float w = H[6] * u + H[7] * v + H[8];
  if (fabsf(w) > 1e-6f) {
    float bx = (H[0] * u + H[1] * v + H[2]) / w;
    float by = (H[3] * u + H[4] * v + H[5]) / w;
    if (isfinite(bx) && isfinite(by) && bx >= -50.0f && bx <= 350.0f && by >= -50.0f && by <= 350.0f) {
      camCenterBoardX = bx;
      camCenterBoardY = by;
      return;
    }
  }
  camCenterBoardX = BOARD_SIZE_MM * 0.5f;
  camCenterBoardY = BOARD_SIZE_MM * 0.5f;
}

void applyParallaxCorrection(float *x_mm, float *y_mm) {
  if (CAMERA_HEIGHT_MM > CAP_HEIGHT_MM && CAP_HEIGHT_MM > 0.0f) {
    float scale = 1.0f - (CAP_HEIGHT_MM / CAMERA_HEIGHT_MM);
    *x_mm = camCenterBoardX + (*x_mm - camCenterBoardX) * scale;
    *y_mm = camCenterBoardY + (*y_mm - camCenterBoardY) * scale;
  }
}

bool transformToMillimeters(CapTarget *cap) {
  float u = (float)cap->pixelX;
  float v = (float)cap->pixelY;
  float w = H[6] * u + H[7] * v + H[8];
  if (fabsf(w) < 1e-6f) return false;
  cap->boardX_mm = (H[0] * u + H[1] * v + H[2]) / w;
  cap->boardY_mm = (H[3] * u + H[4] * v + H[5]) / w;
  if (!isfinite(cap->boardX_mm) || !isfinite(cap->boardY_mm)) return false;
  applyParallaxCorrection(&cap->boardX_mm, &cap->boardY_mm);
  return true;
}

bool isInSafePickBounds(float x_mm, float y_mm) {
  return (x_mm >= SAFE_PICK_MIN_X_MM && x_mm <= SAFE_PICK_MAX_X_MM &&
          y_mm >= SAFE_PICK_MIN_Y_MM && y_mm <= SAFE_PICK_MAX_Y_MM);
}

void tryAddDetectedCandidate(
  uint8_t targetColor,
  uint16_t u,
  uint16_t v,
  uint32_t estArea,
  bool hasOccludedY,
  float occludedY_mm,
  CapTarget *outCaps,
  uint8_t *outCount
) {
  if (*outCount >= MAX_BATCH_CAPS) return;
  CapTarget cap;
  cap.capId       = *outCount + 1;
  cap.color       = targetColor;
  cap.pixelX      = u;
  cap.pixelY      = v;
  cap.targetBinId = targetColor;

  if (!transformToMillimeters(&cap)) return;
  if (cap.boardX_mm < 0.0f || cap.boardX_mm > BOARD_SIZE_MM ||
      cap.boardY_mm < 0.0f || cap.boardY_mm > BOARD_SIZE_MM) {
    return;
  }
  if (hasOccludedY && BRIDGE_OCCLUSION_HALF_MM > 0.0f &&
      fabsf(cap.boardY_mm - occludedY_mm) <= BRIDGE_OCCLUSION_HALF_MM) {
    return;
  }

  outCaps[*outCount]       = cap;
  detectedAreas[*outCount] = estArea;
  detectedSafe[*outCount]  = isInSafePickBounds(cap.boardX_mm, cap.boardY_mm);
  (*outCount)++;
}

// Two-pass chamfer distance peak splitter for touching same-color cap clusters on QVGA
void splitMergedSameColorBlob(
  uint8_t targetColor,
  uint16_t minX, uint16_t minY, uint16_t maxX, uint16_t maxY,
  bool hasOccludedY, float occludedY_mm,
  CapTarget *outCaps, uint8_t *outCount
) {
  uint16_t roiW = (maxX - minX) + 3;
  uint16_t roiH = (maxY - minY) + 3;
  if (roiW > SPLIT_ROI_MAX || roiH > SPLIT_ROI_MAX) return;

  for (uint16_t ry = 0; ry < roiH; ry++) {
    for (uint16_t rx = 0; rx < roiW; rx++) {
      int16_t fx = (int16_t)minX - 1 + (int16_t)rx;
      int16_t fy = (int16_t)minY - 1 + (int16_t)ry;
      bool inside = false;
      if (fx >= 0 && fx < FRAME_WIDTH && fy >= 0 && fy < FRAME_HEIGHT) {
        inside = ((colorMask[(uint32_t)fy * FRAME_WIDTH + fx] & 0x7F) == targetColor);
      }
      splitDistMap[ry * roiW + rx] = inside ? 255 : 0;
    }
  }

  // Forward pass (3x3 chessboard chamfer)
  for (uint16_t ry = 1; ry < roiH - 1; ry++) {
    for (uint16_t rx = 1; rx < roiW - 1; rx++) {
      uint8_t v = splitDistMap[ry * roiW + rx];
      if (v == 0) continue;
      uint8_t mn = min(splitDistMap[(ry - 1) * roiW + rx], splitDistMap[ry * roiW + (rx - 1)]);
      mn = min(mn, splitDistMap[(ry - 1) * roiW + (rx - 1)]);
      mn = min(mn, splitDistMap[(ry - 1) * roiW + (rx + 1)]);
      splitDistMap[ry * roiW + rx] = (mn < 254) ? (mn + 1) : 254;
    }
  }
  // Backward pass
  for (int16_t ry = (int16_t)roiH - 2; ry >= 1; ry--) {
    for (int16_t rx = (int16_t)roiW - 2; rx >= 1; rx--) {
      uint8_t v = splitDistMap[ry * roiW + rx];
      if (v == 0) continue;
      uint8_t mn = min(splitDistMap[(ry + 1) * roiW + rx], splitDistMap[ry * roiW + (rx + 1)]);
      mn = min(mn, splitDistMap[(ry + 1) * roiW + (rx + 1)]);
      mn = min(mn, splitDistMap[(ry + 1) * roiW + (rx - 1)]);
      uint8_t cand = (mn < 254) ? (mn + 1) : 254;
      if (cand < v) splitDistMap[ry * roiW + rx] = cand;
    }
  }

  // Local peaks (radius >= 6 px on 320x240 ~ 6+ mm) -> NMS deduplicates merged caps
  for (uint16_t ry = 3; ry < roiH - 3; ry++) {
    for (uint16_t rx = 3; rx < roiW - 3; rx++) {
      uint8_t val = splitDistMap[ry * roiW + rx];
      if (val < 6) continue;
      bool isPeak = true;
      for (int8_t dy = -3; dy <= 3 && isPeak; dy++) {
        for (int8_t dx = -3; dx <= 3; dx++) {
          uint8_t nb = splitDistMap[(ry + dy) * roiW + (rx + dx)];
          if (nb > val || (nb == val && (dy < 0 || (dy == 0 && dx < 0)))) {
            isPeak = false;
            break;
          }
        }
      }
      if (isPeak) {
        uint16_t u = (uint16_t)((int16_t)minX - 1 + (int16_t)rx);
        uint16_t v = (uint16_t)((int16_t)minY - 1 + (int16_t)ry);
        uint32_t estArea = (uint32_t)(3.14159f * (float)val * (float)val);
        tryAddDetectedCandidate(targetColor, u, v, estArea, hasOccludedY, occludedY_mm, outCaps, outCount);
      }
    }
  }
}

// Greedy spatial NMS sorted strictly by descending contour area so metadata & areas
// stay synchronized and a smaller overlapping blob can never overwrite a larger one.
void deduplicateTargetsNMS(CapTarget *caps, uint32_t *areas, bool *safeFlags, uint8_t *count) {
  uint8_t n = *count;
  if (n <= 1) return;

  for (uint8_t i = 1; i < n; i++) {
    CapTarget keyCap  = caps[i];
    uint32_t  keyArea = areas[i];
    bool      keySafe = safeFlags[i];
    int16_t j = (int16_t)i - 1;
    while (j >= 0 && areas[j] < keyArea) {
      caps[j + 1]      = caps[j];
      areas[j + 1]     = areas[j];
      safeFlags[j + 1] = safeFlags[j];
      j--;
    }
    caps[j + 1]      = keyCap;
    areas[j + 1]     = keyArea;
    safeFlags[j + 1] = keySafe;
  }

  uint8_t kept = 0;
  for (uint8_t i = 0; i < n; i++) {
    bool overlap = false;
    for (uint8_t k = 0; k < kept; k++) {
      float dist = hypotf(caps[i].boardX_mm - caps[k].boardX_mm,
                          caps[i].boardY_mm - caps[k].boardY_mm);
      if (dist < MIN_CAP_SEP_MM) {
        overlap = true;
        break;
      }
    }
    if (!overlap) {
      caps[kept]       = caps[i];
      areas[kept]      = areas[i];
      safeFlags[kept]  = safeFlags[i];
      caps[kept].capId = kept + 1;
      kept++;
    }
  }
  *count = kept;
}

void segmentCapsHSV(
  const uint8_t *frameBuf,
  CapTarget *outCaps,
  uint8_t *outCount,
  bool hasOccludedY = false,
  float occludedY_mm = 0.0f
) {
  *outCount = 0;
  if (!homographyOk) return;

  for (uint32_t i = 0; i < FRAME_PIXELS; i++) {
    uint16_t px = ((uint16_t)frameBuf[i * 2] << 8) | frameBuf[i * 2 + 1];
    rawMask[i] = classifyRgb565Pixel(px);
  }

  cleanColorMask3x3();

  const int8_t dx[4] = { 1, -1, 0, 0 };
  const int8_t dy[4] = { 0, 0, 1, -1 };

  for (uint16_t y = 2; y < FRAME_HEIGHT - 2; y++) {
    for (uint16_t x = 2; x < FRAME_WIDTH - 2; x++) {
      uint32_t seedIdx = (uint32_t)y * FRAME_WIDTH + x;
      uint8_t targetColor = colorMask[seedIdx];
      if (targetColor == COLOR_NONE || (targetColor & 0x80)) continue;

      uint32_t area = 0, perimeter = 0, sumX = 0, sumY = 0;
      uint16_t minX = x, maxX = x, minY = y, maxY = y;
      uint16_t qHead = 0, qTail = 0;
      bool componentOverflow = false;

      colorMask[seedIdx] |= 0x80;
      bfsQueue[qTail++] = seedIdx;

      while (qHead != qTail) {
        uint32_t curr = bfsQueue[qHead++];
        qHead &= (BFS_QUEUE_SIZE - 1);
        uint16_t cx = (uint16_t)(curr % FRAME_WIDTH);
        uint16_t cy = (uint16_t)(curr / FRAME_WIDTH);

        area++;
        sumX += cx;
        sumY += cy;
        if (cx < minX) minX = cx;
        if (cx > maxX) maxX = cx;
        if (cy < minY) minY = cy;
        if (cy > maxY) maxY = cy;
        bool isBoundary = false;

        for (uint8_t d = 0; d < 4; d++) {
          int16_t nx = (int16_t)cx + dx[d];
          int16_t ny = (int16_t)cy + dy[d];
          if (nx < 0 || nx >= FRAME_WIDTH || ny < 0 || ny >= FRAME_HEIGHT) {
            isBoundary = true;
            continue;
          }
          uint32_t nIdx = (uint32_t)ny * FRAME_WIDTH + nx;
          uint8_t nCol = colorMask[nIdx];
          if ((nCol & 0x7F) != targetColor) {
            isBoundary = true;
          } else if (!(nCol & 0x80)) {
            uint16_t nextTail = (qTail + 1) & (BFS_QUEUE_SIZE - 1);
            if (nextTail == qHead) {
              componentOverflow = true;
            } else {
              colorMask[nIdx] |= 0x80;
              bfsQueue[qTail] = nIdx;
              qTail = nextTail;
            }
          }
        }
        if (isBoundary) perimeter++;
      }

      if (componentOverflow) {
        Serial.println(F("[TEENSY WARN] BFS queue overflow; rejecting corrupted component."));
        continue;
      }

      if (area >= 220 && perimeter > 0 && *outCount < MAX_BATCH_CAPS) {
        float circularity = (4.0f * 3.1415926f * (float)area) / ((float)perimeter * (float)perimeter);
        if (area <= 1800 && circularity >= 0.70f) {
          tryAddDetectedCandidate(
            targetColor,
            (uint16_t)(sumX / area),
            (uint16_t)(sumY / area),
            area,
            hasOccludedY, occludedY_mm,
            outCaps, outCount
          );
        } else {
          // Oversized merged same-color cluster or glare-distorted blob -> chamfer peak split
          splitMergedSameColorBlob(
            targetColor, minX, minY, maxX, maxY,
            hasOccludedY, occludedY_mm,
            outCaps, outCount
          );
        }
      }
    }
  }

  deduplicateTargetsNMS(outCaps, detectedAreas, detectedSafe, outCount);
}

bool circleIntersectsRect(float cx, float cy, float r, float x0, float y0, float x1, float y1) {
  float nx = constrain(cx, x0, x1);
  float ny = constrain(cy, y0, y1);
  float dx = cx - nx;
  float dy = cy - ny;
  return (dx * dx + dy * dy) < (r * r);
}

uint8_t countJawCollisions(
  const CapTarget &target,
  const CapTarget *obstacles,
  uint8_t obsCount,
  float *outMinDist
) {
  float tx = target.boardX_mm;
  float ty = target.boardY_mm;
  float rCheck = CAP_RADIUS_MAX_MM + JAW_CLEARANCE_PAD_MM; // 16.0 + 1.5 = 17.5 mm (Ø32 mm worst-case)
  bool negBlocked = false, posBlocked = false;
  float minDist = 1e9f;

  for (uint8_t j = 0; j < obsCount; j++) {
    float ox = obstacles[j].boardX_mm;
    float oy = obstacles[j].boardY_mm;
    float d = hypotf(ox - tx, oy - ty);
    if (d < 1e-3f) continue;
    if (d < minDist) minDist = d;

#if GRIPPER_JAW_AXIS_X
    if (!negBlocked && circleIntersectsRect(ox, oy, rCheck,
        tx - JAW_OUTER_HALF_MM, ty - JAW_WIDTH_HALF_MM,
        tx - JAW_INNER_HALF_MM, ty + JAW_WIDTH_HALF_MM)) {
      negBlocked = true;
    }
    if (!posBlocked && circleIntersectsRect(ox, oy, rCheck,
        tx + JAW_INNER_HALF_MM, ty - JAW_WIDTH_HALF_MM,
        tx + JAW_OUTER_HALF_MM, ty + JAW_WIDTH_HALF_MM)) {
      posBlocked = true;
    }
#else
    if (!negBlocked && circleIntersectsRect(ox, oy, rCheck,
        tx - JAW_WIDTH_HALF_MM, ty - JAW_OUTER_HALF_MM,
        tx + JAW_WIDTH_HALF_MM, ty - JAW_INNER_HALF_MM)) {
      negBlocked = true;
    }
    if (!posBlocked && circleIntersectsRect(ox, oy, rCheck,
        tx - JAW_WIDTH_HALF_MM, ty + JAW_INNER_HALF_MM,
        tx + JAW_WIDTH_HALF_MM, ty + JAW_OUTER_HALF_MM)) {
      posBlocked = true;
    }
#endif
  }

  *outMinDist = minDist;
  return (uint8_t)(negBlocked ? 1 : 0) + (uint8_t)(posBlocked ? 1 : 0);
}

// Combines freshly visible caps with previously observed caps hidden beneath the
// Y-bridge occlusion strip so outer hidden caps remain physical jaw obstacles (H5).
uint8_t buildObstaclePoolWithGhosts(
  const CapTarget *freshCaps,
  uint8_t freshCount,
  bool hasOccludedY,
  float occludedBoardY,
  const CapTarget *excludeTarget,
  CapTarget *outPool,
  uint8_t *outGhostCount
) {
  uint8_t total = 0;
  uint8_t ghosts = 0;
  for (uint8_t i = 0; i < freshCount && total < MAX_BATCH_CAPS; i++) {
    outPool[total++] = freshCaps[i];
  }
  if (hasOccludedY && BRIDGE_OCCLUSION_HALF_MM > 0.0f) {
    for (uint8_t i = 0; i < knownBoardCount && total < MAX_BATCH_CAPS; i++) {
      if (fabsf(knownBoardCaps[i].boardY_mm - occludedBoardY) > BRIDGE_OCCLUSION_HALF_MM) {
        continue;
      }
      if (excludeTarget != nullptr &&
          knownBoardCaps[i].color == excludeTarget->color &&
          hypotf(knownBoardCaps[i].boardX_mm - excludeTarget->boardX_mm,
                 knownBoardCaps[i].boardY_mm - excludeTarget->boardY_mm) <= MISSED_PICK_RADIUS_MM) {
        continue;
      }
      outPool[total++] = knownBoardCaps[i];
      ghosts++;
    }
  }
  if (outGhostCount) *outGhostCount = ghosts;
  return total;
}

bool isCapQuarantined(const CapTarget &cap) {
  for (uint8_t i = 0; i < retryZoneCount; i++) {
    if (retryZones[i].quarantined && retryZones[i].color == cap.color &&
        hypotf(cap.boardX_mm - retryZones[i].x_mm, cap.boardY_mm - retryZones[i].y_mm) <= MISSED_PICK_RADIUS_MM) {
      return true;
    }
  }
  return false;
}

bool hasCapRetryPenalty(const CapTarget &cap) {
  for (uint8_t i = 0; i < retryZoneCount; i++) {
    if (!retryZones[i].quarantined && retryZones[i].attempts > 0 && retryZones[i].color == cap.color &&
        hypotf(cap.boardX_mm - retryZones[i].x_mm, cap.boardY_mm - retryZones[i].y_mm) <= MISSED_PICK_RADIUS_MM) {
      return true;
    }
  }
  return false;
}

bool updateRetryState(
  const CapTarget *lastTarget,
  const CapTarget *caps,
  uint8_t count,
  bool hasOccludedY,
  float occludedY_mm,
  bool *outTableExhausted = nullptr
) {
  if (outTableExhausted) *outTableExhausted = false;
  if (!lastTarget) return false;
  if (hasOccludedY && BRIDGE_OCCLUSION_HALF_MM > 0.0f &&
      fabsf(lastTarget->boardY_mm - occludedY_mm) <= BRIDGE_OCCLUSION_HALF_MM) {
    return false;
  }

  bool stillPresent = false;
  for (uint8_t i = 0; i < count; i++) {
    if (caps[i].color == lastTarget->color &&
        hypotf(caps[i].boardX_mm - lastTarget->boardX_mm,
               caps[i].boardY_mm - lastTarget->boardY_mm) <= MISSED_PICK_RADIUS_MM) {
      stillPresent = true;
      break;
    }
  }

  int16_t foundIdx = -1;
  for (uint8_t i = 0; i < retryZoneCount; i++) {
    if (retryZones[i].color == lastTarget->color &&
        hypotf(retryZones[i].x_mm - lastTarget->boardX_mm,
               retryZones[i].y_mm - lastTarget->boardY_mm) <= MISSED_PICK_RADIUS_MM) {
      foundIdx = (int16_t)i;
      break;
    }
  }

  if (foundIdx >= 0 && retryZones[foundIdx].quarantined) {
    return true;
  }

  if (stillPresent) {
    if (foundIdx < 0) {
      if (retryZoneCount < MAX_RETRY_RECORDS) {
        foundIdx = (int16_t)retryZoneCount++;
        retryZones[foundIdx].attempts    = 0;
        retryZones[foundIdx].quarantined = false;
      } else {
        // Recycle any cleared, non-quarantined slot before declaring exhaustion
        for (uint8_t i = 0; i < retryZoneCount; i++) {
          if (!retryZones[i].quarantined && retryZones[i].attempts == 0) {
            foundIdx = (int16_t)i;
            break;
          }
        }
      }
    }
    if (foundIdx < 0) {
      if (outTableExhausted) *outTableExhausted = true;
      Serial.println(F("[TEENSY ERROR] Retry tracking table exhausted; aborting session safely."));
      return false;
    }
    retryZones[foundIdx].x_mm  = lastTarget->boardX_mm;
    retryZones[foundIdx].y_mm  = lastTarget->boardY_mm;
    retryZones[foundIdx].color = lastTarget->color;
    retryZones[foundIdx].attempts++;
    if (retryZones[foundIdx].attempts >= MAX_PICK_RETRIES) {
      retryZones[foundIdx].quarantined = true;
      Serial.println(F("[TEENSY WARN] Stuck/unpickable cap quarantined after 3 failed attempts."));
    }
  } else if (foundIdx >= 0 && !retryZones[foundIdx].quarantined) {
    retryZones[foundIdx].attempts = 0;
  }
  return true;
}

bool selectNextCapClearanceAware(
  const CapTarget *caps,
  const bool *safeFlags,
  uint8_t count,
  const CapTarget *obstacles,
  uint8_t obsCount,
  float curX,
  float curY,
  CapTarget *outSelected,
  uint8_t *outBlockedSides = nullptr
) {
  int16_t bestIdx      = -1;
  uint8_t bestPenalty  = 255;
  uint8_t bestBlocked  = 255;
  float   bestTravel   = 1e9f;
  float   bestMinNeigh = -1.0f;

  for (uint8_t i = 0; i < count; i++) {
    if (!safeFlags[i] || isCapQuarantined(caps[i])) continue;

    uint8_t penalty = hasCapRetryPenalty(caps[i]) ? 1 : 0;
    float minNeigh = 1e9f;
    uint8_t blocked = countJawCollisions(caps[i], obstacles, obsCount, &minNeigh);
    float travel = hypotf(caps[i].boardX_mm - curX, caps[i].boardY_mm - curY);

    bool better = (bestIdx < 0) ||
                  (penalty < bestPenalty) ||
                  (penalty == bestPenalty && blocked < bestBlocked) ||
                  (penalty == bestPenalty && blocked == bestBlocked && travel < bestTravel - 0.5f) ||
                  (penalty == bestPenalty && blocked == bestBlocked &&
                   fabsf(travel - bestTravel) <= 0.5f && minNeigh > bestMinNeigh);
    if (better) {
      bestIdx      = i;
      bestPenalty  = penalty;
      bestBlocked  = blocked;
      bestTravel   = travel;
      bestMinNeigh = minNeigh;
    }
  }

  if (bestIdx < 0) return false;
  *outSelected = caps[bestIdx];
  if (outBlockedSides) *outBlockedSides = bestBlocked;
  return true;
}

bool sendSingleTargetToMega(const CapTarget &cap) {
  uint8_t pkt[18];
  pkt[0] = PROTOCOL_SINGLE_MAGIC;
  memcpy(pkt + 1, &cap, sizeof(CapTarget));
  uint16_t crc = computeCRC16(pkt + 1, sizeof(CapTarget));
  pkt[16] = (uint8_t)(crc & 0xFF);
  pkt[17] = (uint8_t)((crc >> 8) & 0xFF);

  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    clearMegaRxBuffer();
    Serial1.write(pkt, sizeof(pkt));
    Serial1.flush();

    uint32_t waitStart = millis();
    while (millis() - waitStart < 1000) {
      uint8_t resp = 0;
      if (pollMegaCtrlReply(&resp)) {
        if (resp == CMD_BATCH_ACK) return true;
        if (resp == CMD_BATCH_NACK) break;
        if (resp == CMD_STATUS_UNHOMED) {
          megaUnhomed = true;
          return false;
        }
        if (isMegaFaultReply(resp)) {
          megaFaulted = true;
          return false;
        }
      }
    }
    delay(50);
  }
  return false;
}

BatchExecResult awaitMegaOpcodeWithHeartbeat(uint8_t targetOpcode, uint32_t timeoutMs) {
  uint32_t startMs    = millis();
  uint32_t lastPingMs = startMs;
  while (true) {
    uint32_t now = millis();
    if (now - lastPingMs >= HEARTBEAT_INTERVAL_MS) {
      sendMegaCtrlCmd(CMD_HEARTBEAT_PING);
      lastPingMs = now;
    }
    uint8_t resp = 0;
    while (pollMegaCtrlReply(&resp)) {
      if (resp == targetOpcode) return EXEC_COMPLETE;
      if (resp == CMD_STATUS_UNHOMED) {
        megaUnhomed = true;
        return EXEC_FAULT_HALT;
      }
      if (isMegaFaultReply(resp)) {
        megaFaulted = true;
        return EXEC_FAULT_HALT;
      }
    }
    if (now - startMs > timeoutMs) {
      megaFaulted = true;
      return EXEC_TIMEOUT;
    }
    delay(5);
  }
}

bool captureAndSegmentBoard(
  bool hasOccludedY,
  float occludedY_mm,
  MegaLinkFlags *linkFlags
) {
  while (Serial2.available() > 0) Serial2.read();
  Serial2.write(CMD_CAPTURE_FRAME);
  if (!receiveFrameWithHeartbeat(imageBuffer, FRAME_BYTES, linkFlags)) {
    return false;
  }
  segmentCapsHSV(imageBuffer, detectedCaps, &capCount, hasOccludedY, occludedY_mm);
  serviceMegaLinkDuringStream(linkFlags);
  return true;
}

bool captureAndSegmentWithRetry(
  bool hasOccludedY,
  float occludedY_mm,
  MegaLinkFlags *linkFlags,
  uint8_t maxAttempts = 2
) {
  for (uint8_t attempt = 0; attempt < maxAttempts; attempt++) {
    if (captureAndSegmentBoard(hasOccludedY, occludedY_mm, linkFlags)) {
      return true;
    }
    if (linkFlags && linkFlags->gotFault) return false;
    if (attempt + 1 < maxAttempts) {
      serviceMegaLinkDuringStream(linkFlags);
      delay(40);
      serviceMegaLinkDuringStream(linkFlags);
    }
  }
  return false;
}

bool sendRearmToMega() {
  Serial.println(F("[TEENSY] Sending explicit CRC16-framed CMD_REARM_HOME (0x5C/0xB4) to Mega..."));
  sendMegaCtrlCmd(CMD_REARM_HOME, true);
  if (waitForMegaReady(MEGA_REARM_WAIT_MS)) {
    Serial.println(F("[TEENSY] Mega re-armed, homed, and READY."));
    return true;
  }
  Serial.println(F("[TEENSY WARN] Mega did not reach READY after CMD_REARM_HOME (check 12V/E-stop/limits)."));
  return false;
}

bool pollOperatorRearmInput() {
  // 1. USB Serial operator console command: type "REARM" + newline
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      usbCmdBuf.trim();
      bool matched = usbCmdBuf.equalsIgnoreCase(F("REARM"));
      usbCmdBuf = "";
      if (matched) return true;
    } else if (usbCmdBuf.length() < 32) {
      usbCmdBuf += c;
    }
  }

#if ENABLE_V1_REARM_BTN
  // 2. Optional debounced physical panel pushbutton (active-LOW to GND)
  if (digitalRead(PIN_V1_REARM_BTN) == LOW) {
    if (rearmBtnLowMs == 0) {
      rearmBtnLowMs = millis();
    } else if (rearmBtnArmed && (millis() - rearmBtnLowMs >= V1_REARM_BTN_DEBOUNCE_MS)) {
      rearmBtnArmed = false;
      return true;
    }
  } else {
    rearmBtnLowMs = 0;
    rearmBtnArmed = true;
  }
#endif
  return false;
}

BatchExecResult runClosedLoopSortSession() {
  retryZoneCount = 0;
  knownBoardCount = 0;

  // Scan #0: Unobstructed full-board scan while parked at (0, 0)
  // NEVER return EXEC_COMPLETE on camera capture / CRC failure!
  if (!captureAndSegmentWithRetry(false, 0.0f, nullptr, 2)) {
    Serial.println(F("[TEENSY ERROR] Initial Scan #0 capture/CRC failed."));
    return EXEC_CAPTURE_FAULT;
  }
  memcpy(knownBoardCaps, detectedCaps, capCount * sizeof(CapTarget));
  knownBoardCount = capCount;

  CapTarget nextCap;
  if (!selectNextCapClearanceAware(
        detectedCaps, detectedSafe, capCount,
        knownBoardCaps, knownBoardCount, 0.0f, 0.0f, &nextCap)) {
    return EXEC_COMPLETE;
  }

  for (uint16_t cycle = 0; cycle < MAX_SESSION_CYCLES; cycle++) {
    if (!sendSingleTargetToMega(nextCap)) {
      return (megaFaulted || megaUnhomed) ? EXEC_FAULT_HALT : EXEC_TIMEOUT;
    }

    CapTarget lastTarget = nextCap;
    uint8_t binId = constrain(lastTarget.targetBinId, 1, 4);
    float binX = BIN_X_MM[binId];
    float binY = BIN_Y_MM[binId];
    // Convert Mega machine-frame bin pose to board frame using TOOL_OFFSET (H5)
    float binBoardX      = binX - TOOL_OFFSET_X_MM;
    float occludedBoardY = binY - TOOL_OFFSET_Y_MM;

    uint32_t cycleStartMs = millis();
    MegaLinkFlags flags = { true, false, false, false, cycleStartMs };
    bool scannedAtBin = false;
    bool retryEvaluated = false;
    bool retryTableExhausted = false;
    bool hasCandidateNext = false;
    CapTarget candidateNext;

    while (!flags.gotAwaitNext) {
      uint32_t now = millis();
      if (now - flags.lastPingMs >= HEARTBEAT_INTERVAL_MS) {
        sendMegaCtrlCmd(CMD_HEARTBEAT_PING);
        flags.lastPingMs = now;
      }
      uint8_t resp = 0;
      while (pollMegaCtrlReply(&resp)) {
        if (resp == CMD_SCAN_WINDOW_OPEN && !scannedAtBin) {
          // Capture & stream fresh image in parallel with bin drop while heartbeating Mega!
          scannedAtBin = true;
          if (captureAndSegmentWithRetry(true, occludedBoardY, &flags, 2)) {
            retryEvaluated = updateRetryState(
              &lastTarget, detectedCaps, capCount, true, occludedBoardY, &retryTableExhausted
            );
            uint8_t ghostCount = 0;
            uint8_t obsCount = buildObstaclePoolWithGhosts(
              detectedCaps, capCount, true, occludedBoardY, &lastTarget, obstaclePool, &ghostCount
            );
            memcpy(knownBoardCaps, obstaclePool, obsCount * sizeof(CapTarget));
            knownBoardCount = obsCount;

            uint8_t blockedSides = 0;
            hasCandidateNext = selectNextCapClearanceAware(
              detectedCaps, detectedSafe, capCount,
              obstaclePool, obsCount, binBoardX, occludedBoardY, &candidateNext, &blockedSides
            );
            if (hasCandidateNext && blockedSides >= 2 && ghostCount > 0) {
              hasCandidateNext = false; // Park for clear-FOV scan to peel hidden outer caps first
            }
          }
          if (flags.gotFault) return EXEC_FAULT_HALT;
          if (flags.gotAwaitNext) break;
        } else if (resp == CMD_CAP_PROGRESS) {
          flags.gotProgress = true;
          cycleStartMs = millis();
        } else if (resp == CMD_AWAIT_NEXT) {
          flags.gotAwaitNext = true;
          break;
        } else if (resp == CMD_STATUS_UNHOMED) {
          megaUnhomed = true;
          return EXEC_FAULT_HALT;
        } else if (isMegaFaultReply(resp)) {
          megaFaulted = true;
          return EXEC_FAULT_HALT;
        }
      }
      if (!flags.gotAwaitNext && (millis() - cycleStartMs > MAX_SINGLE_CAP_MS)) {
        megaFaulted = true;
        return EXEC_TIMEOUT;
      }
      delay(5);
    }

    if (!scannedAtBin) {
      if (captureAndSegmentWithRetry(true, occludedBoardY, &flags, 2)) {
        retryEvaluated = updateRetryState(
          &lastTarget, detectedCaps, capCount, true, occludedBoardY, &retryTableExhausted
        );
        uint8_t ghostCount = 0;
        uint8_t obsCount = buildObstaclePoolWithGhosts(
          detectedCaps, capCount, true, occludedBoardY, &lastTarget, obstaclePool, &ghostCount
        );
        memcpy(knownBoardCaps, obstaclePool, obsCount * sizeof(CapTarget));
        knownBoardCount = obsCount;

        uint8_t blockedSides = 0;
        hasCandidateNext = selectNextCapClearanceAware(
          detectedCaps, detectedSafe, capCount,
          obstaclePool, obsCount, binBoardX, occludedBoardY, &candidateNext, &blockedSides
        );
        if (hasCandidateNext && blockedSides >= 2 && ghostCount > 0) {
          hasCandidateNext = false;
        }
      }
      if (flags.gotFault) return EXEC_FAULT_HALT;
    }

    if (retryTableExhausted) {
      sendMegaCtrlCmd(CMD_FINISH_SESSION);
      awaitMegaOpcodeWithHeartbeat(CMD_BATCH_COMPLETE, MAX_SINGLE_CAP_MS);
      return EXEC_FAULT_HALT;
    }

    if (hasCandidateNext) {
      nextCap = candidateNext;
      continue;
    }

    // 0 clear graspable caps outside bridge occlusion band -> clear-FOV verification park
    sendMegaCtrlCmd(CMD_PARK_FOR_SCAN);
    BatchExecResult parkRes = awaitMegaOpcodeWithHeartbeat(CMD_AWAIT_NEXT, MAX_SINGLE_CAP_MS);
    if (parkRes != EXEC_COMPLETE) return parkRes;

    MegaLinkFlags verifyFlags = { true, false, false, false, millis() };
    if (captureAndSegmentWithRetry(false, 0.0f, &verifyFlags, 2)) {
      if (verifyFlags.gotFault) return EXEC_FAULT_HALT;
      if (!retryEvaluated) {
        updateRetryState(&lastTarget, detectedCaps, capCount, false, 0.0f, &retryTableExhausted);
        if (retryTableExhausted) {
          sendMegaCtrlCmd(CMD_FINISH_SESSION);
          awaitMegaOpcodeWithHeartbeat(CMD_BATCH_COMPLETE, MAX_SINGLE_CAP_MS);
          return EXEC_FAULT_HALT;
        }
      }
      memcpy(knownBoardCaps, detectedCaps, capCount * sizeof(CapTarget));
      knownBoardCount = capCount;
      if (selectNextCapClearanceAware(
            detectedCaps, detectedSafe, capCount,
            knownBoardCaps, knownBoardCount, 0.0f, 0.0f, &nextCap)) {
        continue;
      }
    } else {
      if (verifyFlags.gotFault) return EXEC_FAULT_HALT;
      // Clear-FOV verification capture failed: park Mega cleanly, but report EXEC_CAPTURE_FAULT!
      Serial.println(F("[TEENSY ERROR] Clear-FOV verification capture failed; parking safely with fault status."));
      sendMegaCtrlCmd(CMD_FINISH_SESSION);
      awaitMegaOpcodeWithHeartbeat(CMD_BATCH_COMPLETE, MAX_SINGLE_CAP_MS);
      return EXEC_CAPTURE_FAULT;
    }

    // Verified empty -> finish cleanly and return Mega to STATE_IDLE
    sendMegaCtrlCmd(CMD_FINISH_SESSION);
    return awaitMegaOpcodeWithHeartbeat(CMD_BATCH_COMPLETE, MAX_SINGLE_CAP_MS);
  }

  sendMegaCtrlCmd(CMD_FINISH_SESSION);
  return awaitMegaOpcodeWithHeartbeat(CMD_BATCH_COMPLETE, MAX_SINGLE_CAP_MS);
}

void setup() {
  Serial.begin(115200);   // USB Debug + Operator "REARM" command console
  Serial1.begin(115200);  // Arduino Mega Link (Bidirectional 3.3V <-> 5V Level Shifter)
  Serial2.addMemoryForRead(serial2RxBuf, sizeof(serial2RxBuf));
  Serial2.begin(921600);  // ESP32-CAM High-Speed Wired Link
  pinMode(LED_BUILTIN, OUTPUT);
#if ENABLE_V1_REARM_BTN
  pinMode(PIN_V1_REARM_BTN, INPUT_PULLUP);
#endif

  homographyOk = computeHomography4Pt(BOARD_FIDUCIALS_PX, BOARD_FIDUCIALS_MM, H);
  if (homographyOk) {
    updateOpticalCenterBoardMm();
  } else {
    Serial.println(F("[TEENSY ERROR] Fiducial homography invalid or singular; motion inhibited."));
  }
#if !V1_CALIBRATION_VERIFIED
  Serial.println(F("[TEENSY FAIL-CLOSED] V1_CALIBRATION_VERIFIED == 0."));
  Serial.println(F("Measure 4 board fiducial corners, CAMERA_HEIGHT_MM, and TOOL_OFFSET_X/Y_MM, then set V1_CALIBRATION_VERIFIED 1."));
#endif

  Serial.println(F("[TEENSY] Querying Mega framed status (Mega boots safe in STATE_UNHOMED; send 'REARM' after 12V ON)..."));
  waitForMegaReady(2000);
}

void loop() {
#if !V1_CALIBRATION_VERIFIED
  delay(1000);
  return;
#endif

  if (!homographyOk || megaFaulted || megaUnhomed) {
    // Allow explicit operator re-arm via USB Serial ("REARM") or optional physical button
    if (homographyOk && (megaFaulted || megaUnhomed) && pollOperatorRearmInput()) {
      sendRearmToMega();
      delay(200);
      return;
    }
    // Also passively observe Mega status in case an external console re-armed Mega
    if (waitForMegaReady(500)) {
      Serial.println(F("[TEENSY] Mega re-armed and READY."));
    }
    delay(200);
    return;
  }

  // Confirm Mega is READY & parked at (0,0) before triggering Scan #0
  if (!waitForMegaReady(2000)) {
    delay(500);
    return;
  }

  digitalWrite(LED_BUILTIN, HIGH);
  BatchExecResult res = runClosedLoopSortSession();
  digitalWrite(LED_BUILTIN, LOW);

  if (res == EXEC_CAPTURE_FAULT) {
    Serial.println(F("[TEENSY WARN] Vision capture fault (ESP32-CAM frame/CRC error); backing off before retry."));
    delay(1000);
    return;
  }
  if (res != EXEC_COMPLETE) {
    Serial.println(F("[TEENSY] Halting closed-loop session. Send 'REARM' over USB Serial (or press re-arm button) once cleared."));
  }
  delay(500);
}
```

---

## Section 7: Complete Verbatim Staged Hardware Bring-Up Firmware & Tools (8 Files)

Upload and run these isolated bench utilities in exact **Stage 1 → Stage 7** order before launching the final autonomous firmware in Section 6.

### 7.1 Stage 1 — Zero-Motion NC Limit Switch & E-Stop Verifier (`mega_01_switches_estop.ino`)

- **Repository Path:** `firmware/bringup/mega_01_switches_estop/mega_01_switches_estop.ino`
- **Target Device / Role:** Arduino Mega 2560 (12V OFF)
- **Length:** 105 lines
- **Upload / Execution Notes:** Upload & open Serial Monitor @ `115200` baud; verify Pins 22, 23, 24, 25 read `LOW` at rest and `HIGH` when triggered/unplugged.

```cpp
// =========================================================================
// Stage 1 Bench Test: Arduino Mega 2560 — Limit Switches & E-Stop Verifier
// Purpose:  Verify all 3 Normally-Closed (NC) limit switches and E-Stop
//           auxiliary contact BEFORE energizing any steppers or servos.
// Safety:   PIN_STEPPER_EN and PIN_SERVO_OE are locked HIGH (disabled).
// Usage:    Upload to Arduino Mega 2560, open Serial Monitor @ 115200 baud.
//           Click each microswitch and press/release E-stop one by one.
// =========================================================================

#define PIN_STEPPER_EN  8   // Locked HIGH (disabled) throughout this test
#define PIN_SERVO_OE    9   // Locked HIGH (disabled) throughout this test
#define PIN_X_HOME     22   // X-Axis NC Limit Switch to GND
#define PIN_Y_HOME     23   // Y-Axis NC Limit Switch to GND
#define PIN_Z_HOME     24   // Z-Axis NC Overtravel/Home Switch to GND
#define PIN_ESTOP      25   // Latching E-Stop Pole 2 NC Aux Contact to GND

bool prevX = false;
bool prevY = false;
bool prevZ = false;
bool prevE = false;
unsigned long lastTableMs = 0;

void printPinStatus(const char *label, uint8_t pin, bool isOpen) {
  Serial.print(label);
  Serial.print(F(" (Pin "));
  Serial.print(pin);
  Serial.print(F("): "));
  if (isOpen) {
    Serial.print(F("HIGH -> OPEN [TRIGGERED / WIRE BROKEN]"));
  } else {
    Serial.print(F("LOW  -> CLOSED [NORMAL / SAFE]"));
  }
  Serial.println();
}

void setup() {
  // Guarantee steppers and servos stay completely disabled
  pinMode(PIN_STEPPER_EN, OUTPUT);
  digitalWrite(PIN_STEPPER_EN, HIGH);
  pinMode(PIN_SERVO_OE, OUTPUT);
  digitalWrite(PIN_SERVO_OE, HIGH);

  pinMode(PIN_X_HOME, INPUT_PULLUP);
  pinMode(PIN_Y_HOME, INPUT_PULLUP);
  pinMode(PIN_Z_HOME, INPUT_PULLUP);
  pinMode(PIN_ESTOP,  INPUT_PULLUP);

  Serial.begin(115200);
  delay(300);
  Serial.println(F("=========================================================="));
  Serial.println(F(" CapSorter Stage 1: NC Limit Switch & E-Stop Bench Test"));
  Serial.println(F(" Steppers & Servos are DISABLED (safe zero-motion test)."));
  Serial.println(F(" Expected at rest (unpressed): ALL FOUR must read LOW."));
  Serial.println(F(" Expected when pressed/unplugged: pin flips to HIGH."));
  Serial.println(F("=========================================================="));

  prevX = (digitalRead(PIN_X_HOME) == HIGH);
  prevY = (digitalRead(PIN_Y_HOME) == HIGH);
  prevZ = (digitalRead(PIN_Z_HOME) == HIGH);
  prevE = (digitalRead(PIN_ESTOP)  == HIGH);
}

void loop() {
  bool curX = (digitalRead(PIN_X_HOME) == HIGH);
  bool curY = (digitalRead(PIN_Y_HOME) == HIGH);
  bool curZ = (digitalRead(PIN_Z_HOME) == HIGH);
  bool curE = (digitalRead(PIN_ESTOP)  == HIGH);

  if (curX != prevX) {
    Serial.print(F("[CHANGE] "));
    printPinStatus("X_HOME", PIN_X_HOME, curX);
    prevX = curX;
  }
  if (curY != prevY) {
    Serial.print(F("[CHANGE] "));
    printPinStatus("Y_HOME", PIN_Y_HOME, curY);
    prevY = curY;
  }
  if (curZ != prevZ) {
    Serial.print(F("[CHANGE] "));
    printPinStatus("Z_HOME", PIN_Z_HOME, curZ);
    prevZ = curZ;
  }
  if (curE != prevE) {
    Serial.print(F("[CHANGE] "));
    printPinStatus("E_STOP", PIN_ESTOP, curE);
    prevE = curE;
  }

  unsigned long now = millis();
  if (now - lastTableMs >= 1000UL) {
    lastTableMs = now;
    Serial.println(F("--- Live Snapshot (1 Hz) ---"));
    printPinStatus("X_HOME", PIN_X_HOME, curX);
    printPinStatus("Y_HOME", PIN_Y_HOME, curY);
    printPinStatus("Z_HOME", PIN_Z_HOME, curZ);
    printPinStatus("E_STOP", PIN_ESTOP, curE);
    if (!curX && !curY && !curZ && !curE) {
      Serial.println(F("[PASS CHECK] All 4 NC circuits CLOSED (ready for Stage 2)."));
    } else {
      Serial.println(F("[ATTENTION] One or more NC inputs are OPEN; check wiring or release switch."));
    }
  }
  delay(20);
}
```

### 7.2 Stage 2 — Interactive PCA9685 Z-Axis & Gripper Calibrator (`mega_02_servo_calibration.ino`)

- **Repository Path:** `firmware/bringup/mega_02_servo_calibration/mega_02_servo_calibration.ino`
- **Target Device / Role:** Arduino Mega 2560 (5V Servo rail ON, Steppers disabled)
- **Length:** 194 lines
- **Upload / Execution Notes:** Upload & open Serial Monitor @ `115200` baud (Newline); dial in and record 6 `PWM_*` `#define` tick values (`PWM_GRIP_HOLD` `< 250 mA` holding current).

```cpp
// =========================================================================
// Stage 2 Bench Test: Arduino Mega 2560 — PCA9685 Z-Axis & Gripper Calibration
// Purpose:  Safely find the exact 12-bit PWM ticks for your MG90S servos
//           WITHOUT energizing XY steppers.
// Wiring:   PCA9685 I2C 0x40 -> SDA=Pin 20, SCL=Pin 21, OE=Pin 9
//           CH0 = Z-Axis Servo, CH1 = Parallel Gripper Servo
//           E-Stop Pole 2 NC Aux Contact -> Pin 25
// Usage:    Upload, open Serial Monitor @ 115200 baud (Newline ending).
//           Type commands:
//             z 180      -> Move Z servo to 180 ticks
//             z+ / z-    -> Nudge Z servo by +5 / -5 ticks
//             g 210      -> Move Gripper servo to 210 ticks
//             g+ / g-    -> Nudge Gripper servo by +5 / -5 ticks
//             mark raised | pick | bin | open | close | hold -> Save tick
//             print      -> Print ready-to-paste #defines for mega_motion.ino
//             off / on   -> Disable / Enable PCA9685 outputs (OE pin)
// Stage 2 Gate (H3):
//   - Measure Branch B 5V servo rail current while gripping an Ø28-32 mm cap.
//   - Verify compliant TPU/spring jaw pads + PWM_GRIP_HOLD keep holding current
//     < 250 mA with no continuous MG90S buzz/stall heating over a 30 s hold.
//   - Verify top-retracted Z microswitch on Pin 24 opens/confirms at PWM_Z_RAISED.
// =========================================================================
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define PIN_STEPPER_EN     8   // Locked HIGH (XY steppers disabled!)
#define PIN_SERVO_OE       9   // Active LOW PCA9685 Output Enable
#define PIN_Z_HOME        24   // Top-retracted Z confirmation switch (NC to GND)
#define PIN_ESTOP         25   // NC E-Stop Aux Contact (HIGH = active)

#define SERVO_Z_CH         0
#define SERVO_GRIPPER_CH   1

// Hard safety clamps to prevent mechanical servo horn binding (50 Hz: ~100..520 ticks)
#define TICK_MIN         100
#define TICK_MAX         520

Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

int curZ = 180;
int curG = 210;
int savedRaised = 180;
int savedPick   = 410;
int savedBin    = 320;
int savedOpen   = 210;
int savedClose  = 385;
int savedHold   = 370;
bool outputsEnabled = false;
String cmdBuf = "";

bool isEstopActive() {
  return digitalRead(PIN_ESTOP) == HIGH;
}

void setOutputsEnabled(bool enable) {
  if (enable && isEstopActive()) {
    Serial.println(F("[BLOCKED] Release physical E-Stop before enabling servos!"));
    outputsEnabled = false;
    digitalWrite(PIN_SERVO_OE, HIGH);
    return;
  }
  outputsEnabled = enable;
  digitalWrite(PIN_SERVO_OE, enable ? LOW : HIGH);
  Serial.println(enable ? F("[OE] PCA9685 outputs ENABLED.") : F("[OE] PCA9685 outputs DISABLED."));
}

void applyZ(int ticks) {
  curZ = constrain(ticks, TICK_MIN, TICK_MAX);
  pca.setPWM(SERVO_Z_CH, 0, (uint16_t)curZ);
  Serial.print(F("[Z_CH0] -> "));
  Serial.print(curZ);
  Serial.print(F(" ticks | Pin24 Z_RETRACT_SW="));
  Serial.println(digitalRead(PIN_Z_HOME) == HIGH ? F("OPEN (RETRACTED)") : F("CLOSED (LOWERED)"));
}

void applyG(int ticks) {
  curG = constrain(ticks, TICK_MIN, TICK_MAX);
  pca.setPWM(SERVO_GRIPPER_CH, 0, (uint16_t)curG);
  Serial.print(F("[GRIP_CH1] -> "));
  Serial.print(curG);
  Serial.println(F(" ticks (check Branch B current < 250 mA on cap!)"));
}

void printDefines() {
  Serial.println(F("\n--- Copy these into firmware/mega_motion/mega_motion.ino ---"));
  Serial.print(F("#define PWM_Z_RAISED      ")); Serial.println(savedRaised);
  Serial.print(F("#define PWM_Z_LOWER_PICK  ")); Serial.println(savedPick);
  Serial.print(F("#define PWM_Z_LOWER_BIN   ")); Serial.println(savedBin);
  Serial.print(F("#define PWM_GRIP_OPEN     ")); Serial.println(savedOpen);
  Serial.print(F("#define PWM_GRIP_CLOSE    ")); Serial.println(savedClose);
  Serial.print(F("#define PWM_GRIP_HOLD     ")); Serial.println(savedHold);
  Serial.println(F("------------------------------------------------------------\n"));
}

void printHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F("  z <100..520>   Set Z servo ticks      | z+ / z-  Nudge +/-5 ticks"));
  Serial.println(F("  g <100..520>   Set Gripper ticks      | g+ / g-  Nudge +/-5 ticks"));
  Serial.println(F("  mark raised | mark pick | mark bin | mark open | mark close | mark hold"));
  Serial.println(F("  print          Print #defines         | on / off Toggle servo OE"));
}

void handleCommand(String line) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  if (line == "help" || line == "?") {
    printHelp();
  } else if (line == "off") {
    setOutputsEnabled(false);
  } else if (line == "on") {
    pca.setPWM(SERVO_Z_CH, 0, (uint16_t)curZ);
    pca.setPWM(SERVO_GRIPPER_CH, 0, (uint16_t)curG);
    setOutputsEnabled(true);
  } else if (line == "z+") {
    applyZ(curZ + 5);
  } else if (line == "z-") {
    applyZ(curZ - 5);
  } else if (line == "g+") {
    applyG(curG + 5);
  } else if (line == "g-") {
    applyG(curG - 5);
  } else if (line.startsWith("z ")) {
    applyZ(line.substring(2).toInt());
  } else if (line.startsWith("g ")) {
    applyG(line.substring(2).toInt());
  } else if (line == "mark raised") {
    savedRaised = curZ; Serial.print(F("[SAVED] PWM_Z_RAISED = ")); Serial.println(savedRaised);
  } else if (line == "mark pick") {
    savedPick = curZ; Serial.print(F("[SAVED] PWM_Z_LOWER_PICK = ")); Serial.println(savedPick);
  } else if (line == "mark bin") {
    savedBin = curZ; Serial.print(F("[SAVED] PWM_Z_LOWER_BIN = ")); Serial.println(savedBin);
  } else if (line == "mark open") {
    savedOpen = curG; Serial.print(F("[SAVED] PWM_GRIP_OPEN = ")); Serial.println(savedOpen);
  } else if (line == "mark close") {
    savedClose = curG; Serial.print(F("[SAVED] PWM_GRIP_CLOSE = ")); Serial.println(savedClose);
  } else if (line == "mark hold") {
    savedHold = curG; Serial.print(F("[SAVED] PWM_GRIP_HOLD = ")); Serial.println(savedHold);
  } else if (line == "print") {
    printDefines();
  } else {
    Serial.print(F("[UNKNOWN] ")); Serial.println(line);
    printHelp();
  }
}

void setup() {
  pinMode(PIN_STEPPER_EN, OUTPUT);
  digitalWrite(PIN_STEPPER_EN, HIGH); // Keep XY steppers disabled!
  pinMode(PIN_SERVO_OE, OUTPUT);
  digitalWrite(PIN_SERVO_OE, HIGH);
  pinMode(PIN_Z_HOME, INPUT_PULLUP);
  pinMode(PIN_ESTOP, INPUT_PULLUP);

  Serial.begin(115200);
  delay(300);

  Wire.begin();
  pca.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);
  pca.setPWMFreq(50);

  // Pre-latch safe initial positions before enabling OE
  pca.setPWM(SERVO_Z_CH, 0, (uint16_t)curZ);
  pca.setPWM(SERVO_GRIPPER_CH, 0, (uint16_t)curG);

  Serial.println(F("=========================================================="));
  Serial.println(F(" CapSorter Stage 2: PCA9685 Servo & Gripper Calibrator"));
  Serial.println(F(" TIP: Remove servo horns on first power-up or start near"));
  Serial.println(F("      mid-stroke, then type 'on' to enable PCA9685 OE."));
  Serial.println(F("=========================================================="));
  printHelp();
}

void loop() {
  // Continuously enforce E-stop safety
  if (outputsEnabled && isEstopActive()) {
    digitalWrite(PIN_SERVO_OE, HIGH);
    outputsEnabled = false;
    Serial.println(F("[E-STOP] Physical E-Stop pressed! PCA9685 outputs DISABLED."));
  }

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      handleCommand(cmdBuf);
      cmdBuf = "";
    } else {
      cmdBuf += c;
    }
  }
}
```

### 7.3 Stage 3 — Stepper Polarity, Bounded Homing, Scale, Offsets & Bins (`mega_03_stepper_homing_test.ino`)

- **Repository Path:** `firmware/bringup/mega_03_stepper_homing_test/mega_03_stepper_homing_test.ino`
- **Target Device / Role:** Arduino Mega 2560 (12V ON, hand on E-Stop)
- **Length:** 494 lines
- **Upload / Execution Notes:** Paste Stage 2 `PWM_*` ticks, upload, verify `-10` direction, test `dis->go->en` safety gate, `home`, measure `loopMaxUs`, `STEPS_PER_MM_X/Y` (`20.0` nominal @ `1/4`), `TOOL_OFFSET_X/Y_MM`, and `BIN_X/Y_MM`.

```cpp
// =========================================================================
// Stage 3 Bench Test: Arduino Mega 2560 — Stepper Polarity, Homing,
//                     STEPS_PER_MM, TOOL_OFFSET & Bin Coordinate Finder
// Purpose:  1. Verify X & Y stepper direction BEFORE first auto-home.
//           2. Test full NC switch homing with broken-wire pre-check.
//           3. Measure true STEPS_PER_MM_X / STEPS_PER_MM_Y with a ruler.
//           4. Jog gripper directly over Board Corner (0,0) -> TOOL_OFFSET.
//           5. Jog gripper over Bins 1..4 centers -> BIN_X_MM / BIN_Y_MM.
// Usage:    Upload, open Serial Monitor @ 115200 baud (Newline ending).
//           Keep one hand on the physical E-Stop during every test!
// =========================================================================
#include <math.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <AccelStepper.h>

#define PIN_X_STEP          2
#define PIN_X_DIR           5
#define PIN_Y_STEP          3
#define PIN_Y_DIR           6
#define PIN_STEPPER_EN      8
#define PIN_SERVO_OE        9
#define PIN_X_HOME         22
#define PIN_Y_HOME         23
#define PIN_Z_HOME         24
#define PIN_ESTOP          25

// Paste your Stage 2 calibrated servo values here before running Stage 3!
#define SERVO_Z_CH          0
#define SERVO_GRIPPER_CH    1
#define PWM_Z_RAISED      180
#define PWM_Z_LOWER_PICK  410
#define PWM_Z_LOWER_BIN   320
#define PWM_GRIP_OPEN     210
#define PWM_GRIP_CLOSE    385
#define PWM_GRIP_HOLD     370
#define Z_LIMIT_IS_OVERTRAVEL 0 // 0 = Top-retracted confirmation switch (default); 1 = over-travel

// Nominal 1/4-microstep scaling (TMC2208 MS1=GND, MS2=VIO + 1/256 MicroPlyer -> 20 steps/mm)
// Keeps dual-axis 70 mm/s moves at 2,800 combined steps/s (< 4,000 AVR ceiling) (H4)
#define STEPS_PER_MM_X          20.0f
#define STEPS_PER_MM_Y          20.0f
#define JOG_SPEED_STEPS        500.0f  // Safe 25 mm/s initial jog speed
#define JOG_ACCEL_STEPS       1500.0f  // 75 mm/s^2 jog accel
#define MAX_SPEED_STEPS       1400.0f  // Full 70 mm/s cruise (use 'fast' to profile AVR loop!)
#define ACCEL_STEPS           3000.0f  // Full 150 mm/s^2 accel
#define HOMING_SPEED           400.0f  // 20 mm/s homing seek speed
#define MAX_TRAVEL_X_MM        370.0f
#define MAX_TRAVEL_Y_MM        300.0f
#define HOMING_SEEK_MARGIN_MM   25.0f
#define MAX_HOMING_SEEK_X_MM   (MAX_TRAVEL_X_MM + HOMING_SEEK_MARGIN_MM) // 395 mm
#define MAX_HOMING_SEEK_Y_MM   (MAX_TRAVEL_Y_MM + HOMING_SEEK_MARGIN_MM) // 325 mm
#define MAX_HOMING_SEEK_X_STEPS ((long)(MAX_HOMING_SEEK_X_MM * STEPS_PER_MM_X))
#define MAX_HOMING_SEEK_Y_STEPS ((long)(MAX_HOMING_SEEK_Y_MM * STEPS_PER_MM_Y))
#define HOMING_TIMEOUT_MS      23000UL // Derived from 395 mm / 20 mm/s (19.75 s) + 3.25 s margin
#define MAX_UNHOMED_JOG_MM      50.0f  // Clamp relative jogs when unhomed so typos cannot crash frame
#define ESTOP_DEBOUNCE_MS        4UL
#define ESTOP_MIN_SAMPLES        2
#define LIMIT_DEBOUNCE_MS        8UL
#define LIMIT_MIN_SAMPLES        3

AccelStepper stepperX(AccelStepper::DRIVER, PIN_X_STEP, PIN_X_DIR);
AccelStepper stepperY(AccelStepper::DRIVER, PIN_Y_STEP, PIN_Y_DIR);
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

bool isHomed = false;
bool faulted = false;
bool steppersEnabled = false;
bool fastMode = false;
String cmdBuf = "";

// Unified timed-debounce state (M8)
unsigned long estopHighSinceMs = 0;
uint8_t       estopHighSamples = 0;
unsigned long limitHighSinceMs = 0;
uint8_t       limitHighSamples = 0;

// AVR Step-Loop Timing Profiler (H4)
bool          moveActive       = false;
unsigned long loopIterCount    = 0;
unsigned long loopSumUs        = 0;
unsigned long loopMaxUs        = 0;

bool isEstopRaw()   { return digitalRead(PIN_ESTOP)  == HIGH; }
bool isXHomeOpen()  { return digitalRead(PIN_X_HOME) == HIGH; }
bool isYHomeOpen()  { return digitalRead(PIN_Y_HOME) == HIGH; }
bool isZSwitchOpen(){ return digitalRead(PIN_Z_HOME) == HIGH; }
bool isZRetractedConfirmed() {
#if Z_LIMIT_IS_OVERTRAVEL
  return !isZSwitchOpen();
#else
  return isZSwitchOpen();
#endif
}

bool pollDebouncedEstop() {
  if (isEstopRaw()) {
    unsigned long now = millis();
    if (estopHighSamples == 0) estopHighSinceMs = now;
    if (estopHighSamples < 255) estopHighSamples++;
    return (estopHighSamples >= ESTOP_MIN_SAMPLES) && ((now - estopHighSinceMs) >= ESTOP_DEBOUNCE_MS);
  }
  estopHighSamples = 0;
  estopHighSinceMs = 0;
  return false;
}

bool pollDebouncedLimitFault() {
#if Z_LIMIT_IS_OVERTRAVEL
  bool trig = isXHomeOpen() || isYHomeOpen() || isZSwitchOpen();
#else
  bool trig = isXHomeOpen() || isYHomeOpen();
#endif
  if (trig) {
    unsigned long now = millis();
    if (limitHighSamples == 0) limitHighSinceMs = now;
    if (limitHighSamples < 255) limitHighSamples++;
    return (limitHighSamples >= LIMIT_MIN_SAMPLES) && ((now - limitHighSinceMs) >= LIMIT_DEBOUNCE_MS);
  }
  limitHighSamples = 0;
  limitHighSinceMs = 0;
  return false;
}

void resetLoopProfiler() {
  loopIterCount = 0;
  loopSumUs     = 0;
  loopMaxUs     = 0;
  moveActive    = true;
}

void printLoopProfilerAndStop() {
  if (!moveActive) return;
  moveActive = false;
  unsigned long avgUs = (loopIterCount > 0) ? (loopSumUs / loopIterCount) : 0;
  Serial.print(F("[PERF] Move done | loopAvgUs=")); Serial.print(avgUs);
  Serial.print(F(" us | loopMaxUs=")); Serial.print(loopMaxUs);
  Serial.print(F(" us | iters=")); Serial.print(loopIterCount);
  Serial.println(F(" (target <= 350 us at 2,800 combined steps/s)"));
}

void emergencyStop(const __FlashStringHelper *msg) {
  stepperX.setSpeed(0.0f);
  stepperY.setSpeed(0.0f);
  stepperX.moveTo(stepperX.currentPosition());
  stepperY.moveTo(stepperY.currentPosition());
  digitalWrite(PIN_STEPPER_EN, HIGH);
  digitalWrite(PIN_SERVO_OE, HIGH);
  steppersEnabled = false;
  isHomed = false;
  faulted = true;
  moveActive = false;
  Serial.print(F("[HALT] "));
  Serial.println(msg);
}

void printPosition() {
  float mx = (float)stepperX.currentPosition() / STEPS_PER_MM_X;
  float my = (float)stepperY.currentPosition() / STEPS_PER_MM_Y;
  Serial.print(F("[POS] Machine X = ")); Serial.print(mx, 2);
  Serial.print(F(" mm (")); Serial.print(stepperX.currentPosition());
  Serial.print(F(" steps) | Y = ")); Serial.print(my, 2);
  Serial.print(F(" mm (")); Serial.print(stepperY.currentPosition());
  Serial.print(F(" steps) | Homed=")); Serial.print(isHomed ? F("YES") : F("NO"));
  Serial.print(F(" | Speed=")); Serial.println(fastMode ? F("FAST(70mm/s)") : F("JOG(25mm/s)"));
}

void runHomeSequence() {
  if (isEstopRaw()) {
    emergencyStop(F("E-Stop active at homing start."));
    return;
  }
  faulted = false;
  estopHighSamples = 0;
  limitHighSamples = 0;
  pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
  pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_OPEN);
  digitalWrite(PIN_SERVO_OE, LOW);
  delay(450);
  if (!isZRetractedConfirmed()) {
    emergencyStop(F("Z top-retract confirmation switch (Pin 24) NOT confirmed after raise!"));
    return;
  }

  digitalWrite(PIN_STEPPER_EN, LOW);
  steppersEnabled = true;

  // Pre-check: back off +10 mm if already resting on a switch
  bool xHigh = isXHomeOpen();
  bool yHigh = isYHomeOpen();
  if (xHigh || yHigh) {
    stepperX.setCurrentPosition(0);
    stepperY.setCurrentPosition(0);
    stepperX.moveTo(xHigh ? lroundf(10.0f * STEPS_PER_MM_X) : 0L);
    stepperY.moveTo(yHigh ? lroundf(10.0f * STEPS_PER_MM_Y) : 0L);
    unsigned long t0 = millis();
    while (stepperX.distanceToGo() != 0 || stepperY.distanceToGo() != 0) {
      if (pollDebouncedEstop()) { emergencyStop(F("E-Stop during backoff")); return; }
      if (millis() - t0 > 3000UL) { emergencyStop(F("Backoff timeout")); return; }
      stepperX.run(); stepperY.run();
    }
    if (isXHomeOpen() || isYHomeOpen()) {
      emergencyStop(F("Switch still open after +10mm backoff (broken NC wire?)"));
      return;
    }
  }

  Serial.println(F("[HOME] Seeking X & Y home switches at 20 mm/s (step- & time-bounded)..."));
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  unsigned long t0 = millis();
  while (!isXHomeOpen() || !isYHomeOpen()) {
    if (pollDebouncedEstop() || !isZRetractedConfirmed()) {
      emergencyStop(F("E-Stop/Z-retract fault during seek"));
      return;
    }
    if (labs(stepperX.currentPosition()) > MAX_HOMING_SEEK_X_STEPS) {
      emergencyStop(F("Homing X seek exceeded 395 mm bound (missing switch or belt slip)"));
      return;
    }
    if (labs(stepperY.currentPosition()) > MAX_HOMING_SEEK_Y_STEPS) {
      emergencyStop(F("Homing Y seek exceeded 325 mm bound (missing switch or belt slip)"));
      return;
    }
    if (millis() - t0 > HOMING_TIMEOUT_MS) { emergencyStop(F("Homing seek timeout (>23s)")); return; }
    if (!isXHomeOpen()) { stepperX.setSpeed(-HOMING_SPEED); stepperX.runSpeed(); }
    if (!isYHomeOpen()) { stepperY.setSpeed(-HOMING_SPEED); stepperY.runSpeed(); }
  }

  // Back off 3.0 mm and verify re-close
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  stepperX.moveTo(lroundf(3.0f * STEPS_PER_MM_X));
  stepperY.moveTo(lroundf(3.0f * STEPS_PER_MM_Y));
  t0 = millis();
  while (stepperX.distanceToGo() != 0 || stepperY.distanceToGo() != 0) {
    if (pollDebouncedEstop()) { emergencyStop(F("E-Stop during release")); return; }
    if (millis() - t0 > 3000UL) { emergencyStop(F("Release backoff timeout")); return; }
    stepperX.run(); stepperY.run();
  }
  if (isXHomeOpen() || isYHomeOpen()) {
    emergencyStop(F("Switch did not re-close after 3 mm release"));
    return;
  }

  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  isHomed = true;
  Serial.println(F("[HOME OK] Gantry homed at machine (0.00, 0.00) mm."));
  printPosition();
}

void printHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F("  en / dis        Enable / Disable stepper coils"));
  Serial.println(F("  x <+/-mm>       Relative X jog (e.g. 'x +10' or 'x -10')"));
  Serial.println(F("  y <+/-mm>       Relative Y jog (e.g. 'y +10' or 'y -10')"));
  Serial.println(F("  home            Run full NC switch homing -> machine (0,0)"));
  Serial.println(F("  go <X> <Y>      Move to absolute machine (X,Y) mm (profiles AVR loop us!)"));
  Serial.println(F("  fast / slow     Toggle 70 mm/s (1400 steps/s) vs 25 mm/s jog profile"));
  Serial.println(F("  zup / zpick / zbin / open / close / hold   Test Z & gripper over a spot"));
  Serial.println(F("  pos             Print current machine (X,Y) mm for recording offsets"));
  Serial.println(F("  stop            Immediate stop"));
}

bool canAcceptMotionCmd() {
  if (isEstopRaw()) {
    emergencyStop(F("Command blocked: physical E-Stop is active."));
    return false;
  }
  if (faulted) {
    Serial.println(F("[BLOCKED] Fault is latched. Clear cause and type 'en' or 'home' to recover."));
    return false;
  }
  if (!steppersEnabled) {
    Serial.println(F("[BLOCKED] Actuators are disabled. Type 'en' (or 'home') first."));
    return false;
  }
  return true;
}

void handleCommand(String line) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  if (line == "help" || line == "?") {
    printHelp();
  } else if (line == "fast") {
    fastMode = true;
    stepperX.setMaxSpeed(MAX_SPEED_STEPS); stepperX.setAcceleration(ACCEL_STEPS);
    stepperY.setMaxSpeed(MAX_SPEED_STEPS); stepperY.setAcceleration(ACCEL_STEPS);
    Serial.println(F("[SPEED] FAST profile: 1400 steps/s (70 mm/s), 3000 steps/s^2 (150 mm/s^2)."));
  } else if (line == "slow") {
    fastMode = false;
    stepperX.setMaxSpeed(JOG_SPEED_STEPS); stepperX.setAcceleration(JOG_ACCEL_STEPS);
    stepperY.setMaxSpeed(JOG_SPEED_STEPS); stepperY.setAcceleration(JOG_ACCEL_STEPS);
    Serial.println(F("[SPEED] SLOW jog profile: 500 steps/s (25 mm/s), 1500 steps/s^2 (75 mm/s^2)."));
  } else if (line == "stop") {
    stepperX.setSpeed(0.0f);
    stepperY.setSpeed(0.0f);
    stepperX.moveTo(stepperX.currentPosition());
    stepperY.moveTo(stepperY.currentPosition());
    moveActive = false;
    Serial.println(F("[STOP] Motion target cleared."));
  } else if (line == "dis") {
    stepperX.setSpeed(0.0f);
    stepperY.setSpeed(0.0f);
    stepperX.moveTo(stepperX.currentPosition());
    stepperY.moveTo(stepperY.currentPosition());
    digitalWrite(PIN_STEPPER_EN, HIGH);
    digitalWrite(PIN_SERVO_OE, HIGH);
    steppersEnabled = false;
    isHomed = false;
    moveActive = false;
    Serial.println(F("[EN] Steppers & servos DISABLED; pending motion targets cleared."));
  } else if (line == "en") {
    if (isEstopRaw()) { Serial.println(F("[BLOCKED] Release E-Stop first.")); return; }
    stepperX.setSpeed(0.0f);
    stepperY.setSpeed(0.0f);
    stepperX.moveTo(stepperX.currentPosition());
    stepperY.moveTo(stepperY.currentPosition());
    faulted = false;
    estopHighSamples = 0;
    limitHighSamples = 0;
    pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
    pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_OPEN);
    digitalWrite(PIN_SERVO_OE, LOW);
    digitalWrite(PIN_STEPPER_EN, LOW);
    steppersEnabled = true;
    Serial.println(F("[EN] Steppers ENABLED (targets synced to current pos, Z raised, gripper open)."));
  } else if (line == "home") {
    runHomeSequence();
  } else if (line == "pos") {
    printPosition();
  } else if (line == "zup") {
    if (!canAcceptMotionCmd()) return;
    pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED); Serial.println(F("[Z] RAISED"));
  } else if (line == "zpick") {
    if (!canAcceptMotionCmd()) return;
    pca.setPWM(SERVO_Z_CH, 0, PWM_Z_LOWER_PICK); Serial.println(F("[Z] LOWER_PICK"));
  } else if (line == "zbin") {
    if (!canAcceptMotionCmd()) return;
    pca.setPWM(SERVO_Z_CH, 0, PWM_Z_LOWER_BIN); Serial.println(F("[Z] LOWER_BIN"));
  } else if (line == "open") {
    if (!canAcceptMotionCmd()) return;
    pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_OPEN); Serial.println(F("[GRIP] OPEN"));
  } else if (line == "close") {
    if (!canAcceptMotionCmd()) return;
    pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_CLOSE); Serial.println(F("[GRIP] CLOSE"));
  } else if (line == "hold") {
    if (!canAcceptMotionCmd()) return;
    pca.setPWM(SERVO_GRIPPER_CH, 0, PWM_GRIP_HOLD); Serial.println(F("[GRIP] HOLD"));
  } else if (line.startsWith("x ")) {
    if (!canAcceptMotionCmd()) return;
    if (!isZRetractedConfirmed()) { Serial.println(F("[BLOCKED] Raise Z (zup) so Pin 24 confirms clear before XY jog!")); return; }
    float dx = line.substring(2).toFloat();
    if (!isfinite(dx)) { Serial.println(F("[BLOCKED] Invalid X jog value.")); return; }
    if (isHomed) {
      float curMm = (float)stepperX.currentPosition() / STEPS_PER_MM_X;
      float targetMm = constrain(curMm + dx, 0.0f, MAX_TRAVEL_X_MM);
      if (fabsf((curMm + dx) - targetMm) > 0.01f) {
        Serial.print(F("[CLAMP] X jog clamped to safe travel [0, "));
        Serial.print(MAX_TRAVEL_X_MM, 0); Serial.println(F("] mm."));
      }
      stepperX.moveTo(lroundf(targetMm * STEPS_PER_MM_X));
      resetLoopProfiler();
      Serial.print(F("[JOG X] Target = ")); Serial.print(targetMm, 2); Serial.println(F(" mm"));
    } else {
      float clampedDx = constrain(dx, -MAX_UNHOMED_JOG_MM, MAX_UNHOMED_JOG_MM);
      if (fabsf(clampedDx - dx) > 0.01f) {
        Serial.println(F("[CLAMP] Unhomed relative X jog clamped to +/-50 mm."));
      }
      stepperX.move(lroundf(clampedDx * STEPS_PER_MM_X));
      resetLoopProfiler();
      Serial.print(F("[JOG X] ")); Serial.print(clampedDx, 2); Serial.println(F(" mm (unhomed)"));
    }
  } else if (line.startsWith("y ")) {
    if (!canAcceptMotionCmd()) return;
    if (!isZRetractedConfirmed()) { Serial.println(F("[BLOCKED] Raise Z (zup) so Pin 24 confirms clear before XY jog!")); return; }
    float dy = line.substring(2).toFloat();
    if (!isfinite(dy)) { Serial.println(F("[BLOCKED] Invalid Y jog value.")); return; }
    if (isHomed) {
      float curMm = (float)stepperY.currentPosition() / STEPS_PER_MM_Y;
      float targetMm = constrain(curMm + dy, 0.0f, MAX_TRAVEL_Y_MM);
      if (fabsf((curMm + dy) - targetMm) > 0.01f) {
        Serial.print(F("[CLAMP] Y jog clamped to safe travel [0, "));
        Serial.print(MAX_TRAVEL_Y_MM, 0); Serial.println(F("] mm."));
      }
      stepperY.moveTo(lroundf(targetMm * STEPS_PER_MM_Y));
      resetLoopProfiler();
      Serial.print(F("[JOG Y] Target = ")); Serial.print(targetMm, 2); Serial.println(F(" mm"));
    } else {
      float clampedDy = constrain(dy, -MAX_UNHOMED_JOG_MM, MAX_UNHOMED_JOG_MM);
      if (fabsf(clampedDy - dy) > 0.01f) {
        Serial.println(F("[CLAMP] Unhomed relative Y jog clamped to +/-50 mm."));
      }
      stepperY.move(lroundf(clampedDy * STEPS_PER_MM_Y));
      resetLoopProfiler();
      Serial.print(F("[JOG Y] ")); Serial.print(clampedDy, 2); Serial.println(F(" mm (unhomed)"));
    }
  } else if (line.startsWith("go ")) {
    if (!canAcceptMotionCmd()) return;
    if (!isHomed) { Serial.println(F("[BLOCKED] Run 'home' first before absolute 'go X Y'.")); return; }
    int sp = line.indexOf(' ', 3);
    if (sp < 0) { Serial.println(F("Usage: go <X_mm> <Y_mm>")); return; }
    float rawX = line.substring(3, sp).toFloat();
    float rawY = line.substring(sp + 1).toFloat();
    if (!isfinite(rawX) || !isfinite(rawY)) { Serial.println(F("[BLOCKED] Invalid go coordinates.")); return; }
    float tx = constrain(rawX, 0.0f, MAX_TRAVEL_X_MM);
    float ty = constrain(rawY, 0.0f, MAX_TRAVEL_Y_MM);
    pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
    delay(350);
    if (!isZRetractedConfirmed()) { Serial.println(F("[BLOCKED] Z top-retract switch (Pin 24) NOT confirmed!")); return; }
    stepperX.moveTo(lroundf(tx * STEPS_PER_MM_X));
    stepperY.moveTo(lroundf(ty * STEPS_PER_MM_Y));
    resetLoopProfiler();
    Serial.print(F("[GO] Moving to machine (")); Serial.print(tx, 2);
    Serial.print(F(", ")); Serial.print(ty, 2); Serial.println(F(") mm"));
  } else {
    Serial.print(F("[UNKNOWN] ")); Serial.println(line);
    printHelp();
  }
}

void setup() {
  pinMode(PIN_SERVO_OE, OUTPUT);   digitalWrite(PIN_SERVO_OE, HIGH);
  pinMode(PIN_STEPPER_EN, OUTPUT); digitalWrite(PIN_STEPPER_EN, HIGH);
  pinMode(PIN_X_HOME, INPUT_PULLUP);
  pinMode(PIN_Y_HOME, INPUT_PULLUP);
  pinMode(PIN_Z_HOME, INPUT_PULLUP);
  pinMode(PIN_ESTOP,  INPUT_PULLUP);

  Serial.begin(115200);
  delay(300);

  Wire.begin();
  pca.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);
  pca.setPWMFreq(50);

  stepperX.setMinPulseWidth(2);
  stepperY.setMinPulseWidth(2);
  stepperX.setMaxSpeed(JOG_SPEED_STEPS);
  stepperX.setAcceleration(JOG_ACCEL_STEPS);
  stepperY.setMaxSpeed(JOG_SPEED_STEPS);
  stepperY.setAcceleration(JOG_ACCEL_STEPS);

  Serial.println(F("=========================================================="));
  Serial.println(F(" CapSorter Stage 3: Stepper Polarity, Homing & Offset Tool"));
  Serial.println(F(" Hardware: TMC2208 1/4 microstep (MS1=GND, MS2=VIO) -> 20 steps/mm"));
  Serial.println(F(" 1. Center gantry by hand, type 'en', then 'x -10' & 'y -10'."));
  Serial.println(F("    Confirm BOTH axes move TOWARD their home switches!"));
  Serial.println(F(" 2. Once polarity is verified, type 'home', then 'fast' and"));
  Serial.println(F("    'go 300 280' to verify AVR loopMaxUs <= 350 us at 70 mm/s."));
  Serial.println(F("=========================================================="));
  printHelp();
}

void loop() {
  unsigned long iterStartUs = micros();

  if (!faulted) {
    if (pollDebouncedEstop()) {
      emergencyStop(F("Physical E-Stop pressed!"));
    } else if (steppersEnabled && pollDebouncedLimitFault()) {
      emergencyStop(F("NC limit switch tripped during jog! Type 'home' or 'en' to recover."));
    } else if (steppersEnabled) {
      bool moving = (stepperX.distanceToGo() != 0 || stepperY.distanceToGo() != 0);
      stepperX.run();
      stepperY.run();
      if (moveActive) {
        unsigned long dtUs = micros() - iterStartUs;
        loopIterCount++;
        loopSumUs += dtUs;
        if (dtUs > loopMaxUs) loopMaxUs = dtUs;
        if (!moving && stepperX.distanceToGo() == 0 && stepperY.distanceToGo() == 0) {
          printLoopProfilerAndStop();
        }
      }
    }
  }

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      handleCommand(cmdBuf);
      cmdBuf = "";
    } else {
      cmdBuf += c;
    }
  }
}
```

### 7.4 Stage 4 — Live Camera Framing, HSV & Cap Bounding-Box Preview (`pi_01_camera_detect_preview.py`)

- **Repository Path:** `firmware/bringup/pi_01_camera_detect_preview.py`
- **Target Device / Role:** Raspberry Pi Zero 2 W (V2, 12V OFF)
- **Length:** 330 lines
- **Upload / Execution Notes:** Run with `--web-port 8080`, `--lcd /dev/fb0`, or `--once` to confirm framing, diffused lighting, and HSV ranges on the matte dark grey plate.

```python
#!/usr/bin/env python3
# =========================================================================
# Stage 4 Bench Test: Raspberry Pi Zero 2 W — Live Camera & Cap Box Preview
# Purpose:
#   Verify your camera (8MP IMX219 CSI or USB webcam), lighting, and HSV
#   color thresholds BEFORE calibration or connecting the Arduino Mega.
#   Draws colored bounding SQUARES, circles, centroids (u, v), area, and a
#   live center-pixel HSV inspector onto every frame.
#
# Usage Examples (on Raspberry Pi Zero 2 W):
#   1. Capture one annotated image (headless SSH):
#        python3 pi_01_camera_detect_preview.py --once --out-dir ./stage4_out
#   2. Stream LIVE bounding squares to your phone/laptop browser:
#        python3 pi_01_camera_detect_preview.py --web-port 8080
#      (Then open http://<pi-ip>:8080 in any browser!)
#   3. Mirror live bounding squares onto the 3.5" SPI LCD (/dev/fb0):
#        python3 pi_01_camera_detect_preview.py --lcd /dev/fb0
#   4. Test offline on a saved PNG photo:
#        python3 pi_01_camera_detect_preview.py --image sample.png --once
# =========================================================================
import argparse
import http.server
import math
import os
import socketserver
import sys
import threading
import time

import cv2
import numpy as np

V2_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "v2_pizero2w"))
if V2_DIR not in sys.path:
    sys.path.insert(0, V2_DIR)

import lcd_hud as hud_mod
import pi_zero_vision as pzv

COLOR_NAMES = {
    pzv.COLOR_RED:    "RED",
    pzv.COLOR_YELLOW: "YELLOW",
    pzv.COLOR_GREEN:  "GREEN",
    pzv.COLOR_BLUE:   "BLUE",
}
COLOR_BGR = {
    pzv.COLOR_RED:    (40, 40, 255),
    pzv.COLOR_YELLOW: (0, 225, 255),
    pzv.COLOR_GREEN:  (60, 220, 40),
    pzv.COLOR_BLUE:   (255, 140, 40),
}


class CameraSource:
    """Unified camera wrapper supporting IMX219 CSI (Picamera2), USB V4L2, or static PNG."""

    def __init__(self, camera_type: str, width: int = 640, height: int = 480, image_path: str = None):
        self.camera_type = camera_type
        self.width = int(width)
        self.height = int(height)
        self.image_path = image_path
        self.picam2 = None
        self.usb_cam = None
        self._static_frame = None

        if image_path:
            img = cv2.imread(image_path)
            if img is None:
                raise RuntimeError(f"Could not read image file: {image_path}")
            self._static_frame = cv2.resize(img, (self.width, self.height))
            return

        if camera_type == "picamera2_imx219":
            if not pzv.HAS_PICAMERA2:
                raise RuntimeError(
                    "Picamera2 is not installed. Use '--camera-type usb_v4l2' or install python3-picamera2."
                )
            self.picam2 = pzv.Picamera2()
            cfg = self.picam2.create_still_configuration(
                main={"size": (self.width, self.height), "format": "RGB888"},
                raw={"size": (1640, 1232)},
            )
            self.picam2.configure(cfg)
            self.picam2.start()
            time.sleep(0.8)
            meta = self.picam2.capture_metadata()
            lock_ctrls = {"AeEnable": False, "AwbEnable": False}
            if "ExposureTime" in meta:
                lock_ctrls["ExposureTime"] = int(meta["ExposureTime"])
            if "AnalogueGain" in meta:
                lock_ctrls["AnalogueGain"] = float(meta["AnalogueGain"])
            if "ColourGains" in meta and len(meta["ColourGains"]) == 2:
                lock_ctrls["ColourGains"] = (float(meta["ColourGains"][0]), float(meta["ColourGains"][1]))
            self.picam2.set_controls(lock_ctrls)
        else:
            self.usb_cam = cv2.VideoCapture(0)
            if not self.usb_cam.isOpened():
                raise RuntimeError("Failed to open USB camera (/dev/video0).")
            self.usb_cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.usb_cam.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.usb_cam.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)

    def read(self) -> np.ndarray:
        if self._static_frame is not None:
            return self._static_frame.copy()
        if self.picam2 is not None:
            return self.picam2.capture_array("main")
        for _ in range(2):
            self.usb_cam.grab()
        ok, frame = self.usb_cam.read()
        if not ok:
            raise RuntimeError("USB camera frame capture failed.")
        return frame

    def close(self):
        if self.picam2 is not None:
            try:
                self.picam2.stop()
            except Exception:
                pass
        if self.usb_cam is not None:
            self.usb_cam.release()


def detect_and_draw_boxes(frame_bgr: np.ndarray, min_area: float = 350.0) -> tuple:
    """
    Runs CapSorter's HSV segmentation on an uncalibrated raw frame and draws:
      - Bright bounding square/rectangle around every detected colored cap
      - Center crosshair + pixel (u, v) + color label + pixel area
      - Center-of-frame HSV swatch so you can tune HSV thresholds under real lighting
    Returns (annotated_bgr, detections_list).
    """
    vis = frame_bgr.copy()
    h, w = vis.shape[:2]
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    detections = []
    for color_id, ranges in pzv.HSV_RANGES.items():
        mask = np.zeros((h, w), dtype=np.uint8)
        for lower, upper in ranges:
            mask |= cv2.inRange(hsv, np.array(lower, dtype=np.uint8), np.array(upper, dtype=np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(cnt)
            perim = cv2.arcLength(cnt, True)
            circ = (4.0 * math.pi * area) / (perim * perim + 1e-5)
            M = cv2.moments(cnt)
            cx = int(round(M["m10"] / M["m00"])) if M["m00"] > 0 else (x + bw // 2)
            cy = int(round(M["m01"] / M["m00"])) if M["m00"] > 0 else (y + bh // 2)

            det = {
                "color": COLOR_NAMES[color_id],
                "color_id": color_id,
                "u": cx,
                "v": cy,
                "bbox": (x, y, bw, bh),
                "area_px": int(round(area)),
                "circularity": round(circ, 2),
                "likely_cluster": circ < 0.72 or area > 2600.0,
            }
            detections.append(det)

            col = COLOR_BGR[color_id]
            # Draw square/box around cap + centroid crosshair
            cv2.rectangle(vis, (x - 2, y - 2), (x + bw + 2, y + bh + 2), col, 2)
            cv2.drawMarker(vis, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 10, 1)
            tag = f"{det['color']} ({cx},{cy})"
            if det["likely_cluster"]:
                tag += " [CLUSTER]"
            ty = max(16, y - 6)
            cv2.putText(vis, tag, (x, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(vis, tag, (x, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)

    # Center crosshair + live 11x11 median HSV readout for lighting/threshold tuning
    mx, my = w // 2, h // 2
    patch = hsv[max(0, my - 5):min(h, my + 6), max(0, mx - 5):min(w, mx + 6)]
    med_h, med_s, med_v = [int(round(v)) for v in np.median(patch.reshape(-1, 3), axis=0)]
    cv2.drawMarker(vis, (mx, my), (255, 255, 0), cv2.MARKER_CROSS, 16, 1)
    cv2.rectangle(vis, (0, 0), (w, 26), (18, 18, 18), -1)
    banner = f"STAGE 4 RAW CAP PREVIEW | Caps: {len(detections)} | Center HSV: ({med_h}, {med_s}, {med_v})"
    cv2.putText(vis, banner, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 240, 240), 1, cv2.LINE_AA)
    return vis, detections


def start_mjpeg_server(port: int, frame_holder: dict):
    """Starts a zero-dependency live MJPEG stream viewable from any browser."""

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                body = (
                    "<html><body style='background:#111;color:#eee;font-family:sans-serif;text-align:center'>"
                    "<h3>CapSorter Stage 4 — Live Camera Cap Box Preview</h3>"
                    "<img src='/stream.mjpg' style='max-width:95%;border:2px solid #0ea5e9;border-radius:8px'/>"
                    "</body></html>"
                ).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        jpg = frame_holder.get("jpg")
                        if jpg:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                            self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii"))
                            self.wfile.write(jpg + b"\r\n")
                        time.sleep(0.12)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            self.send_error(404)

    class ReusableServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
        allow_reuse_address = True
        daemon_threads = True

    srv = ReusableServer(("0.0.0.0", int(port)), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def blit_to_lcd(fb_path: str, frame_bgr: np.ndarray):
    if not fb_path or not os.path.exists(fb_path):
        return
    fb_name = os.path.basename(fb_path)
    bpp = 16
    try:
        with open(f"/sys/class/graphics/{fb_name}/bits_per_pixel", "r", encoding="utf-8") as fh:
            v = int(fh.read().strip())
            if v in (16, 32):
                bpp = v
    except (OSError, ValueError):
        pass
    raw = hud_mod.bgr_to_bgra32_bytes(frame_bgr) if bpp == 32 else hud_mod.bgr_to_rgb565_bytes(frame_bgr)
    with open(fb_path, "wb") as fb:
        fb.write(raw)


def main():
    parser = argparse.ArgumentParser(description="Stage 4: Live Camera & Bounding-Square Cap Detection Preview")
    parser.add_argument("--camera-type", choices=("picamera2_imx219", "usb_v4l2"),
                        default="picamera2_imx219" if pzv.HAS_PICAMERA2 else "usb_v4l2")
    parser.add_argument("--image", help="Test offline on an existing PNG/JPG image instead of live camera")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--min-area", type=float, default=350.0)
    parser.add_argument("--out-dir", default="stage4_preview", help="Folder to save raw + annotated PNGs")
    parser.add_argument("--once", action="store_true", help="Capture 1 frame, save PNGs, print table, and exit")
    parser.add_argument("--web-port", type=int, default=0, help="Serve live MJPEG preview on HTTP port (e.g. 8080)")
    parser.add_argument("--lcd", default="", help="Mirror preview onto 3.5-inch SPI LCD framebuffer (e.g. /dev/fb0)")
    parser.add_argument("--show", action="store_true", help="Open local OpenCV GUI window (requires desktop/X11)")
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    cam = CameraSource(args.camera_type, args.width, args.height, args.image)
    frame_holder = {"jpg": None}
    srv = None
    if args.web_port > 0:
        srv = start_mjpeg_server(args.web_port, frame_holder)
        print(f"[WEB] Live preview running at http://<pi-ip>:{args.web_port}/  (Ctrl+C to stop)")

    try:
        while True:
            raw = cam.read()
            vis, dets = detect_and_draw_boxes(raw, min_area=args.min_area)

            if args.once or (args.web_port == 0 and not args.show and not args.lcd):
                raw_path = os.path.join(args.out_dir, "stage4_raw.png")
                box_path = os.path.join(args.out_dir, "stage4_boxes.png")
                cv2.imwrite(raw_path, raw)
                cv2.imwrite(box_path, vis)
                print(f"[SAVED] Raw frame       -> {raw_path}")
                print(f"[SAVED] Annotated boxes -> {box_path}")
                print(f"\nDetected {len(dets)} cap region(s):")
                print(f"{'#':>2}  {'COLOR':<8} {'PIXEL (u, v)':<14} {'BOX (x,y,w,h)':<18} {'AREA':>7} {'CIRC':>5} {'NOTE'}")
                for idx, d in enumerate(dets, 1):
                    note = "Touching/Cluster" if d["likely_cluster"] else "Single"
                    print(
                        f"{idx:>2}  {d['color']:<8} ({d['u']:>3},{d['v']:>3})       "
                        f"{str(d['bbox']):<18} {d['area_px']:>7} {d['circularity']:>5.2f} {note}"
                    )
                break

            if args.web_port > 0:
                ok, enc = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok:
                    frame_holder["jpg"] = enc.tobytes()

            if args.lcd:
                blit_to_lcd(args.lcd, vis)

            if args.show:
                cv2.imshow("CapSorter Stage 4 - Cap Boxes (Press Q to quit, S to save)", vis)
                key = cv2.waitKey(30) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("s"):
                    cv2.imwrite(os.path.join(args.out_dir, "stage4_boxes.png"), vis)
                    print("[SAVED] Snapshot updated.")
            else:
                time.sleep(0.1)
    except KeyboardInterrupt:
        print("\n[EXIT] Stopped Stage 4 preview.")
    finally:
        cam.close()
        if srv is not None:
            srv.shutdown()
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
```

### 7.5 Stage 5 — Checkerboard Capture & 4-Corner Coordinate Marker (`pi_02_capture_and_mark_corners.py`)

- **Repository Path:** `firmware/bringup/pi_02_capture_and_mark_corners.py`
- **Target Device / Role:** Raspberry Pi Zero 2 W (V2, 12V OFF)
- **Length:** 360 lines
- **Upload / Execution Notes:** Run `--mode checkerboard` (`≥ 12` full-FOV poses), then `--mode corners` with `--check-points-px/mm` and `--tool-offset-x/y` to generate validated `.npz` calibration.

```python
#!/usr/bin/env python3
# =========================================================================
# Stage 5 Bench Test: Checkerboard Capture & 4-Corner Coordinate Marker
# Purpose:
#   Step 5A (--mode checkerboard):
#     Captures 12-15 sharp checkerboard photos while verifying OpenCV can
#     detect all inner corners (default 9x6).
#   Step 5B (--mode corners):
#     1. Calibrates lens intrinsics (K, D) from your Step 5A photos.
#     2. Captures ONE undistorted/rectified photo of the empty 300x300 mm
#        plywood board and overlays a 20 px numbered ruler grid so you can
#        read or click the 4 corners: Top-Left (0,0), Top-Right (300,0),
#        Bottom-Right (300,300), Bottom-Left (0,300).
#     3. Computes homography H, draws the verified 300x300 mm grid + safe
#        pick box (18..282 mm), and saves your validated .npz calibration!
#
# Usage Examples:
#   # Step 5A: Capture 12 checkerboard photos automatically every 2.5 s
#   python3 pi_02_capture_and_mark_corners.py --mode checkerboard \
#       --camera-type picamera2_imx219 --out-dir ./calib_imgs --count 12 --auto-interval 2.5
#
#   # Step 5B (Step 1 - generate rectified ruler image to read 4 corner pixels):
#   python3 pi_02_capture_and_mark_corners.py --mode corners \
#       --camera-type picamera2_imx219 --lens-model fisheye \
#       --checkerboard-glob "./calib_imgs/*.png" --out-dir ./stage5_out
#
#   # Step 5B (Step 2 - build final validated .npz from your 4 measured corners):
#   python3 pi_02_capture_and_mark_corners.py --mode corners \
#       --camera-type picamera2_imx219 --lens-model fisheye \
#       --checkerboard-glob "./calib_imgs/*.png" --out-dir ./stage5_out \
#       --corners "92,34;548,34;548,446;92,446" \
#       --camera-height-mm 350 --cap-height-mm 13 \
#       --out /home/pi/capsorter/calibration_csi_imx219.npz
# =========================================================================
import argparse
import glob
import json
import os
import sys
import time

import cv2
import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
V2_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "v2_pizero2w"))
for p in (THIS_DIR, V2_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

import fisheye_calibrate as fc
import pi_zero_vision as pzv
from pi_01_camera_detect_preview import CameraSource, start_mjpeg_server


def draw_pixel_ruler_grid(img_bgr: np.ndarray, step_px: int = 20) -> np.ndarray:
    """Draws a crisp numbered pixel coordinate grid so headless users can read (u, v) accurately."""
    vis = img_bgr.copy()
    h, w = vis.shape[:2]
    for u in range(0, w, step_px):
        major = (u % 100 == 0)
        col = (0, 220, 255) if major else (90, 90, 90)
        cv2.line(vis, (u, 0), (u, h), col, 1)
        if u % 40 == 0:
            cv2.putText(vis, str(u), (u + 2, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(vis, str(u), (u + 2, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 255, 255), 1, cv2.LINE_AA)
    for v in range(0, h, step_px):
        major = (v % 100 == 0)
        col = (0, 220, 255) if major else (90, 90, 90)
        cv2.line(vis, (0, v), (w, v), col, 1)
        if v % 40 == 0 and v > 0:
            cv2.putText(vis, str(v), (3, v - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(vis, str(v), (3, v - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 255, 255), 1, cv2.LINE_AA)
    return vis


def draw_verified_board_overlay(rect_bgr: np.ndarray, H: np.ndarray) -> np.ndarray:
    """Projects the 300x300 mm board perimeter, 30 mm grid, and 18..282 mm safe box back onto image."""
    vis = rect_bgr.copy()
    H_inv = np.linalg.inv(H)

    def mm_to_px(x_mm, y_mm):
        pt = cv2.perspectiveTransform(np.array([[[float(x_mm), float(y_mm)]]], dtype=np.float32), H_inv)[0][0]
        return (int(round(pt[0])), int(round(pt[1])))

    # 30 mm internal grid
    for mm in range(30, 300, 30):
        cv2.line(vis, mm_to_px(mm, 0), mm_to_px(mm, 300), (80, 140, 80), 1)
        cv2.line(vis, mm_to_px(0, mm), mm_to_px(300, mm), (80, 140, 80), 1)

    # Outer 300x300 mm plywood boundary
    board_poly = np.array([mm_to_px(0, 0), mm_to_px(300, 0), mm_to_px(300, 300), mm_to_px(0, 300)], dtype=np.int32)
    cv2.polylines(vis, [board_poly], True, (0, 255, 0), 2)

    # Safe mechanical reach box (18..282 mm)
    safe_poly = np.array([
        mm_to_px(pzv.SAFE_PICK_MIN_X_MM, pzv.SAFE_PICK_MIN_Y_MM),
        mm_to_px(pzv.SAFE_PICK_MAX_X_MM, pzv.SAFE_PICK_MIN_Y_MM),
        mm_to_px(pzv.SAFE_PICK_MAX_X_MM, pzv.SAFE_PICK_MAX_Y_MM),
        mm_to_px(pzv.SAFE_PICK_MIN_X_MM, pzv.SAFE_PICK_MAX_Y_MM),
    ], dtype=np.int32)
    cv2.polylines(vis, [safe_poly], True, (255, 220, 0), 2)

    labels = [("TL (0,0)", (0, 0)), ("TR (300,0)", (300, 0)),
              ("BR (300,300)", (300, 300)), ("BL (0,300)", (0, 300))]
    for text, (xm, ym) in labels:
        px, py = mm_to_px(xm, ym)
        cv2.circle(vis, (px, py), 6, (0, 0, 255), -1)
        cv2.putText(vis, text, (px - 28, max(16, py - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1, cv2.LINE_AA)
    return vis


def run_checkerboard_capture(args):
    os.makedirs(args.out_dir, exist_ok=True)
    cols, rows = (int(x) for x in args.pattern.lower().split("x"))
    cam = CameraSource(args.camera_type, args.width, args.height, args.image)
    frame_holder = {"jpg": None}
    srv = start_mjpeg_server(args.web_port, frame_holder) if args.web_port > 0 else None
    if srv:
        print(f"[WEB] Checkerboard preview at http://<pi-ip>:{args.web_port}/")

    saved = 0
    last_save = 0.0
    print(f"[STEP 5A] Looking for {cols}x{rows} inner checkerboard corners (target: {args.count} photos).")
    print("          Move & tilt the checkerboard across center, corners, and edges of the board.")
    try:
        while saved < args.count:
            raw = cam.read()
            gray = cv2.cvtColor(raw, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCorners(
                gray, (cols, rows),
                cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_FAST_CHECK + cv2.CALIB_CB_NORMALIZE_IMAGE,
            )
            vis = raw.copy()
            if found:
                cv2.drawChessboardCorners(vis, (cols, rows), corners, found)
                status = f"DETECTED! Saved {saved}/{args.count}"
                col = (0, 255, 0)
            else:
                status = f"No {cols}x{rows} pattern seen | Saved {saved}/{args.count}"
                col = (0, 0, 255)
            cv2.rectangle(vis, (0, 0), (vis.shape[1], 28), (15, 15, 15), -1)
            cv2.putText(vis, status, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.52, col, 1, cv2.LINE_AA)

            if args.web_port > 0:
                ok, enc = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok:
                    frame_holder["jpg"] = enc.tobytes()

            should_save = False
            if args.show:
                cv2.imshow("Stage 5A - Checkerboard (SPACE to save, Q to quit)", vis)
                key = cv2.waitKey(30) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord(" ") and found:
                    should_save = True
            if found and args.auto_interval > 0 and (time.monotonic() - last_save >= args.auto_interval):
                should_save = True

            if should_save:
                out_path = os.path.join(args.out_dir, f"cb_{saved:02d}.png")
                cv2.imwrite(out_path, raw)
                saved += 1
                last_save = time.monotonic()
                print(f"[CAPTURED {saved:02d}/{args.count}] -> {out_path}")
                if args.image:
                    break
            elif not args.show:
                time.sleep(0.15)
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()
        if srv:
            srv.shutdown()
        if args.show:
            cv2.destroyAllWindows()
    print(f"[DONE] Saved {saved} valid checkerboard image(s) in {args.out_dir}")


def interactive_click_corners(rect_bgr: np.ndarray) -> np.ndarray:
    """Opens an OpenCV window so user clicks TL -> TR -> BR -> BL board corners."""
    clicked = []
    names = ["1: Top-Left (0,0)", "2: Top-Right (300,0)", "3: Bottom-Right (300,300)", "4: Bottom-Left (0,300)"]

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(clicked) < 4:
            clicked.append([float(x), float(y)])
            print(f"[CLICK] {names[len(clicked) - 1]} -> ({x}, {y})")

    win = "Click 4 Board Corners: TL -> TR -> BR -> BL (R=reset, Q=cancel)"
    cv2.namedWindow(win)
    cv2.setMouseCallback(win, on_mouse)
    while len(clicked) < 4:
        vis = rect_bgr.copy()
        prompt = f"Click {names[len(clicked)]}"
        cv2.rectangle(vis, (0, 0), (vis.shape[1], 28), (15, 15, 15), -1)
        cv2.putText(vis, prompt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1, cv2.LINE_AA)
        for idx, (cx, cy) in enumerate(clicked):
            cv2.circle(vis, (int(cx), int(cy)), 6, (0, 255, 0), -1)
            cv2.putText(vis, str(idx + 1), (int(cx) + 8, int(cy)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        cv2.imshow(win, vis)
        key = cv2.waitKey(30) & 0xFF
        if key == ord("r"):
            clicked.clear()
        elif key in (ord("q"), 27):
            cv2.destroyAllWindows()
            raise RuntimeError("Corner selection cancelled by user.")
    cv2.destroyAllWindows()
    return np.array(clicked, dtype=np.float32)


def run_corners_and_calibration(args):
    os.makedirs(args.out_dir, exist_ok=True)
    cols, rows = (int(x) for x in args.pattern.lower().split("x"))
    img_paths = sorted(glob.glob(args.checkerboard_glob))
    print(f"[STEP 5B] Calibrating {args.lens_model} intrinsics from {len(img_paths)} image(s)...")
    K, D, image_size, rms = fc.calibrate_intrinsics_from_checkerboards(
        image_paths=img_paths,
        pattern_size=(cols, rows),
        square_size_mm=args.square_mm,
        lens_model=args.lens_model,
        min_images=args.min_images,
        max_reproj_err=args.max_reproj_err,
    )
    print(f"[OK] Intrinsics solved: size={image_size}, RMS reprojection error = {rms:.4f} px")

    # Build undistortion maps & rectify a fresh board image
    if args.lens_model == "fisheye":
        map1, map2 = cv2.fisheye.initUndistortRectifyMap(
            K, D, np.eye(3, dtype=np.float64), K, image_size, cv2.CV_16SC2
        )
    else:
        map1, map2 = cv2.initUndistortRectifyMap(K, D, None, K, image_size, cv2.CV_16SC2)

    cam = CameraSource(args.camera_type, image_size[0], image_size[1], args.image)
    try:
        raw_board = cam.read()
    finally:
        cam.close()

    rect_board = cv2.remap(raw_board, map1, map2, interpolation=cv2.INTER_LINEAR)
    rect_path = os.path.join(args.out_dir, "stage5_rectified_board.png")
    grid_path = os.path.join(args.out_dir, "stage5_rectified_ruler_grid.png")
    cv2.imwrite(rect_path, rect_board)
    cv2.imwrite(grid_path, draw_pixel_ruler_grid(rect_board, step_px=20))
    print(f"[SAVED] Rectified board      -> {rect_path}")
    print(f"[SAVED] Pixel ruler overlay  -> {grid_path}")

    corners_px = None
    if args.corners:
        corners_px = fc._parse_corners_arg(args.corners)
    elif args.corners_json:
        with open(args.corners_json, "r", encoding="utf-8") as fh:
            corners_px = np.array(json.load(fh), dtype=np.float32)
    elif args.show:
        corners_px = interactive_click_corners(rect_board)
    else:
        print("\n[NEXT STEP] Open 'stage5_rectified_ruler_grid.png' and read the (u, v) pixel coordinates")
        print("            of your 4 board corners (TL; TR; BR; BL) PLUS at least 4 independent interior")
        print("            check points (e.g., (75,75), (225,75), (225,225), (75,225) mm).")
        print("            Then re-run this exact command adding:")
        print('              --corners "uTL,vTL;uTR,vTR;uBR,vBR;uBL,vBL" \\')
        print('              --check-points-px "u1,v1;u2,v2;u3,v3;u4,v4" \\')
        print('              --check-points-mm "75,75;225,75;225,225;75,225" \\')
        print('              --camera-height-mm <H> --tool-offset-x <OX> --tool-offset-y <OY> --out <file.npz>')
        return

    check_px = fc._parse_points_list_arg(args.check_points_px) if args.check_points_px else None
    check_mm = fc._parse_points_list_arg(args.check_points_mm) if args.check_points_mm else None

    H = fc.compute_homography_from_fiducials(
        corners_px,
        image_size=image_size,
        check_points_px=check_px,
        check_points_mm=check_mm,
        require_check_points=not args.allow_unchecked_homography,
    )
    corners_json_path = os.path.join(args.out_dir, "corners_px.json")
    with open(corners_json_path, "w", encoding="utf-8") as fh:
        json.dump(corners_px.tolist(), fh, indent=2)

    verified_img = draw_verified_board_overlay(rect_board, H)
    if check_px is not None:
        for (cu, cv) in check_px:
            cv2.drawMarker(verified_img, (int(round(cu)), int(round(cv))), (255, 0, 255), cv2.MARKER_DIAMOND, 10, 2)
    verified_path = os.path.join(args.out_dir, "stage5_corners_verified.png")
    cv2.imwrite(verified_path, verified_img)
    print(f"[SAVED] Corner & 300x300 mm verification overlay -> {verified_path}")

    default_out = (
        "calibration_csi_imx219.npz"
        if args.camera_type == "picamera2_imx219"
        else "calibration_usb.npz"
    )
    out_npz = args.out or os.path.join(args.out_dir, default_out)
    fc.save_validated_calibration(
        out_path=out_npz,
        K=K, D=D, H=H,
        camera_type=args.camera_type,
        lens_model=args.lens_model,
        image_size=image_size,
        reprojection_error_px=rms,
        camera_height_mm=args.camera_height_mm,
        cap_height_mm=args.cap_height_mm,
        tool_offset_x_mm=args.tool_offset_x,
        tool_offset_y_mm=args.tool_offset_y,
        interior_check_verified=(check_px is not None and check_mm is not None),
        allow_zero_parallax=args.allow_zero_parallax,
    )


def main():
    parser = argparse.ArgumentParser(description="Stage 5: Checkerboard Capture & 4-Corner Coordinate Marker")
    parser.add_argument("--mode", required=True, choices=("checkerboard", "corners"))
    parser.add_argument("--camera-type", choices=("picamera2_imx219", "usb_v4l2"),
                        default="picamera2_imx219" if pzv.HAS_PICAMERA2 else "usb_v4l2")
    parser.add_argument("--lens-model", choices=("fisheye", "pinhole"), default="fisheye")
    parser.add_argument("--image", help="Optional static image path for offline testing")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--out-dir", default="stage5_calib")
    parser.add_argument("--pattern", default="9x6", help="Inner checkerboard corners COLSxROWS (default: 9x6)")
    parser.add_argument("--square-mm", type=float, default=25.0)
    parser.add_argument("--count", type=int, default=12, help="Checkerboard images to capture in Step 5A")
    parser.add_argument("--auto-interval", type=float, default=2.5,
                        help="Auto-save interval (s) whenever pattern is detected (0=manual SPACE)")
    parser.add_argument("--checkerboard-glob", default="stage5_calib/cb_*.png")
    parser.add_argument("--min-images", type=int, default=12)
    parser.add_argument("--max-reproj-err", type=float, default=1.0)
    parser.add_argument("--corners", help='4 rectified corners "uTL,vTL;uTR,vTR;uBR,vBR;uBL,vBL"')
    parser.add_argument("--corners-json", help="JSON file with 4x2 corner pixels")
    parser.add_argument("--check-points-px", help='Mandatory >=4 interior check pixels "u1,v1;u2,v2;..."')
    parser.add_argument("--check-points-mm", help='Corresponding board mm points "x1,y1;x2,y2;..."')
    parser.add_argument("--allow-unchecked-homography", action="store_true",
                        help="Testing-only override to skip mandatory interior homography check points")
    parser.add_argument("--camera-height-mm", type=float, default=0.0,
                        help="Measured lens height above board in mm (> cap_height_mm required for parallax)")
    parser.add_argument("--cap-height-mm", type=float, default=13.0)
    parser.add_argument("--tool-offset-x", type=float, default=0.0,
                        help="Calibrated Stage 3 Mega TOOL_OFFSET_X_MM")
    parser.add_argument("--tool-offset-y", type=float, default=0.0,
                        help="Calibrated Stage 3 Mega TOOL_OFFSET_Y_MM")
    parser.add_argument("--allow-zero-parallax", action="store_true",
                        help="Testing-only override allowing camera_height_mm=0")
    parser.add_argument("--out", help="Output validated .npz path")
    parser.add_argument("--web-port", type=int, default=0)
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    if args.mode == "checkerboard":
        run_checkerboard_capture(args)
    else:
        run_corners_and_calibration(args)


if __name__ == "__main__":
    main()
```

### 7.6 Stage 6 — Calibrated Millimeter, Parallax, Split & Clearance Verifier (`pi_03_verify_mm_coordinates.py`)

- **Repository Path:** `firmware/bringup/pi_03_verify_mm_coordinates.py`
- **Target Device / Role:** Raspberry Pi Zero 2 W (V2, 12V OFF)
- **Length:** 280 lines
- **Upload / Execution Notes:** Verify `< ±2.5 mm` ruler accuracy across corners, touching same-color cap split, X-jaw `BLK` peeling order, edge `OUT-OF-SAFE` bounds, and empirical Pi timing (`--benchmark-hud`).

```python
#!/usr/bin/env python3
# =========================================================================
# Stage 6 Bench Test: Millimeter Coordinate, Parallax & Clearance Verifier
# Purpose:
#   Loads your validated Stage 5 .npz calibration through the EXACT
#   PiZeroVisionController pipeline (with ZERO motor motion!) and overlays:
#     - 300x300 mm board perimeter + 30 mm reference grid
#     - Cyan safe-pick zone (18..282 mm)
#     - Bounding square + circle around every detected cap (including split
#       touching same-color caps!)
#     - Exact (X, Y) mm coordinates, color -> bin, jaw clearance tier (BLK),
#       and pick order (#1, #2, ...)
#     - Open X-axis gripper jaw footprint (+/-18..26 mm) around pick #1
#     - Optional bridge occlusion band preview (--preview-occlusion-bin 1..4)
#
# Usage Examples:
#   # Capture once & print mm table to compare against a physical ruler:
#   python3 pi_03_verify_mm_coordinates.py --calib calibration_csi_imx219.npz \
#       --camera-type picamera2_imx219 --once
#
#   # Live browser stream while you slide caps around the board by hand:
#   python3 pi_03_verify_mm_coordinates.py --calib calibration_csi_imx219.npz \
#       --camera-type picamera2_imx219 --web-port 8080
# =========================================================================
import argparse
import os
import sys
import time

import cv2
import numpy as np

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
V2_DIR = os.path.abspath(os.path.join(THIS_DIR, "..", "v2_pizero2w"))
for p in (THIS_DIR, V2_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)

import pi_zero_vision as pzv
from pi_01_camera_detect_preview import (
    COLOR_BGR,
    COLOR_NAMES,
    CameraSource,
    blit_to_lcd,
    start_mjpeg_server,
)


def annotate_mm_frame(
    ctrl: pzv.PiZeroVisionController,
    rect_bgr: np.ndarray,
    caps: list,
    occluded_y_mm: float = None,
) -> tuple:
    """Draws board geometry, cap boxes, (X,Y) mm coordinates, and pick-order plan."""
    vis = rect_bgr.copy()

    def mm_to_px(x_mm, y_mm):
        pt = cv2.perspectiveTransform(np.array([[[float(x_mm), float(y_mm)]]], dtype=np.float32), ctrl.H_inv)[0][0]
        return (int(round(pt[0])), int(round(pt[1])))

    # Board outline & 30 mm grid
    for mm in range(30, 300, 30):
        cv2.line(vis, mm_to_px(mm, 0), mm_to_px(mm, 300), (60, 95, 60), 1)
        cv2.line(vis, mm_to_px(0, mm), mm_to_px(300, mm), (60, 95, 60), 1)
    board_poly = np.array([mm_to_px(0, 0), mm_to_px(300, 0), mm_to_px(300, 300), mm_to_px(0, 300)], dtype=np.int32)
    cv2.polylines(vis, [board_poly], True, (0, 230, 0), 2)
    safe_poly = np.array([
        mm_to_px(pzv.SAFE_PICK_MIN_X_MM, pzv.SAFE_PICK_MIN_Y_MM),
        mm_to_px(pzv.SAFE_PICK_MAX_X_MM, pzv.SAFE_PICK_MIN_Y_MM),
        mm_to_px(pzv.SAFE_PICK_MAX_X_MM, pzv.SAFE_PICK_MAX_Y_MM),
        mm_to_px(pzv.SAFE_PICK_MIN_X_MM, pzv.SAFE_PICK_MAX_Y_MM),
    ], dtype=np.int32)
    cv2.polylines(vis, [safe_poly], True, (255, 220, 0), 1)

    # Optional bridge-occlusion band visualization
    if occluded_y_mm is not None and ctrl.bridge_occlusion_half_mm > 0:
        y0 = max(0.0, occluded_y_mm - ctrl.bridge_occlusion_half_mm)
        y1 = min(300.0, occluded_y_mm + ctrl.bridge_occlusion_half_mm)
        band = np.array([mm_to_px(0, y0), mm_to_px(300, y0), mm_to_px(300, y1), mm_to_px(0, y1)], dtype=np.int32)
        overlay = vis.copy()
        cv2.fillPoly(overlay, [band], (20, 90, 180))
        cv2.addWeighted(overlay, 0.35, vis, 0.65, 0.0, vis)

    # Simulate clearance-first pick order from (0,0)
    plan_order = {}
    remaining = [dict(c) for c in caps]
    cur_xy = (0.0, 0.0)
    step_num = 1
    first_pick = None
    while True:
        nxt = ctrl.select_next_cap(remaining, cur_xy=cur_xy)
        if nxt is None:
            break
        plan_order[nxt["capId"]] = (step_num, nxt["blocked_sides"])
        if first_pick is None:
            first_pick = nxt
        remaining = [c for c in remaining if c["capId"] != nxt["capId"]]
        bx, by, _ = pzv.BIN_COORDS[nxt["color"]]
        cur_xy = (bx, by)
        step_num += 1

    rad_px = max(12, int(round(ctrl.expected_cap_radius_px)))
    for cap in caps:
        u, v = cap["pixelX"], cap["pixelY"]
        col = COLOR_BGR[cap["color"]]
        safe = cap.get("in_safe_bounds", True)
        order_info = plan_order.get(cap["capId"])

        # Bounding square + circle + centroid
        box_col = col if safe else (0, 0, 255)
        cv2.rectangle(vis, (u - rad_px, v - rad_px), (u + rad_px, v + rad_px), box_col, 2)
        cv2.circle(vis, (u, v), rad_px, (255, 255, 255) if safe else (0, 0, 255), 1)
        cv2.drawMarker(vis, (u, v), (255, 255, 255), cv2.MARKER_CROSS, 10, 1)

        rank_str = f"#{order_info[0]} BLK:{order_info[1]}" if order_info else "OUT-OF-SAFE"
        lbl1 = f"{COLOR_NAMES[cap['color']][0]}->B{cap['targetBinId']} {rank_str}"
        lbl2 = f"({cap['boardX_mm']:.1f},{cap['boardY_mm']:.1f})mm"
        cv2.putText(vis, lbl1, (u - rad_px, max(16, v - rad_px - 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, lbl1, (u - rad_px, max(16, v - rad_px - 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, box_col, 1, cv2.LINE_AA)
        cv2.putText(vis, lbl2, (u - rad_px, max(28, v - rad_px - 2)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, lbl2, (u - rad_px, max(28, v - rad_px - 2)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1, cv2.LINE_AA)

    # Draw open X-jaw descent rectangles around Pick #1
    if first_pick is not None:
        tx, ty = first_pick["boardX_mm"], first_pick["boardY_mm"]
        for x0, x1 in [
            (tx - pzv.JAW_OUTER_HALF_MM, tx - pzv.JAW_INNER_HALF_MM),
            (tx + pzv.JAW_INNER_HALF_MM, tx + pzv.JAW_OUTER_HALF_MM),
        ]:
            jaw_poly = np.array([
                mm_to_px(x0, ty - pzv.JAW_WIDTH_HALF_MM),
                mm_to_px(x1, ty - pzv.JAW_WIDTH_HALF_MM),
                mm_to_px(x1, ty + pzv.JAW_WIDTH_HALF_MM),
                mm_to_px(x0, ty + pzv.JAW_WIDTH_HALF_MM),
            ], dtype=np.int32)
            cv2.polylines(vis, [jaw_poly], True, (255, 255, 0), 2)

    cv2.rectangle(vis, (0, 0), (vis.shape[1], 26), (18, 18, 18), -1)
    hdr = (
        f"STAGE 6 MM VERIFY | Caps:{len(caps)} | Parallax H={ctrl.camera_height_mm:.0f}mm "
        f"| Jaw={ctrl.jaw_axis} | Safe:18..282mm"
    )
    cv2.putText(vis, hdr, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (240, 240, 240), 1, cv2.LINE_AA)
    return vis, plan_order


def main():
    parser = argparse.ArgumentParser(description="Stage 6: Calibrated (X, Y) mm Coordinate & Clearance Verifier")
    parser.add_argument("--calib", required=True, help="Path to validated Stage 5 .npz calibration file")
    parser.add_argument("--camera-type", choices=("picamera2_imx219", "usb_v4l2"),
                        default="picamera2_imx219" if pzv.HAS_PICAMERA2 else "usb_v4l2")
    parser.add_argument("--image", help="Optional rectified or raw PNG for offline testing")
    parser.add_argument("--already-rectified", action="store_true",
                        help="Skip undistort_frame() when --image is already rectified")
    parser.add_argument("--preview-occlusion-bin", type=int, choices=(1, 2, 3, 4), default=0,
                        help="Optionally preview the +/-35 mm bridge occlusion band for Bin 1..4")
    parser.add_argument("--out-dir", default="stage6_verify")
    parser.add_argument("--once", action="store_true")
    parser.add_argument("--benchmark-hud", action="store_true",
                        help="Benchmark real capture + undistort + OpenCV detect_caps() ms with LCD HUD active (M11)")
    parser.add_argument("--benchmark-frames", type=int, default=30,
                        help="Number of frames to profile in --benchmark-hud mode (default: 30)")
    parser.add_argument("--web-port", type=int, default=0)
    parser.add_argument("--lcd", default="")
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    ctrl = pzv.PiZeroVisionController(
        calib_file=args.calib,
        camera_type=args.camera_type,
        init_hardware=False,
    )
    cam = CameraSource(args.camera_type, ctrl.width, ctrl.height, args.image)
    occluded_y = (
        pzv.BIN_COORDS[args.preview_occlusion_bin][1] - ctrl.tool_offset_y_mm
        if args.preview_occlusion_bin
        else None
    )

    if args.benchmark_hud:
        from lcd_hud import CapSorterLCDHUD
        hud = CapSorterLCDHUD(fb_device=args.lcd or "/dev/fb0")
        hud.start()
        cap_ms_list, undist_ms_list, det_ms_list, tot_ms_list = [], [], [], []
        try:
            n_frames = max(5, int(args.benchmark_frames))
            print(f"[BENCH] Profiling {n_frames} frames with 5 fps LCD HUD active + blit-yield...")
            for idx in range(n_frames):
                t0 = time.monotonic()
                raw = cam.read()
                t1 = time.monotonic()
                hud.suspend_blit(True)
                try:
                    rect = raw if (args.image and args.already_rectified) else ctrl.undistort_frame(raw)
                    t2 = time.monotonic()
                    caps = ctrl.detect_caps(rect, occluded_y_mm=occluded_y)
                    t3 = time.monotonic()
                finally:
                    hud.suspend_blit(False)
                hud.update_state("SCAN_INITIAL", {"caps": caps, "scans": idx + 1, "cam_frame": rect})
                cap_ms_list.append((t1 - t0) * 1000.0)
                undist_ms_list.append((t2 - t1) * 1000.0)
                det_ms_list.append((t3 - t2) * 1000.0)
                tot_ms_list.append((t3 - t0) * 1000.0)
        finally:
            hud.stop()
            cam.close()
        p50 = float(np.median(tot_ms_list))
        p95 = float(np.percentile(tot_ms_list, 95))
        pmax = float(np.max(tot_ms_list))
        print(
            f"[BENCH RESULT] capture median={np.median(cap_ms_list):.1f} ms | "
            f"undistort median={np.median(undist_ms_list):.1f} ms | "
            f"detect median={np.median(det_ms_list):.1f} ms"
        )
        print(
            f"[BENCH TOTAL]  median={p50:.1f} ms | p95={p95:.1f} ms | max={pmax:.1f} ms "
            f"(target < {pzv.BIN_DROP_BUDGET_MS:.0f} ms bin-drop hiding window)"
        )
        return

    frame_holder = {"jpg": None}
    srv = start_mjpeg_server(args.web_port, frame_holder) if args.web_port > 0 else None
    if srv:
        print(f"[WEB] Live mm verifier at http://<pi-ip>:{args.web_port}/  (Ctrl+C to stop)")

    try:
        while True:
            raw = cam.read()
            rect = raw if (args.image and args.already_rectified) else ctrl.undistort_frame(raw)
            caps = ctrl.detect_caps(rect, occluded_y_mm=occluded_y)
            vis, order = annotate_mm_frame(ctrl, rect, caps, occluded_y_mm=occluded_y)

            if args.once or (args.web_port == 0 and not args.show and not args.lcd):
                out_path = os.path.join(args.out_dir, "stage6_mm_verified.png")
                cv2.imwrite(out_path, vis)
                print(f"[SAVED] Calibrated mm verification image -> {out_path}")
                print(f"\nDetected {len(caps)} calibrated cap(s) [px/mm={ctrl.px_per_mm:.2f}]:")
                print(f"{'PICK':>4}  {'COLOR':<7} {'BIN':>3}  {'BOARD X (mm)':>12}  {'BOARD Y (mm)':>12}  {'SAFE':<5}  {'JAW_BLK'}")
                for c in caps:
                    info = order.get(c["capId"])
                    pick_s = f"#{info[0]}" if info else "SKIP"
                    blk_s = str(info[1]) if info else "-"
                    print(
                        f"{pick_s:>4}  {COLOR_NAMES[c['color']]:<7} B{c['targetBinId']:<2}  "
                        f"{c['boardX_mm']:>12.2f}  {c['boardY_mm']:>12.2f}  "
                        f"{'YES' if c['in_safe_bounds'] else 'NO':<5}  {blk_s}"
                    )
                break

            if args.web_port > 0:
                ok, enc = cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok:
                    frame_holder["jpg"] = enc.tobytes()
            if args.lcd:
                blit_to_lcd(args.lcd, vis)
            if args.show:
                cv2.imshow("CapSorter Stage 6 - Calibrated (X, Y) mm (Q to quit)", vis)
                if (cv2.waitKey(30) & 0xFF) in (ord("q"), 27):
                    break
            else:
                time.sleep(0.12)
    except KeyboardInterrupt:
        print("\n[EXIT] Stopped Stage 6 verifier.")
    finally:
        cam.close()
        if srv:
            srv.shutdown()
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
```

### 7.7 Stage 7A — Pi ↔ Mega Direct USB-B Protocol & Comms-Cut Tester (`pi_04_uart_link_test.py`)

- **Repository Path:** `firmware/bringup/pi_04_uart_link_test.py`
- **Target Device / Role:** Raspberry Pi Zero 2 W + Mega 2560 running final `mega_motion.ino` (V2, 12V ON)
- **Length:** 305 lines
- **Upload / Execution Notes:** Run in sequence: `--mode ping` (`0xB7` safe boot), `--mode rearm`, `--mode reject-resync-test`, `--mode single-pick`, `--mode uart-cut-test`, `--mode rearm`.

```python
#!/usr/bin/env python3
# =========================================================================
# Stage 7A Bench Test: Pi Zero 2 W <-> Direct USB-B <-> Arduino Mega Serial
# Purpose:
#   Verifies the Micro-USB OTG -> USB-A-to-USB-B Cable -> Mega USB-B Serial
#   link step-by-step BEFORE running autonomous sorting:
#     --mode ping               Query framed Mega status (UNHOMED/READY/BUSY/FAULT)
#     --mode rearm              Send CRC16-framed CMD_REARM_HOME (0x5C/0xB4) & time homing
#     --mode single-pick        Dispatch 1 CRC16-verified cap (0x5B) with 250 ms framed
#                               heartbeats & log every framed opcode milestone
#     --mode uart-cut-test      Dispatch 1 cap, then STOP heartbeats after 1.0 s to prove
#                               Mega deposits ONLY that cap, parks (0,0), & latches HALT
#     --mode reject-resync-test Send an 18B 0x5B packet containing 0xB4 payload bytes while
#                               UNHOMED/FAULTED to prove 0 stray re-arms & clean body drain (H1)
#
# Usage Examples:
#   python3 pi_04_uart_link_test.py --mode ping
#   python3 pi_04_uart_link_test.py --mode reject-resync-test
#   python3 pi_04_uart_link_test.py --mode rearm
#   python3 pi_04_uart_link_test.py --mode single-pick --x 150 --y 150 --color 1
#   python3 pi_04_uart_link_test.py --mode uart-cut-test --x 150 --y 150 --color 1
# =========================================================================
import argparse
import os
import struct
import sys
import time

V2_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "v2_pizero2w"))
if V2_DIR not in sys.path:
    sys.path.insert(0, V2_DIR)

import pi_zero_vision as pzv

OPCODE_NAMES = {
    pzv.CMD_BATCH_ACK:           "CMD_BATCH_ACK (0xA1)",
    pzv.CMD_BATCH_NACK:          "CMD_BATCH_NACK (0xA2)",
    pzv.CMD_BATCH_COMPLETE:      "CMD_BATCH_COMPLETE (0xA3)",
    pzv.CMD_CAP_PROGRESS:        "CMD_CAP_PROGRESS (0xA4)",
    pzv.CMD_SCAN_WINDOW_OPEN:    "CMD_SCAN_WINDOW_OPEN (0xA5)",
    pzv.CMD_AWAIT_NEXT:          "CMD_AWAIT_NEXT (0xA6)",
    pzv.CMD_STATUS_READY:        "CMD_STATUS_READY (0xB1)",
    pzv.CMD_STATUS_BUSY:         "CMD_STATUS_BUSY (0xB2)",
    pzv.CMD_STATUS_FAULT:        "CMD_STATUS_FAULT (0xB3)",
    pzv.CMD_STATUS_UNHOMED:      "CMD_STATUS_UNHOMED (0xB7)",
    pzv.CMD_STATUS_UNCONFIGURED: "CMD_STATUS_UNCONFIGURED (0xB8)",
    pzv.CMD_RECOVERY_HALT:       "CMD_RECOVERY_HALT (0xEE)",
    pzv.CMD_HARD_FAULT:          "CMD_HARD_FAULT (0xEF)",
}

_tx_seq = 0


def send_ctrl(ser, opcode: int, reset_rx: bool = False):
    global _tx_seq
    if reset_rx:
        ser.reset_input_buffer()
    _tx_seq = (_tx_seq + 1) & 0xFF
    ser.write(pzv.pack_ctrl_frame(opcode, _tx_seq, pzv.PROTOCOL_CTRL_H2M_MAGIC))
    ser.flush()


def drain_ctrl_replies(ser, rx_buf: bytearray) -> list:
    if ser.in_waiting > 0:
        chunk = ser.read(ser.in_waiting)
        if chunk:
            rx_buf.extend(chunk)
    out = []
    while rx_buf:
        if rx_buf[0] != pzv.PROTOCOL_CTRL_M2H_MAGIC:
            del rx_buf[0]
            continue
        if len(rx_buf) < 5:
            break
        parsed = pzv.unpack_ctrl_frame(bytes(rx_buf[:5]), pzv.PROTOCOL_CTRL_M2H_MAGIC)
        if parsed is None:
            del rx_buf[0]
            continue
        out.append(parsed[0])
        del rx_buf[:5]
    return out


def read_one_ctrl_reply(ser, rx_buf: bytearray, timeout_s: float = 1.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        reps = drain_ctrl_replies(ser, rx_buf)
        if reps:
            return reps[0]
        time.sleep(0.01)
    return None


def pack_single_target(x_mm: float, y_mm: float, color: int, cap_id: int = 1, px_x: int = 320, px_y: int = 240) -> bytes:
    payload = struct.pack("<BBHHffB", cap_id, color, px_x, px_y, float(x_mm), float(y_mm), color)
    crc = pzv.crc16_ccitt(payload)
    return bytes([pzv.PROTOCOL_SINGLE_MAGIC]) + payload + struct.pack("<H", crc)


def open_serial_or_exit(port_spec: str, baud: int = 115200, boot_wait_s: float = 2.2):
    if not pzv.HAS_PYSERIAL:
        print("[ERROR] pyserial is not installed (run: pip3 install pyserial).", file=sys.stderr)
        sys.exit(2)
    port = pzv.resolve_serial_port(port_spec)
    print(f"[UART] Opening {port} @ {baud} baud (DTR/RTS suppressed)...")
    try:
        ser = pzv.open_serial_no_dtr(port, baudrate=baud, timeout=0.5)
        if boot_wait_s > 0.0:
            time.sleep(boot_wait_s)
        return ser, port
    except Exception as exc:
        print(f"[FAIL] Could not open '{port}': {exc}", file=sys.stderr)
        print("       Check: (1) OTG adapter in inner USB DATA port + USB-A/B cable into Mega,", file=sys.stderr)
        print("              (2) 99-capsorter-mega.rules installed (/dev/capsorter_mega),", file=sys.stderr)
        print("              (3) user is in 'dialout' group: sudo usermod -aG dialout $USER", file=sys.stderr)
        sys.exit(1)


def run_ping(ser, timeout_s: float = 3.0) -> int:
    rx_buf = bytearray()
    send_ctrl(ser, pzv.CMD_QUERY_STATUS, reset_rx=True)
    code = read_one_ctrl_reply(ser, rx_buf, timeout_s=timeout_s)
    if code is not None:
        print(f"[RX] Mega replied (5B CRC16): {OPCODE_NAMES.get(code, f'0x{code:02X}')}")
        if code == pzv.CMD_STATUS_READY:
            print("[PASS] Framed UART link healthy and Mega is homed & READY!")
            return 0
        if code == pzv.CMD_STATUS_UNHOMED:
            print("[PASS] Framed UART link healthy! Mega booted safely in STATE_UNHOMED (actuators disabled).")
            print("       Turn 12V SMPS ON, confirm workspace is clear, then run '--mode rearm'.")
            return 0
        if code == pzv.CMD_STATUS_UNCONFIGURED:
            print("[WARN] Framed UART link healthy, but Mega has MEGA_CALIBRATION_VERIFIED=0 (motion inhibited).")
            return 0
        if code == pzv.CMD_STATUS_BUSY:
            print("[INFO] Framed UART link healthy, Mega is currently BUSY (homing or moving).")
            return 0
        print("[WARN] Framed UART link healthy, Mega reports FAULT/HALT (release E-Stop & run --mode rearm).")
        return 0
    print("[FAIL] No valid 5B CRC16 reply from Mega within timeout!")
    print("       Check: (1) USB-A-to-USB-B cable seated in Mega USB-B & Pi OTG DATA port,")
    print("              (2) VISION_USE_USB_SERIAL is set to 1 in mega_motion.ino (clean binary Serial),")
    print("              (3) Common Star GND links Mega/Pi GND to 12V SMPS/Branch B Buck -V,")
    print("              (4) If DTR reset occurred on open, increase --boot-wait-s 2.5 or add 10 uF RESET-GND cap.")
    return 1


def run_reject_resync_test(ser) -> int:
    """
    H1 regression test on real hardware: while Mega is UNHOMED or FAULTED, send an
    18B 0x5B packet containing multiple 0xB4 bytes inside its payload and confirm
    Mega drains all 17 body bytes cleanly without triggering stray homing!
    """
    rx_buf = bytearray()
    send_ctrl(ser, pzv.CMD_QUERY_STATUS, reset_rx=True)
    initial = read_one_ctrl_reply(ser, rx_buf, timeout_s=2.0)
    print(f"[STEP 1] Initial Mega status: {OPCODE_NAMES.get(initial, str(initial))}")
    if initial not in (pzv.CMD_STATUS_UNHOMED, pzv.CMD_STATUS_FAULT, pzv.CMD_STATUS_UNCONFIGURED):
        print("[INFO] Run this test right after boot (STATE_UNHOMED) or after E-stop/fault.")
        return 1

    # Craft a 0x5B packet whose capId, pixelX, pixelY all contain 0xB4 (CMD_REARM_HOME)
    evil_pkt = pack_single_target(150.0, 150.0, 1, cap_id=0xB4, px_x=0xB4B4, px_y=0xB4B4)
    print(f"[STEP 2] Sending rejected 18B 0x5B packet containing 5x 0xB4 payload bytes...")
    ser.write(evil_pkt)
    ser.flush()
    rep = read_one_ctrl_reply(ser, rx_buf, timeout_s=1.0)
    print(f"         RX reply: {OPCODE_NAMES.get(rep, str(rep))}")

    time.sleep(0.3)
    send_ctrl(ser, pzv.CMD_QUERY_STATUS, reset_rx=True)
    rx_buf.clear()
    after = read_one_ctrl_reply(ser, rx_buf, timeout_s=2.0)
    print(f"[STEP 3] Status after rejected packet: {OPCODE_NAMES.get(after, str(after))}")
    if after == initial:
        print("[PASS] Zero stray re-arms! Mega cleanly drained rejected 0x5B body and stayed safe.")
        return 0
    print(f"[FAIL] Mega state changed from 0x{initial:02X} to {after} after rejected 0x5B packet!")
    return 1


def run_rearm(ser, timeout_s: float = 35.0) -> int:
    rx_buf = bytearray()
    print("[TX] Sending CRC16-framed CMD_REARM_HOME (0x5C/0xB4)...")
    send_ctrl(ser, pzv.CMD_REARM_HOME, reset_rx=True)
    t0 = time.monotonic()
    last_poll = t0
    while time.monotonic() - t0 < timeout_s:
        now = time.monotonic()
        if now - last_poll >= 0.5:
            send_ctrl(ser, pzv.CMD_QUERY_STATUS)
            last_poll = now
        for code in drain_ctrl_replies(ser, rx_buf):
            dt = now - t0
            print(f"  [{dt:5.2f}s] RX: {OPCODE_NAMES.get(code, f'0x{code:02X}')}")
            if code == pzv.CMD_STATUS_READY:
                print(f"[PASS] Mega homed and READY in {dt:.2f} s!")
                return 0
            if code in (pzv.CMD_HARD_FAULT, pzv.CMD_STATUS_FAULT, pzv.CMD_STATUS_UNCONFIGURED):
                print("[FAIL] Mega rejected re-arm or faulted (check 12V, E-Stop, Z-retract switch, CAL_VERIFIED).")
                return 1
        time.sleep(0.015)
    print("[FAIL] Timed out waiting for Mega homing to finish.")
    return 1


def run_single_pick(ser, x_mm: float, y_mm: float, color: int, simulate_cut: bool = False) -> int:
    if not (pzv.SAFE_PICK_MIN_X_MM <= x_mm <= pzv.SAFE_PICK_MAX_X_MM and
            pzv.SAFE_PICK_MIN_Y_MM <= y_mm <= pzv.SAFE_PICK_MAX_Y_MM):
        print(f"[ERROR] ({x_mm}, {y_mm}) is outside safe pick bounds 18..282 mm.", file=sys.stderr)
        return 2

    rx_buf = bytearray()
    pkt = pack_single_target(x_mm, y_mm, color)
    ser.reset_input_buffer()
    print(f"[TX] Dispatching 18B PROTOCOL_SINGLE_MAGIC (0x5B) -> ({x_mm:.1f}, {y_mm:.1f}) mm, color/bin={color}")
    ser.write(pkt)
    ser.flush()

    ack_code = read_one_ctrl_reply(ser, rx_buf, timeout_s=1.0)
    if ack_code != pzv.CMD_BATCH_ACK:
        got = OPCODE_NAMES.get(ack_code, f"0x{ack_code:02X}") if ack_code is not None else "TIMEOUT"
        print(f"[FAIL] Expected framed CMD_BATCH_ACK (0xA1), got {got}")
        return 1
    print("  [ 0.00s] RX: CMD_BATCH_ACK (0xA1) -> Mega moving to cap!")

    t0 = time.monotonic()
    last_ping = t0
    cut_done = False

    while time.monotonic() - t0 < 25.0:
        now = time.monotonic()
        dt = now - t0
        if simulate_cut and dt >= 1.0:
            if not cut_done:
                cut_done = True
                print(f"  [{dt:5.2f}s] [TEST] STOPPING HEARTBEATS NOW! Watch Mega finish this 1 cap, park (0,0), & halt...")
        elif now - last_ping >= pzv.HEARTBEAT_INTERVAL_S:
            send_ctrl(ser, pzv.CMD_HEARTBEAT_PING)
            last_ping = now

        for code in drain_ctrl_replies(ser, rx_buf):
            print(f"  [{dt:5.2f}s] RX: {OPCODE_NAMES.get(code, f'0x{code:02X}')}")
            if not simulate_cut and code == pzv.CMD_AWAIT_NEXT:
                print(f"  [{dt:5.2f}s] TX: framed CMD_FINISH_SESSION (0xB6) -> parking at (0,0)")
                send_ctrl(ser, pzv.CMD_FINISH_SESSION)
            elif not simulate_cut and code == pzv.CMD_BATCH_COMPLETE:
                print(f"[PASS] Full closed-loop single-cap handshake completed in {dt:.2f} s!")
                return 0
            elif simulate_cut and code == pzv.CMD_RECOVERY_HALT:
                pass
            elif code in (pzv.CMD_HARD_FAULT, pzv.CMD_STATUS_FAULT, pzv.CMD_STATUS_UNHOMED, pzv.CMD_STATUS_UNCONFIGURED):
                print("[FAIL] Mega reported fault during single-pick test.")
                return 1

        if simulate_cut and dt >= 15.0:
            rx_buf.clear()
            send_ctrl(ser, pzv.CMD_QUERY_STATUS, reset_rx=True)
            r = read_one_ctrl_reply(ser, rx_buf, timeout_s=1.0)
            if r == pzv.CMD_STATUS_FAULT:
                print("[PASS] Mega finished active cap, parked at (0,0), and latched FAILSAFE_HALT (0xB3)!")
                print("       Run '--mode rearm' when ready to re-home.")
                return 0
            print("[WARN] Mega did not report CMD_STATUS_FAULT after 15 s; re-run ping or inspect ENABLE_AUX_SERIAL1_DEBUG=1.")
            return 1
        time.sleep(0.015)

    print("[FAIL] Timed out waiting for cycle completion.")
    return 1


def main():
    parser = argparse.ArgumentParser(description="Stage 7A: Pi <-> Mega Direct USB-B Framed CRC16 Protocol Tester")
    parser.add_argument(
        "--mode", required=True,
        choices=("ping", "rearm", "single-pick", "uart-cut-test", "reject-resync-test"),
    )
    parser.add_argument("--serial-port", default=pzv.DEFAULT_SERIAL_PORT)
    parser.add_argument("--boot-wait-s", type=float, default=2.2,
                        help="Seconds to wait after USB-B open for ATmega16U2/CH340 bootloader settle (default: 2.2)")
    parser.add_argument("--x", type=float, default=150.0, help="Target board X in mm (18..282)")
    parser.add_argument("--y", type=float, default=150.0, help="Target board Y in mm (18..282)")
    parser.add_argument("--color", type=int, choices=(1, 2, 3, 4), default=1,
                        help="1=Red, 2=Yellow, 3=Green, 4=Blue")
    args = parser.parse_args()

    ser, _ = open_serial_or_exit(args.serial_port, boot_wait_s=args.boot_wait_s)
    try:
        if args.mode == "ping":
            rc = run_ping(ser)
        elif args.mode == "reject-resync-test":
            rc = run_reject_resync_test(ser)
        elif args.mode == "rearm":
            rc = run_rearm(ser)
        elif args.mode == "single-pick":
            rc = run_single_pick(ser, args.x, args.y, args.color, simulate_cut=False)
        else:
            rc = run_single_pick(ser, args.x, args.y, args.color, simulate_cut=True)
    finally:
        ser.close()
    sys.exit(rc)


if __name__ == "__main__":
    main()
```

### 7.8 Stage 7B — 3.5" SPI LCD Framebuffer & XPT2046 Touch Calibrator (`pi_05_lcd_touch_test.py`)

- **Repository Path:** `firmware/bringup/pi_05_lcd_touch_test.py`
- **Target Device / Role:** Raspberry Pi Zero 2 W + 3.5" SPI Touch LCD V3.0 (V2)
- **Length:** 150 lines
- **Upload / Execution Notes:** Verify color bars, 4 corner crosshairs, and sidebar hitboxes (`PAUSE`, `REARM`, `VIEW`); record any `--touch-swap-xy` / `--touch-invert-*` flags.

```python
#!/usr/bin/env python3
# =========================================================================
# Stage 7B Bench Test: 3.5" SPI Touch LCD (/dev/fb0) & XPT2046 Touch Calibrator
# Purpose:
#   1. Verifies framebuffer rendering (auto-detecting 16-bpp RGB565 vs 32-bpp
#      BGRA32) by drawing a crisp 480x320 calibration screen with 4 corner
#      crosshairs and the 3 CapSorter sidebar buttons.
#   2. Reads live XPT2046 resistive touch events and prints raw ADC values
#      (raw_x, raw_y) plus mapped (px, py) & detected button hits so you can
#      confirm whether --touch-swap-xy / --touch-invert-x / --touch-invert-y
#      are needed for your exact 3.5" V3.0 panel.
#
# Usage:
#   python3 pi_05_lcd_touch_test.py --fb-device /dev/fb0
#   python3 pi_05_lcd_touch_test.py --snapshot stage7_lcd_test.png   # offline test
# =========================================================================
import argparse
import os
import select
import struct
import sys

import cv2
import numpy as np

V2_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "v2_pizero2w"))
if V2_DIR not in sys.path:
    sys.path.insert(0, V2_DIR)

import lcd_hud as hud_mod


def render_test_pattern(last_tap=None) -> np.ndarray:
    img = np.full((hud_mod.LCD_HEIGHT, hud_mod.LCD_WIDTH, 3), hud_mod.COL_BG, dtype=np.uint8)
    w, h = hud_mod.LCD_WIDTH, hud_mod.LCD_HEIGHT

    # Outer border + RGB color verification bars
    cv2.rectangle(img, (2, 2), (w - 3, h - 3), hud_mod.COL_CYAN, 2)
    bars = [((40, 40, 240), "RED"), ((20, 210, 240), "YLW"),
            ((80, 210, 40), "GRN"), ((240, 120, 40), "BLU")]
    for i, (bgr, name) in enumerate(bars):
        x0 = 40 + i * 64
        cv2.rectangle(img, (x0, 90), (x0 + 56, 130), bgr, -1)
        cv2.putText(img, name, (x0 + 10, 115), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (15, 15, 15), 2, cv2.LINE_AA)

    cv2.putText(img, "STAGE 7B: 3.5-INCH SPI LCD & TOUCH TEST", (28, 42),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, hud_mod.COL_WHITE, 1, cv2.LINE_AA)
    cv2.putText(img, "Tap corners & right buttons to verify alignment", (28, 68),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, hud_mod.COL_AMBER, 1, cv2.LINE_AA)

    # 4 Corner Crosshairs
    for cx, cy, lbl in [(20, 20, "TL"), (w - 20, 20, "TR"), (w - 20, h - 20, "BR"), (20, h - 20, "BL")]:
        cv2.drawMarker(img, (cx, cy), hud_mod.COL_EMERALD, cv2.MARKER_CROSS, 18, 2)
        cv2.putText(img, lbl, (cx - 10, cy + (22 if cy < 50 else -12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, hud_mod.COL_EMERALD, 1, cv2.LINE_AA)

    # Exact CapSorter HUD button hitboxes
    for key, (x0, y0, x1, y1) in hud_mod.TOUCH_BUTTONS.items():
        cv2.rectangle(img, (x0, y0), (x1, y1), hud_mod.COL_PANEL, -1)
        cv2.rectangle(img, (x0, y0), (x1, y1), hud_mod.COL_CYAN, 2)
        cv2.putText(img, key.upper(), (x0 + 42, (y0 + y1) // 2 + 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, hud_mod.COL_WHITE, 1, cv2.LINE_AA)

    if last_tap is not None:
        px, py, raw_x, raw_y, btn = last_tap
        cv2.circle(img, (px, py), 10, hud_mod.COL_ORANGE, 2)
        info = f"TAP px=({px},{py}) raw=({raw_x},{raw_y}) btn={btn or 'NONE'}"
        cv2.putText(img, info, (24, 175), cv2.FONT_HERSHEY_SIMPLEX, 0.42, hud_mod.COL_WHITE, 1, cv2.LINE_AA)

    return img


def main():
    parser = argparse.ArgumentParser(description="Stage 7B: 3.5-inch SPI LCD & XPT2046 Touch Test")
    parser.add_argument("--fb-device", default="/dev/fb0")
    parser.add_argument("--touch-device", default="auto")
    parser.add_argument("--touch-swap-xy", action="store_true")
    parser.add_argument("--touch-invert-x", action="store_true")
    parser.add_argument("--touch-invert-y", action="store_true")
    parser.add_argument("--snapshot", help="Write 480x320 test pattern PNG and exit")
    args = parser.parse_args()

    if args.snapshot:
        cv2.imwrite(args.snapshot, render_test_pattern((390, 228, 3200, 2700, "pause")))
        print(f"[OK] Saved LCD test pattern -> {args.snapshot}")
        return

    hud = hud_mod.CapSorterLCDHUD(
        fb_device=args.fb_device,
        touch_device=args.touch_device,
        touch_swap_xy=args.touch_swap_xy,
        touch_invert_x=args.touch_invert_x,
        touch_invert_y=args.touch_invert_y,
    )
    print(f"[LCD] Framebuffer: {args.fb_device} (detected {hud._fb_bpp}-bpp)")
    if os.path.exists(args.fb_device):
        hud._blit_framebuffer(render_test_pattern())
        print("[OK] Test pattern written to LCD! Verify colors (RED, YLW, GRN, BLU) look right.")
    else:
        print(f"[WARN] {args.fb_device} not found; check dtoverlay=piscreen,drm in /boot/firmware/config.txt")

    dev_path = hud._find_touch_input_device()
    if not dev_path or not os.path.exists(dev_path):
        print("[WARN] No XPT2046/ADS7846 touch input device found under /dev/input/event*.")
        return

    print(f"[TOUCH] Listening on {dev_path} (tap screen corners & buttons; Ctrl+C to exit)...")
    ev_fmt = "llHHi"
    ev_size = struct.calcsize(ev_fmt)
    raw_x, raw_y = 2048, 2048
    fd = os.open(dev_path, os.O_RDONLY | os.O_NONBLOCK)
    try:
        while True:
            rlist, _, _ = select.select([fd], [], [], 0.25)
            if not rlist:
                continue
            try:
                data = os.read(fd, ev_size * 16)
            except BlockingIOError:
                continue
            for off in range(0, len(data) - (len(data) % ev_size), ev_size):
                _, _, ev_type, code, value = struct.unpack(ev_fmt, data[off:off + ev_size])
                if ev_type == 3:
                    if code == 0:
                        raw_x = value
                    elif code == 1:
                        raw_y = value
                elif ev_type == 1 and code == 330 and value == 0:
                    ax, ay = (raw_y, raw_x) if args.touch_swap_xy else (raw_x, raw_y)
                    x_min, x_max, y_min, y_max = hud.touch_cal
                    nx = (ax - x_min) / max(1.0, (x_max - x_min))
                    ny = (ay - y_min) / max(1.0, (y_max - y_min))
                    if args.touch_invert_x:
                        nx = 1.0 - nx
                    if args.touch_invert_y:
                        ny = 1.0 - ny
                    px = int(min(hud_mod.LCD_WIDTH - 1, max(0, nx * hud_mod.LCD_WIDTH)))
                    py = int(min(hud_mod.LCD_HEIGHT - 1, max(0, ny * hud_mod.LCD_HEIGHT)))
                    btn = hud_mod.hit_test_touch_button(px, py)
                    print(f"[TAP] raw=({raw_x:4d}, {raw_y:4d}) -> screen=({px:3d}, {py:3d}) | button={btn or 'NONE'}")
                    if os.path.exists(args.fb_device):
                        hud._blit_framebuffer(render_test_pattern((px, py, raw_x, raw_y, btn)))
    except KeyboardInterrupt:
        print("\n[EXIT] Stopped Stage 7B LCD test.")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
```

---

## Section 8: Automated SIL Verification Evidence & Pre-Build Validation Gate

### 8.1 Automated Regression & Software-in-the-Loop (SIL) Test Suite
Executing `python -m unittest discover -s firmware/tests -v` runs **55 automated unit, protocol, safe-boot, 1/4 AVR, optical, HUD, bring-up, and closed-loop SIL tests** (`firmware/tests/test_validation.py`) — **55/55 passing in ~6.3 s**:

- **Protocol & CRC16 Parity:** 21-opcode C/Python parity, struct sizes (`5 B` control frame `0x5C`/`0x5D`, `6 B` batch header, `15 B` target, `18 B` single frame), non-blocking `RX_DISCARD` rejected-body draining (`--mode reject-resync-test`), and **100.00% (15,000/15,000)** fault-injection rejection across single-bit, double-bit, and 3–16 bit burst corruptions.
- **Calibration & Optical Accuracy (8×8 workspace grid, $N=64$, 14 full-FOV checkerboard poses):**
  - **V2 160° IMX219 Fisheye (`640×480`):** Calibration `RMS = 0.1039 px`; mean localization error cut **24.4×** (`7.15 → 0.29 mm`), max corner error cut **40.4×** (`20.40 → 0.51 mm`), `64/64` detected.
  - **V2 Pinhole USB (`640×480`):** `RMS = 0.0713 px`, rectified mean `0.29 mm` (`0.42 mm` max), `64/64` detected.
  - **V1 4-Pt DLT (`320×240`):** Rectilinear mean `0.43 mm` (`0.64 mm` max), `64/64` detected; projected `(W/2, H/2)` optical center verified.
  - **Radial Cap-Height Parallax (`h_cap = 13.0 mm`, `H_cam = 200..400 mm`):** Analytical compensation collapses `5.88–12.22 mm` (`r = 175 mm`) / `6.27–12.98 mm` (safe corner `r = 186.68 mm`) / `7.13–14.75 mm` (board corner `r = 212.13 mm`) down to `0.08–0.43 mm` (**62.5×–116.8×** reduction); fail-closed unless `H_cam > h_cap > 0`.
  - **Strict Calibration & Homography Validation:** Rejects `< 12` images, `cond(H_norm) > 50`, Jacobian `scale_ratio > 2.5`, missing/failing `≥ 4` interior check points, and bow-tie/CCW/rotated/out-of-bounds/sliver quads.
- **Touching Same-Color Cluster Separation (`30.5 mm` center spacing):**
  - Naive contour centroiding: `0.0%` F1 on all touching configurations.
  - V1 `L1` Chamfer (`25.0 KiB`): `100.0%` F1 on isolated, pairs, triangles, and `2×2` quads (`0.60–2.54 mm`); `82.4%` F1 (`7/9`) on dense `3×3` cluster.
  - V2 Gap-Preserving `L2` Euclidean: **100.0% F1 across all 5 benchmarks** including dense `3×3` (`0.12–0.79 mm` mean error).
- **Monte Carlo Closed-Loop Policy Ablation ($N = 50$ cluttered boards, `600` caps, physical jaw-bump simulation, exact Mega kinematics):**
  - Open-Loop Greedy Batch: `67.5%` sorted (`405/600`), `603` bumps, `38` double pinches, `13.06 s/cap`.
  - Home-Park Re-Imaging: `100.0%` sorted (`600/600`), `280` bumps, `0` double pinches, `855.6 mm/cap`, `13.98 s/cap` (V2).
  - **Full CapSorter (Bin-Side Re-Imaging + X-Jaw Peeling):** **100.0% sorted (`600/600`)**, `54.7%` zero-contact clean picks, lowest bumps (`277`, `-54.1%`), `510.6 mm/cap` (`-40.3%` travel), **`9.48 s/cap` (`6.33 caps/min`, `-32.2%` faster than home-park)** on V2 (`10.76 s/cap` on V1 — the `1.28 s/cap` gap equals `+0.91 s` bin-drop overhang plus `+0.37 s/cap` amortized from Scan #0 and `1.70` clear-FOV parks). *(Note: The pre-remediation SIL baseline recorded `2/600` = `0.33%` rare double-pinches when the `±35 mm` bridge occlusion mask transiently hid one outer cap of a tight horizontal triple; post-review firmware now implements `TOOL_OFFSET`-shifted occluded obstacle ghost persistence (`build_occluded_obstacle_ghosts()` / `buildObstaclePoolWithGhosts()`) and `r_check = 17.5 mm`, directly resolving that edge case in the 55-test suite.)*
- **End-to-End SIL & Safety Invariants:** Verified `STATE_UNHOMED` safe boot (`0xB7`), `MEGA_CALIBRATION_VERIFIED` (`0xB8`), `Z_LIMIT_IS_OVERTRAVEL = 0`, `PWM_GRIP_HOLD = 370`, `1/4` microstep (`20.0 steps/mm`, `1400/3000/400`, `REZERO_ON_SESSION_FINISH = 1`), non-zero `TOOL_OFFSET (16.5, 11.0) mm` shifted occlusion & ghosts, mid-cap UART cut (finishes ONLY active cap → parks `(0,0)` → `FAILSAFE_HALT` → RX-flushed 5B `CMD_REARM_HOME`), mid-session LCD pause/resume preserving retry/quarantine state, `~15 ms` decoupled RX poll + `<= 1.5 s` park liveness refreshes, `5 fps` dirty-throttled SPI LCD HUD + `suspend_blit()` + 2-tap `RE-ARM`, genuine Mega `udev` rules + `capsorter_vision.service`, V1 BFS overflow & `373.0 KiB / 512 KiB RAM2` DMAMEM budget, Stage 3 jog & `loopMaxUs` checks, and verbatim HTML code-vault parity + zero banned claims.

### 8.2 Mandatory Physical Bench Validation Gate (Before Relying on Hardware)
- [ ] Confirm exact hardware SKUs (SMPS, bucks, TMC2208 carrier `R_sense`, NEMA 17, MG90S servo voltage/`PWM_GRIP_HOLD < 250 mA` holding current, `10A/4A/3A/2A` fuses, `16/18/20 AWG` wire gauges, external `2.2–4.7 kΩ + 100 nF` RC pull-ups, matte dark grey board coating) and compile with pinned toolchains (`MEGA_CALIBRATION_VERIFIED = 1` only after Stage 2/3).
- [ ] Measure all power rails, transients, motor current (`V_ref = 1.14 V` for `0.75 A`), and driver/servo temperatures under simultaneous load (V2: confirm `vcgencmd get_throttled == 0x0` on always-on `12V→5.1V/3A` Branch C buck, Mega `5V ≥ 4.75 V`, Star GND `< 0.5 Ω`, and concrete USB backfeed guard before flashing; V1: verify shifted `RX1` levels at Mega `5V` and Teensy `3.3V`).
- [ ] Verify `/dev/fb0` (`480×320`, `5 fps` HUD + exact ILI9486 IC), XPT2046 touch flags, `/dev/capsorter_mega` (`-hupcl`, genuine `2341`/`2a03` udev), `capsorter_vision.service`, `STATE_UNHOMED` safe boot, `--mode reject-resync-test`, and clean USB-B unplug/replug `LINK_LOST` + 2-tap touchscreen `RE-ARM` (`0xB4`).
- [ ] Bench-test hardwired dual-pole E-stop and RC-filtered X/Y/Z NC limit switches (`Z_LIMIT_IS_OVERTRAVEL = 0` top-retracted verification), measure real mechanical stop distance at `70 mm/s` and Stage 3 `loopMaxUs`, verify Z counterbalance spring behavior when 12V cuts, and confirm deliberate re-arm + re-home is required.
- [ ] Measure physical `STEPS_PER_MM_X/Y` (`20.0` nominal @ `1/4`), `TOOL_OFFSET_X/Y_MM`, `BIN_X/Y_MM`, `BRIDGE_OCCLUSION_HALF_MM`, `H_cam`, and actual Pi latency (`pi_03_verify_mm_coordinates.py --benchmark-hud`); calibrate installed camera with `≥ 12` full corner-spanning checkerboard poses + `≥ 4` interior check points (`RMS < 1.0 px`) and verify `< ±2.5 mm` ruler accuracy across all corners.
- [ ] Complete all 5 live physical acceptance tests in Stage 8 (scattered caps, touching pairs & 3-cap peeling, 30 mm mid-cycle neighbor nudge re-acquisition, `TOOL_OFFSET`-shifted bridge-occlusion reveal + taped-cap 3-attempt quarantine, and pause/USB-unplug/E-stop fault recovery with 2-tap `RE-ARM`).
