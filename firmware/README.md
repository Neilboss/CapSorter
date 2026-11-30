# CapSorter Firmware Vault

> **Status: Pre-Validation Engineering Firmware.** Static review fixes have been applied, but no physical bench tests have been completed yet. Do not treat this repository as production-validated until exact hardware SKUs are confirmed and the full bench validation checklist below has passed.

## Directory Structure

```
firmware/
├── README.md                 # Firmware documentation, pinned toolchain, safety & validation checklist
├── HARDWARE_BRINGUP_GUIDE.md # Step-by-step physical bench testing manual (Stages 0-8)
├── bringup/                  # Staged bench-test sketches & Python vision/UART/LCD tools
│   ├── mega_01_switches_estop/       # Stage 1: Zero-motion NC limit switch & E-stop verifier
│   ├── mega_02_servo_calibration/    # Stage 2: Interactive PCA9685 Z-axis & gripper tick calibrator
│   ├── mega_03_stepper_homing_test/  # Stage 3: Stepper polarity, homing, STEPS_PER_MM, offsets & bins
│   ├── pi_01_camera_detect_preview.py     # Stage 4: Live camera cap bounding-box & HSV preview
│   ├── pi_02_capture_and_mark_corners.py  # Stage 5: Checkerboard capture & 4-corner coordinate marker
│   ├── pi_03_verify_mm_coordinates.py     # Stage 6: Calibrated (X, Y) mm, parallax & clearance verifier
│   ├── pi_04_uart_link_test.py            # Stage 7A: Pi <-> Mega binary UART ping, 1-cap & cut tester
│   └── pi_05_lcd_touch_test.py            # Stage 7B: 3.5" SPI LCD framebuffer & XPT2046 touch calibrator
├── common/
│   └── packet_protocol.h     # Shared binary packet structures, handshake opcodes, CRC16-CCITT & limits
├── mega_motion/
│   └── mega_motion.ino       # Arduino Mega 2560 motion sequencer, X/Y/Z NC limits, E-stop sense & fail-safe halt
├── v1_esp32cam/
│   └── esp32cam_uart.ino     # ESP32-CAM (AI-Thinker) OV2640 QVGA RGB565 frame streamer (zero-init config + PSRAM)
├── v1_teensy41/
│   └── teensy_vision.cpp     # Teensy 4.1 HSV vision, 4-pt fiducial homography solver, area-sorted NMS & planner
├── v2_pizero2w/
│   ├── pi_zero_vision.py     # Raspberry Pi Zero 2 W OpenCV vision pipeline, USB-B auto-detect & planner
│   ├── lcd_hud.py            # Lightweight 480x320 native SPI LCD RGB565 HUD & XPT2046 touch UI
│   ├── 99-capsorter-mega.rules # Persistent udev symlink (/dev/capsorter_mega + -hupcl; genuine Mega 2341/2a03 active, clones commented)
│   ├── capsorter_vision.service # Systemd unit for headless Pi Zero 2 W auto-start
│   ├── fisheye_calibrate.py  # Checkerboard intrinsic (fisheye / pinhole) + 4-corner homography calibration CLI
│   └── calibration.npz       # Explicitly marked uncalibrated placeholder (fails closed until bench calibrated)
└── tests/
    └── test_validation.py    # 55 automated unit, protocol, safe-boot, 1/4 AVR, SIL sim, bringup & doc-sync tests
```

## Target Hardware & Pin Mapping Summary

| Subsystem | Target Board | Processor / OS | Interface / Baud Rate | Logic Level & Safety |
| :--- | :--- | :--- | :--- | :--- |
| **V1 Camera Streamer** | ESP32-CAM (AI-Thinker, PSRAM) | ESP32-D0WDQ6 (240 MHz) | UART2 @ 921,600 Baud | **3.3V ONLY** |
| **V1 Vision & Planner** | Teensy 4.1 | NXP i.MX RT1062 Cortex-M7 (600 MHz) | Serial2 @ 921,600, Serial1 @ 115,200 | **3.3V ONLY — NO pins are 5V tolerant.** Route BOTH TX1 & RX1 through bidirectional 3.3V/5V shifter |
| **V2 Vision & HMI** | Raspberry Pi Zero 2 W + 3.5" SPI Touch LCD V3.0 | BCM2710A1 4× Cortex-A53 (1.0 GHz, OS Lite) | GPIO 1–26 SPI0 (`piscreen,drm` `/dev/fb0` + XPT2046); Micro-USB OTG → USB-A-to-USB-B (`/dev/capsorter_mega`) @ 115,200 | **Power Pi via `PWR IN` Micro-USB** (from always-on `12V → 5.1V/3A` Branch C DC-DC buck tapped upstream of E-Stop Pole 1 via `2 A` fuse; LCD covers Pins 1–26). Connect directly to Mega USB-B (no shifter needed); **leave Mega `5V`/`VIN` unpowered externally** & enforce a concrete USB backfeed guard when flashing! |
| **Motion & Safety** | Arduino Mega 2560 Rev3 | Microchip ATmega2560 (16 MHz AVR) | V2: USB-B `Serial` (`VISION_USE_USB_SERIAL 1`) / V1: `Serial1` (`0`) @ 115,200 Baud, I2C (Pins 20/21) | 5.0V Native (V2 powered over USB-B `500 mA` polyfuse; V1 fed regulated 5V to `5V` pin, **NOT `VIN`**) |
| **Servo PWM Controller** | PCA9685 16-Channel | NXP PCA9685 I2C (Address 0x40) | I2C (Mega Pins 20 SDA, 21 SCL, Pin 9 OE) | `VCC` 5.0V (Mega logic), `V+` 5.0V/5A separate regulated rail (Branch B buck); common star GND |
| **Stepper Drivers** | 2× TMC2208 Carrier | Trinamic TMC2208 (MS1=GND, MS2=VIO -> 1/4; 256 MicroPlyer) | STEP/DIR/EN via Mega Pins 2,3,5,6,8 | Logic 5.0V, VMOT 12.0V (`4 A` Branch A fuse); inspect exact carrier `R_sense` before setting `V_ref` (`1.14 V` for `0.75 A` at `0.11 Ω`) |

## Pinned Toolchain & Library Versions (Recommended Baseline)

Pin exact cores and libraries before building so `camera_config_t` fields, `AccelStepper` timing, and OpenCV APIs remain reproducible:

| Target | Core / Runtime | Libraries |
| :--- | :--- | :--- |
| **ESP32-CAM (V1)** | `arduino-esp32` **2.0.17** (Board: AI Thinker ESP32-CAM, PSRAM: Enabled) | Bundled `esp32-camera` 2.0.x |
| **Teensy 4.1 (V1)** | Teensyduino **1.59** (Arduino IDE 2.3.x / CLI) | Standard Teensy core |
| **Arduino Mega 2560 (V1 & V2)** | `arduino:avr` **1.8.6** | `AccelStepper` **1.64**, `Adafruit PWM Servo Driver Library` **3.0.2** |
| **Raspberry Pi Zero 2 W (V2)** | Raspberry Pi OS **Lite** Bookworm (64-bit, Python 3.11) | `opencv-python` 4.x, `numpy` 1.24+, `pyserial` 3.5, `picamera2` 0.3.x *(native OpenCV RGB565 HUD needs zero Desktop/Chromium)* |

## Critical Safety, Electrical & Protocol Specifications

1. **Hardwired Emergency Stop (Primary Safety Path) & Safe Boot (`STATE_UNHOMED`)**: A dual-pole latching NC mushroom E-stop must **hard-cut 12V actuator power** feeding Branch A (TMC2208 `VMOT`, `4 A` fuse) and Branch B (`5V/5A` servo buck input, `3 A` fuse) independently of firmware. Pole 2 connects as an NC auxiliary contact to **Mega Pin 25 (`PIN_ESTOP`)** with an external `2.2–4.7 kΩ` pull-up + `100 nF` RC filter so firmware latches `STATE_HARD_FAULT`, disables `PIN_STEPPER_EN` (`HIGH`) and `PIN_SERVO_OE` (`HIGH`), notifies the host (`0xEF` framed in 5B `0x5D` CRC16-CCITT), and requires physical E-stop release plus explicit operator re-arm (`CMD_REARM_HOME` `0xB4` in 5B `0x5C` frame) and re-homing before any motion can resume. Mega boots into `STATE_UNHOMED` (`CMD_STATUS_UNHOMED = 0xB7`, no `homeAxes()` in `setup()`, actuators disabled) with `#define MEGA_CALIBRATION_VERIFIED 0` fail-closed guard (`CMD_STATUS_UNCONFIGURED = 0xB8`). Account mechanically (counterbalance spring / compliant stop) for Z-axis loss of holding torque when servo power is removed.
2. **Polled NC Limit Switches (X, Y, Z)**: Mega Pins 22 (`X`), 23 (`Y`), and 24 (`Z`) sit on ATmega2560 Port A (`PA0`–`PA2`), which has **no external or pin-change interrupts**. Wire external `2.2–4.7 kΩ` pull-ups + `100 nF` RC filters on Pins 22–25; firmware polls all three limits in `loop()` using `millis()`-timed persistence debouncing (`LIMIT_DEBOUNCE_MS = 8 ms` + >=3 samples; `ESTOP_DEBOUNCE_MS = 4 ms` + >=2 samples). Under default `Z_LIMIT_IS_OVERTRAVEL = 0`, Pin 24 serves as a top-retracted confirmation switch verifying safe Z clearance before XY motion (set `1` only for temporary overtravel-only bring-up). Do not claim `<10 µs` ISR stop times; measure actual mechanical stop time and distance on the bench.
3. **Explicit Startup Handshake, 5B Control Frames & Step-Bounded Homing**: Host↔Mega control commands travel in 5-byte CRC16-CCITT frames (`0x5C` Host→Mega / `0x5D` Mega→Host), and rejected `0x5B`/`0x5A` bodies are drained cleanly. Homing runs at `400 steps/s` (`20 mm/s` nominal at `1/4` microstep = `20.0 steps/mm`) with explicit step bounds (`MAX_HOMING_SEEK_X_MM = 395 mm`, `MAX_HOMING_SEEK_Y_MM = 325 mm`) and `REZERO_ON_SESSION_FINISH = 1` (`≤ 25 mm` session-end switch check) so a broken switch or belt slip cannot drive continuously into a hard stop. `HOMING_TIMEOUT_MS` is derived at `23,000 ms` (`395 mm / 20 mm/s = 19.75 s` + `3.25 s` margin). Vision hosts poll `CMD_QUERY_STATUS` (`0xB0`), handle `CMD_STATUS_UNHOMED` (`0xB7`) / `CMD_STATUS_UNCONFIGURED` (`0xB8`), and **wait for `CMD_STATUS_READY` (`0xB1`)** before sending any target. V1 accepts `REARM` over USB Serial (plus an optional Pin 2 pushbutton when `ENABLE_V1_REARM_BTN = 1`) to emit `CMD_REARM_HOME` (`0xB4`).
4. **Closed-Loop Bin-Side Re-Imaging & Continuous Coordinates**: Caps may sit anywhere on the continuous 300 × 300 mm matte dark grey plate (replacing bare plywood to eliminate warm wood-grain HSV overlap; no cell-center snapping). Vision hosts dispatch one CRC16-CCITT verified `CapTarget` at a time via `PROTOCOL_SINGLE_MAGIC` (`0x5B`, 18 bytes total, with safe reachability bounds `18..282 mm`). Upon arriving over a color bin (`X = 355 mm`), Mega settles `120 ms` with Z raised and emits `CMD_SCAN_WINDOW_OPEN` (`0xA5` in 5B `0x5D` frame) so the overhead top-center camera captures a fresh vibration-free frame *in parallel* with the `800 ms` bin drop (`LOWER_BIN` → `RELEASE_CAP` → `RETRACT_Z`), immediately re-acquiring any neighboring caps bumped during the pick (with persistent retry/quarantine tracking across `PAUSED → RESUME`). V2 calibrates with `min_images = 12` (`cond(H_norm) ≤ 50`, Jacobian `≤ 2.5`, mandatory `≥ 4` interior check points) and separates touching same-color caps via Euclidean distance-transform peak detection (`cv2.distanceTransform`), V1 projects optical center `(W/2, H/2)` through `H` and uses two-pass chamfer peak splitting; both fail closed on parallax unless `camera_height_mm > cap_height_mm > 0`, apply X-axis jaw-footprint clearance-first peeling (`r_check = 17.5 mm`, `CAP_RADIUS_MAX_MM 16.0 mm + 1.5 mm pad`), apply `TOOL_OFFSET`-shifted bridge-occlusion masking (`occluded_board_y = BIN_Y - TOOL_OFFSET_Y_MM`, `±35 mm`) with persisted occluded obstacle ghosts, and perform clear-FOV verification parking (`CMD_PARK_FOR_SCAN` `0xB5` with `<= 1.5 s` incremental park liveness refreshes → `CMD_FINISH_SESSION` `0xB6`) plus 3-attempt missed-pick quarantine. Legacy multi-cap batches (`0x5A`, paced in 32-byte chunks with 2 ms pauses) remain supported.
5. **Dynamic Supervision, Guarded Heartbeat & Controlled Comms-Loss Finish-and-Park**: Realistic per-cap cycles at `70 mm/s` (`1400 steps/s` per axis, `2800` combined diagonal steps/s `< 4,000` AVR ceiling) and `150 mm/s²` (`3000 steps/s²`, `d_accel = 16.33 mm`, `d_trap_min = 32.67 mm`) range from **~5–13 s/cap** (including `1.92 s` fixed servo/settle dwells). V2 decouples RX polling to `~15 ms` (`RX_POLL_INTERVAL_S = 0.015`) while a guarded background heartbeat thread (`_GuardedHeartbeatSupervisor`) emits `0xF0` every `250 ms` under `_uart_lock` with a `3.5 s` vision liveness budget (`~4.7 s` combined worst-case cutoff with Mega `1.2 s` WDT; V2 timing numbers `~20 ms` CSI / `~25 ms` OpenCV are *estimated pending Stage 6 `--benchmark-hud`*); V1 interleaves `0xF0` pings mid-stream inside `receiveFrameWithHeartbeat()`. On UART heartbeat loss (`>1.2 s`), if a scanned target is already actively dispatched (`inActiveCapCycle`), the Mega finishes **only that one active commanded cycle** (cap possession is unverified unless optional `HAS_GRIP_SENSOR = 1` on Pin 26 is wired, which skips/aborts blind bin drops on verified miss/slip), then parks cleanly at **`(0, 0)`** (`STATE_FAILSAFE_PARKING`), disables steppers, emits `CMD_RECOVERY_HALT`, and latches `STATE_FAILSAFE_HALT` requiring explicit operator re-arm + re-home (no 3-ping auto-recovery). Hardwired E-stop and NC limits remain active throughout.
6. **Power Architecture & Driver Current Formula**: In V2, the 12V SMPS (`10 A` main fuse, `16 AWG`) feeds **Branch A** (steppers + LED light plate, `4 A` fuse, `18 AWG`) and **Branch B** (`5V/5A` servo buck, `3 A` fuse, `18–20 AWG`), while an **always-on `12V → 5.1V / 3A` DC-DC buck regulator** tapped **upstream of E-Stop Pole 1** (`2 A` fuse, `20 AWG ≤ 0.5 m` Micro-USB pigtail) feeds **Branch C** (`Pi PWR IN → LCD + IMX219 + Mega USB-B`, avoiding USB powerbank auto-shutoff/battery faults), all sharing a **common star ground** (`< 0.5 Ω`, NOT galvanically isolated). Do NOT tie an external 5V buck to Mega `5V` or `VIN` when V2 USB-B powers Mega (`VIN` requires 7–12V in V1 only); enforce a concrete USB backfeed guard when flashing Mega (unplug Pi OTG, or fit a Schottky OR diode / disconnect jumper / data-only USB cable). Inspect the exact sense resistor `R_sense` on your TMC2208 carrier (`V_ref = 1.14 V` yields `0.75 A RMS` at `R_sense = 0.11 Ω`) using the ADI/Trinamic Rev 1.13 equation:
   ```text
   I_RMS = (0.325 V / (R_sense + 0.03 Ω)) * (1 / √2) * (V_ref / 2.5 V)
   ```
   Verify exact servo SKU voltage (original TowerPro MG90S is rated at `4.8 V` nominal), compliant TPU/spring jaws + `PWM_GRIP_HOLD = 370` (`< 250 mA` holding current), wire gauges (`16/18/20 AWG`), branch fuses (`10 A / 4 A / 3 A / 2 A`), and PCA9685 `V+` terminal ratings.
7. **V2 3.5" SPI LCD (Bookworm OS Lite) & Direct Micro-USB OTG → Mega USB-B Setup**:
   - **OS & Native HUD (Do NOT install Desktop/Chromium on 512 MB RAM):** Keep Raspberry Pi OS Lite (64-bit Bookworm) so background browser memory never starves the 250 ms heartbeat or 800 ms bin-side scan window (`136.5 ms` raw SPI flush @ 18 MHz → `5 fps` default HUD with dirty-frame skipping, `suspend_blit()`, and 2-tap `RE-ARM` confirmation). Install [`v2_pizero2w/capsorter_vision.service`](v2_pizero2w/capsorter_vision.service) for headless systemd startup and configure `/boot/firmware/config.txt` with the kernel's native DRM overlay (do not use legacy `LCD-show` / `fbcp` scripts):
     ```ini
     dtparam=spi=on
     # Comment out vc4-kms-v3d if the 3.5" SPI LCD is the sole display:
     #dtoverlay=vc4-kms-v3d
     dtoverlay=piscreen,drm,speed=18000000,rotate=90
     ```
   - **Persistent Mega USB-B Rule (`ATmega16U2` Genuine Default) & `-hupcl`:** Genuine Arduino Mega 2560 Rev3 boards (`2341:0042`, `2341:0010`, `2a03:0042`) enumerate as `/dev/ttyACM0` and match [`v2_pizero2w/99-capsorter-mega.rules`](v2_pizero2w/99-capsorter-mega.rules) out of the box (generic `1a86:7523`/`10c4`/`0403` clone templates remain commented until pinned with `ATTRS{serial}` or `KERNELS` port path) so Mega binds to `/dev/capsorter_mega` with `HUPCL` disabled (`-hupcl`) to suppress DTR reset pulses on close/reopen:
     ```bash
     sudo cp firmware/v2_pizero2w/99-capsorter-mega.rules /etc/udev/rules.d/
     sudo udevadm control --reload-rules && sudo udevadm trigger
     python3 firmware/v2_pizero2w/pi_zero_vision.py --enable-lcd --fb-device /dev/fb0
     ```
   - **Wiring, Always-On Branch C Buck & DTR Safety:** Power Pi Zero 2 W through **`PWR IN` Micro-USB** using a short `≤ 0.5 m` (`20 AWG`) pigtail from the always-on **`12V → 5.1V / 3A` DC-DC buck regulator** tapped upstream of E-Stop Pole 1 (`2 A` branch fuse; the 3.5" LCD covers Header Pins 1–26). Connect Official Micro-USB OTG adapter (Pi inner `USB` DATA port) → shielded **USB-A-to-USB-B cable** → Mega USB-B (`VISION_USE_USB_SERIAL 1` mutes ASCII Serial prints on USB-B so `'['` `0x5B` never corrupts binary frames). Plug Mega USB-B before powering on `12V`, switch `12V` SMPS ON with E-Stop released (or power Branch C first), leave Mega `5V`/`VIN` unconnected externally, tie Mega/PCA9685/TMC2208 `GND` to SMPS/Buck `-V` Star Ground, enforce a USB backfeed guard when flashing Mega (unplug Pi OTG or fit Schottky OR diode / disconnect jumper / data-only USB cable), and note Mega boots safely into `STATE_UNHOMED` (`0xB7`, optional removable `10 µF` `RESET–GND` cap also prevents `FAILSAFE_HALT` reset).
8. **Fail-Closed Camera Calibration**:
   - **V2**: Run `fisheye_calibrate.py` with real checkerboard images and measured board fiducials for your exact camera and resolution:
     ```bash
     # 8MP IMX219 160-deg CSI camera (requires min_images >= 12 and >= 4 interior check points)
     python3 fisheye_calibrate.py --camera-type picamera2_imx219 --lens-model fisheye \
       --checkerboard-glob "calib_csi/*.png" --pattern 9x6 --square-mm 25 \
       --corners "u0,v0;u1,v1;u2,v2;u3,v3" --check-points-px "c0u,c0v;..." \
       --check-points-mm "100,100;..." --camera-height-mm 350 --cap-height-mm 13 \
       --tool-offset-x 0 --tool-offset-y 0 --out calibration_csi_imx219.npz

     # Standard USB webcam (separate pinhole calibration)
     python3 fisheye_calibrate.py --camera-type usb_v4l2 --lens-model pinhole \
       --checkerboard-glob "calib_usb/*.png" --pattern 9x6 --square-mm 25 \
       --corners "u0,v0;u1,v1;u2,v2;u3,v3" --check-points-px "c0u,c0v;..." \
       --check-points-mm "100,100;..." --camera-height-mm 350 --cap-height-mm 13 \
       --tool-offset-x 0 --tool-offset-y 0 --out calibration_usb.npz
     ```
     `pi_zero_vision.py` fails closed if calibration is missing, uncalibrated, or mismatched to the active camera/resolution.
   - **V1**: Measure the 4 board corner fiducials on the installed ESP32-CAM, update `BOARD_FIDUCIALS_PX` in `teensy_vision.cpp`, verify grid accuracy across board edges, and only then set `V1_CALIBRATION_VERIFIED` to `1`.

## Required Bench Validation Before Relying on Either Design

- [ ] Confirm exact hardware SKUs (SMPS, buck converters, TMC2208 carrier & `R_sense`, NEMA 17, MG90S servo voltage/`PWM_GRIP_HOLD` `< 250 mA` holding current, `10A/4A/3A/2A` fuses, wire gauges, external `2.2–4.7 kΩ` + `100 nF` RC pull-ups) and set `MEGA_CALIBRATION_VERIFIED = 1` / `V1_CALIBRATION_VERIFIED = 1` only after Stage 2/3/5 verification.
- [ ] Measure all power rails, transients, motor current, and driver/servo temperatures under simultaneous load (V2: confirm `vcgencmd get_throttled` = `0x0` on Pi always-on `5.1V/3A` Branch C buck `PWR IN` and Mega `5V` pin `>= 4.75 V` with 3.5" SPI LCD backlight + IMX219 + Mega active, plus Star GND `< 0.5 Ω`); in V1, verify UART logic levels at Mega `RX1` (5V) and Teensy `RX1` (3.3V).
- [ ] Verify `/dev/fb0` (480×320 RGB565, `5 fps` HUD + 2-tap `RE-ARM`), XPT2046 resistive touch calibration (`lcd_hud.py --demo`), `/dev/capsorter_mega` udev symlink (`-hupcl`), `capsorter_vision.service`, and clean USB-B unplug/replug `LINK_LOST` recovery + `STATE_UNHOMED` safe boot without unintended DTR boot-homing.
- [ ] Test hardwired E-stop and X/Y/Z limit switches during motion (both open and shorted wiring), measure stop time/distance, inspect Z-axis behavior when actuator power is cut, and verify deliberate re-arm + re-home is required.
- [ ] Test homing from multiple starting points including near maximum X/Y travel and verify no host sends motion data before `CMD_STATUS_READY`.
- [ ] Time short and long moves, run batches of increasing size through completion, and drop UART at every pick-and-place stage (including empty/missed picks) to confirm safe halt and zero unintended motion on link return.
- [ ] Calibrate each installed camera (CSI and/or USB separately with `min_images = 12`, `>= 4` mandatory interior check points, `--camera-height-mm`, `--cap-height-mm`, and `--tool-offset-x/y`), benchmark Pi vision+HUD timing (`pi_03_verify_mm_coordinates.py --benchmark-hud`), verify mapped coordinate accuracy across edges and lighting changes on the matte dark grey plate, and measure physical `STEPS_PER_MM` (`1/4` microstep, `20.0 nominal`), `TOOL_OFFSET_X/Y`, `BRIDGE_OCCLUSION_HALF_MM`, and X-jaw clearance footprint (`r_check = 17.5 mm`) under load.
- [ ] Bench-test touching same-color caps, deliberately nudge a neighboring cap 30 mm mid-cycle to confirm bin-side re-acquisition, test a cap under a bin's bridge strip to verify clear-FOV park reveal, and tape one cap down to confirm 3-attempt quarantine prevents infinite loops.
