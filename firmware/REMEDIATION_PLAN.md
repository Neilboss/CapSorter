# CapSorter Firmware, Safety & Documentation Remediation Plan

## Overview

This document records the line-by-line engineering audits and implemented remediations across all CapSorter V1/V2 firmware files, Stage 0–8 bring-up tooling, V2 system architecture poster, research manuscript, HTML technical dossiers/code vaults, and automated SIL test suite.

All **12 initial audit issues** plus **2 additional findings** (Stage 3 homing seek bounds and stale claims in `website/assets/system_poster_v2.jpg`) were verified and remediated, followed by full remediation of all **30 peer-review findings** (**7 High**, **11 Medium**, **12 Low/Docs**) in `CAPSORTER_PROJECT_REVIEW.md` and `claude_review_remediation_plan.md`.

---

## Audit & Remediation Matrix

| # | Area | Severity | Status | Files Updated | Implemented Fix |
| :-: | :--- | :---: | :---: | :--- | :--- |
| **1** | Homing Overtravel Guard | **P0 · Critical** | **Fixed** | `firmware/mega_motion/mega_motion.ino`, `firmware/bringup/mega_03_stepper_homing_test/mega_03_stepper_homing_test.ino` | Zeroed steppers before negative seek, enforced axis step bounds `MAX_HOMING_SEEK_X_MM = 395 mm` / `MAX_HOMING_SEEK_Y_MM = 325 mm` (`MAX_TRAVEL + 25 mm`), derived `HOMING_TIMEOUT_MS = 23000UL`, and checked `ENABLE_MAX_ENDSTOPS` during pre-homing backoff. |
| **2** | Switch Debounce Timing & V2 Poster Drift | **P0 · Critical** | **Fixed** | `firmware/mega_motion/mega_motion.ino`, `website/assets/system_poster_v2.jpg` | Replaced loop-count-only sampling with `millis()`-timed persistence filters (`ESTOP_DEBOUNCE_MS = 4UL` + >=2 samples; `LIMIT_DEBOUNCE_MS = 8UL` + >=3 samples). Regenerated `website/assets/system_poster_v2.jpg` from verified specs removing stale interrupt, 1/16 microstep, isolation, and RAMPS pin claims. |
| **3** | Z-Retract Verification Semantics | **P1 · High** | **Fixed** | `firmware/mega_motion/mega_motion.ino` | Renamed `isZRetractedSafeForXY()` to `isZSafeForXYMotion()` with explicit mode-specific fault messages (`zUnsafeReason()`), and updated default to **`Z_LIMIT_IS_OVERTRAVEL = 0`** (Pin 24 top-retracted confirmation switch; set `1` only for temporary overtravel wiring). |
| **4** | Unverified Cap Possession & Dead `isCapVerifiedHeld()` | **P1 · High** | **Fixed** | `firmware/mega_motion/mega_motion.ino` | Added `capPossessionVerified` state, wired `isCapVerifiedHeld()` into `STATE_GRIP_CAP` (skips false bin transit on verified miss) and `STATE_LIFT_Z` (aborts bin transit cleanly on mid-lift slip when `HAS_GRIP_SENSOR == 1`), and clarified open-loop/unverified wording when `HAS_GRIP_SENSOR == 0`. |
| **5** | Stage 3 Manual Jog Command Safety Gaps | **P0 · Critical** | **Fixed** | `firmware/bringup/mega_03_stepper_homing_test/mega_03_stepper_homing_test.ino` | Added shared `canAcceptMotionCmd()` safety gate (`!isEstop() && !faulted && steppersEnabled`) across `x`, `y`, `go`, and all servo commands; cleared pending targets and disabled `PIN_SERVO_OE` on `dis`; synced targets on `en`; clamped relative jogs (`[0, MAX_TRAVEL]` homed, `±50 mm` unhomed); added step-bounded homing. |
| **6** | V1 BFS Queue Overflow Silent Corruption | **P1 · High** | **Fixed** | `firmware/v1_teensy41/teensy_vision.cpp` | Doubled `BFS_QUEUE_SIZE` to `8192` (`32 KiB` DMAMEM -> **`373.0 KiB` total DMAMEM**, **`72.9%` of `512 KiB` RAM2** / `36.4%` of `1024 KiB` SRAM), checked queue capacity before setting visited bit (`0x80`), tracked `componentOverflow`, and rejected corrupted blobs instead of emitting truncated centroids. |
| **7** | V1 Reports `EXEC_COMPLETE` on Capture Failure | **P0 · Critical** | **Fixed** | `firmware/v1_teensy41/teensy_vision.cpp` | Added `EXEC_CAPTURE_FAULT` enum value and bounded `captureAndSegmentWithRetry(..., maxAttempts=2)`. Scan #0 failure and clear-FOV verification failure now return `EXEC_CAPTURE_FAULT` (parking Mega safely first when needed) instead of falsely returning `EXEC_COMPLETE`. |
| **8** | V1 Retry Tracking Capped at 16 Zones | **P2 · Medium** | **Fixed** | `firmware/v1_teensy41/teensy_vision.cpp` | Expanded `MAX_RETRY_RECORDS` from `16` to `MAX_BATCH_CAPS` (`100`), added slot recycling for cleared non-quarantined entries, and triggered bounded `EXEC_FAULT_HALT` abort if the table is ever exhausted. |
| **9** | V1 Missing Operator Re-Arm Command Path | **P1 · High** | **Fixed** | `firmware/v1_teensy41/teensy_vision.cpp` | Added `sendRearmToMega()` (`CMD_REARM_HOME` `0xB4`) and `pollOperatorRearmInput()` supporting both USB Serial `REARM` command (always active) and optional debounced physical pushbutton on Pin 2 (`ENABLE_V1_REARM_BTN = 0` default). |
| **10** | V2 Heartbeat Shares Thread with Camera & OpenCV | **P1 · High** | **Fixed** | `firmware/v2_pizero2w/pi_zero_vision.py` | Implemented `_GuardedHeartbeatSupervisor` background thread feeding `0xF0` every `250 ms` under `_uart_lock` with a strict bounded `MAX_VISION_STAGE_STALL_S = 3.5 s` liveness deadline (stopping automatically on real deadlock or serial error), plus per-frame `capture_ms`/`detect_ms`/`max_vision_ms` timing instrumentation. |
| **11** | V2 LCD Framebuffer Assumes Packed Layout | **P2 · Medium** | **Fixed** | `firmware/v2_pizero2w/lcd_hud.py` | Implemented `FramebufferInfo`, `probe_framebuffer_info()` (`FBIOGET_VSCREENINFO` + `FBIOGET_FSCREENINFO` Linux ioctls with sysfs fallback), and `pack_bgr_for_framebuffer()` handling dynamic resize, RGB/BGR 16/32-bpp bitfields, and padded `line_length` row strides. |
| **12** | Calibration Accepts Invalid Corner Quads | **P1 · High** | **Fixed** | `firmware/v2_pizero2w/fisheye_calibrate.py`, `firmware/bringup/pi_02_capture_and_mark_corners.py`, `firmware/v1_teensy41/teensy_vision.cpp` | Added strict quadrilateral validation: image bounds, edge length (`>= 40 px`), opposite-edge ratio (`[0.4, 2.5]`), convexity, clockwise winding (`TL -> TR -> BR -> BL`), minimum area, interior corner angles (`[40°, 140°]`), spatial orientation, `cond(H_norm) ≤ 50`, Jacobian `scale_ratio ≤ 2.5`, `min_images = 12`, and mandatory `>= 4` independent interior check-point verification (`--check-points-px` / `--check-points-mm`). |

---

## Hardware Configuration Defaults

Per baseline BOM alignment:
- `ENABLE_MAX_ENDSTOPS = 0` (set to `1` when Pins 27/28 positive-end NC limits are wired)
- `Z_LIMIT_IS_OVERTRAVEL = 0` (default top-retracted confirmation switch on Pin 24; set `1` only for temporary overtravel-circuit bring-up)
- `MEGA_CALIBRATION_VERIFIED = 0` (fail-closed until Stages 2 & 3 calibration constants are filled and verified; `CMD_STATUS_UNCONFIGURED = 0xB8`)
- `REZERO_ON_SESSION_FINISH = 1` (re-zeros against home switches `<= 25 mm` at session end)
- `HAS_GRIP_SENSOR = 0` (set to `1` when Pin 26 active-LOW cap-presence sensor is fitted)
- `ENABLE_V1_REARM_BTN = 0` (USB Serial `REARM` always active; set to `1` when a panel button is wired to Teensy Pin 2)

---

## Verification Evidence

- **Automated SIL & Structural Verification:** `python -m unittest discover -s firmware/tests -v` (expanded from 28 to 36+ targeted regression tests covering every issue above plus verbatim HTML code-vault parity and banned-claim documentation guards).
- **Physical Bench Checklist (Stages 0–8):** Verify homing step bound, limit stopping distance at 70 mm/s (`1/4` microstep, `20.0 steps/mm`, `1400 steps/s`), Stage 2 `< 250 mA` holding current (`PWM_GRIP_HOLD`), Stage 3 `dis -> go -> en` lockout & `loopMaxUs`, V2 Pi Zero 2 W `--benchmark-hud` latency, and native `/dev/fb0` `5 fps` LCD + 2-tap `RE-ARM` rendering during hardware commissioning.

---

## Peer-Review Remediation Log (30 Findings — Complete)

| Severity | Count | Key Fixed Changes Across Firmware, Hardware Design & Docs |
| :--- | :---: | :--- |
| **High (H1–H7)** | **7 / 7** | **H1:** 5-byte CRC16-CCITT control frames (`0x5C` H→M / `0x5D` M→H) + `RX_DISCARD` payload-drain state machine. **H2:** `STATE_UNHOMED` safe boot (`0xB7`, zero `homeAxes()` in `setup()`, actuators off until `CMD_REARM_HOME` `0xB4`). **H3:** Default `Z_LIMIT_IS_OVERTRAVEL = 0` top-retracted switch + mechanical Z linkage compliance notice. **H4 (Option A):** TMC2208 **`1/4` microstepping** (`MS1=GND, MS2=VIO`, `20.0 steps/mm`, `1400 steps/s` = `70 mm/s`, `3000 steps/s²`, `400 steps/s` home, `2800` combined `< 4000` AVR ceiling) + `REZERO_ON_SESSION_FINISH = 1`. **H5:** `TOOL_OFFSET_X/Y_MM`-shifted `occluded_board_y = BIN_Y - tool_offset_y_mm` + persisted occluded obstacle ghosts. **H6:** Fail-closed parallax (`H_cam > h_cap > 0`, `allow_zero_parallax=False` default) + V1 projected optical center. **H7:** Homography `cond(H_norm) ≤ 50`, Jacobian `scale_ratio ≤ 2.5`, mandatory `≥ 4` interior check points, `min_images = 12`. |
| **Medium (M1–M11)** | **11 / 11** | **M1:** `PWM_GRIP_HOLD = 370` + compliant TPU/spring jaws + Stage 2 `< 250 mA` check. **M2:** Non-blocking RX drain prevents rejected `0x5B`/`0x5A` bytes from mimicking opcodes (`0xB4`). **M3:** RX poll decoupled to `~15 ms` (`RX_POLL_INTERVAL_S = 0.015`, while heartbeat stays `250 ms`), honest `~4.7 s` worst-case stall cutoff, incremental `<= 1.5 s` park liveness refreshes. **M4:** Persistent `_session_retry_records` & `_session_quarantined_zones` across `PAUSED → RESUME`. **M5:** `r_check = CAP_RADIUS_MAX_MM (16.0) + 1.5 = 17.5 mm` (`43.5 mm` X spacing, Ø32 mm caps) + occluded ghost persistence. **M6:** LCD `5 fps` default HUD (`136.5 ms` @ 18 MHz SPI), dirty-frame skip, `suspend_blit()`, 2-tap `RE-ARM`. **M7 (Option A):** Always-on **`12V → 5.1V / 3A` DC-DC buck** upstream of E-Stop Pole 1 (`2 A` fuse) replaces USB powerbank. **M8:** External `2.2–4.7 kΩ` pull-ups + `100 nF` RC filters on Pins 22–25; genuine Mega (`2341`/`2a03`) udev scope (`99-capsorter-mega.rules`). **M9:** Per-branch fuses (`10 A` main / `4 A` A / `3 A` B / `2 A` C) & concrete USB backfeed guards. **M10:** Pi timings labeled *estimated pending Stage 6 `--benchmark-hud`*. **M11:** Exact corner parallax (`7.13–14.75 mm` / `6.27–12.98 mm`) & `0.43 ms` control frame latency. |
| **Low & Docs (L1–L12)** | **12 / 12** | **L1:** Renamed `CMD_PICK_SINGLE` comments + `CMD_STATUS_UNHOMED` / `CMD_STATUS_UNCONFIGURED`. **L2:** Added `capsorter_vision.service`. **L3:** Exact Teensy DMAMEM `381,952 B = 373.0 KiB / 512 KiB RAM2` (`72.9%`). **L4:** Explicit `d_accel = 16.33 mm` vs `d_trap_min = 32.67 mm`. **L5:** `V_ref = 1.14 V` for `0.75 A RMS` at `R_sense = 0.11 Ω`. **L6:** `min_images = 12`. **L7:** `#define MEGA_CALIBRATION_VERIFIED 0` fail-closed guard. **L8:** Parallax edge-loss vs precision calibration framing. **L9:** Neutral **matte dark grey / charcoal** plate coating over bare plywood + RGB565 quantization note. **L10:** Global Proposition 1 bound `<= MAX_SESSION_CYCLES (200)` + V1 `1.28 s` vs `0.91 s` explanation. **L11:** Unified `pollDebouncedEstop()` / `pollDebouncedOvertravelLimits()`. **L12:** `55/55` tests verified in `test_validation.py` across firmware, SIL simulation, bring-up scripts & docs. |
