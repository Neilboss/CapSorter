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
