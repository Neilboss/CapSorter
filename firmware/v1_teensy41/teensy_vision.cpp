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
