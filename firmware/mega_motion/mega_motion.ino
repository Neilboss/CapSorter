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
