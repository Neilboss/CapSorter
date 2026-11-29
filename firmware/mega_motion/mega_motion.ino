// =========================================================================
// Arduino Mega 2560 - Motion & Fail-Safe Sequencer (V1 & V2)
// Status: Pre-Validation Engineering Firmware (requires physical bench tests)
// Hardware: ATmega2560 @ 16 MHz | 2x TMC2208 Steppers | PCA9685 Servos
// Wiring:
//   V2 (VISION_USE_USB_SERIAL = 1, default):
//     Pi Zero 2 W Inner Micro-USB OTG -> USB-A-to-USB-B Cable -> Mega USB-B (Serial @ 115,200 8N1)
//     ASCII debug logs are muted (or routed to Serial1 if ENABLE_AUX_SERIAL1_DEBUG=1)
//     so printable bytes like '[' (0x5B) never collide with binary packet_protocol.h frames.
//   V1 (VISION_USE_USB_SERIAL = 0):
//     Teensy 4.1 Serial1 <-> 5V/3.3V Shifter <-> Mega Serial1 (Pin 19 RX1, Pin 18 TX1 @ 115,200)
//     ASCII debug logs remain active on USB-B Serial Monitor.
//   X Stepper (TMC2208): STEP = Pin 2, DIR = Pin 5, EN = Pin 8 (Active LOW)
//   Y Stepper (TMC2208): STEP = Pin 3, DIR = Pin 6, EN = Pin 8 (Active LOW)
//   Limit Switches (NC to GND, INPUT_PULLUP, polled in loop - Port A has no ISR):
//     X Home = Pin 22, Y Home = Pin 23, Z Limit = Pin 24
//   E-Stop Auxiliary Contact (NC to GND, INPUT_PULLUP): Pin 25
//     Primary E-stop pole MUST hard-cut 12V actuator power (Branch A + Branch B)
//     independently of firmware. Pin 25 latches STATE_HARD_FAULT & prevents
//     unexpected motion on E-stop release until explicit re-arm + re-home.
//   PCA9685 Servo Driver (I2C 0x40): SDA = Pin 20, SCL = Pin 21, OE = Pin 9
// =========================================================================
#include <math.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <AccelStepper.h>
#include "../common/packet_protocol.h"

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
#define PIN_X_HOME         22   // NC switch to GND: LOW = closed/normal, HIGH = open/fault
#define PIN_Y_HOME         23   // NC switch to GND: LOW = closed/normal, HIGH = open/fault
#define PIN_Z_HOME         24   // NC switch to GND: Z overtravel/retract limit (see mode below)
#define PIN_ESTOP          25   // NC auxiliary pole of latching E-stop to GND: HIGH = E-stop active

// Optional Hardware Feature Hooks (set to 1 only when physical hardware is wired & verified)
// Z_LIMIT_IS_OVERTRAVEL:
//   1 (default): Pin 24 is an NC overtravel/broken-wire limit above normal Z stroke (LOW=safe, HIGH=fault).
//   0:           Pin 24 is an NC retracted-home confirmation switch pressed when Z is raised (HIGH=retracted).
#define Z_LIMIT_IS_OVERTRAVEL  1
#define ENABLE_MAX_ENDSTOPS    0   // Set to 1 if positive-end NC limit switches are fitted
#define PIN_X_MAX             27   // Optional positive-end X NC limit switch to GND
#define PIN_Y_MAX             28   // Optional positive-end Y NC limit switch to GND
#define HAS_GRIP_SENSOR        0   // Set to 1 ONLY if physical cap-presence/grip sensor is fitted
#define PIN_GRIP_SENSE        26   // Optional active-LOW cap-presence sensor input

// Nominal 16 MHz AVR Kinematics (Open-Loop Stepper Control - Bench Verification Required):
// Nominal scaling: 200 steps/rev * 8 microsteps (TMC2208 MS1=GND, MS2=GND) / 40 mm GT2 pulley = 40.0 steps/mm.
// 0.025 mm/step is commanded step resolution, NOT verified positioning accuracy (measure actual travel on bench).
// 2800 steps/s = 70 mm/s per axis (<4000 steps/s 16 MHz AVR AccelStepper ceiling).
// 6000 steps/s^2 = 150 mm/s^2 belt acceleration (0.47 s ramp).
// Realistic cycle time: ~5-13 s/cap depending on board-to-bin travel (1.8 s fixed servo dwells + XY moves).
#define STEPS_PER_MM_X     40.0f
#define STEPS_PER_MM_Y     40.0f
#define MAX_SPEED_STEPS  2800.0f // 70 mm/s nominal linear speed
#define ACCEL_STEPS      6000.0f // 150 mm/s^2 smooth GT2 belt acceleration
#define HOMING_SPEED_STEPS 800.0f // 20 mm/s homing seek speed
#define MAX_TRAVEL_X_MM   370.0f // 300 mm board + bin zone (software clamp; guard mechanically!)
#define MAX_TRAVEL_Y_MM   300.0f // 300 mm board travel (software clamp; guard mechanically!)

// Physical Toolhead Offset (mm) from Homed (0,0) to Board (0,0) Fiducial Corner.
// MUST be measured on the physical machine; (0.0, 0.0) is an uncalibrated placeholder.
#define TOOL_OFFSET_X_MM    0.0f
#define TOOL_OFFSET_Y_MM    0.0f

// PCA9685 50Hz (12-bit, 4096 ticks / 20ms) Servo Pulse Counts (verify against exact servo SKU!)
#define SERVO_Z_CH          0
#define SERVO_GRIPPER_CH    1
#define PWM_Z_RAISED      180    // 0 mm (retracted overhead clearance)
#define PWM_Z_LOWER_PICK  410    // ~40 mm (lowered onto cap on board)
#define PWM_Z_LOWER_BIN   320    // ~25 mm (lowered into bin opening)
#define PWM_GRIP_OPEN     210    // ~36 mm jaw gap (open)
#define PWM_GRIP_CLOSE    385    // ~26 mm jaw gap (clamped on 28-32mm cap)

// Safety, Homing Bounds, Debounce & Watchdog Timeouts
// Bounded homing seek: X <= 395 mm (370 + 25 mm margin), Y <= 325 mm (300 + 25 mm margin).
// Worst-case X seek duration: 395 mm / (800 / 40 = 20 mm/s) = 19.75 s -> derived 23 s timeout.
#define HOMING_SEEK_MARGIN_MM   25.0f
#define MAX_HOMING_SEEK_X_MM    (MAX_TRAVEL_X_MM + HOMING_SEEK_MARGIN_MM)
#define MAX_HOMING_SEEK_Y_MM    (MAX_TRAVEL_Y_MM + HOMING_SEEK_MARGIN_MM)
#define MAX_HOMING_SEEK_X_STEPS ((long)(MAX_HOMING_SEEK_X_MM * STEPS_PER_MM_X))
#define MAX_HOMING_SEEK_Y_STEPS ((long)(MAX_HOMING_SEEK_Y_MM * STEPS_PER_MM_Y))
#define ESTOP_DEBOUNCE_MS        4UL  // Continuous active duration before software fault latch (Pole 1 cuts 12V)
#define LIMIT_DEBOUNCE_MS        8UL  // Continuous open-circuit duration rejecting contact bounce & EMI
#define BIN_SETTLE_MS          120UL  // Stationary XY settle at bin (Z raised) before bin-side camera shutter
#define COMMS_TIMEOUT_MS      1200UL  // 1.2 s without 0xF0 heartbeat triggers fail-safe halt
#define HOMING_TIMEOUT_MS    23000UL  // Derived from bounded X seek (19.75 s) + 3.25 s margin
#define BACKOFF_TIMEOUT_MS    3000UL  // 3.0 s max duration for pre-check / switch-release backoff

AccelStepper stepperX(AccelStepper::DRIVER, PIN_X_STEP, PIN_X_DIR);
AccelStepper stepperY(AccelStepper::DRIVER, PIN_Y_STEP, PIN_Y_DIR);
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);

// External Sorting Bin Coordinates (mm) for Bins 1..4 (Red, Yellow, Green, Blue)
const float BIN_X_MM[5] = { 0.0f, 355.0f, 355.0f, 355.0f, 355.0f };
const float BIN_Y_MM[5] = { 0.0f,  55.0f, 130.0f, 205.0f, 280.0f };

enum RobotState : uint8_t {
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

RobotState    currentState      = STATE_HOMING;
CapTarget     batchQueue[MAX_BATCH_CAPS];
CapTarget     currentCap;
uint8_t       batchTotal        = 0;
uint8_t       currentIdx        = 0;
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

bool isEstopActive() {
  return digitalRead(PIN_ESTOP) == HIGH;
}

bool isAxisLimitOpen(uint8_t pin) {
  return digitalRead(pin) == HIGH;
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

bool isZSafeForXYMotion() {
#if !Z_LIMIT_IS_OVERTRAVEL
  // Retracted-confirmation mode: NC switch opens (HIGH) when Z physically reaches top retracted stop
  return digitalRead(PIN_Z_HOME) == HIGH;
#else
  // Overtravel-only mode: verifies Pin 24 overtravel circuit is intact/closed (LOW);
  // NOTE: does NOT physically prove the Z servo reached its raised position.
  return !isAxisLimitOpen(PIN_Z_HOME);
#endif
}

const __FlashStringHelper *zUnsafeReason() {
#if !Z_LIMIT_IS_OVERTRAVEL
  return F("Z-axis retracted-home switch not confirmed before XY travel");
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
  if (currentState == STATE_IDLE && isHomed && !commsFaultLatched && !isEstopActive()) {
    VISION_SERIAL.write(CMD_STATUS_READY);
  } else if (currentState == STATE_FAILSAFE_HALT || currentState == STATE_HARD_FAULT) {
    VISION_SERIAL.write(CMD_STATUS_FAULT);
  } else {
    VISION_SERIAL.write(CMD_STATUS_BUSY);
  }
}

void serviceSerialDuringHoming() {
  // Drain host port non-blockingly while homing so queries get BUSY and RX FIFO never stalls
  while (VISION_SERIAL.available() > 0) {
    uint8_t b = (uint8_t)VISION_SERIAL.read();
    if (b == CMD_QUERY_STATUS) {
      VISION_SERIAL.write(CMD_STATUS_BUSY);
    } else if (b == PROTOCOL_MAGIC_BYTE || b == PROTOCOL_SINGLE_MAGIC) {
      VISION_SERIAL.write(CMD_BATCH_NACK);
    }
  }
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
  currentState      = STATE_HARD_FAULT;
  VISION_SERIAL.write(CMD_HARD_FAULT);
  DBG_PRINT(F("[HARD_FAULT] "));
  DBG_PRINTLN(reason);
}

bool waitServicedDelayMs(unsigned long durationMs) {
  unsigned long start = millis();
  while (millis() - start < durationMs) {
    if (isEstopActive()) {
      triggerHardFault(F("E-Stop active during servo settle"));
      return false;
    }
    serviceSerialDuringHoming();
  }
  return true;
}

void homeAxes() {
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

  // 0. Refuse homing if hardwired E-stop auxiliary contact is active or Z overtravel is open
  if (isEstopActive()) {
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
  stepperX.setMaxSpeed(1000.0f);
  stepperY.setMaxSpeed(1000.0f);
  stepperX.setAcceleration(800.0f);
  stepperY.setAcceleration(800.0f);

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
      if (isEstopActive()) {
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
      serviceSerialDuringHoming();
    }
    // If switch STILL reads HIGH after +10 mm backoff, NC wire is broken/unplugged or stuck!
    if (isAxisLimitOpen(PIN_X_HOME) || isAxisLimitOpen(PIN_Y_HOME)) {
      triggerHardFault(F("X/Y NC home switch stuck open or wire broken"));
      return;
    }
  }

  // 3. Step- & time-bounded seek to X & Y Normally-Closed home switches at 20 mm/s
  //    Guards against missing switches or belt slip exceeding MAX_TRAVEL + 25 mm margin.
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  unsigned long homeStartMs = millis();
  while (!isAxisLimitOpen(PIN_X_HOME) || !isAxisLimitOpen(PIN_Y_HOME)) {
    if (isEstopActive()) {
      triggerHardFault(F("E-Stop triggered during homing seek"));
      return;
    }
#if Z_LIMIT_IS_OVERTRAVEL
    if (isAxisLimitOpen(PIN_Z_HOME)) {
      triggerHardFault(F("Z overtravel limit tripped during homing seek"));
      return;
    }
#endif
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
    serviceSerialDuringHoming();
  }

  // 4. Back off 3.0 mm off switches and VERIFY switches re-close (LOW) within timeout
  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);
  stepperX.moveTo(lroundf(3.0f * STEPS_PER_MM_X));
  stepperY.moveTo(lroundf(3.0f * STEPS_PER_MM_Y));
  unsigned long releaseStartMs = millis();
  while (!isGantryAtTarget()) {
    if (isEstopActive()) {
      triggerHardFault(F("E-Stop triggered during homing switch release"));
      return;
    }
    if (millis() - releaseStartMs > BACKOFF_TIMEOUT_MS) {
      triggerHardFault(F("Homing switch release backoff timeout"));
      return;
    }
    stepperX.run();
    stepperY.run();
    serviceSerialDuringHoming();
  }
  if (isAxisLimitOpen(PIN_X_HOME) || isAxisLimitOpen(PIN_Y_HOME)) {
    triggerHardFault(F("X/Y home switch did not re-close after 3mm backoff"));
    return;
  }

  stepperX.setCurrentPosition(0);
  stepperY.setCurrentPosition(0);

  // 5. Restore operating speed (2800 steps/s = 70 mm/s) & acceleration (6000 steps/s^2 = 150 mm/s^2)
  stepperX.setMaxSpeed(MAX_SPEED_STEPS);
  stepperX.setAcceleration(ACCEL_STEPS);
  stepperY.setMaxSpeed(MAX_SPEED_STEPS);
  stepperY.setAcceleration(ACCEL_STEPS);

  // Drain any stale bytes before declaring READY
  while (VISION_SERIAL.available() > 0) {
    VISION_SERIAL.read();
  }

  isHomed         = true;
  lastHeartbeatMs = millis();
  currentState    = STATE_IDLE;
  VISION_SERIAL.write(CMD_STATUS_READY);
  DBG_PRINTLN(F("[READY] Homing complete. Gantry at (0, 0)."));
}

bool readVisionHostBytes(uint8_t *dest, uint16_t len, unsigned long timeoutMs) {
  // Called only during IDLE/AWAIT_NEXT when steppers are stationary; drains 64B FIFO at max rate
  unsigned long start = millis();
  uint16_t idx = 0;
  while (idx < len) {
    if (isEstopActive()) {
      triggerHardFault(F("E-Stop triggered during batch receive"));
      return false;
    }
    if (VISION_SERIAL.available() > 0) {
      dest[idx++] = (uint8_t)VISION_SERIAL.read();
    } else if (millis() - start > timeoutMs) {
      return false;
    }
  }
  return true;
}

void pollVisionHostPackets() {
  while (VISION_SERIAL.available() > 0) {
    uint8_t peekByte = (uint8_t)VISION_SERIAL.read();

    // 1. Explicit Host Readiness Query
    if (peekByte == CMD_QUERY_STATUS) {
      replyStatusQuery();
      continue;
    }

    // 2. Heartbeat Keep-Alive Ping (never auto-clears faults or initiates motion!)
    if (peekByte == CMD_HEARTBEAT_PING) {
      lastHeartbeatMs = millis();
      continue;
    }

    // 3. Explicit Operator Re-Arm & Re-Home Command from Fault/Halt State
    if (peekByte == CMD_REARM_HOME) {
      if (currentState == STATE_FAILSAFE_HALT || currentState == STATE_HARD_FAULT) {
        if (isEstopActive()) {
          DBG_PRINTLN(F("[REARM_REJECTED] Release physical E-Stop before re-arming."));
          VISION_SERIAL.write(CMD_STATUS_FAULT);
          continue;
        }
        DBG_PRINTLN(F("[REARM] Explicit re-arm accepted; starting full re-home."));
        homeAxes();
      } else {
        replyStatusQuery();
      }
      continue;
    }

    // 4. Closed-Loop Clear-FOV Park Command (move gantry to (0,0) for unobstructed verification scan)
    if (peekByte == CMD_PARK_FOR_SCAN) {
      if ((currentState != STATE_AWAIT_NEXT_TARGET && currentState != STATE_IDLE) ||
          !isHomed || commsFaultLatched || isEstopActive()) {
        VISION_SERIAL.write(CMD_BATCH_NACK);
        continue;
      }
      if (!isZSafeForXYMotion()) {
        triggerHardFault(zUnsafeReason());
        return;
      }
      closedLoopMode  = true;
      lastHeartbeatMs = millis();
      moveMachineToMm(0.0f, 0.0f);
      currentState    = STATE_PARKING_FOR_SCAN;
      continue;
    }

    // 5. Closed-Loop Session Finish Command (park at (0,0) if needed, emit COMPLETE -> IDLE)
    if (peekByte == CMD_FINISH_SESSION) {
      if ((currentState != STATE_AWAIT_NEXT_TARGET && currentState != STATE_IDLE) ||
          !isHomed || commsFaultLatched || isEstopActive()) {
        VISION_SERIAL.write(CMD_BATCH_NACK);
        continue;
      }
      if (!isZSafeForXYMotion()) {
        triggerHardFault(zUnsafeReason());
        return;
      }
      closedLoopMode  = false;
      lastHeartbeatMs = millis();
      moveMachineToMm(0.0f, 0.0f);
      currentState    = STATE_PARKING_HOME;
      continue;
    }

    // 6. Closed-Loop Single-Target Pick Packet: [0x5B][CapTarget 15B][CRC16 2B] (18B total)
    if (peekByte == PROTOCOL_SINGLE_MAGIC) {
      bool canAccept = (currentState == STATE_IDLE || currentState == STATE_AWAIT_NEXT_TARGET);
      if (!canAccept || !isHomed || commsFaultLatched || isEstopActive()) {
        VISION_SERIAL.write(CMD_BATCH_NACK);
        continue;
      }

      CapTarget rxCap;
      uint8_t crcBuf[2];
      if (!readVisionHostBytes((uint8_t*)&rxCap, sizeof(CapTarget), 250) ||
          !readVisionHostBytes(crcBuf, 2, 100)) {
        if (currentState == STATE_IDLE || currentState == STATE_AWAIT_NEXT_TARGET) {
          VISION_SERIAL.write(CMD_BATCH_NACK);
        }
        return;
      }

      uint16_t rxCrc   = (uint16_t)crcBuf[0] | ((uint16_t)crcBuf[1] << 8);
      uint16_t calcCrc = computeCRC16((const uint8_t*)&rxCap, sizeof(CapTarget));
      if (calcCrc != rxCrc || !isValidSingleTarget(rxCap)) {
        VISION_SERIAL.write(CMD_BATCH_NACK);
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
      VISION_SERIAL.write(CMD_BATCH_ACK);

      moveBoardToMm(currentCap.boardX_mm, currentCap.boardY_mm);
      currentState = STATE_MOVING_TO_CAP;
      return;
    }

    // 7. Legacy Multi-Cap Batch Header (ONLY accepted when homed, fault-free, and IDLE)
    if (peekByte == PROTOCOL_MAGIC_BYTE) {
      if (currentState != STATE_IDLE || !isHomed || commsFaultLatched || isEstopActive()) {
        VISION_SERIAL.write(CMD_BATCH_NACK);
        continue;
      }

      BatchHeader hdr;
      hdr.magic = PROTOCOL_MAGIC_BYTE;
      if (!readVisionHostBytes(((uint8_t*)&hdr) + 1, sizeof(BatchHeader) - 1, 250)) {
        if (currentState == STATE_IDLE) VISION_SERIAL.write(CMD_BATCH_NACK);
        return;
      }
      if (hdr.totalCaps == 0 || hdr.totalCaps > MAX_BATCH_CAPS) {
        VISION_SERIAL.write(CMD_BATCH_NACK);
        return;
      }

      uint16_t payloadBytes = (uint16_t)hdr.totalCaps * sizeof(CapTarget);
      if (!readVisionHostBytes((uint8_t*)batchQueue, payloadBytes, 1500)) {
        if (currentState == STATE_IDLE) VISION_SERIAL.write(CMD_BATCH_NACK);
        return;
      }

      uint16_t calcCrc = computeCRC16((const uint8_t*)batchQueue, payloadBytes);
      if (calcCrc != hdr.crc16) {
        VISION_SERIAL.write(CMD_BATCH_NACK);
        return;
      }
      for (uint8_t i = 0; i < hdr.totalCaps; i++) {
        if (!isValidSingleTarget(batchQueue[i])) {
          VISION_SERIAL.write(CMD_BATCH_NACK);
          return;
        }
      }

      if (!isZSafeForXYMotion()) {
        triggerHardFault(zUnsafeReason());
        return;
      }

      // Valid legacy batch received! Store locally & acknowledge
      closedLoopMode        = false;
      batchTotal            = hdr.totalCaps;
      currentIdx            = 0;
      hasInFlightCap        = false;
      capPossessionVerified = false;
      commsFaultLatched     = false;
      lastHeartbeatMs       = millis();
      VISION_SERIAL.write(CMD_BATCH_ACK);

      // Start Step 01 on first target cap
      currentCap = batchQueue[0];
      moveBoardToMm(currentCap.boardX_mm, currentCap.boardY_mm);
      currentState = STATE_MOVING_TO_CAP;
    }
  }
}

void checkRuntimeSafetyInputs() {
  if (currentState == STATE_HOMING || currentState == STATE_HARD_FAULT) return;

  unsigned long nowMs = millis();

  // Priority 1: Auxiliary NC E-Stop contact (timed persistence >= ESTOP_DEBOUNCE_MS + >= 2 samples)
  // Note: Pole 1 already cuts 12V actuator power directly in hardware independent of loop timing.
  if (isEstopActive()) {
    if (estopFaultCount == 0) {
      estopHighSinceMs = nowMs;
    }
    if (estopFaultCount < 255) estopFaultCount++;
    if (estopFaultCount >= 2 && (nowMs - estopHighSinceMs >= ESTOP_DEBOUNCE_MS)) {
      triggerHardFault(F("Physical E-Stop auxiliary contact open"));
      return;
    }
  } else {
    estopFaultCount  = 0;
    estopHighSinceMs = 0;
  }

  // Priority 2: Polled NC limit switches for X, Y, and Z (timed persistence >= LIMIT_DEBOUNCE_MS + >= 3 samples)
  if (isAnyOvertravelLimitOpen()) {
    if (limitFaultCount == 0) {
      limitOpenSinceMs = nowMs;
    }
    if (limitFaultCount < 255) limitFaultCount++;
    if (limitFaultCount >= 3 && (nowMs - limitOpenSinceMs >= LIMIT_DEBOUNCE_MS)) {
      triggerHardFault(F("Runtime X/Y/Z NC limit switch open or broken wire"));
    }
  } else {
    limitFaultCount  = 0;
    limitOpenSinceMs = 0;
  }
}

bool checkCommunicationLoss() {
  if (currentState == STATE_IDLE || currentState == STATE_HOMING ||
      currentState == STATE_FAILSAFE_PARKING || currentState == STATE_FAILSAFE_HALT ||
      currentState == STATE_HARD_FAULT || commsFaultLatched) {
    return false;
  }
  return (millis() - lastHeartbeatMs > COMMS_TIMEOUT_MS);
}

void executeSafeCommsLossPolicy() {
  commsFaultLatched = true;
  VISION_SERIAL.write(CMD_RECOVERY_HALT);

  // If a single scanned cap has already been dispatched and is currently in its
  // active pick-and-place cycle, finish ONLY that active commanded cycle,
  // then park cleanly at (0, 0) via STATE_FAILSAFE_PARKING and latch halt.
  // (Hardwired E-stop Pin 25 and NC X/Y/Z limits remain active at all times.)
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

  // No cap currently active (e.g., awaiting next target at bin or parking):
  // Confirm Z safety state, park cleanly at (0, 0), disable steppers,
  // and latch STATE_FAILSAFE_HALT until explicit CMD_REARM_HOME + re-home.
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

    // Step 03: Clamp Gripper jaws (~26 mm)
    case STATE_GRIP_CAP:
      if (millis() - stateTimerMs >= 300) {
#if HAS_GRIP_SENSOR
        hasInFlightCap = true;
        if (isCapVerifiedHeld()) {
          capPossessionVerified = true;
          pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
          stateTimerMs = millis();
          currentState = STATE_LIFT_Z;
        } else {
          // Verified empty grasp: open jaws, retract Z, skip false bin drop so vision retries/quarantines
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
        pca.setPWM(SERVO_Z_CH, 0, PWM_Z_RAISED);
        stateTimerMs = millis();
        currentState = STATE_LIFT_Z;
#endif
      }
      break;

    // Step 04: Lift Z linkage back to 0 mm overhead clearance
    case STATE_LIFT_Z:
      if (millis() - stateTimerMs >= 350) {
        if (!isZSafeForXYMotion()) {
          triggerHardFault(zUnsafeReason());
          return;
        }
#if HAS_GRIP_SENSOR
        if (!isCapVerifiedHeld()) {
          // Cap slipped during Z lift: open jaws and abort bin transit cleanly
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
          VISION_SERIAL.write(CMD_SCAN_WINDOW_OPEN);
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

        VISION_SERIAL.write(CMD_CAP_PROGRESS);

        if (commsFaultLatched) {
          // Active scanned cap deposit finished; park cleanly at (0,0) then latch halt
          VISION_SERIAL.write(CMD_RECOVERY_HALT);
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
          VISION_SERIAL.write(CMD_AWAIT_NEXT);
          currentState = STATE_AWAIT_NEXT_TARGET;
          return;
        }

        currentIdx++;
        if (currentIdx < batchTotal) {
          currentCap = batchQueue[currentIdx];
          moveBoardToMm(currentCap.boardX_mm, currentCap.boardY_mm);
          currentState = STATE_MOVING_TO_CAP;
        } else {
          // Legacy batch finished! Return gantry to (0,0) clear of camera FOV
          moveMachineToMm(0.0f, 0.0f);
          currentState = STATE_PARKING_HOME;
        }
      }
      break;

    // Clear-FOV verification park (gantry clears bridge off board, stays in active session)
    case STATE_PARKING_FOR_SCAN:
      if (isGantryAtTarget()) {
        VISION_SERIAL.write(CMD_AWAIT_NEXT);
        currentState = STATE_AWAIT_NEXT_TARGET;
      }
      break;

    case STATE_PARKING_HOME:
      if (isGantryAtTarget()) {
        closedLoopMode = false;
        batchTotal     = 0;
        currentIdx     = 0;
        VISION_SERIAL.write(CMD_BATCH_COMPLETE);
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
        currentState   = STATE_FAILSAFE_HALT;
        VISION_SERIAL.write(CMD_RECOVERY_HALT);
        DBG_PRINTLN(F("[COMMS_LOSS] Parked at (0,0) & halted. Explicit re-arm & re-home required."));
      }
      break;
  }
}

void setup() {
  // Keep actuators disabled during power-up until E-stop & I2C are initialized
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
  DBG_PRINT(F("Nominal Scale (steps/mm): X=")); DBG_PRINT(STEPS_PER_MM_X);
  DBG_PRINT(F(" Y=")); DBG_PRINTLN(STEPS_PER_MM_Y);
  DBG_PRINT(F("Tool Offset (mm): dX=")); DBG_PRINT(TOOL_OFFSET_X_MM);
  DBG_PRINT(F(" dY=")); DBG_PRINTLN(TOOL_OFFSET_Y_MM);
  if (TOOL_OFFSET_X_MM == 0.0f && TOOL_OFFSET_Y_MM == 0.0f) {
    DBG_PRINTLN(F("[WARN] TOOL_OFFSET is (0,0) placeholder; measure physical alignment on bench."));
  }
#if Z_LIMIT_IS_OVERTRAVEL
  DBG_PRINTLN(F("[INFO] Z_LIMIT_IS_OVERTRAVEL=1: Pin 24 verifies Z overtravel-circuit health only (not Z retracted position)."));
#endif
#if !HAS_GRIP_SENSOR
  DBG_PRINTLN(F("[INFO] HAS_GRIP_SENSOR=0: Cap possession is commanded/unverified until a grip sensor is fitted."));
#endif

  Wire.begin();
  pca.begin();
  Wire.setClock(400000);            // Re-assert 400 kHz Fast-Mode I2C after pca.begin()
  Wire.setWireTimeout(3000, true);  // 3 ms AVR I2C bus timeout + auto-reset prevents EMI lockup
  pca.setPWMFreq(50);               // 50 Hz analog servo PWM

  homeAxes();
}

void loop() {
  // 1. Poll E-stop auxiliary contact and X/Y/Z NC limit switches
  checkRuntimeSafetyInputs();

  // 2. Step only when actively moving and fault-free
  if (currentState != STATE_HARD_FAULT && currentState != STATE_FAILSAFE_HALT) {
    stepperX.run();
    stepperY.run();
  }

  // 3. Poll host status queries, batch packets, heartbeat pings & re-arm commands
  pollVisionHostPackets();

  // 4. Execute non-blocking 8-step pick-and-place state machine
  executeMotionStateMachine();

  // 5. Watchdog: latch fail-safe halt if UART heartbeat drops during active motion
  if (checkCommunicationLoss()) {
    executeSafeCommsLossPolicy();
  }
}
