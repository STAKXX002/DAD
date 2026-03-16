/*
===========================================================
        FULL CLOSED-LOOP ACTUATOR SYSTEM — ESP32
        Z1 + Z2 (gantry, synchronized) + X (horizontal)
===========================================================

HARDWARE
  MCU           : ESP32 DevKit 38-pin
  Drivers       : 3× TB6560 (one per motor)
  Motors        : NEMA23 200 step/rev bipolar
  Encoders      : 3× 1000 PPR quadrature
  Microstepping : ALL three TB6560 DIP switches → 1/8

MECHANICAL
  Steps/rev     : 200 × 8  = 1600
  Encoder CPR   : 1000 × 4 = 4000  (full quadrature decoding)
  ENC_PER_STEP  : 4000 / 1600 = 2.5  counts per step
  STEP_PER_ENC  : 1600 / 4000 = 0.4  steps per count

Z AXIS — GANTRY SYNC
  Z1 and Z2 face the SAME direction.
  Both receive identical STEP/DIR signals for base movement.
  After each move, individual encoder corrections run first,
  then a gantry-sync trim removes any remaining Z1/Z2 delta.
  If your gantry racks, swap Z2 DIR wires on the driver
  (no code change needed).

ENABLE POLARITY
  TB6560_EN_ON  LOW   (active-low — standard TB6560)
  Change to HIGH / LOW below if your board is active-high.

PIN MAP  (ESP32 38-pin — all safe, flash/boot pins avoided)

  Z1 encoder A : GPIO 32
  Z1 encoder B : GPIO 33
  Z1 STEP      : GPIO 18
  Z1 DIR       : GPIO 19
  Z1 EN        : GPIO 21

  Z2 encoder A : GPIO 34   (input-only — fine for encoder)
  Z2 encoder B : GPIO 35   (input-only — fine for encoder)
  Z2 STEP      : GPIO 22
  Z2 DIR       : GPIO 23
  Z2 EN        : GPIO 25

  X  encoder A : GPIO 36   (input-only — fine for encoder)
  X  encoder B : GPIO 39   (input-only — fine for encoder)
  X  STEP      : GPIO 26
  X  DIR       : GPIO 27
  X  EN        : GPIO 14

  AVOIDED       : 6-11 (SPI flash), 12 (boot strap), 15 (boot log)

COMMANDS  (115200 baud, newline-terminated)
  F       → Jog active axis forward  (to soft limit)
  R       → Jog active axis reverse  (to soft limit)
  S       → Smooth decelerated stop
  T       → Toggle active axis (Z ↔ X); waits for full stop
  Z       → Zero active axis  (steppers + encoders + accums)
  P       → Print full system status
  V###    → Set max jog speed       e.g.  V1500
  A###    → Set acceleration        e.g.  A600
  D###    → Set correction deadband e.g.  D3   (encoder counts)

CORRECTION LOGIC  (runs only when motors are fully stopped)
  1. Z1 individual  — correct Z1 stepper vs Z1 encoder
  2. Z2 individual  — correct Z2 stepper vs Z2 encoder
  3. Z gantry sync  — if Z1/Z2 encoders still differ after
     individual corrections, trim each toward their average
  4. X individual   — correct X stepper vs X encoder
  Float accumulators carry sub-step remainders so nothing is
  silently lost to integer truncation.

STATE MACHINE  (per axis)
  IDLE → JOGGING          on F / R command
  JOGGING → DECELERATING  on S / limit hit / toggle
  DECELERATING → IDLE     when distanceToGo==0 && speed==0
  IDLE → CORRECTING       when |encoder error| > deadband
  CORRECTING → IDLE       when correction move complete

===========================================================
*/

#include <AccelStepper.h>
#include <ESP32Encoder.h>

/* ─────────────────────────────────────────────────────────
   ENABLE POLARITY
   ───────────────────────────────────────────────────────── */
#define TB6560_EN_ON   LOW    // motor energised
#define TB6560_EN_OFF  HIGH   // motor free / coast

/* ─────────────────────────────────────────────────────────
   MECHANICAL CONSTANTS
   ───────────────────────────────────────────────────────── */
#define MOTOR_STEPS_PER_REV   200
#define MICROSTEPPING         8
#define STEPS_PER_REV         (MOTOR_STEPS_PER_REV * MICROSTEPPING)  // 1600

#define ENCODER_PPR           1000
#define ENCODER_CPR           (ENCODER_PPR * 4)                       // 4000

#define ENC_PER_STEP  ((float)ENCODER_CPR  / (float)STEPS_PER_REV)   // 2.5
#define STEP_PER_ENC  ((float)STEPS_PER_REV / (float)ENCODER_CPR)    // 0.4

/* ─────────────────────────────────────────────────────────
   PIN DEFINITIONS
   ───────────────────────────────────────────────────────── */

// Z1
#define Z1_ENC_A   32
#define Z1_ENC_B   33
#define Z1_STEP    18
#define Z1_DIR     19
#define Z1_EN      21

// Z2
#define Z2_ENC_A   34
#define Z2_ENC_B   35
#define Z2_STEP    22
#define Z2_DIR     23
#define Z2_EN      25

// X
#define X_ENC_A    36
#define X_ENC_B    39
#define X_STEP     26
#define X_DIR      27
#define X_EN       14

/* ─────────────────────────────────────────────────────────
   SOFT TRAVEL LIMITS  (steps from home)
   ───────────────────────────────────────────────────────── */
#define Z_MIN  -8000
#define Z_MAX   8000
#define X_MIN  -6000
#define X_MAX   6000

/* ─────────────────────────────────────────────────────────
   STEPPER + ENCODER OBJECTS
   ───────────────────────────────────────────────────────── */
AccelStepper stepperZ1(AccelStepper::DRIVER, Z1_STEP, Z1_DIR);
AccelStepper stepperZ2(AccelStepper::DRIVER, Z2_STEP, Z2_DIR);
AccelStepper stepperX (AccelStepper::DRIVER, X_STEP,  X_DIR);

ESP32Encoder encZ1;
ESP32Encoder encZ2;
ESP32Encoder encX;

/* ─────────────────────────────────────────────────────────
   TUNABLE PARAMETERS  (changed at runtime via V / A / D)
   ───────────────────────────────────────────────────────── */
float maxSpeed = 1500.0;   // steps/s
float accel    =  600.0;   // steps/s²
int   deadband =    3;     // encoder counts — tune on bench

/* ─────────────────────────────────────────────────────────
   STATE MACHINE
   ───────────────────────────────────────────────────────── */
enum MotorState {
  STATE_IDLE,
  STATE_JOGGING,
  STATE_DECELERATING,
  STATE_CORRECTING
};

MotorState stateZ1 = STATE_IDLE;
MotorState stateZ2 = STATE_IDLE;
MotorState stateX  = STATE_IDLE;

// Sub-step remainder accumulators — never discard fractional steps
float accumZ1 = 0.0f;
float accumZ2 = 0.0f;
float accumX  = 0.0f;

/* ─────────────────────────────────────────────────────────
   AXIS SELECTION
   ───────────────────────────────────────────────────────── */
enum Axis { AXIS_Z, AXIS_X };
Axis activeAxis   = AXIS_Z;
bool togglePending = false;

/* ─────────────────────────────────────────────────────────
   SERIAL BUFFER
   ───────────────────────────────────────────────────────── */
char serialBuf[32];
byte serialIdx = 0;

/* ═══════════════════════════════════════════════════════════
   HELPERS — ENABLE
   ═══════════════════════════════════════════════════════════ */
inline void enableZ1(bool on) { digitalWrite(Z1_EN, on ? TB6560_EN_ON : TB6560_EN_OFF); }
inline void enableZ2(bool on) { digitalWrite(Z2_EN, on ? TB6560_EN_ON : TB6560_EN_OFF); }
inline void enableX (bool on) { digitalWrite(X_EN,  on ? TB6560_EN_ON : TB6560_EN_OFF); }
inline void enableZ (bool on) { enableZ1(on); enableZ2(on); }

/* ═══════════════════════════════════════════════════════════
   HELPERS — SPEED / ACCEL
   ═══════════════════════════════════════════════════════════ */
void applySpeedAccel()
{
  stepperZ1.setMaxSpeed(maxSpeed);
  stepperZ2.setMaxSpeed(maxSpeed);
  stepperX .setMaxSpeed(maxSpeed);
  stepperZ1.setAcceleration(accel);
  stepperZ2.setAcceleration(accel);
  stepperX .setAcceleration(accel);
}

/* ═══════════════════════════════════════════════════════════
   HELPERS — ENCODER ERROR
   ═══════════════════════════════════════════════════════════ */
// Returns (expected encoder count) − (actual encoder count).
// Positive → encoder is behind the commanded position (motor slipped forward).
// Negative → encoder is ahead  (motor slipped backward).
inline long expectedEnc(long stepPos) { return (long)((float)stepPos * ENC_PER_STEP); }
inline long encErrorZ1() { return expectedEnc(stepperZ1.currentPosition()) - encZ1.getCount(); }
inline long encErrorZ2() { return expectedEnc(stepperZ2.currentPosition()) - encZ2.getCount(); }
inline long encErrorX()  { return expectedEnc(stepperX .currentPosition()) - encX .getCount(); }

/* ═══════════════════════════════════════════════════════════
   JOG
   ═══════════════════════════════════════════════════════════ */
void startJogZ(int dir)
{
  if (stateZ1 == STATE_DECELERATING || stateZ2 == STATE_DECELERATING) {
    Serial.println("WARN: Z still decelerating — command ignored");
    return;
  }
  long pos = stepperZ1.currentPosition();
  if (dir > 0 && pos >= Z_MAX) { Serial.println("ERR: Z already at forward limit"); return; }
  if (dir < 0 && pos <= Z_MIN) { Serial.println("ERR: Z already at reverse limit"); return; }

  long target = (dir > 0) ? Z_MAX : Z_MIN;
  enableZ(true);
  stepperZ1.moveTo(target);
  stepperZ2.moveTo(target);
  stateZ1 = STATE_JOGGING;
  stateZ2 = STATE_JOGGING;
  Serial.println(dir > 0 ? "Z JOG FORWARD >>>" : "Z JOG <<< REVERSE");
}

void startJogX(int dir)
{
  if (stateX == STATE_DECELERATING) {
    Serial.println("WARN: X still decelerating — command ignored");
    return;
  }
  long pos = stepperX.currentPosition();
  if (dir > 0 && pos >= X_MAX) { Serial.println("ERR: X already at forward limit"); return; }
  if (dir < 0 && pos <= X_MIN) { Serial.println("ERR: X already at reverse limit"); return; }

  long target = (dir > 0) ? X_MAX : X_MIN;
  enableX(true);
  stepperX.moveTo(target);
  stateX = STATE_JOGGING;
  Serial.println(dir > 0 ? "X JOG FORWARD >>>" : "X JOG <<< REVERSE");
}

/* ═══════════════════════════════════════════════════════════
   STOP
   ═══════════════════════════════════════════════════════════ */
void requestStopZ()
{
  if (stateZ1 == STATE_IDLE && stateZ2 == STATE_IDLE) return;
  stepperZ1.stop();
  stepperZ2.stop();
  stateZ1 = STATE_DECELERATING;
  stateZ2 = STATE_DECELERATING;
  Serial.println("Z decelerating...");
}

void requestStopX()
{
  if (stateX == STATE_IDLE) return;
  stepperX.stop();
  stateX = STATE_DECELERATING;
  Serial.println("X decelerating...");
}

/* ═══════════════════════════════════════════════════════════
   SOFT LIMIT ENFORCEMENT
   ═══════════════════════════════════════════════════════════ */
void enforceLimits()
{
  // Z — use Z1 as the reference position
  long zPos = stepperZ1.currentPosition();
  if (zPos >= Z_MAX && stepperZ1.speed() > 0) { requestStopZ(); Serial.println("LIMIT: Z forward"); }
  if (zPos <= Z_MIN && stepperZ1.speed() < 0) { requestStopZ(); Serial.println("LIMIT: Z reverse"); }

  long xPos = stepperX.currentPosition();
  if (xPos >= X_MAX && stepperX.speed() > 0)  { requestStopX(); Serial.println("LIMIT: X forward"); }
  if (xPos <= X_MIN && stepperX.speed() < 0)  { requestStopX(); Serial.println("LIMIT: X reverse"); }
}

/* ═══════════════════════════════════════════════════════════
   STATE TRANSITIONS
   ═══════════════════════════════════════════════════════════ */
void handleStateTransitions()
{
  // Z1
  if (stateZ1 == STATE_DECELERATING &&
      stepperZ1.distanceToGo() == 0 && stepperZ1.speed() == 0)
  {
    stateZ1 = STATE_IDLE;
    Serial.println("Z1 IDLE");
  }
  if (stateZ1 == STATE_CORRECTING && stepperZ1.distanceToGo() == 0)
    stateZ1 = STATE_IDLE;

  // Z2
  if (stateZ2 == STATE_DECELERATING &&
      stepperZ2.distanceToGo() == 0 && stepperZ2.speed() == 0)
  {
    stateZ2 = STATE_IDLE;
    Serial.println("Z2 IDLE");
  }
  if (stateZ2 == STATE_CORRECTING && stepperZ2.distanceToGo() == 0)
    stateZ2 = STATE_IDLE;

  // X
  if (stateX == STATE_DECELERATING &&
      stepperX.distanceToGo() == 0 && stepperX.speed() == 0)
  {
    stateX = STATE_IDLE;
    Serial.println("X IDLE");
  }
  if (stateX == STATE_CORRECTING && stepperX.distanceToGo() == 0)
    stateX = STATE_IDLE;
}

/* ═══════════════════════════════════════════════════════════
   AXIS TOGGLE  (mutual exclusion — only one axis energised)
   ═══════════════════════════════════════════════════════════ */
void handleToggle()
{
  if (!togglePending) return;

  // Wait until the currently-active axis is completely still
  if (activeAxis == AXIS_Z && (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE)) return;
  if (activeAxis == AXIS_X &&  stateX  != STATE_IDLE) return;

  if (activeAxis == AXIS_Z) {
    enableZ(false);
    enableX(true);
    activeAxis = AXIS_X;
    Serial.println("Active axis: X");
  } else {
    enableX(false);
    enableZ(true);
    activeAxis = AXIS_Z;
    Serial.println("Active axis: Z");
  }
  togglePending = false;
}

/* ═══════════════════════════════════════════════════════════
   CLOSED-LOOP CORRECTION
   ═══════════════════════════════════════════════════════════
   Runs only when the relevant axis is fully stopped (STATE_IDLE).

   Z correction — three passes in order:
     1. Z1 individual: bring Z1 stepper in line with Z1 encoder
     2. Z2 individual: bring Z2 stepper in line with Z2 encoder
     3. Gantry sync:   if Z1 & Z2 encoders still differ, trim
                       each by half the delta toward the average.
                       This prevents long-term rack accumulation.

   X correction — straightforward single-motor correction.

   Float accumulators keep sub-step remainders alive across
   correction cycles so nothing is silently truncated away.
   ═══════════════════════════════════════════════════════════ */

void correctZ()
{
  if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) return;

  // Snapshot encoder counts before any correction move is queued
  long enc1 = encZ1.getCount();
  long enc2 = encZ2.getCount();

  /* ── Pass 1: Z1 individual ── */
  {
    long err = encErrorZ1();
    if (abs(err) > deadband) {
      accumZ1 += (float)err * STEP_PER_ENC;
      long steps = (long)accumZ1;
      if (steps != 0) {
        accumZ1 -= (float)steps;
        long target = constrain(stepperZ1.currentPosition() + steps, Z_MIN, Z_MAX);
        stepperZ1.moveTo(target);
        stateZ1 = STATE_CORRECTING;
        Serial.print("Z1 CORR | err="); Serial.print(err);
        Serial.print(" steps="); Serial.println(steps);
      }
    } else {
      accumZ1 = 0.0f;
    }
  }

  /* ── Pass 2: Z2 individual ── */
  {
    long err = encErrorZ2();
    if (abs(err) > deadband) {
      accumZ2 += (float)err * STEP_PER_ENC;
      long steps = (long)accumZ2;
      if (steps != 0) {
        accumZ2 -= (float)steps;
        long target = constrain(stepperZ2.currentPosition() + steps, Z_MIN, Z_MAX);
        stepperZ2.moveTo(target);
        stateZ2 = STATE_CORRECTING;
        Serial.print("Z2 CORR | err="); Serial.print(err);
        Serial.print(" steps="); Serial.println(steps);
      }
    } else {
      accumZ2 = 0.0f;
    }
  }

  /* ── Pass 3: Gantry sync (only if both still idle after passes 1+2) ── */
  if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) return;

  long syncDelta = enc1 - enc2;   // positive → Z1 is ahead of Z2
  if (abs(syncDelta) > deadband) {
    // Trim each motor toward the average — half-delta each side.
    // Both motors move the same amount in opposite directions,
    // keeping the physical gantry mid-point unchanged.
    long trim = (long)((float)syncDelta * 0.5f * STEP_PER_ENC);
    if (trim != 0) {
      long z1Target = constrain(stepperZ1.currentPosition() - trim, Z_MIN, Z_MAX);
      long z2Target = constrain(stepperZ2.currentPosition() + trim, Z_MIN, Z_MAX);
      stepperZ1.moveTo(z1Target);
      stepperZ2.moveTo(z2Target);
      stateZ1 = STATE_CORRECTING;
      stateZ2 = STATE_CORRECTING;
      Serial.print("Z SYNC  | delta="); Serial.print(syncDelta);
      Serial.print(" trim="); Serial.println(trim);
    }
  }
}

void correctX()
{
  if (stateX != STATE_IDLE) return;

  long err = encErrorX();
  if (abs(err) > deadband) {
    accumX += (float)err * STEP_PER_ENC;
    long steps = (long)accumX;
    if (steps != 0) {
      accumX -= (float)steps;
      long target = constrain(stepperX.currentPosition() + steps, X_MIN, X_MAX);
      stepperX.moveTo(target);
      stateX = STATE_CORRECTING;
      Serial.print("X  CORR | err="); Serial.print(err);
      Serial.print(" steps="); Serial.println(steps);
    }
  } else {
    accumX = 0.0f;
  }
}

/* ═══════════════════════════════════════════════════════════
   SETUP
   ═══════════════════════════════════════════════════════════ */
void setup()
{
  Serial.begin(115200);
  delay(300);

  // Enable pins
  pinMode(Z1_EN, OUTPUT);
  pinMode(Z2_EN, OUTPUT);
  pinMode(X_EN,  OUTPUT);

  // Z active on boot; X disabled (mutual exclusion from power-on)
  enableZ(true);
  enableX(false);

  // Encoders — internal pull-ups
  // NOTE: at speeds above ~500 RPM or long cable runs, add
  //       external 4.7 kΩ pull-ups to 3.3 V on each A/B line
  //       and remove the line below.
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  encZ1.attachFullQuad(Z1_ENC_A, Z1_ENC_B);
  encZ2.attachFullQuad(Z2_ENC_A, Z2_ENC_B);
  encX .attachFullQuad(X_ENC_A,  X_ENC_B);
  encZ1.clearCount();
  encZ2.clearCount();
  encX .clearCount();

  // Steppers
  applySpeedAccel();
  stepperZ1.setCurrentPosition(0);
  stepperZ2.setCurrentPosition(0);
  stepperX .setCurrentPosition(0);

  Serial.println("============================================");
  Serial.println("  CLOSED-LOOP GANTRY SYSTEM — Z1 Z2 X READY");
  Serial.println("============================================");
  Serial.println("Active axis: Z");
  Serial.println("Commands: F R S T Z P V### A### D###");
  Serial.println("============================================");
}

/* ═══════════════════════════════════════════════════════════
   MAIN LOOP
   ═══════════════════════════════════════════════════════════ */
void loop()
{
  // Always run steppers — must never be skipped
  stepperZ1.run();
  stepperZ2.run();
  stepperX .run();

  handleStateTransitions();   // DECELERATING → IDLE, CORRECTING → IDLE
  handleToggle();             // axis switch once stop is confirmed
  correctZ();                 // encoder correction for Z gantry
  correctX();                 // encoder correction for X
  enforceLimits();            // soft travel limits
  handleSerial();             // ingest and process commands
}

/* ═══════════════════════════════════════════════════════════
   SERIAL INPUT
   ═══════════════════════════════════════════════════════════ */
void handleSerial()
{
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialIdx == 0) return;
      serialBuf[serialIdx] = '\0';
      processCommand(serialBuf);
      serialIdx = 0;
    } else if (serialIdx < (int)sizeof(serialBuf) - 1) {
      serialBuf[serialIdx++] = c;
    }
  }
}

/* ═══════════════════════════════════════════════════════════
   COMMAND PROCESSOR
   ═══════════════════════════════════════════════════════════ */
void processCommand(char *cmd)
{
  // ── F: Jog forward ──
  if (strcmp(cmd, "F") == 0) {
    (activeAxis == AXIS_Z) ? startJogZ(1) : startJogX(1);
  }
  // ── R: Jog reverse ──
  else if (strcmp(cmd, "R") == 0) {
    (activeAxis == AXIS_Z) ? startJogZ(-1) : startJogX(-1);
  }
  // ── S: Stop ──
  else if (strcmp(cmd, "S") == 0) {
    (activeAxis == AXIS_Z) ? requestStopZ() : requestStopX();
  }
  // ── T: Toggle axis (mutual exclusion enforced in handleToggle) ──
  else if (strcmp(cmd, "T") == 0) {
    if (togglePending) { Serial.println("Toggle already pending"); return; }
    togglePending = true;
    (activeAxis == AXIS_Z) ? requestStopZ() : requestStopX();
    Serial.println("Toggle pending — waiting for stop...");
  }
  // ── Z: Zero active axis ──
  else if (strcmp(cmd, "Z") == 0) {
    if (activeAxis == AXIS_Z) {
      if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) {
        Serial.println("ERR: Cannot zero while Z is moving"); return;
      }
      stepperZ1.setCurrentPosition(0);
      stepperZ2.setCurrentPosition(0);
      encZ1.clearCount();
      encZ2.clearCount();
      accumZ1 = accumZ2 = 0.0f;
      Serial.println("Z zeroed (steppers + encoders + accumulators)");
    } else {
      if (stateX != STATE_IDLE) {
        Serial.println("ERR: Cannot zero while X is moving"); return;
      }
      stepperX.setCurrentPosition(0);
      encX.clearCount();
      accumX = 0.0f;
      Serial.println("X zeroed (stepper + encoder + accumulator)");
    }
  }
  // ── P: Print status ──
  else if (strcmp(cmd, "P") == 0) {
    printStatus();
  }
  // ── V###: Max speed ──
  else if (cmd[0] == 'V') {
    float v = atof(cmd + 1);
    if (v > 0) { maxSpeed = v; applySpeedAccel(); Serial.print("Max speed: "); Serial.println(maxSpeed); }
    else         Serial.println("ERR: Speed must be > 0");
  }
  // ── A###: Acceleration ──
  else if (cmd[0] == 'A') {
    float a = atof(cmd + 1);
    if (a > 0) { accel = a; applySpeedAccel(); Serial.print("Accel: "); Serial.println(accel); }
    else         Serial.println("ERR: Accel must be > 0");
  }
  // ── D###: Deadband ──
  else if (cmd[0] == 'D') {
    int d = atoi(cmd + 1);
    if (d >= 0) { deadband = d; Serial.print("Deadband: "); Serial.print(deadband); Serial.println(" counts"); }
    else          Serial.println("ERR: Deadband must be >= 0");
  }
  else {
    Serial.print("Unknown command: "); Serial.println(cmd);
    Serial.println("Valid: F R S T Z P V### A### D###");
  }
}

/* ═══════════════════════════════════════════════════════════
   STATUS PRINT
   ═══════════════════════════════════════════════════════════ */
void printStatus()
{
  auto stateName = [](MotorState s) -> const char* {
    switch (s) {
      case STATE_IDLE:         return "IDLE";
      case STATE_JOGGING:      return "JOGGING";
      case STATE_DECELERATING: return "DECELERATING";
      case STATE_CORRECTING:   return "CORRECTING";
      default:                 return "UNKNOWN";
    }
  };

  Serial.println("\n========== SYSTEM STATUS ==========");
  Serial.print  ("Active axis   : "); Serial.println(activeAxis == AXIS_Z ? "Z" : "X");
  Serial.print  ("Toggle pending: "); Serial.println(togglePending ? "YES" : "no");

  Serial.println("──── Z1 ────────────────────────────");
  Serial.print  ("  State        : "); Serial.println(stateName(stateZ1));
  Serial.print  ("  Step pos     : "); Serial.println(stepperZ1.currentPosition());
  Serial.print  ("  Enc count    : "); Serial.println(encZ1.getCount());
  Serial.print  ("  Expected enc : "); Serial.println(expectedEnc(stepperZ1.currentPosition()));
  Serial.print  ("  Error        : "); Serial.println(encErrorZ1());
  Serial.print  ("  Accumulator  : "); Serial.println(accumZ1);

  Serial.println("──── Z2 ────────────────────────────");
  Serial.print  ("  State        : "); Serial.println(stateName(stateZ2));
  Serial.print  ("  Step pos     : "); Serial.println(stepperZ2.currentPosition());
  Serial.print  ("  Enc count    : "); Serial.println(encZ2.getCount());
  Serial.print  ("  Expected enc : "); Serial.println(expectedEnc(stepperZ2.currentPosition()));
  Serial.print  ("  Error        : "); Serial.println(encErrorZ2());
  Serial.print  ("  Accumulator  : "); Serial.println(accumZ2);

  Serial.println("──── Z SYNC ────────────────────────");
  Serial.print  ("  Z1-Z2 delta  : "); Serial.println(encZ1.getCount() - encZ2.getCount());

  Serial.println("──── X ─────────────────────────────");
  Serial.print  ("  State        : "); Serial.println(stateName(stateX));
  Serial.print  ("  Step pos     : "); Serial.println(stepperX.currentPosition());
  Serial.print  ("  Enc count    : "); Serial.println(encX.getCount());
  Serial.print  ("  Expected enc : "); Serial.println(expectedEnc(stepperX.currentPosition()));
  Serial.print  ("  Error        : "); Serial.println(encErrorX());
  Serial.print  ("  Accumulator  : "); Serial.println(accumX);

  Serial.println("──── PARAMS ────────────────────────");
  Serial.print  ("  Max speed    : "); Serial.println(maxSpeed);
  Serial.print  ("  Accel        : "); Serial.println(accel);
  Serial.print  ("  Deadband     : "); Serial.print(deadband); Serial.println(" counts");
  Serial.print  ("  Z limits     : "); Serial.print(Z_MIN); Serial.print(" to "); Serial.println(Z_MAX);
  Serial.print  ("  X limits     : "); Serial.print(X_MIN); Serial.print(" to "); Serial.println(X_MAX);
  Serial.println("====================================\n");
}
