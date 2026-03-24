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
  Lead screw    : 2 mm pitch  →  1 rev = 2 mm linear travel
  mm → steps    : 1600 / 2   = 800 steps/mm
  Encoder CPR   : 1000 × 4   = 4000  (full quadrature decoding)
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
  F           → Jog active axis forward  (to soft limit)
  R           → Jog active axis reverse  (to soft limit)
  S           → Smooth decelerated stop
  T           → Toggle active axis (Z ↔ X); waits for full stop
  Z           → Zero active axis  (steppers + encoders + accums)
  P           → Print full system status
  M###.##     → Move active axis by ### mm  (e.g. M10.5 or M-3)
                Positive = forward, negative = reverse.
                Relative to current position.
  G###.##     → Go to absolute position in mm (e.g. G25.0)
  V###        → Set max jog speed in mm/s   e.g. V5.0
  A###        → Set acceleration  in mm/s²  e.g. A2.0
  D###        → Set correction deadband     e.g. D3  (encoder counts)

CORRECTION LOGIC  (runs only when motors are fully stopped)
  1. Z1 individual  — correct Z1 stepper vs Z1 encoder
  2. Z2 individual  — correct Z2 stepper vs Z2 encoder
  3. Z gantry sync  — if Z1/Z2 encoders still differ after
     individual corrections, trim each toward their average.
     Sync remainder is kept in a float accumulator.
  4. X individual   — correct X stepper vs X encoder
  Correction accumulators are only cleared when a correction
  move COMPLETES — never on a mid-poll deadband check — so
  sub-step remainders are never silently discarded.

BUGS FIXED vs PREVIOUS VERSION
  1. Accumulator no longer zeroed on every idle deadband poll;
     only cleared when a correction move completes (CORRECTING→IDLE).
  2. Gantry sync trim now uses its own float accumulator so
     small sync deltas (trim < 1 step after truncation) are not lost.
  3. float speed() comparisons now use epsilon (< 1.0) instead of == 0.
  4. Stale pre-correction encoder snapshot removed from correctZ();
     live encoder reads used directly in pass 3.
  5. Forward declarations added for all functions.
  6. V / A commands now accept mm/s and mm/s² and convert internally.

STATE MACHINE  (per axis)
  IDLE → JOGGING          on F / R / M / G command
  JOGGING → DECELERATING  on S / limit hit / toggle
  DECELERATING → IDLE     when distanceToGo==0 && |speed|<1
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

#define LEAD_SCREW_PITCH_MM   2.0f   // mm per revolution
// 1600 steps / 2 mm = 800 steps per mm
#define STEPS_PER_MM          ((float)STEPS_PER_REV / LEAD_SCREW_PITCH_MM)   // 800.0

#define ENCODER_PPR           1000
#define ENCODER_CPR           (ENCODER_PPR * 4)                               // 4000

#define ENC_PER_STEP          ((float)ENCODER_CPR  / (float)STEPS_PER_REV)   // 2.5
#define STEP_PER_ENC          ((float)STEPS_PER_REV / (float)ENCODER_CPR)    // 0.4

// Speed epsilon — anything below this is treated as stopped
#define SPEED_EPSILON         1.0f   // steps/s

/* ─────────────────────────────────────────────────────────
   PIN DEFINITIONS
   ───────────────────────────────────────────────────────── */
#define Z1_ENC_A   32
#define Z1_ENC_B   33
#define Z1_STEP    18
#define Z1_DIR     19
#define Z1_EN      21

#define Z2_ENC_A   34
#define Z2_ENC_B   35
#define Z2_STEP    22
#define Z2_DIR     23
#define Z2_EN      25

#define X_ENC_A    36
#define X_ENC_B    39
#define X_STEP     26
#define X_DIR      27
#define X_EN       14

/* ─────────────────────────────────────────────────────────
   SOFT TRAVEL LIMITS  (mm from home — converted to steps)
   ───────────────────────────────────────────────────────── */
#define Z_MIN_MM   -50.0f
#define Z_MAX_MM    50.0f
#define X_MIN_MM   -50.0f
#define X_MAX_MM    50.0f

// Precomputed step limits
static const long Z_MIN = (long)(Z_MIN_MM * STEPS_PER_MM);  // -10000
static const long Z_MAX = (long)(Z_MAX_MM * STEPS_PER_MM);  //  10000
static const long X_MIN = (long)(X_MIN_MM * STEPS_PER_MM);  // -10000
static const long X_MAX = (long)(X_MAX_MM * STEPS_PER_MM);  //  10000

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
   Stored in steps/s and steps/s² internally;
   user interface is in mm/s and mm/s².
   ───────────────────────────────────────────────────────── */
float maxSpeedSteps = 4000.0f;   // steps/s  (= 5 mm/s)
float accelSteps    = 1600.0f;   // steps/s² (= 2 mm/s²)
int   deadband      =    3;      // encoder counts — tune on bench

/* ─────────────────────────────────────────────────────────
   STATE MACHINE
   ───────────────────────────────────────────────────────── */
enum MotorState {
  STATE_IDLE,
  STATE_JOGGING,
  STATE_MOVING,        // distance / absolute move in progress
  STATE_DECELERATING,
  STATE_CORRECTING
};

MotorState stateZ1 = STATE_IDLE;
MotorState stateZ2 = STATE_IDLE;
MotorState stateX  = STATE_IDLE;

// Sub-step remainder accumulators — individual correction
float accumZ1 = 0.0f;
float accumZ2 = 0.0f;
float accumX  = 0.0f;

// Sub-step remainder accumulator — gantry sync (FIX #2)
float accumSync = 0.0f;

/* ─────────────────────────────────────────────────────────
   AXIS SELECTION
   ───────────────────────────────────────────────────────── */
enum Axis { AXIS_Z, AXIS_X };
Axis activeAxis    = AXIS_Z;
bool togglePending = false;

/* ─────────────────────────────────────────────────────────
   SERIAL BUFFER
   ───────────────────────────────────────────────────────── */
char serialBuf[32];
byte serialIdx = 0;

/* ─────────────────────────────────────────────────────────
   FORWARD DECLARATIONS  (FIX #5)
   ───────────────────────────────────────────────────────── */
void applySpeedAccel();
void enableZ1(bool on);
void enableZ2(bool on);
void enableX (bool on);
void enableZ (bool on);
long expectedEnc(long stepPos);
long encErrorZ1();
long encErrorZ2();
long encErrorX();
void startJogZ(int dir);
void startJogX(int dir);
void startMoveZ(float mm);
void startMoveX(float mm);
void startGotoZ(float mm);
void startGotoX(float mm);
void requestStopZ();
void requestStopX();
void enforceLimits();
void handleStateTransitions();
void handleToggle();
void correctZ();
void correctX();
void handleSerial();
void processCommand(char *cmd);
void printStatus();

/* ═══════════════════════════════════════════════════════════
   HELPERS — ENABLE
   ═══════════════════════════════════════════════════════════ */
inline void enableZ1(bool on) { digitalWrite(Z1_EN, on ? TB6560_EN_ON : TB6560_EN_OFF); }
inline void enableZ2(bool on) { digitalWrite(Z2_EN, on ? TB6560_EN_ON : TB6560_EN_OFF); }
inline void enableX (bool on) { digitalWrite(X_EN,  on ? TB6560_EN_ON : TB6560_EN_OFF); }
inline void enableZ (bool on) { enableZ1(on); enableZ2(on); }

/* ═══════════════════════════════════════════════════════════
   HELPERS — UNIT CONVERSION
   ═══════════════════════════════════════════════════════════ */
inline float mmToSteps(float mm)   { return mm * STEPS_PER_MM; }
inline float stepsToMm(long steps) { return (float)steps / STEPS_PER_MM; }

/* ═══════════════════════════════════════════════════════════
   HELPERS — SPEED / ACCEL
   ═══════════════════════════════════════════════════════════ */
void applySpeedAccel()
{
  stepperZ1.setMaxSpeed(maxSpeedSteps);
  stepperZ2.setMaxSpeed(maxSpeedSteps);
  stepperX .setMaxSpeed(maxSpeedSteps);
  stepperZ1.setAcceleration(accelSteps);
  stepperZ2.setAcceleration(accelSteps);
  stepperX .setAcceleration(accelSteps);
}

/* ═══════════════════════════════════════════════════════════
   HELPERS — ENCODER ERROR
   ═══════════════════════════════════════════════════════════ */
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
   DISTANCE MOVE  (relative, in mm)
   ═══════════════════════════════════════════════════════════ */
void startMoveZ(float mm)
{
  if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) {
    Serial.println("ERR: Z not idle — stop first"); return;
  }
  long deltaSteps = (long)roundf(mmToSteps(mm));
  if (deltaSteps == 0) { Serial.println("WARN: move rounds to 0 steps"); return; }

  long target = constrain(stepperZ1.currentPosition() + deltaSteps, Z_MIN, Z_MAX);
  if (target == stepperZ1.currentPosition()) {
    Serial.println("ERR: target is at or beyond travel limit"); return;
  }
  enableZ(true);
  stepperZ1.moveTo(target);
  stepperZ2.moveTo(target);
  stateZ1 = STATE_MOVING;
  stateZ2 = STATE_MOVING;
  Serial.print("Z MOVE "); Serial.print(mm, 3);
  Serial.print(" mm  ("); Serial.print(deltaSteps);
  Serial.print(" steps)  target="); Serial.print(stepsToMm(target), 3);
  Serial.println(" mm");
}

void startMoveX(float mm)
{
  if (stateX != STATE_IDLE) {
    Serial.println("ERR: X not idle — stop first"); return;
  }
  long deltaSteps = (long)roundf(mmToSteps(mm));
  if (deltaSteps == 0) { Serial.println("WARN: move rounds to 0 steps"); return; }

  long target = constrain(stepperX.currentPosition() + deltaSteps, X_MIN, X_MAX);
  if (target == stepperX.currentPosition()) {
    Serial.println("ERR: target is at or beyond travel limit"); return;
  }
  enableX(true);
  stepperX.moveTo(target);
  stateX = STATE_MOVING;
  Serial.print("X MOVE "); Serial.print(mm, 3);
  Serial.print(" mm  ("); Serial.print(deltaSteps);
  Serial.print(" steps)  target="); Serial.print(stepsToMm(target), 3);
  Serial.println(" mm");
}

/* ═══════════════════════════════════════════════════════════
   ABSOLUTE GOTO  (in mm from home)
   ═══════════════════════════════════════════════════════════ */
void startGotoZ(float mm)
{
  if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) {
    Serial.println("ERR: Z not idle — stop first"); return;
  }
  long target = constrain((long)roundf(mmToSteps(mm)), Z_MIN, Z_MAX);
  enableZ(true);
  stepperZ1.moveTo(target);
  stepperZ2.moveTo(target);
  stateZ1 = STATE_MOVING;
  stateZ2 = STATE_MOVING;
  Serial.print("Z GOTO "); Serial.print(stepsToMm(target), 3); Serial.println(" mm");
}

void startGotoX(float mm)
{
  if (stateX != STATE_IDLE) {
    Serial.println("ERR: X not idle — stop first"); return;
  }
  long target = constrain((long)roundf(mmToSteps(mm)), X_MIN, X_MAX);
  enableX(true);
  stepperX.moveTo(target);
  stateX = STATE_MOVING;
  Serial.print("X GOTO "); Serial.print(stepsToMm(target), 3); Serial.println(" mm");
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
  long zPos = stepperZ1.currentPosition();
  if (zPos >= Z_MAX && stepperZ1.speed() > SPEED_EPSILON)  { requestStopZ(); Serial.println("LIMIT: Z forward"); }
  if (zPos <= Z_MIN && stepperZ1.speed() < -SPEED_EPSILON) { requestStopZ(); Serial.println("LIMIT: Z reverse"); }

  long xPos = stepperX.currentPosition();
  if (xPos >= X_MAX && stepperX.speed() > SPEED_EPSILON)   { requestStopX(); Serial.println("LIMIT: X forward"); }
  if (xPos <= X_MIN && stepperX.speed() < -SPEED_EPSILON)  { requestStopX(); Serial.println("LIMIT: X reverse"); }
}

/* ═══════════════════════════════════════════════════════════
   STATE TRANSITIONS
   FIX #3: use SPEED_EPSILON instead of == 0 for float speed()
   FIX #1: accumulators cleared only here on CORRECTING→IDLE,
           NOT inside the correction poll when error < deadband.
   ═══════════════════════════════════════════════════════════ */
void handleStateTransitions()
{
  // ── Z1 ──
  if ((stateZ1 == STATE_DECELERATING || stateZ1 == STATE_JOGGING || stateZ1 == STATE_MOVING) &&
      stepperZ1.distanceToGo() == 0 &&
      fabsf(stepperZ1.speed()) < SPEED_EPSILON)
  {
    stateZ1 = STATE_IDLE;
    if (stateZ1 != STATE_IDLE) {}  // suppress unused warning
    Serial.println("Z1 IDLE");
  }
  if (stateZ1 == STATE_CORRECTING && stepperZ1.distanceToGo() == 0) {
    stateZ1 = STATE_IDLE;
    accumZ1 = 0.0f;   // clear only on correction COMPLETE (FIX #1)
    Serial.println("Z1 CORR DONE");
  }

  // ── Z2 ──
  if ((stateZ2 == STATE_DECELERATING || stateZ2 == STATE_JOGGING || stateZ2 == STATE_MOVING) &&
      stepperZ2.distanceToGo() == 0 &&
      fabsf(stepperZ2.speed()) < SPEED_EPSILON)
  {
    stateZ2 = STATE_IDLE;
    Serial.println("Z2 IDLE");
  }
  if (stateZ2 == STATE_CORRECTING && stepperZ2.distanceToGo() == 0) {
    stateZ2 = STATE_IDLE;
    accumZ2 = 0.0f;   // clear only on correction COMPLETE (FIX #1)
    // If both sync corrections are done, clear sync accumulator too
    if (stateZ1 == STATE_IDLE) accumSync = 0.0f;
    Serial.println("Z2 CORR DONE");
  }

  // ── X ──
  if ((stateX == STATE_DECELERATING || stateX == STATE_JOGGING || stateX == STATE_MOVING) &&
      stepperX.distanceToGo() == 0 &&
      fabsf(stepperX.speed()) < SPEED_EPSILON)
  {
    stateX = STATE_IDLE;
    Serial.println("X IDLE");
  }
  if (stateX == STATE_CORRECTING && stepperX.distanceToGo() == 0) {
    stateX = STATE_IDLE;
    accumX = 0.0f;    // clear only on correction COMPLETE (FIX #1)
    Serial.println("X CORR DONE");
  }
}

/* ═══════════════════════════════════════════════════════════
   AXIS TOGGLE
   ═══════════════════════════════════════════════════════════ */
void handleToggle()
{
  if (!togglePending) return;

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
   FIX #1: Accumulators are NOT zeroed here on deadband check.
           They accumulate across polls and are only reset in
           handleStateTransitions() when CORRECTING→IDLE.

   FIX #2: Gantry sync now uses accumSync so small deltas that
           truncate to 0 steps are not silently dropped.

   FIX #4: Pass 3 reads encoder counts live (not a pre-snapshot)
           so it always reflects the real current state.
   ═══════════════════════════════════════════════════════════ */
void correctZ()
{
  if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) return;

  /* ── Pass 1: Z1 individual ── */
  {
    long err = encErrorZ1();
    if (abs(err) > deadband) {
      accumZ1 += (float)err * STEP_PER_ENC;
      long steps = (long)accumZ1;
      if (steps != 0) {
        // Do NOT zero accumZ1 here — remainder stays alive
        // accumZ1 is only cleared in handleStateTransitions on CORR DONE
        long target = constrain(stepperZ1.currentPosition() + steps, Z_MIN, Z_MAX);
        stepperZ1.moveTo(target);
        stateZ1 = STATE_CORRECTING;
        Serial.print("Z1 CORR | err="); Serial.print(err);
        Serial.print(" steps="); Serial.println(steps);
      }
      // If steps==0, remainder stays in accumZ1 to build up next cycle
    }
    // FIX #1: no else { accumZ1 = 0; } here
  }

  /* ── Pass 2: Z2 individual ── */
  {
    long err = encErrorZ2();
    if (abs(err) > deadband) {
      accumZ2 += (float)err * STEP_PER_ENC;
      long steps = (long)accumZ2;
      if (steps != 0) {
        long target = constrain(stepperZ2.currentPosition() + steps, Z_MIN, Z_MAX);
        stepperZ2.moveTo(target);
        stateZ2 = STATE_CORRECTING;
        Serial.print("Z2 CORR | err="); Serial.print(err);
        Serial.print(" steps="); Serial.println(steps);
      }
    }
    // FIX #1: no else { accumZ2 = 0; } here
  }

  /* ── Pass 3: Gantry sync ── */
  // FIX #4: live reads instead of stale pre-correction snapshot
  if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) return;

  long syncDelta = encZ1.getCount() - encZ2.getCount();  // FIX #4
  if (abs(syncDelta) > deadband) {
    // FIX #2: use accumSync so sub-step sync remainders are never lost
    accumSync += (float)syncDelta * 0.5f * STEP_PER_ENC;
    long trim = (long)accumSync;
    if (trim != 0) {
      // accumSync remainder stays; only the integer part is applied
      long z1Target = constrain(stepperZ1.currentPosition() - trim, Z_MIN, Z_MAX);
      long z2Target = constrain(stepperZ2.currentPosition() + trim, Z_MIN, Z_MAX);
      stepperZ1.moveTo(z1Target);
      stepperZ2.moveTo(z2Target);
      stateZ1 = STATE_CORRECTING;
      stateZ2 = STATE_CORRECTING;
      Serial.print("Z SYNC  | delta="); Serial.print(syncDelta);
      Serial.print(" trim="); Serial.println(trim);
    }
    // If trim==0 remainder lives in accumSync for next cycle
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
      long target = constrain(stepperX.currentPosition() + steps, X_MIN, X_MAX);
      stepperX.moveTo(target);
      stateX = STATE_CORRECTING;
      Serial.print("X  CORR | err="); Serial.print(err);
      Serial.print(" steps="); Serial.println(steps);
    }
    // FIX #1: no else { accumX = 0; } here
  }
}

/* ═══════════════════════════════════════════════════════════
   SETUP
   ═══════════════════════════════════════════════════════════ */
void setup()
{
  Serial.begin(115200);
  delay(300);

  pinMode(Z1_EN, OUTPUT);
  pinMode(Z2_EN, OUTPUT);
  pinMode(X_EN,  OUTPUT);

  // Z active on boot; X disabled
  enableZ(true);
  enableX(false);

  // Encoders — internal pull-ups
  // NOTE: at speeds above ~500 RPM or long cable runs, add
  //       external 4.7 kΩ pull-ups to 3.3 V on each A/B line.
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
  Serial.print  ("  Lead screw pitch : "); Serial.print(LEAD_SCREW_PITCH_MM); Serial.println(" mm/rev");
  Serial.print  ("  Steps/mm         : "); Serial.println(STEPS_PER_MM);
  Serial.print  ("  Max speed        : "); Serial.print(maxSpeedSteps / STEPS_PER_MM, 2); Serial.println(" mm/s");
  Serial.print  ("  Acceleration     : "); Serial.print(accelSteps    / STEPS_PER_MM, 2); Serial.println(" mm/s²");
  Serial.println("  Active axis: Z");
  Serial.println("--------------------------------------------");
  Serial.println("  Commands: F R S T Z P");
  Serial.println("            M<mm>   relative move  e.g. M10.5");
  Serial.println("            G<mm>   absolute goto  e.g. G-25.0");
  Serial.println("            V<mm/s> speed          e.g. V5.0");
  Serial.println("            A<mm/s²> accel         e.g. A2.0");
  Serial.println("            D<counts> deadband     e.g. D3");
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

  handleStateTransitions();
  handleToggle();
  correctZ();
  correctX();
  enforceLimits();
  handleSerial();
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
  // ── T: Toggle axis ──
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
      accumZ1 = accumZ2 = accumSync = 0.0f;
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
  // ── M<mm>: Relative move ──
  else if (cmd[0] == 'M') {
    float mm = atof(cmd + 1);
    if (mm == 0.0f) { Serial.println("ERR: M requires a non-zero distance e.g. M10.5"); return; }
    (activeAxis == AXIS_Z) ? startMoveZ(mm) : startMoveX(mm);
  }
  // ── G<mm>: Absolute goto ──
  else if (cmd[0] == 'G') {
    float mm = atof(cmd + 1);
    (activeAxis == AXIS_Z) ? startGotoZ(mm) : startGotoX(mm);
  }
  // ── P: Print status ──
  else if (strcmp(cmd, "P") == 0) {
    printStatus();
  }
  // ── V<mm/s>: Max speed ──
  else if (cmd[0] == 'V') {
    float v = atof(cmd + 1);
    if (v > 0) {
      maxSpeedSteps = v * STEPS_PER_MM;
      applySpeedAccel();
      Serial.print("Max speed: "); Serial.print(v, 3); Serial.println(" mm/s");
    } else {
      Serial.println("ERR: Speed must be > 0");
    }
  }
  // ── A<mm/s²>: Acceleration ──
  else if (cmd[0] == 'A') {
    float a = atof(cmd + 1);
    if (a > 0) {
      accelSteps = a * STEPS_PER_MM;
      applySpeedAccel();
      Serial.print("Accel: "); Serial.print(a, 3); Serial.println(" mm/s²");
    } else {
      Serial.println("ERR: Accel must be > 0");
    }
  }
  // ── D<counts>: Deadband ──
  else if (cmd[0] == 'D') {
    int d = atoi(cmd + 1);
    if (d >= 0) { deadband = d; Serial.print("Deadband: "); Serial.print(deadband); Serial.println(" counts"); }
    else          Serial.println("ERR: Deadband must be >= 0");
  }
  else {
    Serial.print("Unknown command: "); Serial.println(cmd);
    Serial.println("Valid: F R S T Z P M<mm> G<mm> V<mm/s> A<mm/s²> D<counts>");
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
      case STATE_MOVING:       return "MOVING";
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
  Serial.print  ("  Position mm  : "); Serial.println(stepsToMm(stepperZ1.currentPosition()), 4);
  Serial.print  ("  Enc count    : "); Serial.println(encZ1.getCount());
  Serial.print  ("  Expected enc : "); Serial.println(expectedEnc(stepperZ1.currentPosition()));
  Serial.print  ("  Error        : "); Serial.println(encErrorZ1());
  Serial.print  ("  Accumulator  : "); Serial.println(accumZ1, 4);

  Serial.println("──── Z2 ────────────────────────────");
  Serial.print  ("  State        : "); Serial.println(stateName(stateZ2));
  Serial.print  ("  Step pos     : "); Serial.println(stepperZ2.currentPosition());
  Serial.print  ("  Position mm  : "); Serial.println(stepsToMm(stepperZ2.currentPosition()), 4);
  Serial.print  ("  Enc count    : "); Serial.println(encZ2.getCount());
  Serial.print  ("  Expected enc : "); Serial.println(expectedEnc(stepperZ2.currentPosition()));
  Serial.print  ("  Error        : "); Serial.println(encErrorZ2());
  Serial.print  ("  Accumulator  : "); Serial.println(accumZ2, 4);

  Serial.println("──── Z SYNC ────────────────────────");
  Serial.print  ("  Z1-Z2 delta  : "); Serial.println(encZ1.getCount() - encZ2.getCount());
  Serial.print  ("  Sync accum   : "); Serial.println(accumSync, 4);

  Serial.println("──── X ─────────────────────────────");
  Serial.print  ("  State        : "); Serial.println(stateName(stateX));
  Serial.print  ("  Step pos     : "); Serial.println(stepperX.currentPosition());
  Serial.print  ("  Position mm  : "); Serial.println(stepsToMm(stepperX.currentPosition()), 4);
  Serial.print  ("  Enc count    : "); Serial.println(encX.getCount());
  Serial.print  ("  Expected enc : "); Serial.println(expectedEnc(stepperX.currentPosition()));
  Serial.print  ("  Error        : "); Serial.println(encErrorX());
  Serial.print  ("  Accumulator  : "); Serial.println(accumX, 4);

  Serial.println("──── PARAMS ────────────────────────");
  Serial.print  ("  Max speed    : "); Serial.print(maxSpeedSteps / STEPS_PER_MM, 3); Serial.println(" mm/s");
  Serial.print  ("  Accel        : "); Serial.print(accelSteps    / STEPS_PER_MM, 3); Serial.println(" mm/s²");
  Serial.print  ("  Deadband     : "); Serial.print(deadband); Serial.println(" counts");
  Serial.print  ("  Z limits     : "); Serial.print(Z_MIN_MM); Serial.print(" to "); Serial.print(Z_MAX_MM); Serial.println(" mm");
  Serial.print  ("  X limits     : "); Serial.print(X_MIN_MM); Serial.print(" to "); Serial.print(X_MAX_MM); Serial.println(" mm");
  Serial.print  ("  Steps/mm     : "); Serial.println(STEPS_PER_MM);
  Serial.println("====================================\n");
}
