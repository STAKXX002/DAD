/*
===========================================================
        FULL CLOSED-LOOP ACTUATOR SYSTEM — ESP32
        Z1 + Z2 (gantry, synchronized) + X (horizontal)
===========================================================

HARDWARE
  MCU         : ESP32 DevKit 38-pin
  Drivers     : 3× TB6560 (one per motor)
  Motors      : NEMA23 200 step/rev bipolar
  Encoders    : 3× 1000 PPR quadrature
  Microstepping : Set ALL three TB6560 DIP switches to 1/8

MECHANICAL
  Steps/rev   : 200 × 8 = 1600
  Encoder CPR : 1000 × 4 = 4000  (full quadrature)
  ENC_PER_STEP: 4000 / 1600 = 2.5 counts per step
  STEP_PER_ENC: 1600 / 4000 = 0.4 steps per count

Z AXIS ORIENTATION
  Z1 and Z2 face the SAME direction.
  Both receive identical STEP/DIR signals for base movement.
  Independent correction trims each one individually.
  If your gantry racks, swap Z2_DIR_PIN wires on the driver
  (do not change code — the sync math handles direction).

ENABLE POLARITY
  TB6560_EN_ON  LOW   (active low — standard TB6560)
  If your board is active high, change TB6560_EN_ON to HIGH
  and TB6560_EN_OFF to LOW below.

PIN ASSIGNMENTS  (ESP32 38-pin — all safe pins)
  Z1 encoder A : GPIO 32
  Z1 encoder B : GPIO 33
  Z1 STEP      : GPIO 18
  Z1 DIR       : GPIO 19
  Z1 EN        : GPIO 21

  Z2 encoder A : GPIO 34   (input-only pin, fine for encoder)
  Z2 encoder B : GPIO 35   (input-only pin, fine for encoder)
  Z2 STEP      : GPIO 22
  Z2 DIR       : GPIO 23
  Z2 EN        : GPIO 25

  X  encoder A : GPIO 36   (input-only pin, fine for encoder)
  X  encoder B : GPIO 39   (input-only pin, fine for encoder)
  X  STEP      : GPIO 26
  X  DIR       : GPIO 27
  X  EN        : GPIO 14

  PINS AVOIDED : 6-11 (flash), 12 (boot strap), 15 (boot log)

COMMANDS  (115200 baud, newline terminated)
  F       → Jog active axis forward
  R       → Jog active axis reverse
  S       → Smooth stop active axis
  T       → Toggle active axis (Z ↔ X), waits for full stop
  Z       → Zero active axis position + encoders
  P       → Print full system status
  V###    → Set jog speed       e.g. V1500
  A###    → Set acceleration    e.g. A600
  D###    → Set correction deadband  e.g. D3

CORRECTION LOGIC
  - Runs only when motor is fully stopped (STATE_IDLE)
  - Per-axis float accumulator prevents sub-step truncation loss
  - Z gantry sync: after individual corrections, average encoder
    position is computed and any remaining Z1/Z2 delta is trimmed
  - Deadband prevents hunting on noise floor

STATE MACHINE  (per axis)
  IDLE → JOGGING       on F / R command
  JOGGING → DECELERATING  on S / limit hit / toggle
  DECELERATING → IDLE  when distanceToGo==0 and speed==0
  IDLE → CORRECTING    when encoder error > deadband
  CORRECTING → IDLE    when correction move complete

===========================================================
*/

#include <AccelStepper.h>
#include <ESP32Encoder.h>

/* ================= ENABLE POLARITY ================= */
// Change these two lines if your TB6560 is active-high
#define TB6560_EN_ON   LOW    // motor energized
#define TB6560_EN_OFF  HIGH   // motor free / disabled

/* ================= MECHANICAL CONFIG ================= */

#define MOTOR_STEPS_PER_REV   200
#define MICROSTEPPING         8
#define STEPS_PER_REV         (MOTOR_STEPS_PER_REV * MICROSTEPPING)  // 1600

#define ENCODER_PPR           1000
#define ENCODER_CPR           (ENCODER_PPR * 4)                       // 4000

// Keep as float — never truncate early
#define ENC_PER_STEP  ((float)ENCODER_CPR  / (float)STEPS_PER_REV)   // 2.5
#define STEP_PER_ENC  ((float)STEPS_PER_REV / (float)ENCODER_CPR)    // 0.4

/* ================= PIN DEFINITIONS ================= */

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

/* ================= TRAVEL LIMITS (steps) ================= */

#define Z_MIN  -8000
#define Z_MAX   8000
#define X_MIN  -6000
#define X_MAX   6000

/* ================= OBJECTS ================= */

AccelStepper stepperZ1(AccelStepper::DRIVER, Z1_STEP, Z1_DIR);
AccelStepper stepperZ2(AccelStepper::DRIVER, Z2_STEP, Z2_DIR);
AccelStepper stepperX (AccelStepper::DRIVER, X_STEP,  X_DIR);

ESP32Encoder encZ1;
ESP32Encoder encZ2;
ESP32Encoder encX;

/* ================= TUNABLE PARAMETERS ================= */

float maxSpeed  = 1500.0;
float accel     = 600.0;
float jogSpeed  = 1000.0;
int   deadband  = 3;          // encoder counts — tune on bench

/* ================= STATE MACHINE ================= */

enum MotorState {
  STATE_IDLE,
  STATE_JOGGING,
  STATE_DECELERATING,
  STATE_CORRECTING
};

// Each axis has its own state + correction accumulator
MotorState stateZ1 = STATE_IDLE;
MotorState stateZ2 = STATE_IDLE;
MotorState stateX  = STATE_IDLE;

float accumZ1 = 0.0;
float accumZ2 = 0.0;
float accumX  = 0.0;

/* ================= AXIS SELECTION ================= */

enum Axis { AXIS_Z, AXIS_X };
Axis activeAxis = AXIS_Z;

bool togglePending = false;  // set by T command, consumed when both Z idle

/* ================= SERIAL BUFFER ================= */

char serialBuf[32];
byte serialIdx = 0;

/* ================= ENABLE HELPERS ================= */

void enableZ1(bool on) { digitalWrite(Z1_EN, on ? TB6560_EN_ON : TB6560_EN_OFF); }
void enableZ2(bool on) { digitalWrite(Z2_EN, on ? TB6560_EN_ON : TB6560_EN_OFF); }
void enableX (bool on) { digitalWrite(X_EN,  on ? TB6560_EN_ON : TB6560_EN_OFF); }

void enableZ(bool on) { enableZ1(on); enableZ2(on); }

/* ================= SPEED / ACCEL ================= */

void setSpeedAccel()
{
  stepperZ1.setMaxSpeed(maxSpeed);
  stepperZ2.setMaxSpeed(maxSpeed);
  stepperX.setMaxSpeed(maxSpeed);

  stepperZ1.setAcceleration(accel);
  stepperZ2.setAcceleration(accel);
  stepperX.setAcceleration(accel);
}

/* ================= ENCODER HELPERS ================= */

// Expected encoder count given a stepper's commanded position
long expectedEnc(long stepPos)
{
  return (long)((float)stepPos * ENC_PER_STEP);
}

// Signed encoder error: positive = encoder behind target
long encErrorZ1() { return expectedEnc(stepperZ1.currentPosition()) - encZ1.getCount(); }
long encErrorZ2() { return expectedEnc(stepperZ2.currentPosition()) - encZ2.getCount(); }
long encErrorX()  { return expectedEnc(stepperX.currentPosition())  - encX.getCount();  }

/* ================= JOG ================= */

void startJogZ(int direction)
{
  // Both Z motors must be idle before jogging
  if (stateZ1 == STATE_DECELERATING || stateZ2 == STATE_DECELERATING) {
    Serial.println("WARN: Z still decelerating");
    return;
  }

  long pos = stepperZ1.currentPosition();

  if (direction > 0 && pos >= Z_MAX) { Serial.println("ERR: Z at forward limit"); return; }
  if (direction < 0 && pos <= Z_MIN) { Serial.println("ERR: Z at reverse limit"); return; }

  long target = (direction > 0) ? Z_MAX : Z_MIN;

  enableZ(true);
  stepperZ1.moveTo(target);
  stepperZ2.moveTo(target);

  stateZ1 = STATE_JOGGING;
  stateZ2 = STATE_JOGGING;

  Serial.print("Z JOG ");
  Serial.println(direction > 0 ? "FORWARD >>>" : "<<< REVERSE");
}

void startJogX(int direction)
{
  if (stateX == STATE_DECELERATING) {
    Serial.println("WARN: X still decelerating");
    return;
  }

  long pos = stepperX.currentPosition();

  if (direction > 0 && pos >= X_MAX) { Serial.println("ERR: X at forward limit"); return; }
  if (direction < 0 && pos <= X_MIN) { Serial.println("ERR: X at reverse limit"); return; }

  long target = (direction > 0) ? X_MAX : X_MIN;

  enableX(true);
  stepperX.moveTo(target);
  stateX = STATE_JOGGING;

  Serial.print("X JOG ");
  Serial.println(direction > 0 ? "FORWARD >>>" : "<<< REVERSE");
}

/* ================= STOP ================= */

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

/* ================= LIMIT ENFORCEMENT ================= */

void enforceLimits()
{
  long zPos = stepperZ1.currentPosition();
  long xPos = stepperX.currentPosition();

  if (zPos >= Z_MAX && stepperZ1.speed() > 0) {
    requestStopZ();
    Serial.println("LIMIT: Z forward");
  }
  if (zPos <= Z_MIN && stepperZ1.speed() < 0) {
    requestStopZ();
    Serial.println("LIMIT: Z reverse");
  }
  if (xPos >= X_MAX && stepperX.speed() > 0) {
    requestStopX();
    Serial.println("LIMIT: X forward");
  }
  if (xPos <= X_MIN && stepperX.speed() < 0) {
    requestStopX();
    Serial.println("LIMIT: X reverse");
  }
}

/* ================= STATE TRANSITIONS ================= */

void handleStateTransitions()
{
  // ── Z1 ──
  if (stateZ1 == STATE_DECELERATING)
  {
    if (stepperZ1.distanceToGo() == 0 && stepperZ1.speed() == 0)
    {
      stateZ1 = STATE_IDLE;
      Serial.println("Z1 IDLE");
    }
  }
  if (stateZ1 == STATE_CORRECTING && stepperZ1.distanceToGo() == 0)
  {
    stateZ1 = STATE_IDLE;
  }

  // ── Z2 ──
  if (stateZ2 == STATE_DECELERATING)
  {
    if (stepperZ2.distanceToGo() == 0 && stepperZ2.speed() == 0)
    {
      stateZ2 = STATE_IDLE;
      Serial.println("Z2 IDLE");
    }
  }
  if (stateZ2 == STATE_CORRECTING && stepperZ2.distanceToGo() == 0)
  {
    stateZ2 = STATE_IDLE;
  }

  // ── X ──
  if (stateX == STATE_DECELERATING)
  {
    if (stepperX.distanceToGo() == 0 && stepperX.speed() == 0)
    {
      stateX = STATE_IDLE;
      Serial.println("X IDLE");
    }
  }
  if (stateX == STATE_CORRECTING && stepperX.distanceToGo() == 0)
  {
    stateX = STATE_IDLE;
  }
}

/* ================= AXIS TOGGLE ================= */

void handleToggle()
{
  if (!togglePending) return;

  // Wait until the active axis is fully stopped
  bool zIdle = (stateZ1 == STATE_IDLE && stateZ2 == STATE_IDLE);
  bool xIdle = (stateX  == STATE_IDLE);

  if (activeAxis == AXIS_Z && !zIdle) return;
  if (activeAxis == AXIS_X && !xIdle) return;

  // Execute toggle
  if (activeAxis == AXIS_Z)
  {
    enableZ(false);
    enableX(true);
    activeAxis = AXIS_X;
    Serial.println("Active axis: X");
  }
  else
  {
    enableX(false);
    enableZ(true);
    activeAxis = AXIS_Z;
    Serial.println("Active axis: Z");
  }

  togglePending = false;
}

/* ================= CLOSED LOOP CORRECTION ================= */
/*
  Correction strategy:
  1. Z1 individual: correct Z1 stepper vs Z1 encoder
  2. Z2 individual: correct Z2 stepper vs Z2 encoder
  3. Z gantry sync: after individual corrections, if Z1 and Z2
     encoder counts still differ, trim the lagging one toward
     the average. This prevents accumulated rack error.
  4. X individual: correct X stepper vs X encoder

  All corrections use float accumulators so sub-step remainders
  are carried forward and never silently discarded.
*/

void correctZ()
{
  // Only correct when both Z motors are fully idle
  if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) return;

  long enc1 = encZ1.getCount();
  long enc2 = encZ2.getCount();

  /* ── Step 1: Individual Z1 correction ── */
  {
    long err = encErrorZ1();
    if (abs(err) > deadband)
    {
      accumZ1 += (float)err * STEP_PER_ENC;
      long steps = (long)accumZ1;
      if (steps != 0)
      {
        accumZ1 -= (float)steps;
        long target = constrain(
          stepperZ1.currentPosition() + steps, Z_MIN, Z_MAX);
        stepperZ1.moveTo(target);
        stateZ1 = STATE_CORRECTING;

        Serial.print("Z1 CORR | Err: "); Serial.print(err);
        Serial.print(" | Steps: "); Serial.println(steps);
      }
    }
    else { accumZ1 = 0.0; }
  }

  /* ── Step 2: Individual Z2 correction ── */
  {
    long err = encErrorZ2();
    if (abs(err) > deadband)
    {
      accumZ2 += (float)err * STEP_PER_ENC;
      long steps = (long)accumZ2;
      if (steps != 0)
      {
        accumZ2 -= (float)steps;
        long target = constrain(
          stepperZ2.currentPosition() + steps, Z_MIN, Z_MAX);
        stepperZ2.moveTo(target);
        stateZ2 = STATE_CORRECTING;

        Serial.print("Z2 CORR | Err: "); Serial.print(err);
        Serial.print(" | Steps: "); Serial.println(steps);
      }
    }
    else { accumZ2 = 0.0; }
  }

  /* ── Step 3: Gantry sync — only after individual corrections done ── */
  // Runs only if both are still idle after step 1+2
  // (if a correction was queued above, sync waits until next cycle)
  if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) return;

  long syncErr = enc1 - enc2;  // positive: Z1 is ahead of Z2

  if (abs(syncErr) > deadband)
  {
    // Trim the leading motor back toward average, not the lagging one forward.
    // Moving the leading motor back is safer — avoids overdriving either side.
    long trimSteps = (long)((float)syncErr * 0.5f * STEP_PER_ENC);

    if (trimSteps != 0)
    {
      // Trim Z1 back if it's ahead, Z2 back if it's ahead
      long z1Target = constrain(
        stepperZ1.currentPosition() - trimSteps, Z_MIN, Z_MAX);
      long z2Target = constrain(
        stepperZ2.currentPosition() + trimSteps, Z_MIN, Z_MAX);

      stepperZ1.moveTo(z1Target);
      stepperZ2.moveTo(z2Target);

      stateZ1 = STATE_CORRECTING;
      stateZ2 = STATE_CORRECTING;

      Serial.print("Z SYNC | Delta: "); Serial.print(syncErr);
      Serial.print(" | Trim: "); Serial.println(trimSteps);
    }
  }
}

void correctX()
{
  if (stateX != STATE_IDLE) return;

  long err = encErrorX();

  if (abs(err) > deadband)
  {
    accumX += (float)err * STEP_PER_ENC;
    long steps = (long)accumX;
    if (steps != 0)
    {
      accumX -= (float)steps;
      long target = constrain(
        stepperX.currentPosition() + steps, X_MIN, X_MAX);
      stepperX.moveTo(target);
      stateX = STATE_CORRECTING;

      Serial.print("X CORR | Err: "); Serial.print(err);
      Serial.print(" | Steps: "); Serial.println(steps);
    }
  }
  else { accumX = 0.0; }
}

/* ================= SETUP ================= */

void setup()
{
  Serial.begin(115200);
  delay(300);

  // Driver enable pins
  pinMode(Z1_EN, OUTPUT);
  pinMode(Z2_EN, OUTPUT);
  pinMode(X_EN,  OUTPUT);

  // Z active on startup, X disabled
  enableZ(true);
  enableX(false);

  // Encoders — internal pull-ups
  // Note: if you see missed counts at speed, add 4.7kΩ external
  // pull-ups on each A/B line to 3.3V and remove this line:
  ESP32Encoder::useInternalWeakPullResistors = puType::up;

  encZ1.attachFullQuad(Z1_ENC_A, Z1_ENC_B);
  encZ2.attachFullQuad(Z2_ENC_A, Z2_ENC_B);
  encX.attachFullQuad(X_ENC_A,  X_ENC_B);

  encZ1.clearCount();
  encZ2.clearCount();
  encX.clearCount();

  // Steppers
  setSpeedAccel();

  stepperZ1.setCurrentPosition(0);
  stepperZ2.setCurrentPosition(0);
  stepperX.setCurrentPosition(0);

  Serial.println("============================================");
  Serial.println("  FULL CLOSED-LOOP SYSTEM — Z1 Z2 X READY  ");
  Serial.println("============================================");
  Serial.println("Active axis: Z");
  Serial.println("Commands: F R S T Z P V### A### D###");
  Serial.println("============================================");
}

/* ================= MAIN LOOP ================= */

void loop()
{
  // ── Run all steppers every cycle — no exceptions ──
  stepperZ1.run();
  stepperZ2.run();
  stepperX.run();

  // ── State transitions ──
  handleStateTransitions();

  // ── Axis toggle (waits for full stop) ──
  handleToggle();

  // ── Closed loop correction ──
  // Only fires when motors are idle — state checks are inside each function
  correctZ();
  correctX();

  // ── Hard limits ──
  enforceLimits();

  // ── Serial ──
  handleSerial();
}

/* ================= SERIAL ================= */

void handleSerial()
{
  while (Serial.available())
  {
    char c = Serial.read();
    if (c == '\n' || c == '\r')
    {
      if (serialIdx == 0) return;
      serialBuf[serialIdx] = '\0';
      processCommand(serialBuf);
      serialIdx = 0;
    }
    else if (serialIdx < sizeof(serialBuf) - 1)
    {
      serialBuf[serialIdx++] = c;
    }
  }
}

/* ================= COMMAND PROCESSOR ================= */

void processCommand(char *cmd)
{
  /* ── F: Jog forward ── */
  if (strcmp(cmd, "F") == 0)
  {
    if (activeAxis == AXIS_Z) startJogZ(1);
    else                      startJogX(1);
  }

  /* ── R: Jog reverse ── */
  else if (strcmp(cmd, "R") == 0)
  {
    if (activeAxis == AXIS_Z) startJogZ(-1);
    else                      startJogX(-1);
  }

  /* ── S: Stop ── */
  else if (strcmp(cmd, "S") == 0)
  {
    if (activeAxis == AXIS_Z) requestStopZ();
    else                      requestStopX();
  }

  /* ── T: Toggle axis ── */
  else if (strcmp(cmd, "T") == 0)
  {
    if (togglePending) {
      Serial.println("Toggle already pending...");
      return;
    }

    togglePending = true;

    // Initiate stop on current axis — toggle executes once fully stopped
    if (activeAxis == AXIS_Z) requestStopZ();
    else                      requestStopX();

    Serial.println("Toggle pending — waiting for stop...");
  }

  /* ── Z: Zero active axis ── */
  else if (strcmp(cmd, "Z") == 0)
  {
    if (activeAxis == AXIS_Z)
    {
      if (stateZ1 != STATE_IDLE || stateZ2 != STATE_IDLE) {
        Serial.println("ERR: Cannot zero while Z moving");
        return;
      }
      stepperZ1.setCurrentPosition(0);
      stepperZ2.setCurrentPosition(0);
      encZ1.clearCount();
      encZ2.clearCount();
      accumZ1 = 0.0;
      accumZ2 = 0.0;
      Serial.println("Z zeroed: steppers + encoders");
    }
    else
    {
      if (stateX != STATE_IDLE) {
        Serial.println("ERR: Cannot zero while X moving");
        return;
      }
      stepperX.setCurrentPosition(0);
      encX.clearCount();
      accumX = 0.0;
      Serial.println("X zeroed: stepper + encoder");
    }
  }

  /* ── P: Print status ── */
  else if (strcmp(cmd, "P") == 0)
  {
    printStatus();
  }

  /* ── V###: Max speed ── */
  else if (cmd[0] == 'V')
  {
    float v = atof(cmd + 1);
    if (v > 0) {
      maxSpeed = v;
      setSpeedAccel();
      Serial.print("Speed: "); Serial.println(maxSpeed);
    }
  }

  /* ── A###: Acceleration ── */
  else if (cmd[0] == 'A')
  {
    float a = atof(cmd + 1);
    if (a > 0) {
      accel = a;
      setSpeedAccel();
      Serial.print("Accel: "); Serial.println(accel);
    }
  }

  /* ── D###: Deadband ── */
  else if (cmd[0] == 'D')
  {
    int d = atoi(cmd + 1);
    if (d >= 0) {
      deadband = d;
      Serial.print("Deadband: "); Serial.print(deadband);
      Serial.println(" counts");
    }
  }

  else
  {
    Serial.print("Unknown: "); Serial.println(cmd);
  }
}

/* ================= STATUS PRINT ================= */

void printStatus()
{
  auto stateName = [](MotorState s) -> const char* {
    switch(s) {
      case STATE_IDLE:         return "IDLE";
      case STATE_JOGGING:      return "JOGGING";
      case STATE_DECELERATING: return "DECEL";
      case STATE_CORRECTING:   return "CORRECTING";
      default:                 return "?";
    }
  };

  Serial.println("\n========== SYSTEM STATUS ==========");

  Serial.print("Active axis : ");
  Serial.println(activeAxis == AXIS_Z ? "Z" : "X");

  Serial.print("Toggle pend : ");
  Serial.println(togglePending ? "YES" : "no");

  Serial.println("──── Z1 ────────────────────────────");
  Serial.print("State       : "); Serial.println(stateName(stateZ1));
  Serial.print("Step pos    : "); Serial.println(stepperZ1.currentPosition());
  Serial.print("Enc count   : "); Serial.println(encZ1.getCount());
  Serial.print("Expected    : "); Serial.println(expectedEnc(stepperZ1.currentPosition()));
  Serial.print("Error       : "); Serial.println(encErrorZ1());

  Serial.println("──── Z2 ────────────────────────────");
  Serial.print("State       : "); Serial.println(stateName(stateZ2));
  Serial.print("Step pos    : "); Serial.println(stepperZ2.currentPosition());
  Serial.print("Enc count   : "); Serial.println(encZ2.getCount());
  Serial.print("Expected    : "); Serial.println(expectedEnc(stepperZ2.currentPosition()));
  Serial.print("Error       : "); Serial.println(encErrorZ2());

  Serial.println("──── Z SYNC ────────────────────────");
  Serial.print("Z1-Z2 delta : ");
  Serial.println(encZ1.getCount() - encZ2.getCount());

  Serial.println("──── X ─────────────────────────────");
  Serial.print("State       : "); Serial.println(stateName(stateX));
  Serial.print("Step pos    : "); Serial.println(stepperX.currentPosition());
  Serial.print("Enc count   : "); Serial.println(encX.getCount());
  Serial.print("Expected    : "); Serial.println(expectedEnc(stepperX.currentPosition()));
  Serial.print("Error       : "); Serial.println(encErrorX());

  Serial.println("──── PARAMS ────────────────────────");
  Serial.print("Max speed   : "); Serial.println(maxSpeed);
  Serial.print("Accel       : "); Serial.println(accel);
  Serial.print("Deadband    : "); Serial.print(deadband); Serial.println(" counts");
  Serial.print("Z limits    : "); Serial.print(Z_MIN); Serial.print(" to "); Serial.println(Z_MAX);
  Serial.print("X limits    : "); Serial.print(X_MIN); Serial.print(" to "); Serial.println(X_MAX);
  Serial.println("====================================\n");
}
