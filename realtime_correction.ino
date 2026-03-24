/*
===========================================================
        X AXIS CLOSED-LOOP — ESP32
        Single axis, encoder feedback, TB6560 driver
===========================================================

HARDWARE
  MCU           : ESP32 DevKit 38-pin
  Driver        : TB6560
  Motor         : NEMA23 200 step/rev bipolar
  Encoder       : 1000 PPR quadrature
  Microstepping : TB6560 DIP → 1/8

MECHANICAL
  Steps/rev     : 200 × 8  = 1600
  Lead screw    : 2 mm pitch
  Steps/mm      : 800
  Encoder CPR   : 1000 × 4 = 4000
  ENC_PER_STEP  : 2.5
  STEP_PER_ENC  : 0.4

PIN MAP
  X encoder A   : GPIO 36  (input-only)
  X encoder B   : GPIO 39  (input-only)
  X STEP        : GPIO 26
  X DIR         : GPIO 27
  X EN          : GPIO 14

COMMANDS  (115200 baud, newline-terminated)
  F           → Jog forward
  R           → Jog reverse
  S           → Stop (decelerated)
  Z           → Zero position
  P           → Print status
  M###.##     → Relative move in mm   e.g. M10.5  M-3
  G###.##     → Absolute goto in mm   e.g. G25.0
  V###        → Set max speed mm/s    e.g. V5.0
  A###        → Set acceleration mm/s² e.g. A2.0
  D###        → Set deadband counts   e.g. D3
===========================================================
*/

#include <AccelStepper.h>
#include <ESP32Encoder.h>

/* ─────────────────────────────────────────────────────────
   ENABLE POLARITY
   ───────────────────────────────────────────────────────── */
#define TB6560_EN_ON   LOW
#define TB6560_EN_OFF  HIGH

/* ─────────────────────────────────────────────────────────
   MECHANICAL
   ───────────────────────────────────────────────────────── */
#define MOTOR_STEPS_PER_REV   200
#define MICROSTEPPING         8
#define STEPS_PER_REV         (MOTOR_STEPS_PER_REV * MICROSTEPPING)  // 1600
#define LEAD_SCREW_PITCH_MM   2.0f
#define STEPS_PER_MM          ((float)STEPS_PER_REV / LEAD_SCREW_PITCH_MM)  // 800.0
#define ENCODER_PPR           1000
#define ENCODER_CPR           (ENCODER_PPR * 4)                              // 4000
#define ENC_PER_STEP          ((float)ENCODER_CPR  / (float)STEPS_PER_REV)  // 2.5
#define STEP_PER_ENC          ((float)STEPS_PER_REV / (float)ENCODER_CPR)   // 0.4
#define SPEED_EPSILON         1.0f

/* ─────────────────────────────────────────────────────────
   PINS
   ───────────────────────────────────────────────────────── */
#define X_ENC_A   36
#define X_ENC_B   39
#define X_STEP    26
#define X_DIR     27
#define X_EN      14

/* ─────────────────────────────────────────────────────────
   SOFT LIMITS
   ───────────────────────────────────────────────────────── */
#define X_MIN_MM  -50.0f
#define X_MAX_MM   50.0f
static const long X_MIN = (long)(X_MIN_MM * STEPS_PER_MM);
static const long X_MAX = (long)(X_MAX_MM * STEPS_PER_MM);

/* ─────────────────────────────────────────────────────────
   OBJECTS
   ───────────────────────────────────────────────────────── */
AccelStepper stepperX(AccelStepper::DRIVER, X_STEP, X_DIR);
ESP32Encoder encX;

/* ─────────────────────────────────────────────────────────
   TUNABLE PARAMS
   ───────────────────────────────────────────────────────── */
float maxSpeedSteps = 4000.0f;  // 5 mm/s
float accelSteps    = 1600.0f;  // 2 mm/s²
int   deadband      = 3;        // encoder counts

/* ─────────────────────────────────────────────────────────
   STATE MACHINE
   ───────────────────────────────────────────────────────── */
enum MotorState {
  STATE_IDLE,
  STATE_JOGGING,
  STATE_MOVING,
  STATE_DECELERATING,
  STATE_CORRECTING
};
MotorState stateX = STATE_IDLE;

float accumX = 0.0f;

/* ─────────────────────────────────────────────────────────
   SERIAL BUFFER
   ───────────────────────────────────────────────────────── */
char serialBuf[32];
byte serialIdx = 0;

/* ─────────────────────────────────────────────────────────
   FORWARD DECLARATIONS
   ───────────────────────────────────────────────────────── */
void applySpeedAccel();
void enableX(bool on);
long expectedEnc(long stepPos);
long encErrorX();
void startJogX(int dir);
void startMoveX(float mm);
void startGotoX(float mm);
void requestStopX();
void enforceLimits();
void handleStateTransitions();
void correctX();
void handleSerial();
void processCommand(char *cmd);
void printStatus();

/* ─────────────────────────────────────────────────────────
   HELPERS
   ───────────────────────────────────────────────────────── */
inline void  enableX(bool on)        { digitalWrite(X_EN, on ? TB6560_EN_ON : TB6560_EN_OFF); }
inline float mmToSteps(float mm)     { return mm * STEPS_PER_MM; }
inline float stepsToMm(long steps)   { return (float)steps / STEPS_PER_MM; }

void applySpeedAccel()
{
  stepperX.setMaxSpeed(maxSpeedSteps);
  stepperX.setAcceleration(accelSteps);
}

inline long expectedEnc(long stepPos) { return (long)((float)stepPos * ENC_PER_STEP); }
inline long encErrorX()               { return expectedEnc(stepperX.currentPosition()) - encX.getCount(); }

/* ─────────────────────────────────────────────────────────
   JOG
   ───────────────────────────────────────────────────────── */
void startJogX(int dir)
{
  if (stateX == STATE_DECELERATING) {
    Serial.println("WARN: still decelerating — ignored"); return;
  }
  long pos = stepperX.currentPosition();
  if (dir > 0 && pos >= X_MAX) { Serial.println("ERR: already at forward limit"); return; }
  if (dir < 0 && pos <= X_MIN) { Serial.println("ERR: already at reverse limit"); return; }

  enableX(true);
  stepperX.moveTo(dir > 0 ? X_MAX : X_MIN);
  stateX = STATE_JOGGING;
  Serial.println(dir > 0 ? "JOG FORWARD >>>" : "JOG <<< REVERSE");
}

/* ─────────────────────────────────────────────────────────
   RELATIVE MOVE
   ───────────────────────────────────────────────────────── */
void startMoveX(float mm)
{
  if (stateX != STATE_IDLE) { Serial.println("ERR: not idle — stop first"); return; }
  long delta  = (long)roundf(mmToSteps(mm));
  if (delta == 0) { Serial.println("WARN: rounds to 0 steps"); return; }

  long target = constrain(stepperX.currentPosition() + delta, X_MIN, X_MAX);
  if (target == stepperX.currentPosition()) { Serial.println("ERR: at or beyond limit"); return; }

  enableX(true);
  stepperX.moveTo(target);
  stateX = STATE_MOVING;
  Serial.print("MOVE "); Serial.print(mm, 3);
  Serial.print(" mm → target "); Serial.print(stepsToMm(target), 3); Serial.println(" mm");
}

/* ─────────────────────────────────────────────────────────
   ABSOLUTE GOTO
   ───────────────────────────────────────────────────────── */
void startGotoX(float mm)
{
  if (stateX != STATE_IDLE) { Serial.println("ERR: not idle — stop first"); return; }
  long target = constrain((long)roundf(mmToSteps(mm)), X_MIN, X_MAX);

  enableX(true);
  stepperX.moveTo(target);
  stateX = STATE_MOVING;
  Serial.print("GOTO "); Serial.print(stepsToMm(target), 3); Serial.println(" mm");
}

/* ─────────────────────────────────────────────────────────
   STOP
   ───────────────────────────────────────────────────────── */
void requestStopX()
{
  if (stateX == STATE_IDLE) return;
  stepperX.stop();
  stateX = STATE_DECELERATING;
  Serial.println("Decelerating...");
}

/* ─────────────────────────────────────────────────────────
   SOFT LIMIT ENFORCEMENT
   ───────────────────────────────────────────────────────── */
void enforceLimits()
{
  long pos = stepperX.currentPosition();
  if (pos >= X_MAX && stepperX.speed() >  SPEED_EPSILON) { requestStopX(); Serial.println("LIMIT: forward"); }
  if (pos <= X_MIN && stepperX.speed() < -SPEED_EPSILON) { requestStopX(); Serial.println("LIMIT: reverse"); }
}

/* ─────────────────────────────────────────────────────────
   STATE TRANSITIONS
   ───────────────────────────────────────────────────────── */
void handleStateTransitions()
{
  if ((stateX == STATE_DECELERATING ||
       stateX == STATE_JOGGING      ||
       stateX == STATE_MOVING)      &&
      stepperX.distanceToGo() == 0  &&
      fabsf(stepperX.speed()) < SPEED_EPSILON)
  {
    stateX = STATE_IDLE;
    Serial.println("IDLE");
  }

  if (stateX == STATE_CORRECTING && stepperX.distanceToGo() == 0)
  {
    stateX  = STATE_IDLE;
    accumX  = 0.0f;   // cleared only on correction COMPLETE
    Serial.println("CORR DONE → IDLE");
  }
}

/* ─────────────────────────────────────────────────────────
   CLOSED-LOOP CORRECTION
   - Sign negated: positive error (expected > actual) means
     motor is ahead → correct backward (negative steps)
   - accumX never zeroed on deadband poll, only on CORR DONE
   ───────────────────────────────────────────────────────── */
void correctX()
{
  if (stateX != STATE_IDLE) return;

  long err = encErrorX();
  if (abs(err) > deadband) {
    accumX += -(float)err * STEP_PER_ENC;  // negated
    long steps = (long)accumX;
    if (steps != 0) {
      long target = constrain(stepperX.currentPosition() + steps, X_MIN, X_MAX);
      stepperX.moveTo(target);
      stateX = STATE_CORRECTING;
      Serial.print("CORR | err="); Serial.print(err);
      Serial.print("  steps="); Serial.println(steps);
    }
    // remainder stays in accumX until next cycle
  }
}

/* ─────────────────────────────────────────────────────────
   SETUP
   ───────────────────────────────────────────────────────── */
void setup()
{
  Serial.begin(115200);
  delay(300);

  pinMode(X_EN, OUTPUT);
  enableX(true);

  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  encX.attachFullQuad(X_ENC_A, X_ENC_B);
  encX.clearCount();

  applySpeedAccel();
  stepperX.setCurrentPosition(0);

  Serial.println("========================================");
  Serial.println("  X AXIS CLOSED-LOOP READY");
  Serial.println("========================================");
  Serial.print  ("  Steps/mm  : "); Serial.println(STEPS_PER_MM);
  Serial.print  ("  Speed     : "); Serial.print(maxSpeedSteps / STEPS_PER_MM, 2); Serial.println(" mm/s");
  Serial.print  ("  Accel     : "); Serial.print(accelSteps    / STEPS_PER_MM, 2); Serial.println(" mm/s²");
  Serial.print  ("  Deadband  : "); Serial.print(deadband); Serial.println(" counts");
  Serial.println("  F R S Z P  M<mm>  G<mm>  V<mm/s>  A<mm/s²>  D<counts>");
  Serial.println("========================================");
}

/* ─────────────────────────────────────────────────────────
   LOOP
   ───────────────────────────────────────────────────────── */
void loop()
{
  stepperX.run();
  handleStateTransitions();
  correctX();
  enforceLimits();
  handleSerial();
}

/* ─────────────────────────────────────────────────────────
   SERIAL INPUT
   ───────────────────────────────────────────────────────── */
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

/* ─────────────────────────────────────────────────────────
   COMMAND PROCESSOR
   ───────────────────────────────────────────────────────── */
void processCommand(char *cmd)
{
  if      (strcmp(cmd, "F") == 0) { startJogX(1);  }
  else if (strcmp(cmd, "R") == 0) { startJogX(-1); }
  else if (strcmp(cmd, "S") == 0) { requestStopX(); }
  else if (strcmp(cmd, "P") == 0) { printStatus(); }

  else if (strcmp(cmd, "Z") == 0) {
    if (stateX != STATE_IDLE) { Serial.println("ERR: moving — stop first"); return; }
    stepperX.setCurrentPosition(0);
    encX.clearCount();
    accumX = 0.0f;
    Serial.println("Zeroed");
  }
  else if (cmd[0] == 'M') {
    float mm = atof(cmd + 1);
    if (mm == 0.0f) { Serial.println("ERR: M needs a distance e.g. M10.5"); return; }
    startMoveX(mm);
  }
  else if (cmd[0] == 'G') { startGotoX(atof(cmd + 1)); }
  else if (cmd[0] == 'V') {
    float v = atof(cmd + 1);
    if (v > 0) { maxSpeedSteps = v * STEPS_PER_MM; applySpeedAccel(); Serial.print("Speed: "); Serial.print(v,2); Serial.println(" mm/s"); }
    else          Serial.println("ERR: V must be > 0");
  }
  else if (cmd[0] == 'A') {
    float a = atof(cmd + 1);
    if (a > 0) { accelSteps = a * STEPS_PER_MM; applySpeedAccel(); Serial.print("Accel: "); Serial.print(a,2); Serial.println(" mm/s²"); }
    else          Serial.println("ERR: A must be > 0");
  }
  else if (cmd[0] == 'D') {
    int d = atoi(cmd + 1);
    if (d >= 0) { deadband = d; Serial.print("Deadband: "); Serial.print(d); Serial.println(" counts"); }
    else          Serial.println("ERR: D must be >= 0");
  }
  else {
    Serial.print("Unknown: "); Serial.println(cmd);
    Serial.println("F R S Z P  M<mm> G<mm> V<mm/s> A<mm/s²> D<counts>");
  }
}

/* ─────────────────────────────────────────────────────────
   STATUS
   ───────────────────────────────────────────────────────── */
void printStatus()
{
  const char* s;
  switch (stateX) {
    case STATE_IDLE:         s = "IDLE";         break;
    case STATE_JOGGING:      s = "JOGGING";      break;
    case STATE_MOVING:       s = "MOVING";       break;
    case STATE_DECELERATING: s = "DECELERATING"; break;
    case STATE_CORRECTING:   s = "CORRECTING";   break;
    default:                 s = "UNKNOWN";
  }

  Serial.println("\n======== X STATUS ========");
  Serial.print  ("  State       : "); Serial.println(s);
  Serial.print  ("  Step pos    : "); Serial.println(stepperX.currentPosition());
  Serial.print  ("  Position mm : "); Serial.println(stepsToMm(stepperX.currentPosition()), 4);
  Serial.print  ("  Enc count   : "); Serial.println(encX.getCount());
  Serial.print  ("  Expected enc: "); Serial.println(expectedEnc(stepperX.currentPosition()));
  Serial.print  ("  Error       : "); Serial.println(encErrorX());
  Serial.print  ("  Accumulator : "); Serial.println(accumX, 4);
  Serial.print  ("  Speed mm/s  : "); Serial.println(maxSpeedSteps / STEPS_PER_MM, 2);
  Serial.print  ("  Accel mm/s² : "); Serial.println(accelSteps    / STEPS_PER_MM, 2);
  Serial.print  ("  Deadband    : "); Serial.print(deadband); Serial.println(" counts");
  Serial.print  ("  Limits      : "); Serial.print(X_MIN_MM); Serial.print(" to "); Serial.print(X_MAX_MM); Serial.println(" mm");
  Serial.println("==========================\n");
}
