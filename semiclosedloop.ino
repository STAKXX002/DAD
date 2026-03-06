#include <AccelStepper.h>
#include <ESP32Encoder.h>

/* ================= MECHANICAL CONFIG ================= */

#define MOTOR_STEPS_PER_REV     200
#define MICROSTEPPING           8
#define STEPS_PER_REV           (MOTOR_STEPS_PER_REV * MICROSTEPPING)

#define ENCODER_PPR             1000
#define ENCODER_COUNTS_PER_REV  (ENCODER_PPR * 4)

#define STEP_TO_ENC_SCALE ((float)ENCODER_COUNTS_PER_REV / STEPS_PER_REV)
#define ENC_TO_STEP_SCALE ((float)STEPS_PER_REV / ENCODER_COUNTS_PER_REV)

/* ================= ENCODERS ================= */

ESP32Encoder encZ1;
ESP32Encoder encZ2;
ESP32Encoder encX;

#define Z1_ENC_A 32
#define Z1_ENC_B 33
#define Z2_ENC_A 14
#define Z2_ENC_B 12
#define X_ENC_A  4
#define X_ENC_B  16

/* ================= STEPPER PINS ================= */

#define Z1_STEP_PIN 18
#define Z1_DIR_PIN  19
#define Z1_EN_PIN   21

#define Z2_STEP_PIN 22
#define Z2_DIR_PIN  23
#define Z2_EN_PIN   25

#define X_STEP_PIN  26
#define X_DIR_PIN   27
#define X_EN_PIN    13

/* ================= STEPPERS ================= */

AccelStepper stepperZ1(AccelStepper::DRIVER, Z1_STEP_PIN, Z1_DIR_PIN);
AccelStepper stepperZ2(AccelStepper::DRIVER, Z2_STEP_PIN, Z2_DIR_PIN);
AccelStepper stepperX (AccelStepper::DRIVER, X_STEP_PIN,  X_DIR_PIN);

/* ================= CONTROL ================= */

float moveIncrement = 50;

int correctionDeadband = 4;
float syncGain = 0.2;

float currentMaxSpeed = 2000;
float currentAccel    = 800;

/* ================= LIMITS ================= */

long Z_MIN_LIMIT = -8000;
long Z_MAX_LIMIT =  8000;

long X_MIN_LIMIT = -6000;
long X_MAX_LIMIT =  6000;

/* ================= STATE ================= */

enum Axis { AXIS_Z, AXIS_X };
Axis activeAxis = AXIS_Z;

bool manualMove = false;
bool closedLoopEnabled = true;
bool switchingAxis = false;

int moveDirection = 1;

/* ================= SERIAL BUFFER ================= */

char serialBuffer[32];
byte serialIndex = 0;

/* ================= UTILITIES ================= */

long stepToEncoder(long stepPos)
{
  return (long)(stepPos * STEP_TO_ENC_SCALE);
}

long encoderToStep(long enc)
{
  return (long)(enc * ENC_TO_STEP_SCALE);
}

void updateSpeedAccel()
{
  stepperZ1.setMaxSpeed(currentMaxSpeed);
  stepperZ2.setMaxSpeed(currentMaxSpeed);
  stepperX.setMaxSpeed(currentMaxSpeed);

  stepperZ1.setAcceleration(currentAccel);
  stepperZ2.setAcceleration(currentAccel);
  stepperX.setAcceleration(currentAccel);
}

void stopAll()
{
  stepperZ1.stop();
  stepperZ2.stop();
  stepperX.stop();
}

/* ================= ENABLE ================= */

void enableZ(bool enable)
{
  digitalWrite(Z1_EN_PIN, enable ? LOW : HIGH);
  digitalWrite(Z2_EN_PIN, enable ? LOW : HIGH);
}

void enableX(bool enable)
{
  digitalWrite(X_EN_PIN, enable ? LOW : HIGH);
}

/* ================= SETUP ================= */

void setup()
{
  Serial.begin(115200);

  ESP32Encoder::useInternalWeakPullResistors = puType::up;

  pinMode(Z1_EN_PIN, OUTPUT);
  pinMode(Z2_EN_PIN, OUTPUT);
  pinMode(X_EN_PIN, OUTPUT);

  enableZ(true);
  enableX(false);

  updateSpeedAccel();

  encZ1.attachFullQuad(Z1_ENC_A, Z1_ENC_B);
  encZ2.attachFullQuad(Z2_ENC_A, Z2_ENC_B);
  encX.attachFullQuad(X_ENC_A, X_ENC_B);

  encZ1.clearCount();
  encZ2.clearCount();
  encX.clearCount();

  stepperZ1.setCurrentPosition(0);
  stepperZ2.setCurrentPosition(0);
  stepperX.setCurrentPosition(0);

  Serial.println("=== CLOSED LOOP READY ===");
}

/* ================= LOOP ================= */

void loop()
{
  handleManualMove();
  enforceLimits();
  applyTrimCorrection();

  stepperZ1.run();
  stepperZ2.run();
  stepperX.run();

  handleSerial();
}

/* ================= MANUAL MOVE ================= */

void handleManualMove()
{
  if (!manualMove || switchingAxis) return;

  if (activeAxis == AXIS_Z)
  {
    long pos = stepperZ1.currentPosition();

    if (moveDirection > 0 && pos < Z_MAX_LIMIT)
    {
      stepperZ1.move(moveIncrement);
      stepperZ2.move(moveIncrement);
    }
    else if (moveDirection < 0 && pos > Z_MIN_LIMIT)
    {
      stepperZ1.move(-moveIncrement);
      stepperZ2.move(-moveIncrement);
    }
  }
  else
  {
    long pos = stepperX.currentPosition();

    if (moveDirection > 0 && pos < X_MAX_LIMIT)
      stepperX.move(moveIncrement);
    else if (moveDirection < 0 && pos > X_MIN_LIMIT)
      stepperX.move(-moveIncrement);
  }
}

/* ================= LIMIT ENFORCEMENT ================= */

void enforceLimits()
{
  if (stepperZ1.currentPosition() >= Z_MAX_LIMIT ||
      stepperZ1.currentPosition() <= Z_MIN_LIMIT)
  {
    manualMove = false;
    closedLoopEnabled = false;
    stopAll();
  }

  if (stepperX.currentPosition() >= X_MAX_LIMIT ||
      stepperX.currentPosition() <= X_MIN_LIMIT)
  {
    manualMove = false;
    closedLoopEnabled = false;
    stopAll();
  }
}

/* ================= CLOSED LOOP CORRECTION ================= */

void applyTrimCorrection()
{
  if (!closedLoopEnabled) return;

  if (stepperZ1.distanceToGo() != 0 ||
      stepperZ2.distanceToGo() != 0 ||
      stepperX.distanceToGo()  != 0)
    return;

  long enc1 = encZ1.getCount();
  long enc2 = encZ2.getCount();
  long encx = encX.getCount();

  /* Z1 correction */

  long targetEncZ1 = stepToEncoder(stepperZ1.currentPosition());
  long errEncZ1 = targetEncZ1 - enc1;
  long correctionZ1 = encoderToStep(errEncZ1);

  if (abs(correctionZ1) > correctionDeadband)
    stepperZ1.move(correctionZ1);

  /* Z2 correction */

  long targetEncZ2 = stepToEncoder(stepperZ2.currentPosition());
  long errEncZ2 = targetEncZ2 - enc2;
  long correctionZ2 = encoderToStep(errEncZ2);

  if (abs(correctionZ2) > correctionDeadband)
    stepperZ2.move(correctionZ2);

  /* Z gantry sync */

  long avgEnc = (enc1 + enc2) / 2;

  long errZ1 = avgEnc - enc1;
  long errZ2 = avgEnc - enc2;

  stepperZ1.move(encoderToStep(errZ1) * syncGain);
  stepperZ2.move(encoderToStep(errZ2) * syncGain);

  /* X correction */

  long targetEncX = stepToEncoder(stepperX.currentPosition());
  long errEncX = targetEncX - encx;
  long correctionX = encoderToStep(errEncX);

  if (abs(correctionX) > correctionDeadband)
    stepperX.move(correctionX);
}

/* ================= SERIAL ================= */

void handleSerial()
{
  while (Serial.available())
  {
    char c = Serial.read();

    if (c == '\n')
    {
      serialBuffer[serialIndex] = '\0';
      processCommand(serialBuffer);
      serialIndex = 0;
    }
    else if (serialIndex < sizeof(serialBuffer) - 1)
    {
      serialBuffer[serialIndex++] = c;
    }
  }
}

void processCommand(char *cmd)
{
  if (strcmp(cmd, "F") == 0)
  {
    closedLoopEnabled = true;
    manualMove = true;
    moveDirection = 1;
  }

  else if (strcmp(cmd, "R") == 0)
  {
    closedLoopEnabled = true;
    manualMove = true;
    moveDirection = -1;
  }

  else if (strcmp(cmd, "S") == 0)
  {
    manualMove = false;
    closedLoopEnabled = false;
    stopAll();
  }

  else if (strcmp(cmd, "T") == 0)
  {
    manualMove = false;
    closedLoopEnabled = false;
    switchingAxis = true;

    stopAll();

    while (stepperZ1.isRunning() ||
           stepperZ2.isRunning() ||
           stepperX.isRunning())
    {
      stepperZ1.run();
      stepperZ2.run();
      stepperX.run();
    }

    activeAxis = (activeAxis == AXIS_Z) ? AXIS_X : AXIS_Z;

    enableZ(activeAxis == AXIS_Z);
    enableX(activeAxis == AXIS_X);

    switchingAxis = false;
  }

  else if (cmd[0] == 'V')
  {
    currentMaxSpeed = atof(cmd + 1);
    updateSpeedAccel();
  }

  else if (cmd[0] == 'A')
  {
    currentAccel = atof(cmd + 1);
    updateSpeedAccel();
  }

  else if (strcmp(cmd, "P") == 0)
  {
    printStatus();
  }
}

/* ================= STATUS ================= */

void printStatus()
{
  Serial.println("\n===== STATUS =====");

  Serial.print("Axis: ");
  Serial.println(activeAxis == AXIS_Z ? "Z" : "X");

  Serial.print("Speed: ");
  Serial.println(currentMaxSpeed);

  Serial.print("Accel: ");
  Serial.println(currentAccel);

  Serial.print("Z1 Enc: ");
  Serial.print(encZ1.getCount());

  Serial.print(" | Z2 Enc: ");
  Serial.println(encZ2.getCount());

  Serial.print("X Enc: ");
  Serial.println(encX.getCount());

  Serial.println("==================\n");
}