/*
===========================================================
                DEV MODE – SAFE TOGGLE CONTROL
===========================================================

COMMANDS (Send via Serial Monitor, newline required)

T       → Toggle active axis (Z ↔ X)
F       → Jog forward on active axis
R       → Jog reverse on active axis
S       → Smooth stop active axis
Z       → Zero active axis position
P       → Print active axis + positions

V###    → Set max speed (example: V1200)
A###    → Set acceleration (example: A300)

-----------------------------------------------------------
BEHAVIOR

• Only ONE axis can move at a time.
• Toggle waits for full deceleration before switching.
• Hard limits enforced (0 to Z_MAX / X_MAX).
• Position count is never lost during toggle.
• Drivers disable after smooth stop.

-----------------------------------------------------------
ACTIVE AXIS

On startup → Z axis is active.

Use:
T  → switch to X
T  → switch back to Z

===========================================================
*/


#include <AccelStepper.h>

/* ================= PIN DEFINITIONS ================= */

#define Z_STEP_PIN 9
#define Z_DIR_PIN  8
#define Z_EN_PIN   10

#define X_STEP_PIN 5
#define X_DIR_PIN  6
#define X_EN_PIN   7

/* ================= GLOBAL LIMITS ================= */

long Z_MAX = 10000;
long X_MAX = 10000;

/* ================= STEPPERS ================= */

AccelStepper stepperZ(AccelStepper::DRIVER, Z_STEP_PIN, Z_DIR_PIN);
AccelStepper stepperX(AccelStepper::DRIVER, X_STEP_PIN, X_DIR_PIN);

/* ================= AXIS STATE ================= */

enum Axis { AXIS_Z, AXIS_X };
Axis activeAxis = AXIS_Z;

bool manualZ = false;
bool manualX = false;

bool stoppingZ = false;
bool stoppingX = false;

bool toggleRequested = false;

float manualSpeed = 600;

/* ================= ENABLE CONTROL ================= */

void enableZ(bool enable)
{
  digitalWrite(Z_EN_PIN, enable ? LOW : HIGH);
}

void enableX(bool enable)
{
  digitalWrite(X_EN_PIN, enable ? LOW : HIGH);
}

/* ================= STOP FUNCTIONS ================= */

void stopZ()
{
  if (!manualZ) return;
  stepperZ.stop();
  stoppingZ = true;
}

void stopX()
{
  if (!manualX) return;
  stepperX.stop();
  stoppingX = true;
}

/* ================= HANDLE STOPS + SAFE TOGGLE ================= */

void handleStops()
{
  if (stoppingZ && stepperZ.distanceToGo() == 0)
  {
    stepperZ.moveTo(stepperZ.currentPosition());
    stoppingZ = false;
    manualZ = false;
    enableZ(false);
    Serial.println("Z Stopped");
  }

  if (stoppingX && stepperX.distanceToGo() == 0)
  {
    stepperX.moveTo(stepperX.currentPosition());
    stoppingX = false;
    manualX = false;
    enableX(false);
    Serial.println("X Stopped");
  }

  /* ===== SAFE AXIS TOGGLE ===== */
  if (toggleRequested)
  {
    bool zIdle = !manualZ && !stoppingZ;
    bool xIdle = !manualX && !stoppingX;

    if (zIdle && xIdle)
    {
      if (activeAxis == AXIS_Z)
      {
        activeAxis = AXIS_X;
        Serial.println("Active Axis: X");
      }
      else
      {
        activeAxis = AXIS_Z;
        Serial.println("Active Axis: Z");
      }

      toggleRequested = false;
    }
  }
}

/* ================= JOG FUNCTIONS ================= */

void jogZ(float speed)
{
  stopX();  // ensure other axis decelerates
  enableX(false);
  manualX = false;

  enableZ(true);
  manualZ = true;
  stoppingZ = false;

  stepperZ.moveTo(stepperZ.currentPosition());
  stepperZ.setSpeed(speed);
}

void jogX(float speed)
{
  stopZ();
  enableZ(false);
  manualZ = false;

  enableX(true);
  manualX = true;
  stoppingX = false;

  stepperX.moveTo(stepperX.currentPosition());
  stepperX.setSpeed(speed);
}

/* ================= HARD LIMITS ================= */

void enforceLimits()
{
  long zPos = stepperZ.currentPosition();
  long xPos = stepperX.currentPosition();

  if (zPos <= 0 && stepperZ.speed() < 0)
    stepperZ.setSpeed(0);

  if (zPos >= Z_MAX && stepperZ.speed() > 0)
    stepperZ.setSpeed(0);

  if (xPos <= 0 && stepperX.speed() < 0)
    stepperX.setSpeed(0);

  if (xPos >= X_MAX && stepperX.speed() > 0)
    stepperX.setSpeed(0);
}

/* ================= SETUP ================= */

void setup()
{
  Serial.begin(9600);

  pinMode(Z_EN_PIN, OUTPUT);
  pinMode(X_EN_PIN, OUTPUT);

  enableZ(false);
  enableX(false);

  stepperZ.setMaxSpeed(1200);
  stepperZ.setAcceleration(300);
  stepperZ.setCurrentPosition(0);

  stepperX.setMaxSpeed(1200);
  stepperX.setAcceleration(300);
  stepperX.setCurrentPosition(0);

  Serial.println("=== DEV MODE (Safe Toggle) READY ===");
  Serial.println("Active Axis: Z");
}

/* ================= LOOP ================= */

void loop()
{
  if (manualZ)
    stepperZ.runSpeed();
  else
    stepperZ.run();

  if (manualX)
    stepperX.runSpeed();
  else
    stepperX.run();

  enforceLimits();
  handleStops();
  handleSerial();
}

/* ================= SERIAL ================= */

void handleSerial()
{
  static String input = "";

  while (Serial.available())
  {
    char c = Serial.read();

    if (c == '\n' || c == '\r')
    {
      if (input.length() == 0) return;

      /* ===== SAFE TOGGLE ===== */
      if (input == "T")
      {
        toggleRequested = true;

        if (activeAxis == AXIS_Z)
          stopZ();
        else
          stopX();

        Serial.println("Toggle Requested...");
      }

      /* ===== FORWARD ===== */
      else if (input == "F")
      {
        if (activeAxis == AXIS_Z)
          jogZ(manualSpeed);
        else
          jogX(manualSpeed);
      }

      /* ===== REVERSE ===== */
      else if (input == "R")
      {
        if (activeAxis == AXIS_Z)
          jogZ(-manualSpeed);
        else
          jogX(-manualSpeed);
      }

      /* ===== STOP ===== */
      else if (input == "S")
      {
        if (activeAxis == AXIS_Z)
          stopZ();
        else
          stopX();
      }

      /* ===== ZERO ===== */
      else if (input == "Z")
      {
        if (activeAxis == AXIS_Z)
        {
          stepperZ.setCurrentPosition(0);
          Serial.println("Z Zeroed");
        }
        else
        {
          stepperX.setCurrentPosition(0);
          Serial.println("X Zeroed");
        }
      }

      /* ===== SPEED ===== */
      else if (input.startsWith("V"))
      {
        float newSpeed = input.substring(1).toFloat();
        if (newSpeed > 0)
        {
          stepperZ.setMaxSpeed(newSpeed);
          stepperX.setMaxSpeed(newSpeed);
          Serial.println("Speed Updated");
        }
      }

      /* ===== ACCELERATION ===== */
      else if (input.startsWith("A"))
      {
        float newAccel = input.substring(1).toFloat();
        if (newAccel > 0)
        {
          stepperZ.setAcceleration(newAccel);
          stepperX.setAcceleration(newAccel);
          Serial.println("Acceleration Updated");
        }
      }

      /* ===== PRINT POSITION ===== */
      else if (input == "P")
      {
        Serial.print("Active: ");
        Serial.print(activeAxis == AXIS_Z ? "Z" : "X");
        Serial.print(" | Z: ");
        Serial.print(stepperZ.currentPosition());
        Serial.print(" | X: ");
        Serial.println(stepperX.currentPosition());
      }

      input = "";
    }
    else
    {
      input += c;
    }
  }
}
