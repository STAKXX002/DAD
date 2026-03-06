#include <AccelStepper.h>
#include <Encoder.h>

/* ---------------- STEPPER ---------------- */

#define STEP_PIN 5
#define DIR_PIN 6
#define EN_PIN 7

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

/* ---------------- ENCODER ---------------- */

#define ENC_A 2
#define ENC_B 3

Encoder encoder(ENC_A, ENC_B);

/* ---------------- MOTOR CONFIG ---------------- */

#define MOTOR_STEPS 200
#define MICROSTEP 8
#define STEPS_PER_REV (MOTOR_STEPS * MICROSTEP)

/* ---------------- ENCODER CONFIG ---------------- */

#define ENCODER_PPR 1000
#define ENC_COUNTS_REV (ENCODER_PPR * 4)

/* ---------------- CONVERSION ---------------- */

const float ENC_TO_STEP = (float)STEPS_PER_REV / ENC_COUNTS_REV;

/* ---------------- VARIABLES ---------------- */

long lastEncoder = 0;
long targetSteps = 0;

/* ---------------- SETUP ---------------- */

void setup()
{
  Serial.begin(115200);

  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  stepper.setMaxSpeed(3000);
  stepper.setAcceleration(2000);

  encoder.write(0);

  Serial.println("Encoder → Stepper follow ready");
}

/* ---------------- LOOP ---------------- */

void loop()
{
  followEncoder();

  stepper.run();

  printStatus();
}

/* ---------------- FOLLOW FUNCTION ---------------- */

void followEncoder()
{
  long enc = encoder.read();

  if(enc != lastEncoder)
  {
    long diff = enc - lastEncoder;

    targetSteps += diff * ENC_TO_STEP;

    stepper.moveTo(targetSteps);

    lastEncoder = enc;
  }
}

/* ---------------- DEBUG ---------------- */

void printStatus()
{
  static unsigned long last = 0;

  if(millis() - last > 200)
  {
    Serial.print("Enc: ");
    Serial.print(encoder.read());

    Serial.print(" | TargetSteps: ");
    Serial.print(targetSteps);

    Serial.print(" | MotorPos: ");
    Serial.println(stepper.currentPosition());

    last = millis();
  }
}