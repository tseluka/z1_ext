#include <AccelStepper.h>

// Define pins for STEP / DIR stepper driver
const int STEP_PIN = 3;
const int DIR_PIN  = 2;
const int ENA_PIN  = 4; // Optional: set to -1 if not connected

// DRIVER mode = 1 (step + direction pins)
AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

// Speed in steps per second (positive = clockwise, negative = counter-clockwise)
float targetSpeed = 800.0;

void setup() {
  if (ENA_PIN != -1) {
    pinMode(ENA_PIN, OUTPUT);
    // Most step/dir drivers enable the motor on LOW; flip if your driver is active-HIGH
    digitalWrite(ENA_PIN, LOW);
  }

  stepper.setMaxSpeed(3000.0); // Maximum allowed speed (steps/sec)
  stepper.setSpeed(targetSpeed);
}

void loop() {
  // Continuously steps at the constant speed set above
  stepper.runSpeed();
}
