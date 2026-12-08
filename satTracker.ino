// satTracker.ino
#include "main.h"
#include "stepperControl.h"
#include "satelliteSweep.h"
#include "sampleSweep.h"

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  pinMode(antennaMotor.dirPin, OUTPUT);
  pinMode(antennaMotor.pulPin, OUTPUT);
  pinMode(tableMotor.dirPin, OUTPUT);
  pinMode(tableMotor.pulPin, OUTPUT);
}

void loop() {
  //runSatelliteSweep();
  /*
  motorPos(tableMotor, ROTATION_ANGLE(1));
  delay(500);
  motorPos(tableMotor, ROTATION_ANGLE(0));
  delay(500);
  */
  /*
  motorPos(antennaMotor, ROTATION_ANGLE(1));
  delay(500);
  motorPos(antennaMotor, ROTATION_ANGLE(0));
  delay(500);
  */
  for (int i = 0; i < azimuthSweepArraySize; i++) {
    motorPos(tableMotor, ROTATION_ANGLE(azimuthSweepArray[i]));
    motorPos(antennaMotor, ROTATION_ANGLE(elevationSweepArray[i]));
  }
  /*
  for (int i = azimuthSweepArraySize; i > 0; i--) {
    motorPos(tableMotor, ROTATION_ANGLE(azimuthSweepArray[i]));
    motorPos(antennaMotor, ROTATION_ANGLE(elevationSweepArray[i]));
  }
  */
}
