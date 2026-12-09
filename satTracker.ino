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

  motorUpdate(tableMotor);
  motorUpdate(antennaMotor);

  if (tableMotor.active == false && tableMotor.currentPos == 0) {
    motorPosNB(tableMotor, ROTATION_ANGLE(1), targetPeriod(ROTATION_ANGLE(1), 60));
  }
  if (tableMotor.active == false && tableMotor.currentPos == ROTATION_ANGLE(1)) {
    motorPosNB(tableMotor, ROTATION_ANGLE(0), targetPeriod(ROTATION_ANGLE(1), 60));
  }
  if (antennaMotor.active == false && antennaMotor.currentPos == 0) {
    motorPosNB(antennaMotor, ROTATION_ANGLE(0.5), targetPeriod(ROTATION_ANGLE(0.5), 30));
  }
  if (antennaMotor.active == false && antennaMotor.currentPos == ROTATION_ANGLE(0.5)) {
    motorPosNB(antennaMotor, ROTATION_ANGLE(0), targetPeriod(ROTATION_ANGLE(0.5), 30));
  }
}
