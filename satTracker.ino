// satTracker.ino
#include "main.h"
#include "stepperControl.h"
#include "satelliteSweep.h"

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  pinMode(antennaMotor.dirPin, OUTPUT);
  pinMode(antennaMotor.pulPin, OUTPUT);
  pinMode(tableMotor.dirPin, OUTPUT);
  pinMode(tableMotor.pulPin, OUTPUT);
}

void loop() {
  runSatelliteSweep();
}
