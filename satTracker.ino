// satTracker.ino
#include "main.h"
#include "stepperControl.h"

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  pinMode(antennaMotor.dirPin, OUTPUT);
  pinMode(antennaMotor.pulPin, OUTPUT);
  pinMode(tableMotor.dirPin, OUTPUT);
  pinMode(tableMotor.pulPin, OUTPUT);
}

void loop() {
  // Receive location data from computer: start angle azimuth, end angle azimuth, elevation angle peak, time for sweep
  int azimuthAngle[1];
  int elevationAngle[1];

  for (int i = 0; i < ARRAY_LEN(azimuthAngle); i++) {
    // Control table
    motorPos(tableMotor, ROTATION_ANGLE(azimuthAngle[i]));
    // Control antenna
    motorPos(antennaMotor, ROTATION_ANGLE(elevationAngle[i]));
    delay(2000);
  }
  
}
