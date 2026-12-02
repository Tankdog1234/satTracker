// stepperControl.cpp
#include "stepperControl.h"

MotorState antennaMotor = {18, 19, 0, 0, CCW, STEP_PERIOD, false};
MotorState tableMotor = {22, 23, 0, 0, CCW, STEP_PERIOD, false};

// Generates a pulse for TB6600 controller
void motorPulse(MotorState& motor, int period) {
  digitalWrite(motor.pulPin, HIGH);
  delayMicroseconds(PULSE_DURATION);
  digitalWrite(motor.pulPin, LOW);
  // Ensure that the period delay is never less than 0
  delayMicroseconds((period - PULSE_DURATION > 0) ? (period - PULSE_DURATION) : 0);
}

void motorPos(MotorState& motor, int targetPosition, int targetPeriod) {
  motor.period = targetPeriod;

  // Set direction
  motor.targetPos = targetPosition;
  int error = motor.targetPos - motor.currentPos;

  int pastDir = motor.currentDir;
  if (error > 0) {
    motor.currentDir = CCW;
  } else {
    motor.currentDir = CW;
  }
  digitalWrite(motor.dirPin, motor.currentDir);
  
  // 50 microsecond delay ensures TB6600 registers direction cleanly, avoiding start jitter
  if (pastDir != motor.currentDir) {
    delayMicroseconds(50);
  }
  
  if (error > 0) { // Error required movement in the CCW direction
    while (error > 0) {
      motorPulse(motor, motor.period);
      error -= 1;
      motor.currentPos += 1;
    }
  } else { // Error required movement in CW direction
    while (error < 0) {
      motorPulse(motor, motor.period);
      error += 1;
      motor.targetPos -= 1;
    }
  }
  
}