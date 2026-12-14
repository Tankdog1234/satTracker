// stepperControl.cpp
#include "stepperControl.h"

MotorState antennaMotor = {12, 14, 0, 0, CCW, STEP_PERIOD, false, IDLE, 0, 0, false};
MotorState tableMotor = {15, 13, 0, 0, CCW, STEP_PERIOD, false, IDLE, 0, 0, false};


// Generates a blocking pulse for TB6600 controller
void motorPulse(MotorState& motor, int period) {
  digitalWrite(motor.pulPin, HIGH);
  delayMicroseconds(PULSE_DURATION);
  digitalWrite(motor.pulPin, LOW);

  // Convert the delay into milliseconds with a remainder of microseconds
  long remainingUs = (long)period - PULSE_DURATION;
  if (remainingUs > 0) {
    if (remainingUs >= 2000) {
      delay(remainingUs / 1000);
      delayMicroseconds(remainingUs % 1000);
    } else {
      delayMicroseconds(remainingUs);
    }
  }
  yield();
}


// Sets the absolute position of the motor in steps; blocking call
void motorPos(MotorState& motor, int targetPosition, int targetPeriod) {
  motor.period = targetPeriod;
  motor.targetPos = targetPosition;

  int error = motor.targetPos - motor.currentPos;
  if (error == 0) { // Return if already at target position
    motor.active = false;
    return;
  }

  motor.active = true;
  int pastDir = motor.currentDir;

  if (error > 0) { // Set appropriate rotation direction based on current position
    motor.currentDir = CCW;
  } else {
    motor.currentDir = CW;
  }

  digitalWrite(motor.dirPin, motor.currentDir);

  // 50 microsecond delay ensures TB6600 registers direction cleanly, avoiding start jitter
  if (pastDir != motor.currentDir) {
    delayMicroseconds(50);
  }

  if (error > 0) { // Movement in the CCW direction
    while (error > 0) {
      motorPulse(motor, motor.period);
      error -= 1;
      motor.currentPos += 1;
    }
  } else { // Movement in the CW direction
    while (error < 0) {
      motorPulse(motor, motor.period);
      error += 1;
      motor.currentPos -= 1;
    }
  }

  motor.active = false;
}


// Starts a non-blocking absolute position move of a motor in steps
void motorPosNB(MotorState& motor, int targetPosition, unsigned long targetPeriod) {
  // Address edge case of target period being 0; default to STEP_PERIOD
  motor.period = (targetPeriod > 0) ? targetPeriod : STEP_PERIOD;
  motor.targetPos = targetPosition;

  int error = motor.targetPos - motor.currentPos;
  if (error == 0) { // Return if already at target position
    motor.remainingSteps = 0;
    motor.phase = IDLE;
    motor.active = false;
    return;
  }

  int pastDir = motor.currentDir;
  if (error > 0) { // Set appropriate rotation direction based on current position
    motor.currentDir = CCW;
    motor.remainingSteps = error;
  } else {
    motor.currentDir = CW;
    motor.remainingSteps = -error;
  }

  digitalWrite(motor.dirPin, motor.currentDir);
  motor.active = true;
  motor.lastEventUs = micros(); // Record the time of last update to motor

  // Allow a direction change time to settle before starting the move
  if (pastDir != motor.currentDir) {
    motor.dirChanged = true;
    motor.phase = DIR_SETTLE;
  } else { // Otherwise start the move
    motor.dirChanged = false;
    motor.phase = PULSE_HIGH;
    digitalWrite(motor.pulPin, HIGH);
  }
}


// Advances a non-blocking motor move; call in a non-blocking loop
void motorUpdate(MotorState& motor) {
  if (!motor.active || motor.phase == IDLE) {
    return;
  }

  unsigned long now = micros();

  switch (motor.phase) {
    case DIR_SETTLE: // Delay 50 microseconds if the direction changed to prevent start jitter
      if (now - motor.lastEventUs >= 50) {
        motor.lastEventUs = now;
        motor.phase = PULSE_HIGH;
        digitalWrite(motor.pulPin, HIGH);
      }
      break;

    case PULSE_HIGH: // High pulse should be about 5 microseconds
      if (now - motor.lastEventUs >= PULSE_DURATION) {
        digitalWrite(motor.pulPin, LOW);
        motor.lastEventUs = now;

        // Update position and remaining steps as soon as the pulse is generated
        if (motor.currentDir == CCW) {
          motor.currentPos += 1;
        } else {
          motor.currentPos -= 1;
        }
        motor.remainingSteps -= 1;

        // Update motor phase to IDLE if remainingSteps is now 0
        if (motor.remainingSteps <= 0) {
          motor.phase = IDLE;
          motor.active = false;
        } else { // Otherwise generate the low pulse
          motor.phase = PULSE_LOW;
        }
      }
      break;

    case PULSE_LOW: { // Low pulse is the motor's total step period - high pulse duration
      unsigned long lowDuration = (motor.period > PULSE_DURATION) ? (motor.period - PULSE_DURATION) : 0;
      if (now - motor.lastEventUs >= lowDuration) {
        motor.lastEventUs = now;
        motor.phase = PULSE_HIGH;
        digitalWrite(motor.pulPin, HIGH);
      }
      break;
    }

    case IDLE: // Idle case drops straight down into the default case
    default:
      motor.active = false;
      break;
  }
}


// Sets target period for steps based on distance to travel and time to do it in
unsigned long targetPeriod(int stepsToTravel, float timeSec) {
  int absSteps = abs(stepsToTravel);
  if (absSteps <= 0 || timeSec <= 0.0f) {
    return 0; // Handle invalid/zero move
  }
  float timeMicroseconds = timeSec * 1000000.0;
  return (unsigned long)(timeMicroseconds / absSteps);
}
