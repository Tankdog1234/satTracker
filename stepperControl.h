// stepperControl.h
#ifndef STEPPER_CONTROL_H
#define STEPPER_CONTROL_H

#include <Arduino.h>

#define GEAR_DRIVER 1 // Stepper motor
#define GEAR_DRIVEN 1 // Ring gear
#define MICROSTEP_FACTOR 4
#define STEPS_PER_REV ((float)(200 * MICROSTEP_FACTOR * GEAR_DRIVEN) / GEAR_DRIVER)
#define TARGET_RPM 50
#define MAX_MOTOR_RPM (300.0 * STEPS_PER_REV / 60.0) // 300 RPM expressed in motor step frequency
#define PULSE_DURATION 5 // 5 microsecond pulse width for TB6600 optocouplers
#define STEP_PERIOD (int)(1000000.0 / ((TARGET_RPM * STEPS_PER_REV) / 60)) // Period for pulses expressed in microseconds
// Returns number of steps for given rotation angle, in pi radians
#define ROTATION_ANGLE(x) ((x) * (STEPS_PER_REV / 2.0))

// CCW and CW are defined by looking at the motor with output shaft facing user
#define CW 1
#define CCW 0

struct MotorState {
  uint8_t dirPin;
  uint8_t pulPin;
  volatile long currentPos;
  volatile long targetPos;
  volatile int currentDir;
  volatile int period;
  volatile bool active;
};

extern MotorState antennaMotor;
extern MotorState tableMotor;

void motorPulse(MotorState& motor, int period);
void motorPos(MotorState& motor, int targetPosition, int targetPeriod = STEP_PERIOD);

#endif
