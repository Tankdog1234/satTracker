// stepperControl.h
#ifndef STEPPER_CONTROL_H
#define STEPPER_CONTROL_H
#include <Arduino.h>

#define GEAR_DRIVER 1 // Stepper motor
#define GEAR_DRIVEN 1 // Ring gear
#define MICROSTEP_FACTOR 16
#define STEPS_PER_REV ((float)(200 * MICROSTEP_FACTOR * GEAR_DRIVEN) / GEAR_DRIVER)
#define TARGET_RPM 1
#define MAX_MOTOR_RPM (300.0 * STEPS_PER_REV / 60.0) // 300 RPM expressed in motor step frequency
#define PULSE_DURATION 5 // 5 microsecond pulse width for TB6600 optocouplers
#define STEP_PERIOD (unsigned long)(1000000.0 / ((TARGET_RPM * STEPS_PER_REV) / 60)) // Period for pulses expressed in microseconds
// Returns number of steps for given rotation angle, in pi radians
#define ROTATION_ANGLE(x) (int)((x) * (STEPS_PER_REV / 2.0))

// CCW and CW are defined by looking at the motor with output shaft facing user
#define CW 1
#define CCW 0

enum StepPhase {
  IDLE,
  DIR_SETTLE,
  PULSE_HIGH,
  PULSE_LOW
};

struct MotorState {
  uint8_t dirPin;
  uint8_t pulPin;
  volatile int currentPos;
  volatile int targetPos;
  volatile int currentDir;
  volatile unsigned long period;
  volatile bool active;
  StepPhase phase;
  int remainingSteps;
  unsigned long lastEventUs;
  bool dirChanged;
};

extern MotorState antennaMotor;
extern MotorState tableMotor;

void motorPulse(MotorState& motor, int period);
void motorPos(MotorState& motor, int targetPosition, int targetPeriod = STEP_PERIOD);
void motorPosNB(MotorState& motor, int targetPosition, unsigned long targetPeriod = STEP_PERIOD);
void motorUpdate(MotorState& motor);
unsigned long targetPeriod(int stepsToTravel, float timeSec);

#endif
