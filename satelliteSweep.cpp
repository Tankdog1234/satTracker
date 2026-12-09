#include "satelliteSweep.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "stepperControl.h"

namespace {

enum class SweepPhase { Idle, Positioning, Tracking };

struct Sweep {
  SweepPhase phase;
  float startAz;
  float endAz;
  float peakEl;
  unsigned long durationMs;
  unsigned long segmentCount;
  unsigned long segment;
  unsigned long segmentStartMs;
  unsigned long segmentDurationMs;
};

Sweep sweep{};

void advanceSweep() {
  motorUpdate(tableMotor);
  motorUpdate(antennaMotor);

  if (sweep.phase == SweepPhase::Idle || tableMotor.active || antennaMotor.active) {
    return;
  }

  const unsigned long now = millis();
  if (sweep.phase == SweepPhase::Tracking &&
      now - sweep.segmentStartMs < sweep.segmentDurationMs) {
    return;
  }

  if (sweep.segment == sweep.segmentCount) {
    sweep.phase = SweepPhase::Idle;
    Serial.println("Sweep complete. Enter: startAz endAz peakEl seconds [cw|ccw]");
    return;
  }

  sweep.phase = SweepPhase::Tracking;
  const unsigned long previousOffset = static_cast<uint64_t>(sweep.durationMs) *
                                       sweep.segment / sweep.segmentCount;
  ++sweep.segment;
  const unsigned long nextOffset = static_cast<uint64_t>(sweep.durationMs) *
                                   sweep.segment / sweep.segmentCount;
  sweep.segmentStartMs = now;
  sweep.segmentDurationMs = nextOffset - previousOffset;

  const float progress = static_cast<float>(sweep.segment) / sweep.segmentCount;
  const float azDegrees = sweep.startAz + (sweep.endAz - sweep.startAz) * progress;
  const float elDegrees = 4.0f * sweep.peakEl * progress * (1.0f - progress);
  const int tableTarget = ROTATION_ANGLE(azDegrees / 180.0f);
  const int antennaTarget = ROTATION_ANGLE(elDegrees / 180.0f);
  const float segmentSeconds = sweep.segmentDurationMs / 1000.0f;

  motorPosNB(tableMotor, tableTarget,
             targetPeriod(tableTarget - tableMotor.currentPos, segmentSeconds));
  motorPosNB(antennaMotor, antennaTarget,
             targetPeriod(antennaTarget - antennaMotor.currentPos, segmentSeconds));
}

}  // namespace


void runSatelliteSweep() {
  advanceSweep();

  // Initialize Serial on the first call.
  static bool initialized = false;
  if (!initialized) {
    Serial.begin(115200);
    Serial.println("Enter: startAz endAz peakEl seconds [cw|ccw]");
    serialStarted = true;
  }

  if (sweep.phase != SweepPhase::Idle || Serial.available() == 0) {
    return;
  }

  String command = Serial.readStringUntil('\n');
  command.trim();

  float startAz, endAz, peakEl, sweepSeconds;
  char direction[4] = {};
  char extra;
  const int fields = sscanf(command.c_str(), "%f %f %f %f %3s %c",
                            &startAz, &endAz, &peakEl, &sweepSeconds, direction, &extra);
  const bool clockwise = strcmp(direction, "cw") == 0;
  const bool counterclockwise = strcmp(direction, "ccw") == 0;
  if ((fields != 4 && (fields != 5 || (!clockwise && !counterclockwise))) ||
      !isfinite(startAz) || !isfinite(endAz) ||
      !isfinite(peakEl) || !isfinite(sweepSeconds) ||
      startAz < 0 || startAz > 360 ||
      endAz < 0 || endAz > 360 ||
      peakEl < 0 || peakEl > 90 ||
      sweepSeconds < 4 || sweepSeconds > 86400) {
    Serial.println("Enter two azimuths (0-360), peak elevation (0-90),");
    Serial.println("and sweep time in seconds (4-86400), optionally followed by cw or ccw.");
    return;
  }

  // stepperControl maps decreasing steps to CW. Keep the target unwrapped
  // so the table continues in the selected direction across 0 degrees.
  if (clockwise && endAz > startAz) {
    endAz -= (endAz - startAz == 360.0f) ? 720.0f : 360.0f;
  } else if (counterclockwise && endAz < startAz) {
    endAz += (startAz - endAz == 360.0f) ? 720.0f : 360.0f;
  }

  const unsigned long durationMs = lroundf(sweepSeconds * 1000.0f);
  // Use roughly one-second segments and include the elevation peak at halfway.
  const unsigned long segmentCount = 2 * ((durationMs + 1999UL) / 2000UL);
  sweep = {SweepPhase::Positioning, startAz, endAz, peakEl, durationMs,
           segmentCount, 0, 0, 0};

  motorPosNB(tableMotor, ROTATION_ANGLE(startAz / 180.0f), STEP_PERIOD);
  motorPosNB(antennaMotor, 0, STEP_PERIOD);
}
