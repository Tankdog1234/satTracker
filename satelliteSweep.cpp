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

  const unsigned long sweepMs = lroundf(sweepSeconds * 1000.0f);
  size_t segments = sweepMs / 2000UL;
  if (segments > MAX_POSITIONS - 1) {
    segments = MAX_POSITIONS - 1;
  }

  // ROTATION_ANGLE expects an angle in units of pi radians.
  float azimuthAngle[MAX_POSITIONS];
  float elevationAngle[MAX_POSITIONS];
  unsigned long movementTimeMs[MAX_POSITIONS];

  for (size_t i = 0; i <= segments; ++i) {
    const float progress = static_cast<float>(i) / segments;
    const float azDegrees = startAz + (endAz - startAz) * progress;
    const float elDegrees = 4.0f * peakEl * progress * (1.0f - progress);

    azimuthAngle[i] = azDegrees / 180.0f;
    elevationAngle[i] = elDegrees / 180.0f;
    movementTimeMs[i] = static_cast<unsigned long>(
        static_cast<uint64_t>(sweepMs) * i / segments);
  }

  unsigned long sweepStartMs = 0;

  for (size_t i = 0; i <= segments; ++i) {
    if (i > 0) {
      while (millis() - sweepStartMs < movementTimeMs[i]) {
        delay(1);
      }
    }

    // Control table.
    motorPos(tableMotor, ROTATION_ANGLE(azimuthAngle[i]));
    // Control antenna.
    motorPos(antennaMotor, ROTATION_ANGLE(elevationAngle[i]));

    // Sync both counters after each move.
    tableMotor.currentPos = ROTATION_ANGLE(azimuthAngle[i]);
    tableMotor.targetPos = tableMotor.currentPos;
    antennaMotor.currentPos = ROTATION_ANGLE(elevationAngle[i]);
    antennaMotor.targetPos = antennaMotor.currentPos;

    if (i == 0) {
      sweepStartMs = millis();
    }

    delay(2000);
  }

  Serial.println("Sweep complete. Enter: startAz endAz peakEl seconds");
}
