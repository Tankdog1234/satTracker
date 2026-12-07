#include "satelliteSweep.h"

#include <math.h>
#include <stdio.h>

#include "stepperControl.h"

void runSatelliteSweep() {
  constexpr size_t MAX_POSITIONS = 102;

  // Initialize Serial once
  static bool serialStarted = false;
  if (!serialStarted) {
    Serial.begin(115200);
    Serial.println("Enter: startAz endAz peakEl seconds");
    serialStarted = true;
  }

  if (Serial.available() == 0) {
    return;
  }

  String command = Serial.readStringUntil('\n');
  command.trim();

  float startAz, endAz, peakEl, sweepSeconds;
  char extra;
  if (sscanf(command.c_str(), "%f %f %f %f %c",
             &startAz, &endAz, &peakEl, &sweepSeconds, &extra) != 4 ||
      !isfinite(startAz) || !isfinite(endAz) ||
      !isfinite(peakEl) || !isfinite(sweepSeconds) ||
      startAz < 0 || startAz > 360 ||
      endAz < 0 || endAz > 360 ||
      peakEl < 0 || peakEl > 90 ||
      sweepSeconds < 4 || sweepSeconds > 86400) {
    Serial.println("Enter two azimuths (0-360), peak elevation (0-90),");
    Serial.println("and sweep time in seconds (4-86400).");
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
