#pragma once
#include <stdint.h>

namespace robot {
constexpr uint8_t ids[] = {1, 2, 3, 4, 6};
constexpr int jointCount = 5;
// constexpr int uartTx = 14, uartRx = 13;
constexpr int uartTx = 13, uartRx = 14;
constexpr uint32_t baud = 1000000, periodMs = 20, feedbackMaxAge = 450;
constexpr float deadband = 0.12f;
constexpr uint32_t trackingDwellMs = 800;
constexpr float trackingTolerance = 100; // Plus travel during feedback age.
constexpr float autoSpeedFactor = 0.65f;
constexpr float autoReachTolerance = 14.0f;
constexpr int maxSavedPoints = 20;
constexpr uint32_t autoTelemetryPeriodMs = 100;
constexpr float homeX = 190.0f, homeY = 0.0f, homeZ = 120.0f, homePitch = -45.0f;
// Raw markers. User confirmed their endpoint ranges for operation on 2026-09-26.
constexpr int baseMarkers[] = {505, 0, 1023};
constexpr int shoulderMarkers[] = {555, 1023};
constexpr int elbowMarkers[] = {596, 1023, 220};
constexpr int wristMarkers[] = {476, 745, 1023};
constexpr int gripperClosed = 350, gripperOpen = 800, gripperService = 1023, gripperIntermediate = 440;
// GRIP TUNING: Feetech "Torque" is signed PWM/load, magnitude roughly 0..1000.
// Start low; this is NOT a calibrated force or a motor torque-limit register.
constexpr int gripperContactLoad = 250; // <-- Main tuning knob: raise for stronger grip.
constexpr uint8_t gripperContactSamples = 2; // Consecutive successful high-load reads.
constexpr float gripperClosingSpeed = 120; // raw/s; opening/B keep configured speed.
constexpr int gripperSqueezeExtra = 20; // Extra raw inward after contact detection.
constexpr float shoulderHeight = 73.45f, upperArm = 120, forearm = 120, tcpOffset = 95;

struct JointConfig {
  JointConfig() = default;
  JointConfig(int lo, int hi, int dir, float v, float a, int native)
      : minimum(lo), maximum(hi), direction(dir), speed(v), acceleration(a), nativeSpeed(native) {}
  int minimum = -1, maximum = -1, direction = 1;
  float speed = 0, acceleration = 0;
  int nativeSpeed = 0;
};
struct StoredConfig {
  uint32_t version = 6;
  JointConfig joints[jointCount] = {
    {0, 1023, 1, 500, 1000, 1000},
    {555, 1023, -1, 400, 800, 1000},
    {220, 1023, -1, 500, 1000, 1000},
    {476, 1023, -1, 500, 1000, 1000},
    {350, 800, 1, 350, 1000, 1000}
  };
};
inline bool validConfig(const JointConfig &c, int i) {
  return c.minimum >= (i == 4 ? gripperClosed : 0) &&
         c.maximum <= (i == 4 ? gripperOpen : 1023) && c.minimum < c.maximum &&
         (c.direction == 1 || c.direction == -1) &&
         c.speed > 0 && c.speed <= 500 && c.acceleration > 0 &&
         c.acceleration <= 2000 && c.nativeSpeed > 0 && c.nativeSpeed <= 1000;
}
}
