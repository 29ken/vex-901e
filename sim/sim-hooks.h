// The simulator engine's hooks (implemented in sim/sim-engine.cpp). The stand-in PROS API
// (sim/pros/pros-sim.h) talks to the simulated robot through these.
#pragma once
#include <cstdint>
#include <functional>
#include <map>

namespace rwsim {
  double nowMs();
  void sleepMs(double ms);
  int32_t spawnThread(std::function<void()> body);
  void interruptThread(int32_t id);
  bool threadRunning(int32_t id);
  int32_t currentThreadId();

  // Motors: one state per port, so two motor objects on the same port share it
  void motorRegister(int32_t port, double free_rpm);
  void motorVoltage(int32_t port, double volts);
  void motorPercent(int32_t port, double percent);
  void motorStop(int32_t port, int brake_mode);
  void motorSetStopping(int32_t port, int brake_mode);
  void motorSetVelocity(int32_t port, double percent);
  double motorVelocitySetting(int32_t port);
  double motorPositionDeg(int32_t port);
  void motorSetPositionDeg(int32_t port, double deg);
  double motorRpm(int32_t port);
  double motorFreeRpm(int32_t port);
  double motorCurrentMa(int32_t port);  // What the motor draws (the 2D simulator always says 500)
  bool toggleFlipped();                 // flipToggle() is starting: true if the simulator turns the flaps (the 3D one)

  // Every motor the code has made, by port (from 0): whether it is reversed, and its cartridge's rpm (0: not said).
  // The simulators take every motor as turning the right way; sim3d/tools/wire.py (in the 3D simulator's repo) checks that against the CAD
  struct MotorMade { bool reversed = false; double rpm = 0; };
  inline std::map<int32_t, MotorMade>& motorsMade() { static std::map<int32_t, MotorMade> all; return all; }

  // Sensors
  double imuRotationDeg(int32_t port);
  void imuSetRotationDeg(int32_t port, double deg);
  void imuCalibrate(int32_t port);
  bool imuCalibrating(int32_t port);
  double imuRateDps(int32_t port);
  double rotationSensorDeg(int32_t port);
  void rotationSensorSetDeg(int32_t port, double deg);
  double rotationSensorRpm(int32_t port);
  double distanceMm(int32_t port);
  // A wall stack the robot has taken (field inches): the distance sensors stop seeing it.
  void fieldPieceTaken(double x, double y);
  uint32_t distanceTimestamp(int32_t port);
  // What the MCL did with a distance sensor's reading, for the replay: 1 used it, 2 moved the position by it, 3 too
  // steep to the wall, 4 something in the way, 5 out of range or turning too fast
  void mclReading(int32_t port, int what);

  // Competition
  bool competitionEnabled();
  bool competitionAutonomous();
}
