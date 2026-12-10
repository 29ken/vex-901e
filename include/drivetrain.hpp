#pragma once
#include <vector>
#include "main.h"
#include "rw-config.h"  // RW: left_chassis, right_chassis, controller_1, moveToPoint, turnToAngle, ...

// Calibrates the IMU, starts RW's odometry and puts the drive in coast. Call
// once from initialize().
void initDrive();

// Arcade drive from the sticks, shaped by the driving-feel settings in
// config.hpp. Call every loop in opcontrol().
void driveControl();

// The driver's brake choice from the controller menu. Autons switch to hold,
// so opcontrol() puts this back.
extern bool driverBrakeHold;
void applyDriverBrakes();

struct MotorTemp {
    int port;
    double celsius;
    bool plugged;
};
// One entry per motor in the group, for the screens.
std::vector<MotorTemp> motorTemps(pros::MotorGroup& motors);
