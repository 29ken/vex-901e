#pragma once
#include "api.h"

// Our own MCL (Monte Carlo localisation): while an auton drives, it keeps the
// robot's X and Y right from the distance sensors. The heading is the IMU's.
//
// It measures from the walls only, but knows what else is on the field:
//  - The four walls are the landmarks: a beam that lands near square on one
//    tells the robot how far away that wall is.
//  - Goals, loaders, wall stacks, loose Cup+Pins and (for the back sensor) the
//    toggles are in the way: a beam that would cross one is ignored, until the
//    robot has taken that piece (mclTaken()).
//  - Anything else in a beam (another robot) gives a reading that fits nothing,
//    and a reading that fits nothing changes nothing.
//
// A few hundred guesses ("particles") of where the robot is move with the
// odometry. Each sensor reading makes the guesses that explain it count for
// more, and the robot's position is eased toward their average, a fraction of
// an inch at a time, so a move in progress never sees a jump. Setting the
// position from something solid (setPose() when pressed on a goal or a wall)
// still works: the guesses move with it.
//
// Needs field-centred coordinates (the walls at +-70.25 in), which every route
// sets with setPose() at its start.

// Starts the background task. Call once from initialize().
void initMcl();
// On for an auton, off after it. Turning it on puts every piece back on the field.
void mclEnable(bool on);
// A piece the robot has taken (field coordinates): no longer in the way of a beam.
void mclTaken(double x, double y);

// The distance sensors it reads: right, back, left, and the claw's sensor as
// the front one (only while the claw is open: closed, the piece is in front of it).
struct DistanceSensor {
    const char* name;
    pros::Distance* sensor;
    double x, y;    // the lens from the robot's centre (rw-config.cpp): +x right, +y forward
    double facing;  // which way it looks, from the robot's front: 0 front, 90 right, 180 back, 270 left
    double scale;
};
inline constexpr int DISTANCE_SENSORS = 4;
DistanceSensor distanceSensor(int i);
// A sensor's reading in inches before its scale, or -1 when it sees nothing or is unplugged.
double sensorInches(pros::Distance& sensor);

// Each sensor's readings are multiplied by its scale (V5 distance sensors often
// read 1-3% long). Find them on the brain's Distance page: press the middle
// button, set the tape distance with left/right, park one sensor's lens that far
// from a wall, square to it, and read that sensor's "x" number. 1.0 = no
// correction. Leave RW's distance_sensor_scale (rw-config.cpp) at 1.0: it is
// multiplied in on top of these.
inline constexpr double SCALE_RIGHT = 1.0;  // TODO: practice
inline constexpr double SCALE_BACK = 1.0;   // TODO: practice
inline constexpr double SCALE_LEFT = 1.0;   // TODO: practice
inline constexpr double SCALE_FRONT = 1.0;  // TODO: practice
