#pragma once
#include "api.h"

// Keeps the robot's X and Y right from the distance sensors while an auton drives. The heading is the IMU's.
// (Still named MCL: it began as a particle filter, which is kept, LOCALISER in mcl.cpp.)
//
// Now an EKF (extended Kalman filter): one estimate of where the robot is and how sure it is, moved with the
// odometry and corrected by every sensor reading it can explain, 30 times a second, at an angle to a wall too:
//  - The four walls are landmarks, with the beam up to 60 degrees off square to them (MAX_INCIDENCE_DEG in mcl.cpp).
//  - So are the things standing at known places: goals, wall stacks, loose Cup+Pins and bare cups, each with
//    the size the sensor at its height sees. About half of all readings in a route land on one of these and
//    only a third on a wall, so the walls alone left the position unchecked most of the time.
//  - A piece the robot takes is dropped from the map (mclTaken()), a piece it puts on a goal is added
//    (mclPlaced()), and a thing the beams keep going through is dropped too (it has been moved).
//  - A reading that fits nothing, or two things equally well, changes nothing. Neither does one that says the
//    position is more than 3 in out; a wall saying so three readings running is believed.
// Corrections from the readings are paid out a fraction of an inch at a time, so a move in progress never sees a
// jump from them. The slip fix, the half-width limit at the walls and the tyre model (mcl.cpp) move the position
// at once. Setting the position from something solid (setPose() when pressed on a goal or a wall) still works.
// 3D simulator, Red Left 5 over 24 runs: position error 0.72 in on average, under 1 in 74% of the time and
// under 2 in 98%; the particle filter on the walls alone: 1.53 in, 30% and 76%. What is left is mostly the
// robot sliding outward in a fast bend (2 to 3 in for half a second), which neither can see until the next
// readings come in.
//
// It also keeps how far out the position may be by now (mclUncertainty()): it grows as the robot drives and
// when its wheels slip, and readings bring it down.
// Slip: when the drive encoders say the robot turned more than the IMU did, a side spun, and the inches it
// ran on are taken back out of the position. The position never goes nearer a wall than half the robot's width.
//
// Needs field-centred coordinates (the walls at +-70.25 in), which every route
// sets with setPose() at its start.

// Starts the background task. Call once from initialize().
void initMcl();
// On for an auton, off after it. Turning it on puts every piece back on the field, but a cup mclTaken() marked
// as knocked stays knocked (not measured from) until the program restarts.
void mclEnable(bool on);
// A piece the robot has taken (field coordinates): no longer in the way of a beam.
void mclTaken(double x, double y, double within = 3);  // a piece was picked up there: it and anything listed within `within` inches of it are no longer where the map has them
// The robot has just put a piece on the goal at (x, y) (field coordinates): an alliance goal is under every
// sensor until it carries a pin, and from then on the side sensors can measure from it.
void mclPlaced(double x, double y);
// How far out the robot's position may be by now, in inches (the larger of x and
// y): small just after a wall reading or setPose(), growing as it drives and when
// its wheels slip.
double mclUncertainty();
// The position has just been set from something solid (a setPose() that moved it
// under 3 in, which the MCL can't tell from driving): good to about `spreadXIn`
// along x and `spreadYIn` along y. Negative: that axis wasn't set, leave it.
void mclPositionSet(double spreadXIn, double spreadYIn);

// The distance sensors it reads: right, back, left. Not the front one: the
// claw's rollers, the pieces and the goals are in front of it.
struct DistanceSensor {
    const char* name;
    pros::Distance* sensor;
    double x, y;    // the lens from the robot's centre (rw-config.cpp): +x right, +y forward
    double facing;  // which way it looks, from the robot's front: 0 front, 90 right, 180 back, 270 left
    double scale;
};
inline constexpr int DISTANCE_SENSORS = 3;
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
