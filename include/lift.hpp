#pragma once
#include "api.h"
#include "config.hpp"
#include <cstdint>

// The cascade lift: two motors on the winch shaft (ports in config.hpp).
// Positions are in degrees of the lift motors' encoders, up from 0, and 0 is
// wherever the lift was when the program started: START WITH THE LIFT ALL THE
// WAY DOWN.

extern pros::MotorGroup lift;

// Zeroes the encoders and starts the lift's background task. Call once from initialize().
void initLift();

// Runs the two lift motors, + is up, -127 to 127. 0 stops (and holds). Anything
// but 0 takes over from a liftTo() or liftHome() move.
void liftManual(int power);
// Moves the lift to a point and returns straight away, so the robot can drive
// while the lift moves.
void liftTo(double position);
// Brings the lift back down, as far as LIFT_BOTTOM.
void liftHome();
// Where the lift is now, from the motor encoders. NAN if neither motor answers.
double liftPosition();

// Tuning.
// liftTo(): power per degree left to go, so full power until 127 / LIFT_KP = about 40
// degrees from the point. If it overshoots or bounces with a piece in the
// claw, lower this toward 0.5. TODO: practice
inline constexpr double LIFT_KP = 3.2;  // (full power until 40 degrees from the point: 1.08 in at 0.0272 in a degree. It is in degrees, so a different LIFT_INCHES_PER_DEGREE changes how the lift stops: tune it again then)
// The slowest it goes on the last stretch. It has to beat the weight of the
// lift plus whatever it's carrying; if a move stops short, raise this.
inline constexpr int LIFT_MIN_POWER = 40;
// A move that hasn't got there after this long gives up (the point is above the top).
inline constexpr std::uint32_t LIFT_MOVE_TIMEOUT_MS = 3000;
// The winch has no stop at the bottom: unwound too far, it winds the string
// the other way and lifts the lift back up. So nothing drives down below this.
inline constexpr double LIFT_BOTTOM = 3;
