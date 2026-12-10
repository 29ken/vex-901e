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
// Brings the lift back down to 0.
void liftHome();
// Where the lift is now, from the motor encoders. NAN if neither motor answers.
double liftPosition();

// Tuning.
// liftTo(): power per degree left to go, so full power until 127 / LIFT_KP = 64
// degrees from the point. If it overshoots or bounces with a piece in the
// claw, lower this toward 0.5. TODO: practice
inline constexpr double LIFT_KP = 2.0;
// The slowest it goes on the last stretch. It has to beat the weight of the
// lift plus whatever it's carrying; if a move stops short, raise this.
inline constexpr int LIFT_MIN_POWER = 25;
// A move that hasn't got there after this long gives up (the point is above the top).
inline constexpr std::uint32_t LIFT_MOVE_TIMEOUT_MS = 3000;
// The winch has no stop at the bottom: unwound too far, it winds the string
// the other way and lifts the lift back up. So nothing drives down below this.
inline constexpr double LIFT_BOTTOM = 5;

// The top is a hard stop, and pushing into it bends the winch axle. If the
// lift is driven up at LIFT_STALL_POWER or more and the motors turn slower
// than LIFT_STALL_RPM for LIFT_STALL_MS, the winch can't go any further: the
// power is cut and that point is remembered as the top. From then on nothing
// drives the lift up past LIFT_TOP_MARGIN below it (down still works), until
// the program restarts. Part power doesn't count, so a heavy load moving
// slowly isn't mistaken for the top.
inline constexpr int LIFT_STALL_POWER = 100;
inline constexpr double LIFT_STALL_RPM = 5;
inline constexpr std::uint32_t LIFT_STALL_MS = 250;
inline constexpr double LIFT_TOP_MARGIN = 15;
