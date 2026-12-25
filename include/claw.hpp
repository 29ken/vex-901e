#pragma once
#include <cstdint>

// The ratchet claw: its own motor (CLAW_MOTOR in config.hpp).
//  - Clockwise (+): the intake. It pulls a piece in and grips it.
//  - Counter-clockwise (-): opens the claw.
// If the two are swapped on the robot, make CLAW_MOTOR negative.
//
// The motor tells the code what is happening through its current:
//  - Intake: when the current is up and the rollers have all but stopped, the
//    claw has gripped something. The motor drops to a light grip, and in driver
//    control the lift comes up a little so the piece is off the floor.
//  - Opening: when the motor has stopped turning (its speed, not its current:
//    a stiff spot on the way doesn't stop it) the claw is fully open,
//    and it drops to a very light hold: enough to stay open, not enough to
//    burn the motor out.
// There is no sensor in the claw and no piston.

// Starts the claw's task. Call once from initialize().
void initClaw();

// Intake: spins clockwise until it has gripped something, then holds it lightly.
void clawGrab();
// Full power on the rollers for `ms`, stalled or not, then holds lightly if they are stopped on a piece, else goes on
// as an ordinary intake: for a piece the rollers have to drag in past others, as a wall stack's grab does (Intake
// would drop to a light hold the moment they touch anything).
void clawPullIn(int ms);
// Opens: spins counter-clockwise until it stops, then holds it open lightly.
void clawRelease();
// Stops an intake that hasn't gripped anything (the driver let go of the
// button). A piece that is already gripped stays gripped.
void clawRest();
// True from clawGrab() or clawPullIn() until clawRelease(), or until clawRest() stops an intake that gripped nothing.
bool clawClosed();
// True while the intake has gripped something (the motor's current and speed said so).
bool clawHasPiece();
// True while the rollers are pulling at full power, the motor's current is up and it has all but stopped turning:
// they are stopped against a piece that is right in. During clawPullIn() too, when clawHasPiece() can't say yet.
bool clawSqueezing();

// For autons grabbing on the move: closes the claw once the robot's centre
// (RW's odometry) is within radius_in of (x, y) in field coordinates.
// lift_after: if 0 or more, the lift starts for that height once the rollers grip the piece, or CLAW_LIFT_WAIT_MS
// after the robot got there at the latest.
void autograbArmNear(double x, double y, double radius_in, double lift_after = -1);
// Arms (with no position: nothing closes the claw until autograbArmNear) or disarms.
void autograbArm(bool armed);
// How the last armed grab closed: 'o' by position, 0 not yet. And when (pros::millis()).
char autograbHow();
unsigned autograbWhenMs();
// Waits up to timeout_ms for an armed grab to fire, then disarms. True if it fired.
bool autograbWait(int timeout_ms);

// Tuning. Every number is a starting guess. TODO: practice
inline constexpr int CLAW_SPIKE_MA = 900;           // intake: motor current over this, with the rollers all but stopped, means it has gripped (the claw motor is a 5.5W)
inline constexpr int CLAW_STALLED_MS = 30;          // intake: stopped on the piece this long before it counts as gripped
inline constexpr int CLAW_LIFT_WAIT_MS = 350;       // an auton's grab on the move lifts when the rollers grip, or this long after the robot got there if they haven't
inline constexpr double CLAW_SQUEEZE_RPM = 25;      // intake: with the current up and slower than this, the rollers are stopped on the piece
inline constexpr double CLAW_STOPPED_RPM = 5;       // opening: slower than this...
inline constexpr int CLAW_STOPPED_MS = 250;         // ...for this long means it is fully open
inline constexpr int CLAW_SPIKE_IGNORE_MS = 150;    // the current also jumps when the motor starts: ignore it this long
inline constexpr int CLAW_GRIP_POWER = 30;          // of 127: holding a gripped piece
inline constexpr int CLAW_OPEN_HOLD_POWER = 12;     // of 127: holding the claw open against its stop
inline constexpr int CLAW_OPEN_TIMEOUT_MS = 4000;   // opening that hasn't hit the stop by now goes to the light hold anyway
inline constexpr std::uint32_t CLAW_CLICK_MS = 250;  // L1 let go sooner than this is a click (open), longer is a hold (intake)
inline constexpr double CLAW_GRIP_LIFT = 38;        // driver control: the lift comes up this many degrees (about 1 in) when the claw grips
