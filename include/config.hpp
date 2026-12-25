#pragma once
#include <cstdint>

// Our ports and settings. The drive, IMU and distance sensors, and RW's own
// tuning, are in src/rw-config.cpp. Negative port = motor is reversed. The
// radio goes on a port nothing here uses (3, 4, 5 or 16); port 15 is the claw.

// Caps every motor for testing, in millivolts (3000 = 3 V of 12). The brain
// screen shows "TEST" while it is on. 0 = no cap: set it to 0 before a match.
inline constexpr int TEST_VOLTAGE_MV = 0;

// Slows the driving in the autons, to watch a route with less wheel slip: 0.5 = no
// faster than half of top speed, half the volts and half the acceleration. The
// lift, the claw, the toggle and driver control are not slowed. The brain screen
// shows "AUTON SLOWED" while it is on. 1 = full speed: set it to 1 before a match.
inline constexpr double AUTON_SPEED = 1;
static_assert(AUTON_SPEED >= 0.4 && AUTON_SPEED <= 1, "AUTON_SPEED goes from 0.4 to 1");

// Cascade lift. If the two sides fight each other, flip the sign on one.
inline constexpr std::int8_t LIFT_LEFT  = 9;
inline constexpr std::int8_t LIFT_RIGHT = -1;

// The ratchet claw's motor (claw.hpp): clockwise (+) is the intake,
// counter-clockwise opens the claw. If they are swapped on the robot, make
// CLAW_MOTOR negative.
inline constexpr std::int8_t CLAW_MOTOR = 15;
// Its cartridge: 100 red, 200 green (or a 5.5W motor), 600 blue. TODO: check
inline constexpr int CLAW_MOTOR_RPM = 200;

// The toggle's ratchet motor, a 5.5W (drives the toggle flapper, and the winch
// one way: see toggle.hpp).
// Positive power on it must be the way its pawls catch; if a flip moves the
// lift instead of the flapper, make RATCHET_MOTOR negative.
inline constexpr std::int8_t RATCHET_MOTOR = 10;
// The ratchet motor's cartridge: 100 red, 200 green (or a 5.5W motor), 600
// blue. Its encoder is how the code knows where the flapper is, and the wrong
// cartridge here makes every flip stop in the wrong place. TODO: check
inline constexpr int RATCHET_MOTOR_RPM = 200;

// The toggle defense's piston: the brain's three-wire port ('A' to 'H') that
// its solenoid's cable is plugged into. 'A' is only a placeholder. TODO: check
inline constexpr char DEFENSE_PISTON_PORT = 'A';

// How far the claw rises for one degree of the lift motors, inches. 901E, 2026-12-23: the real lift reaches its
// top, about 36 in up (it stacks six high on an alliance goal), in about 1.3 s, and "should be even faster" than
// the 3D simulator had it. At 0.0272 the simulated lift, a piece in the claw, climbs 25.7 in/s: 36 in in about
// 1.45 s (its motors turn 940 of their 1200 degrees a second under that load). AN ESTIMATE: the string's drum
// isn't in the CAD. Set it from the robot, and re-run the routes when you do: at 0.033 and 0.04 (29 and 35 in/s)
// the simulated robot rocked with the lift that high that soon, and Skills' sixth piece went on up to 2.5 in off
// centre (sim3d/README.md). It was 0.0131, a guess, which made the lift take 2.1 s.
// TODO: practice: the claw's height at two "Lift" readings on the brain screen, inches / degrees.
inline constexpr double LIFT_INCHES_PER_DEGREE = 0.02723;
inline constexpr double LIFT_DEG_PER_IN = 1 / LIFT_INCHES_PER_DEGREE;

// Lift heights the autons use, in winch degrees above the bottom (inches x LIFT_DEG_PER_IN). To find one:
// raise the lift with R1 until it lines up, then read "Lift" on the brain
// screen. TODO: every one of these is a placeholder until practice.
inline constexpr double LIFT_GRAB = 0;             // picking up from the floor or a wall stack
inline constexpr double LIFT_CARRY = 1.57 * LIFT_DEG_PER_IN;          // holding something while driving. Not used at the moment
inline constexpr double LIFT_ALLIANCE_GOAL = 3.93 * LIFT_DEG_PER_IN;  // claw over a red/blue goal (3.25 in tall)
inline constexpr double LIFT_NEUTRAL_GOAL = 9.82 * LIFT_DEG_PER_IN;   // claw over a black goal and the pin it starts with (the pin's top is 9.1 in up; 5.9 in up the cup met the pin's side)
inline constexpr double LIFT_PER_PIN = 3.27 * LIFT_DEG_PER_IN;       // extra over a goal that carries a pin of ours on its stake (the pin's top is 3.3 in above the stake's)
inline constexpr double LIFT_PER_CUP_PIN = 6.74 * LIFT_DEG_PER_IN;   // extra for each Cup+Pin already on that goal: its pin stands 3.3 in out of the cup, so the top goes up 6.75 in (3D sim; at 3.3 in the third piece met that pin)

inline constexpr int STICK_DEADBAND = 8;

// true: left stick only drives forward/back, right stick only turns.
// false: left stick does both, and the right stick can also turn.
inline constexpr bool SPLIT_ARCADE = true;

// Turn the screens on or off. The brain's auton selector shows either way.
inline constexpr bool BRAIN_UI      = true;
inline constexpr bool CONTROLLER_UI = true;

// Turn authority: less when sitting still, more at speed.
inline constexpr float TURN_SCALE_MIN = 0.8f;
inline constexpr float TURN_SCALE_MAX = 0.9f;

// Max change in turn output per 10 ms loop, out of 127.
inline constexpr float TURN_RAMP_UP   = 7.0f;
inline constexpr float TURN_RAMP_DOWN = 20.0f;

// Left stick within ~17 degrees of horizontal counts as a pure spin.
inline constexpr float SIDEWAYS_ZONE = 0.3f;

// Left stick within ~11 degrees of straight up or down drives straight.
inline constexpr float STRAIGHT_ZONE = 0.2f;
