#pragma once
#include <cstdint>

// Our ports and settings. The drive, IMU and distance sensors, and RW's own
// tuning, are in src/rw-config.cpp. Negative port = motor is reversed. Port 15
// is the radio.

// Caps every motor for testing, in millivolts (3000 = 3 V of 12). The brain
// screen shows "TEST" while it is on. 0 = no cap: set it to 0 before a match.
inline constexpr int TEST_VOLTAGE_MV = 3000;

// Claw piston (3-wire port letter) and the autograb distance sensor under it.
inline constexpr char CLAW_PORT = 'B';
inline constexpr std::int8_t AUTOGRAB_SENSOR = 3;
// Autograb closes the claw once something is closer than this (mm).
inline constexpr int AUTOGRAB_MM = 51;
// In driver control autograb is always on. After B lets go, it waits until the
// sensor has seen nothing closer than AUTOGRAB_CLEAR_MM for AUTOGRAB_REARM_MS
// (the piece is out of the claw), so it doesn't grab the same piece again.
inline constexpr int AUTOGRAB_CLEAR_MM = 90;
inline constexpr int AUTOGRAB_REARM_MS = 250;

// Cascade lift. If the two sides fight each other, flip the sign on one.
inline constexpr std::int8_t LIFT_LEFT  = 9;
inline constexpr std::int8_t LIFT_RIGHT = -1;

// Ratchet motor (drives the toggle flapper, and the winch one way: see
// toggle.hpp) and the optical sensor that looks at the field toggle. 0 = not
// plugged in yet. TODO: practice
// Positive power on the ratchet motor must be the way its pawls catch; if a
// flip moves the lift instead of the flapper, make RATCHET_MOTOR negative.
inline constexpr std::int8_t RATCHET_MOTOR = 10;
// The ratchet motor's cartridge: 100 red, 200 green (or a 5.5W motor), 600
// blue. Its encoder is how the code knows where the flapper is, and the wrong
// cartridge here makes every flip stop in the wrong place. TODO: check
inline constexpr int RATCHET_MOTOR_RPM = 200;

// liftNextPreset() steps up through these heights, lowest first, in sensor
// degrees above the bottom. It isn't on a button yet. To find one: raise the
// lift with L1 until it lines up with the pin or cone,
// then read "Lift" on the brain screen. The V4 winch is direct drive, so
// heights measured on the early-season robot don't carry over.
inline constexpr double LIFT_PRESETS[] = {300, 600, 900};  // TODO: measure

// Lift heights the autons use, in the same units. TODO: every one of these is
// a placeholder until it's read off the brain screen at practice.
inline constexpr double LIFT_GRAB = 0;             // picking up from the floor or a wall stack
inline constexpr double LIFT_CARRY = 120;          // holding something while driving
inline constexpr double LIFT_ALLIANCE_GOAL = 300;  // claw over a red/blue goal (3.25 in tall)
inline constexpr double LIFT_NEUTRAL_GOAL = 450;   // claw over a black goal (5.8 in tall)
inline constexpr double LIFT_PER_PIECE = 250;      // extra for each piece already on that goal

// How close the PID tuner's test moves have to land. Tighter = more exact, but
// slower to finish.
inline constexpr float DRIVE_EXACT_IN = 0.25f;
inline constexpr float TURN_EXACT_DEG = 0.5f;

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
