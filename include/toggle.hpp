#pragma once

// The toggle flaps. They are turned by the ratchet claw's motor (claw.hpp):
// spinning the ratchet clockwise, the same way as the claw's intake, turns the
// flaps. Opening the claw (counter-clockwise) turns them back.
// There are no sensors on the toggle: nothing sees its colour, and where the
// flaps are comes from the motor's own encoder. The encoder only counts from
// when the program starts, so START THE PROGRAM WITH THE FLAPS PARKED clear of
// everything: that is angle 0. Both functions are in src/sub/claw.cpp.

// Where the flaps are: degrees turned since the program started, + the way
// spinFlaps() turns them. It keeps counting past 360, so 180 is half a turn
// and 360 is back where they started. NAN if the motor doesn't answer.
double flapAngle();
// Spins the flaps (the ratchet, clockwise): 127 is full speed, 0 stops.
void spinFlaps(int power);

// Turns of the motor for one turn of the flaps. TODO: check on the robot
inline constexpr double RATCHET_TURNS_PER_FLAP_TURN = 3;
