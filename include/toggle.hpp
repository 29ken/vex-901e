#pragma once

// The toggle flaps and the ratchet motor that turns them (port in config.hpp).
// There are no sensors on the toggle: nothing sees its colour, and where the
// flaps are comes from the ratchet motor's own encoder. The encoder only
// counts from when the program starts, so START THE PROGRAM WITH THE FLAPS
// PARKED clear of everything: that is angle 0.
//
// How the ratchet works (from the CAD):
//  - The ratchet motor turns the flaps, 3 turns of the motor to 1 of the flaps.
//  - The same motor is joined to the lift's winch one way only, by two pawls.
//    Run in reverse the pawls click, so only the flaps turn: spinFlaps() runs
//    it that way.
//  - When the lift goes down, the winch drags the flaps backward. The motor is
//    left to coast when it isn't spinning, so it doesn't fight the lift.
//
// CHECK ON THE ROBOT: hold R2. The flaps should turn and the lift should NOT
// move. If the lift moves instead, make RATCHET_MOTOR negative.

// Zeroes the encoder. Call once from initialize().
void initToggle();

// Where the flaps are: degrees turned since the program started, + the way
// spinFlaps() turns them. It keeps counting past 360, so 180 is half a turn
// and 360 is back where they started. NAN if the motor doesn't answer.
double flapAngle();
// Spins the flaps: 127 is full speed, 0 stops.
void spinFlaps(int power);

// Turns of the ratchet motor for one turn of the flaps (the gearing in the CAD).
inline constexpr double RATCHET_TURNS_PER_FLAP_TURN = 3;
