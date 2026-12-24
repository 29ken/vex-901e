#pragma once

// The toggle flaps and the ratchet motor that turns them (port in config.hpp).
// There are no sensors on the toggle: nothing sees its colour, and where the
// flaps are comes from the ratchet motor's own encoder. The encoder only
// counts from when the program starts, so START THE PROGRAM WITH THE FLAPS
// PARKED clear of everything: that is angle 0.
//
// How the ratchet works (from the CAD):
//  - The ratchet motor turns the flaps, 2 turns of the motor to 1 of the flaps.
//  - The same motor is joined to the lift's winch one way only, by two pawls.
//    Run in reverse the pawls click, so only the flaps turn: spinFlaps() runs
//    it that way.
//  - Run forward the pawls catch, so it helps the two lift motors raise the
//    lift (and the flaps turn with it). The lift does this by itself whenever
//    it goes up: ratchetHelpLift().
//  - When the lift goes down, the winch drags the flaps backward. The motor is
//    left to coast then, so it doesn't fight the lift.
//
// CHECK ON THE ROBOT: hold L2. The flaps should turn and the lift should NOT
// move. If the lift moves instead, make RATCHET_MOTOR negative.

// Zeroes the encoder. Call once from initialize().
void initToggle();

// Where the flaps are: degrees turned since the program started, + the way
// spinFlaps() turns them. It keeps counting past 360, so 180 is half a turn
// and 360 is back where they started. NAN if the motor doesn't answer.
double flapAngle();
// Spins the flaps: 127 is full speed, 0 stops. While they are being spun the
// ratchet motor isn't helping the lift.
void spinFlaps(int power);

// One flip of the toggle the robot is at: spins the flaps on to their next rest
// angle and returns when they are there. Autonomous uses it.
void flipToggle();
// Starts that flip and returns at once; flipToggle() then finishes it. For a robot still backing onto the wall:
// the flaps take about 0.15 s to come round to the toggle.
void flipToggleBegin();
// One flip that returns as soon as the flaps are `degrees` round from where they started (the toggle is over by
// about 130), and finishes in the background: the flaps go on to their rest angle and stop by themselves. For
// a flip the robot drives away from at once. liftTo() waits by itself until flipToggleDone(); R1/R2 don't.
void flipTogglePast(double degrees);
bool flipToggleDone();

// Used by the lift (src/sub/lift.cpp), not by hand: the lift's power right
// now. Going up, the ratchet motor runs forward with it; otherwise it coasts.
void ratchetHelpLift(int liftPower);

// Turns of the ratchet motor for one turn of the flaps: the gearing in the V4 CAD, 36T to 36T, then an 8T sprocket to a
// 16T (teeth counted, 2026-12-22). It was 3, which turned the flaps 1.5 times too far there: a flip went on until the
// other flap pushed the toggle too. TODO: check it on the robot (TODO.md, "Flap angle").
inline constexpr double RATCHET_TURNS_PER_FLAP_TURN = 2;
