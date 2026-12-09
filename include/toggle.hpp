#pragma once

// The ratchet motor and the toggle flapper it turns (V4 CAD). There are no
// sensors on the toggle: no optical sensor to see its colour and no rotation
// sensor on the toggle shaft. A flip is one turn of the flapper, and nothing
// checks which colour the field toggle ends up.
//
// How the ratchet works (from the CAD):
//  - The ratchet motor turns the ratchet axle 1:1. The axle ALWAYS turns the
//    toggle shaft, 3 turns of the axle to 1 of the flapper.
//  - Two pawls on a carrier join the axle to the winch one way only.
//    Motor forward (+): the pawls catch, so it helps the winch lift, and the
//    flapper turns too.
//    Motor reverse (-): the pawls click, so only the flapper turns. Toggles
//    are flipped this way.
//    Lift going down: the winch drags the axle backward, so the flapper turns
//    backward and the ratchet motor is spun by the lift. The motor is left to
//    coast so it doesn't fight the winch motors.
//
// Where the flapper is comes from the ratchet motor's own encoder. The encoder
// only counts from when the program starts, so START THE PROGRAM WITH THE FLAPS
// PARKED clear of everything: that position is the rest angle every flip stops at.
//
// With RATCHET_MOTOR 0 (config.hpp), flipToggle() only waits TOGGLE_FLIP_MS,
// so routes keep their timing.
//
// CHECK ON THE ROBOT (the lift's string isn't in the CAD, so it can't say which
// way the winch turns to lift): raise the lift by hand. The flapper should stay
// still (pawls clicking). Lower it by hand: the flapper should turn. If it's
// the other way round, the pawls are on backwards for this code.
// Then tap R1: the flapper should turn and the lift should NOT move. If the lift
// moves instead, make RATCHET_MOTOR negative.

// Call once from initialize().
void initToggle();

// Turns the flapper one flip (TOGGLE_FLAP_SPACING, to the next rest angle).
// Returns false if the flapper jammed or the motor isn't wired. Blocks until done.
bool flipToggle();
// The same, without waiting (R1). Does nothing if a flip is already going.
void flipToggleAsync();
// R2, called every loop with whether it is held: turns the flapper (the same
// way a flip does, so the lift doesn't move) for as long as it is. Ignored
// while a flip is running.
void toggleManual(bool held);
// Turns the flapper (the flip direction) to its next rest angle. Lowering the
// lift drags the flapper round, so call this if the flaps are left in the way.
void parkToggle();

// Called by the lift's task every loop with the power it is sending the winch
// (+ up). Keeps the ratchet motor out of the lift's way, or helps it lift when
// RATCHET_ASSIST is on.
void ratchetWithLift(int liftPower);

struct ToggleStatus {
    bool motorWired;
    double angle;        // flapper, 0-360 from where it was when the program started
    bool flipping;
};
ToggleStatus toggleStatus();

// With no ratchet motor, or if its encoder can't be read, a flip is this long.
// In the simulator it is always this long. TODO: time a real flip at practice
inline constexpr int TOGGLE_FLIP_MS = 600;

// Turns of the ratchet motor for one turn of the flapper (the axle to toggle
// shaft gearing in the CAD).
inline constexpr double RATCHET_TURNS_PER_FLAP_TURN = 3;

// Degrees the flapper turns between one flap and the next. The back flapper
// in the CAD has a flap on each end of its arm, so 180: half a turn brings the
// next flap round. The side flaps are single (one per side, 360 apart), so a
// side-on flip may need a full turn: TODO check at practice.
inline constexpr double TOGGLE_FLAP_SPACING = 180;
// Starting within this of a rest angle counts as parked: the flip is then one
// spacing. Starting anywhere else, it goes on to the rest angle after next.
inline constexpr double TOGGLE_PARK_TOLERANCE = 15;
// Cuts the power this many degrees before the rest angle; the flapper coasts the rest.
inline constexpr double TOGGLE_STOP_EARLY = 8;
inline constexpr int TOGGLE_FLIP_POWER = 127;
inline constexpr int TOGGLE_FLIP_TIMEOUT_MS = 2000;   // gives up: jammed, or the motor's encoder isn't counting

// true: the ratchet motor also runs forward whenever the lift goes up, adding
// its power. Leave off until the hand check above passes.
inline constexpr bool RATCHET_ASSIST = false;
