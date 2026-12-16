// Autonomous routes for the V4 robot.
//
// Coordinates are RW's field-centred inches (the walls are at +-70.25) with
// compass headings (0 = +y, 90 = +x). Every route is written for red. Red's two
// Quadrants are the left one (x < 0, its toggle in the middle of the left wall)
// and the bottom one (y < 0, toggle in the middle of the bottom wall), and red
// stays below the diagonal Autonomous Line (x + y < 0). Blue's Quadrants are
// red's turned 180 degrees about the field centre, so the blue autons run the
// same routes turned that way (see at()); turns stay the same direction.
//
// Goal, wall-stack and loader positions are RW's Override field model
// (sim/sim-engine.cpp). The loose Cup+Pin stacks were measured off an overhead
// match video (youtube.com/shorts/VCsaetCuP-s, mapped onto the field with the
// goals as reference points, about +-3 in) and turned 180 degrees to red's side.
// Robot numbers are from the V4 CAD.
//
// What these routes can't do yet:
//  - Nothing sees the toggle's colour: each toggle gets one flip (flipToggle()),
//    so a route has to know which way the toggle starts.
//  - Every lift height is a placeholder (config.hpp) until practice.
//  - The simulator can't show the wall-stack move properly: it has no robot
//    squaring itself on a wall. It has to be proven on a field.
// Check at practice:
//  - The start: back against the wall at the toggle. A robot may not touch a
//    toggle at the start (<SG1>), and in the CAD the flapper's sprockets sit
//    about 0.07 in in front of it.
//  - The loose Cup+Pin positions (video measurement, +-3 in).
//  - Scoring: in the simulator the claw lands up to ~0.9 in to the side of a
//    goal's centre and ~0.7 in short. The front aligner has to take that.
//
// Try them in the simulator (--start is where each route's setPose puts it):
//   sh sim/run-sim.sh "Red Left 3"   --start -62.61,-6,90
//   sh sim/run-sim.sh "Red Right 2"  --start -6,-62.61,0
//   sh sim/run-sim.sh "Red Left 4"   --start -62.61,-6,90
//   sh sim/run-sim.sh "Red Left 5"   --start -62.61,-6,90
//   sh sim/run-sim.sh "Blue Left 3"  --start 62.61,6,270     (Blue Left 4/5 the same)
//   sh sim/run-sim.sh "Blue Right 2" --start 6,62.61,180
//   sh sim/run-sim.sh "Skills"     --start -62.61,-6,90 --time 60
// Add `--frame 7.14,7.64,6.14` so the wall meets V4's real frame, and
// `--wall stick` or `--wall slide` (default) for a wall that grips a corner
// or lets it slide: the wall stacks in Red Left 4/5 depend on which.
//
// The auton code is split by job (all in src/auton/):
//   auton.hpp      this file: the robot's and field's numbers, and what each file offers the others
//   moves.cpp      how the robot does each kind of move: drive, grab, score, wall stacks, toggles
//   routes.cpp     the routes themselves, the auton list, runAuton()
//   practice.cpp   set-up and test runs (Cal: ..., Test: ...)
#pragma once

#include "autons.hpp"
#include "runlog.hpp"
#include "drivetrain.hpp"
#include "claw.hpp"
#include "mcl.hpp"
#include "config.hpp"
#include "lift.hpp"
#include "toggle.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace auton {

struct Pt {
    double x, y;
};

// ---- V4 robot (CAD "Override Season V4", measured 2026-12-16) ----------------
// Robot centre (the middle of the four drive wheels, where RW tracks) to the
// centre of a pin, cup or goal in the claw: the claw point.
// The roller claw (in the CAD as "V4 Roller Claw (draft from photos)") is two
// upright rollers of 2 in flex wheels on swinging arms. Their axes are 7.42 in
// ahead of the centre and 1.17 in either side of the centre line, the wheels'
// rims 0.34 in apart at rest, and the wheels' fronts 8.42 in ahead: 1.28 in
// ahead of the frame. A piece pulled through the wheels rests behind them
// against both, at 6.25 in for a 0.65 in radius stem (6.05 for 0.8): the old
// claw point, and the centre of the goal aligner's notch, so scoring is
// unchanged. The CAD has no piece in the claw, so this is worked out from the
// wheels, not measured: hold a Cup+Pin in the real claw and measure it from
// the middle of the drive wheels. TODO: practice
constexpr double REACH = 6.25;
constexpr double BACK = 7.64;      // robot centre to the back of the frame
// The front end braces, 7.14 in ahead: the front of the frame. The claw's
// wheels reach a wall 1.28 in before they do.
constexpr double FRONT = 7.14;
constexpr double HALF_WIDTH = 6.14;  // the drive frame's sides
// The back corners are 9.8 in from the centre, so with the back on a wall the
// robot drives this far out before it can turn.
constexpr double OFF_WALL = 4;
// Backs away about this far after scoring: the front corners are 9.42 in from
// the centre, so 6.5 in back (12.75 in from the goal's centre) they clear the
// goal by 0.5 in when turning. Between a goal and a wall see backOffToTurn().
constexpr double BACK_OFF = 6.5;
constexpr double BACK_OFF_VOLTS = 7;
constexpr double FRONT_CORNER = 9.42, BACK_CORNER = 9.8;  // corner distances from the centre (CAD)
constexpr double GOAL_RADIUS = 2.81;
constexpr int SETTLE_MS = 100;  // holding still before a turn in a tight spot
// The routes drive the claw through claw.hpp's clawGrab() and clawRelease(). For
// the roller claw those have to mean: rollers pulling in (and holding what they
// have), and letting it go. The curved routes call clawGrab() well before a
// piece, with nothing in the claw.
constexpr int CLAW_OPEN_MS = 150;  // time for the piece to leave the claw. TODO: practice
constexpr int CLAW_CLOSE_MS = 150; // time for the rollers to pull a wall stack in once they have it. TODO: practice

// ---- Field (red's side) -------------------------------------------------------
constexpr double WALL = 70.25;
constexpr Pt RED_GOAL_LEFT{-47.09, -23.55};    // red goal, left Quadrant (3.25 in tall)
constexpr Pt RED_GOAL_BOTTOM{-23.55, -47.09};  // red goal, bottom Quadrant
constexpr Pt BLACK_GOAL_LEFT{-47.09, 23.55};   // black goal, left Quadrant (5.8 in tall)
// Cup+Pin stacks against the left wall, each with a goal 21.54 in in front of
// it and a bare cup touching it on each side, 3.16 in along the wall (official
// field CAD 276-9250-000, 2026-04-26).
constexpr Pt STACK_BY_RED_GOAL{-68.63, -23.55};
constexpr Pt STACK_BY_BLACK_GOAL{-68.63, 23.55};
// Loose Cup+Pin stacks, measured off the overhead video (+-3 in):
constexpr Pt DIAG_NEAR{-23.4, -25.3};  // yellow pin, on the diagonal by the Midfield corner
constexpr Pt DIAG_FAR{-45.9, -47.6};   // yellow pin, on the diagonal toward the corner
constexpr Pt MID_EDGE{-22.8, -1.9};    // red/blue pin, middle of the Midfield's left edge
constexpr Pt MID_BOTTOM{-2.4, -24.2};  // loose Cup+Pin by the Midfield's bottom edge (off the video, +-3 in)
// The same four stacks in the official field CAD: exact. Red Left 4, Red Left 5
// and Solo AWP use these; Red Left 3, Red Right 2 and Skills still use the
// video's numbers above. Each is a cup (6.58 in tall) with a pin standing in
// it, 10.02 in tall in all.
constexpr Pt YELLOW_NEAR{-23.55, -23.55};  // yellow pin, by the Midfield corner (the video's DIAG_NEAR)
constexpr Pt YELLOW_FAR{-47.09, -47.09};   // yellow pin, toward the corner (DIAG_FAR)
constexpr Pt MID_LEFT{-23.55, 0};          // red/blue pin, Midfield's left edge (MID_EDGE)
constexpr Pt MID_BELOW{0, -23.55};         // red/blue pin, Midfield's bottom edge (MID_BOTTOM)
constexpr Pt BLACK_GOAL_BOTTOM{23.55, -47.09};  // black goal, bottom Quadrant: starts with a yellow pin on it
constexpr Pt STACK_BY_RED_GOAL_BOTTOM{-23.55, -68.63};
constexpr Pt STACK_BY_BLACK_GOAL_BOTTOM{23.55, -68.63};  // on the bottom wall, in front of the bottom black goal

// What the robot drives around: all nine goals, the eight wall stacks and the
// four loaders, in field coordinates (the same set for red and blue), and how
// far the robot's centre has to pass from each: half the robot's width (6.14),
// the thing's radius, and 1.5 in spare. Goal radius 2.81;
// the centre goal's size isn't in the manual's text, so 4.4 is a guess. Stacks
// are cups (1.58), and a loader's 4 x 5 in footprint is treated as a 3.2 in circle.
struct Keepout {
    Pt c;
    double clear;
};
constexpr double GOAL_CLEAR = HALF_WIDTH + 2.81 + 1.5;
constexpr double STACK_CLEAR = HALF_WIDTH + 1.58 + 1.5;
constexpr double LOADER_CLEAR = HALF_WIDTH + 3.2 + 1.5;
constexpr Keepout KEEPOUTS[] = {
    {{0, 0}, HALF_WIDTH + 4.4 + 1.5},
    {{-47.09, -23.55}, GOAL_CLEAR}, {{-47.09, 23.55}, GOAL_CLEAR},
    {{47.09, -23.55}, GOAL_CLEAR},  {{47.09, 23.55}, GOAL_CLEAR},
    {{-23.55, -47.09}, GOAL_CLEAR}, {{-23.55, 47.09}, GOAL_CLEAR},
    {{23.55, -47.09}, GOAL_CLEAR},  {{23.55, 47.09}, GOAL_CLEAR},
    {{-68.7, -23.6}, STACK_CLEAR},  {{-68.7, 23.6}, STACK_CLEAR},
    {{68.7, -23.6}, STACK_CLEAR},   {{68.7, 23.6}, STACK_CLEAR},
    {{-23.6, -68.7}, STACK_CLEAR},  {{-23.6, 68.7}, STACK_CLEAR},
    {{23.6, -68.7}, STACK_CLEAR},   {{23.6, 68.7}, STACK_CLEAR},
    {{-68.5, -58.7}, LOADER_CLEAR}, {{-68.5, 58.7}, LOADER_CLEAR},
    {{68.5, -58.7}, LOADER_CLEAR},  {{68.5, 58.7}, LOADER_CLEAR},
};

// ---- Numbers more than one file uses ---------------------------------------------
constexpr double TURN_FIRST = 60;  // turn on the spot first only past this many degrees; under it the drive curves while moving
constexpr double FINAL_RUN = 6;    // the last stretch into a goal or piece, straight
constexpr double FINAL_VOLTS = 9;
constexpr double FINAL_AIM_DEG = 3;  // re-aim before the last stretch when more off than this
constexpr double EARLY_EXIT = 1;     // moveToPoint stops about this far short: aim this far past
constexpr double DRIVE_IPS = 35;   // rough average speed, to guess whether the lift will be up in time. TODO: practice
constexpr double LIFT_DPS = 1100;  // rough lift speed, degrees per second (200 rpm motors: 1200 with no load). TODO: measure at practice
// Close enough to drive in: the lift finishes the last bit on the way. Scoring
// only needs the piece above the goal; grabbing needs the claw right down.
constexpr double LIFT_NEAR_SCORE = 40;  // winch degrees. TODO: practice
constexpr double LIFT_NEAR_GRAB = 10;
constexpr double GAP_VOLTS = 5;           // backing out to GAP_TURN: at 8 V it went an inch too far
constexpr double LIFT_CLEAR = 2;     // the open claw is clear of a piece it let go this far back. TODO: practice

// A point on a curved leg (see "Curved moves" in moves.cpp): red coordinates, and the
// top speed passing it as a fraction of TOP_IPS.
struct Via {
    double x, y;
    double speed = 1;
};

// ---- moves.cpp: red or blue, small helpers, step timing ---------------------------
extern bool blue;  // the blue autons set this and run the red route
Pt at(Pt p);
double turned(double heading);
int msFor(double inches);
void step(const char* what);
void aimAt(Pt fieldPoint);
void flipToggle();
void driveToField(Pt p, double volts = 12);

// ---- moves.cpp: stop-and-turn moves ----------------------------------------------
void startAtToggle(Pt centre, double heading, double firstLift = LIFT_ALLIANCE_GOAL, bool rollOff = true);
void grab(Pt piece, const char* name, double nextLift = LIFT_CARRY);
void settle();
void score(Pt goal, double liftHeight, const char* name);

// ---- moves.cpp: wall stacks ------------------------------------------------------
extern double wallLineupSkipNext;  // for the next wall stack only
void grabWallStack(Pt stack, double faceWall, int fromSide, const char* name, double nextLift = LIFT_CARRY,
                   std::vector<Via> via = {});

// ---- moves.cpp: curved moves -----------------------------------------------------
extern double TOP_IPS;  // top path speed, in/s
// Faster drive limits for one route, put back when the route ends. TOP_IPS is
// the top path speed and RW's profile_max_accel how hard it speeds up and
// slows down (100 in/s^2 by default). The drive's free speed is about 65 in/s,
// so these are within reach on paper, but nothing above 45 / 100 has been run
// on the robot: check them against the drive log before trusting a route that
// needs them.
struct DriveLimits {
    double top = TOP_IPS, accel = profile_max_accel;
    DriveLimits(double topIps, double accelIps2) {
        TOP_IPS = topIps;
        profile_max_accel = accelIps2;
    }
    ~DriveLimits() {
        TOP_IPS = top;
        profile_max_accel = accel;
    }
};

double curve(const std::vector<Via>& pts, bool reverse, bool stop, double topIps);
void take(Pt piece, const char* name, double nextLift, std::vector<Via> via = {});
void scoreOn(Pt goal, double liftHeight, const char* name, std::vector<Via> via = {});
void backAway(double straight, std::vector<Via> then = {});

// ---- moves.cpp: second toggle ----------------------------------------------------
void flipToggleAt(Pt centre, double heading, std::vector<Via> via = {});

// ---- routes.cpp ------------------------------------------------------------------
void none();
void redLeft();
void redLeft4();
void redLeft5();
void redSoloAwp();
void redRight();
void skills();

// ---- practice.cpp ----------------------------------------------------------------
void calFeedforward();
void calDriveLog();
void testTurn();
void testDrive();

}  // namespace auton
