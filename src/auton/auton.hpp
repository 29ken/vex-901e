// Autonomous for the V4 robot (roller claw).
//
// Where things are (all in src/auton/):
//   routes.cpp         The routes. Start here: every point a route drives through is in this file.
//   moves.cpp          The moves the routes are built from (grab, score, wall stack, toggle), with
//                      every number you would tune at practice in one block at the top.
//   moves_simple.cpp   Older stop-turn-drive moves. Only Red Left 3, Red Right 2 and Skills use them.
//   practice.cpp       Set-up and test runs (Cal: ..., Test: ...).
//   auton.hpp          This file: the robot's size, where things are on the field, the list of moves.
//
// The driving itself is RW's (include/rw/): driveTo, turnToAngle, turnToPoint, moveToPoint,
// curveCircle, followPath, setPose. The moves here are short lists of those calls plus the
// lift and the claw: the part RW can't know, which is the game.
//
// Coordinates are inches from the field's centre, with the walls at +-70.25. Headings are
// compass style: 0 faces +y, 90 faces +x. Red's side is the left wall (x < 0) and the bottom
// wall (y < 0). Every route is written once, for RED starting on the LEFT wall's toggle. The
// other three starts run that same route (onField() in moves.cpp):
//   Red Right    starts on the bottom wall's toggle: the route mirrored across the diagonal
//                through red's corner, (x, y) -> (y, x), so every turn goes the other way.
//   Blue Left    blue's side is red's turned half a turn about the field's centre: (-x, -y).
//   Blue Right   both.
//
// To try a route in the simulator: sh sim/run-sim.sh "Red Left 4" --start -62.61,-6.78,90
// (README.md has the start for each auton).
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

// A place on the field. Goals and pieces also have a name, for the terminal's messages.
struct Pt {
    double x, y;
    const char* name = "";
};

// The points a route gives a move are RW's Waypoint: {x, y}, or {x, y, 0.6} to pass
// that point no faster than 0.6 of TOP_SPEED. They are written for Red Left.

// ---- The robot (Fusion model "Override Season V4"), inches from the robot's centre ----
// The centre is the middle of the four drive wheels: the point RW tracks.
constexpr double ROBOT_FRONT = 7.14;       // to the front of the frame. The claw's rollers reach 1.28 in further.
constexpr double ROBOT_BACK = 7.64;        // to the back of the frame
constexpr double ROBOT_HALF_WIDTH = 6.14;  // to either side
constexpr double BRACE_TIP_FROM_CENTRE_LINE = 5.77;  // a front brace's tip, to the side: what would touch the wall at a wall stack
// To the centre of the piece the claw is holding. Worked out from the claw's
// model (the piece pulled through to rest behind the rollers), not measured.
// If the real claw holds it pinched between the rollers it is about 7.3.
// TODO: practice. Hold a Cup+Pin in the claw and measure.
constexpr double CLAW_REACH = 6.25;
// Turning on the spot sweeps a circle 9.25 in from the centre: that is how far the
// frame's front corners reach (6.05 across, 7.00 ahead). The back is chamfered and
// reaches 8.52, the rollers 8.51. (The toggle's large flaps reach 10.48, but they
// are 12.6 in up, and the field CAD puts the top of the wall at 12.1 to 12.2 in.)
constexpr double OFF_WALL = 4;             // with its back on a wall, the robot drives this far out before it can turn

// The claw is driven through claw.hpp: clawGrab() has to mean "rollers pulling in,
// and holding what they have", clawRelease() "let go".
constexpr int CLAW_PULL_IN_MS = 100;  // how long the rollers need to pull a piece in once they have it. TODO: practice
constexpr int CLAW_LET_GO_MS = 150;   // how long a piece takes to leave the claw. TODO: practice

// ---- The field, red's side (official field CAD 276-9250-000) ---------------------------
constexpr double WALL = 70.25;

constexpr Pt RED_GOAL_LEFT{-47.09, -23.55, "alliance goal"};
constexpr Pt RED_GOAL_BOTTOM{-23.55, -47.09, "bottom alliance goal"};
constexpr Pt BLACK_GOAL_LEFT{-47.09, 23.55, "left black goal"};      // starts with a yellow pin on it
constexpr Pt BLACK_GOAL_BOTTOM{23.55, -47.09, "bottom black goal"};  // starts with a yellow pin on it

// A goal's base reaches 3.22 in from its centre at its corners, 2.81 at its flats.

// Cup+Pin stacks standing against a wall. Each has a bare cup touching it on
// either side (3.16 in along the wall) and a goal 21.54 in in front of it.
constexpr double STACK_FROM_WALL = 1.62;  // a stack's centre from the wall's face
constexpr Pt STACK_BY_RED_GOAL{-68.63, -23.55, "wall stack by the alliance goal"};
constexpr Pt STACK_BY_BLACK_GOAL{-68.63, 23.55, "wall stack by the left black goal"};
constexpr Pt STACK_BY_BLACK_GOAL_BOTTOM{23.55, -68.63, "wall stack by the bottom black goal"};

// Loose Cup+Pins: a cup with a pin standing in it, 10 in tall.
constexpr Pt YELLOW_BY_MIDFIELD{-23.55, -23.55, "yellow Cup+Pin by the Midfield"};
constexpr Pt YELLOW_BY_CORNER{-47.09, -47.09, "yellow Cup+Pin by the corner"};
// The Cup+Pins on the Midfield's edges, at (-23.55, 0) and (0, -23.55), have
// red and blue pins: on a goal the blue half scores for blue. No route takes them.

// The start: back against the wall at a toggle, on the half of the toggle toward
// red's corner, with the drivetrain's outer side in line with the end of the
// toggle's triangular bar. The bar reaches TOGGLE_BAR_END from the toggle's
// middle (the middle of the wall), so the robot's centre is 6.78 in from it.
// Why there (simulator and CAD, 2026-12-17): a line that is easy to see when
// setting up; both halves of the flapper still land on the bar; the preload is
// on its goal at 1.30 s, as early as any start that keeps the flapper on the bar.
// A start further toward the corner swings the flapper's outer flap over the
// toggle's mount (from 6.99 in), and lining the lift up with the bar's end
// instead (9.87 in, 0.05 s quicker to the preload) leaves that whole half of the
// flapper past the toggle.
constexpr double TOGGLE_BAR_END = 12.92;  // official field CAD: the bar is 25.84 in long
constexpr double START_ALONG_WALL = TOGGLE_BAR_END - ROBOT_HALF_WIDTH;  // 6.78
constexpr Pt START_LEFT_TOGGLE{-WALL + ROBOT_BACK, -START_ALONG_WALL};    // on the left wall, facing 90
constexpr Pt START_BOTTOM_TOGGLE{-START_ALONG_WALL, -WALL + ROBOT_BACK};  // on the bottom wall, facing 0
constexpr Pt BOTTOM_TOGGLE_RIGHT_HALF{6, -WALL + ROBOT_BACK};  // the other half of the bottom toggle (the partner starts on the left half)

// ---- moves.cpp: the moves of Red Left 4, Red Left 5 and Solo AWP -----------------------
// The fastest a path is driven, in/s. RW's path follower needs the drive's
// feedforward measured on the real robot ("Cal: feedforward") before this means anything.
constexpr double TOP_SPEED = 57;

// Sets where the robot is, grips the preload, flips the toggle and starts the lift up to `firstLift`.
void startAtToggle(Pt robotCentre, double heading, double firstLift);
// Picks up a loose Cup+Pin without stopping, then starts the lift up to `nextLift`.
void grabLoosePiece(Pt piece, double nextLift, std::vector<Waypoint> through = {});
// Takes a Cup+Pin stack off a wall, starts the lift up to `nextLift`, and backs out
// round a tight circle, tail first along the wall, until it is `backOutDeg` off square to the wall.
constexpr double BACK_OUT_TO_TURN = 125;     // room to turn on the spot there, and it is nearly facing the goal already
constexpr double BACK_OUT_ALONG_WALL = 90;   // parallel to the wall: for backing on along it onto a toggle
void grabWallStack(Pt stack, double nextLift, std::vector<Waypoint> through = {}, double backOutDeg = BACK_OUT_TO_TURN);
// Curves into a goal, stops with the claw over it and lets go.
void scoreOnGoal(Pt goal, double liftHeight, std::vector<Waypoint> through = {});
// Backs straight off the goal it just scored on, then reverses through the points. Ends still rolling.
void backAway(double inchesStraight, std::vector<Waypoint> thenThrough = {});
// Backs onto a second toggle, square to the wall, and flips it. Works from wherever the robot is.
void backOntoToggleAndFlip(Pt robotCentreAtToggle, double heading);
// Stops dead and holds still for a moment, before a turn in a tight spot.
void stopAndHold();
// Turns on the spot to face a goal or a piece: RW's turnToPoint.
void turnToFace(Pt routePoint);

// Drives one smooth curve from where the robot is through the points: RW's followPath.
constexpr bool FORWARDS = false, BACKWARDS = true;       // which way it drives
constexpr bool KEEP_ROLLING = false, STOP_AT_END = true;  // KEEP_ROLLING: the next line must be another drive
void followPathThrough(const std::vector<Waypoint>& points, bool backwards, bool stopAtEnd, double topSpeed = TOP_SPEED);

// Small things the routes and both move files use.
extern bool blue;                         // true while a blue auton runs the route
extern bool rightSide;                    // true while a right-side auton runs the route
Pt onField(Pt routePoint);                // a route's point, where it is on the field for the start that's running
double onField(double routeHeading);      // the same for a heading
Pt robotOnRoute();                        // where the robot is, in the coordinates the routes are written in
void logStep(const char* what);           // prints how long the step that just finished took
int timeLimitMs(double inches);           // a safety time limit for driving that far: a move ends when it arrives
double distanceTo(Pt fieldPoint);         // from the robot's centre, inches
double degreesApart(double headingA, double headingB);  // 0 to 180
double liftDegreesLeft(double target, double closeEnough);  // how far the lift is from being within closeEnough of target
void waitForLift(double target, double closeEnough, int timeoutMs);
constexpr double LIFT_SPEED_DPS = 1100;            // rough lift speed, degrees a second (1200 with no load). TODO: measure at practice
constexpr double LIFT_CLOSE_ENOUGH_TO_SCORE = 40;  // degrees: within this the robot may drive onto the goal, the lift finishes on the way. TODO: practice
constexpr double LIFT_CLOSE_ENOUGH_TO_GRAB = 10;   // degrees: grabbing needs the claw right down

// ---- moves_simple.cpp: the moves of Red Left 3, Red Right 2 and Skills -----------------
void rollOffWall();                           // after startAtToggle(): drives OFF_WALL out and on into the next move
void simpleGrab(Pt piece, double nextLift);   // turn, drive to a loose Cup+Pin, stop, grab
void simpleScore(Pt goal, double liftHeight); // turn, drive to a goal, let go, back off to where it can turn

// ---- routes.cpp -------------------------------------------------------------------------
void none();
void redLeft3();
void redLeft4();
void redLeft5();
void redSoloAwp();
void redRight2();
void skills();

// ---- practice.cpp -----------------------------------------------------------------------
void calFeedforward();
void calDriveLog();
void testTurn();
void testDrive();

}  // namespace auton
