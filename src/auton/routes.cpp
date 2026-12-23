// The routes, the auton list, and runAuton().
//
// Every route is written once, for red starting on the left wall's toggle. The
// Red Right, Blue Left and Blue Right autons at the bottom of this file run the
// same routes mirrored and turned (auton.hpp says how), so a number changed in a
// Red Left route changes all four. A route is read top to bottom: each
// line is one move (moves.cpp), and every {x, y} is a point on the field in
// inches from its centre. {x, y, 0.6} passes that point no faster than 0.6 of
// top speed.
//
// Lift heights (config.hpp): LIFT_ALLIANCE_GOAL for a red or blue goal,
// LIFT_NEUTRAL_GOAL for a black one, plus LIFT_PER_PIN for the pin this robot
// has put on an alliance goal and LIFT_PER_CUP_PIN for each Cup+Pin already on the goal. A grab is told the height of the goal the
// piece goes to next, so the lift is on its way up before the robot gets there.
//
// turnToAngle(heading, time limit in ms, true, volts) is RW's turn on the spot. slowedLimit() and
// cappedVolts() change nothing at full speed: they slow it when AUTON_SPEED (config.hpp) is under 1.
//
// After a wall stack the robot can't turn on the spot between the wall and the
// goal: there is 1.44 in to spare there in all. grabWallStack() ends with the
// robot backed out along the wall to where it can (moves.cpp, "Backing out").
#include "auton.hpp"
#ifdef RW_SIM_PROS
#include "rw/auton-selector.h"
#include <cstdio>
#include <cstdlib>
#endif

namespace auton {

// A route's last piece is only started with this much of the period left (timeForAnotherPiece()): fetching and
// placing one takes 3.2 to 3.5 s (3D sim, both kinds). TODO: practice, with a stopwatch
constexpr double LAST_PIECE_S = 3.5;
constexpr double AWP_MIDFIELD_PIECE_S = 4.5;          // Solo AWP: the Midfield piece to the bottom black goal (3D sim: 4.2 to 4.7 s)
constexpr double AWP_LAST_STACK_AND_TOGGLE_S = 5.0;   // Solo AWP: the last wall stack, the bottom toggle and its placement (an estimate: no run has got that far)

void none() {}

// ============================================================================
// Red Left 4: 4 pins.
//   1. preload                          -> red goal
//   2. wall stack by the red goal       -> red goal
//   3. wall stack by the black goal     -> black goal
//   4. yellow Cup+Pin by the Midfield   -> red goal
// 3D simulator (2026-12-22, after its goal contacts were put right), 24 runs: all 4 on their goals in 21, 92 of
// the 96 pins, done at 12.7 s on average and 13.2 s at the latest (57 in/s). Mirrored (Red Right, Blue Left, Blue
// Right; 12 runs each): all 4 in 10, 11 and 11. This is the dependable route.
// It has time to spare, so it spends some on accuracy: before each wall stack it
// stops and turns to face down the run-in, and every leg is a straight line.
// The frame passes no goal closer than 0.8 in.
// Its weak spot is step 3: that wall stack is 46 in from the last goal the robot
// sat on, so each degree the robot is placed off at the start moves it 0.8 in there.
// ============================================================================
void redLeft4() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);

    // 1. Preload: one bend off the wall and into the red goal from the north-west.
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, {{-55.8, -9}});
    backAway(4, {{-52.6, -9.3}});        // reverses to where the run at the wall stack starts
    stopAndHold();
    turnToAngle(onField(210), slowedLimit(900), true, cappedVolts(12));  // faces down the first of that run (without this turn the claw took the cup beside the stack, 2 runs in 3)

    // 2. Wall stack by the red goal. Lined up, the robot drives the run-in straight.
    //    The grab ends backed out along the wall, with room to turn.
    grabWallStack(STACK_BY_RED_GOAL, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
    backAway(8);                         // straight back, far enough off the goal to turn on the spot
    stopAndHold();
    turnToFace({-47.6, 0.6});            // a point on the next wall stack's run-in line, 10 in before its line-up point
    followPathThrough({{-47.6, 0.6}}, FORWARDS, STOP_AT_END);
    stopAndHold();
    turnToAngle(onField(330), slowedLimit(900), true, cappedVolts(12));  // faces down the run-in: 20 in of straight line to settle on before the swing

    // 3. Wall stack by the black goal.
    grabWallStack(STACK_BY_BLACK_GOAL, LIFT_NEUTRAL_GOAL);
    turnToFace(BLACK_GOAL_LEFT);
    scoreOnGoal(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL);
    backAway(8);  // 8 in back: a turn there clears the goal by 2.6 in and the wall by 1.9
    stopAndHold();
    if (!timeForAnotherPiece(LAST_PIECE_S, "the Cup+Pin by the Midfield")) return;  // (3D sim: about 5 s are left here)
    turnToFace(YELLOW_BY_MIDFIELD);

    // 4. Yellow Cup+Pin by the Midfield, then straight west to the red goal.
    grabLoosePiece({-23.0, -23.2, "yellow Cup+Pin by the Midfield"}, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN + LIFT_PER_CUP_PIN);
    stopAndHold();
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN + LIFT_PER_CUP_PIN);
    backAway(2);  // the open claw clear of the piece it left
}

// ============================================================================
// Red Left 5: 5 pins (Ken's order from the route labeler, 2026-11-25).
//   1. preload                          -> red goal
//   2. wall stack by the red goal       -> red goal
//   3. yellow Cup+Pin by the corner     -> red goal
//   4. yellow Cup+Pin by the Midfield   -> black goal
//   5. wall stack by the black goal     -> black goal
// 3D simulator (2026-12-22, after its goal contacts were put right), 24 runs: the first 4 on their goals in 22
// (92 pins), done at 12.5 s on average. The FIFTH DOES NOT FIT: met gently enough not to hook the robot on a
// goal, five pieces take 15.7 to 16.2 s, and the fifth was still in the claw when the period ended. So step 5
// only starts with LAST_PIECE_S left on the clock (it never did in these 24 runs, and did in 2 of 36 mirrored
// ones); otherwise the robot backs clear of the goal and stops. A faster real robot gets its fifth.
// It spends time on accuracy: before each wall stack
// it stops and turns to face down the run-in. The frame passes no goal closer than 0.95 in.
// It keeps out of the bottom quadrant, where the partner works, except by a few
// inches at the Midfield Cup+Pin (step 4).
// ============================================================================
void redLeft5() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);

    // 1. Preload: one bend off the wall and into the red goal from the north-west.
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, {{-55.8, -9}});
    backAway(4, {{-52.6, -9.3}});        // reverses to where the run at the wall stack starts
    stopAndHold();
    turnToAngle(onField(210), slowedLimit(900), true, cappedVolts(12));  // faces down the first of that run (without this turn the claw took the cup beside the stack, 2 runs in 3)

    // 2. Wall stack by the red goal. Lined up, the robot drives the run-in straight.
    //    The grab ends backed out along the wall, with room to turn.
    grabWallStack(STACK_BY_RED_GOAL, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
    backAway(8);                         // straight back, far enough off the goal to turn on the spot
    stopAndHold();
    turnToFace({-48, -10});              // north-east, to pass the goal on its field side

    // 3. Yellow Cup+Pin by the corner: round the goal on its field side, 12 in from its centre (the frame clears
    //    it by 3 in), and on to the piece from the north-east. Not down the lane between the goal and the wall,
    //    12 in shorter: pulling the wall stack out tips the cup beside it, which rolls into that lane (3D
    //    simulator, 3 runs in 3), and the robot jams on it or picks it up instead.
    // Taken at 0.55 of top speed: at full speed the robot slid 3 in outward on this bend (omni wheels; the
    // odometry can't see it), brushed the Midfield Cup+Pin 8 runs in 12 and reached the corner piece 2 in off.
    // (-48, -10) first: a reverse off the goal that pivoted left the straight line to (-40, -13) 8.3 in from
    // the goal's centre, and the frame needs 9.2.
    Waypoint pastGoal{-38, -25, 0.55};
    grabLoosePiece(YELLOW_BY_CORNER, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN + LIFT_PER_CUP_PIN, {{-48, -10}, {-40, -13}, pastGoal});  // then 25 in of straight line at the piece
    stopAndHold();
    turnToFace(RED_GOAL_LEFT);     // the goal is straight north of the piece
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN + LIFT_PER_CUP_PIN);
    // The Midfield Cup+Pin stands at (-23.55, -23.55), on the line between our quadrant
    // and the bottom one, where the partner works. So: back off only as far as it takes
    // to turn, turn sharply, and go straight at the piece. In the simulator the frame
    // goes at most 5.8 in over that line before the pickup and 7.6 in while it turns
    // after it (reversing round through the bottom quadrant took it 30.5 in over).
    // It aims 0.9 in to the piece's left, our side. Find the aim again on the field.
    Pt midfieldAim{-24.0, -22.8, "yellow Cup+Pin by the Midfield"};
    backAway(8);               // straight back off the goal. It stops about 8 in back, 13.9 in from the goal's centre: a turn on the spot needs 12.5
    stopAndHold();
    turnToFace(midfieldAim);   // about 110 degrees to the right

    // 4. Yellow Cup+Pin by the Midfield, then north to the black goal.
    grabLoosePiece(midfieldAim, LIFT_NEUTRAL_GOAL);
    stopAndHold();             // it goes through the piece at about 40 in/s: curving on without a stop took it 9 in into the Midfield, 4.8 with it
    // Straight at the black goal from here (heading about 336). A path bent round to seat at 21 degrees ended
    // at 43 instead (the bends are taken at 40 in/s), and the reverse to the wall stack from there ran 7 in wide.
    turnToFace(BLACK_GOAL_LEFT);
    scoreOnGoal(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL);

    // 5. Wall stack by the black goal, if the clock allows: it takes 3.2 to 3.5 s from here (3D sim), and the
    //    four before it are done with 3.0 to 3.5 s left. Started too late, it is in the claw over the goal when
    //    the period ends. Left out, the robot backs clear of the goal and stops.
    if (!timeForAnotherPiece(LAST_PIECE_S, "the wall stack by the black goal")) {
        backAway(8);
        stopAndHold();
        return;
    }
    // Straight back from that seat crosses the line of the run at the wall stack about 11 in out: a short
    // turn there, then straight in.
    backOntoWallStackRun(STACK_BY_BLACK_GOAL);

    grabWallStack(STACK_BY_BLACK_GOAL, LIFT_NEUTRAL_GOAL + LIFT_PER_CUP_PIN);
    turnToFace(BLACK_GOAL_LEFT);
    scoreOnGoal(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL + LIFT_PER_CUP_PIN);
    backAway(2);  // the open claw clear of the piece it left
}

// ============================================================================
// Red Solo AWP: the Autonomous Win Point at a Signature event with no help from
// the partner. Both toggles and five yellow or red pieces, in the order team
// 11111Y's robot scores them (their match video, 2026-12-08). Nothing it places
// scores for blue.
//   1. preload                               -> red goal
//   2. wall stack by the red goal            -> red goal
//   3. wall stack by the left black goal     -> left black goal
//   4. yellow Cup+Pin by the Midfield        -> bottom black goal
//   5. wall stack by the bottom black goal   -> bottom black goal
//   and the bottom toggle, flipped between picking that last stack up and
//   placing it (11111Y's robot places it first and flips the toggle last).
//
// What counts (game manual v2.2, <SC3> and <SC8>): one half for every pin on a
// goal. A Signature event asks for 7 halves, on 3 goals with 2 or more each:
//     red goal            2   preload, wall stack
//     left black goal     2   the yellow pin it starts with, wall stack
//     bottom black goal   3   the yellow pin it starts with, Cup+Pin, wall stack
// The yellow halves on the bottom black goal count because this robot flips the
// bottom toggle. The partner only has to end off the wall, and keep out of the
// right half of the bottom quadrant from about 9 s on.
//
// DOES NOT EARN THE AWP in the 3D simulator (2026-12-22, 6 runs): 2 to 4 of the 5 pieces go on (21 pins in 6
// runs), the fourth at 13.4 s at the earliest, and the last wall stack, the bottom toggle and its placement need
// about 5 s more: the whole plan takes about 18 s at this robot's speeds. The route stops cleanly when the
// clock says the next part cannot finish (timeForAnotherPiece()). Without the bottom toggle the yellow halves on
// the bottom black goal do not count, so this is 4 to 6 halves, not 7. It needs a shorter plan or a partner.
// ============================================================================
void redSoloAwp() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);

    // 1. Preload onto the red goal.
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, {{-55.8, -9}});
    backAway(4, {{-52.6, -9.3}});  // reverses to where the run at the wall stack starts
    stopAndHold();
    turnToAngle(onField(210), slowedLimit(900), true, cappedVolts(12));  // faces down the first of that run (as Red Left 5: without it the claw took the cup beside the stack)

    // 2. Wall stack by the red goal, onto the red goal.
    grabWallStack(STACK_BY_RED_GOAL, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
    backAway(6.5);                 // far enough off the goal to turn on the spot
    stopAndHold();
    turnToFace({-50.1, 3.8});      // north, at a point on the line the next wall stack is run in on

    // 3. Wall stack by the left black goal, onto the left black goal.
    grabWallStack(STACK_BY_BLACK_GOAL, LIFT_NEUTRAL_GOAL, {{-50.1, 3.8}});
    turnToFace(BLACK_GOAL_LEFT);
    scoreOnGoal(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL);
    backAway(8);  // 8 in back: a turn there clears the goal by 2.6 in and the wall by 1.9
    stopAndHold();
    if (!timeForAnotherPiece(AWP_MIDFIELD_PIECE_S, "the Cup+Pin by the Midfield")) return;
    turnToFace(YELLOW_BY_MIDFIELD);

    // 4. Yellow Cup+Pin by the Midfield, picked up rolling, onto the bottom black goal from the west.
    //    The piece stands at (-23.55, -23.55); aimed 0.7 in north-east of it, the simulator's robot meets it dead centre.
    grabLoosePiece({-23.0, -23.1, "yellow Cup+Pin by the Midfield"}, LIFT_NEUTRAL_GOAL);
    scoreOnGoal(BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL, {{-6, -44}, {10, -50.7}});
    backAway(4, {{9.1, -50.9}});   // ends where the run-in to the wall stack starts
    if (!timeForAnotherPiece(AWP_LAST_STACK_AND_TOGGLE_S, "the last wall stack and the bottom toggle")) {
        stopAndHold();
        return;
    }

    // 5. Wall stack by the bottom black goal. It backs out tail first along the wall, toward the toggle...
    grabWallStack(STACK_BY_BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL + LIFT_PER_CUP_PIN, {}, BACK_OUT_ALONG_WALL);

    // 6. ...and carries on back onto the bottom toggle, still holding the stack, and flips it.
    backOntoToggleAndFlip(BOTTOM_TOGGLE_RIGHT_HALF, 0);

    // 7. Off the wall and onto the bottom black goal: the preload's bend again.
    scoreOnGoal(BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL + LIFT_PER_CUP_PIN, {{9, -55.8}});
    backAway(2);  // the open claw clear of the piece it left
}

// ============================================================================
// Red Left 3, Red Right 2 and Skills: the older stop-turn-drive routes
// (moves_simple.cpp). They were written for the piston claw and still use where
// the overhead video showed these two pieces (within 3 in), not the field CAD.
// ============================================================================
constexpr Pt VIDEO_YELLOW_BY_CORNER{-45.9, -47.6, "yellow Cup+Pin by the corner"};
constexpr Pt VIDEO_YELLOW_BY_MIDFIELD{-23.4, -25.3, "yellow Cup+Pin by the Midfield"};

// Left Quadrant: toggle, preload and the corner Cup+Pin on the red goal, the
// Midfield Cup+Pin on the black goal.
void redLeft3() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);
    rollOffWall();
    simpleScore(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL);
    simpleGrab(VIDEO_YELLOW_BY_CORNER, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
    simpleScore(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
    simpleGrab(VIDEO_YELLOW_BY_MIDFIELD, LIFT_NEUTRAL_GOAL);
    simpleScore(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL);
}

// Bottom Quadrant: toggle, preload and the corner Cup+Pin on the bottom red goal.
void redRight2() {
    startAtToggle(START_BOTTOM_TOGGLE, 0, LIFT_ALLIANCE_GOAL);
    rollOffWall();
    simpleScore(RED_GOAL_BOTTOM, LIFT_ALLIANCE_GOAL);
    simpleGrab(VIDEO_YELLOW_BY_CORNER, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
    simpleScore(RED_GOAL_BOTTOM, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN);
}

// Both red toggles plus Red Left 3's scoring. Only the start is planned: the rest
// of the minute needs the loaders, which aren't planned.
void skills() {
    redLeft3();
    // Back into the bottom wall at its toggle: drive to a point 12 in in front of
    // it, face away from the wall, back in slowly, flip, drive off.
    Pt inFront = onField({START_BOTTOM_TOGGLE.x, START_BOTTOM_TOGGLE.y + 12});
    turnToFaceSettled(inFront);
    moveToPoint(inFront.x, inFront.y, 1, timeLimitMs(distanceTo(inFront)), true, cappedVolts(12));
    turnToAngle(onField(0), slowedLimit(1000), true, cappedVolts(12));
    logStep("to the bottom toggle");
    Pt intoWall = onField({START_BOTTOM_TOGGLE.x, START_BOTTOM_TOGGLE.y + 0.5});
    moveToPoint(intoWall.x, intoWall.y, -1, timeLimitMs(12), true, cappedVolts(6));
    flipToggle();
    logStep("toggle");
    driveTo(OFF_WALL, timeLimitMs(OFF_WALL), true, cappedVolts(12));
    logStep("off the wall");
}

// ============================================================================
// The other three starts: the Red Left routes above, mirrored and turned.
//   Right: starts on the bottom wall's toggle, facing 0. Everything is mirrored
//          across the diagonal through red's corner: the "left black goal"
//          becomes the bottom black goal, and Solo AWP ends on the left wall's
//          toggle (its upper half).
//   Blue:  the same, from blue's side of the field.
// ============================================================================
void redRight4() { rightSide = true; redLeft4(); }
void redRight5() { rightSide = true; redLeft5(); }
void redRightSoloAwp() { rightSide = true; redSoloAwp(); }

void blueLeft4() { blue = true; redLeft4(); }
void blueLeft5() { blue = true; redLeft5(); }
void blueSoloAwp() { blue = true; redSoloAwp(); }

void blueRight4() { blue = true; rightSide = true; redLeft4(); }
void blueRight5() { blue = true; rightSide = true; redLeft5(); }
void blueRightSoloAwp() { blue = true; rightSide = true; redSoloAwp(); }

// The older routes' blue twins.
void blueLeft3() { blue = true; redLeft3(); }
void blueRight2() { blue = true; redRight2(); }

}  // namespace auton

using namespace auton;

// The brain screen's selector lists these in order; runAuton() runs the one picked.
// The number in a name is how many pins that auton puts on goals.
const Auton autons[] = {
    {"None", none},
    {"Red Left 4", redLeft4},
    {"Red Left 5", redLeft5},
    {"Red Solo AWP", redSoloAwp},  // starts on the left
    {"Red Right 4", redRight4},
    {"Red Right 5", redRight5},
    {"Red Right AWP", redRightSoloAwp},
    {"Blue Left 4", blueLeft4},
    {"Blue Left 5", blueLeft5},
    {"Blue Solo AWP", blueSoloAwp},  // starts on the left
    {"Blue Right 4", blueRight4},
    {"Blue Right 5", blueRight5},
    {"Blue Right AWP", blueRightSoloAwp},  // the controller's screen shows 13 letters of a name: "Blue Right AW"
    // The older routes (moves_simple.cpp).
    {"Red Left 3", redLeft3},
    {"Red Right 2", redRight2},
    {"Blue Left 3", blueLeft3},
    {"Blue Right 2", blueRight2},
    {"Skills", skills},
#ifndef RW_SIM_PROS
    // Practice set-up runs, not match autons (the simulator's list has no room for them).
    {"Cal: feedforward", calFeedforward},
    {"Cal: drive log", calDriveLog},
    {"Test: turn", testTurn},
    {"Test: drive", testDrive},
#endif
};
const int autonCount = sizeof(autons) / sizeof(autons[0]);
int selectedAuton = 0;

void runAuton() {
    blue = false;       // Red Left unless the auton says otherwise
    rightSide = false;

    // Hold so the robot stops dead at the end of each move instead of rolling on.
    stopChassis(pros::MotorBrake::hold);
    setPose(0, 0, 0);  // autons can override this
    static const double fullAccel = profile_max_accel;  // rw-config.cpp's
    profile_max_accel = fullAccel * AUTON_SPEED;         // gentler too, so the wheels slip less
    if (AUTON_SPEED < 1) say("Auton slowed to %.0f%% (AUTON_SPEED)\n", AUTON_SPEED * 100);
#ifdef RW_SIM_PROS
    // In the simulator, RW's auton list picks (see registerSimAutons() below).
    runLogStart("simulator run");  // only writes if RUN_LOG_DIR is set
    runSelectedAuton();
#else
    // Every run is saved to the SD card, if there is one (runlog.hpp). Not the
    // set-up runs: "Cal: drive log" writes its own file.
    bool logged = std::strncmp(autons[selectedAuton].name, "Cal:", 4) != 0 && std::strcmp(autons[selectedAuton].name, "None") != 0;
    if (logged) runLogStart(autons[selectedAuton].name);
    autons[selectedAuton].run();
#endif
    // Routes can end still rolling, which leaves the motors running: stop.
    mclEnable(false);
    driveChassis(0, 0);
    stopChassis(pros::MotorBrake::hold);
    runLogStop();
}

#ifdef RW_SIM_PROS
// Simulator only. sh sim/run-sim.sh runs autons by name, e.g.
//   sh sim/run-sim.sh "Red Left 4" --start -62.61,-4.86,90
// --start is where the simulated robot really is. Give the auton's own
// setPose(), or the simulator treats the auton's coordinates as relative and
// the walls won't be where it thinks. The replay is written to sim/out/.
// RW's list holds 12, and there are 17 autons. It gets the twelve roller-claw
// ones. To simulate an older route instead, set OLDER_ROUTES:
//   OLDER_ROUTES=1 sh sim/run-sim.sh "Red Left 3" --start -62.61,-4.86,90
// Wall stack bench (simulator only, WS_BENCH=1): the robot starts where --start puts it (give the same pose in
// WS_POSE=x,y,heading), lift down and rollers pulling in, drives WS_IN inches straight ahead at WS_V volts, lifts and
// backs out. The run's report says whether the claw took the stack.
static void wallStackBench() {
    double x = 0, y = 0, h = 0, in = 4, v = 4;
    if (const char* p = std::getenv("WS_POSE")) std::sscanf(p, "%lf,%lf,%lf", &x, &y, &h);
    if (const char* p = std::getenv("WS_IN")) in = std::atof(p);
    if (const char* p = std::getenv("WS_V")) v = std::atof(p);
    double lift = std::getenv("WS_LIFT") ? std::atof(std::getenv("WS_LIFT")) : LIFT_GRAB;
    bool openFirst = std::getenv("WS_OPEN") != nullptr;
    setPose(x, y, h);
    liftTo(lift);
    if (openFirst) clawRelease(); else clawGrab();
    pros::delay(400);
    if (const char* t = std::getenv("WS_TURN")) {  // turn on the spot to this heading first
        turnToAngle(std::atof(t), 1000, true, 12);
        if (const char* p = std::getenv("WS_AIM")) {  // then face this point (x,y)
            double ax = 0, ay = 0;
            std::sscanf(p, "%lf,%lf", &ax, &ay);
            turnToPoint(ax, ay, 1, 600);
        }
    }
    if (std::getenv("WS_PULL")) clawPullIn(std::atoi(std::getenv("WS_PULL")));
    driveTo(in, 1500, true, v);
    double pv = std::getenv("WS_PV") ? std::atof(std::getenv("WS_PV")) : v * 0.5;
    int pms = std::getenv("WS_PMS") ? std::atoi(std::getenv("WS_PMS")) : 300;
    double wig = std::getenv("WS_WIG") ? std::atof(std::getenv("WS_WIG")) : 0;
    int wigMs = std::getenv("WS_WIGMS") ? std::atoi(std::getenv("WS_WIGMS")) : 100;
    if (openFirst) clawGrab();
    for (int t = 0, k = 0; t < pms; t += wigMs, k++) {
        double d = (k % 2 ? -wig : wig);
        driveChassis(pv + d, pv - d);
        pros::delay(wigMs);
    }
    driveChassis(0, 0);
    if (const char* p = std::getenv("WS_BACK")) {  // drags the stack back out of the row, lift still down
        double bv = std::getenv("WS_BV") ? std::atof(std::getenv("WS_BV")) : 4;
        driveTo(-std::atof(p), 1200, true, bv);
        driveChassis(0, 0);
    }
    pros::delay(std::getenv("WS_SETTLE") ? std::atoi(std::getenv("WS_SETTLE")) : CLAW_PULL_IN_MS);
    say("bench: claw %s\n", clawHasPiece() ? "has it" : "empty");
    liftTo(LIFT_ALLIANCE_GOAL);
    pros::delay(700);
    driveTo(-8, 1500, true, 6);
    pros::delay(500);
    if (std::getenv("WS_DROP")) {  // opens the claw there: the stack should drop straight down
        clawRelease();
        pros::delay(800);
        driveTo(-6, 1200, true, 6);
        pros::delay(300);
    }
}

// Placement bench (simulator only, PL_BENCH=1): the robot starts 14 in east of the loose Cup+Pin at (-23.55, 23.55)
// facing west (give --start and PL_POSE that pose, moved sideways to place it off centre), picks it up, lifts to PL_LIFT degrees,
// drives on to the left black goal (which carries a pin) stopping PL_LONG in short of having the claw over its
// centre, sets down PL_DOWN degrees, lets go and backs off. The run's report says whether the pin ended on the goal.
static void placeBench() {
    auto num = [](const char* name, double otherwise) { const char* v = std::getenv(name); return v ? std::atof(v) : otherwise; };
    double x = 0, y = 0, h = 0;
    if (const char* p = std::getenv("PL_POSE")) std::sscanf(p, "%lf,%lf,%lf", &x, &y, &h);
    double lift = num("PL_LIFT", LIFT_NEUTRAL_GOAL), down = num("PL_DOWN", 90), volts = num("PL_V", 5);
    setPose(x, y, h);
    liftTo(LIFT_GRAB);
    clawGrab();
    pros::delay(300);
    driveTo(14 - CLAW_REACH + 1, 2000, true, 4);
    for (int waited = 0; waited < 600 && !clawHasPiece(); waited += 10) pros::delay(10);
    liftTo(lift);
    pros::delay(1000);
    driveTo(num("PL_CARRY", 32.29) - num("PL_LONG", 0), 3500, true, volts);
    pros::delay(250);
    liftTo(lift - down);
    pros::delay(num("PL_DOWN_MS", 250));
    clawRelease();
    pros::delay(400);
    driveTo(-8, 1500, true, 5);
    pros::delay(400);
}

void registerSimAutons() {
    if (std::getenv("WS_BENCH")) { addAuton("WS Bench", wallStackBench); return; }
    if (std::getenv("PL_BENCH")) { addAuton("PL Bench", placeBench); return; }
    bool wantOlder = std::getenv("OLDER_ROUTES") != nullptr;
    for (int i = 1; i < autonCount; i++) {  // leaves out "None" (index 0)
        void (*run)() = autons[i].run;
        bool isOlder = run == redLeft3 || run == redRight2 || run == blueLeft3 || run == blueRight2 || run == skills;
        if (isOlder == wantOlder) addAuton(autons[i].name, run);
    }
}
#endif
