// The routes, the auton list, and runAuton().
//
// Every route is written for red; the blue autons run the same routes turned
// half a turn about the field's centre. A route is read top to bottom: each
// line is one move (moves.cpp), and every {x, y} is a point on the field in
// inches from its centre. {x, y, 0.6} passes that point no faster than 0.6 of
// top speed.
//
// Lift heights (config.hpp): LIFT_ALLIANCE_GOAL for a red or blue goal,
// LIFT_NEUTRAL_GOAL for a black one, plus LIFT_PER_PIECE for each piece this
// robot has already put on that goal. A grab is told the height of the goal the
// piece goes to next, so the lift is on its way up before the robot gets there.
//
// turnToAngle(heading, time limit in ms) is RW's turn on the spot.
//
// After a wall stack the robot can't turn on the spot between the wall and the
// goal: there is 1.44 in to spare there in all. grabWallStack() ends with the
// robot backed out along the wall to where it can (moves.cpp, "Backing out").
#include "auton.hpp"
#ifdef RW_SIM_PROS
#include "rw/auton-selector.h"
#endif

namespace auton {

void none() {}

// ============================================================================
// Red Left 4: 4 pins.
//   1. preload                          -> red goal
//   2. wall stack by the red goal       -> red goal
//   3. wall stack by the black goal     -> black goal
//   4. yellow Cup+Pin by the Midfield   -> red goal
// Simulator, roller claw, 20 runs: all 4 on their goals, ends 13.65 to 13.7 s.
// ============================================================================
void redLeft4() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);

    // 1. Preload: one bend off the wall and into the red goal from the north-west.
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, {{-55.8, -9}});
    backAway(4, {{-50.9, -9.1}});  // ends where the run-in to the wall stack starts

    // 2. Wall stack by the red goal. The grab ends backed out along the wall, with room to turn.
    grabWallStack(STACK_BY_RED_GOAL, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    backAway(4, {{-46.5, -5.5}});  // reverse north-east, onto the line the next wall stack is run in on
    stopAndHold();
    turnToAngle(forAlliance(330), 900);  // face down that line

    // 3. Wall stack by the black goal.
    grabWallStack(STACK_BY_BLACK_GOAL, LIFT_NEUTRAL_GOAL);
    turnToFace(BLACK_GOAL_LEFT);
    scoreOnGoal(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL);
    backAway(8);  // 8 in back: a turn there clears the goal by 2.6 in and the wall by 1.9
    stopAndHold();
    turnToFace(YELLOW_BY_MIDFIELD);

    // 4. Yellow Cup+Pin by the Midfield, then round a right-hand loop into the red
    //    goal from the south-east. The piece stands at (-23.55, -23.55); after this
    //    many turns the simulator's robot runs about an inch to the right of where
    //    it thinks it is, so it aims 1 in to the piece's left. Find the aim again on the field.
    grabLoosePiece({-22.8, -22.9, "yellow Cup+Pin by the Midfield"}, LIFT_ALLIANCE_GOAL + 2 * LIFT_PER_PIECE);
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + 2 * LIFT_PER_PIECE, {{-25.5, -33.5}, {-31.8, -37.2}, {-37.8, -34.8}});
}

// ============================================================================
// Red Left 5: 5 pins (Ken's order from the route labeler, 2026-11-25).
//   1. preload                          -> red goal
//   2. wall stack by the red goal       -> red goal
//   3. yellow Cup+Pin by the corner     -> red goal
//   4. yellow Cup+Pin by the Midfield   -> black goal
//   5. wall stack by the black goal     -> black goal
// Simulator, roller claw, 20 runs: all 5 on their goals, ends 14.7 to 14.75 s.
// That is 0.25 s inside the 15 s: the tightest of the three.
// ============================================================================
void redLeft5() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);

    // 1. Preload: one bend off the wall and into the red goal from the north-west.
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, {{-55.8, -9}});
    backAway(4, {{-50.9, -9.1}});  // ends where the run-in to the wall stack starts

    // 2. Wall stack by the red goal. The grab ends backed out along the wall, with room to turn.
    grabWallStack(STACK_BY_RED_GOAL, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    backAway(4, {{-57.5, -13}});  // reverse north-west then north, so the nose swings round to the south

    // 3. Yellow Cup+Pin by the corner: south down the lane between the goal and the
    //    wall (the robot is 12.3 in wide and the lane 19.9), then left to the piece.
    grabLoosePiece(YELLOW_BY_CORNER, LIFT_ALLIANCE_GOAL + 2 * LIFT_PER_PIECE, {{-58.5, -26}});
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + 2 * LIFT_PER_PIECE, {{-42, -48}, {-36, -41}, {-37, -35}});
    backAway(4, {{-29, -33.4, 0.8}, {-17.3, -37.9, 0.7}, {-14.6, -43.3}});  // reverses east, past the bottom red goal

    // 4. Yellow Cup+Pin by the Midfield, then north to the black goal.
    grabLoosePiece(YELLOW_BY_MIDFIELD, LIFT_NEUTRAL_GOAL, {{-17.3, -37.9}});
    scoreOnGoal(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL, {{-45, -5}, {-50.9, 6.5, 0.6}});
    backAway(4, {{-50.8, 7.5}});  // where the run-in to the wall stack starts. 1.6 in nearer the goal and the nose's corner passes it only 0.2 in clear

    // 5. Wall stack by the black goal.
    grabWallStack(STACK_BY_BLACK_GOAL, LIFT_NEUTRAL_GOAL + LIFT_PER_PIECE);
    turnToFace(BLACK_GOAL_LEFT);
    scoreOnGoal(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL + LIFT_PER_PIECE);
}

// ============================================================================
// Red Solo AWP: the Autonomous Win Point at a Signature event. Yellow pieces
// only, so nothing it places scores for blue.
//   1. preload                          -> red goal
//   2. wall stack by the red goal       -> red goal
//   3. wall stack by the black goal     -> left black goal
//   4. yellow Cup+Pin by the Midfield   -> bottom black goal
// Steps 1 to 3 are Red Left 4's.
//
// What counts (game manual v2.2, <SC3> and <SC8>): a pin half counts when it
// can be seen, which means not down inside a goal and not inside the gray half
// of a cup. That works out to one half for every pin on a goal. A Signature
// event asks for 7 halves, on 3 goals with 2 or more each:
//     red goal            2   preload, wall stack
//     left black goal     2   the yellow pin it starts with, wall stack
//     bottom black goal   2   the yellow pin it starts with, Cup+Pin
//     bottom red goal     1   the PARTNER's preload
// That is exactly 7, so the partner has to do its part:
//   - flip the bottom toggle to our colour (yellow halves on the bottom goals
//     count only then), and end off it;
//   - put its preload on the bottom red goal;
//   - end off the wall, and keep away from the bottom black goal.
// If the partner only flips the toggle, this is 6 halves on 3 goals: the win
// point at an ordinary event, not at a Signature event.
// Simulator, roller claw, 20 runs: all 4 on their goals, ends 13.8 s.
// ============================================================================
void redSoloAwp() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);

    // 1. Preload: one bend off the wall and into the red goal from the north-west.
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, {{-55.8, -9}});
    backAway(4, {{-50.9, -9.1}});  // ends where the run-in to the wall stack starts

    // 2. Wall stack by the red goal. The grab ends backed out along the wall, with room to turn.
    grabWallStack(STACK_BY_RED_GOAL, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    backAway(4, {{-46.5, -5.5}});  // reverse north-east, onto the line the next wall stack is run in on
    stopAndHold();
    turnToAngle(forAlliance(330), 900);  // face down that line

    // 3. Wall stack by the black goal.
    grabWallStack(STACK_BY_BLACK_GOAL, LIFT_NEUTRAL_GOAL);
    turnToFace(BLACK_GOAL_LEFT);
    scoreOnGoal(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL);
    backAway(8);  // 8 in back: a turn there clears the goal by 2.6 in and the wall by 1.9
    stopAndHold();
    turnToFace(YELLOW_BY_MIDFIELD);

    // 4. Yellow Cup+Pin by the Midfield, picked up on the way south-east and
    //    carried on to the bottom black goal. The piece stands at (-23.55, -23.55);
    //    the simulator's robot runs about an inch to the right of where it thinks
    //    it is by then, so it aims 1.6 in to the piece's left. Find the aim again on the field.
    grabLoosePiece({-22.3, -22.4, "yellow Cup+Pin by the Midfield"}, LIFT_NEUTRAL_GOAL);
    scoreOnGoal(BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL, {{2, -36}});  // through (2, -36): passes the red-and-blue Cup+Pin on the Midfield's bottom edge 3 in clear
}

// ============================================================================
// Red Solo Full: DRAFT, too slow. 11111Y's order (video of 2026-12-08): both toggles and five pieces.
//   1. preload -> red goal            2. wall stack by the red goal -> red goal
//   3. wall stack by the black goal -> left black goal
//   4. yellow Cup+Pin by the Midfield -> bottom black goal
//   5. wall stack by the bottom black goal -> bottom black goal    6. bottom toggle
// Counts 2 + 2 + 3 = 7 pin halves on 3 goals with no help from the partner.
// Simulator, one run: all 5 on their goals, but the toggle flips at 19.8 s (18.3 s at
// 60 in/s and 250 in/s^2). 11111Y's robot does it in about 14.75 s. Red only.
// ============================================================================
void redSoloFull() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);

    // 1. Preload onto the red goal.
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, {{-55.8, -9}});
    backAway(4, {{-50.9, -9.1}});  // ends where the run-in to the wall stack starts

    // 2. Wall stack by the red goal, onto the red goal.
    grabWallStack(STACK_BY_RED_GOAL, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    backAway(6.5);                 // far enough off the goal to turn on the spot
    stopAndHold();
    turnToFace({-50.1, 3.8});      // north, at a point on the line the next wall stack is run in on

    // 3. Wall stack by the left black goal, onto the left black goal.
    grabWallStack(STACK_BY_BLACK_GOAL, LIFT_NEUTRAL_GOAL, {{-50.1, 3.8}});
    turnToFace(BLACK_GOAL_LEFT);
    scoreOnGoal(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL);
    backAway(8);
    stopAndHold();
    turnToFace(YELLOW_BY_MIDFIELD);

    // 4. Yellow Cup+Pin by the Midfield, onto the bottom black goal from the west.
    grabLoosePiece({-22.3, -22.4, "yellow Cup+Pin by the Midfield"}, LIFT_NEUTRAL_GOAL);
    scoreOnGoal(BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL, {{-6, -44}, {10, -50.7}});
    backAway(4, {{9.1, -50.9}});   // ends where the run-in to the wall stack starts

    // 5. Wall stack by the bottom black goal. It backs out tail first along the wall, toward the toggle...
    grabWallStack(STACK_BY_BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL + LIFT_PER_PIECE, {}, BACK_OUT_ALONG_WALL);

    // 6. ...and carries on back onto the bottom toggle, still holding the stack, and flips it.
    backOntoToggleAndFlip(BOTTOM_TOGGLE_RIGHT_HALF, 0);

    // 7. Off the wall and onto the bottom black goal: the preload's bend again.
    scoreOnGoal(BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL + LIFT_PER_PIECE, {{9, -55.8}});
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
    simpleGrab(VIDEO_YELLOW_BY_CORNER, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    simpleScore(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    simpleGrab(VIDEO_YELLOW_BY_MIDFIELD, LIFT_NEUTRAL_GOAL);
    simpleScore(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL);
}

// Bottom Quadrant: toggle, preload and the corner Cup+Pin on the bottom red goal.
void redRight2() {
    startAtToggle(START_BOTTOM_TOGGLE, 0, LIFT_ALLIANCE_GOAL);
    rollOffWall();
    simpleScore(RED_GOAL_BOTTOM, LIFT_ALLIANCE_GOAL);
    simpleGrab(VIDEO_YELLOW_BY_CORNER, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    simpleScore(RED_GOAL_BOTTOM, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
}

// Both red toggles plus Red Left 3's scoring. Only the start is planned: the rest
// of the minute needs the loaders, which aren't planned.
void skills() {
    redLeft3();
    // Back into the bottom wall at its toggle: drive to a point 12 in in front of
    // it, face away from the wall, back in slowly, flip, drive off.
    Pt inFront = forAlliance({START_BOTTOM_TOGGLE.x, START_BOTTOM_TOGGLE.y + 12});
    turnToPoint(inFront.x, inFront.y, 1, 800);
    moveToPoint(inFront.x, inFront.y, 1, timeLimitMs(distanceTo(inFront)));
    turnToAngle(forAlliance(0), 1000);
    logStep("to the bottom toggle");
    Pt intoWall = forAlliance({START_BOTTOM_TOGGLE.x, START_BOTTOM_TOGGLE.y + 0.5});
    moveToPoint(intoWall.x, intoWall.y, -1, timeLimitMs(12), true, 6);
    flipToggle();
    logStep("toggle");
    driveTo(OFF_WALL, timeLimitMs(OFF_WALL));
    logStep("off the wall");
}

// ---- The blue autons: the same routes, turned half a turn ------------------------
void blueLeft3() { blue = true; redLeft3(); }
void blueLeft4() { blue = true; redLeft4(); }
void blueLeft5() { blue = true; redLeft5(); }
void blueRight2() { blue = true; redRight2(); }
void blueSoloAwp() { blue = true; redSoloAwp(); }

}  // namespace auton

using namespace auton;

// The brain screen's selector lists these in order; runAuton() runs the one picked.
// The number in a name is how many pins that auton puts on goals.
const Auton autons[] = {
    {"None", none},
    {"Red Left 3", redLeft3},
    {"Red Left 4", redLeft4},
    {"Red Left 5", redLeft5},
    {"Red Right 2", redRight2},
    {"Red Solo AWP", redSoloAwp},
    {"Red Solo Full", redSoloFull},
    {"Blue Left 3", blueLeft3},
    {"Blue Left 4", blueLeft4},
    {"Blue Left 5", blueLeft5},
    {"Blue Right 2", blueRight2},
    {"Blue Solo AWP", blueSoloAwp},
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
    blue = false;  // red unless a blue auton says otherwise

    // Hold so the robot stops dead at the end of each move instead of rolling on.
    stopChassis(pros::MotorBrake::hold);
    setPose(0, 0, 0);  // autons can override this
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
//   sh sim/run-sim.sh "Red Left 4" --start -62.61,-6,90
// --start is where the simulated robot really is. Give the auton's own
// setPose(), or the simulator treats the auton's coordinates as relative and
// the walls won't be where it thinks. The replay is written to sim/out/.
void registerSimAutons() {
    // Leaves out "None" (index 0). RW's list holds 12.
    for (int i = 1; i < autonCount; i++) addAuton(autons[i].name, autons[i].run);
}
#endif
