// The routes, the auton list, and runAuton(). See auton.hpp.
#include "auton.hpp"
#ifdef RW_SIM_PROS
#include "rw/auton-selector.h"
#endif

namespace auton {

// ---- Routes (red) --------------------------------------------------------------

void none() {}

// Left Quadrant: toggle, preload and the corner Cup+Pin on the red goal, the
// Midfield Cup+Pin on the black goal.
void redLeft() {
    startAtToggle({-WALL + BACK, -6}, 90);  // flapper arms (+-5.5 in) both on the 25.8 in toggle
    score(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, "alliance goal (preload)");
    grab(DIAG_FAR, "yellow Cup+Pin by the corner", LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    score(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE, "alliance goal");
    grab(DIAG_NEAR, "yellow Cup+Pin by the Midfield", LIFT_NEUTRAL_GOAL);
    score(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL, "black goal");
}

// The overhead video's route (blue robot, 4 pins), on red's side: toggle;
// preload onto the red goal; the wall stack in front of it onto the red goal;
// the wall stack in front of the black goal onto the black goal; the yellow
// Cup+Pin by the Midfield onto the red goal. The video's robot took 14.9 s.
void redLeft4() {
    // preload -> RG, W1 -> RG, W2 -> BG, YN -> RG. Simulator, roller claw: all 4 by 12.8 s, ends 12.9 s.
    startAtToggle({-WALL + BACK, -6}, 90, LIFT_ALLIANCE_GOAL, false);
    scoreOn(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, "alliance goal (preload)", {{-55.8, -9}});  // one bend off the toggle, into RG from the NNW (~152 deg)
    backAway(4, {{-50.9, -9.1}});  // 4 in straight off the goal, then reverse to short of W1's line-up point (-52.62, -8.55): it swings 1.8 in wide and rolls on to it
    grabWallStack(STACK_BY_RED_GOAL, 270, +1, "wall stack by the alliance goal", LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);  // reverses straight into the forward run: one curve down the run-in line, no stop at the line-up
    turnToAngle(turned(90), 900);  // spin to face RG (turnToAngle settles faster than face)
    scoreOn(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE, "alliance goal");
    backAway(4, {{-58.4, -21.3}});  // straight back along its own line (it came in from 2 in north of the goal's) toward the gap's turn spot...
    settle();  // ...and hold still: it rolls about 1.3 in past the aim, to where the corners turn 0.9 in from RG and 1.2 in from the wall
    turnToAngle(turned(25), 900);  // aim NNE, clear of RG
    grabWallStack(STACK_BY_BLACK_GOAL, 270, -1, "wall stack by the black goal", LIFT_NEUTRAL_GOAL, {{-52, -3, 0.8}, {-50, 4, 0.6}});  // sweep north, then bend left onto W2's run-in line at 27 in/s
    turnToAngle(turned(90), 900);
    scoreOn(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL, "black goal");
    backAway(4, {{-58.4, 21.3}});  // same gap move beside BG
    settle();
    turnToAngle(turned(143), 900);  // face straight down the line to YN (passes BG 1.6 in clear)
    take(YELLOW_NEAR, "yellow Cup+Pin by the Midfield", LIFT_ALLIANCE_GOAL + 2 * LIFT_PER_PIECE, {{-33.7, -11.66}});  // full speed until ~17 in out, decelerate into the piece, grab rolling
    scoreOn(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + 2 * LIFT_PER_PIECE, "alliance goal", {{-25.5, -33.5}, {-31.8, -37.2}, {-37.8, -34.8}});  // roll on round a right-hand loop (lift rising), last 16 in straight into RG from the SE
}

// Ken's order from the route labeler (2026-11-25): preload, the wall stack by
// the red goal and the yellow Cup+Pin by the corner onto the red goal; the
// yellow Cup+Pin by the Midfield, then the wall stack by the black goal, onto
// the black goal.
void redLeft5() {
    // preload -> RG, W1 -> RG, YF -> RG, YN -> BG, W2 -> BG. Simulator, roller claw: all 5 by 14.2 s, ends 14.35 s.
    startAtToggle({-WALL + BACK, -6}, 90, LIFT_ALLIANCE_GOAL, false);
    scoreOn(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, "alliance goal (preload)", {{-55.8, -9}});  // one bend off the toggle into RG from the NNW (a faster via makes the W1 grab a knife edge)
    backAway(4, {{-50.9, -9.1}});  // ends within 0.75 in of W1's line-up (-52.62, -8.55), so the code's 0.6 cap there is dropped
    grabWallStack(STACK_BY_RED_GOAL, 270, +1, "wall stack by the alliance goal", LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    turnToAngle(turned(90), 900);
    scoreOn(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE, "alliance goal");
    backAway(4, {{-58.4, -21.3}});  // straight back along its own line to the gap's spin spot (rolls about 1.3 in past the aim)
    settle();
    turnToAngle(turned(148), 900);
    take({-46.2, -46.6}, "yellow Cup+Pin by the corner", LIFT_ALLIANCE_GOAL + 2 * LIFT_PER_PIECE, {{-52.4, -35.7}});
    scoreOn(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + 2 * LIFT_PER_PIECE, "alliance goal", {{-42, -48}, {-36, -41}, {-37, -35}});  // lift-bound leg; aim centred between the slide and stick wall models
    backAway(4, {{-29, -33.4, 0.8}, {-17.3, -37.9, 0.7}, {-14.6, -43.3}});  // judge: first point 0.2 in further from RGB (RGB pass 0.28 -> 0.47 in, same time)
    take(YELLOW_NEAR, "yellow Cup+Pin by the Midfield", LIFT_NEUTRAL_GOAL, {{-17.3, -37.9}});
    scoreOn(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL, "black goal", {{-45, -5}, {-50.9, 6.5, 0.6}});  // BG scored at ~20 deg, mirror of the preload's 157
    backAway(4, {{-50.9, 9.1}});  // cusp on W2's line-up (mirror of W1's)
    wallLineupSkipNext = 3;  // it ends 0.9 to 1.8 in from the line-up point: close enough to leave it out (going back through it costs 0.35 s)
    grabWallStack(STACK_BY_BLACK_GOAL, 270, -1, "wall stack by the black goal", LIFT_NEUTRAL_GOAL + LIFT_PER_PIECE);
    turnToAngle(turned(90), 900);
    scoreOn(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL + LIFT_PER_PIECE, "black goal");
}

// Solo Autonomous Win Point, Worlds-qualifying criteria: 7 visible pin halves,
// 3 goals with 2 or more each, neither robot touching the wall at the end.
// Each black goal starts with a yellow pin (1 half once its quadrant's toggle
// is ours), so both toggles are flipped: the left one at the start, the bottom
// one by backing in. Red goal 2 (preload + a Cup+Pin), left black goal 2, bottom
// black goal 3 (two Cup+Pins).
// The partner robot starts on the bottom wall too. This route assumes it sits
// on the LEFT half of the bottom toggle (x from about -21.5 to -3.5) and rolls
// forward off the wall during autonomous; the robot passes 1.5 in from where a
// partner that rolled 4 in forward would be. It backs onto the right half.
// It needs faster drive limits than the other routes (DriveLimits below): at
// 52 in/s and 150 in/s^2 it ends at 15.1 s, at 45 and 100 well over 16.
// The pickup before the toggle (M2) is the least forgiving grab: the robot
// comes at it on a left-hand bend and runs 2 in wide of its aim, so the aim
// point is 2 in to the left of the piece. Tuned to the simulator; it must be
// re-found on the field. The same goes for YN's aim, 1 in to the left.
void redSoloAwp() {
    // Partner on the left half of the bottom toggle; this robot backs in on the right half.
    // preload -> RG, ME -> BG, YN -> RG, M2 picked up and carried into the bottom toggle,
    // M2 -> BK2, W4 -> BK2. Simulator at these drive limits, roller claw: all 5 by 14.25 s, ends 14.4 s.
    DriveLimits fast(55, 175);
    startAtToggle({-WALL + BACK, -6}, 90, LIFT_ALLIANCE_GOAL, false);
    scoreOn(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, "alliance goal (preload)", {{-55.8, -9}});
    backAway(4, {{-55, -10}});
    take(MID_LEFT, "Cup+Pin at the Midfield's edge", LIFT_NEUTRAL_GOAL, {{-36, -6}});
    scoreOn(BLACK_GOAL_LEFT, LIFT_NEUTRAL_GOAL, "black goal", {{-30.5, 9.5}, {-35.5, 14}});
    curve({{-40, 14}}, true, true, TOP_IPS);
    turnToAngle(turned(168), 900);
    take({-24.6, -23.8}, "yellow Cup+Pin by the Midfield", LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE, {{-27, -10}});
    scoreOn(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE, "alliance goal", {{-26, -33}, {-34, -31}});
    backAway(5, {{-38, -33}, {-40, -36}});
    take({-2.3, -22.3}, "Cup+Pin", LIFT_NEUTRAL_GOAL, {{-22, -36}, {-11, -36.5}});
    flipToggleAt({6, -62.61}, 0, {{-5.5, -33}, {-1, -42}, {5.5, -50}});
    scoreOn(BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL, "bottom black goal", {{9, -55.8}});
    backAway(4, {{9.1, -50.9}});
    wallLineupSkipNext = 4;
    grabWallStack(STACK_BY_BLACK_GOAL_BOTTOM, 180, +1, "wall stack by the bottom black goal", LIFT_NEUTRAL_GOAL + LIFT_PER_PIECE);
    turnToAngle(turned(0), 900);
    scoreOn(BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL + LIFT_PER_PIECE, "bottom black goal");
}

// Bottom Quadrant: toggle, preload and the corner Cup+Pin on the red goal.
void redRight() {
    startAtToggle({-6, -WALL + BACK}, 0);
    score(RED_GOAL_BOTTOM, LIFT_ALLIANCE_GOAL, "alliance goal (preload)");
    grab(DIAG_FAR, "yellow Cup+Pin by the corner", LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE);
    score(RED_GOAL_BOTTOM, LIFT_ALLIANCE_GOAL + LIFT_PER_PIECE, "alliance goal");
}

// Both red toggles plus Red Left 3's scoring. Only the start is planned: the rest
// of the minute needs piece positions from the manual's field drawing, and the
// loaders, which aren't planned.
void skills() {
    redLeft();
    // Back into the bottom wall at its toggle: drive to a point in front of it,
    // face away from the wall, back in slowly, flip, drive off.
    Pt front = at({-6, -WALL + BACK + 12});
    aimAt(front);
    driveToField(front);
    turnToAngle(turned(0), 1000);
    step("to the bottom toggle");
    Pt wall = at({-6, -WALL + BACK + 0.5});
    moveToPoint(wall.x, wall.y, -1, msFor(12), true, 6);
    flipToggle();
    step("toggle");
    driveTo(OFF_WALL, msFor(OFF_WALL));
    step("off the wall");
}

template <void (*Route)()>
void asBlue() {
    blue = true;
    Route();
    blue = false;
}

}  // namespace auton

using namespace auton;

// The brain screen's selector lists these in order; runAuton() runs the one picked.
// The number in a name is how many pins that auton puts on goals.
const Auton autons[] = {
    {"None", none},
    {"Red Left 3", redLeft},
    {"Red Left 4", redLeft4},
    {"Red Left 5", redLeft5},
    {"Red Right 2", redRight},
    {"Red Solo AWP", redSoloAwp},
    {"Blue Left 3", asBlue<redLeft>},
    {"Blue Left 4", asBlue<redLeft4>},
    {"Blue Left 5", asBlue<redLeft5>},
    {"Blue Right 2", asBlue<redRight>},
    {"Blue Solo AWP", asBlue<redSoloAwp>},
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
    // Routes end on a chained move, which leaves the motors running: stop.
    mclEnable(false);
    driveChassis(0, 0);
    stopChassis(pros::MotorBrake::hold);
    runLogStop();
}

#ifdef RW_SIM_PROS
// Simulator only. sh sim/run-sim.sh runs autons by name, e.g.
//   sh sim/run-sim.sh "Red Left 3" --start -62.61,-6,90
// --start is where the simulated robot really is. Give the auton's own
// setPose(), or the simulator treats the auton's coordinates as relative and
// the walls won't be where it thinks. The replay is written to sim/out/.
void registerSimAutons() {
    // Leaves out "None" (index 0). RW's list holds 12.
    for (int i = 1; i < autonCount; i++) addAuton(autons[i].name, autons[i].run);
}
#endif
