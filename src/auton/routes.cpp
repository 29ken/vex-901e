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
// robot backed out along the wall to where it can (moves.cpp, swingOutFromWall()).
#include "auton.hpp"
#ifdef RW_SIM_PROS
#include "rw/auton-selector.h"
#include <cstdio>
#include <cstdlib>
#endif

namespace auton {

// A route's last piece is only started with this much of the period left (timeForAnotherPiece()). Red Left 5's
// wall stack is let go 3.0 to 3.3 s after the piece before it is (3D sim, 2026-12-23, 37 runs of the four "5"
// routes), which is 14.5 to 15.0 s into the period: it is started whenever it has a chance, and a run that is
// 0.2 s slow ends with it in the claw over the goal (nothing lost: the four before it are down).
// TODO: practice, with a stopwatch
constexpr double LAST_PIECE_S = 3.1;
constexpr double AWP_MIDFIELD_PIECE_S = 4.5;          // Solo AWP: the Midfield piece to the bottom black goal (3D sim: 4.2 to 4.7 s)
constexpr double AWP_TOGGLE_S = 1.6;                  // Solo AWP: from the bottom black goal onto the bottom toggle, flipped (3D sim: 1.3 s)
constexpr double AWP_LAST_STACK_S = 2.25;             // Solo AWP: from the bottom toggle to the last wall stack let go on the goal, at the least (3D sim: 2.25 to 2.6 s; the robot is off the wall again after 1.6 to 1.9, so a try that runs out of time costs nothing)
constexpr double AWP_TOGGLE_OUT_IN = 0.7;             // Solo AWP: the bottom toggle is backed onto this much further from its middle than the start is, in (3D sim: the robot ends 0.6 in either side of its aim, and under 5.0 in from the middle the second flap rolled the toggle on past red to yellow, 5 runs in 19; from 5.0 to 7.7 in, never in over 200)
constexpr double AWP_OFF_THE_WALL_IN = 5;             // Solo AWP ending at the bottom toggle: this far forward off the wall

void none() {}

// ============================================================================
// Red Left 4: 4 pins.
//   1. preload                          -> red goal
//   2. wall stack by the red goal       -> red goal
//   3. wall stack by the black goal     -> black goal
//   4. yellow Cup+Pin by the Midfield   -> red goal
// 3D simulator (2026-12-23, final code: two rolls a flip, the faster lift), 12 runs: all 4 on their goals in 12,
// the last let go 11.9 to 12.3 s into the period; the filter's position 1.3 in out at worst. Mirrored (Red
// Right, Blue Left, Blue Right; 12 runs each): all 4 in 12, 12 and 12. This is the dependable route: 3 s to spare.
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
    turnToFace({-47.6, 0.6});            // where the run at the next wall stack starts
    followPathThrough({{-47.6, 0.6}}, FORWARDS, STOP_AT_END);
    stopAndHold();
    turnToAngle(onField(330), slowedLimit(900), true, cappedVolts(12));  // faces down the run-in: 20 in of straight line to settle on before the 28-degree straight at the stack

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
// 3D simulator (2026-12-23, final code), 12 runs: all 5 on their goals in 12 (mirrored, 12 runs each: 12, 12
// and 12), which is the ordinary event's win point by this robot alone (6 halves on 2 goals). THE FIFTH ONLY
// JUST FITS: it is let go 14.5 to 14.9 s into the period and settles after the buzzer (the score is taken once
// everything is at rest, game manual <SC1>). A robot 0.3 s slower ends with it in the claw and scores four.
// Step 5 only starts with LAST_PIECE_S left on the clock; otherwise the robot backs clear of the goal and stops.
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
    // It aims 2.3 in to the piece's left as the robot comes (south-east of it): the robot swings 3 in wide on the
    // bend at pastGoal and is still turning back onto the line when the rollers reach the piece, so its claw
    // points 2 in to the right of where its centre is going (3D sim, 24 runs: the piece was 1.6 to 2.6 in left of
    // the claw's middle aimed straight at it, 0.0 to 0.5 with this). TODO: practice. Find the aim again on the field.
    Waypoint pastGoal{-38, -25, 0.55};
    Pt cornerAim{YELLOW_BY_CORNER.x + 1.8, YELLOW_BY_CORNER.y - 1.45, YELLOW_BY_CORNER.name};
    grabLoosePiece(cornerAim, LIFT_ALLIANCE_GOAL + LIFT_PER_PIN + LIFT_PER_CUP_PIN, {{-48, -10}, {-40, -13}, pastGoal});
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
// Red Solo AWP: the Autonomous Win Point with no help from the partner. Both
// toggles and yellow or red pieces on three goals, after team 11111Y's robot
// (their match video, 2026-12-08). Nothing it places scores for blue.
//   1. preload                               -> red goal
//   2. wall stack by the red goal            -> red goal
//   3. wall stack by the left black goal     -> left black goal
//   4. yellow Cup+Pin by the Midfield        -> bottom black goal
//   5. the bottom toggle (11111Y's robot flips it last; here it comes before the
//      fifth piece, because without it nothing on the bottom black goal counts)
//   6. wall stack by the bottom black goal   -> bottom black goal: the 7th half.
//      Only if the clock still leaves time for it (AWP_LAST_STACK_S); otherwise
//      5 in out from the wall, and stop
//
// What counts (game manual v2.2, <SC3> and <SC8>): the pin halves that show (not
// down in a goal, not in a Cup's gray half), ours if red, or yellow with that
// quadrant's toggle red. An ordinary event asks for 6 of them and 2 goals with 2
// or more; a Signature event or region championship for 7 and 3 goals. And no
// robot touching the wall at the end.
// Every pin on a goal shows one half (the goal hides one, each Cup one), so:
//     red goal            2   preload, wall stack
//     left black goal     2   the yellow pin it starts with, wall stack
//     bottom black goal   2   the yellow pin it starts with, Cup+Pin; 3 with the last wall stack
// The partner only has to end off the wall, and keep out of the right half of the
// bottom quadrant from about 9 s on.
//
// In the 3D simulator (2026-12-25, 48 runs each of Red Solo, Red Right, Blue Solo and Blue Right AWP, the real
// 15 s clock): all six steps, the last piece let go before the buzzer, in 183 runs of 192 (47, 45, 45 and 46 of
// 48): 7 halves on 3 goals, the Signature event's count. In the other 9 the win point stands at 6 halves on 3
// goals: 6 are still holding the last piece over the goal at the buzzer, 3 leave step 6 out by the clock.
// Both toggles and off the wall in all 192. The last piece is let go 14.63 to 14.98 s in (14.8 on average), so
// the margin is tenths: see the README ("Solo AWP's 7th half") for where the time came from.
// ============================================================================
void redSoloAwp() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);
    quickHolds(true);  // the short waits, as Skills: about 0.5 s over the route, and what lets step 6 in
    raceTheBuzzer(true);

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
    scoreOnGoal(BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL, {{-1, -42.8}});
    if (!timeForAnotherPiece(AWP_TOGGLE_S, "the bottom toggle")) {
        backAway(2);  // the open claw clear of the piece it left
        return;
    }

    // 5. Straight from the goal back onto the bottom toggle, on one reverse arc, and flip it. That is the
    //    ordinary event's win point: 6 halves on 3 goals. The robot leaves as soon as the toggle is over.
    backOffRolling(2.5);
    const Pt lastToggle = {BOTTOM_TOGGLE_RIGHT_HALF.x + AWP_TOGGLE_OUT_IN, BOTTOM_TOGGLE_RIGHT_HALF.y};
    backOntoToggleAndFlip(lastToggle, 0, LEAVE_EARLY);
    if (!timeForAnotherPiece(AWP_LAST_STACK_S, "the last wall stack")) {
        followPathThrough({{lastToggle.x, lastToggle.y + AWP_OFF_THE_WALL_IN}}, FORWARDS, STOP_AT_END, 30);  // a toggle a robot touches doesn't count, and no robot may end on the wall
        logStep("off the wall");
        return;
    }

    // 6. Off the wall and round to the wall stack by the bottom black goal, onto the same goal: the 7th half.
    //    No turn to face the goal after the back-out, as steps 2 and 3 have: the drive in steers there by itself,
    //    0.1 s sooner, and it places this piece better (3D sim, 96 runs each way: 92 placed and 0 off the goal
    //    without the turn, 84 and 5 with it). Left out at steps 2 and 3 as well, one of their pieces missed its
    //    goal, 1 run in 96.
    grabWallStack(STACK_BY_BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL + LIFT_PER_CUP_PIN, {{9.5, -56, 0.5}});
    scoreOnGoal(BLACK_GOAL_BOTTOM, LIFT_NEUTRAL_GOAL + LIFT_PER_CUP_PIN);
    backAway(2);  // the open claw clear of the piece it left
}

// ============================================================================
// Red Left 3 and Red Right 2: the older stop-turn-drive routes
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

// ============================================================================
// Skills: the 60 s Robot Skills run, after 66799T's "AUTO 118" run (their YouTube video; the step list worked
// out from it is in sim3d/README.md). Theirs: left toggle, preload and five Cup+Pins on the left red goal (six
// high), then a bare pin and four Cup+Pins from the loader on the bottom red goal, and into the Midfield: 118.
// Ours keeps their plan and changes four things, for this robot:
//   - Both red goals go six high (the robot's lift reaches a sixth piece: 901E, 2026-12-23): the bottom goal
//     with its own wall stack on top, the left goal with the wall stack by the left black goal, 51 in from it
//     (4.1 s there and back). The time for that one came from the loader: from the left goal the robot now
//     reverses straight down to the loader's line and turns once (fetchMatchLoadTailFirst()).
//   - The wall stacks come second and third, while the goal is still low (Red Left 5's start and Solo AWP's
//     second stack, which the match routes have proven); then the yellow Cup+Pin by the Midfield, the nearest,
//     and the one by the corner after it.
//   - It flips the bottom toggle before the end. Theirs stayed neutral, so the yellow halves on the bottom goal
//     scored nothing: 10 a half left on the table.
//   - It ends with four pins on the centre goal: the seventh match load as the pin every empty goal needs first
//     (<RSC4>: "All Goals start the Match empty"; <SC2>: a Cup counts only on a pin), the wall stack by the
//     bottom black goal, then the two yellow Cup+Pins behind the Midfield.
//   1. left toggle, preload                    -> left red goal
//   2. wall stack by the red goal              -> left red goal
//   2b. wall stack by the left black goal      -> left red goal
//   3. yellow Cup+Pin by the Midfield          -> left red goal
//   4. yellow Cup+Pin by the corner            -> left red goal
//   5. match load 1 (Cup + red/yellow pin)     -> left red goal (six high)
//   6. match load 2 (a bare blue/yellow pin)   -> bottom red goal
//   7. the wall stack by the bottom red goal   -> bottom red goal (it goes on second, while the lift's way up is short)
//   7b. match loads 3 to 6 (Cup + pin)         -> bottom red goal (six high)
//   8. match load 7 (a bare blue/yellow pin)   -> centre goal, straight from the loader
//   9. bottom toggle, tail first from the centre goal, onto its right half
//  10. the wall stack by the bottom black goal -> centre goal
//  11. the two yellow Cup+Pins behind the Midfield -> centre goal (four high), ending beside it in the Midfield
// Sixteen pins, 168 points. Each step from 6 on only starts while the clock leaves time for it and for ending
// in the Midfield (SKILLS_*_S below). The whole run uses the short waits (quickHolds(), moves.cpp): it has
// under a second to spare.
//
// The score (game manual v2.2 <RSC3>, <SC3>): only the pin halves that show count, 10 a yellow half where it is
// owned (its quadrant's toggle red; on the centre goal, the robot ending in the Midfield), 5 a red half, 8 for
// ending in the Midfield. A half down in a goal or in a Cup's gray half does not show, so a goal with n pins on
// it shows n halves whichever way up they are, and the way up decides only their colour.
// THE LOADING TEAM MEMBER therefore brings the match loads in this order and this way up (<SG11> allows any):
//   every Cup gray half up, with the pin's red or blue half down in it and the yellow half standing out of the
//   top (as the wall stacks stand); a bare pin yellow half up. Then every half that shows on a goal is yellow.
//   1  Cup + red/yellow pin
//   2  a bare blue/yellow pin
//   3, 4  Cup + blue/yellow pin
//   5, 6  Cup + red/yellow pin
//   7  a bare blue/yellow pin
// The loader is slid up its bracket for the robot (figure SG11-2), and the load stands on the tiles where its
// tube was, against the wall: LOADER_PIECE in auton.hpp.
// ============================================================================
constexpr double SKILLS_SECONDS = 60;
constexpr bool SKILLS_BOTTOM_WALL_STACK = true;  // the bottom red goal six high, with its own wall stack (second on it: SKILLS_WALL_STACK_SECOND)
constexpr bool SKILLS_LEFT_WALL_STACK = true;    // the left red goal six high too: the wall stack by the left black goal, 51 in from it, goes on third (false: five high, 148 at most)
constexpr double SKILLS_WALL_RUN_NORTH_MIN = 15.4;   // the run at the bottom goal's wall stack starts at least this far north of the stack, in (see 7b)...
constexpr double SKILLS_WALL_RUN_NORTH_MORE = 0.4;   // ...and a start nearer the wall than that is moved this much past it
constexpr double SKILLS_TOGGLE_NEARER_IN = 0.4;      // the bottom toggle is backed onto this much nearer its middle than at a match start (see 9)
constexpr double SKILLS_WALL_STACK_S = 4.2;      // that wall stack, from the bottom goal and back onto it (3D sim: 3.6 s). TODO: practice
constexpr Pt SKILLS_AFTER_WALL_STACK{-42.5, -55.5, "clear of the Cup the wall-stack grab knocked over"};
constexpr double SKILLS_LOAD_S = 6.0;    // one match load, from leaving a goal to having placed it (3D sim: 4.1 to 5.3 s). TODO: practice, with a stopwatch
constexpr double SKILLS_FINISH_S = 6.5;  // the bottom toggle and the drive into the Midfield (3D sim: 4.5 s). TODO: practice
constexpr double SKILLS_LOAD_7_S = 3.5;          // match load 7, from leaving the bottom goal to holding it (3D sim: 2.8 s). TODO: practice
constexpr double SKILLS_CENTRE_PIN_S = 2.6;      // from the bottom toggle: that pin into the centre goal (3D sim: 1.9 s). TODO: practice
constexpr double SKILLS_CENTRE_FIRST_S = 4.0;    // from the centre goal: the yellow Cup+Pin behind the Midfield, fetched and placed (3D sim: 3.74 to 3.85 s; the robot never leaves the Midfield for it). TODO: practice
constexpr double SKILLS_CENTRE_SECOND_S = 3.95;  // from the centre goal: the one by the far corner, fetched and placed (3D sim: 4.05 to 4.19 s; 4.3 s or more are left). No margin on purpose: the robot is back inside the Midfield a second before it lets go, so late by a tenth it is at the goal with the piece still in the claw and only that piece is lost. TODO: practice
constexpr Pt CENTRE_GOAL{0, 0, "centre goal"};  // in the Midfield; its top is 5.5 in higher than an alliance goal's (field CAD)
constexpr Pt YELLOW_BEHIND_MIDFIELD{23.55, 23.55, "yellow Cup+Pin behind the Midfield"};
constexpr Pt YELLOW_BY_FAR_CORNER{47.09, 47.09, "yellow Cup+Pin by the far corner"};
constexpr double LIFT_CENTRE_GOAL = LIFT_ALLIANCE_GOAL + 5.5 * LIFT_DEG_PER_IN;  // a pin over the empty centre goal
constexpr Pt LOADER_LINE_UP{LOADER_PIECE.x + 14, LOADER_PIECE.y, "the line-up in front of the loader"};  // square to the wall, 14 in out from the piece (which stands against the wall)
constexpr Pt LOADER_RUN_UP{LOADER_PIECE.x + 16.5, LOADER_PIECE.y, "the run-up to the loader"};  // where a drive straight in at the loader turns square to the wall, 9 in before it stops
// The path to the line-up ends this far short of it: coming from the bottom goal the robot stops about 2.1 in
// past the end of its path (3D sim, every run). Unallowed for, and coming straight down from the left goal, it
// was 1.9 in nearer the bottom wall than planned, went in at the piece 14 deg off square, and its rear corner
// struck the wall in the turn after the pick-up, which shoved it 2.5 in sideways. TODO: practice
constexpr double LINE_UP_OVERRUN_IN = 2.1;

// From where it has just backed off a goal: to the line-up point, a turn to face the loader, the match load,
// straight back out. `nextLift`: the height it goes to next. `through`: points on the way to the line-up.
// `inOneDrive`: no stop and turn at the line-up; it drives through LOADER_RUN_UP and on into the piece. For a
// start east of the line-up, where the run-up bends the drive only a little (from the bottom goal: 23 deg).
static bool fetchMatchLoad(double nextLift, std::vector<Waypoint> through = {}, bool inOneDrive = false) {
    stopAndHold();
    if (inOneDrive) {
        turnToFace(LOADER_RUN_UP);
        return grabFromLoader(LOADER_PIECE, 270, nextLift, {{LOADER_RUN_UP.x, LOADER_RUN_UP.y, 0.6}});
    }
    turnToFace(through.empty() ? LOADER_LINE_UP : Pt{through.front().x, through.front().y});
    Pt from = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};
    double leg = std::hypot(LOADER_LINE_UP.x - from.x, LOADER_LINE_UP.y - from.y);
    double f = leg > LINE_UP_OVERRUN_IN ? 1 - LINE_UP_OVERRUN_IN / leg : 1;
    through.push_back({from.x + (LOADER_LINE_UP.x - from.x) * f, from.y + (LOADER_LINE_UP.y - from.y) * f, 0.5});
    followPathThrough(through, FORWARDS, STOP_AT_END);
    stopAndHold();
    turnToAngle(onField(270), slowedLimit(900), true, cappedVolts(12));
    logStep("lined up on the loader");
    return grabFromLoader(LOADER_PIECE, 270, nextLift);
}

// From the south side of the left red goal: tail first, straight back down to the loader's line, one turn to the
// wall there, and in. (By the line-up point, nose first, it was a turn, a drive, a stop, a second turn and the
// drive in: 0.6 s more, 3D sim.) The reverse ends an inch north of the line: it runs on about that far.
constexpr bool SKILLS_TAIL_FIRST_TO_LOADER = true;
static bool fetchMatchLoadTailFirst(double nextLift) {
    backAway(4, {{LOADER_LINE_UP.x, LOADER_LINE_UP.y + 1.0, 0.5}}, TOP_SPEED);
    stopAndHold();
    turnToFace(LOADER_PIECE);
    logStep("lined up on the loader");
    return grabFromLoader(LOADER_PIECE, 270, nextLift);
}

// North from the bottom toggle into the Midfield, to the left of the red/blue Cup+Pin on its edge.
static void intoTheMidfield() {
    followPathThrough({{-11, -44}, {-11, -15, 0.4}}, FORWARDS, STOP_AT_END);
    stopAndHold();
    logStep("into the Midfield");
}

// The end of the skills run, from where the robot has backed off the bottom goal. Every goal starts a skills run
// empty (game manual <RSC4>), and a Cup only counts on a pin (<SC2>), so the centre goal needs a bare pin first.
// With time on the clock it is skillsEndingSixteen(), below. Otherwise, as it was until 2026-12-24 (15 pins):
//   8. match load 7, a bare pin, kept in the claw;
//   9. the bottom toggle, tail first round the north side of the bottom goal;
//  10. that pin into the centre goal;
//  11. the two yellow Cup+Pins behind the Midfield onto it: three pins on the centre goal.
// The yellow halves on the centre goal count only if the robot ends in the Midfield (<RSC3>), so each of the
// last steps starts only if the clock leaves time for all of it, and the run ends beside the centre goal.
// `barePinIsNext`: the next match load is the seventh.
static void skillsCentreYellows(double height, bool fromSeat = true);

// The ending in use: a fourth piece on the centre goal, 16 pins, 168. From the loader, holding match load 7:
//   8. the pin straight to the centre goal, up the field's diagonal between the two red goals;
//   9. tail first back south, west of the Cup+Pin on the Midfield's edge, onto the bottom toggle's right half;
//  10. from the toggle, the wall stack by the bottom black goal (Solo AWP's run at it, from the same half: from
//      the left half the claw took the bare cup beside the stack, or nothing, 2 runs in 6), onto the centre goal;
//  11. the two yellow Cup+Pins.
// 3D sim, 2026-12-24, default settings, the real 60 s clock, seeds 1 to 96: 168 in 93 (158, 148 and 138 once each), the last piece
// let go 58.8 to 59.9 s after the start. The steps: pin on the centre goal 2.6 to 2.7 s after it is gripped,
// toggle red 3.5 to 3.6 s later, the wall stack on 3.9 s after that, then 3.8 s and 4.0 to 4.2 s for the two
// yellow Cup+Pins. (The 15-pin route before it, seeds 1 to 48: 158 in 46, 148 in one, 60 in one.)
// It is 4 s shorter than when it was first driven (63.5 to 64.3 s, 2026-12-23), with the robot's speed,
// acceleration and cornering limit as they were. Where the time came from, each measured on whole runs:
//   - 0.3 s: stops held only until the wheels are still, not a flat 100 ms (quickHolds(), moves.cpp);
//   - 2.0 s together: the bottom red goal's wall stack second, not last (no 0.75 s wait for the lift); this
//     ending's reverse to the toggle at speed, in one path from the centre goal; from the left goal to the
//     loader at top speed, with the turn there cut off early as the others are; 90 ms to set a piece down and
//     70 ms to let go, in place of 110 and 110;
//   - 0.9 s: those two down to 70 and 60 ms, and "stopped against the goal" after 20 ms, not 40;
//   - 0.3 s: no stop on the way to the Cup+Pin by the far corner;
//   - 0.8 s: turns cut off 8 deg early, not 4;
//   - 0.2 s: the turn in front of the bottom toggle cut off early like the rest (see there);
//   - 0.16 s given back: the reverse off a fifth or sixth piece at 20 in/s, not 30 (backAway(), moves.cpp).
// Tried and left out: slowing for a goal from 6 or 7 in out, not 8 (pieces let go up to 2.3 in off); backing off
// a goal at 38 in/s; 40 ms of grip at the loader; turns cut off 9 or 10 deg early (a run in 48 fell apart) or
// 12 (pieces lost, 4 runs in 12); 150 ms on the wall before the flaps start, not 250 (the toggle a face too
// far, 5 runs in 48);
// onto the toggle in one arc without the stop (1.2 to 2.5 in off along the wall, the stack lost 9 runs in 12).
// If the clock is short the old ending below still runs: the toggle from the loader, then the centre goal.
constexpr bool SKILLS_SIXTEEN = true;
constexpr double SKILLS_16_PIN_AND_TOGGLE_S = 8.5;  // from the loader: the pin on the centre goal, the toggle flipped (3D sim: 6.4 s), and back into the Midfield
constexpr double SKILLS_16_STACK_S = 4.4;           // from the toggle: the wall stack onto the centre goal (3D sim: 3.81 to 3.98 s)
constexpr double SKILLS_16_TOGGLE_FROM_IN = 8;      // the straight reverse onto the toggle starts this far out
constexpr double SKILLS_16_TOGGLE_NEARER_IN = 0.5;  // ...and aims this much nearer the toggle's middle than a match start stands (4.86 in)
constexpr double SKILLS_16_STACK_EAST_IN = 0.8;     // the run at that wall stack is aimed this far east of it (see there)
static void skillsEndingSixteen() {
    stopAndHold();
    turnToFace(CENTRE_GOAL);
    scoreOnGoal(CENTRE_GOAL, LIFT_CENTRE_GOAL);

    // Tail first back south, west of the Cup+Pin on the Midfield's edge, and south-east to 8 in out from the
    // toggle's right half; a stop, a turn toward the wall, and back on. It ends up 3.6 to 5.0 in from the
    // toggle's middle (a match start stands at 4.86; from 5.2 the robot's side is on the toggle's mount). Where
    // along the wall it stands also sets the run at the wall stack afterwards, which bends from there: see
    // SKILLS_16_STACK_EAST_IN below. This reverse ends on its last point, not past it as the forward paths do.
    // (Brought round to come down the toggle's own line, through two bends, the robot slid 3.5 in west in them
    // unseen, 12 runs in 12.)
    Pt atToggle{BOTTOM_TOGGLE_RIGHT_HALF.x - SKILLS_16_TOGGLE_NEARER_IN, BOTTOM_TOGGLE_RIGHT_HALF.y};
    Pt inFront{atToggle.x, atToggle.y + SKILLS_16_TOGGLE_FROM_IN};
    backOffRolling(4);
    followPathThrough({{-11, -22, 0.8}, {-10, -37, 0.6}, {inFront.x - 0.4, inFront.y, 0.3}}, BACKWARDS, STOP_AT_END);
    logStep("back to the toggle");
    stopAndHold();
    // A quick turn toward square, not turnToAngle() to the degree. Turned exactly, 1 run in 4 came onto the
    // wall already square, and in 1 in 4 of those the first flip rolled the toggle two faces, so the second
    // took it past red: 60 points, 7 runs in 288. The rest arrived 1.5 deg off, were squared by the wall with a
    // quarter inch of scrub along it, and never failed. Turned this way every run arrives a little off: red in
    // 96 runs of 96, and 0.2 s sooner (3D sim; why the scrub matters to the toggle is not understood).
    Pt here = robotOnRoute();
    turnToFace({here.x, here.y + 30});
    waitForLift(LIFT_GRAB, LIFT_CLOSE_ENOUGH_TO_GRAB, 1000);
    logStep("in front of the bottom toggle");
    backOntoToggleAndFlip({std::clamp(robotOnRoute().x, atToggle.x - 0.3, atToggle.x + 0.3), atToggle.y}, 0, LEAVE_WHEN_OVER);

    if (!timeForAnotherPiece(SKILLS_16_STACK_S, "the wall stack for the centre goal")) {
        intoTheMidfield();
        return;
    }
    // The run is aimed SKILLS_16_STACK_EAST_IN east of the stack. By the end of this route the robot is 0.2 to
    // 0.5 in west of where it believes it is as it comes round this bend (Solo AWP, which starts on this toggle,
    // is not). Aimed at the stack's middle, the claw's line passed 0.13 in from it, 1 run in 24, where 0.7 is
    // usual: its leading arm met the bare cup west of the stack square on, the robot stopped 0.6 in short, and
    // the claw took that cup. Aimed 0.4, 0.8 or 1.2 in east: the stack, 24 runs in 24 each (3D sim).
    Pt stack{STACK_BY_BLACK_GOAL_BOTTOM.x + SKILLS_16_STACK_EAST_IN, STACK_BY_BLACK_GOAL_BOTTOM.y, STACK_BY_BLACK_GOAL_BOTTOM.name};
    if (!grabWallStack(stack, LIFT_CENTRE_GOAL + LIFT_PER_PIN, {{9.5, -56, 0.5}})) {
        // No stack: the rollers never stalled. What the claw may hold instead is the bare cup that stands west
        // of the stack, and on the centre goal's pin that cup covers the pin and takes the two yellow Cup+Pins
        // with it (3D sim, 1 run in 12: 30 points). It is dropped here, and the robot goes to where it would
        // have backed off the centre goal to, 8 in south-south-west of it, for the yellow Cup+Pins.
        clawRelease();
        pros::delay(CLAW_LET_GO_MS);
        backUpStraight(6);  // out from around the cup: turned with it still between the claw's arms, the claw swept it along to the Midfield and took it there in place of the yellow Cup+Pin (3D sim)
        turnToFace({-10, -38});
        followPathThrough({{-10, -38, 0.7}, {-11, -24, 0.6}, {-6.5, -13.5, 0.4}}, FORWARDS, STOP_AT_END);
        logStep("into the Midfield");
        skillsCentreYellows(LIFT_CENTRE_GOAL + LIFT_PER_PIN, false);
        return;
    }
    turnToFace({-10, -38});
    scoreOnGoal(CENTRE_GOAL, LIFT_CENTRE_GOAL + LIFT_PER_PIN, {{-10, -38, 0.7}, {-11, -22, 0.6}});
    skillsCentreYellows(LIFT_CENTRE_GOAL + LIFT_PER_PIN + LIFT_PER_CUP_PIN);
}

static void skillsEnding(bool barePinIsNext) {
    stopAndHold();
    bool holdingPin = barePinIsNext && timeForAnotherPiece(SKILLS_LOAD_7_S + SKILLS_FINISH_S + SKILLS_CENTRE_PIN_S, "match load 7") &&
                      fetchMatchLoad(SKILLS_SIXTEEN ? LIFT_CENTRE_GOAL : LIFT_ALLIANCE_GOAL, {}, true);
    if (SKILLS_SIXTEEN && holdingPin && timeForAnotherPiece(SKILLS_16_PIN_AND_TOGGLE_S, "the centre goal before the toggle")) {
        skillsEndingSixteen();
        return;
    }
    if (!holdingPin) {
        stopAndHold();
        clawRest();
        liftTo(LIFT_GRAB);
    }

    // 9. It backs in straight from wherever it stopped, square to the wall (backed in at a point 0.7 in to one
    //    side it arrived 3.5 deg off square), and 0.4 in nearer the toggle's middle than the match start's place
    //    (4.86 in), where two rolls take it to red (3D sim, 60 match runs of 60). Within 2 in of the middle
    //    the bar rolled on to a third face, back to yellow, 2 runs in 12.
    Pt inFront{START_BOTTOM_TOGGLE.x + SKILLS_TOGGLE_NEARER_IN, START_BOTTOM_TOGGLE.y + 11};
    if (holdingPin) {
        // From the loader, still facing it: tail first along the bottom wall, 11.5 in south of the bottom goal.
        // Turned round at the loader instead, its rear corner has 1.1 in to the wall, and 1 run in 12 it struck
        // it: the wheels slipped and the position was 4.6 in out until the toggle (3D sim).
        // (The path ends LINE_UP_OVERRUN_IN short: the robot runs on that far, and 2 in to one side of the
        // place it backs in at, it arrived 7 to 10 deg off square.)
        if (SKILLS_BOTTOM_WALL_STACK) {
            // With the bottom goal's wall stack taken, the bare cups that stood either side of it lie loose on
            // that strip by the wall: the robot's tail ploughed one along to the toggle and stopped 2.3 in off
            // the wall on it, 1 run in 4 (3D sim). So tail first round the north side of the bottom goal
            // instead, between the two red goals (15 in from either stack), 4 in further.
            // The bend south onto the toggle is taken slowly: at 0.5 it came round at 36 in/s and braked in the
            // same 11 in, the wheels slid and the position went 4 in to one side (8 in in 1 run in 12, which
            // then missed the toggle). At these speeds it is within 2 in, for 0.05 s more.
            Pt last{-8, -41};
            double leg = std::hypot(inFront.x - last.x, inFront.y - last.y), f = 1 - LINE_UP_OVERRUN_IN / leg;
            Pt shortOf{last.x + (inFront.x - last.x) * f, last.y + (inFront.y - last.y) * f};
            followPathThrough({{-38, -42, 0.7}, {-20, -34, 0.55}, {last.x, last.y, 0.4}, {shortOf.x, shortOf.y, 0.3}}, BACKWARDS, STOP_AT_END);
        } else {
            double leg = std::hypot(inFront.x + 16, inFront.y + 57.5), f = 1 - LINE_UP_OVERRUN_IN / leg;
            Pt shortOf{-16 + (inFront.x + 16) * f, -57.5 + (inFront.y + 57.5) * f};
            followPathThrough({{-27, -58.6, 0.6}, {-16, -57.5, 0.6}, {shortOf.x, shortOf.y, 0.4}}, BACKWARDS, STOP_AT_END);
        }
    } else if (robotOnRoute().x < RED_GOAL_BOTTOM.x - 4) {  // still west of the bottom goal: pass 11.5 in south of it
        turnToFace({-27, -58.6});
        followPathThrough({{-27, -58.6, 0.6}, {-16, -57.5, 0.6}, {inFront.x, inFront.y, 0.4}}, FORWARDS, STOP_AT_END);
    } else {
        turnToFace(inFront);
        followPathThrough({{inFront.x, inFront.y, 0.4}}, FORWARDS, STOP_AT_END);
    }
    stopAndHold();
    // The flaps share a motor with the lift and are parked only while the lift is down (toggle.cpp): flipped with
    // the pin carried 4 in up they started 30 deg round and swept the toggle twice, to blue (3D sim). So the pin
    // comes down for the flip, as the preload is at a match start.
    liftTo(LIFT_GRAB);
    turnToAngle(onField(0), slowedLimit(1000), true, cappedVolts(12));
    waitForLift(LIFT_GRAB, LIFT_CLOSE_ENOUGH_TO_GRAB, 1000);
    logStep("in front of the bottom toggle");
    // Off the wall as soon as the toggle is over: pressed on it through the whole flip, the flaps rolled the
    // toggle a third face, back to yellow, 1 run in 18. The flaps start once it is on the wall: started as it
    // arrives (LEAVE_EARLY), the first flap was past the toggle before the robot was there, 7 runs in 12 (3D sim).
    // 0.4 in nearer the toggle's middle than the match start's place: there the robot's side is flush with the
    // toggle mount, and backed on 0.77 in further out (0.35 it knew of, 0.42 it did not) a flap jammed and the
    // toggle stayed yellow, 1 run in 24: 60 points (3D sim). The other way there are 2 in to spare.
    backOntoToggleAndFlip({std::clamp(robotOnRoute().x, inFront.x - 0.6, inFront.x + 0.6), START_BOTTOM_TOGGLE.y}, 0, LEAVE_WHEN_OVER);

    // 10. North up the west side of the Cup+Pin on the Midfield's south edge, and at the centre goal from the
    //     south-south-west.
    if (!holdingPin || !timeForAnotherPiece(SKILLS_CENTRE_PIN_S, "the centre goal")) {
        intoTheMidfield();
        return;
    }
    scoreOnGoal(CENTRE_GOAL, LIFT_CENTRE_GOAL, {{-11, -44}, {-11, -22, 0.6}});

    // 11. Round the centre goal's east side to the first yellow Cup+Pin, from the south-south-west; the second
    //     lies 33 in further out. Each is scored from the north-east. The way round passes 12.3 in from the
    //     goal's middle, between it and the red/blue Cup+Pin on the Midfield's east edge: the goal is 3.2 in
    //     across its radius and that Cup+Pin starts 21 in out, so the robot has 2 to 3 in a side there. (Round
    //     the west and north sides, until 2026-12-23, was 10 in longer and 0.44 s slower.) The turn to start it
    //     swings the robot's tail away from the Cup+Pin on the south edge, 10 in behind it. TODO: practice.
    skillsCentreYellows(LIFT_CENTRE_GOAL + LIFT_PER_PIN);
}

// The two yellow Cup+Pins behind the Midfield onto the centre goal, from where the robot has just let a piece go
// on it from the south-south-west. `height`: the lift's height for the first of them.
static void skillsCentreYellows(double height, bool fromSeat) {
    if (!timeForAnotherPiece(SKILLS_CENTRE_FIRST_S, "a yellow Cup+Pin for the centre goal")) {
        if (fromSeat) backAway(2);  // the open claw clear of the pin; still inside the Midfield
        return;
    }
    if (fromSeat) backAway(8);
    stopAndHold();
    turnToFace({6.5, -12.5});
    grabLoosePiece(YELLOW_BEHIND_MIDFIELD, height,
                   {{6.5, -12.5, 0.5}, {12.3, -4, 0.45}, {13.8, 5, 0.45}});
    stopAndHold();
    turnToFace(CENTRE_GOAL);
    scoreOnGoal(CENTRE_GOAL, height);
    if (!timeForAnotherPiece(SKILLS_CENTRE_SECOND_S, "a second yellow Cup+Pin")) {
        backAway(2);
        return;
    }
    backAway(8);
    stopAndHold();
    turnToFace(YELLOW_BY_FAR_CORNER);
    // One run at it, slowed through a point 16 in short of the pick-up. Sprinted the whole 51 in, the position
    // fell 1.5 to 1.9 in behind the robot, the claw's line passed 1.5 in beside the piece and the rollers only
    // just swept it in; 1 run in 12 they did not (3D sim). Slowed to 0.6 there the piece comes in 0.15 in off
    // the claw's middle (0.25 at most, 24 runs), as near as with a full stop and a second look at the piece
    // there (0.09; 0.22 at most), which took 0.3 s more.
    grabLoosePiece(YELLOW_BY_FAR_CORNER, height + LIFT_PER_CUP_PIN, {{31, 31, 0.6}});
    stopAndHold();
    turnToFace(CENTRE_GOAL);
    scoreOnGoal(CENTRE_GOAL, height + LIFT_PER_CUP_PIN);
    backAway(2);  // the open claw clear of the piece it left; still inside the Midfield
}

// The wall stack by the bottom red goal onto that goal, from where the robot has reversed to the run's start.
// Second on that goal, straight after its bare pin: the lift has 6 in to climb for it there, and 27 in as the
// sixth piece, which the robot stood and waited 0.75 s for.
constexpr bool SKILLS_WALL_STACK_SECOND = true;
static void skillsBottomWallStack(double height) {
    stopAndHold();
    turnToAngle(onField(120), slowedLimit(900), true, cappedVolts(12));
    // The reverse off the goal is straight back along the heading the robot sat at, which varies by some
    // degrees, so it ends 13.5 to 16.2 in north of the stack (wanted: 15.75), and aiming it 0.7 in further
    // north changed nothing. Started under 15.0 the run stalled on the bare cup for up to 2 s, 4 runs in 4,
    // and from 15.0 to 15.4 in 3 runs of 7, one of which then let the stack go 1.3 in off the goal (3D sim,
    // 48 runs). So from under 15.4 it backs up along the heading it now faces, which takes it north half as
    // fast as west, to 15.8: no stall in 24 runs.
    double tooFarSouth = (STACK_BY_RED_GOAL_BOTTOM.y + SKILLS_WALL_RUN_NORTH_MIN) - robotOnRoute().y;
    if (tooFarSouth > 0) {
        double back = 2 * (tooFarSouth + SKILLS_WALL_RUN_NORTH_MORE);
        say("Wall stack: the run would start %.2f in too near the wall; %.1f in back first\n", tooFarSouth, back);
        backUpStraight(back);
        logStep("back to the run's start");
    }
    grabWallStack(STACK_BY_RED_GOAL_BOTTOM, height);
    turnToFace(RED_GOAL_BOTTOM);
    scoreOnGoal(RED_GOAL_BOTTOM, height);
    // The grab knocks over the bare Cup next to the stack, which rolls out to lie about 10 in south-east
    // of the robot as it stands at the goal. A turn on the spot within 13 in of it swings the frame's back
    // corner into it (9.8 in from the robot's middle; the Cup is 6.5 in long), and it rolls off across
    // the route to the centre goal: 1 run in 12 lost its centre stack that way. The robot reverses west,
    // tail first, to turn 17 in from the Cup.
    backAway(4, {{SKILLS_AFTER_WALL_STACK.x, SKILLS_AFTER_WALL_STACK.y}});
}

void skills() {
    startAtToggle(START_LEFT_TOGGLE, 90, LIFT_ALLIANCE_GOAL);
    runFor(SKILLS_SECONDS);
    quickHolds(true);
    const double onPin = LIFT_ALLIANCE_GOAL + LIFT_PER_PIN;  // onto a goal that carries one pin; each Cup+Pin after that adds LIFT_PER_CUP_PIN

    // 1. Preload, and 2. the wall stack by the red goal: Red Left 5's start.
    scoreOnGoal(RED_GOAL_LEFT, LIFT_ALLIANCE_GOAL, {{-55.8, -9}});
    backAway(4, {{-52.6, -9.3}});
    stopAndHold();
    turnToAngle(onField(210), slowedLimit(900), true, cappedVolts(12));
    grabWallStack(STACK_BY_RED_GOAL, onPin);
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, onPin);
    int onLeftGoal = 1;  // Cup+Pins on the left red goal's first pin

    // 2b. The wall stack by the left black goal, onto the left red goal too: Solo AWP's run at it, from the same
    //     place, and then 45 in back south to the red goal.
    if (SKILLS_LEFT_WALL_STACK) {
        backAway(6.5);
        stopAndHold();
        turnToFace({-50.1, 3.8});
        grabWallStack(STACK_BY_BLACK_GOAL, onPin + onLeftGoal * LIFT_PER_CUP_PIN, {{-50.1, 3.8}});
        turnToFace(RED_GOAL_LEFT);
        scoreOnGoal(RED_GOAL_LEFT, onPin + onLeftGoal * LIFT_PER_CUP_PIN);
        onLeftGoal++;
    }
    backAway(8);
    stopAndHold();
    turnToFace({-42, -12});

    // 3. Yellow Cup+Pin by the Midfield, the nearest: east past the goal's north side and straight at it, then
    //    west onto the red goal. (It used to go round the goal to the one by the corner first.)
    grabLoosePiece(YELLOW_BY_MIDFIELD, onPin + onLeftGoal * LIFT_PER_CUP_PIN, {{-42, -12}});
    stopAndHold();
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, onPin + onLeftGoal * LIFT_PER_CUP_PIN);
    onLeftGoal++;

    // 4. Yellow Cup+Pin by the corner, in one straight line from 12 in east of the goal (from 8 in the frame
    //    would pass the goal under 2 in off); then north onto the red goal.
    backAway(12);
    stopAndHold();
    turnToFace(YELLOW_BY_CORNER);
    grabLoosePiece(YELLOW_BY_CORNER, onPin + onLeftGoal * LIFT_PER_CUP_PIN);
    stopAndHold();
    turnToFace(RED_GOAL_LEFT);
    scoreOnGoal(RED_GOAL_LEFT, onPin + onLeftGoal * LIFT_PER_CUP_PIN);
    onLeftGoal++;
    bool atLeftGoal = SKILLS_TAIL_FIRST_TO_LOADER;  // still against the left goal: the next match load is fetched tail first
    if (!atLeftGoal) backAway(8);

    // 5. Match load 1 onto the left red goal, from the south: six high, the top of the lift. It goes to the
    //    loader tail first, straight back from the goal (fetchMatchLoadTailFirst()), and so does the next one.
    if (atLeftGoal ? fetchMatchLoadTailFirst(onPin + onLeftGoal * LIFT_PER_CUP_PIN) : fetchMatchLoad(onPin + onLeftGoal * LIFT_PER_CUP_PIN)) {
        turnToFace(RED_GOAL_LEFT);
        scoreOnGoal(RED_GOAL_LEFT, onPin + onLeftGoal * LIFT_PER_CUP_PIN);
        if (!atLeftGoal) backAway(8);
    } else {
        atLeftGoal = false;  // at the loader, which was empty
    }

    // 6 and 7. Match loads 2 to 6 onto the bottom red goal: the bare pin first, into the empty goal.
    int onBottomGoal = 0;
    int load = 2;
    for (; load <= 6; load++) {
        if (!timeForAnotherPiece(SKILLS_LOAD_S + SKILLS_FINISH_S, "another match load")) break;
        bool tailFirst = atLeftGoal;
        atLeftGoal = false;
        double height = onBottomGoal == 0 ? LIFT_ALLIANCE_GOAL : onPin + (onBottomGoal - 1) * LIFT_PER_CUP_PIN;
        if (!(tailFirst ? fetchMatchLoadTailFirst(height) : fetchMatchLoad(height, {}, onBottomGoal > 0))) break;  // the loader was empty: nothing more to wait for. (In one drive only from the bottom goal: from the left goal the run-up would be an 80 deg bend)
        turnToFace(RED_GOAL_BOTTOM);
        scoreOnGoal(RED_GOAL_BOTTOM, height);
        onBottomGoal++;
        bool stackNext = SKILLS_BOTTOM_WALL_STACK && onBottomGoal == (SKILLS_WALL_STACK_SECOND ? 1 : 5);
        if (stackNext) backAway(4, {{STACK_BY_RED_GOAL_BOTTOM.x - 13.85, STACK_BY_RED_GOAL_BOTTOM.y + 17.1}});  // to where the run at the wall stack starts (7b), short of it: the robot runs on 1 in or so
        else backAway(8);
        if (stackNext && SKILLS_WALL_STACK_SECOND) {
            skillsBottomWallStack(onPin + (onBottomGoal - 1) * LIFT_PER_CUP_PIN);
            onBottomGoal++;
        }
    }

    if (atLeftGoal) backAway(8);  // no time for a match load: off the left goal before anything else

    // 7b. The wall stack 21 in south of this goal on top: the sixth piece of its stack (901E, 2026-12-23: the lift
    //     reaches one higher than five). Red Left 5's run at the wall stack by the left red goal, turned to this
    //     wall and taken from the west, where the robot is. It has reversed to that run's start, 14.79 in west and
    //     15.75 in north of the stack: started 2 in east of it, the claw took the bare cup beside the stack
    //     instead, 2 runs in 6; half an inch or more nearer the wall, the drive in stalled on that cup for up to
    //     2 s, 4 runs in 12. (The reverse to that start overruns by an inch, so it aims an inch short.)
    //     Here only with SKILLS_WALL_STACK_SECOND off: the route in use takes it second, in the loop above.
    //     (It was last until 2026-12-24: the grab knocks over the bare cup on its near side, which then rolls
    //     about, and taken second that cup once lay beside the goal for a later placement and held the robot
    //     1.4 in short of it, 1 run in 12. In the route as it now is that has not happened in 96 runs.)
    if (SKILLS_BOTTOM_WALL_STACK && !SKILLS_WALL_STACK_SECOND && onBottomGoal == 5 &&
        timeForAnotherPiece(SKILLS_WALL_STACK_S + SKILLS_LOAD_7_S + SKILLS_FINISH_S + SKILLS_CENTRE_PIN_S, "the bottom goal's wall stack")) {
        skillsBottomWallStack(onPin + 4 * LIFT_PER_CUP_PIN);
    }

    skillsEnding(load == 7);  // match load 7 is the bare pin only if the six before it were taken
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
    // The older routes (moves_simple.cpp), then Skills.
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
// RW's list holds 16, and there are 17 autons. It gets the twelve roller-claw
// match autons and Skills. To simulate an older route instead, set OLDER_ROUTES:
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
        bool isOlder = run == redLeft3 || run == redRight2 || run == blueLeft3 || run == blueRight2;
        if (isOlder == wantOlder) addAuton(autons[i].name, run);
    }
}
#endif
