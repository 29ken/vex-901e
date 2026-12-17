// The moves Red Left 4, Red Left 5 and Solo AWP are built from (routes.cpp).
//
// Each move is a short list of RW's drive calls (followPath, driveTo, curveCircle,
// moveToPoint, setPose) with the lift and the claw worked in between.
// Every number to tune at practice is in the block just below.
#include "auton.hpp"

namespace auton {

// ============================================================================
// NUMBERS TO TUNE AT PRACTICE
// Distances in inches, speeds in inches a second, angles in degrees, volts 0 to 12.
// A "fraction" is a fraction of TOP_SPEED.
// ============================================================================

// ---- grabLoosePiece: picking up a loose Cup+Pin without stopping ----
// The rollers meet the piece 2.6 in before it is at the claw point and have to
// pull it in faster than the robot arrives: their rims run at about 40 in/s with
// no load (200 rpm, 24:12 sprockets, 2 in wheels). TODO: practice
constexpr double GRAB_SPEED = 45;          // the robot's speed through the piece
constexpr double GRAB_SLOW_BEFORE = 6.5;   // already down to GRAB_SPEED this far before the piece is at the claw point
constexpr double GRAB_ROLL_PAST = 1.0;     // keeps rolling this far past where the piece stood
constexpr double GRAB_LIFT_EARLY = 0.75;   // the lift may start up once the piece is within this of the claw point

// ---- scoreOnGoal ----
constexpr double SCORE_SLOW_FROM = 8;         // slows down this far before the claw is over the goal...
constexpr double SCORE_SLOW_FRACTION = 0.7;   // ...to this fraction
constexpr double SCORE_AIM_PAST = 0.5;        // aims this far past the goal: RW's path follower stops up to 1 in short
constexpr double SCORE_PRESS_VOLTS = 3;       // a light press onto the goal while the claw lets go
// With the robot pressed onto a goal, the goal's centre is this far ahead of the
// robot's centre, so the robot's position is set from the goal's. TODO: practice.
// Measure it (the aligner's notch is 3.24 in radius about the claw point and a
// goal's base is 2.81 in across the flats, 3.22 on the diagonals: 5.82 to 6.23).
constexpr double GOAL_FROM_CENTRE_WHEN_SEATED = 6.0;
constexpr double SEATED_ONLY_WITHIN = 3.0;    // no position reset if RW thinks the claw is further than this from the goal

// ---- backAway ----
constexpr double BACK_AWAY_SPEED = 30;         // the straight part is short: any faster and the robot runs past the end
constexpr double BACK_AWAY_THEN_SPEED = 42;    // the reverse path after it
constexpr double LIFT_DOWN_AFTER_BACKING = 2;  // the open claw is clear of the piece it left this far back. TODO: practice

// ---- grabWallStack ----
// The robot runs in at an angle, swings to face the stack, and pushes straight in.
constexpr double WALL_RUN_IN_DEG = 60;            // the run-in's angle off square to the wall
constexpr double WALL_GRAB_DEG = 22;              // the robot's angle off square when it has the stack (17 to 27 works on paper)
constexpr double WALL_LINE_UP_BACK = 10;          // lines up on the run-in line this far before the swing starts
constexpr double WALL_LINE_UP_SKIP_WITHIN = 4;    // already this close to the line-up point: leaves it out of the path
constexpr double WALL_LINE_UP_FRACTION = 0.6;     // speed past the line-up point
constexpr double WALL_SWING_START_FRACTION = 0.25;  // speed arriving where the swing starts
// A robot that curves in to the run-in without stopping (Solo AWP) doesn't end on it. In the simulator:
constexpr double WALL_CURVING_IN_STOPS_SHORT = 1;   // the path follower stops this far before the path's end, so the path runs that far on
constexpr double WALL_CURVING_IN_ENDS_WIDE = 1.2;   // and the swing ends this far along the wall, toward where the robot came from. Change it
                                                    // if that route's stacks end off-centre the same way every time. TODO: practice
constexpr double WALL_LINED_UP_WITHIN_DEG = 10;     // stopped and facing within this of the run-in's heading counts as lined up: neither correction
constexpr double WALL_SWING_RADIUS = 5;           // the swing's radius, at the robot's centre. TODO: practice
constexpr double WALL_SWING_VOLTS = 8;
constexpr int WALL_SQUARE_UP_MS = 300;            // lined up only: time limit for the turn on the spot that squares up to WALL_GRAB_DEG after the swing
constexpr double WALL_BACK_OUT_VOLTS = 12;
constexpr double WALL_BACK_OUT_TO_TOGGLE_CUT_DEG = 10;  // a back-out that a toggle follows is cut off this far early and coasts the rest,
                                                  // so it ends parallel to the wall and not still turning
constexpr double WALL_SWING_CLOSE_ENOUGH_DEG = 3; // the swing is cut off this far before WALL_GRAB_DEG: the robot coasts the rest
constexpr double WALL_PUSH = 1.5;                 // the swing ends about this far back from the stack; the push is at most twice this
constexpr double WALL_PUSH_STOP_SHORT = 0;        // raise it if the robot bumps the wall (in the simulator it stops 0.3 in short by itself)
constexpr double WALL_PUSH_VOLTS = 6;
constexpr int WALL_PUSH_MS = 500;                 // time limit for the push
// Fixed by the field and the robot's CAD:
constexpr double STACK_FROM_WALL = 1.62;          // a wall stack's centre from the wall's face
constexpr double BRACE_TIP_FROM_CENTRE_LINE = 5.77;  // a front brace's tip: the part of the frame that would touch the wall

// ---- backOntoToggleAndFlip ----
// The robot backs straight, then round one arc that ends square to the wall, then
// straight onto it. In the simulator it reaches the wall about 5 degrees short of
// square, still turning toward it, and the press flattens it within 0.2 s. All of
// these were found in the simulator. TODO: practice
// How many flips of the flapper turn a yellow toggle to our colour. The same
// number for the toggle the robot starts on and for a second one.
// By the official field CAD, red's two toggles are the mirror image of blue's
// two (the same three-sided bar, turned end for end), so whatever number is
// right for red is right for blue. Which number that is, 1 or 2, the CAD can't
// say (it has no colours) and no robot of ours has flipped a toggle yet.
// TODO: practice, on a red toggle and on a blue one.
constexpr int TOGGLE_FLIPS_RED = 1;
constexpr int TOGGLE_FLIPS_BLUE = 1;
constexpr double TOGGLE_STRAIGHT_VOLTS = 8;       // the straight reverse before the arc, if the arc needs one
constexpr double TOGGLE_ROLLS_ON = 2.5;           // the arc is started this far early: the robot rolls on straight while the arc gets going
constexpr double TOGGLE_ARC_VOLTS = 8;            // the arc. Faster and it is still spinning when it reaches the wall
constexpr double TOGGLE_ARC_STOP_EARLY_DEG = 28;  // the arc is cut off this far short of square: the robot turns on that far by itself
constexpr double TOGGLE_ARC_ENDS_OUT = 1.0;       // the arc is planned to end this far out from the wall; the rest is straight back
constexpr double TOGGLE_ARC_MIN_RADIUS = 3.5;     // no arc if it would have to be tighter than this...
constexpr double TOGGLE_ARC_MAX_RADIUS = 40;      // ...or wider than this: straight back instead
constexpr double TOGGLE_REVERSE_VOLTS = 9;        // the last straight reverse onto the wall
constexpr int TOGGLE_REVERSE_MS = 750;            // time limit for it
constexpr double TOGGLE_PRESS_VOLTS = 4;          // the press onto the wall, held through the flip
constexpr int TOGGLE_PRESS_MS = 40;               // pressing before the flapper starts
constexpr double TOGGLE_SQUARE_WITHIN_DEG = 4;    // the position reset only happens if the robot is this square to the wall

// ---- followPathThrough ----
constexpr double SLOW_ONLY_NEAR = 10;             // a slow point only limits the speed from this far before it (about a braking distance)

// ---- curveUntilHeading (the wall stack's back-out, the arc onto a toggle) ----
constexpr double CURVE_ASK_EXTRA_DEG = 40;        // RW's curveCircle() is asked for this much more than wanted, so it doesn't slow down first

// ---- stopAndHold, turnToFace ----
constexpr int HOLD_STILL_MS = 100;
constexpr double TURN_CLOSE_ENOUGH_DEG = 4;       // a turn is cut off this far before its heading

// ============================================================================
// Small helpers
// ============================================================================

// The four starts. Every route is written once, for red starting on the left
// wall's toggle. The other three autons set these and run that same route: every
// point and heading a route gives goes through onField() on its way to RW.
//   rightSide  starting on the bottom wall's toggle instead: the route mirrored
//              across the diagonal through red's corner, (x, y) -> (y, x). Every
//              turn goes the other way, so this assumes the robot turns left as
//              well as it turns right.
//   blue       the blue alliance: the route turned half a turn about the field's
//              centre, (x, y) -> (-x, -y). Turns go the same way as red's.
bool blue = false;
bool rightSide = false;
Pt onField(Pt routePoint) {
    Pt p = routePoint;
    if (rightSide) std::swap(p.x, p.y);
    if (blue) { p.x = -p.x; p.y = -p.y; }
    return p;
}
double onField(double routeHeading) {
    double heading = routeHeading;
    if (rightSide) heading = 90 - heading;
    if (blue) heading += 180;
    return std::fmod(heading + 360, 360);
}
// The mirror and the half turn each undo themselves, so onField() also takes the field back to the route.
Pt robotOnRoute() { return onField({x_pos, y_pos}); }

double distanceTo(Pt fieldPoint) { return std::hypot(fieldPoint.x - x_pos, fieldPoint.y - y_pos); }
double degreesApart(double headingA, double headingB) { return std::fabs(std::remainder(headingA - headingB, 360.0)); }
int timeLimitMs(double inches) { return static_cast<int>(600 + 30 * inches); }

// The point `inches` from `from` in the compass direction `heading` (negative inches: the other way).
static Pt stepFrom(Pt from, double heading, double inches) {
    double h = heading * M_PI / 180;
    return {from.x + std::sin(h) * inches, from.y + std::cos(h) * inches};
}

// The point `inches` short of `target` on the straight line from `comingFrom`.
static Pt shortOf(Pt target, Pt comingFrom, double inches) {
    double length = std::max(std::hypot(target.x - comingFrom.x, target.y - comingFrom.y), 0.01);
    return {target.x - (target.x - comingFrom.x) / length * inches, target.y - (target.y - comingFrom.y) / length * inches};
}

// Prints how long each step took, to the PROS terminal (and the simulator's).
static std::uint32_t stepStartedMs = 0;
void logStep(const char* what) {
    std::uint32_t now = pros::millis();
    say("  %5.2f s  +%4u ms  %s\n", now / 1000.0, now - stepStartedMs, what);
    stepStartedMs = now;
}

// How far the lift still has to go to be within `closeEnough` of `target` (0 if its encoders can't be read).
double liftDegreesLeft(double target, double closeEnough) {
    double now = liftPosition();
    if (!std::isfinite(now)) return 0;
    return std::max(0.0, std::fabs(target - now) - closeEnough);
}

void waitForLift(double target, double closeEnough, int timeoutMs) {
    std::uint32_t started = pros::millis();
    while (liftDegreesLeft(target, closeEnough) > 0 && pros::millis() - started < static_cast<std::uint32_t>(timeoutMs)) {
        pros::delay(10);
    }
}

// Turns on the spot to face a point a route gives: RW's turnToAngle(), cut off
// TURN_CLOSE_ENOUGH_DEG early. Left to finish, RW holds the robot within a degree
// for a moment before it returns, about 0.3 s; the drive that follows steers anyway.
static double turnToHeading = 0;
static void turnOnTheSpot() { turnToAngle(turnToHeading, 900); }
void turnToFace(Pt routePoint) {
    Pt p = onField(routePoint);
    turnToHeading = std::atan2(p.x - x_pos, p.y - y_pos) * 180 / M_PI;
    double toTurn = degreesApart(getInertialHeading(), turnToHeading);
    runAsync(turnOnTheSpot);
    waitUntilTurned(toTurn - TURN_CLOSE_ENOUGH_DEG);  // RW's wait: returns when it has turned this far, or the turn ends
    cancelMotion();
    logStep("turned");
}

// Every RW move starts by letting the motors coast, so a robot that is still
// rolling when a turn starts keeps going about 1 in into the turn. This stops it first.
void stopAndHold() {
    driveChassis(0, 0);
    stopChassis(pros::MotorBrake::hold);
    pros::delay(HOLD_STILL_MS);
}

// RW's curveCircle(), cut off from here when the robot is `cutEarlyDeg` short of
// `routeHeading`. Left to finish by itself, curveCircle() slows down as it nears
// its heading and then holds still for a moment. `askExtraDeg` asks it for a
// heading that much further on, so it is still at full power when it is cut off.
// radius > 0: the circle's centre is on the robot's right, as the route is
// written. On a right-side start it is on the robot's left (the route is mirrored).
static double curveToHeading = 0, curveRadius = 0, curveVolts = 0;
static void curveOnItsOwn() { curveCircle(curveToHeading, curveRadius, 1200, true, curveVolts); }
static void curveUntilHeading(double routeHeading, double radius, double volts, double cutEarlyDeg, double askExtraDeg) {
    double heading = onField(routeHeading);
    double toTurn = std::remainder(heading - getInertialHeading(), 360.0);  // + : clockwise
    curveToHeading = heading + (toTurn > 0 ? askExtraDeg : -askExtraDeg);
    curveRadius = rightSide ? -radius : radius;
    curveVolts = volts;
    runAsync(curveOnItsOwn);
    waitUntilTurned(std::fabs(toTurn) - cutEarlyDeg);  // RW's wait: returns when it has turned this far, or the curve ends
    cancelMotion();
    waitForMotion();
    // RW's driveTo() and curveCircle() carry on from the heading RW remembers: make
    // it the one wanted, not the one asked for. (RW counts turns: 370 is not 10.)
    double now = getInertialHeading();
    correct_angle = now + std::remainder(heading - now, 360.0);
}

// One smooth curve from where the robot is through `points` (as the route gives them):
// RW's pathFromPoints() makes the curve and RW's followPath() drives it. It
// slows for bends by itself.
void followPathThrough(const std::vector<Waypoint>& points, bool backwards, bool stopAtEnd, double topSpeed) {
    std::vector<Waypoint> fieldPoints;
    fieldPoints.emplace_back(x_pos, y_pos, 1.0);  // starts where the robot is
    for (const Waypoint& point : points) {
        Pt p = onField({point.x, point.y});
        Waypoint last = fieldPoints.back();
        double fromLast = std::hypot(p.x - last.x, p.y - last.y);
        if (fromLast < 0.75) continue;  // on top of the last point
        // RW blends a slower point's speed limit back along the whole stretch from the
        // point before it, so a slow point 50 in away slows the robot all the way there.
        // This extra point keeps the stretch at full speed until SLOW_ONLY_NEAR before
        // it. RW's speed plan still brakes in time (profile_max_accel).
        if (point.speed < last.speed && fromLast > 1.5 * SLOW_ONLY_NEAR) {
            double f = 1 - SLOW_ONLY_NEAR / fromLast;
            fieldPoints.emplace_back(last.x + (p.x - last.x) * f, last.y + (p.y - last.y) * f, last.speed);
        }
        fieldPoints.emplace_back(p.x, p.y, point.speed);
    }
    if (fieldPoints.size() < 2) return;
    Path path = pathFromPoints(fieldPoints);
    double timeLimit = 1500 + path.length / 15 * 1000;  // ms: as if it crawled at 15 in/s, plus 1.5 s
    followPath(path, timeLimit, backwards, stopAtEnd, topSpeed);
}

// The top speed for a path through `points` that gets the robot there as the lift
// gets within `closeEnough` of `liftTarget`: it drives slower instead of stopping
// to wait for the lift.
static double topSpeedSoLiftIsReady(const std::vector<Waypoint>& points, double liftTarget, double closeEnough) {
    double liftSeconds = liftDegreesLeft(liftTarget, closeEnough) / LIFT_SPEED_DPS;
    if (liftSeconds <= 0.05) return TOP_SPEED;
    double inches = 0;
    Pt last = robotOnRoute();
    for (const Waypoint& point : points) {
        inches += std::hypot(point.x - last.x, point.y - last.y);
        last = {point.x, point.y};
    }
    return std::clamp(1.2 * inches / liftSeconds, 10.0, TOP_SPEED);  // a path averages about 80% of its top speed
}

// ============================================================================
// The start
// ============================================================================

// Flips the toggle the robot's back is on from yellow to our colour.
static void flipToggleToOurColour() {
    int flips = blue ? TOGGLE_FLIPS_BLUE : TOGGLE_FLIPS_RED;
    for (int i = 0; i < flips; i++) flipToggle();
}

// The robot starts with its back against the wall at a toggle, holding the
// preload. The next move has to drive off the wall: a toggle only counts once no
// robot touches it.
void startAtToggle(Pt robotCentre, double heading, double firstLift) {
    Pt centre = onField(robotCentre);
    setPose(centre.x, centre.y, onField(heading));
    // The terminal's messages name goals and pieces as the route does, for Red Left.
    say("Start: %s %s, at (%.2f, %.2f) facing %.0f\n", blue ? "blue" : "red", rightSide ? "right" : "left", centre.x, centre.y, onField(heading));
    mclEnable(true);  // the distance sensors keep x and y right from here on (mcl.hpp)
    stepStartedMs = pros::millis();
    clawGrab();  // the preload goes in the claw before the match
    flipToggleToOurColour();
    logStep("toggle");
    liftTo(firstLift);  // not during the flip: the ratchet motor drives both the winch and the flapper
}

// ============================================================================
// Picking up a loose Cup+Pin
// ============================================================================

// The robot doesn't stop: the rollers are already turning, the path slows to
// GRAB_SPEED and runs straight through the piece, and the next move carries on
// from that speed. The straight run at the piece comes from the last `through`
// point (or from the robot, with none).
// The rollers take a piece whose centre is within 1.17 in of the robot's centre
// line for certain, and sweep one in from about 2 in.
void grabLoosePiece(Pt piece, double nextLift, std::vector<Waypoint> through) {
    liftTo(LIFT_GRAB);
    clawGrab();  // rollers pulling in all the way there

    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};
    Pt slowBy = shortOf(piece, comingFrom, CLAW_REACH + GRAB_SLOW_BEFORE);
    Pt rollTo = shortOf(piece, comingFrom, CLAW_REACH - GRAB_ROLL_PAST);
    through.push_back({slowBy.x, slowBy.y, GRAB_SPEED / TOP_SPEED});
    through.push_back({rollTo.x, rollTo.y, GRAB_SPEED / TOP_SPEED});

    // The lift starts up as soon as the claw's sensor sees the piece, or the robot is close enough that it must be in.
    Pt pieceOnField = onField(piece);
    autograbArmNear(pieceOnField.x, pieceOnField.y, CLAW_REACH + GRAB_LIFT_EARLY, nextLift);
    // The lift has to be down before the claw gets there.
    followPathThrough(through, FORWARDS, KEEP_ROLLING, topSpeedSoLiftIsReady(through, LIFT_GRAB, LIFT_CLOSE_ENOUGH_TO_GRAB));

    char how = autograbHow();  // 's' the sensor saw it, 'o' by the robot's position, 0 neither
    double when = how ? autograbWhenMs() / 1000.0 : pros::millis() / 1000.0;
    autograbArm(false);
    mclTaken(pieceOnField.x, pieceOnField.y);  // tells the distance sensors' map the piece is gone
    liftTo(nextLift);  // rises on the way to the goal
    logStep("took it rolling");
    say("Grab %s: %s at %.2f s\n", piece.name, how == 's' ? "sensor saw it" : how == 'o' ? "in by position" : "no trigger before the end of the path", when);
}

// ============================================================================
// Scoring on a goal
// ============================================================================

// Seated on a goal, the robot knows where it is: the claw opening's arms sit
// either side of the goal and the aligner's notch stops against its base, so the
// goal's centre is GOAL_FROM_CENTRE_WHEN_SEATED ahead of the robot's centre. The
// goal's place on the field is known, so that gives x and y (the IMU gives the
// heading). `clawMissOnArrival`: how far RW had the claw from the goal when the
// robot arrived; too far and it probably isn't seated, so nothing is reset.
static void setPositionFromGoal(Pt goal, double clawMissOnArrival) {
    if (clawMissOnArrival > SEATED_ONLY_WITHIN) {
        say("Goal seat: RW had the claw %.1f in from the goal, no reset\n", clawMissOnArrival);
        return;
    }
    double heading = getInertialHeading();
    Pt centre = stepFrom(onField(goal), heading, -GOAL_FROM_CENTRE_WHEN_SEATED);
    say("Goal seat: (%.2f, %.2f) -> (%.2f, %.2f)\n", x_pos, y_pos, centre.x, centre.y);
    setPose(centre.x, centre.y, heading);
}

// A path through `through` that slows into the goal and stops with the claw over
// it, then lets go. The straight run into the goal comes from the last `through`
// point (or from the robot, with none).
void scoreOnGoal(Pt goal, double liftHeight, std::vector<Waypoint> through) {
    liftTo(liftHeight);  // usually already on its way up

    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};
    bool roomToSlowDown = std::hypot(goal.x - comingFrom.x, goal.y - comingFrom.y) > CLAW_REACH + SCORE_SLOW_FROM + 2;
    Pt slowBy = shortOf(goal, comingFrom, CLAW_REACH + SCORE_SLOW_FROM);
    Pt stopAt = shortOf(goal, comingFrom, CLAW_REACH - SCORE_AIM_PAST);
    if (roomToSlowDown) through.push_back({slowBy.x, slowBy.y, SCORE_SLOW_FRACTION});
    through.push_back({stopAt.x, stopAt.y, SCORE_SLOW_FRACTION});

    followPathThrough(through, FORWARDS, STOP_AT_END, topSpeedSoLiftIsReady(through, liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE));
    if (liftDegreesLeft(liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE) > 0) {
        waitForLift(liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE, 1500);
        logStep("lift");
    }
    logStep("in");

    clawRelease();
    // While the claw lets go, press lightly onto the goal: the path follower can
    // stop up to an inch short, and the position reset is only right once the
    // aligner is against the goal's base. Costs no time.
    Pt claw = stepFrom({x_pos, y_pos}, getInertialHeading(), CLAW_REACH);  // where RW has the claw
    Pt goalOnField = onField(goal);
    double clawMissOnArrival = std::hypot(claw.x - goalOnField.x, claw.y - goalOnField.y);
    driveChassis(SCORE_PRESS_VOLTS, SCORE_PRESS_VOLTS);
    pros::delay(CLAW_LET_GO_MS);
    driveChassis(0, 0);
    setPositionFromGoal(goal, clawMissOnArrival);
    logStep("release");
    say("Scored on %s\n", goal.name);
}

// Backs away from the goal it just scored on: `inchesStraight` straight back
// (the claw's arms are around the goal), then a reverse path through
// `thenThrough`, which swings the nose toward what comes next. The lift comes
// down once the claw is clear of the piece it left. Ends still rolling
// backwards: the next line must be a drive, or stopAndHold() and a turn.
void backAway(double inchesStraight, std::vector<Waypoint> thenThrough) {
    double heading = getInertialHeading();
    Pt clawClear = onField(stepFrom({x_pos, y_pos}, heading, -std::min(LIFT_DOWN_AFTER_BACKING, inchesStraight)));
    Pt straightEnd = onField(stepFrom({x_pos, y_pos}, heading, -inchesStraight));  // followPathThrough() takes route coordinates

    followPathThrough({{clawClear.x, clawClear.y}}, BACKWARDS, KEEP_ROLLING, BACK_AWAY_SPEED);
    liftTo(LIFT_GRAB);
    // It brakes to a stop at the end: what comes next is a turn or a drive forwards.
    followPathThrough({{straightEnd.x, straightEnd.y}}, BACKWARDS, thenThrough.empty() ? STOP_AT_END : KEEP_ROLLING, BACK_AWAY_SPEED);
    if (!thenThrough.empty()) followPathThrough(thenThrough, BACKWARDS, STOP_AT_END, BACK_AWAY_THEN_SPEED);
    logStep("back away");
}

// ============================================================================
// Taking a Cup+Pin stack off a wall
// ============================================================================

// Why it isn't a straight drive at the wall (V4 CAD and the official field CAD):
//  - The rollers lead the frame by 1.28 in, so the front can't go flat on the
//    wall. It doesn't have to: the rollers only need to meet the stack.
//  - A bare cup stands either side of every wall stack, touching it. The three
//    are 9.5 in wide and the claw's opening is 6.74.
//  - The goal is 21.54 in in front of the stack and the robot is 16.06 in long
//    with the rollers, so it can't come in square: its tail would be on the goal.
// So:
//  1. It runs in at WALL_RUN_IN_DEG off square, which takes its tail past the goal.
//  2. It swings toward the wall on a tight curve to WALL_GRAB_DEG off square,
//     facing the stack from about WALL_PUSH back.
//  3. It pushes straight in, gently, until the stack is in the rollers' grip
//     (stackAheadAtGrab()). They pull it out of the row.
//  4. It backs out on round the same circle until it has room to turn (below).
// Two ways to arrive (the function tells which by how the robot is facing):
//  - Lined up (Left 4, Left 5): the route stops the robot at the line-up point,
//    WALL_LINE_UP_BACK before the swing, facing down the run-in. It drives the
//    run-in straight, swings, and squares up to the grab heading with a short
//    turn on the spot. In the simulator the tail passes the goal 1.3 to 1.7 in
//    clear and the stack ends within 0.6 in of the claw's centre line.
//  - Curving in (Solo AWP, which has no time to stop): the robot bends onto the
//    run-in from wherever it was. Faster, but the tail passes the goal as little
//    as 0.3 in clear, and it needs the two WALL_CURVING_IN corrections above.
// Either way the brace nearest the wall ends 0.3 in into where the flanking cup
// stands (it nudges it).
// More square takes room from the goal (0.15 in a degree); under 17 degrees the
// rollers would reach the wall before the brace, and past 27 the brace reaches
// the wall before the rollers reach the stack.
// Nothing here feels the wall or the stack, so it is only as good as the robot's
// own idea of where it is: about an inch. It must not press on the wall either:
// on omni wheels a corner pressed on a wall at an angle slides along it.
//
// Backing out. The robot can't turn on the spot where it grabs, or anywhere
// between the wall and the goal. From the CAD:
//  - Wall face to the goal's centre is 23.16 in and the goal's base reaches 3.22
//    from its centre, so the gap is 19.94 in.
//  - The frame's front corners are 9.25 in from the robot's turning centre, so a
//    turn on the spot sweeps a circle 18.50 in across: 1.44 in to spare in the
//    whole gap. At the grab the centre is about 9.1 in from the wall: under 9.25.
// So it reverses round the circle it swung in on (5 in radius, its centre 7.3 in
// from the wall), tail first along the wall and away from the goal, from 22
// degrees off square to `backOutDeg`. On paper:
//  - to BACK_OUT_TO_TURN (125 degrees): the robot's centre moves 9.0 in and ends
//    11.4 in from the wall, 10.5 in along it from the stack and 15.8 in from the
//    goal's centre, facing within about 13 degrees of the goal. A turn on the
//    spot there clears the goal by 3.3 in and the wall by 2.1. (100 degrees is
//    the least that leaves room to turn: 1.4 in from the goal, 2.9 from the wall.)
//  - to BACK_OUT_ALONG_WALL (90 degrees): it ends 12.3 in from the wall, parallel
//    to it, tail toward where it is going. backOntoToggleAndFlip() carries on from there.
//  - on the way round, the tail's far corner passes the goal 1.8 in clear and
//    the nose's far corner 1.3 in clear;
//  - the brace nearest the wall sweeps through where the flanking cup stands and
//    pushes it about 1.5 in along the wall.
// In the simulator's 20 runs of Solo AWP (three wall stacks each) the frame comes
// no nearer a goal than 0.67 in anywhere in the route.

// How far ahead of the robot's centre the stack is when the robot, WALL_GRAB_DEG
// off square, has the tip of a front brace just touching the wall: 7.72 in at
// 22 degrees, 0.3 in ahead of the rollers' axles.
static double stackAheadAtGrab() {
    double offSquare = WALL_GRAB_DEG * M_PI / 180;
    double centreFromWall = ROBOT_FRONT * std::cos(offSquare) + BRACE_TIP_FROM_CENTRE_LINE * std::sin(offSquare);
    return (centreFromWall - STACK_FROM_WALL) / std::cos(offSquare);
}

// The robot comes at the stack from the side the last `through` point is on (or
// the robot itself, with none).
void grabWallStack(Pt stack, double nextLift, std::vector<Waypoint> through, double backOutDeg) {
    // Everything here is as the route is written (Red Left). Which wall, and from which side along it?
    bool onLeftWall = std::fabs(stack.x) > std::fabs(stack.y);  // otherwise the bottom wall
    double facingWall = onLeftWall ? 270 : 180;
    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};
    bool wallOnRight = onLeftWall ? comingFrom.y > stack.y : comingFrom.x < stack.x;  // as the robot runs in
    int side = wallOnRight ? +1 : -1;
    double runInHeading = facingWall - side * WALL_RUN_IN_DEG;
    double grabHeading = facingWall - side * WALL_GRAB_DEG;
    double towardWall = side * 90;  // added to the robot's heading: the direction of its wall side
    // Stopped and facing down the run-in, the robot drives it straight and ends on it. Curving in, it needs the two corrections.
    bool linedUp = through.empty() && degreesApart(getInertialHeading(), onField(runInHeading)) <= WALL_LINED_UP_WITHIN_DEG;

    // The points, worked back from the stack.
    Pt aim = linedUp ? stack : stepFrom(stack, facingWall + side * 90, WALL_CURVING_IN_ENDS_WIDE);
    Pt swingEnd = stepFrom(aim, grabHeading, -(stackAheadAtGrab() + WALL_PUSH));
    Pt swingCentre = stepFrom(swingEnd, grabHeading + towardWall, WALL_SWING_RADIUS);
    Pt swingStart = stepFrom(swingCentre, runInHeading + towardWall, -WALL_SWING_RADIUS);
    Pt lineUp = stepFrom(swingStart, runInHeading, -WALL_LINE_UP_BACK);
    Pt runInEnd = linedUp ? swingStart : stepFrom(swingStart, runInHeading, WALL_CURVING_IN_STOPS_SHORT);

    liftTo(LIFT_GRAB);
    clawGrab();  // rollers pulling in from here on: the stack only has to meet them

    // 1. Run in: through the line-up point and down the run-in line to where the swing starts.
    double fromLineUp = distanceTo(onField(lineUp));
    bool alreadyLinedUp = fromLineUp <= WALL_LINE_UP_SKIP_WITHIN;  // at the line-up point already
    say("Wall stack: %.2f in from the line-up point (%.2f, %.2f)%s\n", fromLineUp, lineUp.x, lineUp.y, linedUp ? ", lined up" : alreadyLinedUp ? ", curving in" : ", curving in through it");
    if (!alreadyLinedUp) through.push_back({lineUp.x, lineUp.y, WALL_LINE_UP_FRACTION});
    through.push_back({runInEnd.x, runInEnd.y, WALL_SWING_START_FRACTION});
    followPathThrough(through, FORWARDS, STOP_AT_END);
    logStep("to the wall stack");

    // 2. Swing to face the stack, cut off just before the heading: the robot coasts the rest,
    //    and a few degrees more. Lined up, there is time to turn those back.
    curveUntilHeading(grabHeading, side * WALL_SWING_RADIUS, WALL_SWING_VOLTS, WALL_SWING_CLOSE_ENOUGH_DEG, 0);
    if (linedUp) turnToAngle(onField(grabHeading), WALL_SQUARE_UP_MS);
    driveChassis(0, 0);
    logStep("swung to face it");

    // 3. Push straight in, from wherever the swing really ended, until the stack is stackAheadAtGrab() ahead.
    double push = std::clamp(distanceTo(onField(aim)) - stackAheadAtGrab() - WALL_PUSH_STOP_SHORT, 0.0, 2 * WALL_PUSH);
    driveTo(push, WALL_PUSH_MS, true, WALL_PUSH_VOLTS);
    driveChassis(0, 0);
    // The rollers pull the stack out of the row. The claw's sensor says when
    // it's really there (the simulator's can't see pieces).
    autograbArm(true);
    autograbWait(CLAW_PULL_IN_MS);
    bool sensorSawIt = autograbHow() == 's';
    logStep("pushed onto the stack");
    // Only if the sensor saw it: a stack left at the wall still blocks the distance sensors.
    if (sensorSawIt) mclTaken(onField(stack).x, onField(stack).y);
    liftTo(nextLift);  // rises while it backs out and turns

    // 4. Back out: RW's curveCircle() backwards, on round the circle it swung in on, until
    //    the robot is `backOutDeg` off square (see "Backing out" above).
    double backOutHeading = facingWall - side * backOutDeg;
    if (backOutDeg > BACK_OUT_ALONG_WALL) {
        curveUntilHeading(backOutHeading, side * WALL_SWING_RADIUS, WALL_BACK_OUT_VOLTS, 0, CURVE_ASK_EXTRA_DEG);  // at full power to the end: a turn or a drive comes next
    } else {
        curveUntilHeading(backOutHeading, side * WALL_SWING_RADIUS, WALL_BACK_OUT_VOLTS, WALL_BACK_OUT_TO_TOGGLE_CUT_DEG, 0);  // slowing into it: a toggle comes next
    }
    logStep("wall stack");
    say("Grab %s: %s\n", stack.name, sensorSawIt ? "sensor saw it" : "no sensor reading");
}

// ============================================================================
// A second toggle
// ============================================================================

// Backs onto a toggle from wherever the robot is, square to the wall, and flips
// it. `robotCentreAtToggle` and `heading` are as in startAtToggle(). With its
// back flat on the wall the robot also knows its distance from that wall, so
// that coordinate is reset.
// The next move has to drive forward off the wall: a toggle only counts once no
// robot touches it, and for the Autonomous Win Point the robot must not end
// touching the wall.
void backOntoToggleAndFlip(Pt robotCentreAtToggle, double heading) {
    // Where the robot is, as seen from its place at the toggle:
    //   toTheSide    how far it is to the right of the line it has to back down,
    //   outFromWall  how far it still is from having its back on the wall,
    //   toTurn       how far it still has to turn (+ : anticlockwise).
    Pt robot = robotOnRoute();
    double h = heading * M_PI / 180;
    double dx = robot.x - robotCentreAtToggle.x, dy = robot.y - robotCentreAtToggle.y;
    double toTheSide = dx * std::cos(h) - dy * std::sin(h);
    double outFromWall = dx * std::sin(h) + dy * std::cos(h);
    double toTurn = std::remainder(onField(getInertialHeading()) - heading, 360.0);

    // One arc backwards ends square to the wall and in line with the toggle
    // (RW's curveCircle). If that arc would reach the wall too soon, the robot
    // first backs straight, the way it is facing, until the arc fits. Both are
    // planned here, once; the straight is cut TOGGLE_ROLLS_ON short because the
    // robot is still rolling straight while the arc gets going.
    double turn = std::fabs(toTurn) * M_PI / 180;
    bool towardTheLine = toTheSide * toTurn > 0;  // backing takes it toward the line, not away
    double arcNeedsOut = std::fabs(toTheSide) * std::sin(turn) / (1 - std::cos(turn) + 1e-9);  // how far out from the wall the arc has to start, from this far to the side
    double straightFirst = towardTheLine ? std::max(0.0, arcNeedsOut - (outFromWall - TOGGLE_ARC_ENDS_OUT)) : 0;
    double sideLeftForArc = std::fabs(toTheSide) - straightFirst * std::sin(turn);
    double radius = (toTheSide > 0 ? 1 : -1) * sideLeftForArc / (1 - std::cos(turn) + 1e-9);  // + : the circle's centre is on the robot's right
    bool arcFits = towardTheLine && std::fabs(radius) >= TOGGLE_ARC_MIN_RADIUS && std::fabs(radius) <= TOGGLE_ARC_MAX_RADIUS;
    say("Toggle: %.1f in to the side, %.1f in out, %.1f deg to turn: straight back %.1f, arc radius %.1f%s\n", toTheSide, outFromWall, toTurn, straightFirst, radius, arcFits ? "" : " (no arc)");
    if (arcFits && straightFirst > TOGGLE_ROLLS_ON + 0.5) {
        driveTo(-(straightFirst - TOGGLE_ROLLS_ON), timeLimitMs(straightFirst), KEEP_ROLLING, TOGGLE_STRAIGHT_VOLTS);
    }
    if (arcFits) curveUntilHeading(heading, radius, TOGGLE_ARC_VOLTS, TOGGLE_ARC_STOP_EARLY_DEG, CURVE_ASK_EXTRA_DEG);
    logStep("to the toggle");

    // Straight back onto the wall: RW's moveToPoint(), backwards.
    Pt intoWall = onField(stepFrom(robotCentreAtToggle, heading, -0.5));  // half an inch past, so it gets there
    moveToPoint(intoWall.x, intoWall.y, -1, TOGGLE_REVERSE_MS, true, TOGGLE_REVERSE_VOLTS);
    // The move can stop up to an inch short, so press the back onto the wall and
    // keep a light press on through the flip: the flapper has to reach the
    // toggle and its push must not walk the robot off the wall.
    driveChassis(-TOGGLE_PRESS_VOLTS, -TOGGLE_PRESS_VOLTS);
    pros::delay(TOGGLE_PRESS_MS);
    flipToggleToOurColour();
    driveChassis(0, 0);

    // Back flat on the wall: the robot's centre is ROBOT_BACK from it. Set that coordinate, keep the other.
    if (degreesApart(getInertialHeading(), onField(heading)) <= TOGGLE_SQUARE_WITHIN_DEG) {
        robot = robotOnRoute();
        bool onLeftOrRightWall = std::fabs(std::sin(heading * M_PI / 180)) > 0.7;
        Pt corrected = onField(onLeftOrRightWall ? Pt{robotCentreAtToggle.x, robot.y} : Pt{robot.x, robotCentreAtToggle.y});
        say("Back on the wall: (%.2f, %.2f) -> (%.2f, %.2f)\n", x_pos, y_pos, corrected.x, corrected.y);
        setPose(corrected.x, corrected.y, getInertialHeading());
    }
    logStep("toggle");
}

}  // namespace auton
