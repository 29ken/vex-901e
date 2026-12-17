// The moves the routes in routes.cpp are made of (Left 4, Left 5 and Solo AWP):
//
//   startAtToggle()          sets where the robot is, flips the toggle, starts the lift up
//   scoreOnGoal()            drives into a goal and lets go
//   backAway()               backs off the goal it just scored on
//   grabLoosePiece()         picks up a loose Cup+Pin without stopping
//   grabWallStack()          takes a Cup+Pin stack off a wall, backs out to where it can turn
//   backOntoToggleAndFlip()  backs onto a second toggle and flips it (Solo AWP)
//
// and the driving they share:
//
//   followPathThrough()      RW's followPath() through the route's points
//   turnToFace()             RW's turnToAngle(), cut off a few degrees early
//   stopAndHold()            stops dead before a turn
//
// The driving itself is RW's. What this file adds is what RW can't know: the
// lift, the claw, where things are on the field, and the mirror for the other
// three starts (onField()). Every number to tune at practice is in the block below.
#include "auton.hpp"

namespace auton {

// ============================================================================
// NUMBERS TO TUNE AT PRACTICE
// Inches, inches a second, degrees, volts (0 to 12), milliseconds.
// A "fraction" is a fraction of TOP_SPEED (auton.hpp).
// ============================================================================

// ---- grabLoosePiece -------------------------------------------------------
// The rollers meet the piece 2.6 in before it reaches the claw point and must pull
// it in faster than the robot arrives: their rims run about 40 in/s. TODO: practice
constexpr double GRAB_SPEED = 45;          // the robot's speed through the piece
constexpr double GRAB_SLOW_BEFORE = 6.5;   // down to GRAB_SPEED this far before the piece is at the claw point
constexpr double GRAB_ROLL_PAST = 1.0;     // rolls on this far past where the piece stood
constexpr double GRAB_LIFT_EARLY = 0.75;   // the lift may start up once the piece is this close to the claw point

// ---- scoreOnGoal ----------------------------------------------------------
constexpr double SCORE_SLOW_FROM = 8;         // slows down this far before the claw is over the goal...
constexpr double SCORE_SLOW_FRACTION = 0.7;   // ...to this fraction
constexpr double SCORE_AIM_PAST = 0.5;        // aims this far past the goal: RW's path follower stops up to 1 in short
constexpr double SCORE_PRESS_VOLTS = 3;       // a light press onto the goal while the claw lets go
// Pressed onto a goal, the goal's centre is this far ahead of the robot's centre,
// so the robot's x and y are reset from the goal's. TODO: practice, measure it
// (from the CAD: 5.82 to 6.23).
constexpr double GOAL_FROM_CENTRE_WHEN_SEATED = 6.0;
constexpr double SEATED_ONLY_WITHIN = 3.0;    // no reset if RW thinks the claw is further than this from the goal

// ---- backAway -------------------------------------------------------------
constexpr double BACK_AWAY_SPEED = 30;         // the straight part: any faster and it runs past the end
constexpr double BACK_AWAY_PATH_SPEED = 42;    // the reverse path after it
constexpr double LIFT_DOWN_AFTER_BACKING = 2;  // the open claw is clear of the piece it left this far back. TODO: practice

// ---- grabWallStack (how it works: above grabWallStack()) ------------------
constexpr double WALL_RUN_IN_DEG = 60;              // the run-in's angle off square to the wall
constexpr double WALL_GRAB_DEG = 22;                // the robot's angle off square when it has the stack (17 to 27 works on paper)
constexpr double WALL_LINE_UP_BACK = 10;            // the line-up point: this far back from where the swing starts
constexpr double WALL_LINE_UP_SKIP_WITHIN = 4;      // already this close to the line-up point: the path leaves it out
constexpr double WALL_LINE_UP_FRACTION = 0.6;       // speed past the line-up point
constexpr double WALL_SWING_START_FRACTION = 0.25;  // speed arriving where the swing starts
constexpr double WALL_LINED_UP_WITHIN_DEG = 10;     // stopped and facing within this of the run-in counts as lined up
constexpr double WALL_SWING_RADIUS = 5;             // the swing's radius, at the robot's centre. TODO: practice
constexpr double WALL_SWING_VOLTS = 8;
constexpr double WALL_SWING_STOP_EARLY_DEG = 3;     // the swing is cut off this far before the grab angle: the robot coasts the rest
constexpr int WALL_SQUARE_UP_MS = 300;              // lined up only: time limit for the short turn to the grab angle after the swing
constexpr double WALL_PUSH = 1.5;                   // the swing ends about this far back from the stack; the push is at most twice this
constexpr double WALL_PUSH_STOP_SHORT = 0;         // raise it if the robot bumps the wall (in the simulator it stops 0.3 in short by itself)
constexpr double WALL_PUSH_VOLTS = 6;
constexpr int WALL_PUSH_MS = 500;                   // time limit for the push
constexpr double WALL_BACK_OUT_VOLTS = 12;
constexpr double WALL_BACK_OUT_STOP_EARLY_DEG = 10; // a back-out with a toggle next is cut off this far early, so it ends parallel to the wall
// Curving in without stopping first (Solo AWP), the robot doesn't end on the run-in. Found in the simulator:
constexpr double WALL_CURVING_IN_STOPS_SHORT = 1;   // the path follower stops this far short, so the path runs that far on
constexpr double WALL_CURVING_IN_ENDS_WIDE = 1.2;   // the swing ends this far along the wall toward where it came from, so it aims
                                                    // that far the other way. Change it if Solo AWP's stacks end off-centre the
                                                    // same way every time. TODO: practice

// ---- backOntoToggleAndFlip, and the toggle at the start -------------------
// How many flips turn a yellow toggle to our colour. By the official field CAD
// red's toggles are the mirror image of blue's, so the two should match; whether
// it is 1 or 2 the CAD can't say. TODO: practice, on a red toggle and a blue one.
constexpr int TOGGLE_FLIPS_RED = 1;
constexpr int TOGGLE_FLIPS_BLUE = 1;
// The robot backs straight, then round one arc that ends square to the wall, then
// straight onto it. All found in the simulator. TODO: practice
constexpr double TOGGLE_STRAIGHT_VOLTS = 8;       // the straight reverse before the arc, if the arc needs one
constexpr double TOGGLE_ROLLS_ON = 2.5;           // the straight is cut this short: the robot rolls on while the arc gets going
constexpr double TOGGLE_ARC_VOLTS = 8;            // faster and it is still turning when it reaches the wall
constexpr double TOGGLE_ARC_STOP_EARLY_DEG = 28;  // the arc is cut off this far short of square: the robot turns on that far by itself
constexpr double TOGGLE_ARC_ENDS_OUT = 1.0;       // the arc is planned to end this far out from the wall; the rest is straight back
constexpr double TOGGLE_ARC_MIN_RADIUS = 3.5;     // no arc if it would be tighter than this...
constexpr double TOGGLE_ARC_MAX_RADIUS = 40;      // ...or wider than this: straight back instead
constexpr double TOGGLE_REVERSE_VOLTS = 9;        // the last straight reverse onto the wall
constexpr int TOGGLE_REVERSE_MS = 750;            // time limit for it
constexpr double TOGGLE_PRESS_VOLTS = 4;          // the press onto the wall, held through the flip
constexpr int TOGGLE_PRESS_MS = 40;               // pressing before the flapper starts
constexpr double TOGGLE_SQUARE_WITHIN_DEG = 4;    // the robot's position is only reset from the wall if it is this square to it

// ---- The driving the moves share ------------------------------------------
constexpr double TURN_STOP_EARLY_DEG = 4;   // turnToFace() is cut off this far before its heading
constexpr int HOLD_STILL_MS = 100;          // stopAndHold()
constexpr double SLOW_ONLY_NEAR = 10;       // followPathThrough(): a slow point only slows the robot from this far before it
constexpr double CURVE_AIM_PAST_DEG = 40;   // a curve that must not slow down asks RW for a heading this much further on

// ============================================================================
// The four starts
// ============================================================================

// Every route is written once, for red starting on the left wall's toggle. The
// other three autons set these and run that same route: every point and heading
// a route gives goes through onField() on its way to RW.
//   rightSide  starting on the bottom wall's toggle: the route mirrored across the
//              diagonal through red's corner, (x, y) -> (y, x). Every turn goes the
//              other way, so this assumes the robot turns left as well as right.
//   blue       the route turned half a turn about the field's centre, (x, y) -> (-x, -y).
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

// ============================================================================
// Small helpers
// ============================================================================

double distanceTo(Pt fieldPoint) { return std::hypot(fieldPoint.x - x_pos, fieldPoint.y - y_pos); }
double degreesApart(double headingA, double headingB) { return std::fabs(std::remainder(headingA - headingB, 360.0)); }
int timeLimitMs(double inches) { return static_cast<int>(600 + 30 * inches); }

// The point `inches` ahead of `from`, facing `heading` (negative inches: behind it).
static Pt pointAhead(Pt from, double heading, double inches) {
    double h = heading * M_PI / 180;
    return {from.x + std::sin(h) * inches, from.y + std::cos(h) * inches};
}

// The point `inches` short of `target` on the straight line from `comingFrom`.
static Pt pointShortOf(Pt target, Pt comingFrom, double inches) {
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

// Flips the toggle the robot's back is on from yellow to our colour.
static void flipToggleToOurColour() {
    int flips = blue ? TOGGLE_FLIPS_BLUE : TOGGLE_FLIPS_RED;
    for (int i = 0; i < flips; i++) flipToggle();
}

// ============================================================================
// The driving the moves share
// ============================================================================

// One smooth curve from where the robot is through `points` (as the route gives
// them): RW's pathFromPoints() makes the curve and RW's followPath() drives it,
// slowing for bends by itself.
void followPathThrough(const std::vector<Waypoint>& points, bool backwards, bool stopAtEnd, double topSpeed) {
    std::vector<Waypoint> fieldPoints;
    fieldPoints.emplace_back(x_pos, y_pos, 1.0);  // starts where the robot is
    for (const Waypoint& point : points) {
        Pt p = onField({point.x, point.y});
        Waypoint last = fieldPoints.back();
        double fromLast = std::hypot(p.x - last.x, p.y - last.y);
        if (fromLast < 0.75) continue;  // on top of the last point
        // RW slows the robot for a slow point all the way from the point before it,
        // so a slow point 50 in away would slow it for all 50. This extra point keeps
        // it at full speed until SLOW_ONLY_NEAR before. RW still brakes in time.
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

// turnToFace() and curveToHeading() run RW's move in the background (RW's
// runAsync()) so they can cut it off early: left to finish, RW slows down near the
// heading and then holds still for about 0.3 s. runAsync() takes a function with
// no inputs, so the move's numbers wait in these.
static double turnHeading = 0;
static double curveHeading = 0, curveRadius = 0, curveVolts = 0;

// Turns on the spot to face a point the route gives: RW's turnToAngle(), cut off
// TURN_STOP_EARLY_DEG early. The drive that follows steers anyway.
void turnToFace(Pt routePoint) {
    Pt p = onField(routePoint);
    turnHeading = std::atan2(p.x - x_pos, p.y - y_pos) * 180 / M_PI;
    double toTurn = degreesApart(getInertialHeading(), turnHeading);
    runAsync([] { turnToAngle(turnHeading, 900); });
    waitUntilTurned(toTurn - TURN_STOP_EARLY_DEG);  // RW: returns when it has turned this far, or the turn ends
    cancelMotion();
    logStep("turned");
}

// RW's curveCircle() to `routeHeading`, cut off `stopEarlyDeg` before it. With
// `aimPastDeg` RW is asked for a heading that much further on, so it is still at
// full power when it is cut off. radius > 0: the circle's centre is on the robot's
// right as the route is written (on its left on a right-side start: mirrored).
static void curveToHeading(double routeHeading, double radius, double volts, double stopEarlyDeg, double aimPastDeg) {
    double heading = onField(routeHeading);
    double toTurn = std::remainder(heading - getInertialHeading(), 360.0);  // + : clockwise
    curveHeading = heading + (toTurn > 0 ? aimPastDeg : -aimPastDeg);
    curveRadius = rightSide ? -radius : radius;
    curveVolts = volts;
    runAsync([] { curveCircle(curveHeading, curveRadius, 1200, true, curveVolts); });
    waitUntilTurned(std::fabs(toTurn) - stopEarlyDeg);  // RW: returns when it has turned this far, or the curve ends
    cancelMotion();
    waitForMotion();
    // RW's next driveTo() or curveCircle() holds the heading RW remembers: make it
    // the one wanted, not the one asked for. (RW counts whole turns: 370 is not 10.)
    double now = getInertialHeading();
    correct_angle = now + std::remainder(heading - now, 360.0);
}

// Every RW move starts by letting the motors coast, so a robot still rolling when
// a turn starts carries on about 1 in into the turn. This stops it first.
void stopAndHold() {
    driveChassis(0, 0);
    stopChassis(pros::MotorBrake::hold);
    pros::delay(HOLD_STILL_MS);
}

// ============================================================================
// The start
// ============================================================================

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
// point (or from the robot, with none). The rollers are sure to take a piece within
// 1.17 in of the robot's centre line, and sweep one in from about 2 in.
void grabLoosePiece(Pt piece, double nextLift, std::vector<Waypoint> through) {
    liftTo(LIFT_GRAB);
    clawGrab();  // rollers pulling in all the way there

    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};
    Pt slowBy = pointShortOf(piece, comingFrom, CLAW_REACH + GRAB_SLOW_BEFORE);
    Pt rollTo = pointShortOf(piece, comingFrom, CLAW_REACH - GRAB_ROLL_PAST);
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

// A path through `through` that slows into the goal and stops with the claw over
// it, then lets go. The straight run into the goal comes from the last `through`
// point (or from the robot, with none).
void scoreOnGoal(Pt goal, double liftHeight, std::vector<Waypoint> through) {
    liftTo(liftHeight);  // usually already on its way up

    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};
    bool roomToSlowDown = std::hypot(goal.x - comingFrom.x, goal.y - comingFrom.y) > CLAW_REACH + SCORE_SLOW_FROM + 2;
    Pt slowBy = pointShortOf(goal, comingFrom, CLAW_REACH + SCORE_SLOW_FROM);
    Pt stopAt = pointShortOf(goal, comingFrom, CLAW_REACH - SCORE_AIM_PAST);
    if (roomToSlowDown) through.push_back({slowBy.x, slowBy.y, SCORE_SLOW_FRACTION});
    through.push_back({stopAt.x, stopAt.y, SCORE_SLOW_FRACTION});

    followPathThrough(through, FORWARDS, STOP_AT_END, topSpeedSoLiftIsReady(through, liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE));
    if (liftDegreesLeft(liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE) > 0) {
        waitForLift(liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE, 1500);
        logStep("lift");
    }
    logStep("in");

    // Let go, pressing lightly onto the goal meanwhile: the path follower can stop
    // up to an inch short, and the reset below is only right once the aligner is
    // against the goal's base. Costs no time.
    clawRelease();
    Pt claw = pointAhead({x_pos, y_pos}, getInertialHeading(), CLAW_REACH);  // where RW has the claw
    Pt goalOnField = onField(goal);
    double clawMissOnArrival = std::hypot(claw.x - goalOnField.x, claw.y - goalOnField.y);
    driveChassis(SCORE_PRESS_VOLTS, SCORE_PRESS_VOLTS);
    pros::delay(CLAW_LET_GO_MS);
    driveChassis(0, 0);

    // Seated on the goal, the robot knows where it is: the goal's centre is
    // GOAL_FROM_CENTRE_WHEN_SEATED straight ahead, and the goal's place is known.
    // That gives x and y (the IMU gives the heading). If RW had the claw too far from
    // the goal on arrival, it probably isn't seated: no reset.
    if (clawMissOnArrival > SEATED_ONLY_WITHIN) {
        say("Goal seat: RW had the claw %.1f in from the goal, no reset\n", clawMissOnArrival);
    } else {
        double heading = getInertialHeading();
        Pt centre = pointAhead(onField(goal), heading, -GOAL_FROM_CENTRE_WHEN_SEATED);
        say("Goal seat: (%.2f, %.2f) -> (%.2f, %.2f)\n", x_pos, y_pos, centre.x, centre.y);
        setPose(centre.x, centre.y, heading);
    }
    logStep("release");
    say("Scored on %s\n", goal.name);
}

// Backs away from the goal it just scored on: `inchesStraight` straight back (the
// claw's arms are around the goal), then a reverse path through `thenThrough`,
// which swings the nose toward what comes next. The lift comes down once the claw
// is clear of the piece it left. With `thenThrough` it ends still rolling: the
// next line must be a drive, or stopAndHold() and a turn.
void backAway(double inchesStraight, std::vector<Waypoint> thenThrough) {
    double heading = getInertialHeading();
    // Worked out on the field, then taken back to the route's coordinates (onField() undoes itself): followPathThrough() takes those.
    Pt clawClear = onField(pointAhead({x_pos, y_pos}, heading, -std::min(LIFT_DOWN_AFTER_BACKING, inchesStraight)));
    Pt straightEnd = onField(pointAhead({x_pos, y_pos}, heading, -inchesStraight));

    followPathThrough({{clawClear.x, clawClear.y}}, BACKWARDS, KEEP_ROLLING, BACK_AWAY_SPEED);
    liftTo(LIFT_GRAB);
    followPathThrough({{straightEnd.x, straightEnd.y}}, BACKWARDS, thenThrough.empty() ? STOP_AT_END : KEEP_ROLLING, BACK_AWAY_SPEED);
    if (!thenThrough.empty()) followPathThrough(thenThrough, BACKWARDS, STOP_AT_END, BACK_AWAY_PATH_SPEED);
    logStep("back away");
}

// ============================================================================
// Taking a Cup+Pin stack off a wall
// ============================================================================

// Why not a straight drive at the wall (V4 CAD, official field CAD): a bare cup
// stands either side of the stack, and the goal is 21.54 in in front of it while
// the robot is 16.06 in long with the rollers, so coming in square its tail would
// be on the goal. So:
//  1. It runs in at WALL_RUN_IN_DEG off square, which takes its tail past the goal.
//  2. It swings toward the wall on a tight circle to WALL_GRAB_DEG off square.
//  3. It pushes straight in, gently, until the stack is in the rollers. They pull
//     it out of the row.
//  4. It backs out round the same circle, tail first along the wall, until it is
//     `backOutDeg` off square. It can't turn on the spot anywhere between the wall
//     and the goal (1.44 in to spare in all). At BACK_OUT_TO_TURN (125) it can:
//     3.3 in clear of the goal and 2.1 of the wall, on paper. At
//     BACK_OUT_ALONG_WALL (90) it ends parallel to the wall, for a toggle next.
// It arrives one of two ways, told apart by how the robot is facing:
//  - Lined up (Left 4, Left 5): the route stopped it at the line-up point facing
//    down the run-in. It drives the run-in straight, swings, and squares up with a
//    short turn on the spot.
//  - Curving in (Solo AWP, no time to stop): it bends onto the run-in from where it
//    is. Faster, but the tail passes the goal closer (0.3 in at the least in the
//    simulator), and it needs the two WALL_CURVING_IN corrections.
// Nothing here feels the wall or the stack: it is as good as the robot's idea of
// where it is, about an inch.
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
    bool stoppedFacingRunIn = through.empty() && degreesApart(getInertialHeading(), onField(runInHeading)) <= WALL_LINED_UP_WITHIN_DEG;

    // How far ahead of the robot's centre the stack is when the robot has it: the
    // robot WALL_GRAB_DEG off square with the tip of a front brace just touching
    // the wall. 7.72 in at 22 degrees.
    double offSquare = WALL_GRAB_DEG * M_PI / 180;
    double centreFromWall = ROBOT_FRONT * std::cos(offSquare) + BRACE_TIP_FROM_CENTRE_LINE * std::sin(offSquare);
    double stackAhead = (centreFromWall - STACK_FROM_WALL) / std::cos(offSquare);

    // The points, worked back from the stack.
    Pt aim = stoppedFacingRunIn ? stack : pointAhead(stack, facingWall + side * 90, WALL_CURVING_IN_ENDS_WIDE);
    Pt swingEnd = pointAhead(aim, grabHeading, -(stackAhead + WALL_PUSH));
    Pt swingCentre = pointAhead(swingEnd, grabHeading + towardWall, WALL_SWING_RADIUS);
    Pt swingStart = pointAhead(swingCentre, runInHeading + towardWall, -WALL_SWING_RADIUS);
    Pt lineUp = pointAhead(swingStart, runInHeading, -WALL_LINE_UP_BACK);
    Pt runInEnd = stoppedFacingRunIn ? swingStart : pointAhead(swingStart, runInHeading, WALL_CURVING_IN_STOPS_SHORT);

    liftTo(LIFT_GRAB);
    clawGrab();  // rollers pulling in from here on: the stack only has to meet them

    // 1. Run in: through the line-up point and down the run-in to where the swing starts.
    double fromLineUp = distanceTo(onField(lineUp));
    bool atLineUpPoint = fromLineUp <= WALL_LINE_UP_SKIP_WITHIN;
    say("Wall stack: %.2f in from the line-up point (%.2f, %.2f)%s\n", fromLineUp, lineUp.x, lineUp.y, stoppedFacingRunIn ? ", lined up" : atLineUpPoint ? ", curving in" : ", curving in through it");
    if (!atLineUpPoint) through.push_back({lineUp.x, lineUp.y, WALL_LINE_UP_FRACTION});
    through.push_back({runInEnd.x, runInEnd.y, WALL_SWING_START_FRACTION});
    followPathThrough(through, FORWARDS, STOP_AT_END);
    logStep("to the wall stack");

    // 2. Swing to face the stack, cut off just before the grab angle: the robot coasts the
    //    rest, and a few degrees more. Lined up, there is time to turn those back.
    curveToHeading(grabHeading, side * WALL_SWING_RADIUS, WALL_SWING_VOLTS, WALL_SWING_STOP_EARLY_DEG, 0);
    if (stoppedFacingRunIn) turnToAngle(onField(grabHeading), WALL_SQUARE_UP_MS);
    driveChassis(0, 0);
    logStep("swung to face it");

    // 3. Push straight in, from wherever the swing really ended, until the stack is stackAhead ahead.
    double push = std::clamp(distanceTo(onField(aim)) - stackAhead - WALL_PUSH_STOP_SHORT, 0.0, 2 * WALL_PUSH);
    driveTo(push, WALL_PUSH_MS, true, WALL_PUSH_VOLTS);
    driveChassis(0, 0);
    // The rollers pull the stack out of the row. The claw's sensor says when it's
    // really there (the simulator's can't see pieces).
    autograbArm(true);
    autograbWait(CLAW_PULL_IN_MS);
    bool sensorSawIt = autograbHow() == 's';
    logStep("pushed onto the stack");
    // Only if the sensor saw it: a stack left at the wall still blocks the distance sensors.
    if (sensorSawIt) mclTaken(onField(stack).x, onField(stack).y);
    liftTo(nextLift);  // rises while it backs out and turns

    // 4. Back out, round the circle it swung in on, to `backOutDeg` off square.
    double backOutHeading = facingWall - side * backOutDeg;
    if (backOutDeg > BACK_OUT_ALONG_WALL) {
        curveToHeading(backOutHeading, side * WALL_SWING_RADIUS, WALL_BACK_OUT_VOLTS, 0, CURVE_AIM_PAST_DEG);  // full power to the end: a turn or a drive comes next
    } else {
        curveToHeading(backOutHeading, side * WALL_SWING_RADIUS, WALL_BACK_OUT_VOLTS, WALL_BACK_OUT_STOP_EARLY_DEG, 0);  // slowing into it: a toggle comes next
    }
    logStep("wall stack");
    say("Grab %s: %s\n", stack.name, sensorSawIt ? "sensor saw it" : "no sensor reading");
}

// ============================================================================
// A second toggle
// ============================================================================

// Backs onto a toggle from wherever the robot is, square to the wall, and flips it.
// `robotCentreAtToggle` and `heading` are as in startAtToggle(). With its back flat
// on the wall the robot also knows how far it is from that wall, so that
// coordinate is reset. The next move has to drive off the wall: a toggle only
// counts once no robot touches it.
void backOntoToggleAndFlip(Pt robotCentreAtToggle, double heading) {
    // Where the robot is, seen from its place at the toggle:
    //   toTheSide    how far it is to the right of the line it has to back down,
    //   outFromWall  how far it still is from having its back on the wall,
    //   toTurn       how far it still has to turn (+ : anticlockwise).
    Pt robot = robotOnRoute();
    double h = heading * M_PI / 180;
    double dx = robot.x - robotCentreAtToggle.x, dy = robot.y - robotCentreAtToggle.y;
    double toTheSide = dx * std::cos(h) - dy * std::sin(h);
    double outFromWall = dx * std::sin(h) + dy * std::cos(h);
    double toTurn = std::remainder(onField(getInertialHeading()) - heading, 360.0);

    // One arc backwards (RW's curveCircle) ends square to the wall and in line with
    // the toggle. If that arc would reach the wall too soon, the robot first backs
    // straight, the way it is facing, until it fits. The straight is cut
    // TOGGLE_ROLLS_ON short: the robot rolls on straight while the arc gets going.
    double turn = std::fabs(toTurn) * M_PI / 180;
    bool towardTheLine = toTheSide * toTurn > 0;  // backing takes it toward the line, not away
    double arcNeedsOut = std::fabs(toTheSide) * std::sin(turn) / (1 - std::cos(turn) + 1e-9);  // how far out from the wall the arc has to start
    double straightFirst = towardTheLine ? std::max(0.0, arcNeedsOut - (outFromWall - TOGGLE_ARC_ENDS_OUT)) : 0;
    double sideLeftForArc = std::fabs(toTheSide) - straightFirst * std::sin(turn);
    double radius = (toTheSide > 0 ? 1 : -1) * sideLeftForArc / (1 - std::cos(turn) + 1e-9);  // + : the circle's centre is on the robot's right
    bool arcFits = towardTheLine && std::fabs(radius) >= TOGGLE_ARC_MIN_RADIUS && std::fabs(radius) <= TOGGLE_ARC_MAX_RADIUS;
    say("Toggle: %.1f in to the side, %.1f in out, %.1f deg to turn: straight back %.1f, arc radius %.1f%s\n", toTheSide, outFromWall, toTurn, straightFirst, radius, arcFits ? "" : " (no arc)");
    if (arcFits && straightFirst > TOGGLE_ROLLS_ON + 0.5) {
        driveTo(-(straightFirst - TOGGLE_ROLLS_ON), timeLimitMs(straightFirst), KEEP_ROLLING, TOGGLE_STRAIGHT_VOLTS);
    }
    if (arcFits) curveToHeading(heading, radius, TOGGLE_ARC_VOLTS, TOGGLE_ARC_STOP_EARLY_DEG, CURVE_AIM_PAST_DEG);
    logStep("to the toggle");

    // Straight back onto the wall: RW's moveToPoint(), backwards.
    Pt intoWall = onField(pointAhead(robotCentreAtToggle, heading, -0.5));  // half an inch past, so it gets there
    moveToPoint(intoWall.x, intoWall.y, -1, TOGGLE_REVERSE_MS, true, TOGGLE_REVERSE_VOLTS);
    // The move can stop up to an inch short, so press the back onto the wall and keep
    // a light press on through the flip: the flapper has to reach the toggle and its
    // push must not walk the robot off the wall.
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
