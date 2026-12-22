#include "auton.hpp"

namespace auton {

constexpr double GRAB_SPEED = 45;         // speed through a loose piece, in/s. TODO: practice
constexpr double GRAB_SLOW_BEFORE = 6.5;  // down to GRAB_SPEED this far before the piece reaches the claw, in
constexpr double GRAB_ROLL_PAST = 1.0;    // the path ends with the claw this far past the piece, in
constexpr double GRAB_LIFT_EARLY = 0.75;  // lift starts up once the piece is this close to the claw, in

constexpr double SCORE_SLOW_FROM = 8;                 // down to SCORE_SLOW_FRACTION this far before the claw is over the goal, in
constexpr double SCORE_SLOW_FRACTION = 0.7;           // speed into the goal, fraction of TOP_SPEED
constexpr double SCORE_AIM_PAST = 0.5;                // aims the claw this far past the goal's centre, in
constexpr double SCORE_PRESS_VOLTS = 2;               // light press onto the goal while the lift sets the piece down
// Over the goal, the lift sets the piece down into it before the claw lets go, and the robot lets go unpowered.
// Dropped from where it arrived (before 2026-12-23), the preload went in only 4 times in 10 in the 3D simulator:
// the robot was still turning, or pressing on, as it let go, and the pin rolled off the far side or caught on the
// rim. Set down this way it went in 96 times in 96 (12 routes x 8 seeds; 75 to 105 degrees all did).
constexpr double SCORE_SET_DOWN_DEG = 90;             // lift degrees down from the scoring height (about 1.2 in). TODO: practice
constexpr int SCORE_SET_DOWN_MS = 150;                // time for the lift to get there
constexpr double GOAL_FROM_CENTRE_WHEN_SEATED = 6.0;  // goal's centre ahead of the robot's when seated, in. CAD: 5.82-6.23. TODO: measure
constexpr double SEATED_ONLY_WITHIN = 3.0;            // no reset on the goal if RW had the claw further than this from it, in
constexpr double SEATED_STOPPED_WITHIN = 0.3;         // no reset if the robot still moved this far in the press's last SEATED_CHECK_MS: nothing stopped it, in
constexpr double SEATED_STEADY_DEG = 1.0;            // ...or still turned this far in it: pivoting on the goal, not in its notch (3D sim: 2 in out)
constexpr int SEATED_CHECK_MS = 50;                   // (pressing at SCORE_PRESS_VOLTS with nothing in the way, it rolls at about 15 in/s)
constexpr int SEAT_SETTLE_MAX_MS = 250;               // still moving after the claw has let go: keep pressing this much longer at most to see it stop
constexpr double SEAT_GOOD_TO_IN = 1.0;               // how far out the position may be just after a reset from the goal, in. TODO: practice

constexpr double BACK_AWAY_SPEED = 30;         // straight reverse off the goal, in/s; any faster and it runs past the end
constexpr double BACK_AWAY_PATH_SPEED = 42;    // reverse path after the straight, in/s
constexpr double LIFT_DOWN_AFTER_BACKING = 2;  // backing away, the lift comes down once the claw is this far back, in. TODO: practice

constexpr double WALL_RUN_IN_DEG = 60;              // run-in's angle off square to the wall
constexpr double WALL_GRAB_DEG = 22;                // angle off square when it has the stack (17 to 27 works on paper)
constexpr double WALL_LINE_UP_BACK = 10;            // line-up point: this far back along the run-in from the swing, in
constexpr double WALL_LINE_UP_SKIP_WITHIN = 4;      // already this close to the line-up point: the path leaves it out, in
constexpr double WALL_LINE_UP_FRACTION = 0.6;       // speed past the line-up point, fraction of TOP_SPEED
constexpr double WALL_SWING_START_FRACTION = 0.25;  // speed arriving at the swing, fraction of TOP_SPEED
constexpr double WALL_LINED_UP_WITHIN_DEG = 10;     // facing this close to the run-in (and no `through` points) counts as lined up
constexpr double WALL_SWING_RADIUS = 5;             // radius of the swing and the back-out, at the robot's centre, in. TODO: practice
constexpr double WALL_SWING_VOLTS = 8;              // swing toward the wall
// Curving in, the path can end at 20 in/s: on the swing's 5 in radius that needs 80 in/s^2 sideways, over what the
// omni wheels hold (sim3d: 77), so the robot slid up to 2.5 in along the wall and missed the stack. It brakes to
// this speed first: 12 in/s needs 29 in/s^2. TODO: practice
constexpr double WALL_SWING_ENTRY_IPS = 12;
constexpr int WALL_SWING_ENTRY_MAX_MS = 300;        // and waits no longer than this for it
constexpr double WALL_SWING_STOP_EARLY_DEG = 3;     // swing cut off this far before the grab angle; it coasts the rest
constexpr int WALL_SQUARE_UP_MS = 300;              // lined up only: time limit for the turn to the grab angle after the swing
constexpr double WALL_PUSH = 1.5;                   // swing ends this far short of the stack; the push is at most twice this, in
constexpr double WALL_PUSH_STOP_SHORT = 0;          // push stops this far short; raise it if the robot bumps the wall, in
constexpr double WALL_PUSH_VOLTS = 6;               // push onto the stack
constexpr int WALL_PUSH_MS = 500;                   // time limit for the push
constexpr int WALL_PULL_MS = 800;                   // rollers at full power this long from the push on, stalled or not (TODO: practice)
constexpr double WALL_BACK_OUT_VOLTS = 12;          // back-out from the wall
constexpr double WALL_BACK_OUT_STOP_EARLY_DEG = 10; // a back-out before a toggle is cut off this early, to end parallel to the wall
constexpr double WALL_CURVING_IN_STOPS_SHORT = 1;   // curving in: the path runs this far past the swing's start, in
constexpr double WALL_CURVING_IN_ENDS_WIDE = 1.2;   // curving in: aims this far along the wall away from where it came from, in. TODO: practice

constexpr int TOGGLE_FLIPS_RED = 1;               // flips to turn a yellow toggle red (1 or 2: the CAD can't say). TODO: practice
constexpr int TOGGLE_FLIPS_BLUE = 1;              // flips to turn one blue; should match red (mirror image in the CAD). TODO: practice
constexpr double TOGGLE_STRAIGHT_VOLTS = 8;       // straight reverse before the arc, if it needs one
constexpr double TOGGLE_ROLLS_ON = 2.5;           // that straight is cut this short: the robot rolls on into the arc, in
constexpr double TOGGLE_ARC_VOLTS = 8;            // the arc; faster and it is still turning when it reaches the wall
constexpr double TOGGLE_ARC_STOP_EARLY_DEG = 28;  // arc cut off this far short of square; the robot turns the rest by itself
constexpr double TOGGLE_ARC_ENDS_OUT = 1.0;       // arc planned to end this far out from the wall, in
constexpr double TOGGLE_ARC_MIN_RADIUS = 3.5;     // no arc tighter than this: straight back instead, in
constexpr double TOGGLE_ARC_MAX_RADIUS = 40;      // no arc wider than this: straight back instead, in
constexpr double TOGGLE_REVERSE_VOLTS = 9;        // last straight reverse onto the wall
constexpr int TOGGLE_REVERSE_MS = 750;            // time limit for that reverse
constexpr double TOGGLE_PRESS_VOLTS = 4;          // press onto the wall, held through the flip
constexpr int TOGGLE_PRESS_MS = 40;               // pressing before the flapper starts
constexpr double TOGGLE_SQUARE_WITHIN_DEG = 4;    // position reset from the wall only if this square to it
constexpr double FIXED_SPREAD_ON_WALL_IN = 0.5;  // how far out the distance from the wall may be just after that reset, in

constexpr double TURN_STOP_EARLY_DEG = 4;  // turnToFace() is cut off this far before its heading
constexpr int HOLD_STILL_MS = 100;         // stopAndHold()'s hold
constexpr double SLOW_ONLY_NEAR = 10;      // followPathThrough(): a slow point only slows the robot from this far before it, in
constexpr double CURVE_AIM_PAST_DEG = 40;  // a curve that must not slow down asks RW for a heading this much further on

bool blue = false;       // a blue auton is running
bool rightSide = false;  // a right-side auton is running

// A point as the route gives it (every route is written for Red Left), moved to where it is on the field for the
// start that's running. On a right-side start (the bottom wall's toggle) the route is mirrored across the diagonal
// through red's corner, (x, y) -> (y, x): every turn goes the other way, so this assumes the robot turns left as
// well as right. For blue it is turned half a turn about the field's centre, (x, y) -> (-x, -y). Every point a
// route gives goes through this on its way to RW. It also takes a field point back to the route's coordinates:
// the mirror and the half turn each undo themselves.
Pt onField(Pt routePoint) {
    Pt p = routePoint;
    if (rightSide) std::swap(p.x, p.y);
    if (blue) { p.x = -p.x; p.y = -p.y; }
    return p;
}
// The same for a heading, in degrees 0 to 360. It also undoes itself.
double onField(double routeHeading) {
    double heading = routeHeading;
    if (rightSide) heading = 90 - heading;
    if (blue) heading += 180;
    return std::fmod(heading + 360, 360);
}
// Where the robot's centre is, in the route's coordinates.
Pt robotOnRoute() { return onField({x_pos, y_pos}); }

// Inches from the robot's centre to a point on the field (field coordinates, not the route's).
double distanceTo(Pt fieldPoint) { return std::hypot(fieldPoint.x - x_pos, fieldPoint.y - y_pos); }
// How many degrees apart two headings are, 0 to 180.
double degreesApart(double headingA, double headingB) { return std::fabs(std::remainder(headingA - headingB, 360.0)); }
// A safety time limit for driving `inches`, ms. A move normally ends sooner, when it arrives.
int timeLimitMs(double inches) { return static_cast<int>(slowedLimit(600 + 30 * inches)); }

// The point `inches` ahead of `from` along `heading` (negative inches: behind it).
static Pt pointAhead(Pt from, double heading, double inches) {
    double h = heading * M_PI / 180;
    return {from.x + std::sin(h) * inches, from.y + std::cos(h) * inches};
}

// The point `inches` short of `target` on the straight line from `comingFrom`.
static Pt pointShortOf(Pt target, Pt comingFrom, double inches) {
    double length = std::max(std::hypot(target.x - comingFrom.x, target.y - comingFrom.y), 0.01);
    return {target.x - (target.x - comingFrom.x) / length * inches, target.y - (target.y - comingFrom.y) / length * inches};
}

static std::uint32_t stepStartedMs = 0;  // when the last logged step ended (pros::millis())

// Prints `what` with the time and how long the step that just finished took, to the PROS terminal (and the
// simulator's).
void logStep(const char* what) {
    std::uint32_t now = pros::millis();
    say("  %5.2f s  +%4u ms  %s\n", now / 1000.0, now - stepStartedMs, what);
    stepStartedMs = now;
}

// How many more degrees the lift has to move to be within `closeEnough` of `target`; 0 if it is there or its
// encoders can't be read.
double liftDegreesLeft(double target, double closeEnough) {
    double now = liftPosition();
    if (!std::isfinite(now)) return 0;
    return std::max(0.0, std::fabs(target - now) - closeEnough);
}

// Waits until the lift is within `closeEnough` degrees of `target`, or for `timeoutMs` at most (no wait if its
// encoders can't be read).
void waitForLift(double target, double closeEnough, int timeoutMs) {
    std::uint32_t started = pros::millis();
    while (liftDegreesLeft(target, closeEnough) > 0 && pros::millis() - started < static_cast<std::uint32_t>(timeoutMs)) {
        pros::delay(10);
    }
}

// The top speed, in/s, for a path through `points` (route coordinates) that gets the robot there as the lift
// gets within `closeEnough` of `liftTarget`: it drives slower instead of stopping to wait for the lift. It counts
// the path as straight lines from the robot and takes a path to average about 80% of its top speed. Between
// 10 in/s and TOP_SPEED; TOP_SPEED if the lift is under 0.05 s from there.
static double topSpeedSoLiftIsReady(const std::vector<Waypoint>& points, double liftTarget, double closeEnough) {
    double liftSeconds = liftDegreesLeft(liftTarget, closeEnough) / LIFT_SPEED_DPS;
    if (liftSeconds <= 0.05) return TOP_SPEED;
    double inches = 0;
    Pt last = robotOnRoute();
    for (const Waypoint& point : points) {
        inches += std::hypot(point.x - last.x, point.y - last.y);
        last = {point.x, point.y};
    }
    return std::clamp(1.2 * inches / liftSeconds, 10.0, TOP_SPEED);
}

// Flips the toggle the robot's back is on from yellow to our colour (TOGGLE_FLIPS_RED or TOGGLE_FLIPS_BLUE flips).
static void flipToggleToOurColour() {
    int flips = blue ? TOGGLE_FLIPS_BLUE : TOGGLE_FLIPS_RED;
    for (int i = 0; i < flips; i++) flipToggle();
}

// Drives one smooth curve from where the robot is through `points` (route coordinates), tail first if
// `backwards`, at up to `topSpeed` in/s, and stops at the end if `stopAtEnd` (otherwise it ends still rolling).
// RW's pathFromPoints() makes the curve and RW's followPath() drives it, slowing for bends by itself. A point
// within 0.75 in of the one before is left out. RW slows for a slow point all the way from the point before it,
// so when that is over 1.5 × SLOW_ONLY_NEAR back, an extra point keeps the speed until SLOW_ONLY_NEAR before
// it (RW still brakes in time). AUTON_SPEED caps the top speed. Time limit: the path's length at 15 in/s, plus
// 1.5 s (longer when AUTON_SPEED slows it).
void followPathThrough(const std::vector<Waypoint>& points, bool backwards, bool stopAtEnd, double topSpeed) {
    std::vector<Waypoint> fieldPoints;
    fieldPoints.emplace_back(x_pos, y_pos, 1.0);
    for (const Waypoint& point : points) {
        Pt p = onField({point.x, point.y});
        Waypoint last = fieldPoints.back();
        double fromLast = std::hypot(p.x - last.x, p.y - last.y);
        if (fromLast < 0.75) continue;
        if (point.speed < last.speed && fromLast > 1.5 * SLOW_ONLY_NEAR) {
            double f = 1 - SLOW_ONLY_NEAR / fromLast;
            fieldPoints.emplace_back(last.x + (p.x - last.x) * f, last.y + (p.y - last.y) * f, last.speed);
        }
        fieldPoints.emplace_back(p.x, p.y, point.speed);
    }
    if (fieldPoints.size() < 2) return;
    Path path = pathFromPoints(fieldPoints);
    double timeLimit = slowedLimit(1500 + path.length / 15 * 1000);
    followPath(path, timeLimit, backwards, stopAtEnd, std::min(topSpeed, TOP_SPEED * AUTON_SPEED));
}

static double turnHeading = 0;                                     // turnToFace()'s heading (runAsync() takes no inputs)
static double curveHeading = 0, curveRadius = 0, curveVolts = 0;  // the same for curveToHeading()

// Turns on the spot to face `routePoint` (route coordinates): RW's turnToAngle() (900 ms limit), run in the
// background and cut off TURN_STOP_EARLY_DEG early. Left to finish, RW slows near the heading and then holds
// still for about 0.3 s; the drive that follows steers anyway.
void turnToFace(Pt routePoint) {
    Pt p = onField(routePoint);
    turnHeading = std::atan2(p.x - x_pos, p.y - y_pos) * 180 / M_PI;
    double toTurn = degreesApart(getInertialHeading(), turnHeading);
    runAsync([] { turnToAngle(turnHeading, slowedLimit(900), true, cappedVolts(12)); });
    waitUntilTurned(toTurn - TURN_STOP_EARLY_DEG);
    cancelMotion();
    logStep("turned");
}

// Turns on the spot to face `fieldPoint` (field coordinates) and stops there: RW's turnToPoint() (800 ms limit).
// That one takes no voltage limit, so with AUTON_SPEED under 1 it is RW's turnToAngle() to the same heading.
void turnToFaceSettled(Pt fieldPoint) {
    if (AUTON_SPEED < 1) {
        double heading = std::atan2(fieldPoint.x - x_pos, fieldPoint.y - y_pos) * 180 / M_PI;
        turnToAngle(heading, slowedLimit(800), true, cappedVolts(12));
    } else {
        turnToPoint(fieldPoint.x, fieldPoint.y, 1, 800);
    }
}

// Drives round a circle of `radius` inches at `volts` toward `routeHeading` (RW's curveCircle(), 1200 ms limit,
// run in the background) and cuts it off `stopEarlyDeg` before it. Left to finish, RW slows near the heading and
// then holds still for about 0.3 s. With `aimPastDeg` RW is asked for a heading that much further on, so it is
// still at full power when cut off. radius > 0: the circle's centre is on the robot's right as the route is
// written (on its left on a right-side start: mirrored). Afterwards RW's next driveTo() or curveCircle() holds
// `routeHeading`, not the heading RW was asked for (set in RW's whole-turn count: 370 is not 10).
static void curveToHeading(double routeHeading, double radius, double volts, double stopEarlyDeg, double aimPastDeg) {
    double heading = onField(routeHeading);
    double toTurn = std::remainder(heading - getInertialHeading(), 360.0);  // degrees, + : clockwise
    curveHeading = heading + (toTurn > 0 ? aimPastDeg : -aimPastDeg);
    curveRadius = rightSide ? -radius : radius;
    curveVolts = cappedVolts(volts);
    runAsync([] { curveCircle(curveHeading, curveRadius, slowedLimit(1200), true, curveVolts); });
    waitUntilTurned(std::fabs(toTurn) - stopEarlyDeg);
    cancelMotion();
    waitForMotion();
    double now = getInertialHeading();
    correct_angle = now + std::remainder(heading - now, 360.0);
}

// The drive's speed from its encoders, in/s, measured over the next 20 ms
static double wheelSpeed() {
    auto inches = [] { return (getLeftRotationDegree() + getRightRotationDegree()) / 2 / 360.0 * wheel_distance_in; };
    double was = inches();
    pros::delay(20);
    return std::fabs(inches() - was) / 0.02;
}

// Brakes until the drive is under `inPerSec` or `maxMs` has gone by
void slowTo(double inPerSec, int maxMs) {
    driveChassis(0, 0);
    stopChassis(pros::MotorBrake::brake);
    for (int waited = 0; waited < maxMs; waited += 20) {
        if (wheelSpeed() <= inPerSec) break;
    }
}

// Stops the drive dead and holds still for HOLD_STILL_MS, for use before a turn. Every RW move starts by letting
// the motors coast, so a robot still rolling when a turn starts carries on about 1 in into the turn.
void stopAndHold() {
    driveChassis(0, 0);
    stopChassis(pros::MotorBrake::hold);
    pros::delay(HOLD_STILL_MS);
}

// Starts an auton with the robot's back against the wall at a toggle, holding the preload: sets the robot's pose
// from `robotCentre` and `heading` (route coordinates), turns on the distance sensors that keep x and y right
// from here on (mcl.hpp), grips the preload, flips the toggle to our colour, then starts the lift up to
// `firstLift` (not during the flip: the ratchet motor drives both the winch and the flapper). It presses the
// robot's back onto the wall through the flip, as backOntoToggleAndFlip() does: in the 3D simulator the flapper
// shoves the robot 0.15 in off the wall without it, and pushes the toggle close to a second flip. Prints the start;
// the terminal names goals and pieces as the route does, for Red Left. The next move has to drive off the wall:
// a toggle only counts once no robot touches it.
void startAtToggle(Pt robotCentre, double heading, double firstLift) {
    Pt centre = onField(robotCentre);
    setPose(centre.x, centre.y, onField(heading));
    say("Start: %s %s, at (%.2f, %.2f) facing %.0f\n", blue ? "blue" : "red", rightSide ? "right" : "left", centre.x, centre.y, onField(heading));
    mclEnable(true);
    stepStartedMs = pros::millis();
    clawGrab();
    driveChassis(-TOGGLE_PRESS_VOLTS, -TOGGLE_PRESS_VOLTS);
    flipToggleToOurColour();
    driveChassis(0, 0);
    logStep("toggle");
    liftTo(firstLift);
}

// Picks up the loose Cup+Pin at `piece` without stopping, after the `through` points. The lift goes down to
// LIFT_GRAB and the rollers pull in all the way there; the path slows to GRAB_SPEED and runs straight through
// the piece, at a top speed that has the lift down before the claw gets there. The rollers meet the piece 2.6 in
// before it reaches the claw and must pull it in faster than the robot arrives (their rims run about 40 in/s).
// The lift starts up to `nextLift` as soon as the piece is within GRAB_LIFT_EARLY of the claw (at the path's
// end if it never is), and the distance sensors' map is told the piece is gone. The robot
// ends still rolling at GRAB_SPEED and the next move carries on from there. The rollers are sure to take a piece
// within 1.17 in of the robot's centre line, and sweep one in from about 2 in. Prints how the grab was triggered.
void grabLoosePiece(Pt piece, double nextLift, std::vector<Waypoint> through) {
    liftTo(LIFT_GRAB);
    clawGrab();

    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};  // start of the straight run at the piece
    Pt slowBy = pointShortOf(piece, comingFrom, CLAW_REACH + GRAB_SLOW_BEFORE);                 // down to GRAB_SPEED here
    Pt rollTo = pointShortOf(piece, comingFrom, CLAW_REACH - GRAB_ROLL_PAST);                   // the path's end
    through.push_back({slowBy.x, slowBy.y, GRAB_SPEED / TOP_SPEED});
    through.push_back({rollTo.x, rollTo.y, GRAB_SPEED / TOP_SPEED});

    Pt pieceOnField = onField(piece);
    autograbArmNear(pieceOnField.x, pieceOnField.y, CLAW_REACH + GRAB_LIFT_EARLY, nextLift);
    followPathThrough(through, FORWARDS, KEEP_ROLLING, topSpeedSoLiftIsReady(through, LIFT_GRAB, LIFT_CLOSE_ENOUGH_TO_GRAB));

    char how = autograbHow();                                                 // 'o' by the robot's position, 0 not at all
    double when = how ? autograbWhenMs() / 1000.0 : pros::millis() / 1000.0;  // when it triggered (or now), s
    autograbArm(false);
    mclTaken(pieceOnField.x, pieceOnField.y);
    liftTo(nextLift);
    logStep("took it rolling");
    say("Grab %s: %s at %.2f s\n", piece.name, how == 'o' ? "in by position" : "no trigger before the end of the path", when);
}

// Scores on `goal`: drives through the `through` points into the goal, stops with the claw over it and lets go,
// with the lift going to `liftHeight` on the way. The straight run in comes from the last `through` point (or
// from the robot, with none) and slows to SCORE_SLOW_FRACTION when there is room, at a top speed that gets the
// lift close enough on arrival; if it isn't, the robot waits for it (up to 1.5 s). The path aims SCORE_AIM_PAST
// past the goal because RW's path follower stops up to 1 in short. There the robot presses lightly onto the goal
// (SCORE_PRESS_VOLTS: the reset below is only right with the aligner against the goal's base) while the lift sets
// the piece down into the goal (SCORE_SET_DOWN_DEG), then lets go with the drive off: a piece let go while the
// robot still turns or pushes rolls off. Then, seated, x and y are reset from the goal's known place
// (GOAL_FROM_CENTRE_WHEN_SEATED; the IMU gives the heading), unless it probably isn't seated, or the distance
// sensors know better:
//  - RW had the claw more than SEATED_ONLY_WITHIN from the goal on arrival;
//  - the robot is still moving as the claw finishes letting go (SEATED_STOPPED_WITHIN in its last SEATED_CHECK_MS):
//    nothing stopped it, so it isn't against the goal;
//  - it is still turning then (SEATED_STEADY_DEG): it is pivoting on the goal, not sitting in its notch.
// While it is still moving or turning it waits, up to SEAT_SETTLE_MAX_MS, to see it stop.
// Stopped against the goal, the seat is better than the MCL: tried the other way round (the MCL winning when it
// thought itself sure to 2 in), the MCL was 3 in out in most of the routes it overruled the seat in.
void scoreOnGoal(Pt goal, double liftHeight, std::vector<Waypoint> through) {
    liftTo(liftHeight);

    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};  // start of the straight run into the goal
    bool roomToSlowDown = std::hypot(goal.x - comingFrom.x, goal.y - comingFrom.y) > CLAW_REACH + SCORE_SLOW_FROM + 2;  // over 2 in to spare
    Pt slowBy = pointShortOf(goal, comingFrom, CLAW_REACH + SCORE_SLOW_FROM);  // down to SCORE_SLOW_FRACTION here
    Pt stopAt = pointShortOf(goal, comingFrom, CLAW_REACH - SCORE_AIM_PAST);   // the path's end
    if (roomToSlowDown) through.push_back({slowBy.x, slowBy.y, SCORE_SLOW_FRACTION});
    through.push_back({stopAt.x, stopAt.y, SCORE_SLOW_FRACTION});

    followPathThrough(through, FORWARDS, STOP_AT_END, topSpeedSoLiftIsReady(through, liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE));
    if (liftDegreesLeft(liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE) > 0) {
        waitForLift(liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE, 1500);
        logStep("lift");
    }
    logStep("in");

    driveChassis(SCORE_PRESS_VOLTS, SCORE_PRESS_VOLTS);
    liftTo(liftHeight - SCORE_SET_DOWN_DEG);
    pros::delay(SCORE_SET_DOWN_MS);
    driveChassis(0, 0);
    clawRelease();
    Pt claw = pointAhead({x_pos, y_pos}, getInertialHeading(), CLAW_REACH);  // where RW has the claw
    Pt goalOnField = onField(goal);
    double clawMissOnArrival = std::hypot(claw.x - goalOnField.x, claw.y - goalOnField.y);
    auto wheelsInches = [] { return (getLeftRotationDegree() + getRightRotationDegree()) / 2 / 360.0 * wheel_distance_in; };
    pros::delay(CLAW_LET_GO_MS - SEATED_CHECK_MS);
    double nearEnd = wheelsInches();
    double headingNearEnd = getInertialHeading();
    pros::delay(SEATED_CHECK_MS);
    double pressMoved = std::fabs(wheelsInches() - nearEnd);
    double pressTurned = degreesApart(getInertialHeading(), headingNearEnd);
    // Still settling into the goal's notch: press on until it stops, or SEAT_SETTLE_MAX_MS
    for (int waited = 0; (pressMoved > SEATED_STOPPED_WITHIN || pressTurned > SEATED_STEADY_DEG) && waited < SEAT_SETTLE_MAX_MS; waited += SEATED_CHECK_MS) {
        nearEnd = wheelsInches();
        headingNearEnd = getInertialHeading();
        pros::delay(SEATED_CHECK_MS);
        pressMoved = std::fabs(wheelsInches() - nearEnd);
        pressTurned = degreesApart(getInertialHeading(), headingNearEnd);
    }
    driveChassis(0, 0);

    double heading = getInertialHeading();
    Pt centre = pointAhead(onField(goal), heading, -GOAL_FROM_CENTRE_WHEN_SEATED);
    if (clawMissOnArrival > SEATED_ONLY_WITHIN) {
        say("Goal seat: RW had the claw %.1f in from the goal, no reset\n", clawMissOnArrival);
    } else if (pressMoved > SEATED_STOPPED_WITHIN) {
        say("Goal seat: still moving %.1f in in the press's last %d ms, so not against the goal: no reset\n", pressMoved, SEATED_CHECK_MS);
    } else if (pressTurned > SEATED_STEADY_DEG) {
        say("Goal seat: still turning %.1f deg in the press's last %d ms, so not in the goal's notch: no reset\n", pressTurned, SEATED_CHECK_MS);
    } else {
        say("Goal seat: (%.2f, %.2f) -> (%.2f, %.2f)\n", x_pos, y_pos, centre.x, centre.y);
        setPose(centre.x, centre.y, heading);
        mclPositionSet(SEAT_GOOD_TO_IN, SEAT_GOOD_TO_IN);
    }
    logStep("release");
    say("Scored on %s\n", goal.name);
}

// Backs away from the goal it just scored on: `inchesStraight` straight back at BACK_AWAY_SPEED (the claw's arms
// are around the goal), bringing the lift down to LIFT_GRAB once it has backed LIFT_DOWN_AFTER_BACKING; then, with
// `thenThrough`, a reverse path through those points that swings the nose toward what comes next. It stops at
// the end.
void backAway(double inchesStraight, std::vector<Waypoint> thenThrough) {
    double heading = getInertialHeading();
    Pt clawClear = onField(pointAhead({x_pos, y_pos}, heading, -std::min(LIFT_DOWN_AFTER_BACKING, inchesStraight)));  // lift comes down here (route coordinates)
    Pt straightEnd = onField(pointAhead({x_pos, y_pos}, heading, -inchesStraight));  // end of the straight (route coordinates)

    followPathThrough({{clawClear.x, clawClear.y}}, BACKWARDS, KEEP_ROLLING, BACK_AWAY_SPEED);
    liftTo(LIFT_GRAB);
    followPathThrough({{straightEnd.x, straightEnd.y}}, BACKWARDS, thenThrough.empty() ? STOP_AT_END : KEEP_ROLLING, BACK_AWAY_SPEED);
    if (!thenThrough.empty()) followPathThrough(thenThrough, BACKWARDS, STOP_AT_END, BACK_AWAY_PATH_SPEED);
    logStep("back away");
}

// Takes the Cup+Pin stack at `stack` off its wall, after the `through` points, with the lift down and the rollers
// pulling in, then starts the lift up to `nextLift` as it backs out. A straight drive at the wall won't do: a
// bare cup stands either side of the stack, and the goal is 21.54 in in front of it while the robot is 16.06 in
// long with the rollers, so coming in square its tail would be on the goal (V4 CAD, official field CAD). So:
//  1. It runs in at WALL_RUN_IN_DEG off square, which takes its tail past the goal.
//  2. It swings toward the wall on a tight circle to WALL_GRAB_DEG off square, cut off just before it: the robot
//     coasts the rest, and a few degrees more.
//  3. It pushes straight in, gently, until the stack is in the rollers, which pull it out of the row. The claw
//     motor's current says when it has gripped it (the simulator's never does); only if it gripped is the distance
//     sensors' map told the stack is gone, as one left at the wall still blocks them.
//  4. It backs out round the same circle, tail first along the wall, until it is `backOutDeg` off square. It
//     can't turn on the spot anywhere between the wall and the goal (1.44 in to spare in all). At
//     BACK_OUT_TO_TURN (125) it can: 3.3 in clear of the goal and 2.1 of the wall, on paper; it gets there at
//     full power, as a turn or a drive comes next. At BACK_OUT_ALONG_WALL (90) it slows into ending parallel to
//     the wall, for a toggle next.
// It arrives one of two ways:
//  - Lined up (Left 4, Left 5): no `through` points, and the route stopped it at the line-up point facing down
//    the run-in (within WALL_LINED_UP_WITHIN_DEG). It drives the run-in straight, swings, and squares up with a
//    short turn on the spot, as there is time to turn back the degrees it coasted past.
//  - Curving in (Solo AWP, no time to stop): it bends onto the run-in from where it is. Faster, but the tail
//    passes the goal closer (0.3 in at the least in the simulator), and the robot doesn't end on the run-in, so
//    it needs the two WALL_CURVING_IN corrections (found in the simulator): the path follower stops short, and
//    the swing ends along the wall toward where it came from. Change WALL_CURVING_IN_ENDS_WIDE if Solo AWP's
//    stacks end off-centre the same way every time.
// Nothing here feels the wall or the stack: it is as good as the robot's idea of where it is, about an inch.
void grabWallStack(Pt stack, double nextLift, std::vector<Waypoint> through, double backOutDeg) {
    bool onLeftWall = std::fabs(stack.x) > std::fabs(stack.y);  // as the route is written; otherwise the bottom wall
    double facingWall = onLeftWall ? 270 : 180;                  // heading square to the wall
    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};  // where the robot comes from
    bool wallOnRight = onLeftWall ? comingFrom.y > stack.y : comingFrom.x < stack.x;  // as the robot runs in
    int side = wallOnRight ? +1 : -1;                                                  // +1: the wall is on the robot's right
    double runInHeading = facingWall - side * WALL_RUN_IN_DEG;
    double grabHeading = facingWall - side * WALL_GRAB_DEG;
    double towardWall = side * 90;  // added to a heading: toward the robot's wall side
    bool stoppedFacingRunIn = through.empty() && degreesApart(getInertialHeading(), onField(runInHeading)) <= WALL_LINED_UP_WITHIN_DEG;  // lined up; otherwise curving in

    double offSquare = WALL_GRAB_DEG * M_PI / 180;  // radians
    double centreFromWall = ROBOT_FRONT * std::cos(offSquare) + BRACE_TIP_FROM_CENTRE_LINE * std::sin(offSquare);  // with the stack, a front brace's tip on the wall
    double stackAhead = (centreFromWall - STACK_FROM_WALL) / std::cos(offSquare);  // stack ahead of the robot's centre then: 7.72 in at 22 degrees

    Pt aim = stoppedFacingRunIn ? stack : pointAhead(stack, facingWall + side * 90, WALL_CURVING_IN_ENDS_WIDE);  // what the grab aims at
    Pt swingEnd = pointAhead(aim, grabHeading, -(stackAhead + WALL_PUSH));                    // WALL_PUSH short of having the stack
    Pt swingCentre = pointAhead(swingEnd, grabHeading + towardWall, WALL_SWING_RADIUS);       // centre of the swing's circle
    Pt swingStart = pointAhead(swingCentre, runInHeading + towardWall, -WALL_SWING_RADIUS);   // end of the run-in
    Pt lineUp = pointAhead(swingStart, runInHeading, -WALL_LINE_UP_BACK);                     // line-up point, on the run-in
    Pt runInEnd = stoppedFacingRunIn ? swingStart : pointAhead(swingStart, runInHeading, WALL_CURVING_IN_STOPS_SHORT);  // end of the path down the run-in

    liftTo(LIFT_GRAB);
    clawGrab();

    double fromLineUp = distanceTo(onField(lineUp));
    bool atLineUpPoint = fromLineUp <= WALL_LINE_UP_SKIP_WITHIN;  // close enough to leave the line-up point out
    say("Wall stack: %.2f in from the line-up point (%.2f, %.2f)%s\n", fromLineUp, lineUp.x, lineUp.y, stoppedFacingRunIn ? ", lined up" : atLineUpPoint ? ", curving in" : ", curving in through it");
    if (!atLineUpPoint) through.push_back({lineUp.x, lineUp.y, WALL_LINE_UP_FRACTION});
    through.push_back({runInEnd.x, runInEnd.y, WALL_SWING_START_FRACTION});
    followPathThrough(through, FORWARDS, STOP_AT_END);
    slowTo(WALL_SWING_ENTRY_IPS, WALL_SWING_ENTRY_MAX_MS);
    logStep("to the wall stack");

    curveToHeading(grabHeading, side * WALL_SWING_RADIUS, WALL_SWING_VOLTS, WALL_SWING_STOP_EARLY_DEG, 0);
    if (stoppedFacingRunIn) turnToAngle(onField(grabHeading), slowedLimit(WALL_SQUARE_UP_MS), true, cappedVolts(12));
    driveChassis(0, 0);
    logStep("swung to face it");

    double push = std::clamp(distanceTo(onField(aim)) - stackAhead - WALL_PUSH_STOP_SHORT, 0.0, 2 * WALL_PUSH);  // from where the swing really ended, in
    clawPullIn(WALL_PULL_MS);  // the side cups stall the rollers; keep pulling instead of dropping to a light hold
    driveTo(push, slowedLimit(WALL_PUSH_MS), true, cappedVolts(WALL_PUSH_VOLTS));
    driveChassis(0, 0);
    pros::delay(CLAW_PULL_IN_MS);
    bool gripped = clawHasPiece();  // the claw motor's current says it has the stack (never in the simulator)
    logStep("pushed onto the stack");
    if (gripped) mclTaken(onField(stack).x, onField(stack).y);
    liftTo(nextLift);

    double backOutHeading = facingWall - side * backOutDeg;  // on the run-in's side
    if (backOutDeg > BACK_OUT_ALONG_WALL) {
        curveToHeading(backOutHeading, side * WALL_SWING_RADIUS, WALL_BACK_OUT_VOLTS, 0, CURVE_AIM_PAST_DEG);
    } else {
        curveToHeading(backOutHeading, side * WALL_SWING_RADIUS, WALL_BACK_OUT_VOLTS, WALL_BACK_OUT_STOP_EARLY_DEG, 0);
    }
    logStep("wall stack");
    say("Grab %s: %s\n", stack.name, gripped ? "gripped" : "no grip felt");
}

// Backs onto a second toggle from wherever the robot is and flips it to our colour. `robotCentreAtToggle` and
// `heading` are the robot's place and heading with its back on the toggle, as in startAtToggle().
//  1. One backwards arc (RW's curveCircle()) ends square to the wall, in line with the toggle, TOGGLE_ARC_ENDS_OUT
//     from the wall. If that arc would reach the wall too soon, the robot first backs straight, the way it is
//     facing, until it fits. If no arc fits (one that backs it toward the toggle's line, radius
//     TOGGLE_ARC_MIN_RADIUS to TOGGLE_ARC_MAX_RADIUS), it skips this step.
//  2. It backs straight onto the wall (RW's moveToPoint(), backwards).
//  3. It presses its back onto the wall and keeps a light press on through the flip: the move can stop up to an
//     inch short, the flapper has to reach the toggle, and its push must not walk the robot off the wall.
//  4. With its back flat on the wall the robot knows how far it is from that wall: if it is within
//     TOGGLE_SQUARE_WITHIN_DEG of square, that coordinate is reset to `robotCentreAtToggle`'s, the other kept.
// The next move has to drive off the wall: a toggle only counts once no robot touches it. The TOGGLE_ numbers
// from TOGGLE_STRAIGHT_VOLTS on were all found in the simulator. TODO: practice
void backOntoToggleAndFlip(Pt robotCentreAtToggle, double heading) {
    Pt robot = robotOnRoute();
    double h = heading * M_PI / 180;
    double dx = robot.x - robotCentreAtToggle.x, dy = robot.y - robotCentreAtToggle.y;
    double toTheSide = dx * std::cos(h) - dy * std::sin(h);   // right of the line it backs down, in
    double outFromWall = dx * std::sin(h) + dy * std::cos(h);  // still to go to have its back on the wall, in
    double toTurn = std::remainder(onField(getInertialHeading()) - heading, 360.0);  // degrees, + : anticlockwise

    double turn = std::fabs(toTurn) * M_PI / 180;  // toTurn's size, radians
    bool towardTheLine = toTheSide * toTurn > 0;   // backing takes it toward the line, not away
    double arcNeedsOut = std::fabs(toTheSide) * std::sin(turn) / (1 - std::cos(turn) + 1e-9);  // how far out from the wall the arc has to start, in
    double straightFirst = towardTheLine ? std::max(0.0, arcNeedsOut - (outFromWall - TOGGLE_ARC_ENDS_OUT)) : 0;  // straight back before the arc, in
    double sideLeftForArc = std::fabs(toTheSide) - straightFirst * std::sin(turn);  // still to the side after that straight, in
    double radius = (toTheSide > 0 ? 1 : -1) * sideLeftForArc / (1 - std::cos(turn) + 1e-9);  // in; + : the circle's centre is on the robot's right
    bool arcFits = towardTheLine && std::fabs(radius) >= TOGGLE_ARC_MIN_RADIUS && std::fabs(radius) <= TOGGLE_ARC_MAX_RADIUS;
    say("Toggle: %.1f in to the side, %.1f in out, %.1f deg to turn: straight back %.1f, arc radius %.1f%s\n", toTheSide, outFromWall, toTurn, straightFirst, radius, arcFits ? "" : " (no arc)");
    if (arcFits && straightFirst > TOGGLE_ROLLS_ON + 0.5) {
        driveTo(-(straightFirst - TOGGLE_ROLLS_ON), timeLimitMs(straightFirst), KEEP_ROLLING, cappedVolts(TOGGLE_STRAIGHT_VOLTS));
    }
    double stopEarly = TOGGLE_ARC_STOP_EARLY_DEG * cappedVolts(TOGGLE_ARC_VOLTS) / TOGGLE_ARC_VOLTS;  // slowed by AUTON_SPEED, it turns less by itself
    if (arcFits) curveToHeading(heading, radius, TOGGLE_ARC_VOLTS, stopEarly, CURVE_AIM_PAST_DEG);
    logStep("to the toggle");

    Pt intoWall = onField(pointAhead(robotCentreAtToggle, heading, -0.5));  // half an inch past, so it gets there
    moveToPoint(intoWall.x, intoWall.y, -1, slowedLimit(TOGGLE_REVERSE_MS), true, cappedVolts(TOGGLE_REVERSE_VOLTS));
    driveChassis(-TOGGLE_PRESS_VOLTS, -TOGGLE_PRESS_VOLTS);
    pros::delay(TOGGLE_PRESS_MS);
    flipToggleToOurColour();
    driveChassis(0, 0);

    if (degreesApart(getInertialHeading(), onField(heading)) <= TOGGLE_SQUARE_WITHIN_DEG) {
        robot = robotOnRoute();
        bool onLeftOrRightWall = std::fabs(std::sin(heading * M_PI / 180)) > 0.7;
        Pt corrected = onField(onLeftOrRightWall ? Pt{robotCentreAtToggle.x, robot.y} : Pt{robot.x, robotCentreAtToggle.y});
        say("Back on the wall: (%.2f, %.2f) -> (%.2f, %.2f)\n", x_pos, y_pos, corrected.x, corrected.y);
        setPose(corrected.x, corrected.y, getInertialHeading());
        // The wall gives the distance from it, not the place along it
        mclPositionSet(onLeftOrRightWall ? FIXED_SPREAD_ON_WALL_IN : -1, onLeftOrRightWall ? -1 : FIXED_SPREAD_ON_WALL_IN);
    }
    logStep("toggle");
}

}  // namespace auton
