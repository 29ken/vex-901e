#include "auton.hpp"

namespace auton {

constexpr double GRAB_SPEED = 45;         // speed through a loose piece, in/s. TODO: practice
constexpr double GRAB_SLOW_BEFORE = 6.5;  // down to GRAB_SPEED this far before the piece reaches the claw, in
constexpr double GRAB_ROLL_PAST = 1.0;    // the path ends with the claw this far past the piece, in
constexpr double GRAB_LIFT_EARLY = 0.75;  // lift starts up once the piece is this close to the claw and the rollers grip it (or at the path's end), in

constexpr double SCORE_SLOW_FROM = 8;                 // down to SCORE_SLOW_FRACTION this far before the claw is over the goal, in
constexpr double SCORE_SLOW_FRACTION = 0.7;           // speed into the goal, fraction of TOP_SPEED
constexpr double SCORE_AIM_PAST = 0;                  // aims the claw this far past the goal's centre, in
constexpr double SCORE_REACHED_WITHIN = 0.1;          // the press onto the goal stops once the claw is this close to over its centre, in
constexpr double SCORE_PRESS_VOLTS = 2;               // light press onto the goal while the lift sets the piece down
// Over the goal, the lift sets the piece down into it before the claw lets go, and the robot lets go unpowered.
// Dropped from where it arrived (before 2026-12-23), the preload went in only 4 times in 10 in the 3D simulator:
// the robot was still turning, or pressing on, as it let go, and the pin rolled off the far side or caught on the
// rim. Set down this way it went in 96 times in 96 (12 routes x 8 seeds; 75 to 105 degrees all did).
constexpr double SCORE_SET_DOWN_DEG = 1.18 * LIFT_DEG_PER_IN;  // lift degrees down from the scoring height (1.2 in). TODO: practice
constexpr int SCORE_SET_DOWN_MS = 110;                // time for the lift to get there (1.2 in at 1100 deg/s takes about 40 ms). TODO: practice
constexpr double GOAL_FROM_CENTRE_WHEN_SEATED = 6.2;  // goal's centre ahead of the robot's when seated, in. CAD: 5.82-6.23; 3D sim, 14 seats: 6.07-6.36. TODO: measure
// Onto a goal that already carries a pin, the piece is a cup going over that pin. It arrives higher than onto a
// bare goal: braking pitches the robot forward and the cup's rim, 0.5 in over the pin on paper, knocked it off
// (3D sim). It is then set down further, so the cup's bell is round the pin's top before the claw lets go.
constexpr double SCORE_OVER_PIN_HIGHER_DEG = 0.92 * LIFT_DEG_PER_IN;  // lift degrees more on arrival (0.9 in). TODO: practice
constexpr double SCORE_MEET_FRACTION = 0.3;           // speed as the robot meets the goal, fraction of TOP_SPEED (17 in/s). TODO: practice
constexpr double SCORE_TALL_LIFT_DEG = 11.8 * LIFT_DEG_PER_IN;           // a goal whose piece is carried in higher than this (about 12 in) is met at...
constexpr double SCORE_VERY_TALL_LIFT_DEG = 30 * LIFT_DEG_PER_IN;        // a piece carried in higher than this (the sixth of a stack)...
constexpr double SCORE_VERY_TALL_DOWN_MORE_DEG = 1.3 * LIFT_DEG_PER_IN;  // ...is set down this much further (1.3 in)...
constexpr int SCORE_VERY_TALL_HOLD_MS = 160;                             // ...and held this much longer before the claw opens. TODO: practice
constexpr double SCORE_SLOW_TALL_FRACTION = 0.45;     // ...this fraction of TOP_SPEED, not SCORE_SLOW_FRACTION. TODO: practice
constexpr double SCORE_EMPTY_CHECK_AT = 8;             // the claw is checked for a piece this far before it is over the goal, in
constexpr double SCORE_STOPPED_NEAR = 2.5;            // the drive in may end early within this of its end, in...
constexpr double SCORE_STOPPED_IN = 0.02;             // ...once the wheels turn less than this in 10 ms (2 in/s)...
constexpr int SCORE_BUZZER_OPEN_MS = 60;              // raceTheBuzzer(): the claw is opened this long before the buzzer at the latest, set down or not (3D sim: a piece leaves the claw 40 ms after it is told to open)
constexpr int SCORE_STOPPED_MS = 80;                  // ...for this long: the goal has stopped the robot
constexpr double SCORE_EASE_FROM = 3;                 // the last inches before the goal are driven by speed, not by the path, from here, in
constexpr double SCORE_EASE_IN_S = 14;                // ...braking to this speed and holding it until the goal stops the robot, in/s. TODO: practice
constexpr double SCORE_EASE_BRAKE_VOLTS = 8;          // ...the brake: reverse volts while faster than that by SCORE_EASE_OVER
constexpr double SCORE_EASE_OVER = 4;                 // in/s
constexpr double SCORE_EASE_VOLTS_PER_IN_S = 0.14;    // volts that hold a speed (2 V rolls at about 15 in/s)
constexpr double SCORE_EASE_MORE_VOLTS_PER_IN_S = 0.1;  // ...and more for every in/s too slow, up to
constexpr double SCORE_EASE_MAX_VOLTS = 3.5;          // ...this (from 6 V up the wheels spin against the goal and never read as stopped: 3D sim)
constexpr double SCORE_LIFT_UP_BY_IN = 4;            // the lift has to be up by the time the claw is this far from over the goal: nearer, the piece it carries
                                                     // is over what stands on the goal (a pin is 1.6 in in radius). The robot waits there if it is early. (With
                                                     // the lift only up as the robot seated, the cup it carried knocked the top pin off the stack in 2 runs of 48.)
constexpr int SCORE_EASE_STOPPED_MS = 40;             // stopped: slower than 2 in/s for this long
constexpr double SCORE_SHOVE_IF_SHORT = 0.75;         // stopped this far before the claw is over the goal (a loose cup under the frame, the
constexpr double SCORE_SHOVE_VOLTS = 5.5;             // aligner's tip on the goal's base): this hard a shove, steering at the goal,
constexpr int SCORE_SHOVE_MS = 250;                   // for this long at most. TODO: practice
constexpr double SCORE_EASE_STEER_VOLTS_PER_DEG = 0.15;  // ...steering at the goal, up to SCORE_EASE_STEER_VOLTS
constexpr double SCORE_EASE_STEER_VOLTS = 2;
constexpr int SCORE_EASE_MAX_MS = 1500;               // ...and it gives up after this long
constexpr double SCORE_AIM_WITHIN_DEG = 9;            // the path in ended facing further than this off the goal: a short turn to face it
constexpr int SCORE_AIM_MS = 250;                     // time limit for that turn
constexpr double SEATED_ONLY_WITHIN = 3.0;            // no reset on the goal if RW had the claw further than this from it, in
constexpr double SEATED_STOPPED_WITHIN = 0.3;         // no reset if the robot still moved this far in the last SEATED_CHECK_MS of letting go: nothing stopped it, in
constexpr double SEATED_STEADY_DEG = 1.0;            // ...or still turned this far in it: pivoting on the goal, not in its notch (3D sim: 2 in out)
constexpr int SEATED_CHECK_MS = 50;                   // the time those two are measured over: the end of the claw's let-go, with the drive off
constexpr int SEAT_SETTLE_MAX_MS = 250;               // still moving after the claw has let go: wait this much longer at most to see it stop
constexpr double SEAT_GOOD_TO_IN = 1.0;               // how far out the position may be just after a reset from the goal, in. TODO: practice

constexpr double BACK_AWAY_SPEED = 30;         // straight reverse off the goal, in/s; any faster and it runs past the end
constexpr double BACK_AWAY_HIGH_LIFT_IN = 20;     // quickHolds(): with the lift this far up or more as it starts...
constexpr double BACK_AWAY_HIGH_LIFT_SPEED = 20;  // ...a reverse that ends in a stop is no faster than this, in/s (see backAway())
constexpr double BACK_UP_VOLTS = 7;            // backUpStraight(): a short straight reverse
constexpr double BACK_UP_ROLLS_ON = 0.4;       // ...which runs on this far after the power is cut, in. TODO: practice
constexpr int BACK_UP_MAX_MS = 600;
constexpr double BACK_AWAY_PATH_SPEED = 42;    // reverse path after the straight, in/s
constexpr double BACK_AWAY_PIVOTED_DEG = 6;    // a straight reverse off a goal that turned the robot more than this had a side held
constexpr double BACK_AWAY_PIVOTED_MORE_IN = 4; // ...and reverses this much further. TODO: practice
constexpr double LIFT_DOWN_AFTER_BACKING = 2;  // backing away, the lift comes down once the claw is this far back, in. TODO: practice

constexpr double WALL_GRAB_DEG = 28;                // the straight run at the stack, off square to the wall (3D sim's bench: 0 to 28 take it; 20 passes the goal 1.5 in too close; 32 placed 24 pins in 6 runs where 28 placed 28)
constexpr double WALL_AIM_TO_SIDE = 0.4;            // the claw's centre line passes the stack this far to the side away from the wall's near end, in (bench: 1.2 in the other way misses)
constexpr double WALL_RUN_SPEED = 40;               // top speed of the drive to a wall stack, in/s
constexpr double WALL_STRAIGHT_IN = 4.5;            // length of the straight run at the stack, in
constexpr double WALL_STRAIGHT_FRACTION = 0.45;     // speed onto that straight, fraction of WALL_RUN_SPEED
constexpr double WALL_ARRIVE_FRACTION = 0.2;        // speed arriving at the stack
constexpr double WALL_STOP_OFF_WALL = 0.5;          // the drive in ends with the front brace this far off the wall, in (the rollers reach the stack 1.5 in sooner)
constexpr double WALL_PUSH_VOLTS = 2.5;             // light push on toward the stack while waiting for the rollers to have it
constexpr int WALL_PUSH_MS = 150;                   // ...for this long at most
constexpr int WALL_GRIP_WAIT_MS = 500;              // waits this long at most for the rollers to stall on the stack
constexpr int WALL_GRIP_STEADY_MS = 80;             // ...stalled this long in a row counts (40 lifted a cup still 0.5 in short of its seat: it hung 3.3 in low)
constexpr double WALL_STOPPED_NEAR = 2.5;          // raceTheBuzzer(): the drive in may end early within this of its end, in...
constexpr double WALL_STOPPED_IN = 0.04;           // ...once the wheels turn less than this in 10 ms (4 in/s)...
constexpr int WALL_STOPPED_MS = 30;                // ...for this long: the stack and the wall have stopped the robot
constexpr int WALL_RUN_MAX_MS = 3000;              // the longest drive in at a wall stack: the rollers pull at full power all through it
constexpr int WALL_PULL_MS = 800;                   // rollers at full power this long from the push on, stalled or not (TODO: practice)
// A match load at a loader (skills). TODO: practice, all of these: no real loader has been driven at
constexpr double LOADER_RUN_SPEED = 34;            // the drive in at the piece, in/s
constexpr double LOADER_STOP_SHORT = 1.4;          // the drive in ends with the piece this far ahead of its seat in the claw, in (the rollers draw it the rest)
constexpr int LOADER_GRIP_WAIT_MS = 600;           // waits this long at most for the rollers to stall on the piece
constexpr int LOADER_GRIP_STEADY_MS = 80;          // ...stalled this long in a row counts
constexpr double LOADER_BACK_OUT_IN = 7;           // straight back off the loader before anything else, in
constexpr double LOADER_LIFT_AFTER_IN = 3.5;       // the lift starts up once it has backed this far: the loader's frame stands over where the piece was
constexpr double LOADER_BACK_OUT_VOLTS = 8;
constexpr double WALL_NEIGHBOURS_WITHIN = 4;         // the cups either side of a wall stack stand 3.15 in from it, in
constexpr double WALL_LINE_UP_BACK_MIN = 6;         // backOntoWallStackRun() reverses at least this far off the goal (room to turn), in
constexpr double WALL_LINE_UP_BACK_MAX = 20;        // ...and at most this far
constexpr int WALL_LINE_UP_TURN_MS = 600;           // time limit for its turn to face down the run
constexpr double WALL_PIVOT_DEG = 40;               // back-out from the wall: the first part, a pivot, turns this far...
constexpr double WALL_PIVOT_STOP_EARLY_DEG = 15;    // ...cut off this early (the robot turns on by itself)...
constexpr double WALL_PIVOT_VOLTS = 10;             // ...with the side away from the wall reversing at this...
constexpr double WALL_PIVOT_INNER = 0.4;            // ...and the side by the wall driving forward at this fraction of it
constexpr int WALL_PIVOT_MAX_MS = 350;              // ...for this long at most (stalled on the cups by the stack: 3D sim, 4 runs in 12, when it had come in squarer to the wall)
constexpr double WALL_BACK_STRAIGHT_IN = 4;         // then straight back along the wall this far, in...
constexpr double WALL_BACK_STEER_VOLTS_PER_DEG = 0.25;  // ...holding the pivot's heading
constexpr double WALL_BACK_STEER_VOLTS = 4;
constexpr double WALL_BACK_OUT_VOLTS = 12;          // ...and a reverse curve the rest of the way: the outside at this...
constexpr double WALL_BACK_OUT_INNER = -0.7;        // ...and the side by the wall at this fraction of it (negative: forward, a second pivot)
constexpr double WALL_BACK_OUT_ROLLS_ON_DEG = 25;   // ...cut off this early: the robot turns on by itself
constexpr int WALL_SWING_MAX_MS = 1500;             // the back-out gives up after this long
constexpr double WALL_BACK_OUT_STOP_EARLY_DEG = 10; // a back-out before a toggle is cut off this early, to end parallel to the wall

// Flips to turn a yellow toggle our colour. The flaps come up from below and roll the toggle's field side up (901E,
// 2026-12-23; it can't be flipped the other way). A red-side toggle starts with yellow up, red facing out of the
// field and blue down (game manual, Appendix A, "Toggle Assembly - Starting Orientation"), so rolled that way it
// shows blue after one roll and red after two; a blue-side one is its mirror image. TODO: practice: watch one
constexpr int TOGGLE_FLIPS_RED = 2;
constexpr int TOGGLE_FLIPS_BLUE = 2;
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
constexpr double TOGGLE_FLAPS_FROM_IN = 3.0;     // a flip in a hurry (LEAVE_EARLY): the flaps start when the robot's centre is this close to where it will be on the wall, in (3D sim: 2.5 turns it in 18 runs of 18; from 4 or 5.5 in they come round before the robot is there, 3 and 6 misses in 6)
constexpr double TOGGLE_OVER_DEG = 140;          // flaps this far round: the toggle is over, and a robot in a hurry may drive off (3D sim: it shows the new colour at about 130)
constexpr int TOGGLE_SETTLE_MS = 150;            // LEAVE_WHEN_OVER: between the two flips, for the toggle to come to rest
constexpr int TOGGLE_PRESS_LONG_MS = 250;        // LEAVE_WHEN_OVER: pressing before the flapper starts
constexpr int TOGGLE_PRESS_MS = 40;               // pressing before the flapper starts
constexpr double TOGGLE_SQUARE_WITHIN_DEG = 4;    // position reset from the wall only if this square to it
constexpr double FIXED_SPREAD_ON_WALL_IN = 0.5;  // how far out the distance from the wall may be just after that reset, in

constexpr double TURN_STOP_EARLY_DEG = 4;  // turnToFace() is cut off this far before its heading
constexpr int HOLD_STILL_MS = 100;         // stopAndHold()'s hold
// quickHolds(): the same waits cut to what the 3D sim showed they need, for a route that is short of time
// (Skills, 16 pins in the minute). Each was tried alone on 12 runs and kept only if every piece was still let go
// within 0.6 in of its goal. TODO: practice, one at a time, on the robot.
constexpr double TURN_STOP_EARLY_QUICK_DEG = 8;  // turnToFace() cut off this early (9 and 10: a run in 48 fell apart; 12: pieces lost, 4 runs in 12)
constexpr double HOLD_STILL_IN_S = 2;            // stopAndHold() ends once both sides' wheels are under this, in/s (5: the toggle missed)
constexpr int SCORE_EASE_STOPPED_QUICK_MS = 20;  // stopped against the goal: slower than 2 in/s for this long
constexpr int SCORE_SET_DOWN_QUICK_MS = 70;      // the set-down
constexpr int CLAW_LET_GO_QUICK_MS = 60;         // the claw letting go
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
static std::uint32_t autonStartedMs = 0; // when the route started (startAtToggle())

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
// `settleMs`: a wait between one flip and the next, for the toggle to come to rest.
static void flipToggleToOurColour(bool leaveEarly = false, int settleMs = 0) {
    int flips = blue ? TOGGLE_FLIPS_BLUE : TOGGLE_FLIPS_RED;
    for (int i = 0; i < flips; i++) {
        if (i > 0 && settleMs > 0) pros::delay(settleMs);
        if (leaveEarly && i == flips - 1) flipTogglePast(TOGGLE_OVER_DEG);
        else flipToggle();
    }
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

static bool holdOnlyUntilStill = false;  // quickHolds()
static bool racingTheBuzzer = false;     // raceTheBuzzer()
static std::vector<Waypoint> pathInBackground;  // scoreOnGoal()'s path in (runAsync() takes no inputs)
static double pathInBackgroundSpeed = 0;
static Pt toggleIntoWall;                                          // backOntoToggleAndFlip()'s last reverse (runAsync() takes no inputs)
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
    waitUntilTurned(toTurn - (holdOnlyUntilStill ? TURN_STOP_EARLY_QUICK_DEG : TURN_STOP_EARLY_DEG));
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

// Turns the short waits on (or off) for the rest of the route: see the QUICK constants. startAtToggle() turns
// them off, so a route has them only if it asks after starting.
void quickHolds(bool on) { holdOnlyUntilStill = on; }
void raceTheBuzzer(bool on) { racingTheBuzzer = on; }

// Stops the drive dead and holds still for HOLD_STILL_MS, for use before a turn. Every RW move starts by letting
// the motors coast, so a robot still rolling when a turn starts carries on about 1 in into the turn.
void stopAndHold() {
    driveChassis(0, 0);
    stopChassis(pros::MotorBrake::hold);
    if (!holdOnlyUntilStill) {
        pros::delay(HOLD_STILL_MS);
        return;
    }
    // quickHolds(): only until both sides' wheels are under HOLD_STILL_IN_S (each look takes 20 ms)
    for (int waited = 0; waited < HOLD_STILL_MS; waited += 20) {
        double left = getLeftRotationDegree(), right = getRightRotationDegree();
        pros::delay(20);
        double perDeg = wheel_distance_in / 360.0 / 0.02;
        if (std::fabs(getLeftRotationDegree() - left) * perDeg <= HOLD_STILL_IN_S && std::fabs(getRightRotationDegree() - right) * perDeg <= HOLD_STILL_IN_S) break;
    }
}

// Starts an auton with the robot's back against the wall at a toggle, holding the preload: sets the robot's pose
// from `robotCentre` and `heading` (route coordinates), turns on the distance sensors that keep x and y right
// from here on (mcl.hpp), grips the preload, flips the toggle to our colour, then starts the lift up to
// `firstLift` (not during the flip: the ratchet motor drives both the winch and the flapper). It presses the
// robot's back onto the wall through the flip, as backOntoToggleAndFlip() does: in the 3D simulator the flapper
// shoves the robot 0.15 in off the wall without it, and pushes the toggle close to a second flip. Prints the start;
// the terminal names goals and pieces as the route does, for Red Left. The next move has to drive off the wall:
// a toggle only counts once no robot touches it.
static double periodSeconds = AUTON_SECONDS;  // how long this run is: the autonomous period, or a skills run's minute
void startAtToggle(Pt robotCentre, double heading, double firstLift) {
    Pt centre = onField(robotCentre);
    setPose(centre.x, centre.y, onField(heading));
    say("Start: %s %s, at (%.2f, %.2f) facing %.0f\n", blue ? "blue" : "red", rightSide ? "right" : "left", centre.x, centre.y, onField(heading));
    mclEnable(true);
    stepStartedMs = pros::millis();
    autonStartedMs = stepStartedMs;
    periodSeconds = AUTON_SECONDS;  // (skills() makes it a minute with runFor())
    holdOnlyUntilStill = false;     // (skills() turns it on with quickHolds())
    racingTheBuzzer = false;        // (Solo AWP turns it on with raceTheBuzzer())
    clawGrab();
    driveChassis(-TOGGLE_PRESS_VOLTS, -TOGGLE_PRESS_VOLTS);
    flipToggleToOurColour(LEAVE_EARLY);  // off the wall once the toggle is over; the lift waits for the flaps to park (lift.cpp)
    driveChassis(0, 0);
    logStep("toggle");
    liftTo(firstLift);
}

void runFor(double seconds) { periodSeconds = seconds; }
double secondsLeftInAuton() { return periodSeconds - (pros::millis() - autonStartedMs) / 1000.0; }

bool timeForAnotherPiece(double needs, const char* what) {
    double left = secondsLeftInAuton();
    if (left >= needs) return true;
    say("%.1f s left and %s needs %.1f: left out, the route ends here\n", left, what, needs);
    return false;
}

// Picks up the loose Cup+Pin at `piece` without stopping, after the `through` points. The lift goes down to
// LIFT_GRAB and the rollers pull in all the way there; the path slows to GRAB_SPEED and runs straight through
// the piece, at a top speed that has the lift down before the claw gets there. The rollers meet the piece 2.6 in
// before it reaches the claw and must pull it in faster than the robot arrives (their rims run about 40 in/s).
// The lift starts up to `nextLift` once the piece is within GRAB_LIFT_EARLY of the claw and the rollers grip it
// (claw.cpp), or at the path's end if that comes first, and the distance sensors' map is told the piece is gone. The robot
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
// from the robot, with none) and slows to SCORE_SLOW_FRACTION when there is room (SCORE_SLOW_TALL_FRACTION with
// the lift high). If the lift isn't up by SCORE_LIFT_UP_BY_IN out, the robot stops there and waits for it (up to
// 1.5 s). The last SCORE_EASE_FROM inches are driven by speed. There the robot presses lightly onto the goal
// (SCORE_PRESS_VOLTS: the reset below is only right with the aligner against the goal's base) while the lift sets
// the piece down into the goal (SCORE_SET_DOWN_DEG), then lets go with the drive off: a piece let go while the
// robot still turns or pushes rolls off. Then, seated, x and y are reset from the goal's known place
// (GOAL_FROM_CENTRE_WHEN_SEATED; the IMU gives the heading), unless it probably isn't seated:
//  - RW had the claw more than SEATED_ONLY_WITHIN from the goal on arrival;
//  - the robot is still moving as the claw finishes letting go (SEATED_STOPPED_WITHIN in its last SEATED_CHECK_MS):
//    nothing stopped it, so it isn't against the goal;
//  - it is still turning then (SEATED_STEADY_DEG): it is pivoting on the goal, not sitting in its notch.
// While it is still moving or turning it waits, up to SEAT_SETTLE_MAX_MS, to see it stop.
// Stopped against the goal, the seat is better than the MCL: tried the other way round (the MCL winning when it
// thought itself sure to 2 in), the MCL was 3 in out in most of the routes it overruled the seat in.
void scoreOnGoal(Pt goal, double liftHeight, std::vector<Waypoint> through) {
    bool ontoPin = liftHeight > LIFT_ALLIANCE_GOAL + 1;  // every goal but a bare alliance goal
    double setDown = SCORE_SET_DOWN_DEG + (ontoPin ? SCORE_OVER_PIN_HIGHER_DEG : 0);
    if (ontoPin) liftHeight += SCORE_OVER_PIN_HIGHER_DEG;
    liftTo(liftHeight);

    // The goal is what stops the robot: its aligner seats on the goal's base. The path slows on the way in (more
    // with the lift high, when the robot's weight is high too), and the last SCORE_EASE_FROM inches are driven by
    // speed (below).
    double slowTo = liftHeight > SCORE_TALL_LIFT_DEG ? SCORE_SLOW_TALL_FRACTION : SCORE_SLOW_FRACTION;
    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};  // start of the straight run into the goal
    bool roomToSlowDown = std::hypot(goal.x - comingFrom.x, goal.y - comingFrom.y) > CLAW_REACH + SCORE_SLOW_FROM + 2;  // over 2 in to spare
    Pt slowBy = pointShortOf(goal, comingFrom, CLAW_REACH + SCORE_SLOW_FROM);  // down to `slowTo` here
    Pt stopAt = pointShortOf(goal, comingFrom, CLAW_REACH - SCORE_AIM_PAST);   // the path's end
    if (roomToSlowDown) through.push_back({slowBy.x, slowBy.y, slowTo});
    // ...and its last point asks for less still. That does not slow the robot much (RW's follower brakes gently:
    // left to it, the robot met the goal at 25 to 35 in/s).
    double meetAt = std::min(slowTo, SCORE_MEET_FRACTION);
    through.push_back({stopAt.x, stopAt.y, meetAt});

    // The drive in runs in the background, so it can be ended when the goal has stopped the robot: RW's follower
    // only ends at the path's end, and with RW's position 1 in short of where the robot really was it pushed on
    // against the goal for its whole time limit, over 2 s (3D sim; the "stuck at the goal").
    Pt goalAt = onField(goal);
    auto wheelsInches = [] { return (getLeftRotationDegree() + getRightRotationDegree()) / 2 / 360.0 * wheel_distance_in; };
    pathInBackground = through;
    // No slower for a lift still on its way up: the robot stops SCORE_LIFT_UP_BY_IN out and waits for it there
    // (below). Paced to the lift instead (until 2026-12-22) it crawled in at 10 to 16 in/s and seated 0.45 s
    // after the lift was up.
    pathInBackgroundSpeed = TOP_SPEED;
    double liftNearly = LIFT_CLOSE_ENOUGH_TO_SCORE + (ontoPin ? SCORE_OVER_PIN_HIGHER_DEG * 0.85 : 0);  // within this of its height the piece clears what stands on the goal
    runAsync([] { followPathThrough(pathInBackground, FORWARDS, STOP_AT_END, pathInBackgroundSpeed); });
    pros::delay(30);
    bool emptyChecked = false;
    for (int stopped = 0; isMotionRunning();) {
        double before = wheelsInches();
        pros::delay(10);
        // Nothing gripped (the grab before this missed): the rollers stop before they reach the goal, or they
        // would pull what is already on it back off. The move itself still runs, so the rest of the route keeps
        // its timing and its places. Checked this close to the goal and not at the start: straight after a
        // rolling grab the rollers are still drawing the piece in and have not stalled on it yet.
        if (!emptyChecked && distanceTo(goalAt) < CLAW_REACH + SCORE_EMPTY_CHECK_AT) {
            emptyChecked = true;
            if (!clawHasPiece()) {
                say("Score on %s: the claw has gripped nothing; rollers stopped\n", goal.name);
                clawRest();
            }
        }
        bool atGoal = distanceTo(goalAt) < CLAW_REACH + SCORE_STOPPED_NEAR;
        stopped = atGoal && std::fabs(wheelsInches() - before) < SCORE_STOPPED_IN ? stopped + 10 : 0;
        if (stopped >= SCORE_STOPPED_MS) {
            cancelMotion();
            say("Score on %s: stopped against it %.1f in before the path's end\n", goal.name, distanceTo(goalAt) - CLAW_REACH);
            break;
        }
        // The lift not up yet with the claw about to come over what stands on the goal: stop here until it is.
        // (Timing the robot's speed to arrive as the lift does was no quicker: 3D sim, 24 runs each way.)
        bool waitedForLift = false;
        if (distanceTo(goalAt) < CLAW_REACH + SCORE_LIFT_UP_BY_IN && liftDegreesLeft(liftHeight, liftNearly) > 0) {
            cancelMotion();
            driveChassis(0, 0);
            stopChassis(pros::MotorBrake::brake);
            say("Score on %s: %.1f in out and the lift still %.0f deg short: waiting for it\n", goal.name, distanceTo(goalAt) - CLAW_REACH,
                liftDegreesLeft(liftHeight, liftNearly));
            waitForLift(liftHeight, liftNearly, 1500);
            logStep("waited for the lift");
            waitedForLift = true;
        }
        // The last inches: by speed. RW's follower brakes too gently to meet the goal slowly (it arrived at 25
        // to 35 in/s whatever the path's last point asked for), and that hard a stop pitches the robot forward
        // (3D sim: 5 deg, the back wheels 0.7 in off the tiles), which swings the claw's backstop over the
        // goal's rim; the lift then sets it down inside the rim and the robot is hooked on the goal. Met at
        // SCORE_EASE_IN_S, the pieces are let go 0.2 to 0.3 in off the goal's centre on average, 0.6 at worst
        // (3D sim, 48 runs; it was up to 1.8 in). 18 in/s is too fast again; 10 costs 0.1 s more a goal.
        if (waitedForLift || distanceTo(goalAt) < CLAW_REACH + SCORE_EASE_FROM) {
            cancelMotion();
            double meet = SCORE_EASE_IN_S;
            double was[3] = {wheelsInches(), wheelsInches(), wheelsInches()};  // 30 ms of wheel travel, for the speed
            double speed = 0;
            for (int waited = 0; waited < SCORE_EASE_MAX_MS; waited += 10) {
                double toGoalDeg = std::atan2(goalAt.x - x_pos, goalAt.y - y_pos) * 180 / M_PI;
                double off = std::remainder(toGoalDeg - getInertialHeading(), 360.0);
                double steer = std::clamp(off * SCORE_EASE_STEER_VOLTS_PER_DEG, -SCORE_EASE_STEER_VOLTS, SCORE_EASE_STEER_VOLTS);
                if (distanceTo(goalAt) < CLAW_REACH + 1) steer = 0;  // against the goal its aligner does the steering
                double volts = speed > meet + SCORE_EASE_OVER ? -SCORE_EASE_BRAKE_VOLTS
                    : std::clamp(meet * SCORE_EASE_VOLTS_PER_IN_S + (meet - speed) * SCORE_EASE_MORE_VOLTS_PER_IN_S,
                                 0.0, SCORE_EASE_MAX_VOLTS);
                driveChassis(volts + steer, volts - steer);
                pros::delay(10);
                double now = wheelsInches();
                speed = (now - was[0]) / 0.03;
                was[0] = was[1]; was[1] = was[2]; was[2] = now;
                if (waited >= 30 && !emptyChecked && distanceTo(goalAt) < CLAW_REACH + SCORE_EMPTY_CHECK_AT) {
                    emptyChecked = true;
                    if (!clawHasPiece()) {
                        say("Score on %s: the claw has gripped nothing; rollers stopped\n", goal.name);
                        clawRest();
                    }
                }
                stopped = waited >= 60 && std::fabs(speed) < 2 ? stopped + 10 : 0;
                if (stopped >= (holdOnlyUntilStill ? SCORE_EASE_STOPPED_QUICK_MS : SCORE_EASE_STOPPED_MS)) break;
            }
            double shortBy = distanceTo(goalAt) - CLAW_REACH;
            if (shortBy > SCORE_SHOVE_IF_SHORT) {
                say("Score on %s: stopped %.1f in short; shoving in\n", goal.name, shortBy);
                for (int waited = 0; waited < SCORE_SHOVE_MS && distanceTo(goalAt) - CLAW_REACH > 0.2; waited += 10) {
                    double toGoalDeg = std::atan2(goalAt.x - x_pos, goalAt.y - y_pos) * 180 / M_PI;
                    double off = std::remainder(toGoalDeg - getInertialHeading(), 360.0);
                    double steer = std::clamp(off * SCORE_EASE_STEER_VOLTS_PER_DEG, -SCORE_EASE_STEER_VOLTS, SCORE_EASE_STEER_VOLTS);
                    driveChassis(SCORE_SHOVE_VOLTS + steer, SCORE_SHOVE_VOLTS - steer);
                    pros::delay(10);
                }
            }
            driveChassis(0, 0);
            say("Score on %s: eased in, stopped %.1f in before the claw was over it\n", goal.name, distanceTo(goalAt) - CLAW_REACH);
            break;
        }
    }
    if (liftDegreesLeft(liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE) > 0) {
        waitForLift(liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE, 1500);
        logStep("lift");
    }
    logStep("in");
    // The path follower can end a bent path an inch or two to one side: face the goal before pressing onto it
    double toGoal = std::atan2(goalAt.x - x_pos, goalAt.y - y_pos) * 180 / M_PI;
    if (degreesApart(getInertialHeading(), toGoal) > SCORE_AIM_WITHIN_DEG && distanceTo(goalAt) > CLAW_REACH - 2) {
        turnToAngle(toGoal, slowedLimit(SCORE_AIM_MS), true, cappedVolts(12));
        logStep("faced the goal");
    }

    // The press goes on only until the claw is over the goal's centre. On a low stack the claw's backstop meets
    // what is on the goal and stops the robot there (the wheels spin on, and the position runs ahead to the
    // centre). A stack taller than the claw is carried stops nothing: pressing on for the whole set-down took
    // the piece 0.8 in past the centre (3D sim).
    driveChassis(SCORE_PRESS_VOLTS, SCORE_PRESS_VOLTS);
    // The sixth piece of a stack, 35 in up: set down further and held a moment before the claw opens. Let go as
    // the others are, the cup dropped its last 2.6 in onto the stack and the pin standing in its top tipped over,
    // 1 run in 6 (3D sim).
    bool veryTall = liftHeight > SCORE_VERY_TALL_LIFT_DEG;
    liftTo(liftHeight - setDown - (veryTall ? SCORE_VERY_TALL_DOWN_MORE_DEG : 0));
    int setDownMs = (holdOnlyUntilStill ? SCORE_SET_DOWN_QUICK_MS : SCORE_SET_DOWN_MS) + (veryTall ? SCORE_VERY_TALL_HOLD_MS : 0);
    for (int waited = 0; waited < setDownMs; waited += 10) {
        if (distanceTo(goalAt) <= CLAW_REACH + SCORE_REACHED_WITHIN) driveChassis(0, 0);
        // The buzzer: with less time left than the rest of the set-down and the claw's opening take, it opens
        // now. The piece is over the goal already; held through the buzzer it scores nothing.
        if (racingTheBuzzer && secondsLeftInAuton() * 1000 < setDownMs - waited + SCORE_BUZZER_OPEN_MS) {
            say("Score on %s: %.2f s left: let go without the rest of the set-down\n", goal.name, secondsLeftInAuton());
            break;
        }
        pros::delay(10);
    }
    driveChassis(0, 0);
    clawRelease();
    Pt claw = pointAhead({x_pos, y_pos}, getInertialHeading(), CLAW_REACH);  // where RW has the claw
    Pt goalOnField = onField(goal);
    double clawMissOnArrival = std::hypot(claw.x - goalOnField.x, claw.y - goalOnField.y);
    pros::delay((holdOnlyUntilStill ? CLAW_LET_GO_QUICK_MS : CLAW_LET_GO_MS) - SEATED_CHECK_MS);
    double nearEnd = wheelsInches();
    double headingNearEnd = getInertialHeading();
    pros::delay(SEATED_CHECK_MS);
    double pressMoved = std::fabs(wheelsInches() - nearEnd);
    double pressTurned = degreesApart(getInertialHeading(), headingNearEnd);
    // Still settling into the goal's notch: wait until it stops, or SEAT_SETTLE_MAX_MS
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
        say("Goal seat: still moving %.1f in in the last %d ms of the wait, so not against the goal: no reset\n", pressMoved, SEATED_CHECK_MS);
    } else if (pressTurned > SEATED_STEADY_DEG) {
        say("Goal seat: still turning %.1f deg in the last %d ms of the wait, so not in the goal's notch: no reset\n", pressTurned, SEATED_CHECK_MS);
    } else {
        say("Goal seat: (%.2f, %.2f) -> (%.2f, %.2f)\n", x_pos, y_pos, centre.x, centre.y);
        setPose(centre.x, centre.y, heading);
        mclPositionSet(SEAT_GOOD_TO_IN, SEAT_GOOD_TO_IN);
    }
    mclPlaced(goalOnField.x, goalOnField.y);
    logStep("release");
    say("Scored on %s\n", goal.name);
}

// Backs away from the goal it just scored on: `inchesStraight` straight back at BACK_AWAY_SPEED (the claw's arms
// are around the goal), bringing the lift down to LIFT_GRAB once it has backed LIFT_DOWN_AFTER_BACKING; then, with
// `thenThrough`, a reverse path through those points that swings the nose toward what comes next. It stops at
// the end.
void backAway(double inchesStraight, std::vector<Waypoint> thenThrough, double pathSpeed) {
    double heading = getInertialHeading();
    // quickHolds(), and a stop at the end of the straight: slower when the lift starts high. The straight ends in
    // locked wheels at about 20 in/s, the lift still 23 in up after a sixth piece, and the robot rocked 5 to 6 deg
    // on its back wheels just as the turn that follows began: 1 run in 48 it went over (3D sim). At 20 in/s it
    // rocks 3 deg, for 0.08 s a time.
    double liftAt = liftPosition();
    bool liftHigh = holdOnlyUntilStill && thenThrough.empty() && std::isfinite(liftAt) && liftAt - LIFT_GRAB > BACK_AWAY_HIGH_LIFT_IN * LIFT_DEG_PER_IN;
    double backSpeed = liftHigh ? BACK_AWAY_HIGH_LIFT_SPEED : BACK_AWAY_SPEED;
    Pt clawClear = onField(pointAhead({x_pos, y_pos}, heading, -std::min(LIFT_DOWN_AFTER_BACKING, inchesStraight)));  // lift comes down here (route coordinates)
    Pt straightEnd = onField(pointAhead({x_pos, y_pos}, heading, -inchesStraight));  // end of the straight (route coordinates)

    followPathThrough({{clawClear.x, clawClear.y}}, BACKWARDS, KEEP_ROLLING, backSpeed);
    liftTo(LIFT_GRAB);
    followPathThrough({{straightEnd.x, straightEnd.y}}, BACKWARDS, thenThrough.empty() ? STOP_AT_END : KEEP_ROLLING, backSpeed);
    // A straight reverse that turned the robot: one side was held (in the 3D sim, an aligner up on the goal's
    // base, that side's wheels off the tiles and spinning). The wheels then counted inches the robot never
    // went, so it is nearer the goal than RW thinks (3.4 in nearer, in one run, and the turn that followed swept
    // the claw into the goal). It reverses that much further, straight, before anything else.
    double pivoted = degreesApart(getInertialHeading(), heading);
    if (pivoted > BACK_AWAY_PIVOTED_DEG) {
        say("Back away: turned %.0f deg reversing off the goal (a side was held): %.0f in more\n", pivoted, BACK_AWAY_PIVOTED_MORE_IN);
        Pt further = onField(pointAhead({x_pos, y_pos}, getInertialHeading(), -BACK_AWAY_PIVOTED_MORE_IN));
        followPathThrough({{further.x, further.y}}, BACKWARDS, thenThrough.empty() ? STOP_AT_END : KEEP_ROLLING, BACK_AWAY_SPEED);
    }
    if (!thenThrough.empty()) followPathThrough(thenThrough, BACKWARDS, STOP_AT_END, pathSpeed > 0 ? pathSpeed : BACK_AWAY_PATH_SPEED);
    logStep("back away");
}

// Straight back a few inches by the wheels, and stopped: for a small correction, where driveTo() takes half a
// second to settle on any distance. It rolls on about BACK_UP_ROLLS_ON after the power is cut.
void backUpStraight(double inches) {
    auto wheels = [] { return (getLeftRotationDegree() + getRightRotationDegree()) / 2 / 360.0 * wheel_distance_in; };
    double from = wheels();
    driveChassis(-cappedVolts(BACK_UP_VOLTS), -cappedVolts(BACK_UP_VOLTS));
    for (int waited = 0; waited < BACK_UP_MAX_MS && from - wheels() < inches - BACK_UP_ROLLS_ON; waited += 10) pros::delay(10);
    stopAndHold();
}

// The first inches straight back off a goal, still rolling at the end, with the lift starting down once the claw
// is clear of what it placed: for a move that carries straight on backwards (backOntoToggleAndFlip()'s arc).
void backOffRolling(double inches) {
    double heading = getInertialHeading();
    Pt clawClear = onField(pointAhead({x_pos, y_pos}, heading, -std::min(LIFT_DOWN_AFTER_BACKING, inches)));
    Pt end = onField(pointAhead({x_pos, y_pos}, heading, -inches));
    followPathThrough({{clawClear.x, clawClear.y}}, BACKWARDS, KEEP_ROLLING, BACK_AWAY_SPEED);
    liftTo(LIFT_GRAB);
    if (inches > LIFT_DOWN_AFTER_BACKING + 0.75) followPathThrough({{end.x, end.y}}, BACKWARDS, KEEP_ROLLING, BACK_AWAY_SPEED);
}

// Takes the match load standing at a loader's mouth (skills): a Cup+Pin or a bare pin on the tiles, against the
// loader's front. The robot should already be on the line square to the wall through `piece`, a foot or so out
// and facing it (the routes stop and turn first). It drives in slowly with the lift down and the rollers pulling,
// pushes on lightly for WALL_PUSH_MS and waits for the rollers to stall on the piece, backs straight out LOADER_BACK_OUT_IN, and starts
// the lift up to `nextLift` once it is LOADER_LIFT_AFTER_IN back. False: the rollers never stalled (nothing there).
bool grabFromLoader(Pt piece, double facingWall, double nextLift, std::vector<Waypoint> approach) {
    liftTo(LIFT_GRAB);
    clawGrab();
    if (approach.empty()) waitForLift(LIFT_GRAB, LIFT_CLOSE_ENOUGH_TO_GRAB, 1500);
    Pt grabAt = pointAhead(piece, facingWall, -(CLAW_REACH + LOADER_STOP_SHORT));  // the robot's centre with the piece just short of its seat
    clawPullIn(WALL_PULL_MS);
    if (approach.empty()) {
        followPathThrough({{grabAt.x, grabAt.y, LOADER_RUN_SPEED / TOP_SPEED}}, FORWARDS, STOP_AT_END, LOADER_RUN_SPEED);
    } else {  // one drive, slowing into the piece
        approach.push_back({grabAt.x, grabAt.y, LOADER_RUN_SPEED / TOP_SPEED});
        followPathThrough(approach, FORWARDS, STOP_AT_END);
    }
    logStep("to the loader");
    clawPullIn(WALL_PULL_MS);
    bool gripped = false;
    driveChassis(cappedVolts(WALL_PUSH_VOLTS), cappedVolts(WALL_PUSH_VOLTS));
    for (int waited = 0, squeezed = 0; waited < LOADER_GRIP_WAIT_MS && !gripped; waited += 10) {
        squeezed = clawSqueezing() ? squeezed + 10 : 0;
        gripped = squeezed >= LOADER_GRIP_STEADY_MS;
        if (waited >= WALL_PUSH_MS) driveChassis(0, 0);
        pros::delay(10);
    }
    driveChassis(0, 0);
    // No mclTaken() here: a match load was never on the filter's map, and the place it stands is the loader's own
    // (the map's loader, which no reading is measured from): told a piece was taken there, the filter dropped the
    // loader, read the next match load as the wall 3.8 in nearer, and moved the position by that (3D sim).
    // Straight back, by RW's driveTo() (it ramps down into its stop: cut off from full reverse and braked, the
    // robot skidded 4 in on locked wheels that the odometry never saw). The lift starts up once it is
    // LOADER_LIFT_AFTER_IN back.
    auto inches = [] { return (getLeftRotationDegree() + getRightRotationDegree()) / 2 / 360.0 * wheel_distance_in; };
    double from = inches();
    runAsync([] { driveTo(-LOADER_BACK_OUT_IN, timeLimitMs(LOADER_BACK_OUT_IN), true, cappedVolts(LOADER_BACK_OUT_VOLTS)); });
    pros::delay(30);
    for (bool lifting = false; isMotionRunning(); pros::delay(10)) {
        if (!lifting && from - inches() >= LOADER_LIFT_AFTER_IN) { liftTo(nextLift); lifting = true; }
    }
    liftTo(nextLift);
    stopAndHold();  // driveTo() ends still rolling back at about 18 in/s: turned on the spot from that, the robot slid 5 in (3D sim)
    logStep("match load");
    say("Match load at %s: %s\n", piece.name, gripped ? "gripped" : "no grip felt");
    return gripped;
}

// Takes the Cup+Pin stack at `stack` off its wall, after the `through` points, with the lift down and the rollers
// pulling in, then lifts it to `nextLift` and backs out. A straight drive square at the wall won't do: a bare cup
// stands either side of the stack, and the goal is 21.54 in in front of it while the robot is 16.06 in long with
// the rollers, so coming in square its tail would be on the goal (V4 CAD, official field CAD). So:
//  1. It drives a path that ends in a straight WALL_STRAIGHT_IN long, WALL_GRAB_DEG off square to the wall on the
//     side it comes from, slowing to WALL_ARRIVE_FRACTION. The claw's centre line passes WALL_AIM_TO_SIDE beside
//     the stack. The path is followed from wherever the robot is, so it should start near that line and facing
//     roughly down it: the routes stop and turn first (after the preload, and backOntoWallStackRun()).
//  2. It pushes on lightly for WALL_PUSH_MS, rollers at full power, and waits until they have been stalled on the stack for
//     WALL_GRIP_STEADY_MS (clawSqueezing()), WALL_GRIP_WAIT_MS at most. Only if they gripped is the distance
//     sensors' map told the stack and the cups beside it are gone.
//  3. The lift starts up and it backs out with swingOutFromWall(): a short pivot away from the wall, a short
//     straight reverse, then a second pivot, until it is `backOutDeg` off square. It never turns on the spot in
//     the gap between the wall and the goal (1.44 in to spare in all), and its front corner stays off the goal's
//     base. At BACK_OUT_ALONG_WALL (90) it ends parallel to the wall, for a toggle next.
// Nothing here feels the wall: the run is as good as the robot's idea of where it is, about an inch.
// 3D simulator, Red Left 4 over 24 runs: both stacks taken and placed in all 24.

// The straight run at a wall stack, in the route's coordinates: the heading it is driven at, WALL_GRAB_DEG off
// square to the wall on the side the robot comes from, and the point the claw's centre line runs through.
struct WallRun {
    double facingWall;  // heading square to the wall
    int side;           // +1: the wall is on the robot's right as it runs in
    double heading;     // of the run
    Pt aim;             // on the claw's centre line, beside the stack
};
static WallRun wallRunAt(Pt stack, Pt comingFrom) {
    WallRun run;
    bool onLeftWall = std::fabs(stack.x) > std::fabs(stack.y);  // as the route is written; otherwise the bottom wall
    run.facingWall = onLeftWall ? 270 : 180;
    bool wallOnRight = onLeftWall ? comingFrom.y > stack.y : comingFrom.x < stack.x;
    run.side = wallOnRight ? +1 : -1;
    run.heading = run.facingWall - run.side * WALL_GRAB_DEG;
    run.aim = pointAhead(stack, run.heading - run.side * 90, WALL_AIM_TO_SIDE);
    return run;
}

// From a goal the robot has just scored on: reverses straight until its centre is on the line of the run at
// `stack` (grabWallStack()'s straight, carried back), stops, and turns to face down that run. How far back comes
// from where the robot is and which way it faces, so a seat a few degrees round the goal still ends on the line
// (a fixed 8 in ended 1 in to the goal's side of it, and the frame's corner caught the goal: 3D sim, 2 runs in 6).
void backOntoWallStackRun(Pt stack) {
    WallRun run = wallRunAt(stack, robotOnRoute());
    Pt aim = onField(run.aim);
    double runHeading = onField(run.heading);
    double h = getInertialHeading() * M_PI / 180, g = runHeading * M_PI / 180;
    double ux = std::sin(h), uy = std::cos(h), vx = std::sin(g), vy = std::cos(g);
    double wx = x_pos - aim.x, wy = y_pos - aim.y;
    double cross = vx * uy - ux * vy;  // 0 with the robot facing along the run: no straight back reaches it
    double back = std::fabs(cross) > 0.2 ? (vx * wy - vy * wx) / cross : WALL_LINE_UP_BACK_MIN;
    back = std::clamp(back, WALL_LINE_UP_BACK_MIN, WALL_LINE_UP_BACK_MAX);
    say("Wall stack line-up: %.1f in back, then to heading %.0f\n", back, runHeading);
    backAway(back);
    stopAndHold();
    // As turnToFace(): RW's turn in the background, cut off early. Left to finish it holds still for about
    // 0.3 s at the end, and the run at the stack steers anyway.
    turnHeading = runHeading;
    double toTurn = degreesApart(getInertialHeading(), turnHeading);
    runAsync([] { turnToAngle(turnHeading, slowedLimit(WALL_LINE_UP_TURN_MS), true, cappedVolts(12)); });
    waitUntilTurned(toTurn - TURN_STOP_EARLY_DEG);
    cancelMotion();
    logStep("lined up");
}

// The back-out from a wall stack, out the side, to `routeHeading` (cut off `stopEarlyDeg` before it). Three parts,
// all by the wheels' volts, the gyro and the wheels' turns:
//  1. A pivot: the side away from the wall reverses, the side by the wall drives forward at a fraction of that,
//     for the first WALL_PIVOT_DEG. The robot turns about a point just to the wall's side of its centre, so its
//     front corner on the goal's side stays where it is instead of swinging out at the goal.
//  2. Straight back along the wall for WALL_BACK_STRAIGHT_IN, holding the heading the pivot was after: the front
//     corner passes the goal's side before the robot turns any further.
//  3. A second pivot the rest of the way: the side away from the wall reverses at full volts, the side by the wall
//     drives forward at WALL_BACK_OUT_INNER of that, cut off WALL_BACK_OUT_ROLLS_ON_DEG early (it rolls on). A
//     wide reverse curve here instead ran the robot 18 in up the wall.
// One arc all the way (RW's curveCircle(), radius 4 to 7 in, 9 or 12 V) carried the robot 5 in toward the goal
// while it turned, and the front corner on the goal's side went over the goal's base in every run of 24: mostly
// it slid across, 1 run in 12 the front brace stayed up on the base, the front wheels came off the tiles and
// the robot turned about the goal (3D sim). Afterwards RW's next move holds `routeHeading`.
static void swingOutFromWall(double routeHeading, double stopEarlyDeg) {
    double heading = onField(routeHeading);
    double start = getInertialHeading();
    double toTurn = std::remainder(heading - start, 360.0);  // degrees, + : clockwise
    double turnBy = std::fabs(toTurn) - stopEarlyDeg;
    bool clockwise = toTurn > 0;
    auto turned = [&] { return (getInertialHeading() - start) * (clockwise ? 1 : -1); };
    auto inches = [] { return (getLeftRotationDegree() + getRightRotationDegree()) / 2 / 360.0 * wheel_distance_in; };
    auto drive = [&](double awayFromWall, double byWall) {  // volts; the side away from the wall is on the outside of the turn
        if (clockwise) driveChassis(cappedVolts(byWall), cappedVolts(awayFromWall));
        else driveChassis(cappedVolts(awayFromWall), cappedVolts(byWall));
    };
    double pivotDeg = std::min(WALL_PIVOT_DEG, turnBy);
    double pivotV = WALL_PIVOT_VOLTS, backV = WALL_BACK_OUT_VOLTS;
    int waited = 0;
    for (; waited < WALL_PIVOT_MAX_MS && turned() < pivotDeg - WALL_PIVOT_STOP_EARLY_DEG; waited += 10) {
        drive(-pivotV, pivotV * WALL_PIVOT_INNER);
        pros::delay(10);
    }
    double from = inches(), straight = WALL_BACK_STRAIGHT_IN;
    for (; waited < WALL_SWING_MAX_MS && std::fabs(inches() - from) < straight; waited += 10) {
        double steer = std::clamp((pivotDeg - turned()) * WALL_BACK_STEER_VOLTS_PER_DEG, -WALL_BACK_STEER_VOLTS, WALL_BACK_STEER_VOLTS);  // + : turn on
        drive(-backV, -backV + 2 * steer);
        pros::delay(10);
    }
    for (; waited < WALL_SWING_MAX_MS && turned() < turnBy - WALL_BACK_OUT_ROLLS_ON_DEG; waited += 10) {
        drive(-backV, -backV * WALL_BACK_OUT_INNER);
        pros::delay(10);
    }
    driveChassis(0, 0);
    double now = getInertialHeading();
    correct_angle = now + std::remainder(heading - now, 360.0);
}

bool grabWallStack(Pt stack, double nextLift, std::vector<Waypoint> through, double backOutDeg) {
    Pt comingFrom = through.empty() ? robotOnRoute() : Pt{through.back().x, through.back().y};  // where the robot comes from
    WallRun run = wallRunAt(stack, comingFrom);
    double facingWall = run.facingWall;
    int side = run.side;
    double grabHeading = run.heading;

    double offSquare = WALL_GRAB_DEG * M_PI / 180;  // radians
    double centreFromWall = ROBOT_FRONT * std::cos(offSquare) + BRACE_TIP_FROM_CENTRE_LINE * std::sin(offSquare);  // a front brace's tip on the wall
    double stackAheadOnWall = (centreFromWall - STACK_FROM_WALL) / std::cos(offSquare);  // the stack ahead of the robot's centre then
    double stackAhead = stackAheadOnWall + WALL_STOP_OFF_WALL;                           // ...and where the drive in ends

    Pt aim = run.aim;                                                         // what the claw's centre line runs through
    Pt grabAt = pointAhead(aim, grabHeading, -stackAhead);                    // the robot's centre with the stack in the rollers
    Pt straightFrom = pointAhead(grabAt, grabHeading, -WALL_STRAIGHT_IN);     // start of the straight run at the stack

    liftTo(LIFT_GRAB);
    clawGrab();

    say("Wall stack: from (%.2f, %.2f), straight in from (%.2f, %.2f) to (%.2f, %.2f)\n", robotOnRoute().x, robotOnRoute().y, straightFrom.x, straightFrom.y, grabAt.x, grabAt.y);
    through.push_back({straightFrom.x, straightFrom.y, WALL_STRAIGHT_FRACTION});
    through.push_back({grabAt.x, grabAt.y, WALL_ARRIVE_FRACTION});
    clawPullIn(WALL_PULL_MS + WALL_RUN_MAX_MS);  // the side cups stall the rollers; keep pulling instead of dropping to a light hold
    if (racingTheBuzzer) {
        // raceTheBuzzer(): the drive in ends once the stack and the wall have stopped the robot. RW's follower only
        // ends at the path's end, and a robot an inch to one side of its line never gets there: it sat against
        // the stack for 0.2 to 0.35 s more (3D sim, Solo AWP's second wall stack, 21 runs in 48).
        pathInBackground = through;
        pathInBackgroundSpeed = WALL_RUN_SPEED;
        Pt grabAtOnField = onField(grabAt);
        auto wheelsInches = [] { return (getLeftRotationDegree() + getRightRotationDegree()) / 2 / 360.0 * wheel_distance_in; };
        runAsync([] { followPathThrough(pathInBackground, FORWARDS, STOP_AT_END, pathInBackgroundSpeed); });
        pros::delay(30);
        for (int stopped = 0; isMotionRunning();) {
            double before = wheelsInches();
            pros::delay(10);
            bool atStack = distanceTo(grabAtOnField) < WALL_STOPPED_NEAR;
            stopped = atStack && std::fabs(wheelsInches() - before) < WALL_STOPPED_IN ? stopped + 10 : 0;
            if (stopped >= WALL_STOPPED_MS) {
                cancelMotion();
                say("Wall stack: stopped against it %.1f in before the path's end\n", distanceTo(grabAtOnField));
                break;
            }
        }
    } else {
        followPathThrough(through, FORWARDS, STOP_AT_END, WALL_RUN_SPEED);
    }
    driveChassis(0, 0);
    logStep("to the wall stack");
    clawPullIn(WALL_PULL_MS);  // from here on: this long more

    // The lift waits for the rollers to have the stack right in (their motor stalls on it): lifted while it is
    // still coming, the stack ends up hanging low in the claw (1.9 in low in the 3D simulator, and the cup then
    // hit the pin already on the goal). Not there yet: a light push on toward it meanwhile.
    bool gripped = false;
    driveChassis(cappedVolts(WALL_PUSH_VOLTS), cappedVolts(WALL_PUSH_VOLTS));
    for (int waited = 0, squeezed = 0; waited < WALL_GRIP_WAIT_MS && !gripped; waited += 10) {
        squeezed = clawSqueezing() ? squeezed + 10 : 0;
        gripped = squeezed >= WALL_GRIP_STEADY_MS;
        if (waited >= WALL_PUSH_MS) driveChassis(0, 0);
        pros::delay(10);
    }
    driveChassis(0, 0);
    logStep("pushed onto the stack");
    if (!gripped) {
        // Nothing to carry out the side: back the way it came, which is clear, to where it lined up (far enough
        // from the goal to turn), and stop. Swung out as it is with a stack, a robot that had pivoted on a side
        // cup during the push ended 3.4 in nearer the wall than usual, and its side flaps rolled the toggle 12 in
        // along that wall back to yellow (3D sim, Red Left 5, 1 run in 12).
        followPathThrough({{straightFrom.x, straightFrom.y}, {comingFrom.x, comingFrom.y}}, BACKWARDS, STOP_AT_END, WALL_RUN_SPEED);
        logStep("wall stack");
        say("Grab %s: no grip felt; backed out the way it came\n", stack.name);
        return false;
    }
    mclTaken(onField(stack).x, onField(stack).y, WALL_NEIGHBOURS_WITHIN);  // the cups beside it tip over as it comes out
    liftTo(nextLift);

    double backOutHeading = facingWall - side * backOutDeg;  // on the run-in's side
    swingOutFromWall(backOutHeading, backOutDeg > BACK_OUT_ALONG_WALL ? 0 : WALL_BACK_OUT_STOP_EARLY_DEG);
    logStep("wall stack");
    say("Grab %s: gripped\n", stack.name);
    return true;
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
void backOntoToggleAndFlip(Pt robotCentreAtToggle, double heading, int leave) {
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

    // LEAVE_EARLY: the flaps start round while the robot is still backing the last of the way: they take about 0.15 s to reach the toggle
    toggleIntoWall = onField(pointAhead(robotCentreAtToggle, heading, -0.5));  // half an inch past, so it gets there
    Pt atToggle = onField(robotCentreAtToggle);
    double flapsFrom = leave == 1 ? TOGGLE_FLAPS_FROM_IN : 0;
    runAsync([] { moveToPoint(toggleIntoWall.x, toggleIntoWall.y, -1, slowedLimit(TOGGLE_REVERSE_MS), true, cappedVolts(TOGGLE_REVERSE_VOLTS)); });
    pros::delay(30);
    for (bool begun = false; isMotionRunning(); pros::delay(10)) {
        if (!begun && distanceTo(atToggle) < flapsFrom) {
            flipToggleBegin();
            begun = true;
        }
    }
    driveChassis(-TOGGLE_PRESS_VOLTS, -TOGGLE_PRESS_VOLTS);
    pros::delay(leave == LEAVE_WHEN_OVER ? TOGGLE_PRESS_LONG_MS : TOGGLE_PRESS_MS);
    flipToggleToOurColour(leave != 0, leave == LEAVE_WHEN_OVER ? TOGGLE_SETTLE_MS : 0);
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
