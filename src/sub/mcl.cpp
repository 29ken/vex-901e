#include "mcl.hpp"
#include "claw.hpp"
#include "runlog.hpp"
#include "main.h"
#include "rw-config.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#ifdef RW_SIM_PROS
#include "sim-hooks.h"
#endif

extern double field_half_size;  // RW's: the walls are this far from the centre

DistanceSensor distanceSensor(int i) {
    switch (i) {
        case 0: return {"right", &right_sensor, right_sensor_offsetX, right_sensor_offsetY, 90, SCALE_RIGHT};
        case 1: return {"back", &back_sensor, back_sensor_offsetX, back_sensor_offsetY, 180, SCALE_BACK};
        default: return {"left", &left_sensor, left_sensor_offsetX, left_sensor_offsetY, 270, SCALE_LEFT};
    }
}

double sensorInches(pros::Distance& sensor) {
    std::int32_t mm = sensor.get();  // PROS_ERR when unplugged
    return (mm == PROS_ERR || mm <= 0 || mm >= 9999) ? -1 : mm / 25.4;
}

namespace {

// Every number here is a starting guess until a practice run says otherwise.
// Which filter keeps the position: 0 the particle filter (MCL: measures from the walls only), 1 the EKF further
// down (measures from the walls and from every cup, pin and goal at a known place).
constexpr int LOCALISER = 1;
constexpr int PARTICLES = 150;
constexpr double START_SPREAD_IN = 0.75;      // how far off the position may be when it has just been set
constexpr double JUMP_IN = 3;                 // a bigger change than this in one step is setPose(), not driving
constexpr double MOTION_NOISE_IN = 0.02;      // what the odometry may have got wrong, per 30 ms step...
constexpr double MOTION_NOISE_PER_IN = 0.08;  // ...plus this much of the distance driven in it
constexpr int LAG_TICKS = 4;                  // a reading is about 40 ms old (10 ms ticks)
constexpr double MIN_RANGE_IN = 1.5, MAX_RANGE_IN = 60;
constexpr double MAX_TURN_DPS = 400;          // spinning faster, a reading's timing matters more than it tells
// Readings at any angle to a wall. A wall reading always tells one coordinate (x for the left and right walls),
// whatever the angle; the angle only makes it lean harder on the heading. So:
//  - The beam is a cone BEAM_HALF_DEG either side of where the sensor points, and a time-of-flight sensor reports
//    the nearest thing in it: at an angle to a wall that is the edge of the cone nearest square, not the middle.
//    Near a corner it can be the other wall. Each reading is matched against the nearest wall over a fan of rays
//    across the cone (FAN_RAYS_EACH_SIDE either side of the middle). The 3D simulator's sensors do the same.
//  - A reading is trusted less the more it leans on the heading: its noise grows with reading x tan(angle) x how far
//    out the heading may be, and with how fast the robot turns (a reading's time is only known to TIMING_S).
//  - Each guess carries its own small heading correction (the IMU misses a little of every turn), and the readings
//    sort out which is right, so angled readings correct the heading they depend on.
//  - Past MAX_INCIDENCE_DEG (the middle of the beam against square to the wall) the beam glances off: not used.
//  - At an angle a beam passes much more of the field before the wall, so the list of things in its way below must
//    hold every piece standing at the start (with each wall stack's neighbour cups), and a reading shorter than
//    the wall (something in the beam) may move the position only a little (RELOCATE_MIN_IN).
// (Before 2026-12-23 a reading was used only within 12 degrees of square, a quarter of the time or less.)
constexpr double BEAM_HALF_DEG = 14;          // ESTIMATE: TODO practice, the angle test (TODO.md, section 4)
constexpr double CONE_TAN = 0.25;             // tan(BEAM_HALF_DEG), for what may be in the beam
constexpr int FAN_RAYS_EACH_SIDE = 4;
constexpr double MAX_INCIDENCE_DEG = 60;      // ESTIMATE: TODO practice, the angle test
constexpr double TIMING_S = 0.01;
constexpr double HEADING_START_DEG = 0.3;     // how far out the heading may be when the auton starts
constexpr double HEADING_PER_TURN = 0.005;    // ...and by this much of every degree turned since (IMU, 3D sim: 0.4%)
constexpr double HEADING_WALK_DEG = 0.005;    // ...and this much each step, standing still (drift)
constexpr double EDGE_IN = 1;                 // a beam this close to a thing's edge might or might not catch it
constexpr double THING_MATCH_IN = 3;          // a reading within this of a thing that may be in the beam is that thing
constexpr double THING_BY_WALL_IN = 4.5;      // a thing this close to the wall is told from the wall another way:
constexpr double REACHED_WALL_IN = 0.75;      // a reading no more than this short of the wall reached the wall
constexpr double BACK_TOGGLE_RANGE_IN = 11.5; // further out, the back sensor's beam catches a toggle
constexpr double TOGGLE_HALF_IN = 12.9;       // a toggle is 25.8 in long, centred on its wall
constexpr double NOISE_IN = 0.6, NOISE_PER_IN = 0.02;  // how well a reading has to fit: sensor noise and our own
constexpr double MISFIT = 0.05;               // what a reading that fits nothing still counts for
constexpr double GAIN = 0.25;                 // how much of the way the position moves toward the guesses each step
constexpr double MAX_STEP_IN = 0.3;           // and never more than this
// A wall reading that says the position is out by more than LOST_IN is beyond
// what easing can fix (wheels spinning against a wall run the odometry on by
// inches). If the sensor says the same thing RELOCATE_AFTER readings running,
// and it is within how far out the position may be by now (below), the position
// is moved there in one go. Further out than that, something else is in the
// beam: ignored.
constexpr double LOST_IN = 2;
constexpr int RELOCATE_AFTER = 3;
// How far out the position may be, along x and along y: it starts at
// START_SPREAD_IN when the position is set, and grows by DRIFT_PER_IN of each
// inch driven and by every inch the wheels slip (below). A wall reading along an
// axis brings it back down. A relocation may move the position up to
// RELOCATE_SIGMAS times it, but never less than RELOCATE_MIN_IN or more than
// RELOCATE_MAX_IN. (Before 2026-12-23 that was a fixed 6 in, so once the
// position was out by more than 6 in no wall could bring it back.)
constexpr double DRIFT_PER_IN = 0.05;     // particle filter only. TODO: practice. The 3D simulator's runs drift 2-3 in in 40-60 in
constexpr double RELOCATE_SIGMAS = 3;
constexpr double RELOCATE_MIN_IN = 6, RELOCATE_MAX_IN = 30;
constexpr double FIXED_SPREAD_IN = 1.0;   // particle filter only: how far out the position may be just after a wall has set it
// Slip: RW's odometry takes the distance from the drive encoders and the turn
// from the IMU. When the encoders say the robot turned more (or less) than the
// IMU did, a side's wheels have slipped or spun: on the tiles, or lifted off them
// on a goal's base or against a wall stack. The difference, in inches at the
// wheels, counts as slip: the position may be out by that much more, and the
// guesses spread by it. Under SLIP_IGNORE_DEG a step is the IMU's and the
// encoders' own small differences.
constexpr double SLIP_IGNORE_DEG = 1.0;   // per 30 ms step. TODO: practice (log it while driving normally)
constexpr double ROBOT_HALF_WIDTH_IN = 6.0;  // the robot's centre is at least this far from any wall (V4 CAD: 12.28 in wide)

// Everything on the field that a beam can land on before a wall, in field coordinates (both alliances' sides).
// Each is a landmark too: it stands at a known place, so a reading off it tells the robot how far it is from that
// place (the EKF below; the particle filter only steps round them). `r` is its size, for whether a beam can catch
// it. `side` and `back` are how much nearer than its centre it reads to a side sensor (4.2 in up) and to the back
// sensor (7.95 in up), measured in the 3D simulator over 12 routes (the spread was 0.4 to 0.7 in); under 0, that
// sensor's beam passes over it:
//   Cup+Pin (a wall stack or a loose one)   side 0.52 (the cup's waist)  back 0.6 (the pin standing in it)
//   a bare cup (a wall stack's neighbours)  side 0.52                    back: over it (6.7 in tall)
//   black goal with the pin it starts with  side 1.78                    back 0.6 (the pin)
//   alliance goal (3.25 in tall)            under every sensor until the robot puts a pin on it (mclPlaced()): side 1.02
//   centre goal                             side 2.57                    back 2.05
// (Measured again 2026-12-22 over 12 runs with each reading timed to the tick, against the robot's true place:
// 0.3 to 0.9 in from the first set, which had the readings up to 20 ms older than thought.)
// TODO: practice. Check these on the field: park the robot with a sensor facing each kind, 20 in away.
struct Thing {
    double x, y, r;
    double side, back;
    bool goal = false;   // a goal: never taken, so mclTaken() leaves it
    bool vague = false;  // its shape isn't known well enough to measure from: a reading off it is left out
    bool gone = false;   // taken by the robot, or the beams have gone through where it stood
    int missed = 0;      // readings running that went through where it stands
};
constexpr double TAKEN_WITHIN_IN = 1.6;  // mclTaken(): the listed thing this near the place is the piece that was taken
constexpr double KNOCKED_R = 5.0;        // ...and a neighbour it knocked may be anywhere this near where it stood, in
constexpr double CUP_SIDE = 0.52, PIN_IN_CUP_BACK = 0.6, PIN_ON_GOAL_SIDE = 1.02;
#define WALL_STACK(x, y) {x, y, 1.58, CUP_SIDE, PIN_IN_CUP_BACK}
#define BARE_CUP(x, y) {x, y, 1.58, CUP_SIDE, -1}
#define CUP_PIN(x, y) {x, y, 1.58, CUP_SIDE, PIN_IN_CUP_BACK}
#define BLACK_GOAL(x, y) {x, y, 2.81, 1.78, 0.6, true}
#define ALLIANCE_GOAL(x, y) {x, y, 2.81, -1, -1, true}
#define LOADER(x, y) {x, y, 3.2, 3.2, 3.2, false, true}
Thing things[] = {
    {0, 0, 4.4, 2.57, 2.05, true},  // the centre goal
    ALLIANCE_GOAL(-47.09, -23.55), ALLIANCE_GOAL(-23.55, -47.09), ALLIANCE_GOAL(47.09, 23.55), ALLIANCE_GOAL(23.55, 47.09),
    BLACK_GOAL(-47.09, 23.55), BLACK_GOAL(47.09, -23.55), BLACK_GOAL(-23.55, 47.09), BLACK_GOAL(23.55, -47.09),
    WALL_STACK(-68.62, -23.55), WALL_STACK(-68.62, 23.55), WALL_STACK(68.62, -23.55), WALL_STACK(68.62, 23.55),
    WALL_STACK(-23.55, -68.62), WALL_STACK(-23.55, 68.62), WALL_STACK(23.55, -68.62), WALL_STACK(23.55, 68.62),
    // each wall stack's two neighbour cups, 3.15 in either side of it along the wall: an angled beam meets them first
    BARE_CUP(-68.62, -20.39), BARE_CUP(-68.62, -26.7), BARE_CUP(-68.62, 20.39), BARE_CUP(-68.62, 26.7),
    BARE_CUP(68.62, -20.39), BARE_CUP(68.62, -26.7), BARE_CUP(68.62, 20.39), BARE_CUP(68.62, 26.7),
    BARE_CUP(-20.39, -68.62), BARE_CUP(-26.7, -68.62), BARE_CUP(20.39, -68.62), BARE_CUP(26.7, -68.62),
    BARE_CUP(-20.39, 68.62), BARE_CUP(-26.7, 68.62), BARE_CUP(20.39, 68.62), BARE_CUP(26.7, 68.62),
    // the loose Cup+Pins standing at the start (official field CAD, as the 3D simulator has them): all 12
    CUP_PIN(-47.09, -47.09), CUP_PIN(-47.09, 47.09), CUP_PIN(47.09, -47.09), CUP_PIN(47.09, 47.09),
    CUP_PIN(-23.55, -23.55), CUP_PIN(-23.55, 23.55), CUP_PIN(23.55, -23.55), CUP_PIN(23.55, 23.55),
    CUP_PIN(-23.55, 0), CUP_PIN(23.55, 0), CUP_PIN(0, -23.55), CUP_PIN(0, 23.55),
    LOADER(-68.5, -58.7), LOADER(-68.5, 58.7), LOADER(68.5, -58.7), LOADER(68.5, 58.7),
};

struct Particle {
    double x, y, weight;
    double dh = 0;  // its correction to the IMU's heading, degrees
};
Particle cloud[PARTICLES];
std::atomic<bool> enabled{false};
// How far out the position may be along x and along y (above); what mclUncertainty() returns
std::atomic<double> spreadX{START_SPREAD_IN}, spreadY{START_SPREAD_IN};
std::atomic<double> headingFix{0};       // the guesses' heading correction, weighted: degrees to add to the IMU's
double headingSpread = HEADING_START_DEG;  // how far out the heading may be, degrees
double slipTotal = 0, slipFixed = 0;  // inches of slip in this auton, and how far that moved the position back, for the line printed at its end

// Small and fast random numbers (xorshift); the same every run.
std::uint32_t randomState = 2463534242u;
double uniform() {
    randomState ^= randomState << 13;
    randomState ^= randomState >> 17;
    randomState ^= randomState << 5;
    return randomState / 4294967296.0;
}
// Bell-shaped, about `sigma` wide: three uniform numbers added up are close enough.
double gaussian(double sigma) { return sigma * 2.0 * (uniform() + uniform() + uniform() - 1.5); }

// Puts the guesses round (x, y); the heading corrections stay what the readings made them (setPose() takes its
// heading from the IMU too), unless `newHeading`.
void spreadAround(double x, double y, bool newHeading = false) {
    if (newHeading) headingFix = 0;
    double fix = headingFix;
    for (Particle& p : cloud) {
        p = {x + gaussian(START_SPREAD_IN), y + gaussian(START_SPREAD_IN), 1.0 / PARTICLES,
             fix + gaussian(newHeading ? HEADING_START_DEG : headingSpread)};
    }
}

// How far along a beam (from sx, sy, pointing bx, by) the first wall is.
double wallDistance(double sx, double sy, double bx, double by, bool& xWall) {
    double tx = std::fabs(bx) > 1e-6 ? ((bx > 0 ? field_half_size : -field_half_size) - sx) / bx : 1e9;
    double ty = std::fabs(by) > 1e-6 ? ((by > 0 ? field_half_size : -field_half_size) - sy) / by : 1e9;
    xWall = tx < ty;
    return xWall ? tx : ty;
}

// The nearest wall in a sensor's cone, from (sx, sy) with its middle pointing `a` (radians, field): how far, which
// kind of wall, and the ray that found it.
double coneDistance(double sx, double sy, double a, bool& xWall, double& rx, double& ry) {
    double best = 1e9, half = BEAM_HALF_DEG * M_PI / 180;
    for (int k = -FAN_RAYS_EACH_SIDE; k <= FAN_RAYS_EACH_SIDE; k++) {
        double r = a + half * k / FAN_RAYS_EACH_SIDE, bx = std::sin(r), by = std::cos(r);
        bool xw;
        double d = wallDistance(sx, sy, bx, by, xw);
        if (d < best) {
            best = d;
            xWall = xw;
            rx = bx;
            ry = by;
        }
    }
    return best;
}

// One reading that can be used: the sensor on the robot, the pose it was taken from, which way its beam points
// (field directions), and the wall it lands on.
struct Beam {
    DistanceSensor m;
    double heading;      // the IMU's, when the reading was taken, degrees
    double ox, oy, bx, by;
    double reading;
    bool xWall = false;  // the wall is one that gives x (the left or right one)
    double toWall = 0;   // how far away the wall should be (nearest in the cone)
    double rx = 0, ry = 0;  // the ray in the cone that found it
    double lean = 0;     // inches the reading changes per radian of heading
    int why = 0;         // why plan() turned it down: 3 too steep to the wall, 4 something in the way
};

// The simulators' replays draw each sensor's beam coloured by what the MCL did with its reading (the numbers are
// rwsim::mclReading's). Nothing on the robot.
#ifdef RW_SIM_PROS
void tellSim(const DistanceSensor& m, int what) { rwsim::mclReading(m.sensor->index(), what); }
#else
void tellSim(const DistanceSensor&, int) {}
#endif

// Looks along one sensor's beam from where the robot thinks it was when the
// reading was taken. False if the reading can't be used: the beam is more than
// MAX_INCIDENCE_DEG off square to the wall, or the reading looks like it came
// off something in its way before the wall.
bool plan(const DistanceSensor& m, double x, double y, double heading, double reading, Beam& b) {
    double imuHeading = heading;
    heading += headingFix;
    double h = heading * M_PI / 180, a = (heading + m.facing) * M_PI / 180;
    b = {m, imuHeading, m.x * std::cos(h) + m.y * std::sin(h), -m.x * std::sin(h) + m.y * std::cos(h), std::sin(a), std::cos(a),
         reading};
    double sx = x + b.ox, sy = y + b.oy;
    bool& xWall = b.xWall;
    double& toWall = b.toWall;
    bool middleXWall;
    wallDistance(sx, sy, b.bx, b.by, middleXWall);
    double incidence = std::acos(std::fmin(1.0, std::fabs(middleXWall ? b.bx : b.by))) * 180 / M_PI;
    if (incidence > MAX_INCIDENCE_DEG) {
        b.why = 3;
        return false;
    }
    toWall = coneDistance(sx, sy, a, xWall, b.rx, b.ry);
    // d(reading)/d(heading): the found ray's distance is (distance to the wall) / cos(its angle to square)
    double c = std::fabs(xWall ? b.rx : b.ry);
    b.lean = toWall * std::sqrt(std::fmax(0.0, 1 - c * c)) / std::fmax(c, 0.2);
    // The back sensor is 7.95 in up and the toggles 10.7 in: from further
    // out than BACK_TOGGLE_RANGE_IN its beam catches a toggle, if it lands on one.
    if (m.facing == 180 && toWall > BACK_TOGGLE_RANGE_IN) {
        double alongWall = xWall ? sy + b.by * toWall : sx + b.bx * toWall;
        if (std::fabs(alongWall) < TOGGLE_HALF_IN + toWall * CONE_TAN && reading < toWall - REACHED_WALL_IN) {
            b.why = 4;
            return false;
        }
    }
    for (const Thing& t : things) {
        if (t.gone) continue;
        double dx = t.x - sx, dy = t.y - sy;
        double along = dx * b.bx + dy * b.by;
        if (along <= 0 || along - t.r > toWall) continue;  // behind the sensor, or past the wall
        double across = std::fabs(dx * b.by - dy * b.bx);
        if (across > t.r + along * CONE_TAN + EDGE_IN) continue;  // not in the beam
        // It may be in the beam. Something in a beam only ever makes the reading shorter, and by about how far
        // it stands from the wall, so the reading itself says which it met: one that goes well past the thing
        // reached the wall, and is used. Turned down only when the reading is the thing's own distance, or the
        // thing stands so close to the wall that the two can't be told apart. (Before 2026-12-23 any thing that
        // might be in the beam turned the reading down: 55 to 80% of all readings in the 3D simulator's routes,
        // so the position was only checked now and then.)
        bool byTheWall = along + t.r > toWall - THING_BY_WALL_IN;
        bool isTheThing = reading > along - t.r - THING_MATCH_IN && reading < along + t.r + THING_MATCH_IN;
        if (byTheWall) isTheThing = reading < toWall - REACHED_WALL_IN;  // unless the reading is the wall's own
        if (isTheThing) {
            b.why = 4;
            return false;
        }
    }
    return true;
}

// Makes each guess count for more the better it explains the reading, with its own heading correction.
// shiftX, shiftY: how far the robot has moved since the reading was taken; turnDps: how fast it is turning.
void weigh(const Beam& b, double shiftX, double shiftY, double turnDps) {
    double timing = std::fabs(turnDps) * TIMING_S * M_PI / 180;  // radians the heading may be off by the reading's time
    double noise = std::hypot(NOISE_IN + NOISE_PER_IN * b.reading, b.lean * timing);
    for (Particle& p : cloud) {
        double h = (b.heading + p.dh) * M_PI / 180, a = (b.heading + p.dh + b.m.facing) * M_PI / 180;
        double sx = p.x - shiftX + b.m.x * std::cos(h) + b.m.y * std::sin(h);
        double sy = p.y - shiftY - b.m.x * std::sin(h) + b.m.y * std::cos(h);
        bool xWall;
        double rx, ry;
        double off = (b.reading - coneDistance(sx, sy, a, xWall, rx, ry)) / noise;
        p.weight *= MISFIT + std::exp(-0.5 * off * off);
    }
}

// Scales the weights to add up to 1, and when a few guesses hold most of the
// weight, replaces the cloud with copies drawn in proportion to it.
void resample() {
    double total = 0, squares = 0;
    for (const Particle& p : cloud) total += p.weight;
    if (total <= 0) {
        for (Particle& p : cloud) p.weight = 1.0 / PARTICLES;
        return;
    }
    for (Particle& p : cloud) {
        p.weight /= total;
        squares += p.weight * p.weight;
    }
    if (1 / squares > PARTICLES / 2.0) return;
    static Particle old[PARTICLES];
    std::copy(cloud, cloud + PARTICLES, old);
    double pointer = uniform() / PARTICLES, sum = old[0].weight;
    for (int i = 0, k = 0; i < PARTICLES; i++, pointer += 1.0 / PARTICLES) {
        while (sum < pointer && k < PARTICLES - 1) sum += old[++k].weight;
        cloud[i] = {old[k].x, old[k].y, 1.0 / PARTICLES, old[k].dh};
    }
}

struct Pose {
    double x, y, heading;
};
constexpr int POLL_TICKS = 3;                 // a new reading is noticed within one tick, and waits up to this many for the filter's step
Pose history[LAG_TICKS + POLL_TICKS + 1];  // the last few poses, newest first: a reading is LAG_TICKS old when it first shows
// The pose and the drive encoders (motor degrees) at the end of the last step
struct Last {
    double x, y, heading, left, right;
};
Last last;

// One sensor's readings: the last one (to know a new one), and for how many
// running it has said the position is out: by about `off`, or (wheels slipping
// while the robot stands still) with the robot really at about `place`.
struct Sensor {
    double reading = -1, off = 0, place = 0;
    double latest = -1;  // the sensor's last value, polled every tick...
    int ticksOld = 0;    // ...ticks since it changed...
    bool unused = false; // ...and whether the EKF has still to use it
    int count = 0;
    int leaning = 0;  // the EKF: readings running that came out the same side of what was expected, by more than their noise
};
Sensor sensors[DISTANCE_SENSORS];

// Totals for the line printed when an auton ends.
int readingsUsed = 0, relocations = 0, slips = 0;
double movedX = 0, movedY = 0;

// Moves the robot's position along one axis, and the remembered poses with it.
void movePosition(bool xAxis, double by) {
    (xAxis ? x_pos : y_pos) += by;
    (xAxis ? movedX : movedY) += by;
    for (Pose& p : history) (xAxis ? p.x : p.y) += by;
}

// One step, every 30 ms (the sensors update about every 33): move the guesses
// with the robot, weigh them by the new readings, ease the position toward them.
void step() {
    double dx = x_pos - last.x, dy = y_pos - last.y, driven = std::hypot(dx, dy);
    double heading = getInertialHeading(), left = getLeftRotationDegree(), right = getRightRotationDegree();
    if (driven > JUMP_IN) {
        // The position was just set from something solid (setPose()).
        spreadAround(x_pos, y_pos);  // the heading corrections stay: the IMU is the same IMU
        for (Pose& p : history) p = {x_pos, y_pos, heading};
        last = {x_pos, y_pos, heading, left, right};
        spreadX = spreadY = START_SPREAD_IN;
        return;
    }
    // Slip: the encoders' turn against the IMU's, in inches at the wheels. Turning
    // clockwise (+), the left wheels go further than the right ones.
    double dLeft = (left - last.left) / 360.0 * wheel_distance_in, dRight = (right - last.right) / 360.0 * wheel_distance_in;
    double imuTurn = (heading - last.heading) * M_PI / 180;
    double slipIgnoreIn = SLIP_IGNORE_DEG * M_PI / 180 * distance_between_wheels / 2;
    double slip = std::max(0.0, std::fabs((dLeft - dRight) / 2 - imuTurn * distance_between_wheels / 2) - slipIgnoreIn);
    if (slip > 0) {
        slipTotal += slip;
        slips++;
    }
    // When the encoders say the robot turned more than the IMU did, a side spun. Given the IMU's turn, each side
    // says how far the robot went; a spinning side says more than it went, so the smaller is taken, and when the
    // two don't agree on the way (a turn on the spot that is stuck: one side spins forward, the other back) it
    // went nowhere. RW's odometry took the two sides' average: take the difference back out, along the way the
    // robot faces. (When the IMU turned more, something pushed the robot round, a goal or a wall: the wheels
    // skidded sideways and the distance is still about right. Only the uncertainty grows.)
    if (slip > 0 && std::fabs(dLeft - dRight) / 2 > std::fabs(imuTurn) * distance_between_wheels / 2) {
        double byLeft = dLeft - imuTurn * distance_between_wheels / 2, byRight = dRight + imuTurn * distance_between_wheels / 2;
        double forward = byLeft * byRight <= 0 ? 0 : (std::fabs(byLeft) < std::fabs(byRight) ? byLeft : byRight);
        double fix = forward - (dLeft + dRight) / 2;
        double h = (heading + last.heading) / 2 * M_PI / 180;
        movePosition(true, fix * std::sin(h));
        movePosition(false, fix * std::cos(h));
        slipFixed += std::fabs(fix);
        dx += fix * std::sin(h);
        dy += fix * std::cos(h);
        driven = std::hypot(dx, dy);
    }
    double noise = MOTION_NOISE_IN + MOTION_NOISE_PER_IN * driven + slip;
    double turnedDeg = std::fabs(imuTurn) * 180 / M_PI;
    double headingNoise = HEADING_PER_TURN * turnedDeg + HEADING_WALK_DEG;
    headingSpread = std::fmin(10.0, std::hypot(headingSpread, headingNoise));
    for (Particle& p : cloud) {
        p.x += dx + gaussian(noise);
        p.y += dy + gaussian(noise);
        p.dh += gaussian(headingNoise);
    }
    // The robot's centre can't be nearer a wall than half its width: a position past that is odometry run on by
    // wheels spinning against something, and the wall is the nearest place it can be
    double inside = field_half_size - ROBOT_HALF_WIDTH_IN;
    if (std::fabs(x_pos) > inside) movePosition(true, std::clamp(x_pos, -inside, inside) - x_pos);
    if (std::fabs(y_pos) > inside) movePosition(false, std::clamp(y_pos, -inside, inside) - y_pos);
    for (Particle& p : cloud) {
        p.x = std::clamp(p.x, -inside, inside);
        p.y = std::clamp(p.y, -inside, inside);
    }
    spreadX = std::min(RELOCATE_MAX_IN, spreadX + DRIFT_PER_IN * std::fabs(dx) + slip);
    spreadY = std::min(RELOCATE_MAX_IN, spreadY + DRIFT_PER_IN * std::fabs(dy) + slip);

    bool tellsX = false, tellsY = false;
    for (int i = 0; i < DISTANCE_SENSORS; i++) {
        Sensor& sensor = sensors[i];
        DistanceSensor m = distanceSensor(i);
        double reading = sensorInches(*m.sensor);
        if (reading < 0) continue;
        reading *= m.scale * distance_sensor_scale;
        bool fresh = reading != sensor.reading;
        sensor.reading = reading;
        if (!fresh) continue;
        if (reading < MIN_RANGE_IN || reading > MAX_RANGE_IN || std::fabs(odom_turn_rate_dps) > MAX_TURN_DPS) {
            tellSim(m, 5);
            continue;
        }
        const Pose& then = history[LAG_TICKS];
        Beam b;
        if (!plan(m, then.x, then.y, then.heading, reading, b)) {
            tellSim(m, b.why);
            continue;
        }
        // How far out the position looks along that wall's axis (along the ray in the cone that found the wall)
        double toward = b.xWall ? b.rx : b.ry;  // signed: which way along the axis the wall is
        double off = (b.toWall - reading) * toward;
        double mayBeOut = std::clamp(RELOCATE_SIGMAS * (b.xWall ? spreadX : spreadY), RELOCATE_MIN_IN, RELOCATE_MAX_IN);
        // Something in the beam only ever makes a reading shorter (a piece knocked out of its place is on no list):
        // a reading shorter than the wall may move the position no more than RELOCATE_MIN_IN
        if (reading < b.toWall) mayBeOut = RELOCATE_MIN_IN;
        if (std::fabs(off) > LOST_IN && std::fabs(off) < mayBeOut) {
            double place = (b.xWall ? then.x : then.y) + off;
            bool same = std::fabs(off - sensor.off) < 1 || std::fabs(place - sensor.place) < 1;
            sensor.count = same ? sensor.count + 1 : 1;
            sensor.off = off;
            sensor.place = place;
            if (sensor.count >= RELOCATE_AFTER) {
                say("MCL: %s sensor, %d readings running: %c moved %+.1f in\n", m.name, sensor.count,
                    b.xWall ? 'x' : 'y', off);
                movePosition(b.xWall, off);
                for (Particle& p : cloud) (b.xWall ? p.x : p.y) += off;
                (b.xWall ? spreadX : spreadY) = FIXED_SPREAD_IN;
                sensor.count = 0;
                relocations++;
                tellSim(m, 2);
                continue;
            }
        } else {
            sensor.count = 0;
        }
        weigh(b, x_pos - then.x, y_pos - then.y, odom_turn_rate_dps);
        tellSim(m, 1);
        // A wall tells the robot its place along one axis: x for the left and right walls.
        if (b.xWall) tellsX = true;
        else tellsY = true;
        // ...so the position along it may be out by less now: a fifth of the way back down each reading
        std::atomic<double>& spread = b.xWall ? spreadX : spreadY;
        if (std::fabs(off) <= LOST_IN) spread = std::max(FIXED_SPREAD_IN, spread - 0.2 * (spread - FIXED_SPREAD_IN));
        readingsUsed++;
    }
    if (tellsX || tellsY) resample();

    double meanX = 0, meanY = 0, meanDh = 0, total = 0;
    for (const Particle& p : cloud) {
        meanX += p.x * p.weight;
        meanY += p.y * p.weight;
        meanDh += p.dh * p.weight;
        total += p.weight;
    }
    if (total > 0) {
        meanX /= total;
        meanY /= total;
        meanDh /= total;
    }
    if (tellsX || tellsY) {
        double var = 0;
        for (const Particle& p : cloud) var += p.weight / total * (p.dh - meanDh) * (p.dh - meanDh);
        headingSpread = std::fmax(0.05, std::sqrt(var));
    }
    headingFix = meanDh;
    // Along an axis the sensors spoke for, ease the position toward the guesses.
    // Along one they didn't, keep the guesses centred on the odometry.
    if (tellsX) movePosition(true, std::clamp(GAIN * (meanX - x_pos), -MAX_STEP_IN, MAX_STEP_IN));
    else for (Particle& p : cloud) p.x += x_pos - meanX;
    if (tellsY) movePosition(false, std::clamp(GAIN * (meanY - y_pos), -MAX_STEP_IN, MAX_STEP_IN));
    else for (Particle& p : cloud) p.y += y_pos - meanY;
    last = {x_pos, y_pos, heading, left, right};
}

// ============================================================================
// The EKF (extended Kalman filter): the same job as the particle filter above, done the way a Kalman filter does
// it, and measuring from everything on the field instead of the walls alone.
//  - What it keeps: how far out the position may be along x and y and how the two hang together, and a small
//    correction to the IMU's heading (a 3 x 3 covariance, `P`). No guesses, no random numbers: the same readings
//    always give the same answer.
//  - Every reading is matched against what its beam could have landed on, from where the robot thinks it is: the
//    nearest wall in the cone, and each thing in the table above that the cone can catch (a landmark: a Cup+Pin
//    or a goal at a known place tells the robot its distance from that place, as a wall does). The match is the
//    one the reading fits best; a reading that fits nothing (another robot, a piece knocked over) or fits two
//    things equally changes nothing.
//  - A matched reading moves the position along the line it measures (toward a wall's axis, or toward the thing),
//    by as much as its noise against the position's own uncertainty says: a lot when the robot has just skidded,
//    little when it was sure already. The move is paid out MAX_STEP_EKF at a time, so a drive never sees a jump.
//  - A thing the beams keep going through where it should stand has been taken or knocked away: it is dropped.
//  - A wall that says the position is out by more than its uncertainty allows, RELOCATE_AFTER readings running,
//    is believed, as the particle filter does it.
// In the 3D simulator's routes 35% of readings reach a wall and 51% land on a cup, a pin or a goal: measuring from
// those too is what lets it check the position nearly all the time instead of a third of it.
// ============================================================================
constexpr double THING_NOISE_IN = 0.8, THING_NOISE_PER_IN = 0.02;  // a reading off a thing: its shape is only roughly known
constexpr double WALL_NOISE_IN = 0.45, WALL_NOISE_PER_IN = 0.015;  // a reading off a wall (the sensors' own noise is about a third of this)
constexpr double SURE_RANGE_IN = 36;      // further off, a thing in the beam may be too small to be seen
constexpr double SURE_INSIDE_DEG = 2;     // ...and it is surely caught only this far inside the cone's edge
constexpr double OCCLUDE_IN = 1.5;        // what stands this far behind a thing surely in the beam can't be what was read
constexpr double GATE = 2.8;              // a reading further than this many of its own sigmas from every match fits nothing
constexpr double AMBIGUOUS = 2.0;         // two matches whose fits differ by less than this (sigmas squared) can't be told apart
double THING_FIT_IN = 1.0;             // a reading off a thing further out than this (and the position's own doubt) is not that thing
double MAX_INNOVATION_IN = 3.0;        // no single reading is believed to say the position is further out than this, in
constexpr int MISSED_GONE = 4;            // readings running that go through a thing before it is dropped
constexpr double MISSED_PAST_IN = 3;      // ...by at least this much
constexpr double LEAN_FIT = 1.0;          // a reading this many sigmas squared out is beyond its noise...
constexpr int LEAN_AFTER = 3;             // ...and this many running, all the same side, say the position is further out than thought
constexpr double TURN_NOISE_PER_DEG = 0.02;  // what the odometry may have got wrong per degree turned, in (the robot slides in a curve)
constexpr double MIN_SPREAD_IN = 0.15;    // the uncertainty never drops under this, so new readings always count

// ---- The tyres: what the wheels can't tell ----
// RW's odometry takes the distance from the drive encoders along the IMU's heading. Two things it can't see, both
// worth an inch or more each time in the 3D simulator:
//  - Braking hard, the wheels stop before the robot does and it skids on (1.0 in from 35 in/s). The robot can't
//    slow down or speed up faster than its tyres grip (TYRE_GRIP_FORWARD): when the encoders say it did, the
//    robot is taken to have gone on at that limit.
//  - In a fast curve the robot drifts sideways: the wheels' rollers grip far less that way (TYRE_GRIP_SIDE). The
//    sideways speed that the turn leaves behind dies away at that limit, and is counted in while it lasts.
// Both numbers are the 3D simulator's (its tyres: 0.90 g forward, 0.20 g sideways), a little under so normal
// driving is never touched. TODO: practice: brake from full speed along a tape and measure the skid; drive a
// tight fast arc and measure how far out it ends. Set either to 0 to turn that part off.
double TYRE_GRIP_FORWARD = 320;  // in/s^2 (0.83 g)
double TYRE_GRIP_SIDE = 60;      // in/s^2 (0.16 g). 3D sim, Red Left 4 over 12 runs, mean error: off 0.55 in, 75: 0.50, 60: 0.45, 50: 0.45, 40: 0.54, 25: lost (10 in). TODO: practice, before anything else here
double MAX_STEP_EKF = 0.3;
struct Tyres {
    double vx = 0, vy = 0;  // the robot's velocity over the field, in/s
    double left = 0, right = 0;
    std::uint32_t at = 0;
    bool primed = false;
};
Tyres tyres;
double POSITION_LAG_S = 0.012;  // ESTIMATE (3D sim: the position trailed the robot by 9 to 17 ms of its speed, 0.8 in at 57 in/s). TODO: practice
double lead[2] = {0, 0};     // what is added to the position for that, x and y
double tyreMoved = 0;        // inches the tyre model has added, for the line printed at the auton's end
double tyreNoise = 0;        // inches of it since the filter's last step: the position may be out by part of that
void tyreStep() {
    double left = getLeftRotationDegree(), right = getRightRotationDegree();
    std::uint32_t now = pros::millis();
    if (!tyres.primed || now <= tyres.at) {
        tyres = {0, 0, left, right, now, true};
        lead[0] = lead[1] = 0;
        return;
    }
    double dt = (now - tyres.at) / 1000.0;
    double h = getInertialHeading() * M_PI / 180, fx = std::sin(h), fy = std::cos(h), rx = fy, ry = -fx;
    double encoderSpeed = ((left - tyres.left) + (right - tyres.right)) / 2 / 360.0 * wheel_distance_in / dt;
    double forwardWas = tyres.vx * fx + tyres.vy * fy, sideWas = tyres.vx * rx + tyres.vy * ry;
    double forward = TYRE_GRIP_FORWARD > 0 ? std::clamp(encoderSpeed, forwardWas - TYRE_GRIP_FORWARD * dt, forwardWas + TYRE_GRIP_FORWARD * dt) : encoderSpeed;
    double side = TYRE_GRIP_SIDE > 0 ? sideWas - std::clamp(sideWas, -TYRE_GRIP_SIDE * dt, TYRE_GRIP_SIDE * dt) : 0;
    double moreForward = (forward - encoderSpeed) * dt, moreSide = side * dt;
    if (std::fabs(moreForward) > 1e-5 || std::fabs(moreSide) > 1e-5) {
        movePosition(true, moreForward * fx + moreSide * rx);
        movePosition(false, moreForward * fy + moreSide * ry);
        tyreMoved += std::hypot(moreForward, moreSide);
        tyreNoise += std::hypot(moreForward, moreSide);
    }
    tyres = {forward * fx + side * rx, forward * fy + side * ry, left, right, now, true};
    // The position RW has is where the robot was POSITION_LAG_S ago (the encoders' and the odometry task's delay):
    // it is carried on by that much of the speed, so it is where the robot is now
    double leadX = tyres.vx * POSITION_LAG_S, leadY = tyres.vy * POSITION_LAG_S;
    x_pos += leadX - lead[0];
    y_pos += leadY - lead[1];
    lead[0] = leadX;
    lead[1] = leadY;
}

// What a reading could have landed on
struct Match {
    double d;            // how far away it should read
    double hx, hy, hb;   // how that changes per inch of x, per inch of y, per radian of heading
    double noise;        // sigma of a reading off it, in
    Thing* thing;        // nullptr: a wall
    bool sure;           // surely in the beam (a wall always is)
    bool vague;          // can't be measured from: a wall the beam only glances, a loader, a toggle
    bool xWall;
};

// The nearest wall in the cone from (sx, sy), its middle pointing `a` (radians, field). Exact: when the cone
// holds the square-on line to a wall, that is the nearest; otherwise the edge of the cone nearest square.
Match wallMatch(double sx, double sy, double a, double reading) {
    const double half = BEAM_HALF_DEG * M_PI / 180;
    const double normals[4] = {M_PI / 2, -M_PI / 2, 0, M_PI};  // toward the +x, -x, +y, -y walls
    const double perps[4] = {field_half_size - sx, field_half_size + sx, field_half_size - sy, field_half_size + sy};
    Match best{1e9, 0, 0, 0, 0, nullptr, true, false, false};
    for (int w = 0; w < 4; w++) {
        double off = std::remainder(normals[w] - a, 2 * M_PI);  // square-on to this wall, from the beam's middle
        double ray = std::fabs(off) <= half ? 0 : off - std::copysign(half, off);  // the nearest ray's angle to square-on
        double c = std::cos(ray);
        if (std::fabs(ray) > M_PI / 2 - 0.05 || perps[w] <= 0) continue;
        double d = perps[w] / c;
        if (d >= best.d) continue;
        double perInch = (w % 2 == 0 ? -1 : 1) / c;  // nearer the wall, shorter
        best.d = d;
        best.hx = w < 2 ? perInch : 0;
        best.hy = w < 2 ? 0 : perInch;
        best.hb = ray == 0 ? 0 : -d * std::tan(ray);
        best.xWall = w < 2;
        best.vague = std::fabs(off) * 180 / M_PI > MAX_INCIDENCE_DEG;  // glancing off it
    }
    best.noise = WALL_NOISE_IN + WALL_NOISE_PER_IN * reading;
    return best;
}

// Everything a sensor's reading could have landed on, from (sx, sy) with its beam's middle pointing `a`. The wall
// is first. `backSensor`: the back one (higher up: it passes over bare cups, and catches the toggles).
int matches(double sx, double sy, double a, double reading, bool backSensor, Match out[], int most) {
    const double half = BEAM_HALF_DEG * M_PI / 180;
    int n = 0;
    out[n++] = wallMatch(sx, sy, a, reading);
    Match& wall = out[0];
    // The back sensor is 7.95 in up and the toggles 10.7 in: from further out than BACK_TOGGLE_RANGE_IN its beam
    // catches a toggle, if it lands on one. A reading that still reached the wall is the wall's.
    if (backSensor && wall.d > BACK_TOGGLE_RANGE_IN) {
        double alongWall = wall.xWall ? sy + std::cos(a) * wall.d : sx + std::sin(a) * wall.d;
        if (std::fabs(alongWall) < TOGGLE_HALF_IN + wall.d * CONE_TAN && reading < wall.d - REACHED_WALL_IN) wall.vague = true;
    }
    for (Thing& t : things) {
        double reads = backSensor ? t.back : t.side;
        if (t.gone || reads < 0 || n >= most) continue;
        double dx = t.x - sx, dy = t.y - sy, far = std::hypot(dx, dy);
        if (far < 1 || far - reads > wall.d + 1) continue;
        double off = std::fabs(std::remainder(std::atan2(dx, dy) - a, 2 * M_PI));
        double width = std::asin(std::fmin(1.0, t.r / far)), edge = std::atan2(EDGE_IN, far);
        if (off > half + width + edge) continue;
        bool sure = !t.vague && far < SURE_RANGE_IN && off < half - edge - SURE_INSIDE_DEG * M_PI / 180;
        out[n++] = {far - reads, -dx / far, -dy / far, 0, THING_NOISE_IN + THING_NOISE_PER_IN * reading, &t, sure, t.vague, false};
    }
    return n;
}

double P[3][3];              // covariance of (x in, y in, heading correction rad)
double owedX = 0, owedY = 0;  // what the filter has decided to move the position by and not yet paid out
double headingCorrection = 0;  // radians, added to the IMU's
std::atomic<double> setSpreadX{-1}, setSpreadY{-1};  // mclPositionSet()'s, taken up at the next step
int landmarksUsed = 0, thingsDropped = 0;

void ekfReset(double spread) {
    for (auto& row : P) for (double& v : row) v = 0;
    P[0][0] = P[1][1] = spread * spread;
    P[2][2] = std::pow(HEADING_START_DEG * M_PI / 180, 2);
    owedX = owedY = 0;
}

// One reading against one match: moves the estimate and tightens P
void ekfUpdate(const Match& m, double innovation, double extraNoise) {
    double H[3] = {m.hx, m.hy, m.hb}, PH[3], S = m.noise * m.noise + extraNoise * extraNoise;
    for (int i = 0; i < 3; i++) PH[i] = P[i][0] * H[0] + P[i][1] * H[1] + P[i][2] * H[2];
    for (int i = 0; i < 3; i++) S += H[i] * PH[i];
    double K[3] = {PH[0] / S, PH[1] / S, PH[2] / S};
    owedX += K[0] * innovation;
    owedY += K[1] * innovation;
    headingCorrection = std::clamp(headingCorrection + K[2] * innovation, -3 * M_PI / 180, 3 * M_PI / 180);
    double next[3][3];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) next[i][j] = P[i][j] - K[i] * PH[j];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) P[i][j] = (next[i][j] + next[j][i]) / 2;
}

double fitOf(const Match& m, double reading, double extraNoise) {
    double H[3] = {m.hx, m.hy, m.hb}, S = m.noise * m.noise + extraNoise * extraNoise;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) S += H[i] * P[i][j] * H[j];
    return (reading - m.d) * (reading - m.d) / S;
}

void stepEkf() {
    double dx = x_pos - last.x, dy = y_pos - last.y, driven = std::hypot(dx, dy);
    double heading = getInertialHeading(), left = getLeftRotationDegree(), right = getRightRotationDegree();
    if (driven > JUMP_IN) {  // the position was just set from something solid (setPose())
        ekfReset(START_SPREAD_IN);
        for (Pose& p : history) p = {x_pos, y_pos, heading};
        last = {x_pos, y_pos, heading, left, right};
        spreadX = spreadY = START_SPREAD_IN;
        tyres.primed = false;
        return;
    }
    // Slip, as the particle filter counts it: the encoders' turn against the IMU's
    double dLeft = (left - last.left) / 360.0 * wheel_distance_in, dRight = (right - last.right) / 360.0 * wheel_distance_in;
    double imuTurn = (heading - last.heading) * M_PI / 180;
    double slipIgnoreIn = SLIP_IGNORE_DEG * M_PI / 180 * distance_between_wheels / 2;
    double slip = std::max(0.0, std::fabs((dLeft - dRight) / 2 - imuTurn * distance_between_wheels / 2) - slipIgnoreIn);
    if (slip > 0) {
        slipTotal += slip;
        slips++;
    }
    if (slip > 0 && std::fabs(dLeft - dRight) / 2 > std::fabs(imuTurn) * distance_between_wheels / 2) {
        double byLeft = dLeft - imuTurn * distance_between_wheels / 2, byRight = dRight + imuTurn * distance_between_wheels / 2;
        double forward = byLeft * byRight <= 0 ? 0 : (std::fabs(byLeft) < std::fabs(byRight) ? byLeft : byRight);
        double fix = forward - (dLeft + dRight) / 2;
        double h = (heading + last.heading) / 2 * M_PI / 180;
        movePosition(true, fix * std::sin(h));
        movePosition(false, fix * std::cos(h));
        slipFixed += std::fabs(fix);
        dx += fix * std::sin(h);
        dy += fix * std::cos(h);
        driven = std::hypot(dx, dy);
    }
    // The heading correction turns what was just driven
    owedX += headingCorrection * dy;
    owedY -= headingCorrection * dx;
    // Predict: the position may be out by a little more, and a heading that is out carries what was driven sideways
    double noise = MOTION_NOISE_IN + MOTION_NOISE_PER_IN * driven + TURN_NOISE_PER_DEG * std::fabs(imuTurn) * 180 / M_PI + slip + 0.5 * tyreNoise;
    tyreNoise = 0;
    double headingNoise = (HEADING_PER_TURN * std::fabs(imuTurn) * 180 / M_PI + HEADING_WALK_DEG) * M_PI / 180;
    double F[3][3] = {{1, 0, dy}, {0, 1, -dx}, {0, 0, 1}}, FP[3][3], next[3][3];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) FP[i][j] = F[i][0] * P[0][j] + F[i][1] * P[1][j] + F[i][2] * P[2][j];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) next[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) P[i][j] = next[i][j];
    P[0][0] += noise * noise;
    P[1][1] += noise * noise;
    P[2][2] = std::fmin(P[2][2] + headingNoise * headingNoise, std::pow(10 * M_PI / 180, 2));
    // A position set from something solid in the meantime (mclPositionSet())
    for (int axis = 0; axis < 2; axis++) {
        double set = (axis ? setSpreadY : setSpreadX).exchange(-1);
        if (set < 0) continue;
        for (int k = 0; k < 3; k++) P[axis][k] = P[k][axis] = 0;
        P[axis][axis] = set * set;
        (axis ? owedY : owedX) = 0;
    }
    // The robot's centre can't be nearer a wall than half its width
    double inside = field_half_size - ROBOT_HALF_WIDTH_IN;
    if (std::fabs(x_pos) > inside) movePosition(true, std::clamp(x_pos, -inside, inside) - x_pos);
    if (std::fabs(y_pos) > inside) movePosition(false, std::clamp(y_pos, -inside, inside) - y_pos);

    for (int i = 0; i < DISTANCE_SENSORS; i++) {
        Sensor& sensor = sensors[i];
        DistanceSensor m = distanceSensor(i);
        if (!sensor.unused) continue;
        sensor.unused = false;
        double reading = sensor.latest;
        if (reading < 0) continue;
        reading *= m.scale * distance_sensor_scale;
        sensor.reading = reading;
        if (reading < MIN_RANGE_IN || reading > MAX_RANGE_IN || std::fabs(odom_turn_rate_dps) > MAX_TURN_DPS) {
            tellSim(m, 5);
            continue;
        }
        // Where the lens was when the reading was taken, as the filter now has it
        const Pose& then = history[LAG_TICKS + sensor.ticksOld];
        double h = then.heading * M_PI / 180 + headingCorrection, a = h + m.facing * M_PI / 180;
        double sx = then.x + owedX + m.x * std::cos(h) + m.y * std::sin(h), sy = then.y + owedY - m.x * std::sin(h) + m.y * std::cos(h);
        Match found[24];
        int n = matches(sx, sy, a, reading, m.facing == 180, found, 24);
        double timing = std::fabs(odom_turn_rate_dps) * TIMING_S * M_PI / 180;  // radians the heading may be off by the reading's time
        // What stands behind something surely in the beam can't be what was read
        double nearestSure = 1e9;
        for (int k = 0; k < n; k++) if (found[k].sure && !found[k].vague) nearestSure = std::fmin(nearestSure, found[k].d);
        int best = -1, things = 0;
        double bestFit = 1e9, secondFit = 1e9;
        for (int k = 0; k < n; k++) {
            Match& c = found[k];
            if (c.d > nearestSure + OCCLUDE_IN) continue;
            if (c.thing) things++;
            double fit = fitOf(c, reading, c.hb * timing);
            if (fit < bestFit) {
                secondFit = bestFit;
                bestFit = fit;
                best = k;
            } else if (fit < secondFit) {
                secondFit = fit;
            }
        }
        // A thing surely in the beam that the reading went well past isn't there any more
        for (int k = 1; k < n; k++) {
            Thing* t = found[k].thing;
            if (!found[k].sure || t->goal) continue;
            if (reading > found[k].d + MISSED_PAST_IN + GATE * found[k].noise) {
                if (++t->missed >= MISSED_GONE) {
                    t->gone = true;
                    thingsDropped++;
                    say("MCL: nothing at (%.1f, %.1f) any more\n", t->x, t->y);
                }
            } else if (k == best) {
                t->missed = 0;
            }
        }
        if (best < 0 || found[best].vague) {
            tellSim(m, best == 0 && n == 1 ? 3 : 4);
            sensor.count = 0;
            continue;
        }
        const Match& c = found[best];
        double innovation = reading - c.d;
        if (bestFit > GATE * GATE) {
            // Fits nothing. A wall with nothing else in the beam, saying the same thing RELOCATE_AFTER readings
            // running, within how far out the position may be: believed, by letting the position be that unsure
            double perInch = c.xWall ? c.hx : c.hy, off = c.thing || perInch == 0 ? 0 : innovation / perInch;
            double mayBeOut = std::clamp(RELOCATE_SIGMAS * (c.xWall ? spreadX : spreadY).load(), RELOCATE_MIN_IN, RELOCATE_MAX_IN);
            if (reading < c.d) mayBeOut = RELOCATE_MIN_IN;  // something unlisted in the beam only ever shortens a reading
            if (!c.thing && things == 0 && std::fabs(off) > LOST_IN && std::fabs(off) < mayBeOut) {
                double place = (c.xWall ? then.x : then.y) + off;
                bool same = std::fabs(off - sensor.off) < 1 || std::fabs(place - sensor.place) < 1;
                sensor.count = same ? sensor.count + 1 : 1;
                sensor.off = off;
                sensor.place = place;
                if (sensor.count >= RELOCATE_AFTER) {
                    say("MCL: %s sensor, %d readings running: %c may be out by %+.1f in\n", m.name, sensor.count, c.xWall ? 'x' : 'y', off);
                    int axis = c.xWall ? 0 : 1;
                    P[axis][axis] = std::fmax(P[axis][axis], off * off);
                    ekfUpdate(c, innovation, c.hb * timing);
                    sensor.count = 0;
                    relocations++;
                    tellSim(m, 2);
                    continue;
                }
            } else {
                sensor.count = 0;
            }
            tellSim(m, 4);
            continue;
        }
        sensor.count = 0;
        if (secondFit - bestFit < AMBIGUOUS) {  // could as well be something else
            tellSim(m, 4);
            continue;
        }
        // However unsure the filter is (in a fast swing the heading alone lets a 60 in reading be 4 in either
        // way), one reading never says the position is further out than this: a 9 in "fit" taken then moved
        // the position 3 in the wrong way (3D sim). A position really that far out comes back by the wall
        // readings' relocation above.
        if (std::fabs(innovation) > MAX_INNOVATION_IN) {
            tellSim(m, 4);
            continue;
        }
        // A thing's reading is good to about half an inch, and what else the beam may have caught beside it (the
        // wall behind a pin, the next cup along) reads inches off: taken as that thing's, such a reading pulled
        // the position 0.7 in while the robot stood still (3D sim). Further out than THING_FIT_IN plus what the
        // position itself may be out along that line, it is left.
        // A thing over SURE_RANGE_IN away gets no allowance for the position's doubt: its reading has to fit
        // within THING_FIT_IN as the position stands. Stopped hard beside a goal, with the position's doubt up at
        // 0.76 in, a reading 2.3 in long off the Cup+Pin on the Midfield's edge, 47 in away and 11 deg off the
        // right sensor's middle, was let through, and the position went an inch west while the robot stood
        // waiting for its lift: the piece was then let go 1.5 in off the goal (3D sim, Skills, 1 run in 12).
        // Nearer things keep the allowance, at the cone's rim too: without it the position was 3 to 6 in out
        // after the bend to the corner Cup+Pin (3D sim, the "5" routes and Skills, most runs).
        if (c.thing) {
            double H[3] = {c.hx, c.hy, c.hb}, along = 0;
            for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) along += H[a] * P[a][b] * H[b];
            if (std::fabs(innovation) > THING_FIT_IN + (c.d > SURE_RANGE_IN ? 0 : 2 * std::sqrt(std::fmax(along, 0.0)))) {
                tellSim(m, 4);
                continue;
            }
        }
#ifdef RW_SIM_PROS
        static const bool trace = std::getenv("EKF_TRACE") != nullptr;
        if (trace) std::printf("EKFT %.2f %s read %.2f %s (%.1f,%.1f) want %.2f innov %+.2f fit %.1f second %.1f P %.2f %.2f owed %+.2f %+.2f\n", pros::millis() / 1000.0, m.name, reading,
                               c.thing ? "thing" : (c.xWall ? "xwall" : "ywall"), c.thing ? c.thing->x : 0.0, c.thing ? c.thing->y : 0.0, c.d, innovation, bestFit, secondFit, std::sqrt(P[0][0]), std::sqrt(P[1][1]), owedX, owedY);
#endif
        // A sensor whose readings keep coming out the same side of what was expected, by more than their noise,
        // is saying the position is further out than the filter thinks (a skid or a slide the odometry never saw):
        // the position is let be as unsure, along the line that sensor measures, as those readings say it is
        bool beyondNoise = bestFit > LEAN_FIT;
        sensor.leaning = !beyondNoise ? 0 : (innovation > 0) == (sensor.leaning > 0) ? sensor.leaning + (innovation > 0 ? 1 : -1) : (innovation > 0 ? 1 : -1);
        if (std::abs(sensor.leaning) >= LEAN_AFTER) {
            double len2 = c.hx * c.hx + c.hy * c.hy, S = innovation * innovation / bestFit, more = innovation * innovation - S;
            if (len2 > 1e-6 && more > 0) {
                P[0][0] += more * c.hx * c.hx / (len2 * len2);
                P[1][1] += more * c.hy * c.hy / (len2 * len2);
                P[0][1] += more * c.hx * c.hy / (len2 * len2);
                P[1][0] = P[0][1];
            }
        }
        ekfUpdate(c, innovation, c.hb * timing);
        tellSim(m, 1);
        readingsUsed++;
        if (c.thing) landmarksUsed++;
    }
    for (int axis = 0; axis < 2; axis++) P[axis][axis] = std::fmax(P[axis][axis], MIN_SPREAD_IN * MIN_SPREAD_IN);
    spreadX = std::sqrt(P[0][0]);
    spreadY = std::sqrt(P[1][1]);
    headingFix = headingCorrection * 180 / M_PI;
    // Pay out what is owed, MAX_STEP_EKF at a time
    double payX = std::clamp(owedX, -MAX_STEP_EKF, MAX_STEP_EKF), payY = std::clamp(owedY, -MAX_STEP_EKF, MAX_STEP_EKF);
    movePosition(true, payX);
    movePosition(false, payY);
    owedX -= payX;
    owedY -= payY;
    last = {x_pos, y_pos, heading, left, right};
}

void loop() {
    bool wasOn = false;
    bool useEkf = LOCALISER == 1;
#ifdef RW_SIM_PROS
    if (const char* which = std::getenv("LOCALISER")) useEkf = std::string(which) == "ekf";  // LOCALISER=mcl or ekf, to compare the two
    if (const char* v = std::getenv("TYRE_F")) TYRE_GRIP_FORWARD = std::atof(v);
    if (const char* v = std::getenv("TYRE_S")) TYRE_GRIP_SIDE = std::atof(v);
    if (const char* v = std::getenv("EKF_STEP")) MAX_STEP_EKF = std::atof(v);
    if (const char* v = std::getenv("EKF_INNOV")) MAX_INNOVATION_IN = std::atof(v);
    if (const char* v = std::getenv("EKF_LEAD")) POSITION_LAG_S = std::atof(v);
    if (const char* v = std::getenv("EKF_THING_FIT")) THING_FIT_IN = std::atof(v);
#endif
    int tick = 0;
    while (true) {
        bool on = enabled;
        Pose now{x_pos, y_pos, getInertialHeading()};
        if (on && !wasOn) {  // a new auton
            headingSpread = HEADING_START_DEG;
            spreadAround(now.x, now.y, true);
            for (Pose& p : history) p = now;
            last = {now.x, now.y, now.heading, getLeftRotationDegree(), getRightRotationDegree()};
            for (Sensor& sensor : sensors) sensor = {};
            readingsUsed = relocations = slips = 0;
            movedX = movedY = slipTotal = slipFixed = 0;
            spreadX = spreadY = START_SPREAD_IN;
            ekfReset(START_SPREAD_IN);
            headingCorrection = 0;
            tyres.primed = false;
            tyreMoved = tyreNoise = 0;
            landmarksUsed = thingsDropped = 0;
            setSpreadX = setSpreadY = -1;
        }
        if (!on && wasOn) {
            if (useEkf) say("EKF: %d of the readings used were off landmarks (cups, pins, goals); %d things dropped from the map; the tyre model added %.1f in\n", landmarksUsed, thingsDropped, tyreMoved);
            say("MCL: %d readings used, moved the position %+.2f in in x and %+.2f in in y in all (%d in one go); "
                "the wheels slipped %.1f in (%d steps), taken back out %.1f in; heading correction %+.2f deg\n", readingsUsed, movedX, movedY, relocations, slipTotal, slips, slipFixed, headingFix.load());
        }
        wasOn = on;
        if (on) {
            for (int i = LAG_TICKS + POLL_TICKS; i > 0; i--) history[i] = history[i - 1];
            history[0] = now;
            // The sensors, every tick: a reading is used with the pose of the tick it first showed (LAG_TICKS before
            // that, it was taken). Looked at only at the filter's step, every third tick, it could be 20 ms older
            // than thought: 6 degrees in a 300 deg/s turn.
            for (int i = 0; i < DISTANCE_SENSORS; i++) {
                double value = sensorInches(*distanceSensor(i).sensor);
                Sensor& sensor = sensors[i];
                if (value != sensor.latest) {
                    sensor.latest = value;
                    sensor.ticksOld = 0;
                    sensor.unused = true;
                } else if (sensor.ticksOld < POLL_TICKS) {
                    sensor.ticksOld++;
                }
            }
            if (useEkf) tyreStep();
            if (++tick % 3 == 0) (useEkf ? stepEkf : step)();
        }
        pros::delay(10);
    }
}

}  // namespace

void initMcl() { pros::Task task(loop, "MCL"); }

void mclEnable(bool on) {
    if (on) {
        for (Thing& t : things) {
            t.gone = false;
            t.missed = 0;
            if (t.goal && t.back < 0) t.side = -1;  // an alliance goal: bare again
        }
    }
    enabled = on;
}

double mclUncertainty() { return std::max(spreadX.load(), spreadY.load()); }

void mclPositionSet(double spreadXIn, double spreadYIn) {
    if (spreadXIn >= 0) spreadX = spreadXIn;
    if (spreadYIn >= 0) spreadY = spreadYIn;
    setSpreadX = spreadXIn;
    setSpreadY = spreadYIn;
}

void mclPlaced(double x, double y) {
    for (Thing& t : things) {
        if (t.goal && t.side < 0 && std::hypot(t.x - x, t.y - y) < 3) t.side = PIN_ON_GOAL_SIDE;
    }
}

void mclTaken(double x, double y, double within) {
#ifdef RW_SIM_PROS
    rwsim::fieldPieceTaken(x, y);  // the simulator's sensors stop seeing it too
#endif
    // The piece itself is gone. What stood beside it within `within` (the bare cups either side of a wall stack)
    // has been knocked, not taken: it is still about there, tipped over or rolled a few inches, so it stays on
    // the map as something that can't be measured from, KNOCKED_R wide. Dropped from the map instead, a reading
    // off one looked like the wall 2 to 3 in nearer, and three of those running moved the position that far
    // (3D sim: 1.7 in off at the red goal after the wall stack beside it, in most runs of Red Left 5).
    for (Thing& t : things) {
        if (t.goal) continue;
        double away = std::hypot(t.x - x, t.y - y);
        if (away < TAKEN_WITHIN_IN) t.gone = true;
        else if (away < within) { t.vague = true; t.r = KNOCKED_R; }
    }
}
