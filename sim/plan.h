// The route's plan, as its moves ask for it: where the robot would go if every move did exactly what it was told.
// RW's motion functions (sim/rw/) call these as each move starts; the 3D simulator draws the plan in its replay
// (a solid line) under the path the robot really took (dotted).
//
// The plan carries on from where the last move was told to end, not from where the robot or RW thinks it is, so
// it is the route as written. Moves with targets on the field (moveToPoint, turnToPoint, followPath) go to those
// targets; moves of a distance or an angle (driveTo, curveCircle, swing, turns) go on from the plan's last pose.
// A setPose() before the first move puts the plan's start (the last one wins: the program's own at start-up, then the
// route's); one after it is RW correcting its position, and leaves the plan alone.
// Moves made with plain volts (driveChassis) have no target, so the plan skips them: its next point joins on.
#pragma once
#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>

namespace rwsim {
struct PlanPoint {
  double t_ms, x, y;  // when the move that reaches here started (an arc cut short: when cut), and the point (RW's coordinates)
  bool start;         // the first point of the plan
};

struct Plan {
  std::mutex lock;
  std::vector<PlanPoint> points;
  bool started = false;
  double x = 0, y = 0, heading = 0;  // the plan's pose: RW's coordinates, compass degrees
};
inline Plan& plan() {
  static Plan p;
  return p;
}
double nowMs();

inline void planAdd(Plan& p, double x, double y) {
  p.x = x;
  p.y = y;
  p.points.push_back({nowMs(), x, y, false});
}
inline double planRad(double deg) { return deg * M_PI / 180; }
inline bool& planArcOpen() {  // an arc (planArc()) that planMoveEnded() may still cut short
  static bool open = false;
  return open;
}

// setPose(): the first one starts the plan
inline void planSetPose(double x, double y, double heading) {
  Plan& p = plan();
  std::lock_guard<std::mutex> g(p.lock);
  if (p.started && p.points.size() > 1) return;  // moves made: RW correcting its position
  p.started = true;
  p.heading = heading;
  p.x = x;
  p.y = y;
  p.points.assign(1, {nowMs(), x, y, true});
}
// A turn on the spot to a heading
inline void planTurn(double heading) {
  planArcOpen() = false;  // another move: an arc before it is done
  Plan& p = plan();
  std::lock_guard<std::mutex> g(p.lock);
  if (p.started) p.heading = heading;
}
// turnToPoint(): faces the point (dir -1: its back to it)
inline void planTurnToPoint(double x, double y, int dir) {
  planArcOpen() = false;  // another move: an arc before it is done
  Plan& p = plan();
  std::lock_guard<std::mutex> g(p.lock);
  if (!p.started) return;
  if (std::hypot(x - p.x, y - p.y) > 1e-6) p.heading = std::atan2(x - p.x, y - p.y) * 180 / M_PI + (dir < 0 ? 180 : 0);
}
// moveToPoint(), boomerang() and the like: a straight line to the point (dir -1: backing)
inline void planTo(double x, double y, int dir) {
  planArcOpen() = false;  // another move: an arc before it is done
  Plan& p = plan();
  std::lock_guard<std::mutex> g(p.lock);
  if (!p.started) return;
  if (std::hypot(x - p.x, y - p.y) > 1e-6) p.heading = std::atan2(x - p.x, y - p.y) * 180 / M_PI + (dir < 0 ? 180 : 0);
  planAdd(p, x, y);
}
// boomerang(): ends on the point facing `heading`
inline void planToPose(double x, double y, double heading, int dir) {
  planTo(x, y, dir);
  planTurn(heading);
}
// driveTo(): straight along the plan's heading (negative: backward)
inline void planDrive(double distance) {
  planArcOpen() = false;  // another move: an arc before it is done
  Plan& p = plan();
  std::lock_guard<std::mutex> g(p.lock);
  if (!p.started) return;
  double h = planRad(p.heading);
  planAdd(p, p.x + distance * std::sin(h), p.y + distance * std::cos(h));
}
// An arc about a centre `radius` to the robot's right (negative: its left), turning the robot to `heading` the
// short way (RW's curveCircle(); swing() is one with the radius half the track). `imu_now`: the robot's heading as it
// starts, for planMoveEnded().
struct PlanArc {
  size_t from = 0;                    // its first point in the plan
  double cx, cy, rx, ry, turn, start_heading, imu_start;
};
inline PlanArc& planArcNow() {
  static PlanArc a;
  return a;
}
// (planArcOpen() is the arc's `open`: other moves close it)
inline void planArcPoints(Plan& p, const PlanArc& a, double turn) {
  p.points.resize(a.from);
  int steps = std::max(2, (int)(std::fabs(turn) / 5));
  for (int i = 1; i <= steps; i++) {
    double r = planRad(turn * i / steps);  // clockwise about the centre
    planAdd(p, a.cx + a.rx * std::cos(r) + a.ry * std::sin(r), a.cy - a.rx * std::sin(r) + a.ry * std::cos(r));
  }
  p.heading = a.start_heading + turn;
}
inline void planArc(double heading, double radius, double imu_now) {
  Plan& p = plan();
  std::lock_guard<std::mutex> g(p.lock);
  if (!p.started || radius == 0) return;
  PlanArc& a = planArcNow();
  double h = planRad(p.heading);
  a.cx = p.x + radius * std::cos(h);
  a.cy = p.y - radius * std::sin(h);  // the robot's right is (cos h, -sin h)
  a.rx = p.x - a.cx;
  a.ry = p.y - a.cy;
  a.turn = std::remainder(heading - p.heading, 360.0);  // clockwise +
  a.start_heading = p.heading;
  a.imu_start = imu_now;
  a.from = p.points.size();
  planArcOpen() = true;
  planArcPoints(p, a, a.turn);
}
// A move done (endMotion) or cut short (cancelMotion). A route can ask for an arc past where it wants to end and
// cut it off there (moves.cpp's curveToHeading()): the arc ends as far round as the robot had turned when cut.
inline void planMoveEnded(bool cancelled, double imu_now) {
  Plan& p = plan();
  std::lock_guard<std::mutex> g(p.lock);
  PlanArc& a = planArcNow();
  if (!planArcOpen()) return;
  planArcOpen() = false;
  if (!cancelled || a.from > p.points.size()) return;
  double turned = std::remainder(imu_now - a.imu_start, 360.0);
  if (turned * a.turn <= 0) return;  // turned the other way, or not at all: leave the plan as asked
  if (std::fabs(turned) < std::fabs(a.turn)) planArcPoints(p, a, turned);
}
// followPath(): through the path's samples (each about an inch apart). A route makes its path from where RW thinks
// the robot is, which isn't where the plan is once RW has drifted: the drawn path starts at the plan's pose and
// joins the real one over its first BLEND_IN inches.
inline void planPath(const std::vector<double>& xs, const std::vector<double>& ys, double end_heading) {
  planArcOpen() = false;  // another move: an arc before it is done
  const double BLEND_IN = 12;
  Plan& p = plan();
  std::lock_guard<std::mutex> g(p.lock);
  if (!p.started || xs.empty()) return;
  double dx = p.x - xs[0], dy = p.y - ys[0], along = 0;
  double blend = BLEND_IN;
  double length = 0;
  for (size_t i = 1; i < xs.size(); i++) length += std::hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
  if (length / 2 < blend) blend = length / 2;
  for (size_t i = 1; i < xs.size(); i++) {
    along += std::hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
    if (i + 1 < xs.size() && i % 3 != 0) continue;  // every third inch is enough for a drawing
    double w = blend > 0 ? std::max(0.0, 1 - along / blend) : 0;
    planAdd(p, xs[i] + w * dx, ys[i] + w * dy);
  }
  p.heading = end_heading;
}
}  // namespace rwsim
