// ============================================================================
// custom/src/field.cpp -- corner-origin wrappers around RW. See field.h.
// ============================================================================
#include "vex.h"
#include "motor-control.h"
#include "path.h"
#include "../include/field.h"

namespace field {

double x() { return fromRwX(x_pos); }
double y() { return fromRwY(y_pos); }

double heading() {
  double h = fmod(getInertialHeading(), 360.0);
  if (h < 0) h += 360.0;
  return h;
}

double mclX() { return fromRwX(mcl_x); }
double mclY() { return fromRwY(mcl_y); }

void setPose(double x, double y, double heading_deg) {
  ::setPose(toRwX(x), toRwY(y), heading_deg);
}

void turnToPoint(double x, double y, int dir, double time_limit_msec) {
  ::turnToPoint(toRwX(x), toRwY(y), dir, time_limit_msec);
}

void moveToPoint(double x, double y, int dir, double time_limit_msec,
                 bool exit, double max_output, bool overturn) {
  ::moveToPoint(toRwX(x), toRwY(y), dir, time_limit_msec, exit, max_output, overturn);
}

void boomerang(double x, double y, int dir, double a, double dlead,
               double time_limit_msec, bool exit, double max_output, bool overturn) {
  ::boomerang(toRwX(x), toRwY(y), dir, a, dlead, time_limit_msec, exit, max_output, overturn);
}

void waitUntilNear(double x, double y, double radius_in) {
  ::waitUntilNear(toRwX(x), toRwY(y), radius_in);
}

double angleTo(double x, double y, int dir) {
  double h = atan2(toRwX(x) - x_pos, toRwY(y) - y_pos) * 180.0 / M_PI;
  if (dir < 0) h += 180.0;
  return normalizeTarget(h);
}

Path pathFromPoints(const std::vector<Waypoint>& waypoints) {
  std::vector<Waypoint> shifted;
  shifted.reserve(waypoints.size());
  for (size_t i = 0; i < waypoints.size(); i++) {
    shifted.push_back(Waypoint(toRwX(waypoints[i].x), toRwY(waypoints[i].y),
                               waypoints[i].speed));
  }
  return ::pathFromPoints(shifted);
}

void startMclOnce() {
  static bool started = false;
  if (started) return;
  started = true;
  ::startMcl();
}

}  // namespace field
