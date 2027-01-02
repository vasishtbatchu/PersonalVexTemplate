// custom/src/speed.cpp -- see custom/include/speed.h
#include "vex.h"
#include "motor-control.h"
#include "path-following.h"
#include "hardware.h"
#include "../include/speed.h"
#include "../include/field.h"
#include <vector>

namespace speed {

namespace {
double mark_traveled = 0, mark_heading = 0;

// robot-config.cpp values, captured the first time anything is changed
bool saved = false;
bool s_dcs, s_dce;
double s_min, s_af, s_df, s_ar, s_dr, s_acc, s_tacc;

void save() {
  if (saved) return;
  s_min = min_output;
  s_dcs = dir_change_start; s_dce = dir_change_end;
  s_af = max_slew_accel_fwd; s_df = max_slew_decel_fwd;
  s_ar = max_slew_accel_rev; s_dr = max_slew_decel_rev;
  s_acc = profile_max_accel; s_tacc = profile_turn_accel;
  saved = true;
}
}  // namespace

void mark() {
  mark_traveled = odom_traveled_in;
  mark_heading = getInertialHeading();
}

double traveled() { return odom_traveled_in - mark_traveled; }
double turned() { return fabs(getInertialHeading() - mark_heading); }

double to(double total_in) {
  double left = fabs(total_in) - traveled();
  if (left < 0.25) left = 0.25;   // never ask for zero (or a flip in direction)
  return total_in < 0 ? -left : left;
}

void waitTraveled(double distance_in) {
  while (isMotionRunning() && traveled() < distance_in) wait(10, msec);
}

void waitTurned(double angle_deg) {
  while (isMotionRunning() && turned() < angle_deg) wait(10, msec);
}

void handoff() {
  cancelMotion();
  waitForMotion();
}

void minVolts(double volts) { save(); min_output = volts; }

void carry(double volts) {
  save();
  dir_change_start = false; dir_change_end = false;
  min_output = volts;
}

void slew(double accel_v, double decel_v) {
  save();
  max_slew_accel_fwd = accel_v; max_slew_accel_rev = accel_v;
  max_slew_decel_fwd = decel_v; max_slew_decel_rev = decel_v;
}

void accel(double in_per_s2) { save(); profile_max_accel = in_per_s2; }
void turnAccel(double deg_per_s2) { save(); profile_turn_accel = deg_per_s2; }

void decelInto(double x, double y, int dir, double decel_in_s2,
               double time_limit_msec, bool exit) {
  if (decel_in_s2 < 5) decel_in_s2 = 5;
  // wait for the point where braking at decel_in_s2 from the current speed ends on (x, y)
  while (isMotionRunning()) {
    double d = hypot(x - field::x(), y - field::y());
    double v = fabs(odom_speed_ips);
    if (d <= v * v / (2 * decel_in_s2) + 0.5) break;
    wait(10, msec);
  }
  handoff();
  double d = hypot(x - field::x(), y - field::y());
  if (d < 0.25) return;
  save();
  double keep = profile_max_accel;
  profile_max_accel = decel_in_s2;
  driveProfiled(dir < 0 ? -d : d, time_limit_msec, exit, 0);
  profile_max_accel = keep;
}

void curveTo(double x, double y, int dir, double time_limit_msec,
             std::initializer_list<CurvePt> curve) {
  std::vector<CurvePt> c(curve.begin(), curve.end());
  if (c.empty()) return;
  double end_speed = c.back().ips;
  auto speedAt = [&](double d, double& slope) {
    slope = 0;
    if (d <= c.front().in) return c.front().ips;
    for (size_t i = 1; i < c.size(); i++) {
      if (d <= c[i].in) {
        double span = c[i].in - c[i - 1].in;
        slope = span > 1e-6 ? (c[i].ips - c[i - 1].ips) / span : 0;
        return c[i - 1].ips + slope * (d - c[i - 1].in);
      }
    }
    return end_speed;
  };
  beginMotion();
  double start_time = hw::timeMsec(), start_traveled = odom_traveled_in;
  double tx = field::toRwX(x), ty = field::toRwY(y);
  // the line through the target, square to the start direction: crossing it = arrived
  double ux = tx - x_pos, uy = ty - y_pos, ul = hypot(ux, uy);
  if (ul < 0.5) { endMotion(); return; }
  ux /= ul; uy /= ul;
  double creep = end_speed > 1 ? end_speed : 4;   // never stall short of the point
  while (motionActive(start_time, time_limit_msec)) {
    double dx = tx - x_pos, dy = ty - y_pos, dist = hypot(dx, dy);
    if (dist < 0.5 || dx * ux + dy * uy <= 0) break;
    double slope, v = speedAt(odom_traveled_in - start_traveled, slope);
    v = fmax(v, fmin(creep, dist * 4));   // always roll: a curve starting at 0 in/s would never start
    double accel = slope * v;   // d(v)/dt = dv/ds * v, for the kA feedforward
    double turn = 0;
    if (dist > 6) {
      double bearing = atan2(dx, dy) * 180.0 / M_PI + (dir < 0 ? 180.0 : 0.0);
      double err = normalizeTarget(bearing) - getInertialHeading();
      turn = fmax(-v, fmin(v, 0.8 * err));
    }
    double fwd = dir < 0 ? -v : v, fa = dir < 0 ? -accel : accel;
    driveWheelSpeeds(fwd + turn, fwd - turn, fa, fa);
    hw::sleepMsec(10);
  }
  if (end_speed <= 1) hw::stopDrive(hw::Stop::hold);
  correct_angle = getInertialHeading();
  endMotion();
}

void reset() {
  if (!saved) return;
  min_output = s_min;
  dir_change_start = s_dcs; dir_change_end = s_dce;
  max_slew_accel_fwd = s_af; max_slew_decel_fwd = s_df;
  max_slew_accel_rev = s_ar; max_slew_decel_rev = s_dr;
  profile_max_accel = s_acc; profile_turn_accel = s_tacc;
}

}  // namespace speed
