// ============================================================================
// motion.cpp -- implementation of every drivetrain motion. See motion.h.
// ============================================================================
#include "vex.h"

// ---------------------------------------------------------------------------
// Default gains. Tune these once for your robot; every motion uses them unless
// you pass explicit gains at the call site.
// ---------------------------------------------------------------------------
PIDGains DRIVE_GAINS   = {1.3f,  0.0f, 8.0f, 0.0f};
PIDGains HEADING_GAINS = {0.3f,  0.0f, 1.5f, 0.0f};
PIDGains TURN_GAINS    = {0.53f, 0.0f, 3.5f, 15.0f};
PIDGains SWING_GAINS   = {0.3f,  0.0f, 2.0f, 15.0f};
float    TURN_KS       = 2.0f;

// Acceleration ramp used by straight drives: output is additionally capped at
// (START + traveled * PER_IN) volts so launches don't wheelie / wheelslip.
static const float DRIVE_RAMP_START_V  = 10.0f;
static const float DRIVE_RAMP_V_PER_IN = 1.0f;

// ---------------------------------------------------------------------------
// Small shared helpers
// ---------------------------------------------------------------------------
// Current motion name, shown on the controller screen during autonomous.
static const char* g_motion_label = "idle";
void set_motion_label(const char* name) { g_motion_label = name ? name : "?"; }
const char* motion_label() { return g_motion_label; }

static bool mirrored() { return fieldInversion % 2 == 1; }
static float mirror_x(float x) { return mirrored() ? (float)FIELD_WIDTH - x : x; }
static float mirror_heading(float h) { return mirrored() ? 360.0f - h : h; }

static void end_motion(bool chained, vex::brakeType b = vex::brake) {
  if (!chained) stop_drive(b);
}
static void apply_drive(float driveOut, float headingOut) {
  drive_with_voltage(left_voltage_scaling(driveOut, headingOut),
                     right_voltage_scaling(driveOut, headingOut));
}

// ===========================================================================
// 2.1  PID motions
// ===========================================================================
void drive(float distance, float heading, float drive_max_voltage,
           float heading_max_voltage, float timeout_ms, float settle_error,
           float settle_time, bool chained, float min_voltage,
           PIDGains dgains, PIDGains hgains) {
  set_motion_label("drive");
  if (std::isnan(heading)) heading = (float)get_absolute_heading();
  else heading = mirror_heading(heading);

  PID drivePID(distance, dgains.kp, dgains.ki, dgains.kd, dgains.starti,
               settle_error, settle_time, timeout_ms);
  PID headingPID(reduce_negative_180_to_180(heading - get_absolute_heading()),
                 hgains.kp, hgains.ki, hgains.kd, hgains.starti);

  float start_position = (get_leftdist() + get_rightdist()) / 2.0f;

  while (!drivePID.is_settled()) {
    float traveled = (get_leftdist() + get_rightdist()) / 2.0f - start_position;
    float drive_error = distance - traveled;
    float heading_error = reduce_negative_180_to_180(heading - get_absolute_heading());

    float drive_output = drivePID.compute(drive_error);
    float heading_output = headingPID.compute(heading_error);

    float ramp = DRIVE_RAMP_START_V + fabs(traveled) * DRIVE_RAMP_V_PER_IN;
    drive_output = clamp(drive_output, -drive_max_voltage, drive_max_voltage);
    drive_output = clamp(drive_output, -ramp, ramp);
    if (min_voltage > 0) drive_output = clamp_min_voltage(drive_output, min_voltage);
    heading_output = clamp(heading_output, -heading_max_voltage, heading_max_voltage);

    apply_drive(drive_output, heading_output);
    task::sleep(10);
  }
  if (!chained) stop_drive(settle_error < 5 ? brake : coast);
}

void turn_to_angle(float angle, float max_voltage, float timeout_ms,
                   float settle_error, float settle_time, bool chained,
                   PIDGains gains, float kS) {
  set_motion_label("turn_to_angle");
  angle = mirror_heading(angle);
  PID pid(reduce_negative_180_to_180(angle - get_absolute_heading()),
          gains.kp, gains.ki, gains.kd, gains.starti,
          settle_error, settle_time, timeout_ms);

  while (!pid.is_settled()) {
    float error = reduce_negative_180_to_180(angle - get_absolute_heading());
    float output = pid.compute(error);
    if (kS > 0 && fabs(error) > settle_error) output += (error > 0 ? kS : -kS);
    output = clamp(output, -max_voltage, max_voltage);
    drive_with_voltage(output, -output);
    task::sleep(10);
  }
  end_motion(chained);
}

void swing_to_angle(float angle, SwingSide side, float max_voltage,
                    float timeout_ms, float settle_error, float settle_time,
                    bool chained, PIDGains gains) {
  set_motion_label("swing_to_angle");
  angle = mirror_heading(angle);
  // A mirrored auton needs the opposite side to swing to stay symmetric.
  if (mirrored()) side = (side == SwingSide::LEFT) ? SwingSide::RIGHT : SwingSide::LEFT;

  PID pid(reduce_negative_180_to_180(angle - get_absolute_heading()),
          gains.kp, gains.ki, gains.kd, gains.starti,
          settle_error, settle_time, timeout_ms);

  while (!pid.is_settled()) {
    float error = reduce_negative_180_to_180(angle - get_absolute_heading());
    float output = clamp(pid.compute(error), -max_voltage, max_voltage);
    if (side == SwingSide::LEFT) {
      DriveR.stop(hold);
      DriveL.spin(fwd, output, volt);   // left fwd turns clockwise (+error)
    } else {
      DriveL.stop(hold);
      DriveR.spin(fwd, -output, volt);  // right back turns clockwise (+error)
    }
    task::sleep(10);
  }
  end_motion(chained);
}

// ===========================================================================
// 2.2  Odometry motions
// ===========================================================================
void drive_to_point(float X, float Y, float drive_min_voltage,
                    float drive_max_voltage, float heading_max_voltage,
                    float settle_error, float settle_time, float timeout_ms,
                    bool chained, PIDGains dgains, PIDGains hgains) {
  set_motion_label("drive_to_point");
  X = mirror_x(X);

  Pose p = get_pose();
  float start_angle_deg = to_deg(atan2(X - p.x, Y - p.y));

  PID drivePID(hypot(X - p.x, Y - p.y), dgains.kp, dgains.ki, dgains.kd,
               dgains.starti, settle_error, settle_time, timeout_ms);
  PID headingPID(reduce_negative_180_to_180(start_angle_deg - to_deg(p.theta)),
                 hgains.kp, hgains.ki, hgains.kd, hgains.starti);

  bool prev_line_settled = is_line_settled(X, Y, start_angle_deg, p.x, p.y);

  while (!drivePID.is_settled()) {
    p = get_pose();

    // Early exit on crossing the finish line is for CHAINED moves only.
    // That line is perpendicular to the bearing measured at the START, so on
    // any curved approach it sits off to the side of the target -- exiting on
    // it when the caller wanted to arrive stops the robot short of the point.
    if (chained) {
      bool line_settled = is_line_settled(X, Y, start_angle_deg, p.x, p.y);
      if (line_settled && !prev_line_settled) break;
      prev_line_settled = line_settled;
    }

    float drive_error = hypot(X - p.x, Y - p.y);
    float angle_to_target = to_deg(atan2(X - p.x, Y - p.y));
    float heading_error = reduce_negative_180_to_180(angle_to_target - to_deg(p.theta));

    float drive_output = drivePID.compute(drive_error);

    // Scale by how well we face the point; negative = drive backward to it.
    // Inside the settle radius the bearing is mostly noise, so stop steering
    // and commit to a direction rather than chasing a spinning atan2.
    float heading_scale = cos(to_rad(heading_error));
    bool close = drive_error < settle_error;
    if (close) heading_scale = (heading_scale >= 0) ? 1.0f : -1.0f;
    drive_output *= heading_scale;
    heading_error = reduce_negative_90_to_90(heading_error);
    float heading_output = close ? 0.0f : headingPID.compute(heading_error);

    drive_output = clamp(drive_output, -fabs(heading_scale) * drive_max_voltage,
                         fabs(heading_scale) * drive_max_voltage);
    // Min voltage keeps momentum up while travelling, but must NOT apply
    // inside the settle radius or the robot can never slow enough to settle --
    // it drives past the point and hunts.
    if (drive_min_voltage > 0 && !close)
      drive_output = clamp_min_voltage(drive_output, drive_min_voltage);
    heading_output = clamp(heading_output, -heading_max_voltage, heading_max_voltage);

    apply_drive(drive_output, heading_output);
    task::sleep(10);
  }
  end_motion(chained);
}

void drive_to_point(float X, float Y) { drive_to_point(X, Y, 0, 10, 6); }

void drive_to_pose(float X, float Y, float angle, float lead, float setback,
                   float drive_min_voltage, float drive_max_voltage,
                   float heading_max_voltage, float settle_error,
                   float settle_time, float timeout_ms, bool chained,
                   PIDGains dgains, PIDGains hgains) {
  set_motion_label("drive_to_pose");
  X = mirror_x(X);
  angle = mirror_heading(angle);

  Pose p = get_pose();
  float target_distance = hypot(X - p.x, Y - p.y);
  PID drivePID(target_distance, dgains.kp, dgains.ki, dgains.kd, dgains.starti,
               settle_error, settle_time, timeout_ms);
  PID headingPID(reduce_negative_180_to_180(to_deg(atan2(X - p.x, Y - p.y)) - to_deg(p.theta)),
                 hgains.kp, hgains.ki, hgains.kd, hgains.starti);

  bool prev_line_settled = is_line_settled(X, Y, angle, p.x, p.y);

  while (!drivePID.is_settled()) {
    p = get_pose();

    // Chained moves exit as they cross the line through the target; a move
    // meant to arrive runs until the distance PID settles.
    if (chained) {
      bool line_settled = is_line_settled(X, Y, angle, p.x, p.y);
      if (line_settled && !prev_line_settled) break;
      prev_line_settled = line_settled;
    }

    target_distance = hypot(X - p.x, Y - p.y);

    // Carrot sits behind the target along the final heading and CONVERGES on
    // it: the offset is capped at a fraction of the distance still to run, so
    // the carrot always lies strictly between robot and target and collapses
    // onto it at the end.
    //
    // With a constant `setback` the carrot stayed permanently behind the
    // target -- and once the robot was closer to the target than the setback,
    // the carrot sat behind the ROBOT and it drove away from the point. The
    // old latching "final approach" switch papered over that by abandoning
    // the point and steering on heading alone, after which lateral error was
    // never corrected again.
    const float CARROT_MAX_FRAC = 0.85f;
    float carrot_back = fmin(lead * target_distance + setback,
                             CARROT_MAX_FRAC * target_distance);
    float carrot_X = X - sin(to_rad(angle)) * carrot_back;
    float carrot_Y = Y - cos(to_rad(angle)) * carrot_back;

    float drive_error = hypot(carrot_X - p.x, carrot_Y - p.y);
    float heading_error = reduce_negative_180_to_180(
        to_deg(atan2(carrot_X - p.x, carrot_Y - p.y)) - to_deg(p.theta));

    // Settle on the real target, never on the carrot.
    bool close = target_distance < settle_error;
    if (close) {
      drive_error = target_distance;
      heading_error = reduce_negative_180_to_180(angle - to_deg(p.theta));
    }

    float drive_output = drivePID.compute(drive_error);
    float heading_scale = cos(to_rad(heading_error));
    if (close) heading_scale = (heading_scale >= 0) ? 1.0f : -1.0f;
    drive_output *= heading_scale;
    heading_error = reduce_negative_90_to_90(heading_error);
    float heading_output = headingPID.compute(heading_error);

    drive_output = clamp(drive_output, -fabs(heading_scale) * drive_max_voltage,
                         fabs(heading_scale) * drive_max_voltage);
    if (drive_min_voltage > 0 && !close)
      drive_output = clamp_min_voltage(drive_output, drive_min_voltage);
    heading_output = clamp(heading_output, -heading_max_voltage, heading_max_voltage);

    apply_drive(drive_output, heading_output);
    task::sleep(10);
  }
  end_motion(chained);
}

void turn_to_point(float X, float Y, bool reverse, float max_voltage,
                   float timeout_ms, float settle_error, float settle_time,
                   bool chained, PIDGains gains, float kS) {
  set_motion_label("turn_to_point");
  Pose p = get_pose();
  float Xr = mirror_x(X);
  float offset = reverse ? 180.0f : 0.0f;
  
  float target = to_deg(atan2(Xr - p.x, Y - p.y)) + offset;
  
  target = mirrored() ? 360.0f - target : target;

  turn_to_angle(target, max_voltage, timeout_ms, settle_error, settle_time, chained, gains, kS);
}


void swing_to_point(float X, float Y, SwingSide side, bool reverse,
                    float max_voltage, float timeout_ms, float settle_error,
                    float settle_time, bool chained, PIDGains gains) {
  Pose p = get_pose();
  float Xr = mirror_x(X);
  float target = to_deg(atan2(Xr - p.x, Y - p.y)) + (reverse ? 180.0f : 0.0f);
  // swing_to_angle mirrors internally, so hand it the un-mirrored angle.
  target = mirrored() ? 360.0f - target : target;
  swing_to_angle(target, side, max_voltage, timeout_ms, settle_error,
                 settle_time, chained, gains);
}

// ===========================================================================
// 2.3  Trajectory follower
// ===========================================================================
Bezier make_linear_bezier(double startX, double startY, double targetX, double targetY) {
  Bezier b;
  b.x0 = startX;                                b.y0 = startY;
  b.x1 = startX + (targetX - startX) / 3.0;     b.y1 = startY + (targetY - startY) / 3.0;
  b.x2 = startX + (targetX - startX) * 2.0/3.0; b.y2 = startY + (targetY - startY) * 2.0/3.0;
  b.x3 = targetX;                               b.y3 = targetY;
  return b;
}

Bezier make_cubic_bezier(double startX, double startY, double startThetaRad, double startControl,
                         double targetX, double targetY, double endThetaRad, double endControl) {
  Bezier b;
  b.x0 = startX;
  b.y0 = startY;
  b.x1 = startX + startControl * sin(startThetaRad);
  b.y1 = startY + startControl * cos(startThetaRad);
  b.x2 = targetX - endControl * sin(endThetaRad);
  b.y2 = targetY - endControl * cos(endThetaRad);
  b.x3 = targetX;
  b.y3 = targetY;
  return b;
}

double bezier_x(const Bezier& b, double t) {
  double o = 1.0 - t;
  return o*o*o*b.x0 + 3*o*o*t*b.x1 + 3*o*t*t*b.x2 + t*t*t*b.x3;
}

double bezier_y(const Bezier& b, double t) {
  double o = 1.0 - t;
  return o*o*o*b.y0 + 3*o*o*t*b.y1 + 3*o*t*t*b.y2 + t*t*t*b.y3;
}

static void bezier_tangent(const Bezier& b, double t, double* dx, double* dy) {
  double o = 1.0 - t;
  *dx = 3*o*o*(b.x1-b.x0) + 6*o*t*(b.x2-b.x1) + 3*t*t*(b.x3-b.x2);
  *dy = 3*o*o*(b.y1-b.y0) + 6*o*t*(b.y2-b.y1) + 3*t*t*(b.y3-b.y2);
}

// Arc-length table shared by length/advance/remaining lookups.
static const int BEZ_SAMPLES = 50;

struct ArcTable { double cum[BEZ_SAMPLES + 1]; };

static void build_arc_table(const Bezier& b, ArcTable* tab) {
  tab->cum[0] = 0;
  double px = b.x0, py = b.y0;
  for (int i = 1; i <= BEZ_SAMPLES; i++) {
    double t = (double)i / BEZ_SAMPLES;
    double x = bezier_x(b, t), y = bezier_y(b, t);
    tab->cum[i] = tab->cum[i - 1] + hypot(x - px, y - py);
    px = x; py = y;
  }
}

double bezier_length(const Bezier& b) {
  ArcTable tab;
  build_arc_table(b, &tab);
  return tab.cum[BEZ_SAMPLES];
}

static double arc_at_t(const ArcTable& tab, double t) {
  t = clamp(t, 0.0, 1.0);
  double f = t * BEZ_SAMPLES;
  int i = (int)f;
  if (i >= BEZ_SAMPLES) return tab.cum[BEZ_SAMPLES];
  return tab.cum[i] + (f - i) * (tab.cum[i + 1] - tab.cum[i]);
}

// t whose arc length is `arc` inches further along than tFrom.
static double advance_t(const ArcTable& tab, double tFrom, double arc) {
  double target = arc_at_t(tab, tFrom) + arc;
  if (target >= tab.cum[BEZ_SAMPLES]) return 1.0;
  int lo = 0, hi = BEZ_SAMPLES;
  while (lo < hi) {
    int mid = (lo + hi) / 2;
    if (tab.cum[mid] < target) lo = mid + 1; else hi = mid;
  }
  // linear interpolation inside segment [lo-1, lo]
  double seg = tab.cum[lo] - tab.cum[lo - 1];
  double frac = seg > 1e-9 ? (target - tab.cum[lo - 1]) / seg : 0.0;
  return ((lo - 1) + frac) / BEZ_SAMPLES;
}

// Closest t to the robot, searched in a forward window from the last t so the
// projection can't jump backwards on self-approaching curves.
static double closest_t(const Bezier& b, double rx, double ry, double tLast) {
  double best = tLast, bestDist = 1e18;
  double lo = fmax(0.0, tLast - 0.05);
  for (double t = lo; t <= 1.0001; t += 0.01) {
    double d = hypot(rx - bezier_x(b, t), ry - bezier_y(b, t));
    if (d < bestDist) { bestDist = d; best = t; }
  }
  return best;
}

void follow_trajectory(const Bezier& path, directionType dir, bool chained,
                       float lookahead, float max_voltage, float min_voltage,
                       float timeout_ms, float settle_error, float settle_time,
                       PIDGains dgains, PIDGains hgains) {
  ArcTable tab;
  build_arc_table(path, &tab);
  double totalLen = tab.cum[BEZ_SAMPLES];

  // End tangent (used for the chained early-exit line through the endpoint).
  double etx, ety;
  bezier_tangent(path, 1.0, &etx, &ety);
  float endTangentDeg = to_deg(atan2(etx, ety));
  if (dir == directionType::rev) endTangentDeg += 180.0f;

  Pose p = get_pose();
  PID drivePID(hypot(path.x3 - p.x, path.y3 - p.y), dgains.kp, dgains.ki,
               dgains.kd, dgains.starti, settle_error, settle_time, timeout_ms);
  PID headingPID(0, hgains.kp, hgains.ki, hgains.kd, hgains.starti);

  double tProj = 0;
  bool prev_line_settled = is_line_settled(path.x3, path.y3, endTangentDeg, p.x, p.y);

  while (!drivePID.is_settled()) {
    p = get_pose();

    if (chained) {
      bool line_settled = is_line_settled(path.x3, path.y3, endTangentDeg, p.x, p.y);
      if (line_settled && !prev_line_settled) break;
      prev_line_settled = line_settled;
    }

    tProj = closest_t(path, p.x, p.y, tProj);
    double tCarrot = advance_t(tab, tProj, lookahead);
    double cx = bezier_x(path, tCarrot);
    double cy = bezier_y(path, tCarrot);

    // Remaining distance: curve remainder plus how far we sit from the curve.
    double remaining = (totalLen - arc_at_t(tab, tProj));
    double endDist = hypot(path.x3 - p.x, path.y3 - p.y);
    if (tProj > 0.9) remaining = endDist;

    double robotHeading = p.theta;
    if (dir == directionType::rev) robotHeading += M_PI;

    double headingErrDeg;
    if (tCarrot >= 0.999 && endDist < lookahead) {
      // Aim along the end tangent once the carrot pins to the endpoint.
      headingErrDeg = reduce_negative_180_to_180(endTangentDeg -
          (dir == directionType::rev ? to_deg(p.theta) + 180.0 : to_deg(p.theta)));
    } else {
      double angToCarrot = atan2(cx - p.x, cy - p.y);
      headingErrDeg = reduce_negative_180_to_180(to_deg(angToCarrot - robotHeading));
    }

    float drive_output = drivePID.compute(remaining);
    float heading_output = headingPID.compute(headingErrDeg);

    drive_output = clamp(drive_output, -max_voltage, max_voltage);
    if (min_voltage > 0) drive_output = clamp_min_voltage(drive_output, min_voltage);
    heading_output = clamp(heading_output, -max_voltage, max_voltage);

    if (dir == directionType::rev) drive_output = -drive_output;

    apply_drive(drive_output, heading_output);
    task::sleep(10);
  }
  end_motion(chained);
}

void drive_line(float X, float Y, directionType dir, bool chained,
                float lookahead, float max_voltage, float min_voltage,
                float timeout_ms, float settle_error, float settle_time,
                PIDGains dgains, PIDGains hgains) {
  set_motion_label("drive_line");
  X = mirror_x(X);
  Pose p = get_pose();
  Bezier b = make_linear_bezier(p.x, p.y, X, Y);
  follow_trajectory(b, dir, chained, lookahead, max_voltage, min_voltage,
                    timeout_ms, settle_error, settle_time, dgains, hgains);
}

void cubic_to_pose(vex::directionType direction, float TargetX, float TargetY,
                   float TargetHeading, bool chained, float StartBehavior,
                   float EndBehavior, float LookAheadDist, float MaxVoltage,
                   float MinVoltage, float timeout, float settleError,
                   float settleTime, float driveKP, float driveKI,
                   float driveKD, float driveStartI, float headingKP,
                   float headingKI, float headingKD, float headingStartI) {
  set_motion_label("cubic_to_pose");
  TargetX = mirror_x(TargetX);
  TargetHeading = mirror_heading(TargetHeading);  // old code forgot this

  Pose p = get_pose();
  double startTheta = p.theta;
  if (direction == directionType::rev) startTheta += M_PI;

  Bezier b = make_cubic_bezier(p.x, p.y, startTheta, StartBehavior,
                               TargetX, TargetY, to_rad((double)TargetHeading),
                               EndBehavior);

  PIDGains dg = {driveKP, driveKI, driveKD, driveStartI};
  PIDGains hg = {headingKP, headingKI, headingKD, headingStartI};
  follow_trajectory(b, direction, chained, LookAheadDist, MaxVoltage,
                    MinVoltage, timeout, settleError, settleTime, dg, hg);
}

// ===========================================================================
// 2.4  Pure pursuit
// ===========================================================================
void pure_pursuit(const std::vector<PathPoint>& path, double lookaheadDist,
                  double trackWidth, int timeout_ms, double exit_dist) {
  set_motion_label("pure_pursuit");
  if (path.size() < 2) return;

  size_t lastFoundIndex = 0;
  uint32_t startTime = vex::timer::system();

  while ((int)(vex::timer::system() - startTime) < timeout_ms) {
    // Virtual robot state: mirror into the path's frame when inverted, so
    // paths are always authored for the non-mirrored side.
    Pose p = get_pose();
    double currentX = p.x, currentY = p.y, currentTheta = p.theta;
    if (mirrored()) {
      currentX = FIELD_WIDTH - p.x;
      currentTheta = -p.theta;
    }

    // Find the furthest intersection of the lookahead circle with the path.
    double goalX = path.back().x;
    double goalY = path.back().y;
    double targetSpeed = path.back().speed;

    for (int i = (int)path.size() - 2; i >= (int)lastFoundIndex; i--) {
      const PathPoint& p1 = path[i];
      const PathPoint& p2 = path[i + 1];
      double dx = p2.x - p1.x, dy = p2.y - p1.y;
      double fx = p1.x - currentX, fy = p1.y - currentY;

      double a = dx * dx + dy * dy;
      double bq = 2 * (fx * dx + fy * dy);
      double c = (fx * fx + fy * fy) - lookaheadDist * lookaheadDist;
      double disc = bq * bq - 4 * a * c;
      if (disc < 0 || a < 1e-9) continue;

      disc = sqrt(disc);
      double t1 = (-bq - disc) / (2 * a);
      double t2 = (-bq + disc) / (2 * a);
      double t = (t2 >= 0 && t2 <= 1) ? t2 : ((t1 >= 0 && t1 <= 1) ? t1 : -1);
      if (t < 0) continue;

      goalX = p1.x + t * dx;
      goalY = p1.y + t * dy;
      targetSpeed = p1.speed + t * (p2.speed - p1.speed);
      lastFoundIndex = (size_t)i;
      break;
    }

    // Curvature toward the goal point in the robot's local frame.
    double absDx = goalX - currentX;
    double absDy = goalY - currentY;
    double localX = absDx * cos(currentTheta) - absDy * sin(currentTheta);
    double distToGoal = hypot(absDx, absDy);
    if (distToGoal < 1e-6) distToGoal = 1e-6;
    double curvature = (2.0 * localX) / (distToGoal * distToGoal);

    double leftSpeed  = targetSpeed * (2.0 + curvature * trackWidth) / 2.0;
    double rightSpeed = targetSpeed * (2.0 - curvature * trackWidth) / 2.0;

    double maxCalc = fmax(fabs(leftSpeed), fabs(rightSpeed));
    if (maxCalc > fabs(targetSpeed) && maxCalc > 1e-9) {
      leftSpeed  = leftSpeed / maxCalc * fabs(targetSpeed);
      rightSpeed = rightSpeed / maxCalc * fabs(targetSpeed);
    }

    if (mirrored()) {  // a virtual right turn is a real left turn
      double tmp = leftSpeed; leftSpeed = rightSpeed; rightSpeed = tmp;
    }

    drive_with_voltage(clamp(leftSpeed, -12.0, 12.0), clamp(rightSpeed, -12.0, 12.0));

    if (hypot(currentX - path.back().x, currentY - path.back().y) < exit_dist) break;
    task::sleep(10);
  }
  stop_drive(brake);
}

// ===========================================================================
// 2.5  Condition-based motions
// ===========================================================================
void drive_until(std::function<bool()> condition, float distance, float heading,
                 float max_voltage, float heading_max_voltage, float timeout_ms,
                 bool stop_when_done, PIDGains dgains, PIDGains hgains) {
  set_motion_label("drive_until");
  if (std::isnan(heading)) heading = (float)get_absolute_heading();
  else heading = mirror_heading(heading);

  // timeout = 0 disables the PID's own exits; we manage them here.
  PID drivePID(distance, dgains.kp, dgains.ki, dgains.kd, dgains.starti, 0, 0, 0);
  PID headingPID(0, hgains.kp, hgains.ki, hgains.kd, hgains.starti);

  float start_position = (get_leftdist() + get_rightdist()) / 2.0f;
  uint32_t startTime = vex::timer::system();

  while (!condition() && (int)(vex::timer::system() - startTime) < timeout_ms) {
    float traveled = (get_leftdist() + get_rightdist()) / 2.0f - start_position;
    float drive_error = distance - traveled;
    float heading_error = reduce_negative_180_to_180(heading - get_absolute_heading());

    float drive_output = clamp(drivePID.compute(drive_error), -max_voltage, max_voltage);
    float heading_output = clamp(headingPID.compute(heading_error),
                                 -heading_max_voltage, heading_max_voltage);
    apply_drive(drive_output, heading_output);
    task::sleep(10);
  }
  if (stop_when_done) stop_drive(brake);
}

void turn_until(std::function<bool()> condition, float angle, float max_voltage,
                float timeout_ms, bool stop_when_done, PIDGains gains) {
  set_motion_label("turn_until");
  angle = mirror_heading(angle);
  PID pid(reduce_negative_180_to_180(angle - get_absolute_heading()),
          gains.kp, gains.ki, gains.kd, gains.starti, 0, 0, 0);
  uint32_t startTime = vex::timer::system();

  while (!condition() && (int)(vex::timer::system() - startTime) < timeout_ms) {
    float error = reduce_negative_180_to_180(angle - get_absolute_heading());
    float output = clamp(pid.compute(error), -max_voltage, max_voltage);
    drive_with_voltage(output, -output);
    task::sleep(10);
  }
  if (stop_when_done) stop_drive(brake);
}

// ---------------------------------------------------------------------------
// Legacy wrapper
// ---------------------------------------------------------------------------
void turnPID(float setPoint, float tim, bool slow, float exitError, float exitTime) {
  PIDGains g = TURN_GAINS;
  if (slow) g.kp = 0.4f;
  turn_to_angle(setPoint, 12, tim, exitError, exitTime, false, g, TURN_KS);
}
