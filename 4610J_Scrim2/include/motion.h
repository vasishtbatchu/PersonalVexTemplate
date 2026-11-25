// ============================================================================
// motion.h -- every function that moves the drivetrain.
//
//  2.1  PID motions ..... drive(), turn_to_angle(), swing_to_angle()
//  2.2  Odometry motions  drive_to_point(), drive_to_pose(), turn_to_point(),
//                         swing_to_point()
//  2.3  Trajectories .... drive_line() (linear bezier), cubic_to_pose()
//                         (cubic bezier), follow_trajectory() core
//  2.4  Pure pursuit .... pure_pursuit()
//  2.5  Condition-based . drive_until(), turn_until()
//
// Shared parameter conventions:
//   * Voltages are in volts (12 = full power). max voltage caps output,
//     min voltage keeps momentum for chained motions.
//   * timeout_ms is the hard time limit for the motion.
//   * chained = true -> the motion exits early (crossing the target line /
//     inside settle range) and does NOT brake, so the next motion blends in.
//   * All targets are given in the auton's own frame; when fieldInversion is
//     odd, X coordinates and headings are mirrored automatically.
// ============================================================================
#pragma once

#include "robot-config.h"
#include "tracking.h"
#include <functional>
#include <vector>

// ---------------------------------------------------------------------------
// Tunable defaults (defined in motion.cpp -- tune them there or override per
// call through the trailing parameters).
// ---------------------------------------------------------------------------
struct PIDGains {
  float kp;
  float ki;
  float kd;
  float starti;  // integral only accumulates once |error| < starti
};

// ---------------------------------------------------------------------------
// Auton telemetry. Every motion stamps its name here on entry, so the
// controller screen can show what is running during autonomous.
// ---------------------------------------------------------------------------
void        set_motion_label(const char* name);
const char* motion_label();

extern PIDGains DRIVE_GAINS;    // straight-line distance control
extern PIDGains HEADING_GAINS;  // heading hold while driving
extern PIDGains TURN_GAINS;     // in-place turns
extern PIDGains SWING_GAINS;    // one-sided turns
extern float    TURN_KS;        // static-friction feedforward volts for turns

// ===========================================================================
// 2.1  PID motions
// ===========================================================================

// Drives `distance` inches (negative = backward) while holding `heading`.
// Pass NAN (default) for heading to hold whatever heading the robot has.
void drive(float distance,
           float heading = NAN,
           float drive_max_voltage = 10,
           float heading_max_voltage = 6,
           float timeout_ms = 3000,
           float settle_error = 1,
           float settle_time = 150,
           bool  chained = false,
           float min_voltage = 0,
           PIDGains dgains = DRIVE_GAINS,
           PIDGains hgains = HEADING_GAINS);

// In-place turn to an absolute field heading (degrees).
void turn_to_angle(float angle,
                   float max_voltage = 12,
                   float timeout_ms = 2000,
                   float settle_error = 1.5,
                   float settle_time = 100,
                   bool  chained = false,
                   PIDGains gains = TURN_GAINS,
                   float kS = TURN_KS);

// One-sided ("swing") turn: the `side` given is the side that MOVES, the other
// side holds. Output sign is automatic, so swings work forward and backward.
enum class SwingSide { LEFT, RIGHT };
void swing_to_angle(float angle,
                    SwingSide side,
                    float max_voltage = 12,
                    float timeout_ms = 2000,
                    float settle_error = 2,
                    float settle_time = 100,
                    bool  chained = false,
                    PIDGains gains = SWING_GAINS);

// ===========================================================================
// 2.2  Odometry motions
// ===========================================================================

// Drives to a field point. Automatically reverses if the point is behind the
// robot. Exits early once the robot crosses the line through the target
// perpendicular to the approach, which makes chaining natural.
void drive_to_point(float X, float Y,
                    float drive_min_voltage,
                    float drive_max_voltage,
                    float heading_max_voltage,
                    float settle_error = 1,
                    float settle_time = 50,
                    float timeout_ms = 3000,
                    bool  chained = false,
                    PIDGains dgains = DRIVE_GAINS,
                    PIDGains hgains = HEADING_GAINS);
void drive_to_point(float X, float Y);  // sane-default convenience overload

// Boomerang controller: arrives at (X, Y) facing `angle`. `lead` (0..1) sets
// how wide the approach arc is, `setback` how far the carrot sits behind the
// target along the final heading.
void drive_to_pose(float X, float Y, float angle,
                   float lead = 0.5,
                   float setback = 6,
                   float drive_min_voltage = 0,
                   float drive_max_voltage = 12,
                   float heading_max_voltage = 12,
                   float settle_error = 1,
                   float settle_time = 50,
                   float timeout_ms = 3000,
                   bool  chained = false,
                   PIDGains dgains = DRIVE_GAINS,
                   PIDGains hgains = HEADING_GAINS);

// In-place turn to face a field point (reverse = true faces the back at it).
void turn_to_point(float X, float Y,
                   bool  reverse = false,
                   float max_voltage = 12,
                   float timeout_ms = 2000,
                   float settle_error = 1.5,
                   float settle_time = 100,
                   bool  chained = false,
                   PIDGains gains = TURN_GAINS,
                   float kS = TURN_KS);

// Swing turn to face a field point.
void swing_to_point(float X, float Y,
                    SwingSide side,
                    bool  reverse = false,
                    float max_voltage = 12,
                    float timeout_ms = 2000,
                    float settle_error = 2,
                    float settle_time = 100,
                    bool  chained = false,
                    PIDGains gains = SWING_GAINS);

// ===========================================================================
// 2.3  Trajectory follower (bezier based)
// ===========================================================================
struct Bezier {
  double x0, y0;  // start
  double x1, y1;  // control 1
  double x2, y2;  // control 2
  double x3, y3;  // end
};

// 2.3.1.1  Line calculator: linear bezier between two points.
Bezier make_linear_bezier(double startX, double startY, double targetX, double targetY);
// 2.3.2.1  Cubic calculator: control points projected `startControl` inches
// out of the start heading and `endControl` inches behind the end heading.
Bezier make_cubic_bezier(double startX, double startY, double startThetaRad, double startControl,
                         double targetX, double targetY, double endThetaRad, double endControl);

double bezier_x(const Bezier& b, double t);
double bezier_y(const Bezier& b, double t);
double bezier_length(const Bezier& b);

// Core follower used by drive_line()/cubic_to_pose(). Takes REAL field
// coordinates (mirroring already applied by the callers).
void follow_trajectory(const Bezier& path,
                       directionType dir,
                       bool  chained,
                       float lookahead,
                       float max_voltage,
                       float min_voltage,
                       float timeout_ms,
                       float settle_error,
                       float settle_time,
                       PIDGains dgains,
                       PIDGains hgains);

// 2.3.1  Straight-line trajectory from the current pose to (X, Y).
void drive_line(float X, float Y,
                directionType dir = fwd,
                bool  chained = false,
                float lookahead = 4,
                float max_voltage = 12,
                float min_voltage = 0,
                float timeout_ms = 4000,
                float settle_error = 1,
                float settle_time = 50,
                PIDGains dgains = DRIVE_GAINS,
                PIDGains hgains = HEADING_GAINS);

// 2.3.2  Cubic bezier from the current pose to a target pose. Signature kept
// compatible with the old template (individual gain floats at the end).
void cubic_to_pose(vex::directionType direction,
                   float TargetX, float TargetY, float TargetHeading,
                   bool  chained,
                   float StartBehavior = 3,
                   float EndBehavior = 3,
                   float LookAheadDist = 1,
                   float MaxVoltage = 12,
                   float MinVoltage = 0,
                   float timeout = 10000,
                   float settleError = .1,
                   float settleTime = 50,
                   float driveKP = 1.2, float driveKI = 0, float driveKD = 10, float driveStartI = 0,
                   float headingKP = 0.1, float headingKI = 0, float headingKD = .1, float headingStartI = 0);

// ===========================================================================
// 2.4  Pure pursuit
// ===========================================================================
struct PathPoint {
  double x;
  double y;
  double speed;  // volts commanded at this waypoint
};

void pure_pursuit(const std::vector<PathPoint>& path,
                  double lookaheadDist,
                  double trackWidth = WHEEL_BASE,
                  int    timeout_ms = 5000,
                  double exit_dist = 3.0);

// ===========================================================================
// 2.5  Condition-based motions -- PID toward a target but the ONLY exits are
// the condition becoming true or the timeout. If the target is reached early
// the robot holds station on it until the condition fires. Great for "drive
// into the matchloader until the intake sees a ball" style moves.
// ===========================================================================
void drive_until(std::function<bool()> condition,
                 float distance,
                 float heading = NAN,
                 float max_voltage = 10,
                 float heading_max_voltage = 6,
                 float timeout_ms = 5000,
                 bool  stop_when_done = true,
                 PIDGains dgains = DRIVE_GAINS,
                 PIDGains hgains = HEADING_GAINS);

void turn_until(std::function<bool()> condition,
                float angle,
                float max_voltage = 12,
                float timeout_ms = 5000,
                bool  stop_when_done = true,
                PIDGains gains = TURN_GAINS);

// ---------------------------------------------------------------------------
// Legacy wrapper kept so existing autons compile unchanged.
// ---------------------------------------------------------------------------
void turnPID(float setPoint, float tim, bool slow = false,
             float exitError = 1.5, float exitTime = 20);
