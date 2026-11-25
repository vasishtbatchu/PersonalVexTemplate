// ============================================================================
// tracking.h -- robot localization.
//
//  * Arc-based odometry supporting 5 tracker layouts (see TrackerSetup in
//    robot-config.h): zero-tracker, horizontal, vertical, horizontal+vertical,
//    horizontal + two vertical.
//  * Extended Kalman Filter (3-state x/y/theta with covariance) fusing wall
//    distance-sensor fixes into the odometry estimate.
//  * Monte Carlo Localization (particle filter) over the 4 wall sensors.
//  * One-shot smart distance resets (pick axes, sensors chosen automatically).
//  * AprilTag position resets through the AI Vision sensor (ENABLE_AI_VISION).
//
// All positions are REAL field coordinates (inches, 0..144). Mirroring for
// fieldInversion happens only at the user-facing set_position()/motion layer.
// ============================================================================
#pragma once

#include "robot-config.h"

struct Pose {
  double x;      // in
  double y;      // in
  double theta;  // rad, continuous (not wrapped), 0 = +Y, CW positive
};

enum class LocalizerMode {
  ODOM_ONLY,  // dead-reckoning only
  KALMAN,     // odometry prediction + EKF wall-sensor correction
  MCL,        // odometry prediction + particle-filter wall-sensor correction
};

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------
// Starts (or re-modes) the single background tracking task. Safe to call
// repeatedly; the task is created once and the mode switches live.
void tracking_start(LocalizerMode mode = LocalizerMode::KALMAN);
void tracking_stop();
LocalizerMode tracking_mode();
bool tracking_running();

// ---------------------------------------------------------------------------
// 1.1  Set Position -- x, y, heading and inversion state.
// Pass NAN for heading to keep the current one; pass -1 for inversion to keep
// the current one. When inversion is odd, x and heading are interpreted in
// the mirrored ("virtual") frame and converted to real coordinates, so the
// same auton file works from both sides of the field.
// ---------------------------------------------------------------------------
void set_position(double x, double y, double heading_deg = NAN, int inversion = -1);

// Internal/raw variant: real field coordinates, never mirrors, never touches
// the IMU. Used by the localizers and the distance/AprilTag resets.
void set_position_raw(double x, double y, bool update_x = true, bool update_y = true);

// ---------------------------------------------------------------------------
// Pose access
// ---------------------------------------------------------------------------
Pose get_pose();        // real field frame (thread safe snapshot)
Pose get_pose_local();  // mirrored into the auton's frame when fieldInversion is odd
double get_var_x();     // EKF variance, in^2 (drift estimate in ODOM_ONLY too)
double get_var_y();

// Legacy globals -- still updated every loop so old code and displays work.
extern double GlobalX, GlobalY, GlobalTheta;
extern double varX, varY;

// ---------------------------------------------------------------------------
// 1.4  Distance-sensor resets (vector math)
// ---------------------------------------------------------------------------
struct WallRayHit {
  int    wall;           // 0 = X=WALL_MIN_X, 1 = X=WALL_MAX_X, 2 = Y=WALL_MIN_Y, 3 = Y=WALL_MAX_Y
  double dist;           // in, expected beam length
  double incidence_deg;  // deg, beam angle away from the wall normal
};
// Casts a ray from (sx, sy) along field angle phi (rad) to the field walls.
bool raycast_field_walls(double sx, double sy, double phi, WallRayHit* out);

struct DistResetResult {
  bool   x_updated, y_updated;
  double new_x, new_y;
  int    x_sensor, y_sensor;  // DistSensorId used per axis, -1 if none
};
// Asks for which axes to reset; automatically chooses the best sensor(s) by
// checking, for every sensor: which wall its beam hits from the current
// estimate (field quadrant + robot heading), the max reliable distance, and
// the max incidence angle. Applies the result through set_position_raw().
DistResetResult distance_reset(bool resetX, bool resetY,
                               double max_dist = DIST_MAX_RELIABLE,
                               double max_incidence_deg = DIST_MAX_INCIDENCE,
                               double innovation_gate = 12.0);

// ---------------------------------------------------------------------------
// 1.5  AprilTag position reset (VEX AI Vision, Override 26-27)
// Returns true if a tag fix was applied. Compiled to a no-op stub unless
// ENABLE_AI_VISION is 1 in robot-config.h.
// ---------------------------------------------------------------------------
bool apriltag_reset();

// ---------------------------------------------------------------------------
// MCL introspection (used by the field view UI)
// ---------------------------------------------------------------------------
int  mcl_particle_count();
bool mcl_get_particle(int i, float* x, float* y);

// ---------------------------------------------------------------------------
// Legacy API kept so existing autons keep compiling.
// ---------------------------------------------------------------------------
void odom_reset_to(float x, float y, float heading_deg = NAN, int inversion = -1);
void startKalman(double x, double y, double heading_deg, int inversion = -1);
void stopKalman();          // drops back to ODOM_ONLY (tracking keeps running)
void smartResetKalman();    // = distance_reset(true, true)
