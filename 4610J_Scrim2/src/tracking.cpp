// ============================================================================
// tracking.cpp -- odometry, EKF, MCL, distance & AprilTag resets.
// See tracking.h for the public API and conventions.
// ============================================================================
#include "vex.h"
#include <cstdlib>

// ---------------------------------------------------------------------------
// Shared state
// ---------------------------------------------------------------------------
double GlobalX = 72.0, GlobalY = 72.0, GlobalTheta = 0.0;
double varX = 0.1, varY = 0.1;

static vex::mutex poseLock;
static vex::task* trackTask = nullptr;
static volatile bool taskAlive = false;
static LocalizerMode mode_ = LocalizerMode::MCL;

// EKF covariance (x, y, theta). Kept updated in every mode so the drift
// estimate is always available; measurement corrections only run in KALMAN.
static double P[3][3] = {{0.1, 0, 0}, {0, 0.1, 0}, {0, 0, 0.0005}};

// EKF tuning
static const double Q_XY_PER_IN   = 0.02;    // in^2 of variance per inch driven
static const double Q_XY_MIN      = 1e-6;    // in^2 per loop, floor
static const double P_THETA_CONST = 0.0005;  // rad^2, IMU-pinned heading variance
static const double SENSOR_GLANCE_STDDEV = 3.0;  // in, extra noise at bad angles

// Pending pose overwrite, applied atomically inside the tracking loop.
static bool  pendPose = false;
static bool  pendSetX = true, pendSetY = true;
static double pendX = 0, pendY = 0;

struct TrackerSnapshot {
  double l, r, h, v, v2;  // inches
  double imuRad;          // continuous rotation, radians
};

static void take_snapshot(TrackerSnapshot& s) {
  s.l = get_leftdist();
  s.r = get_rightdist();
  s.h = get_horiz_tracker_in();
  s.v = get_vert_tracker_in();
  s.v2 = get_vert_tracker2_in();
  s.imuRad = to_rad(get_rotation());
}

// ---------------------------------------------------------------------------
// Random helpers for MCL
// ---------------------------------------------------------------------------
static double frand() { return (double)rand() / (double)RAND_MAX; }

static double gauss_rand() {  // Box-Muller, one value per call
  static bool has_spare = false;
  static double spare = 0;
  if (has_spare) { has_spare = false; return spare; }
  double u, v, s;
  do {
    u = 2.0 * frand() - 1.0;
    v = 2.0 * frand() - 1.0;
    s = u * u + v * v;
  } while (s >= 1.0 || s == 0.0);
  s = sqrt(-2.0 * log(s) / s);
  spare = v * s;
  has_spare = true;
  return u * s;
}

// ---------------------------------------------------------------------------
// Wall raycasting -- shared by the EKF, MCL and the smart resets.
// Walls: 0: X=WALL_MIN_X   1: X=WALL_MAX_X   2: Y=WALL_MIN_Y   3: Y=WALL_MAX_Y
// ---------------------------------------------------------------------------
bool raycast_field_walls(double sx, double sy, double phi, WallRayHit* out) {
  double dx = sin(phi), dy = cos(phi);
  double bestT = 1e9;
  int bestWall = -1;
  const double SLACK = 6.0;  // allow hits slightly outside the square

  struct { int axis; double plane; double dir; } walls[4] = {
    {0, WALL_MIN_X, -1.0}, {0, WALL_MAX_X, 1.0},
    {1, WALL_MIN_Y, -1.0}, {1, WALL_MAX_Y, 1.0},
  };
  for (int w = 0; w < 4; w++) {
    double d_axis = (walls[w].axis == 0) ? dx : dy;
    double s_axis = (walls[w].axis == 0) ? sx : sy;
    if (fabs(d_axis) < 1e-9) continue;
    double t = (walls[w].plane - s_axis) / d_axis;
    if (t <= 0.0) continue;
    double ox = sx + t * dx, oy = sy + t * dy;  // hit point
    double other = (walls[w].axis == 0) ? oy : ox;
    if (other < -SLACK || other > FIELD_WIDTH + SLACK) continue;
    if (t < bestT) { bestT = t; bestWall = w; }
  }
  if (bestWall < 0) return false;

  double normalComp = (bestWall < 2) ? fabs(dx) : fabs(dy);
  normalComp = clamp(normalComp, 0.0, 1.0);
  out->wall = bestWall;
  out->dist = bestT;
  out->incidence_deg = to_deg(acos(normalComp));
  return true;
}

// Global position of a distance sensor + its beam angle for a robot at pose.
static void sensor_global(int s, double x, double y, double theta,
                          double* sx, double* sy, double* phi) {
  double mx = DIST_SENSOR_MOUNT[s].local_x;
  double my = DIST_SENSOR_MOUNT[s].local_y;
  // local (+x right, +y fwd) -> field, heading CW+ from +Y:
  *sx = x + mx * cos(theta) + my * sin(theta);
  *sy = y + my * cos(theta) - mx * sin(theta);
  *phi = theta + DIST_SENSOR_MOUNT[s].angle;
}

// One sensor's implied coordinate fix, using the vector math
//   wall_coord = sensor_axis_pos + reading * beam_axis_component
//   robot_axis = wall_coord - mount_axis_offset - reading * beam_axis_component
struct ImpliedFix {
  bool   valid;
  int    axis;       // 0 = fixes X, 1 = fixes Y
  double value;      // implied robot coordinate on that axis
  double expected;   // raycast-predicted reading from current estimate
  double reading;    // actual sensor reading
  double incidence;  // deg
  int    wall;
};

static ImpliedFix compute_wall_fix(int s, double x, double y, double theta,
                                   double maxDist, double maxIncidence) {
  ImpliedFix fix;
  fix.valid = false;
  fix.axis = -1; fix.value = 0; fix.expected = 0; fix.incidence = 0; fix.wall = -1;

  double d = get_dist_reading(s);
  fix.reading = d;
  if (d <= 0.5 || d > maxDist) return fix;   // 1.4.2.3 max reliable distance

  double sx, sy, phi;
  sensor_global(s, x, y, theta, &sx, &sy, &phi);

  WallRayHit hit;                            // 1.4.2.1 quadrant / wall choice
  if (!raycast_field_walls(sx, sy, phi, &hit)) return fix;
  if (hit.incidence_deg > maxIncidence) return fix;  // 1.4.2.4 angle tolerance

  double dx = sin(phi), dy = cos(phi);
  double wallPlane = (hit.wall == 0) ? WALL_MIN_X
                   : (hit.wall == 1) ? WALL_MAX_X
                   : (hit.wall == 2) ? WALL_MIN_Y : WALL_MAX_Y;

  if (hit.wall <= 1) {  // X wall: wallPlane = sensor_x + d*dx  (sensor_x = x + mount_x)
    double mount = sx - x;
    fix.axis = 0;
    fix.value = wallPlane - mount - d * dx;
  } else {              // Y wall
    double mount = sy - y;
    fix.axis = 1;
    fix.value = wallPlane - mount - d * dy;
  }
  fix.expected = hit.dist;
  fix.incidence = hit.incidence_deg;
  fix.wall = hit.wall;
  fix.valid = true;
  return fix;
}

// Measurement variance of an implied fix: projection of range noise onto the
// axis, plus extra uncertainty at glancing incidence.
static double fix_variance(const ImpliedFix& fix, double phi) {
  double axisComp = (fix.axis == 0) ? fabs(sin(phi)) : fabs(cos(phi));
  double sigma_d = DIST_SENSOR_STDDEV + 0.02 * fix.reading;
  double glance = 1.0 - axisComp;
  double sigma = sigma_d * axisComp + SENSOR_GLANCE_STDDEV * glance;
  return sigma * sigma;
}

// ---------------------------------------------------------------------------
// EKF helpers (3x3)
// ---------------------------------------------------------------------------
static void ekf_predict(double dFwd, double dLat, double thetaMid) {
  // Jacobian of the motion model wrt theta
  double J13 =  dFwd * cos(thetaMid) - dLat * sin(thetaMid);
  double J23 = -dFwd * sin(thetaMid) - dLat * cos(thetaMid);

  // P = F P F^T with F = [[1,0,J13],[0,1,J23],[0,0,1]]
  double p00 = P[0][0] + J13 * (P[2][0] + P[0][2]) + J13 * J13 * P[2][2];
  double p01 = P[0][1] + J13 * P[2][1] + J23 * P[0][2] + J13 * J23 * P[2][2];
  double p02 = P[0][2] + J13 * P[2][2];
  double p11 = P[1][1] + J23 * (P[2][1] + P[1][2]) + J23 * J23 * P[2][2];
  double p12 = P[1][2] + J23 * P[2][2];

  double travel = fabs(dFwd) + fabs(dLat);
  double q = Q_XY_MIN + Q_XY_PER_IN * travel;

  P[0][0] = p00 + q;  P[0][1] = p01;      P[0][2] = p02;
  P[1][0] = p01;      P[1][1] = p11 + q;  P[1][2] = p12;
  P[2][0] = p02;      P[2][1] = p12;      P[2][2] = P_THETA_CONST;
}

// Scalar measurement update on one axis (H = [1,0,0] or [0,1,0]).
static void ekf_update_axis(int axis, double z, double R) {
  double nu = z - (axis == 0 ? GlobalX : GlobalY);
  double S = P[axis][axis] + R;
  if (S <= 1e-9) return;
  if (nu * nu / S > 9.0) return;  // 3-sigma Mahalanobis gate (interference)

  double K0 = P[0][axis] / S;
  double K1 = P[1][axis] / S;

  GlobalX += K0 * nu;
  GlobalY += K1 * nu;

  // P = (I - K H) P for H selecting `axis` (theta stays pinned to the IMU,
  // so its row is only re-symmetrized, never corrected).
  double row0 = P[axis][0], row1 = P[axis][1], row2 = P[axis][2];
  P[0][0] -= K0 * row0;  P[0][1] -= K0 * row1;  P[0][2] -= K0 * row2;
  P[1][0] -= K1 * row0;  P[1][1] -= K1 * row1;  P[1][2] -= K1 * row2;
  P[2][0] = P[0][2];
  P[2][1] = P[1][2];
}

// ---------------------------------------------------------------------------
// MCL (particle filter)
// ---------------------------------------------------------------------------
static const int    MCL_N = 150;
static const double MCL_MOTION_NOISE = 0.15;  // sigma inches per inch driven
static const double MCL_MOTION_FLOOR = 0.01;  // sigma inches per loop
static const double MCL_SENSOR_SIGMA = 2.5;   // in
static const double MCL_UNIFORM_MIX  = 0.08;  // random-measurement mixture weight

struct Particle { float x, y, w; };
static Particle particles[MCL_N];
static bool mclSeeded = false;

static void mcl_seed(double x, double y, double spread) {
  for (int i = 0; i < MCL_N; i++) {
    particles[i].x = (float)(x + gauss_rand() * spread);
    particles[i].y = (float)(y + gauss_rand() * spread);
    particles[i].w = 1.0f / MCL_N;
  }
  mclSeeded = true;
}

static void mcl_motion_update(double gdx, double gdy) {
  double travel = fabs(gdx) + fabs(gdy);
  double sigma = MCL_MOTION_FLOOR + MCL_MOTION_NOISE * travel;
  for (int i = 0; i < MCL_N; i++) {
    particles[i].x += (float)(gdx + gauss_rand() * sigma);
    particles[i].y += (float)(gdy + gauss_rand() * sigma);
  }
}

static void mcl_sensor_update(double theta) {
  // Collect valid readings once
  int    ids[DIST_SENSOR_COUNT];
  double zs[DIST_SENSOR_COUNT];
  int nz = 0;
  for (int s = 0; s < DIST_SENSOR_COUNT; s++) {
    double d = get_dist_reading(s);
    if (d > 0.5 && d < DIST_MAX_RELIABLE) { ids[nz] = s; zs[nz] = d; nz++; }
  }
  if (nz == 0) return;

  double totalW = 0;
  for (int i = 0; i < MCL_N; i++) {
    double w = particles[i].w;
    for (int k = 0; k < nz; k++) {
      double sx, sy, phi;
      sensor_global(ids[k], particles[i].x, particles[i].y, theta, &sx, &sy, &phi);
      WallRayHit hit;
      double like = MCL_UNIFORM_MIX / FIELD_WIDTH;  // random-measurement floor
      if (raycast_field_walls(sx, sy, phi, &hit)) {
        double err = (zs[k] - hit.dist) / MCL_SENSOR_SIGMA;
        double e2 = -0.5 * err * err;
        if (e2 > -30.0) like += (1.0 - MCL_UNIFORM_MIX) * exp(e2);
      }
      w *= like;
    }
    particles[i].w = (float)w;
    totalW += w;
  }
  if (totalW <= 1e-30) {  // filter diverged; reseed around current estimate
    mcl_seed(GlobalX, GlobalY, 8.0);
    return;
  }

  // Normalize + effective sample size
  double sumSq = 0;
  for (int i = 0; i < MCL_N; i++) {
    particles[i].w = (float)(particles[i].w / totalW);
    sumSq += (double)particles[i].w * particles[i].w;
  }
  double nEff = 1.0 / sumSq;

  // Publish weighted mean
  double mx = 0, my = 0;
  for (int i = 0; i < MCL_N; i++) {
    mx += (double)particles[i].w * particles[i].x;
    my += (double)particles[i].w * particles[i].y;
  }
  GlobalX = mx;
  GlobalY = my;

  // Systematic (low variance) resampling
  if (nEff < MCL_N / 2.0) {
    static Particle fresh[MCL_N];
    double step = 1.0 / MCL_N;
    double r = frand() * step;
    double c = particles[0].w;
    int idx = 0;
    for (int i = 0; i < MCL_N; i++) {
      double u = r + i * step;
      while (u > c && idx < MCL_N - 1) { idx++; c += particles[idx].w; }
      fresh[i] = particles[idx];
      fresh[i].w = (float)step;
    }
    for (int i = 0; i < MCL_N; i++) particles[i] = fresh[i];
  }
}

int mcl_particle_count() { return (mode_ == LocalizerMode::MCL && mclSeeded) ? MCL_N : 0; }

bool mcl_get_particle(int i, float* x, float* y) {
  if (i < 0 || i >= MCL_N || !mclSeeded) return false;
  *x = particles[i].x;
  *y = particles[i].y;
  return true;
}

// ---------------------------------------------------------------------------
// 1.2  Arc-based odometry core -- one loop iteration.
// Returns the applied global deltas so the localizers can reuse them.
// ---------------------------------------------------------------------------
static TrackerSnapshot prevSnap;

static void odom_step(const TrackerSnapshot& now, double* gdxOut, double* gdyOut) {
  double dL = now.l - prevSnap.l;
  double dR = now.r - prevSnap.r;
  double dH = now.h - prevSnap.h;
  double dV = now.v - prevSnap.v;
  double dV2 = now.v2 - prevSnap.v2;

  // -- heading delta ---------------------------------------------------------
  double dTheta;
  if (ODOM_SETUP == TrackerSetup::HORIZONTAL_TWO_VERTICAL && USE_WHEEL_HEADING) {
    double span = VERT_TRACKER2_RIGHT_OFFSET - VERT_TRACKER_RIGHT_OFFSET;
    dTheta = (fabs(span) > 1e-6) ? (dV - dV2) / span : 0.0;
  } else {
    dTheta = now.imuRad - prevSnap.imuRad;
  }

  // -- local forward / lateral chords (arc model) -----------------------------
  // For a forward wheel at signed rightward offset d:   center = ds + d*dTheta
  // For the horizontal wheel at signed forward offset e: center = dh - e*dTheta
  // Chord length of an arc of angle dTheta: 2 sin(dTheta/2) * (center/dTheta)
  double dFwd, dLat;
  bool straight = fabs(dTheta) < 1e-9;
  double chord = straight ? 1.0 : 2.0 * sin(dTheta / 2.0) / dTheta;

  switch (ODOM_SETUP) {
    case TrackerSetup::ZERO_TRACKER:
    case TrackerSetup::HORIZONTAL_ONLY: {
      double centerL = dL + (-WHEEL_BASE / 2.0) * dTheta;
      double centerR = dR + ( WHEEL_BASE / 2.0) * dTheta;
      dFwd = chord * (centerL + centerR) / 2.0;
      dLat = (ODOM_SETUP == TrackerSetup::HORIZONTAL_ONLY)
                 ? chord * (dH - HORIZ_TRACKER_FWD_OFFSET * dTheta)
                 : 0.0;
      break;
    }
    case TrackerSetup::VERTICAL_ONLY: {
      dFwd = chord * (dV + VERT_TRACKER_RIGHT_OFFSET * dTheta);
      dLat = 0.0;
      break;
    }
    case TrackerSetup::HORIZONTAL_VERTICAL: {
      dFwd = chord * (dV + VERT_TRACKER_RIGHT_OFFSET * dTheta);
      dLat = chord * (dH - HORIZ_TRACKER_FWD_OFFSET * dTheta);
      break;
    }
    case TrackerSetup::HORIZONTAL_TWO_VERTICAL:
    default: {
      double c1 = dV + VERT_TRACKER_RIGHT_OFFSET * dTheta;
      double c2 = dV2 + VERT_TRACKER2_RIGHT_OFFSET * dTheta;
      dFwd = chord * (c1 + c2) / 2.0;
      dLat = chord * (dH - HORIZ_TRACKER_FWD_OFFSET * dTheta);
      break;
    }
  }

  // -- rotate the local chord into the field frame at the midpoint heading ----
  double thetaMid = GlobalTheta + dTheta / 2.0;
  double gdx = dFwd * sin(thetaMid) + dLat * cos(thetaMid);
  double gdy = dFwd * cos(thetaMid) - dLat * sin(thetaMid);

  ekf_predict(dFwd, dLat, thetaMid);

  GlobalX += gdx;
  GlobalY += gdy;
  if (ODOM_SETUP == TrackerSetup::HORIZONTAL_TWO_VERTICAL && USE_WHEEL_HEADING) {
    GlobalTheta += dTheta;
  } else {
    GlobalTheta = now.imuRad;  // trust the IMU absolutely for heading
  }

  *gdxOut = gdx;
  *gdyOut = gdy;
}

// ---------------------------------------------------------------------------
// The tracking task
// ---------------------------------------------------------------------------
static int tracking_task_fn() {
  poseLock.lock();
  take_snapshot(prevSnap);
  GlobalTheta = prevSnap.imuRad;
  poseLock.unlock();

  int loopCount = 0;
  while (taskAlive) {
    poseLock.lock();

    if (pendPose) {
      if (pendSetX) GlobalX = pendX;
      if (pendSetY) GlobalY = pendY;
      take_snapshot(prevSnap);  // rebase so the jump isn't integrated
      GlobalTheta = prevSnap.imuRad;
      if (pendSetX) { P[0][0] = 0.1; P[0][1] = P[1][0] = P[0][2] = P[2][0] = 0; }
      if (pendSetY) { P[1][1] = 0.1; P[1][0] = P[0][1] = P[1][2] = P[2][1] = 0; }
      if (mode_ == LocalizerMode::MCL) mcl_seed(GlobalX, GlobalY, 2.0);
      pendPose = false;
    }

    TrackerSnapshot now;
    take_snapshot(now);

    double gdx = 0, gdy = 0;
    odom_step(now, &gdx, &gdy);
    prevSnap = now;

    if (mode_ == LocalizerMode::KALMAN) {
      // Distance sensors refresh ~30 ms; run corrections at 25 Hz.
      if (loopCount % 4 == 0) {
        for (int s = 0; s < DIST_SENSOR_COUNT; s++) {
          ImpliedFix fix = compute_wall_fix(s, GlobalX, GlobalY, GlobalTheta,
                                            DIST_MAX_RELIABLE, DIST_MAX_INCIDENCE);
          if (!fix.valid) continue;
          if (fabs(fix.reading - fix.expected) > DIST_INNOVATION_GATE) continue;
          double phi = GlobalTheta + DIST_SENSOR_MOUNT[s].angle;
          ekf_update_axis(fix.axis, fix.value, fix_variance(fix, phi));
        }
      }
    } else if (mode_ == LocalizerMode::MCL) {
      if (!mclSeeded) mcl_seed(GlobalX, GlobalY, 4.0);
      mcl_motion_update(gdx, gdy);
      if (loopCount % 5 == 0) mcl_sensor_update(GlobalTheta);
    }

    varX = P[0][0];
    varY = P[1][1];

    poseLock.unlock();
    loopCount++;
    vex::task::sleep(10);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------
void tracking_start(LocalizerMode mode) {
  poseLock.lock();
  mode_ = mode;
  if (mode == LocalizerMode::MCL && !mclSeeded) mcl_seed(GlobalX, GlobalY, 4.0);
  poseLock.unlock();
  if (trackTask == nullptr) {
    taskAlive = true;
    trackTask = new vex::task(tracking_task_fn);
  }
}

void tracking_stop() {
  if (trackTask != nullptr) {
    taskAlive = false;
    vex::task::sleep(30);  // let the loop exit cleanly (holds no lock while asleep)
    trackTask->stop();
    delete trackTask;
    trackTask = nullptr;
  }
}

LocalizerMode tracking_mode() { return mode_; }
bool tracking_running() { return trackTask != nullptr; }

// ---------------------------------------------------------------------------
// Set position
// ---------------------------------------------------------------------------
void set_position(double x, double y, double heading_deg, int inversion) {
  poseLock.lock();
  if (inversion >= 0) fieldInversion = inversion;
  bool mirrored = (fieldInversion % 2 == 1);

  if (mirrored) x = FIELD_WIDTH - x;

  if (!std::isnan(heading_deg)) {
    if (mirrored) heading_deg = 360.0 - heading_deg;
    Inertial.setRotation(heading_deg * INERTIAL_SCALE * INERTIAL_ORIENTATION, deg);
    GlobalTheta = to_rad(heading_deg);
  }

  pendX = x; pendY = y;
  pendSetX = pendSetY = true;
  pendPose = true;

  // Apply immediately too, so a motion started right after sees the new pose
  // even if the tracking task hasn't ticked yet (or isn't running).
  GlobalX = x;
  GlobalY = y;
  poseLock.unlock();
}

void set_position_raw(double x, double y, bool update_x, bool update_y) {
  poseLock.lock();
  pendX = x; pendY = y;
  pendSetX = update_x;
  pendSetY = update_y;
  pendPose = true;
  if (update_x) GlobalX = x;
  if (update_y) GlobalY = y;
  poseLock.unlock();
}

Pose get_pose() {
  poseLock.lock();
  Pose p = {GlobalX, GlobalY, GlobalTheta};
  poseLock.unlock();
  return p;
}

Pose get_pose_local() {
  Pose p = get_pose();
  if (fieldInversion % 2 == 1) {
    p.x = FIELD_WIDTH - p.x;
    p.theta = -p.theta;
  }
  return p;
}

double get_var_x() { return varX; }
double get_var_y() { return varY; }

// ---------------------------------------------------------------------------
// 1.4  Smart distance reset
// ---------------------------------------------------------------------------
DistResetResult distance_reset(bool resetX, bool resetY, double max_dist,
                               double max_incidence_deg, double innovation_gate) {
  DistResetResult res;
  res.x_updated = res.y_updated = false;
  res.new_x = res.new_y = 0;
  res.x_sensor = res.y_sensor = -1;

  Pose pose = get_pose();
  double bestQuality[2] = {1e9, 1e9};
  double bestValue[2] = {0, 0};
  int bestSensor[2] = {-1, -1};

  for (int s = 0; s < DIST_SENSOR_COUNT; s++) {
    ImpliedFix fix = compute_wall_fix(s, pose.x, pose.y, pose.theta,
                                      max_dist, max_incidence_deg);
    if (!fix.valid) continue;
    // Sanity gate: measured length should roughly match what the estimate
    // predicts, otherwise the beam is probably hitting a robot or game object.
    if (fabs(fix.reading - fix.expected) > innovation_gate) continue;

    // Prefer close + perpendicular readings.
    double quality = fix.reading + fix.incidence * 1.0;
    if (quality < bestQuality[fix.axis]) {
      bestQuality[fix.axis] = quality;
      bestValue[fix.axis] = fix.value;
      bestSensor[fix.axis] = s;
    }
  }

  bool doX = resetX && bestSensor[0] >= 0;
  bool doY = resetY && bestSensor[1] >= 0;
  if (doX || doY) {
    set_position_raw(doX ? bestValue[0] : pose.x,
                     doY ? bestValue[1] : pose.y, doX, doY);  // 1.4.3
  }
  res.x_updated = doX;
  res.y_updated = doY;
  res.new_x = doX ? bestValue[0] : pose.x;
  res.new_y = doY ? bestValue[1] : pose.y;
  res.x_sensor = bestSensor[0];
  res.y_sensor = bestSensor[1];
  return res;
}

// ---------------------------------------------------------------------------
// 1.5  AprilTag reset via AI Vision
// ---------------------------------------------------------------------------
#if ENABLE_AI_VISION
bool apriltag_reset() {
  AIVision.takeSnapshot(aivision::ALL_TAGS);
  if (AIVision.objectCount <= 0) return false;

  // Use the largest (closest) tag with a known field position.
  int best = -1;
  for (int i = 0; i < AIVision.objectCount && i < aivision::MAX_OBJECTS; i++) {
    const FieldTag* known = nullptr;
    for (int k = 0; k < FIELD_TAG_COUNT; k++)
      if (FIELD_TAGS[k].id == AIVision.objects[i].id) known = &FIELD_TAGS[k];
    if (known == nullptr || AIVision.objects[i].width <= 2) continue;
    if (best < 0 || AIVision.objects[i].width > AIVision.objects[best].width) best = i;
  }
  if (best < 0) return false;

  const aivision::object& obj = AIVision.objects[best];
  const FieldTag* tag = nullptr;
  for (int k = 0; k < FIELD_TAG_COUNT; k++)
    if (FIELD_TAGS[k].id == obj.id) tag = &FIELD_TAGS[k];
  if (tag == nullptr) return false;

  // Pinhole model: range from apparent size, bearing from horizontal offset.
  double range = (AIV_TAG_SIZE * AIV_FOCAL_PX) / (double)obj.width;
  if (range > AIV_MAX_TAG_RANGE) return false;
  double bearing = atan(((double)obj.centerX - AIV_IMG_CENTER) / AIV_FOCAL_PX);

  Pose pose = get_pose();
  double phi = pose.theta + AIV_MOUNT.angle + bearing;

  // Camera position = tag position - range * beam direction
  double camX = tag->x - range * sin(phi);
  double camY = tag->y - range * cos(phi);

  // Robot center = camera position - rotated camera mount offset
  double mx = AIV_MOUNT.local_x, my = AIV_MOUNT.local_y;
  double robotX = camX - (mx * cos(pose.theta) + my * sin(pose.theta));
  double robotY = camY - (my * cos(pose.theta) - mx * sin(pose.theta));

  if (robotX < -6 || robotX > FIELD_WIDTH + 6 ||
      robotY < -6 || robotY > FIELD_WIDTH + 6) return false;

  set_position_raw(robotX, robotY);
  return true;
}
#else
bool apriltag_reset() { return false; }
#endif

// ---------------------------------------------------------------------------
// Legacy wrappers
// ---------------------------------------------------------------------------
void odom_reset_to(float x, float y, float heading_deg, int inversion) {
  if (!tracking_running()) tracking_start(mode_);
  set_position(x, y, heading_deg, inversion);
}

void startKalman(double x, double y, double heading_deg, int inversion) {
  set_position(x, y, heading_deg, inversion);
  tracking_start(LocalizerMode::KALMAN);
}

void stopKalman() {
  poseLock.lock();
  mode_ = LocalizerMode::ODOM_ONLY;
  poseLock.unlock();
}

void smartResetKalman() { distance_reset(true, true); }
