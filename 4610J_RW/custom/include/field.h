// ============================================================================
// custom/include/field.h -- our field coordinates on top of RW's odometry.
//
// OUR FRAME (use this in every auton):
//     (0, 0)     = bottom-left corner of the field
//     (144, 144) = far-right corner
//     X to the right, Y away from the driver station.
//     Heading 0 = facing +Y, clockwise positive (same as RW, nothing changes).
//
// RW's FRAME: origin at the field CENTER, walls at +/-70.25. RW needs that for
// its distance resets and MCL, so the odometry itself stays field-centered.
// The two frames only differ by a shift of 72 on each axis:
//     ours = RW + 72        RW = ours - 72
//
// The functions below take OUR coordinates, shift them, and call the RW
// function of the same name with exactly the same arguments. Nothing else is
// added. For any RW function that takes a position, call the field:: version:
//
//     field::setPose(85.5, 10.4, 180);
//     field::moveToPoint(93.5, 22, 1, 2000);
//     field::boomerang(84, 48, -1, -90, 0.3, 2500);
//
// !! A bare moveToPoint(...) / setPose(...) / x_pos / y_pos is in RW's CENTER
// !! frame. Mixing the two puts the robot 72" off. Use field:: for positions.
//
// Functions with no position in them (driveTo, turnToAngle, swing,
// curveCircle, driveProfiled, turnProfiled, runAsync, waitForMotion,
// waitUntilTraveled, waitUntilTurned, cancelMotion, resetPosition*) are the
// same in both frames -- call them directly.
// ============================================================================
#pragma once

#include <vector>
#include "path.h"

namespace field {

// Distance from a field corner to the center, in inches.
const double CENTER = 72.0;

// Convert between frames.
inline double toRwX(double x) { return x - CENTER; }
inline double toRwY(double y) { return y - CENTER; }
inline double fromRwX(double x) { return x + CENTER; }
inline double fromRwY(double y) { return y + CENTER; }

// Current pose in our frame.
double x();
double y();
double heading();       // 0..360, 0 = +Y, clockwise positive
double mclX();          // MCL's estimate, our frame (valid while MCL runs)
double mclY();

// RW functions, our frame in, RW frame out. Same arguments and defaults.
void setPose(double x, double y, double heading_deg);
void turnToPoint(double x, double y, int dir, double time_limit_msec);
void moveToPoint(double x, double y, int dir, double time_limit_msec,
                 bool exit = true, double max_output = 12, bool overturn = false);
void boomerang(double x, double y, int dir, double a, double dlead,
               double time_limit_msec, bool exit = true, double max_output = 12,
               bool overturn = false);
void waitUntilNear(double x, double y, double radius_in);

// Heading that points the robot's front (dir 1) or back (dir -1) at (x, y),
// within 180 deg of the current heading. RW has no swingToPoint, so a swing
// to a point is:  swing(field::angleTo(x, y, 1), 1, 1000);
double angleTo(double x, double y, int dir = 1);

// Path built from our-frame waypoints, ready for followPath() /
// followPathRamsete(). Waypoint speed fractions pass through unchanged.
Path pathFromPoints(const std::vector<Waypoint>& waypoints);

// Start RW's MCL once; later calls do nothing (RW's MCL cannot be stopped).
void startMclOnce();

}  // namespace field
