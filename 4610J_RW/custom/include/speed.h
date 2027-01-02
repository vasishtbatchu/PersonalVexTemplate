// ============================================================================
// custom/include/speed.h -- per-motion speed control on top of RW.
//
// Route Studio writes these calls for you; they are plain RW underneath.
//
// 1) SPEED CHANGES PART-WAY THROUGH A MOTION
//    RW takes max volts once, when a motion starts. To change it after the
//    robot has gone some distance/angle, the motion is split there:
//
//      speed::mark();                                 // start measuring
//      driveTo(30, 2000, false, 12);                  // first 30" at 12 V
//      driveTo(speed::to(48), 2000, true, 6);         // rest of the 48" at 6 V
//      speed::reset();
//
//    driveTo chains natively (exit = false keeps full power to the split).
//    Turns, swings, arcs and odometry moves are handed off instead:
//
//      speed::mark();
//      runAsync([] { turnToAngle(90, 1000, false, 12); });
//      speed::waitTurned(45);                         // 45 deg in...
//      speed::handoff();                              // ...end that piece
//      turnToAngle(90, 1000, true, 6);                // finish at 6 V
//      speed::reset();
//
//    Min volts is RW's min_output. RW only uses it while a motion chains
//    (exit = false), so it affects the pieces before a split, or a motion
//    that doesn't stop at its end.
//
// 2) SPEED PROFILE (acceleration / deceleration) FOR ONE MOTION
//      speed::slew(0.4, 0.6);      // volts per 10 ms up / down (24 = no limit)
//      driveTo(48, 2000);          // driveTo, curveCircle, moveToPoint, boomerang
//      speed::reset();
//
//      speed::accel(80);           // in/s^2 for driveProfiled / followPath
//      speed::turnAccel(400);      // deg/s^2 for turnProfiled
//
// speed::reset() puts every value back to what robot-config.cpp sets.
// ============================================================================
#pragma once
#include <initializer_list>

namespace speed {

// Progress since mark(): inches driven (path length) and degrees turned.
void mark();
double traveled();
double turned();

// Signed distance still left to reach `total_in` (measured from mark()).
// Use it for the later pieces of a split driveTo.
double to(double total_in);

// Block until the robot has driven / turned this far since mark(), or until
// no motion is running any more.
void waitTraveled(double distance_in);
void waitTurned(double angle_deg);

// End the running (async) motion so the next piece can take over.
void handoff();

// Chained moves (exit = false): with dir_change_start/end on (our config),
// RW's moveToPoint, boomerang and curveCircle slow down like a stop and then
// leave, which stutters. carry() turns both off and sets min_output, so the
// move keeps at least `volts` through its end and the next move starts at speed.
void carry(double volts);

// Smooth slow-down into a point, for picking up a standing pin/cup without
// knocking it over. Start a chained field::moveToPoint to (x, y) first, e.g.
//     speed::carry(12);
//     runAsync([] { field::moveToPoint(96, 48, 1, 2000, false, 12); });
//     speed::decelInto(96, 48, 1, 60, 2000);
// It waits until the robot is just far enough away to stop at `decel_in_s2`
// from the speed it has now, ends the moveToPoint, and finishes the move with
// RW's driveProfiled, which slows down evenly to 0 on the point (field frame).
void decelInto(double x, double y, int dir, double decel_in_s2,
               double time_limit_msec, bool exit = true);

// Drive to (x, y) (field frame) following YOUR speed curve: a list of
// {inches driven, in/s} points, straight lines between them. The robot steers
// at the point and tracks the curve with RW's feedforward wheel-speed control
// (driveWheelSpeeds), so decelerations are smooth, not voltage steps.
//   Last point 0 in/s -> it stops and holds on the point.
//   Last point > 0    -> it keeps that speed through the point and ends there,
//                        so the next motion starts while rolling.
// Works with runAsync / waitUntilTraveled / cancelMotion like any RW motion.
//   speed::curveTo(96, 48, 1, 2500, {{0, 0}, {8, 50}, {30, 50}, {40, 18}});
struct CurvePt { double in, ips; };
void curveTo(double x, double y, int dir, double time_limit_msec,
             std::initializer_list<CurvePt> curve);

// Per-motion settings. All of them are undone by reset().
void minVolts(double volts);                   // RW min_output
void slew(double accel_v, double decel_v);     // RW max_slew_* (fwd and rev)
void accel(double in_per_s2);                  // RW profile_max_accel
void turnAccel(double deg_per_s2);             // RW profile_turn_accel

// Back to the robot-config.cpp values.
void reset();

}  // namespace speed
