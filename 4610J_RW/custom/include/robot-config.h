// ============================================================================
// custom/include/robot-config.h -- 4610J device list + RW settings.
//
// RW-Template rules this file follows:
//   * Everything we write lives in custom/. RW's updater replaces every file
//     outside custom/, so never edit src/ or include/ at the project root.
//   * The device NAMES Brain, controller_1, left_chassis, right_chassis,
//     inertial_sensor, horizontal_tracker, vertical_tracker, front_sensor,
//     left_sensor, right_sensor and back_sensor are used by RW itself.
//     Do not rename them. Our old names (Controller1, DriveL, Inertial, ...)
//     are gone; use the RW names everywhere.
// ============================================================================
#pragma once

using namespace vex;

extern brain Brain;

// ---------------------------------------------------------------------------
// RW-required devices
// ---------------------------------------------------------------------------
extern controller controller_1;

// Drive: LF/LB are 11W (6:1), LC is the 5.5W (18:1); same on the right.
// RW reads drive distance from the FIRST motor in each group, so LF / RF are
// listed first and wheel_distance_in is set for their 6:1 gearing.
extern motor LF, LC, LB;
extern motor RF, RC, RB;
extern motor_group left_chassis;
extern motor_group right_chassis;

extern inertial inertial_sensor;
extern rotation horizontal_tracker;   // wheel rolls left/right
extern rotation vertical_tracker;     // wheel rolls forward/back

// Wall-facing lidars (RW distance resets + MCL)
extern distance front_sensor;
extern distance left_sensor;
extern distance right_sensor;
extern distance back_sensor;

// ---------------------------------------------------------------------------
// 4610J mechanisms
// ---------------------------------------------------------------------------
extern motor Intake;

// LCascade drives through a one-way ratchet shared with the active toggler:
// reverse (negative volts) helps RAISE the lift, forward slips the ratchet and
// spins the toggler. It is a standalone motor, deliberately NOT in CascadeLift.
extern motor LCascade;

// The three un-ratcheted cascade motors: safe in either direction, and the
// only motors the lowering path uses.
extern motor L2Cascade, RCascade, RMiniCascade;
extern motor_group CascadeLift;

extern motor BackToggle;

// Stack-facing lidar on the claw. Never used for localization.
extern distance ClawDistance;

// Pneumatics: only the two claw solenoids remain on the robot.
extern digital_out ClawOpen;
extern digital_out ClawClose;

// Bumper that cycles the selected auton (brain-screen fallback).
extern limit AutonButton;

// ---------------------------------------------------------------------------
// RW settings (defined in custom/src/robot-config.cpp)
// ---------------------------------------------------------------------------
extern double distance_between_wheels;
extern double wheel_distance_in;
extern double distance_kp, distance_ki, distance_kd;
extern double turn_kp, turn_ki, turn_kd;
extern double heading_correction_kp, heading_correction_ki, heading_correction_kd;

extern bool using_horizontal_tracker;
extern bool using_vertical_tracker;
extern double horizontal_tracker_dist_from_center;
extern double vertical_tracker_dist_from_center;
extern double horizontal_tracker_diameter;
extern double vertical_tracker_diameter;

extern double front_sensor_offsetX;
extern double front_sensor_offsetY;
extern double left_sensor_offsetX;
extern double left_sensor_offsetY;
extern double right_sensor_offsetX;
extern double right_sensor_offsetY;
extern double back_sensor_offsetX;
extern double back_sensor_offsetY;

extern bool heading_correction;
extern bool dir_change_start;
extern bool dir_change_end;
extern double min_output;
extern double max_slew_accel_fwd;
extern double max_slew_decel_fwd;
extern double max_slew_accel_rev;
extern double max_slew_decel_rev;
extern double chase_power;

extern double imu_scale;
extern double stall_exit_msec;
extern double distance_reset_max_angle;
extern double distance_reset_max_jump;
extern double distance_reset_corner_margin;
extern int mcl_particles;
extern double mcl_max_range;
extern double distance_sensor_delay_msec;
extern double distance_sensor_scale;
extern double drive_kS, drive_kV, drive_kA, drive_motor_rpm;
extern double profile_max_speed, profile_max_accel, profile_turn_speed, profile_turn_accel;
extern double path_lookahead, path_max_lateral_accel;
extern double driver_curve;
extern double driver_deadband;

// ---------------------------------------------------------------------------
// 4610J settings
// ---------------------------------------------------------------------------
// Start MCL (distance-sensor drift correction) in pre-auton. Needs every auton
// to begin with field::setPose() at the real starting position.
extern bool use_mcl;

// Alliance colour picked on the brain screen (for colour-sort logic later).
enum class Alliance { RED, BLUE };
extern Alliance alliance;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * This should be called at the start of your int main function.
 */
void vexcodeInit(void);
