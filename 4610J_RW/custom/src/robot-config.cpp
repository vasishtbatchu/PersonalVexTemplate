// ============================================================================
// custom/src/robot-config.cpp -- 4610J devices + every RW tunable.
// ============================================================================
#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

brain Brain;
controller controller_1 = controller(primary);

// ---------------------------------------------------------------------------
// Drivetrain. Ports, cartridges and reversals copied from 4610J_WPI.
//
// !! PORT CONFLICT carried over from 4610J_WPI: LC and RC are BOTH on PORT7.
// !! Two motors cannot share a port, so one side is missing a motor until
// !! this is fixed. Set the real port for one of them.
//
// RW reads drive distance from the FIRST motor in each group, so the 6:1 motor
// LF / RF goes first. LC / RC are the 18:1 (5.5W) motors; RW only sends them
// voltage, so their different cartridge does not matter here.
// Check: driveChassis(6, 6) must roll the robot FORWARD.
// ---------------------------------------------------------------------------
motor LF = motor(PORT14, ratio6_1,  true);
motor LC = motor(PORT7,  ratio18_1, true);
motor LB = motor(PORT12, ratio6_1,  true);
motor_group left_chassis = motor_group(LF, LC, LB);

motor RF = motor(PORT17, ratio6_1,  false);
motor RC = motor(PORT7,  ratio18_1, false);   // !! same port as LC, see above
motor RB = motor(PORT19, ratio6_1,  false);
motor_group right_chassis = motor_group(RF, RC, RB);

inertial inertial_sensor = inertial(PORT15);

// Tracking wheels: rotation(port, reversed)
rotation vertical_tracker   = rotation(PORT16, false);
rotation horizontal_tracker = rotation(PORT5,  true);

// Wall-facing lidars, mapped from the old names:
//   FrontDistance -> front_sensor, BackDistance -> back_sensor,
//   RightDistance -> right_sensor, LeftDistance -> left_sensor
// !! PORT CONFLICT carried over from 4610J_WPI: front_sensor and RCascade are
// !! both on PORT20. Fix whichever one is wrong.
distance front_sensor = distance(PORT20);
distance back_sensor  = distance(PORT9);
distance right_sensor = distance(PORT8);
distance left_sensor  = distance(PORT4);

// ---------------------------------------------------------------------------
// Mechanisms
// ---------------------------------------------------------------------------
motor Intake       = motor(PORT1,  ratio6_1,  false);
motor LCascade     = motor(PORT11, ratio18_1, false);  // ratcheted, standalone
motor L2Cascade    = motor(PORT6,  ratio18_1, true);
motor RMiniCascade = motor(PORT10, ratio18_1, false);
motor RCascade     = motor(PORT20, ratio18_1, true);   // !! shares PORT20, see above
motor BackToggle   = motor(PORT21, ratio18_1, true);

// LCascade stays OUT of this group: driving it downwards slips the ratchet and
// spins the toggler, and once it slips its encoder stops tracking the lift.
motor_group CascadeLift = motor_group(L2Cascade, RCascade, RMiniCascade);

distance ClawDistance = distance(PORT3);

// Pneumatics -- every other solenoid has been removed from the robot.
digital_out ClawClose = digital_out(Brain.ThreeWirePort.A);
digital_out ClawOpen  = digital_out(Brain.ThreeWirePort.B);

// Bumper that cycles the selected auton (brain-screen fallback).
limit AutonButton = limit(Brain.ThreeWirePort.H);

// ============================================================================
// RW SETTINGS
// ============================================================================

// Left-right distance between the middles of the drive wheels (in).
// !! Carried over unmeasured from 4610J_WPI (WHEEL_BASE). Measure it.
double distance_between_wheels = 11.0;

// Motor-to-wheel gear ratio * wheel diameter * pi, for the 6:1 motor listed
// first in each group: 480 rpm wheels off 600 rpm motors, 2.75" wheels.
double wheel_distance_in = (480.0 / 600.0) * 2.75 * M_PI;

// PID constants. These are RW's defaults: tune them with exampleAuton-style
// driveTo/turnToAngle tests (see the RW docs, Guide > Tuning).
double distance_kp = 1.1, distance_ki = 0.1, distance_kd = 7;
double turn_kp = 0.3, turn_ki = 0, turn_kd = 2.5;
double heading_correction_kp = 0.6, heading_correction_ki = 0, heading_correction_kd = 4;

// Odometry setup. 4610J_WPI ran HORIZONTAL_ONLY: drive encoders for forward
// travel + the horizontal wheel for sideways travel + IMU. Same here.
// Set using_vertical_tracker = true to use the vertical wheel on PORT16
// instead of the drive encoders.
bool using_horizontal_tracker = true;
bool using_vertical_tracker = false;

// RW sign convention: POSITIVE = wheel is BEHIND the robot's center.
// Ours was HORIZ_TRACKER_FWD_OFFSET = -1.128076 (positive = in front), so the
// sign flips: the wheel is 1.128" behind center.
double horizontal_tracker_dist_from_center = 1.128076;
// Positive = wheel is RIGHT of center (same convention as ours).
double vertical_tracker_dist_from_center = 0.0;
double horizontal_tracker_diameter = 2.00;
double vertical_tracker_diameter = 2.00;

// Lidar positions: where each sensor's FACE is relative to the robot center.
// X positive = right, Y positive = forward. From DIST_SENSOR_MOUNT in
// 4610J_WPI (front 0 deg, right 90, back 180, left -90 -- RW assumes the
// same four directions).
double front_sensor_offsetX = 0.0;
double front_sensor_offsetY = 6.0;

double left_sensor_offsetX = -6.32025;
double left_sensor_offsetY = 5.1484375;

double right_sensor_offsetX = 4.921875;
double right_sensor_offsetY = -2.75;

double back_sensor_offsetX = 4.5;
double back_sensor_offsetY = -3.625;

// ---------------------------------------------------------------------------
// Advanced tuning (RW defaults)
// ---------------------------------------------------------------------------
bool heading_correction = true;
bool dir_change_start = true;
bool dir_change_end = true;
double min_output = 10;
double max_slew_accel_fwd = 24;
double max_slew_decel_fwd = 24;
double max_slew_accel_rev = 24;
double max_slew_decel_rev = 24;
double chase_power = 2;

// RW MULTIPLIES the IMU reading by imu_scale. Ours divided by INERTIAL_SCALE
// (which was 1), so imu_scale = 1 / INERTIAL_SCALE = 1. Re-measure with
// measureImuScale() if turns come out short or long.
double imu_scale = 1.0;

double stall_exit_msec = 0;
double distance_reset_max_angle = 30;
double distance_reset_max_jump = 0;
// Override: about 18" keeps the corner loaders out of distance readings.
double distance_reset_corner_margin = 18;
int mcl_particles = 200;
double mcl_max_range = 60;          // matches our old DIST_MAX_RELIABLE
double distance_sensor_delay_msec = 40;
double distance_sensor_scale = 1.0;

double drive_kS = 0.5;
double drive_kV = 0;
double drive_kA = 0;
double drive_motor_rpm = 600;       // first motor in each group is 6:1 blue
double profile_max_speed = 0;
double profile_max_accel = 100;
double profile_turn_speed = 360;
double profile_turn_accel = 1200;
double path_lookahead = 12;
double path_max_lateral_accel = 120;

// Driver feel. Our old DRIVE_CURVE_EXPONENT was 1 (linear) = RW curve 0, and
// the old JOYSTICK_DEADBAND was 3.
double driver_curve = 0;
double driver_deadband = 3;

double strafe_distance_in = 0;      // tank drive: unused

// ---------------------------------------------------------------------------
// 4610J settings
// ---------------------------------------------------------------------------
bool use_mcl = false;
Alliance alliance = Alliance::RED;

// ============================================================================
// DO NOT CHANGE ANYTHING BELOW
// ============================================================================
bool RemoteControlCodeEnabled = true;

void vexcodeInit(void) {
  // nothing to initialize
}
