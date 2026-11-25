// ============================================================================
// robot-config.h
//
// Every device object and robot-specific constant lives here. This is the ONE
// file you must go through, top to bottom, when porting this template to a new
// robot. Everything else (tracking, motion, UI) reads from these values.
//
// Coordinate / angle conventions used across the whole codebase:
//   * Field frame: X to the right, Y up (away from you), origin at the
//     bottom-left corner of the field, 0..144 inches on both axes.
//   * Heading: 0 deg points at +Y (away/"north"), positive is CLOCKWISE.
//     This matches the VEX inertial sensor's .heading() direction.
//   * Robot-local frame: +y is robot-forward, +x is robot-right.
//   * A heading of theta means robot-forward is (sin(theta), cos(theta)) in
//     field coordinates.
// ============================================================================
#pragma once

#include "v5.h"
#include "v5_vcs.h"

using namespace vex;

// Set to 1 once (a) the AI Vision sensor is plugged in and (b) your VEXcode
// SDK is new enough to ship the vex::aivision class (2024+). All AprilTag
// localization code is compiled out while this is 0 so older SDKs still build.
#define ENABLE_AI_VISION 0

// ---------------------------------------------------------------------------
// Devices (defined in src/robot-config.cpp)
// ---------------------------------------------------------------------------
extern brain      Brain;
extern controller Controller1;
extern competition Competition;

// Drivetrain: 3 motors per side. LF/LC are 11W (6:1), LB is the 5.5W (18:1);
// same on the right. Port map: L1->LF, L2->LC, L3->LB, R1->RF, R2->RC, R3->RB.
extern motor RB, RC, RF;
extern motor LB, LC, LF;
extern motor_group DriveL, DriveR;

// Manipulators
extern motor Intake;
extern motor LCascade, L2Cascade, RCascade, RMiniCascade;
extern motor_group CascadeLift;   // all four -- only safe to drive UPWARDS
extern motor BackToggle;

// The cascade motor geared through the one-way ratchet (LCascade). Reverse
// helps lift; forward slips the ratchet and spins the active toggler instead.
extern motor& RatchetCascade;

// The three cascade motors with no ratchet -- safe to drive in either
// direction, and therefore what the lowering path uses.
extern motor_group CascadeLower;

// Which motor's encoder reports lift position. Never the ratchet motor: its
// encoder stops tracking the lift the moment the ratchet slips.
extern motor& CascadePosition;

// Sensors
extern inertial Inertial;
extern rotation HorizontalTracker;  // wheel rolls LEFT/RIGHT (measures lateral)
extern rotation VerticalTracker;    // wheel rolls FORWARD/BACK (measures forward)
extern rotation VerticalTracker2;   // optional second forward wheel (H+2V setup)
extern distance FrontDistance, RightDistance, BackDistance, LeftDistance;
extern distance ClawDistance;       // faces the stack in front of the claw

#if ENABLE_AI_VISION
extern aivision AIVision;
#endif

// Pneumatics
// ClawPosPiston raises/lowers the whole claw assembly; ClawPiston opens/closes
// the gripper. Flip the polarity constants below if a solenoid is wired the
// opposite way -- nothing else in the code assumes a direction.
extern digital_out ClawPosPiston, ClawPiston, intakeLift, TogglePiston, LeftToggle, ClawClose, RightToggle, ClawOpen, SideToggle;;


extern digital_out LeftToggle, ClawClose, RightToggle, ClawOpen, SideToggle;

const bool CLAW_POS_UP   = true;
const bool CLAW_POS_DOWN = false;
const bool CLAW_CLOSED   = true;
const bool CLAW_OPEN     = false;

// intakeLift raises/lowers the intake. Flip these two if the solenoid is
// plumbed the other way -- no other code assumes a direction.
const bool INTAKE_LIFT_UP   = true;
const bool INTAKE_LIFT_DOWN = false;

// Physical auton-select button (fallback for the on-screen selector)
extern limit AutonButton;

// ---------------------------------------------------------------------------
// Drivetrain geometry
// ---------------------------------------------------------------------------
// !! UNKNOWN -- MEASURE BEFORE RUNNING ANYTHING. Used by the ZERO_TRACKER /
// HORIZONTAL_ONLY odometry modes and as the default pure_pursuit track width.
// The active setup (HORIZONTAL_VERTICAL) does NOT use it, so a wrong value is
// harmless until you switch modes or run pure pursuit.
const double WHEEL_BASE          = 11.0;       // in, left-right wheel spacing

const float  WHEEL_DIAMETER      = 2.75;       // in, drive wheels
// Drivetrain is 480 rpm off 600 rpm (6:1) motors -> wheel_rev/motor_rev = 0.8.
const float  DRIVE_GEAR_RATIO    = 480.0f / 600.0f;

// Tracking wheels. Offsets follow the robot-local frame (+x right, +y fwd).
// !! OFFSETS ARE UNMEASURED (left at 0 = "wheel sits at the tracking center").
// Zero offsets only bias the math while the robot is TURNING; straight-line
// tracking is already correct. Measure them before trusting arcs.
const float HORIZ_TRACKER_DIAMETER   = 2.00; // in
const float HORIZ_TRACKER_FWD_OFFSET = -1.128076;  // in, + if wheel is IN FRONT of the
                                             // tracking center, - if behind
const float VERT_TRACKER_DIAMETER     = 2.00; // in
const float VERT_TRACKER_RIGHT_OFFSET = 0.0;  // in, + if wheel is RIGHT of center

// Second forward wheel -- only used by the HORIZONTAL_TWO_VERTICAL setup,
// which this robot does not have. Left here so the option stays available.
const float VERT_TRACKER2_DIAMETER     = 2.00;
const float VERT_TRACKER2_RIGHT_OFFSET = 0.0;

// Inertial sensor calibration
const double INERTIAL_SCALE       = 1;//1.02277777778; // (360+drift)/360 per full spin
const double INERTIAL_ORIENTATION = 1.0;           // -1.0 if mounted upside down

// ---------------------------------------------------------------------------
// Field + wall geometry (used by distance-sensor localization)
// ---------------------------------------------------------------------------
const double FIELD_WIDTH = 144.0;
const double WALL_OFFSET = 2.0;  // wall inner face sits this far inside 0/144
const double WALL_MIN_X  = WALL_OFFSET;
const double WALL_MAX_X  = FIELD_WIDTH - WALL_OFFSET;
const double WALL_MIN_Y  = WALL_OFFSET;
const double WALL_MAX_Y  = FIELD_WIDTH - WALL_OFFSET;

// ---------------------------------------------------------------------------
// Distance ("lidar") sensor mounting
// Local offsets: +x = robot right, +y = robot forward, angle relative to robot
// forward (radians, clockwise positive => +pi/2 faces robot-right).
// ---------------------------------------------------------------------------
struct DistSensorMount {
  double local_x;   // in, + right of tracking center
  double local_y;   // in, + in front of tracking center
  double angle;     // rad, beam direction relative to robot forward
};

// Four wall-facing lidars. ClawDistance is NOT in this list -- it points at
// the stack, not the field perimeter, so it must never feed localization.
enum DistSensorId { FSensor = 0, RSensor = 1, BSensor = 2, LSensor = 3 };
const int DIST_SENSOR_COUNT = 4;

// TODO: measure these on the real robot. local_x = + right of tracking center,
// local_y = + in front of it, angle = beam direction relative to robot forward.
const DistSensorMount DIST_SENSOR_MOUNT[DIST_SENSOR_COUNT] = {
  { 0.0,  6.0,  0.0     },  // Front
  { 4.921875,  -2.75,  M_PI_2  },  // Right
  { 4.5, -3.625,  M_PI    },  // Back
  {-6.32025,  5.1484375, -M_PI_2  },  // Left
};

// Claw lidar: a reading closer than this counts as "stack still in front of
// the claw". Used by the lidar-guided cascade lift move.
const double CLAW_DETECT_RANGE = 6.0;  // in -- TODO: tune against a real stack

// Reliability limits used by the smart distance resets / EKF / MCL
const double DIST_MAX_RELIABLE   = 60.0; // in, ignore readings farther than this
const double DIST_MAX_INCIDENCE  = 60.0; // deg, max beam angle away from wall normal
const double DIST_INNOVATION_GATE = 6.0; // in, reject fixes further than this from estimate
const double DIST_SENSOR_STDDEV  = 1.0;  // in, 1-sigma noise of a good reading

// ---------------------------------------------------------------------------
// AI Vision / AprilTag localization (VEX Override 26-27)
// ---------------------------------------------------------------------------
struct CameraMount {
  double local_x;  // in, + right of tracking center
  double local_y;  // in, + in front of tracking center
  double angle;    // rad, optical axis relative to robot forward
};
const CameraMount AIV_MOUNT = { 0.0, 6.0, 0.0 };  // TODO measure

const double AIV_IMG_WIDTH  = 320.0;  // px
const double AIV_IMG_CENTER = 160.0;  // px
const double AIV_FOCAL_PX   = 212.3;  // px  (320/2 / tan(74deg/2))
const double AIV_TAG_SIZE   = 8.5;    // in, printed tag width. TODO: set from
                                      // the official Override field spec.
const double AIV_MAX_TAG_RANGE = 120.0; // in, ignore tags farther than this

struct FieldTag { int id; double x; double y; };
// TODO: fill in real tag ids/locations from the Override 26-27 field spec.
const FieldTag FIELD_TAGS[] = {
  { 0,   72.0, 144.0 },
  { 1,  144.0,  72.0 },
  { 2,   72.0,   0.0 },
  { 3,    0.0,  72.0 },
};
const int FIELD_TAG_COUNT = (int)(sizeof(FIELD_TAGS) / sizeof(FIELD_TAGS[0]));

// ---------------------------------------------------------------------------
// Odometry configuration -- pick which trackers your robot actually has.
// ---------------------------------------------------------------------------
enum class TrackerSetup {
  ZERO_TRACKER,            // drive IMEs + IMU only
  HORIZONTAL_ONLY,         // drive IMEs (fwd) + horizontal wheel (lateral) + IMU
  VERTICAL_ONLY,           // one forward wheel + IMU (no lateral sensing)
  HORIZONTAL_VERTICAL,     // one forward wheel + horizontal wheel + IMU
  HORIZONTAL_TWO_VERTICAL, // two forward wheels + horizontal wheel (+ IMU)
};

// Active setup. This robot has one vertical + one horizontal tracking wheel.
extern TrackerSetup ODOM_SETUP;

// If true (only meaningful for HORIZONTAL_TWO_VERTICAL), heading is derived
// from the difference of the two forward wheels instead of the IMU.
extern bool USE_WHEEL_HEADING;

// ---------------------------------------------------------------------------
// Misc global state
// ---------------------------------------------------------------------------
// 0 = normal (left-side start), 1 = mirrored (right-side start). Odd values
// mirror all X coordinates and headings so one auton runs on both sides.
extern int fieldInversion;

enum class Alliance { RED, BLUE };
extern Alliance alliance;  // set by the brain-screen selector; use for color sort

// ---------------------------------------------------------------------------
// Hardware access helpers (implemented in robot-config.cpp)
// ---------------------------------------------------------------------------
double wheel_travel_in(double motor_deg);     // 6:1 drive motor deg -> inches
double get_leftdist();                        // left drive distance, inches
double get_rightdist();                       // right drive distance, inches
double get_claw_distance();                   // claw lidar reading, inches
bool   claw_sees_stack();                     // claw lidar detects an object
double get_horiz_tracker_in();                // horizontal tracking wheel, inches
double get_vert_tracker_in();                 // vertical tracking wheel, inches
double get_vert_tracker2_in();                // second vertical wheel, inches
double get_heading();                         // IMU heading 0..360, scale corrected
double get_rotation();                        // IMU continuous rotation, scale corrected
double get_absolute_heading();                // rotation reduced to 0..360
double get_dist_reading(int sensorId);        // raw distance reading, inches

void spinDrive(double rSpeedPct, double lSpeedPct);
void spinDriveVolt(double rSpeedPct, double lSpeedPct);      // -100..100 -> volts
void drive_with_voltage(float leftVoltage, float rightVoltage);
void stop_drive(brakeType mode);
