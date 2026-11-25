// ============================================================================
// robot-config.cpp -- device definitions + low-level hardware access.
// ============================================================================
#include "vex.h"

// ---------------------------------------------------------------------------
// Devices
//
// Ports 1-16 and 21 are the confirmed wiring. Ports marked TODO were NOT
// specified and are placeholders on free ports -- set them to the real wiring.
//
// Reversal flags on the drive are placeholders too: with motors mounted
// mirror-image on each side, one side normally needs reversing. Verify that
// spinning both groups `fwd` drives the robot FORWARD before running any auton.
// ---------------------------------------------------------------------------
brain      Brain;
controller Controller1;
competition Competition;

// Left drive: L1 -> LF, L2 -> LC, L3 -> LB (LB is the 5.5W / 18:1 motor)
motor LF = motor(PORT14, ratio6_1,  true);
motor LC = motor(PORT7, ratio18_1,  true);
motor LB = motor(PORT12, ratio6_1, true);

// Right drive: R1 -> RF, R2 -> RC, R3 -> RB (RB is the 5.5W / 18:1 motor)
motor RF = motor(PORT17, ratio6_1,  false);
motor RC = motor(PORT7, ratio18_1,  false);
motor RB = motor(PORT19, ratio6_1, false);

motor_group DriveL = motor_group(LF, LC, LB);
motor_group DriveR = motor_group(RF, RC, RB);

// Object manipulation
motor Intake = motor(PORT1, ratio6_1, false);
motor LCascade = motor(PORT11, ratio18_1, false);
motor L2Cascade = motor(PORT6, ratio18_1, true);
motor RMiniCascade = motor(PORT10, ratio18_1, false);
motor RCascade = motor(PORT20, ratio18_1, true);
motor BackToggle = motor(PORT21, ratio18_1, true);


motor_group CascadeLift = motor_group(LCascade, L2Cascade, RCascade, RMiniCascade);

// ---------------------------------------------------------------------------
// Ratchet on the cascade.
//
// LCascade drives through a one-way ratchet shared with the active toggler:
//   * spun REVERSE (negative volts) it bites and helps RAISE the cascade
//   * spun FORWARD (positive volts) the ratchet slips and it spins the
//     ACTIVE TOGGLER instead, doing nothing for the lift
//
// So it is used when lifting, never when lowering -- driving it in the
// lowering direction would silently spin the toggler. CascadeLower is the
// three motors that are safe to drive in BOTH directions, and is what the
// lowering path uses.
//
// If the ratchet is on a different motor, change these two lines together:
// point RatchetCascade at it and drop it out of CascadeLower.
// ---------------------------------------------------------------------------
motor& RatchetCascade = LCascade;
motor_group CascadeLower = motor_group(L2Cascade, RCascade, RMiniCascade);

// Encoder read for lift position. It must NOT be the ratchet motor: once that
// one slips, its encoder no longer tracks the lift at all.
motor& CascadePosition = L2Cascade;

// Wall-facing lidars
distance FrontDistance = distance(PORT20);
distance BackDistance  = distance(PORT9);
distance RightDistance = distance(PORT8);
distance LeftDistance  = distance(PORT4);

// Stack-facing lidar on the claw (localization never uses this one)
distance ClawDistance = distance(PORT3);

rotation VerticalTracker   = rotation(PORT16, false);
rotation HorizontalTracker = rotation(PORT5, true);

#if ENABLE_AI_VISION
aivision AIVision = aivision(PORT21);
#endif

inertial Inertial = inertial(PORT15);                  // TODO: not specified
rotation VerticalTracker2 = rotation(PORT20, false);   // TODO: unused (H+2V only)

// Pneumatics

digital_out LeftToggle = digital_out(Brain.ThreeWirePort.D);
digital_out ClawClose = digital_out(Brain.ThreeWirePort.A);
digital_out RightToggle = digital_out(Brain.ThreeWirePort.C);  // TODO: confirm
digital_out ClawOpen    = digital_out(Brain.ThreeWirePort.B);  // TODO: confirm
digital_out SideToggle    = digital_out(Brain.ThreeWirePort.F);  // TODO: confirm

//unsued
digital_out intakeLift = digital_out(Brain.ThreeWirePort.G);
digital_out TogglePiston = digital_out(Brain.ThreeWirePort.G);
digital_out ClawPosPiston = digital_out(Brain.ThreeWirePort.G);  // TODO: confirm
digital_out ClawPiston    = digital_out(Brain.ThreeWirePort.G);  // TODO: confirm

limit AutonButton = limit(Brain.ThreeWirePort.H);

// ---------------------------------------------------------------------------
// Mutable configuration / global state
// ---------------------------------------------------------------------------
TrackerSetup ODOM_SETUP = TrackerSetup::HORIZONTAL_ONLY;
bool USE_WHEEL_HEADING  = false;

int fieldInversion = 0;
Alliance alliance  = Alliance::RED;

// ---------------------------------------------------------------------------
// Hardware access helpers
// ---------------------------------------------------------------------------

// Converts 6:1 drive-motor degrees to inches of wheel travel.
// wheel_deg = motor_deg * DRIVE_GEAR_RATIO (out/in), then deg -> inches.
double wheel_travel_in(double motor_deg) {
  return motor_deg * DRIVE_GEAR_RATIO * (M_PI * WHEEL_DIAMETER / 360.0);
}

// IMPORTANT: only the two 6:1 motors per side are used for distance.
//
// LB/RB are 18:1 (200 rpm) cartridges driving the same 480 rpm wheels, so
// their external gearing -- and therefore their motor-degrees per inch of
// travel -- differs from the 6:1 motors. Averaging all three would silently
// corrupt every distance reading. If all three motors turn out to share one
// ratio to the wheel, add them back here; if the 18:1 ratio is known, add a
// second constant and average the converted inches (never the raw degrees).
double get_leftdist() {
  double avg_deg = (LF.position(deg) + LC.position(deg)*3 + LB.position(deg)) / 3.0;
  return wheel_travel_in(avg_deg);
}

double get_rightdist() {
  double avg_deg = (RF.position(deg) + RC.position(deg)*3 + RB.position(deg)) / 3.0;
  return wheel_travel_in(avg_deg);
}

double get_horiz_tracker_in() {
  return HorizontalTracker.position(deg) * (M_PI * HORIZ_TRACKER_DIAMETER / 360.0);
}

double get_vert_tracker_in() {
  return VerticalTracker.position(deg) * (M_PI * VERT_TRACKER_DIAMETER / 360.0);
}

double get_vert_tracker2_in() {
  return VerticalTracker2.position(deg) * (M_PI * VERT_TRACKER2_DIAMETER / 360.0);
}

double get_heading() {
  return Inertial.heading(degrees) * INERTIAL_ORIENTATION / INERTIAL_SCALE;
}

double get_rotation() {
  return Inertial.rotation(degrees) * INERTIAL_ORIENTATION / INERTIAL_SCALE;
}

double get_absolute_heading() {
  return reduce_0_to_360(get_rotation());
}

double get_dist_reading(int sensorId) {
  switch (sensorId) {
    case FSensor: return FrontDistance.objectDistance(inches);
    case RSensor: return RightDistance.objectDistance(inches);
    case BSensor: return BackDistance.objectDistance(inches);
    case LSensor: return LeftDistance.objectDistance(inches);
  }
  return -1.0;
}

double get_claw_distance() {
  return ClawDistance.objectDistance(inches);
}

bool claw_sees_stack() {
  double d = get_claw_distance();
  return ClawDistance.isObjectDetected() && d > 0 && d < CLAW_DETECT_RANGE;
}

// ---------------------------------------------------------------------------
// Basic drive output
// ---------------------------------------------------------------------------
void spinDrive(double rSpeedPct, double lSpeedPct) {
  DriveR.spin(fwd, rSpeedPct, pct);
  DriveL.spin(fwd, lSpeedPct, pct);
}

void spinDriveVolt(double rSpeedPct, double lSpeedPct) {
  DriveR.spin(fwd, rSpeedPct * 0.12, volt);
  DriveL.spin(fwd, lSpeedPct * 0.12, volt);
}

void drive_with_voltage(float leftVoltage, float rightVoltage) {
  DriveL.spin(fwd, leftVoltage, volt);
  DriveR.spin(fwd, rightVoltage, volt);
}

void stop_drive(brakeType mode) {
  DriveL.stop(mode);
  DriveR.stop(mode);
}
