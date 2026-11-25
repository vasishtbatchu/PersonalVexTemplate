// ============================================================================
// manipulator.h -- cascade lift + object manipulation state machine.
//
// NOTHING runs the lift in the background. The motors are free for the normal
// VEX commands at all times:
//
//     CascadeLift.spin(fwd, 8, volt);
//     CascadeLift.spinTo(300, deg, false);
//     CascadeLift.stop(hold);
//
// For a closed-loop move, call cascade_pid(): it drives to a target and
// returns. It leaves no holding loop running, so the built-in commands still
// work the moment it is done.
// ============================================================================
#pragma once

#include "robot-config.h"
#include "motion.h"    // PIDGains, set_motion_label
#include "controls.h"  // StateMachine<T>, Macro

// ===========================================================================
// A. Cascade lift
// ===========================================================================

extern PIDGains CASCADE_GAINS;
extern float    CASCADE_MAX_VOLT;    // output cap, volts
extern float    CASCADE_KG;          // gravity feedforward, volts (see the .cpp)
extern float    CASCADE_SETTLE_DEG;  // +/- degrees counted as arrived

// Lift positions in LCascade motor degrees, measured from the pre_auton zero.
// On this robot UP IS POSITIVE: 0 is stowed, larger numbers are higher.
extern double LIFT_LOAD_DEG;   // loading / matchload position
extern double LIFT_CARRY_DEG;  // raised to carry and reorient

// Current lift position, in LCascade motor degrees.
double cascade_position_deg();

// Voltage sign that raises the cascade (negative on this robot) -- the same
// direction the ratchet on LCascade bites in. Flipping it here flips the
// driver controls and cascade_pid() together.
extern double CASCADE_UP_VOLT_SIGN;

// Volts used to spin the active toggler through the slipping ratchet.
extern double CASCADE_TOGGLER_VOLT;

// ---------------------------------------------------------------------------
// Drive the cascade at `volts`, choosing the motors for you:
//   raising  -> the CascadeLift group plus LCascade, so the ratcheted motor
//               adds its torque
//   lowering -> the CascadeLift group only (LCascade coasts)
//
// ALWAYS use this rather than CascadeLift.spin() for a movement that might go
// downwards. Driving LCascade in the lowering direction slips its ratchet and
// spins the ACTIVE TOGGLER instead of helping the lift.
// ---------------------------------------------------------------------------
void cascade_drive(double volts);

// Brake-hold every cascade motor.
void cascade_hold();

// Spin the active toggler through the slipping ratchet. The lift itself does
// not move; the other three motors brake-hold so it cannot sag meanwhile.
void cascade_run_toggler(double volts = CASCADE_TOGGLER_VOLT);
void cascade_stop_toggler();

// True once the lift is within CASCADE_SETTLE_DEG of `target_deg`.
bool cascade_at(double target_deg);

// Blocking PID move to an absolute position in motor degrees.
//
// Runs until it settles inside `settle_error` for `settle_time`, or
// `timeout_ms` elapses, then stops the motors with `end_mode` and RETURNS --
// no task is left holding position.
//
// NOTE: this BLOCKS, where the old cascade_go_to() returned immediately and
// let a background task chase the target. If an auton relied on the lift
// moving while the robot drove, split the move or run it from a Macro.
//
// `end_mode` defaults to hold -- the motor's own brake, keeping a loaded lift
// from dropping. Pass `coast` if you want it to fall free.
void cascade_pid(double target_deg,
                 float  max_voltage  = 11,
                 float  timeout_ms   = 3000,
                 float  settle_error = 15,
                 float  settle_time  = 100,
                 vex::brakeType end_mode = vex::hold);

// ===========================================================================
// B. Object manipulation state machine
// ===========================================================================
enum class ManipState {
  IDLE,          // intake off
  CLOSED,      // intake in, claw down
  OPEN,  // intake off, claw up
  MATCHLOADING,       // close the gripper, change nothing else
  FIELD_PICKUP,       // intake off, claw up
  RELEASE,     // intake out; opens the gripper only if the claw is down
  BACKTOGGLE
};

extern StateMachine<ManipState> manip;

// Driver load macro (Down button).
extern Macro loadMacro;

// Binds the manipulation states. Call once at startup.
void manipulator_init();
