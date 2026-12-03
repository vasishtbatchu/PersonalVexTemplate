// ============================================================================
// custom/src/manipulator.cpp -- cascade lift PID + manipulation states.
// Ported from 4610J_WPI. See manipulator.h.
//
// Cascade PID tuning, in order:
//   1. CASCADE_KG: smallest volts (in the UP direction) that hold the lift
//      still partway up. Removes sag so kp does not fight gravity.
//   2. kp (kd = 0): raise until the lift gets there quickly. Overshoot or
//      oscillation -> lower kp or add kd. Hum at target -> lower kp.
//   3. kd: add until the overshoot is gone. Jittery or crawls in -> lower kd.
//   4. ki: only if it always stops a few degrees short. Start at 0.001.
// Tune with the load you will carry, and tune up and down moves separately.
// ============================================================================
#include "vex.h"
#include "../include/manipulator.h"

// ===========================================================================
// Macro
// ===========================================================================
int Macro::trampoline(void* self) {
  Macro* m = (Macro*)self;
  if (m->routine_) m->routine_();
  m->running_ = false;
  return 0;
}

void Macro::run() {
  if (running_) return;
  if (task_ != nullptr) {
    delete task_;   // already finished: don't stop(), its slot may be reused
    task_ = nullptr;
  }
  running_ = true;
  task_ = new vex::task(trampoline, this);
}

void Macro::cancel() {
  if (task_ != nullptr) {
    if (running_) task_->stop();
    delete task_;
    task_ = nullptr;
  }
  running_ = false;
}

// ===========================================================================
// A. Cascade lift
// ===========================================================================
CascadeGains CASCADE_GAINS   = {0.11, 0.02, 0.6, 60.0};
double CASCADE_MAX_VOLT      = 12.0;
double CASCADE_SETTLE_DEG    = 12.0;

// Gravity feedforward. Left at zero: measure it before setting it.
double CASCADE_KG            = 0.0;

double LIFT_LOAD_DEG  = 340.0;
double LIFT_CARRY_DEG = 450.0;

// Autons pass "up is positive" targets (0 / 300 / 450); the encoders count
// the other way, so every target is multiplied by this.
static const double LIFT_SIGN = -1.0;

double CASCADE_UP_VOLT_SIGN = -1.0;
double CASCADE_TOGGLER_VOLT = 12.0;

// Travel limits on every commanded target. TODO: tighten MAX to the real top.
static const double CASCADE_MIN_DEG = -1000;
static const double CASCADE_MAX_DEG = 3000;

static double clamp_d(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

double cascade_position_deg() { return CascadeLift.position(degrees); }

bool cascade_at(double target_deg) {
  return fabs(target_deg - cascade_position_deg()) < CASCADE_SETTLE_DEG;
}

void cascade_drive(double volts) {
  if (fabs(volts) < 0.05) { cascade_hold(); return; }

  bool lifting = (volts * CASCADE_UP_VOLT_SIGN) > 0;
  CascadeLift.spin(fwd, volts, volt);
  if (lifting) {
    LCascade.spin(fwd, volts, volt);
  } else {
    // Coast: the lift is descending through this gearbox, leave it free.
    LCascade.stop(coast);
  }
}

void cascade_hold() {
  CascadeLift.stop(hold);
  LCascade.stop(hold);
}

void cascade_run_toggler(double volts) {
  CascadeLift.stop(hold);
  LCascade.spin(fwd, fabs(volts), volt);
}

void cascade_stop_toggler() {
  LCascade.stop(coast);
  CascadeLift.stop(hold);
}

void cascade_reset() {
  CascadeLift.resetPosition();
  LCascade.resetPosition();
}

// Same loop as 4610J_WPI's PID class: 10 ms steps, integral only inside
// starti and reset on a sign change, settled after settle_time inside
// settle_error, or done at timeout. Written out here because RW has its own
// class called PID.
void cascade_pid_wait(double target_deg, double max_voltage, double timeout_ms,
                      double settle_error, double settle_time, vex::brakeType end_mode) {
  target_deg = clamp_d(LIFT_SIGN * target_deg, CASCADE_MIN_DEG, CASCADE_MAX_DEG);

  double accumulated = 0, previous = 0;
  double settled_ms = 0, running_ms = 0;

  while (true) {
    double error = target_deg - cascade_position_deg();

    if (fabs(error) < CASCADE_GAINS.starti) accumulated += error;
    if ((error > 0 && previous < 0) || (error < 0 && previous > 0)) accumulated = 0;
    double out = CASCADE_GAINS.kp * error + CASCADE_GAINS.ki * accumulated +
                 CASCADE_GAINS.kd * (error - previous);
    previous = error;

    if (fabs(error) < settle_error) settled_ms += 10;
    else settled_ms = 0;
    running_ms += 10;

    if ((timeout_ms != 0 && running_ms > timeout_ms) || settled_ms > settle_time) break;

    out = clamp_d(out + CASCADE_KG, -max_voltage, max_voltage);
    cascade_drive(out);   // a downward correction never touches LCascade
    vex::task::sleep(10);
  }

  CascadeLift.stop(end_mode);
  LCascade.stop(end_mode);
}

// ---------------------------------------------------------------------------
// Background cascade_pid(): one lift task at a time.
// ---------------------------------------------------------------------------
struct LiftCommand {
  double target, max_voltage, timeout_ms, settle_error, settle_time;
  vex::brakeType end_mode;
};
static LiftCommand liftCommand;
static vex::task* liftTask = nullptr;
static volatile bool liftBusy = false;

static int lift_task_fn() {
  LiftCommand c = liftCommand;
  cascade_pid_wait(c.target, c.max_voltage, c.timeout_ms, c.settle_error,
                   c.settle_time, c.end_mode);
  liftBusy = false;
  return 0;
}

void cascade_cancel() {
  if (liftTask != nullptr) {
    if (liftBusy) liftTask->stop();   // never stop a finished task
    delete liftTask;
    liftTask = nullptr;
  }
  liftBusy = false;
}

void cascade_pid(double target_deg, double max_voltage, double timeout_ms,
                 double settle_error, double settle_time, vex::brakeType end_mode) {
  cascade_cancel();
  liftCommand.target = target_deg;
  liftCommand.max_voltage = max_voltage;
  liftCommand.timeout_ms = timeout_ms;
  liftCommand.settle_error = settle_error;
  liftCommand.settle_time = settle_time;
  liftCommand.end_mode = end_mode;
  liftBusy = true;
  liftTask = new vex::task(lift_task_fn);
}

void cascade_wait() {
  while (liftBusy) vex::task::sleep(10);
}

bool cascade_busy() { return liftBusy; }

// ===========================================================================
// B. Manipulation state machine
// ===========================================================================
StateMachine<ManipState> manip;

void claw_open()         { ClawOpen.set(true);  ClawClose.set(false); }
void claw_close()        { ClawOpen.set(false); ClawClose.set(true);  }
void claw_release_both() { ClawOpen.set(false); ClawClose.set(false); }

// Stack is right against the claw.
static bool stack_in_claw() { return ClawDistance.objectDistance(inches) < 0.25; }

// Wait (up to timeout_ms) for a stack to come within 1" of the claw lidar.
static void wait_for_stack(int timeout_ms) {
  int waited = 0;
  while (ClawDistance.objectDistance(inches) > 1 && waited < timeout_ms) {
    wait(10, msec);
    waited += 10;
  }
}

// Driver load macro (Down button). Empty in 4610J_WPI.
Macro loadMacro([]() {
});

void manipulator_init() {
  manip.onEnter(ManipState::IDLE, []() {
    Intake.stop(coast);
    claw_release_both();
    BackToggle.stop(coast);
  });

  manip.onEnter(ManipState::RELEASE, []() {
    Intake.spin(reverse, 10 * .12, voltageUnits::volt);
    claw_open();
  });

  manip.onEnter(ManipState::MATCHLOADING, []() {
    Intake.spin(fwd, 12, voltageUnits::volt);
    claw_release_both();
    waitUntil(!controller_1.ButtonR2.pressing() || stack_in_claw());
    Intake.spin(fwd, 2, voltageUnits::volt);
    claw_close();
    if (stack_in_claw()) cascade_pid(-5);
  });

  manip.onEnter(ManipState::WALL_PICKUP, []() {
    Intake.spin(fwd, 12, voltageUnits::volt);
    claw_open();
    wait_for_stack(3000);
    Intake.spin(fwd, 2, voltageUnits::volt);
    claw_close();
    if (stack_in_claw()) cascade_pid(-5);
  });

  manip.onEnter(ManipState::FIELD_PICKUP, []() {
    Intake.spin(fwd, 12, voltageUnits::volt);
    claw_open();
    wait_for_stack(3000);
    Intake.spin(fwd, 2, voltageUnits::volt);
    claw_close();
    if (stack_in_claw()) cascade_pid(-5);
  });

  manip.onEnter(ManipState::CLOSED, []() {
    Intake.spin(fwd, 2, voltageUnits::volt);
    claw_close();
  });

  manip.onEnter(ManipState::OPEN, []() {
    Intake.spin(fwd, 2, voltageUnits::volt);
    claw_open();
  });
}
