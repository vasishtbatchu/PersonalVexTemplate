// ============================================================================
// controls.cpp -- driver control implementation. See controls.h.
// ============================================================================
#include "vex.h"

// ---------------------------------------------------------------------------
// Tunables
// ---------------------------------------------------------------------------
DriveMode driveMode = DriveMode::SPLIT_ARCADE;
float JOYSTICK_DEADBAND = 3.0f;
float DRIVE_CURVE_EXPONENT = 1.0f;

void controls_init() {
  // State machines themselves live in manipulator.cpp; nothing to bind here
  // yet. Kept as the hook for any future driver-only setup.
}

// Lift jog voltages. Up is NEGATIVE on this lift (see CASCADE_HEIGHT_DEG), so
// robot, flip CASCADE_UP_VOLT_SIGN in manipulator.cpp and nothing else -- it
// is the single definition of which way is up, shared with cascade_pid().
static const double LIFT_MANUAL_VOLT  = 12.0;
static const double LIFT_LOWER_SCALE  = 0.7;  // L2 lowers at 25% speed

// ---------------------------------------------------------------------------
// Manipulator control -- motors, the held piston, and the load macro.
//   R2     hold: intake forward 100%
//   Left   hold: intake reverse 100%   (neither held -> intake coasts)
//   R1     hold: TogglePiston energised (released -> retracts)
//   L1     hold: raise the lift        L2  hold: lower (LIFT_LOWER_SCALE)
//   L1+L2  hold: spin the active toggler (ratchet slips, lift holds)
//          neither held -> lift brakes in hold mode
//   Down   run the load macro
//
// The three latching pistons (A/B/X) live in toggle_control_task so that each
// piston has exactly one writer and the two loops can never fight.
//
// Alliance color (set on the brain screen) is available here as `alliance`
// for color-sort logic once a color sensor is added.
// ---------------------------------------------------------------------------
static int manip_control_task() {
  bool prevMacroBtn = false;
  bool lastTogglePiston = false;

  while (true) {
    bool raise = Controller1.ButtonL1.pressing();
    bool lower = Controller1.ButtonL2.pressing();

    // --- load macro ---------------------------------------------------
    // Edge triggered so holding Down doesn't restart it. Touching either lift
    // button cancels a running macro and hands control straight back.
    bool macroBtn = Controller1.ButtonDown.pressing();
    if (macroBtn && !prevMacroBtn && !loadMacro.running()) loadMacro.run();
    prevMacroBtn = macroBtn;

    if (loadMacro.running()) {
      if (raise || lower) {
        loadMacro.cancel();
        Intake.stop(coast);   // macro may have died mid-intake
      } else {
        // Macro owns the intake, lift and pistons; don't touch them.
        vex::task::sleep(20);
        continue;
      }
    }

    // --- intake (hold, not toggle) ------------------------------------
    if (Controller1.ButtonR2.pressing())        manip.set(ManipState::MATCHLOADING);
    else if (Controller1.ButtonR1.pressing()) manip.set(ManipState::RELEASE);
    else if (Controller1.ButtonA.pressing()) manip.set(ManipState::FIELD_PICKUP);
    else if (Controller1.ButtonB.pressing()) manip.set(ManipState::IDLE);
    else if (Controller1.ButtonY.pressing()) manip.set(ManipState::OPEN);

    // --- toggle piston (hold, not toggle) -----------------------------
    // Still acts on press, by design -- it is a hold control, not a latch.
    // Written only on a change so the solenoid isn't driven every loop.

    // --- lift ---------------------------------------------------------
    // Everything routes through cascade_drive(), which picks the motors:
    // raising uses all four so the ratcheted LCascade helps, lowering uses
    // only the three un-ratcheted ones. Driving LCascade downwards would slip
    // its ratchet and spin the active toggler instead of lowering the lift.
    //
    // L1 + L2 together is the toggler: the ratchet slips on purpose and
    // LCascade drives the active toggler while the lift brake-holds.
    if (raise && lower)  cascade_run_toggler(CASCADE_TOGGLER_VOLT);
    else if (raise)      cascade_drive(CASCADE_UP_VOLT_SIGN * LIFT_MANUAL_VOLT);
    else if (lower)      cascade_drive(-CASCADE_UP_VOLT_SIGN * LIFT_MANUAL_VOLT * LIFT_LOWER_SCALE);
    else                 cascade_hold();
    vex::task::sleep(20);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// 3.2  Latching pneumatic toggles on an independent loop (nothing blocks here)
//   A  claw open/closed        B  claw assembly up/down        X  intake up/down
//
// Each toggle flips when the button is RELEASED, and the solenoid is written
// only when the value actually changes -- one press is one actuation, and a
// held button does nothing until you let go.
//
// Nothing here reads the solenoid back. digital_out::value() does not reliably
// report the commanded output on V5; polling it here previously fought the
// toggle every 10 ms and made the pistons chatter. The Toggle objects are the
// single source of truth, and set_*_piston() keeps them in sync when a macro
// or auton drives a piston.
// ---------------------------------------------------------------------------
static Toggle clawToggle;       // A -> ClawPiston
static Toggle clawPosToggle;    // B -> ClawPosPiston
static Toggle intakeLiftToggle; // X -> intakeLift
static Toggle MatchloadAligner;

void set_claw_piston(bool closed) {
  ClawPiston.set(closed);
  clawToggle.set(closed);
}

void set_claw_pos_piston(bool up) {
  ClawPosPiston.set(up);
  clawPosToggle.set(up);
}

void set_intake_lift(bool up) {
  intakeLift.set(up);
  intakeLiftToggle.set(up);
}

static int toggle_control_task() {
  bool lastClaw = clawToggle.get();
  bool lastClawPos = clawPosToggle.get();
  bool lastIntakeLift = intakeLiftToggle.get();
  bool lastMatchloadAligner = MatchloadAligner.get();

  while (true) {
    // The macro drives these pistons through set_*_piston(), which already
    // syncs the toggles -- just track the values so we don't re-write on exit.
    if (loadMacro.running()) {
      lastClaw = clawToggle.get();
      lastClawPos = clawPosToggle.get();
      lastIntakeLift = intakeLiftToggle.get();
      vex::task::sleep(10);
      continue;
    }

    bool wantClaw = clawToggle.update(Controller1.ButtonA.pressing());
    bool wantClawPos = clawPosToggle.update(Controller1.ButtonB.pressing());
    bool wantIntakeLift = intakeLiftToggle.update(Controller1.ButtonX.pressing());
    bool wantMatchloadAligner = MatchloadAligner.update(Controller1.ButtonRight.pressing());

    // Write only on a real change so the solenoids aren't driven at 100 Hz.
    if (wantMatchloadAligner != lastMatchloadAligner) {RightToggle.set(wantMatchloadAligner); LeftToggle.set(wantMatchloadAligner); lastMatchloadAligner = wantMatchloadAligner;}
    if (wantClaw != lastClaw)             { ClawPiston.set(wantClaw); lastClaw = wantClaw; }
    if (wantClawPos != lastClawPos)       { ClawPosPiston.set(wantClawPos); lastClawPos = wantClawPos; }
    if (wantIntakeLift != lastIntakeLift) { intakeLift.set(wantIntakeLift); lastIntakeLift = wantIntakeLift; }

    vex::task::sleep(10);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// 3.3  Drive control -- tank / arcade / split arcade, voltage based
// ---------------------------------------------------------------------------
static float curve_input(float pctIn) {
  float x = deadband(pctIn, JOYSTICK_DEADBAND);
  if (DRIVE_CURVE_EXPONENT == 1.0f || x == 0.0f) return x;
  float mag = pow(fabs(x) / 100.0f, DRIVE_CURVE_EXPONENT) * 100.0f;
  return x > 0 ? mag : -mag;
}

static int drive_control_task() {
  while (true) {
    float l = 0, r = 0;
    switch (driveMode) {
      case DriveMode::TANK: {
        l = curve_input(Controller1.Axis3.position());
        r = curve_input(Controller1.Axis2.position());
        break;
      }
      case DriveMode::ARCADE: {  // single stick: left stick fwd + turn
        float f = curve_input(Controller1.Axis3.position());
        float t = curve_input(Controller1.Axis4.position());
        l = f + t;
        r = f - t;
        break;
      }
      case DriveMode::SPLIT_ARCADE:
      default: {  // left stick fwd, right stick turn
        float f = curve_input(Controller1.Axis3.position());
        float t = curve_input(Controller1.Axis1.position());
        l = f + t;
        r = f - t;
        break;
      }
    }
    drive_with_voltage(to_volt(clamp(l, -100.0f, 100.0f)),
                       to_volt(clamp(r, -100.0f, 100.0f)));
    vex::task::sleep(10);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// Autonomous controller HUD -- what is running, and where the robot thinks it
// is. Runs only during auton; the driver HUD below takes over afterwards.
//
// The controller screen is 3 rows of ~19 characters. Every line is written at
// a fixed width and the screen cleared once, so it updates without the flicker
// a clearScreen() every frame would cause.
// ---------------------------------------------------------------------------
static int auton_hud_task() {
  Controller1.Screen.clearScreen();
  while (true) {
    Pose p = get_pose_local();
    double hdg = reduce_negative_180_to_180(to_deg(p.theta));

    Controller1.Screen.setCursor(1, 1);
    Controller1.Screen.print("%-19.19s", motion_label());
    Controller1.Screen.setCursor(2, 1);
    Controller1.Screen.print("X%6.1f Y%6.1f   ", p.x, p.y);
    Controller1.Screen.setCursor(3, 1);
    Controller1.Screen.print("H%6.1f  %-5s   ", hdg,
                             fieldInversion % 2 ? "mirr" : "");
    wait(150, msec);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// Controller HUD (temps, battery, selected auton)
// ---------------------------------------------------------------------------
static int controller_hud_task() {
  while (true) {
    Controller1.Screen.clearScreen();
    Controller1.Screen.setCursor(1, 1);
    Controller1.Screen.print("L:%.0fF R:%.0fF", DriveL.temperature(fahrenheit),
                             DriveR.temperature(fahrenheit));
    Controller1.Screen.setCursor(2, 1);
    Controller1.Screen.print("Bat:%d%%", (int)Brain.Battery.capacity());
    Controller1.Screen.setCursor(3, 1);
    Pose p = get_pose_local();
    Controller1.Screen.print("%.0f,%.0f %.0fd", p.x, p.y,
                             reduce_negative_180_to_180(to_deg(p.theta)));
    wait(500, msec);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// 3.4  Macros
// ---------------------------------------------------------------------------

int Macro::trampoline(void* self) {
  Macro* m = (Macro*)self;
  if (m->routine_) m->routine_();
  m->running_ = false;
  return 0;
}

void Macro::run() {
  if (running_) return;
  if (task_ != nullptr) {
    task_->stop();
    delete task_;
    task_ = nullptr;
  }
  running_ = true;
  task_ = new vex::task(trampoline, this);
}

void Macro::cancel() {
  if (task_ != nullptr) {
    task_->stop();
    delete task_;
    task_ = nullptr;
  }
  running_ = false;
}

// Example macro: raise to the selected scoring height, clamp, then stow.
// Duplicate this pattern for your own routines (scoring cycles, climbs, ...).
Macro exampleMacro([]() {// back down to the stowed zero
});

// Your load sequence. Same job as loadMacro in manipulator.cpp -- keep
// whichever one you bind and delete the other so they cannot diverge.
// Piston writes go through set_*() so the driver toggles stay in sync.

// ---------------------------------------------------------------------------
// Driver task lifecycle
// ---------------------------------------------------------------------------
static vex::task* tAutonHud = nullptr;
static vex::task* tDrive = nullptr;
static vex::task* tManip = nullptr;
static vex::task* tToggles = nullptr;
static vex::task* tHud = nullptr;

static void start_one(vex::task** slot, int (*fn)()) {
  if (*slot == nullptr) *slot = new vex::task(fn);
}

static void stop_one(vex::task** slot) {
  if (*slot != nullptr) {
    (*slot)->stop();
    delete *slot;
    *slot = nullptr;
  }
}

void auton_hud_start() {
  stop_one(&tHud);                  // driver HUD must not fight it
  start_one(&tAutonHud, auton_hud_task);
}

void auton_hud_stop() { stop_one(&tAutonHud); }

void driver_tasks_start() {
  auton_hud_stop();
  start_one(&tDrive, drive_control_task);
  start_one(&tManip, manip_control_task);
  start_one(&tToggles, toggle_control_task);
  start_one(&tHud, controller_hud_task);
}

void driver_tasks_stop() {
  stop_one(&tDrive);
  stop_one(&tManip);
  stop_one(&tToggles);
  stop_one(&tHud);
}

bool driver_tasks_running() { return tDrive != nullptr; }

#pragma once
#include "vex.h"
#include <functional>

