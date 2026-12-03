// ============================================================================
// custom/src/controls.cpp -- driver controls. See controls.h.
//
// Bindings (unchanged from 4610J_WPI):
//   Sticks  split arcade: left stick forward/back, right stick turn
//   R2      matchloading     R1  release      A  field pickup
//   B       idle             Y   open claw      (each fires once per press)
//   L1      hold: raise lift          L2  hold: lower (LIFT_LOWER_SCALE)
//   L1+L2   hold: spin the active toggler (ratchet slips, lift holds)
//           neither -> lift brake-holds
//   Down    run the load macro (L1/L2 cancels it)
//
// Removed with the pistons: the A/B/X/Right latching toggles (ClawPiston,
// ClawPosPiston, intakeLift, LeftToggle/RightToggle). A and B still drive
// their manip states exactly as before.
// ============================================================================
#include "vex.h"
#include "motor-control.h"
#include "driver-control.h"
#include "../include/controls.h"
#include "../include/manipulator.h"
#include "../include/field.h"
#include "../include/autonomous.h"

DriveMode driveMode = DriveMode::SPLIT_ARCADE;

static const double LIFT_MANUAL_VOLT = 12.0;
static const double LIFT_LOWER_SCALE = 0.7;

// ---------------------------------------------------------------------------
// Drive
// ---------------------------------------------------------------------------
void drive_control_step() {
  double ch1 = controller_1.Axis1.position();
  double ch2 = controller_1.Axis2.position();
  double ch3 = controller_1.Axis3.position();
  double ch4 = controller_1.Axis4.position();
  switch (driveMode) {
    case DriveMode::TANK:   driverTank(ch3, ch2);   break;
    case DriveMode::ARCADE: driverArcade(ch3, ch4); break;
    case DriveMode::SPLIT_ARCADE:
    default:                driverArcade(ch3, ch1); break;
  }
}

// ---------------------------------------------------------------------------
// Manipulator + lift
// ---------------------------------------------------------------------------
static int manip_control_task() {
  bool prevMacroBtn = false;
  bool prevR2 = false, prevR1 = false, prevA = false, prevB = false, prevY = false;

  while (true) {
    bool raise = controller_1.ButtonL1.pressing();
    bool lower = controller_1.ButtonL2.pressing();

    // Load macro: edge-triggered; L1/L2 cancels it.
    bool macroBtn = controller_1.ButtonDown.pressing();
    if (macroBtn && !prevMacroBtn && !loadMacro.running()) loadMacro.run();
    prevMacroBtn = macroBtn;

    if (loadMacro.running()) {
      if (raise || lower) {
        loadMacro.cancel();
        Intake.stop(coast);
      } else {
        vex::task::sleep(20);
        continue;
      }
    }

    // Manipulation states. manip.set() runs in the background now, so each
    // button fires once per press (not every loop while held). A different
    // button stops whatever the last one started.
    bool r2 = controller_1.ButtonR2.pressing(), r1 = controller_1.ButtonR1.pressing();
    bool a = controller_1.ButtonA.pressing(), b = controller_1.ButtonB.pressing();
    bool y = controller_1.ButtonY.pressing();
    if (r2 && !prevR2)     manip.set(ManipState::MATCHLOADING);
    else if (r1 && !prevR1) manip.set(ManipState::RELEASE);
    else if (a && !prevA)   manip.set(ManipState::FIELD_PICKUP);
    else if (b && !prevB)   manip.set(ManipState::IDLE);
    else if (y && !prevY)   manip.set(ManipState::OPEN);
    prevR2 = r2; prevR1 = r1; prevA = a; prevB = b; prevY = y;

    // Lift -- cascade_drive() picks the motors so LCascade only ever drives
    // in the direction its ratchet bites. L1/L2 take over from a background
    // cascade_pid(); with neither pressed the lift is left to it until it
    // finishes, then brake-holds.
    if (raise || lower)  cascade_cancel();
    if (raise && lower)  cascade_run_toggler(CASCADE_TOGGLER_VOLT);
    else if (raise)      cascade_drive(CASCADE_UP_VOLT_SIGN * LIFT_MANUAL_VOLT);
    else if (lower)      cascade_drive(-CASCADE_UP_VOLT_SIGN * LIFT_MANUAL_VOLT * LIFT_LOWER_SCALE);
    else if (!cascade_busy()) cascade_hold();

    vex::task::sleep(20);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// Controller HUDs. The screen is 3 rows x ~19 chars; fixed-width prints, one
// clear, so it updates without flicker.
// ---------------------------------------------------------------------------
static double heading_pm180() {
  double h = field::heading();
  return h > 180 ? h - 360 : h;
}

static int auton_hud_task() {
  controller_1.Screen.clearScreen();
  while (true) {
    controller_1.Screen.setCursor(1, 1);
    controller_1.Screen.print("%-12.12s %-6s", selected_auton_name(),
                              isMotionRunning() ? "MOVING" : "");
    controller_1.Screen.setCursor(2, 1);
    controller_1.Screen.print("X%6.1f Y%6.1f   ", field::x(), field::y());
    controller_1.Screen.setCursor(3, 1);
    controller_1.Screen.print("H%6.1f            ", heading_pm180());
    wait(150, msec);
  }
  return 0;
}

static int controller_hud_task() {
  while (true) {
    controller_1.Screen.clearScreen();
    controller_1.Screen.setCursor(1, 1);
    controller_1.Screen.print("L:%.0fF R:%.0fF", left_chassis.temperature(fahrenheit),
                              right_chassis.temperature(fahrenheit));
    controller_1.Screen.setCursor(2, 1);
    controller_1.Screen.print("Bat:%d%%", (int)Brain.Battery.capacity());
    controller_1.Screen.setCursor(3, 1);
    controller_1.Screen.print("%.0f,%.0f %.0fd", field::x(), field::y(), heading_pm180());
    wait(500, msec);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// Task lifecycle
// ---------------------------------------------------------------------------
static vex::task* tAutonHud = nullptr;
static vex::task* tManip = nullptr;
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
  stop_one(&tHud);
  start_one(&tAutonHud, auton_hud_task);
}

void auton_hud_stop() { stop_one(&tAutonHud); }

void driver_tasks_start() {
  auton_hud_stop();
  start_one(&tManip, manip_control_task);
  start_one(&tHud, controller_hud_task);
}

void driver_tasks_stop() {
  stop_one(&tManip);
  stop_one(&tHud);
}

bool driver_tasks_running() { return tManip != nullptr; }
