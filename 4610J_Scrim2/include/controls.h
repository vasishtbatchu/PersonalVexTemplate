// ============================================================================
// controls.h -- driver-control building blocks.
//
//  3.1  StateMachine<T> ... generic preset state machine (intake example below)
//  3.2  Toggle + toggle_control_task ... edge-detected toggles on their own loop
//  3.3  DriveMode ... tank / arcade / split arcade, all voltage based
//  3.4  Macro ... run a routine in its own task from a button press
// ============================================================================
#pragma once

#include "robot-config.h"
#include <functional>
#include <map>

// ===========================================================================
// 3.1  Customizable state machine.
// Bind an action to each state once, then set() states from anywhere (driver
// loop, autons, macros). The action runs every time the state is entered.
//
//   enum class ArmState { DOWN, MID, HIGH };
//   StateMachine<ArmState> arm;
//   arm.onEnter(ArmState::MID, [](){ ArmMotor.spinTo(240, deg, false); });
//   arm.set(ArmState::MID);
// ===========================================================================
template <typename StateEnum>
class StateMachine {
 public:
  void onEnter(StateEnum s, std::function<void()> action) { actions_[s] = action; }

  void set(StateEnum s) {
    current_ = s;
    typename std::map<StateEnum, std::function<void()>>::iterator it = actions_.find(s);
    if (it != actions_.end() && it->second) it->second();
  }

  StateEnum get() const { return current_; }
  bool is(StateEnum s) const { return current_ == s; }

 private:
  std::map<StateEnum, std::function<void()>> actions_;
  StateEnum current_ = StateEnum();
};

// The lift + manipulator state machines live in manipulator.h (`manip`,
// `cascade_pid`, ...). controls.* only maps controller inputs onto them.

// Must be called once at startup (binds the macro examples).
void controls_init();

// ===========================================================================
// 3.2  Toggles -- rising-edge flip, no blocking waits, runs in its own loop so
// a held button can never freeze other driver controls.
// ===========================================================================
class Toggle {
 public:
  // Feed the button state every loop; returns the current toggled value.
  // Flips on RELEASE (falling edge), not on press. Acting on release means a
  // held button can never retrigger, and the piston fires exactly once per
  // press no matter how long the button is down.
  bool update(bool pressed) {
    if (!pressed && prev_) state_ = !state_;
    prev_ = pressed;
    return state_;
  }
  bool get() const { return state_; }
  void set(bool v) { state_ = v; }  // sync with auton-set hardware state

 private:
  bool state_ = false;
  bool prev_ = false;
};

// ---------------------------------------------------------------------------
// Piston helpers -- ALWAYS use these instead of writing ClawPiston /
// ClawPosPiston / intakeLift directly (autons, macros, pre_auton).
//
// They keep the driver toggles in sync with what the piston was last told to
// do. The toggles are the single source of truth: nothing reads the solenoid
// back, because digital_out::value() does not reliably report the commanded
// output state on V5, and polling it in the control loop makes the piston
// chatter on and off.
// ---------------------------------------------------------------------------
void set_claw_piston(bool closed);      // CLAW_CLOSED / CLAW_OPEN
void set_claw_pos_piston(bool up);      // CLAW_POS_UP / CLAW_POS_DOWN
void set_intake_lift(bool up);          // INTAKE_LIFT_UP / INTAKE_LIFT_DOWN

// ===========================================================================
// 3.3  Drive modes (all voltage based)
// ===========================================================================
enum class DriveMode { TANK, ARCADE, SPLIT_ARCADE };
extern DriveMode driveMode;
extern float JOYSTICK_DEADBAND;      // pct, inputs under this are zeroed
extern float DRIVE_CURVE_EXPONENT;   // 1 = linear, >1 = finer slow control

// ===========================================================================
// 3.4  Macro template -- wraps any routine in a cancellable background task.
//
//   Macro scoreMacro([](){ manip.set(ManipState::SCORING);
//                          cascade_pid(LIFT_CARRY_DEG);
//                          manip.set(ManipState::CLAMPED); });
//   if (Controller1.ButtonDown.pressing()) scoreMacro.run();   // fire once
//   if (Controller1.ButtonB.pressing())    scoreMacro.cancel();
// ===========================================================================
class Macro {
 public:
  explicit Macro(std::function<void()> routine) : routine_(routine) {}
  void run();     // starts the routine in its own task; no-op while running
  void cancel();  // hard-stops the task (leaves hardware as-is!)
  bool running() const { return running_; }

 private:
  static int trampoline(void* self);
  std::function<void()> routine_;
  vex::task* task_ = nullptr;
  volatile bool running_ = false;
};

extern Macro exampleMacro;  // template example, bound to ButtonDown

// ===========================================================================
// Driver-period task management (started in usercontrol, stopped in auton)
// ===========================================================================
void driver_tasks_start();
void driver_tasks_stop();
bool driver_tasks_running();

// Autonomous controller readout: current motion name, position and heading.
// Started from autonomous(); driver_tasks_start() stops it automatically.
void auton_hud_start();
void auton_hud_stop();
