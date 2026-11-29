// ============================================================================
// custom/include/manipulator.h -- cascade lift + manipulation state machine.
// Ported from 4610J_WPI. Nothing here runs the lift in the background, so the
// normal VEX motor commands work at any time:
//
//     CascadeLift.spin(fwd, 8, volt);
//     CascadeLift.stop(hold);
//
// For a closed-loop move call cascade_pid(): it drives to a target, stops the
// motors and returns.
// ============================================================================
#pragma once

#include <functional>
#include <map>

// ===========================================================================
// Building blocks
// ===========================================================================

// Bind an action to each state once, then set() states from anywhere (driver
// loop, autons, macros). The action runs every time the state is entered.
template <typename StateEnum>
class StateMachine {
 public:
  void onEnter(StateEnum s, std::function<void()> action) { actions_[s] = action; }

  void set(StateEnum s) {
    current_ = s;
    typename std::map<StateEnum, std::function<void()> >::iterator it = actions_.find(s);
    if (it != actions_.end() && it->second) it->second();
  }

  StateEnum get() const { return current_; }
  bool is(StateEnum s) const { return current_ == s; }

 private:
  std::map<StateEnum, std::function<void()> > actions_;
  StateEnum current_ = StateEnum();
};

// Runs a routine in its own cancellable task from a button press.
//   Macro m([](){ ... });   m.run();   m.cancel();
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

// Flips on RELEASE, not press: one press = one flip, a held button can never
// retrigger. Nothing reads a solenoid back -- this object is the source of
// truth.
class Toggle {
 public:
  bool update(bool pressed) {
    if (!pressed && prev_) state_ = !state_;
    prev_ = pressed;
    return state_;
  }
  bool get() const { return state_; }
  void set(bool v) { state_ = v; }

 private:
  bool state_ = false;
  bool prev_ = false;
};

// ===========================================================================
// A. Cascade lift
// ===========================================================================
struct CascadeGains {
  double kp;
  double ki;
  double kd;
  double starti;  // integral only accumulates once |error| < starti
};

extern CascadeGains CASCADE_GAINS;
extern double CASCADE_MAX_VOLT;    // output cap, volts
extern double CASCADE_KG;          // gravity feedforward, volts
extern double CASCADE_SETTLE_DEG;  // +/- degrees counted as arrived

// Lift positions, motor degrees from the pre-auton zero.
extern double LIFT_LOAD_DEG;
extern double LIFT_CARRY_DEG;

// Voltage sign that RAISES the cascade (negative on this robot) -- the same
// direction LCascade's ratchet bites in.
extern double CASCADE_UP_VOLT_SIGN;

// Volts used to spin the active toggler through the slipping ratchet.
extern double CASCADE_TOGGLER_VOLT;

// Lift position in degrees, read from the CascadeLift group (ratchet-free).
double cascade_position_deg();

// True once the lift is within CASCADE_SETTLE_DEG of target_deg.
bool cascade_at(double target_deg);

// Drive the cascade at `volts`, choosing the motors:
//   raising  -> CascadeLift + LCascade (the ratcheted motor adds torque)
//   lowering -> CascadeLift only (LCascade coasts)
// ALWAYS use this rather than CascadeLift.spin() for a move that might go
// down -- driving LCascade downward spins the toggler instead.
void cascade_drive(double volts);

// Brake-hold every cascade motor.
void cascade_hold();

// Spin the active toggler through the slipping ratchet while the other three
// motors brake-hold the lift.
void cascade_run_toggler(double volts = CASCADE_TOGGLER_VOLT);
void cascade_stop_toggler();

// Zero the lift encoders (pre-auton: lift fully retracted).
void cascade_reset();

// Blocking PID move to an absolute position. Returns once settled within
// settle_error for settle_time ms, or after timeout_ms, then stops the motors
// with end_mode. No task is left holding position.
void cascade_pid(double target_deg,
                 double max_voltage  = 11,
                 double timeout_ms   = 3000,
                 double settle_error = 15,
                 double settle_time  = 100,
                 vex::brakeType end_mode = vex::hold);

// ===========================================================================
// B. Manipulation state machine
// ===========================================================================
enum class ManipState {
  IDLE,          // intake off, both claw solenoids off
  CLOSED,        // intake trickle, claw closed
  OPEN,          // intake trickle, claw open
  MATCHLOADING,  // intake in until R2 released / stack seen, then close
  FIELD_PICKUP,  // intake in, claw open until stack seen, then close
  RELEASE,       // intake out, claw open
  BACKTOGGLE,
  WALL_PICKUP    // like FIELD_PICKUP, 3 s timeout
};

extern StateMachine<ManipState> manip;

// Driver load macro (Down button). Empty in 4610J_WPI -- fill it in.
extern Macro loadMacro;

// Claw solenoid helpers.
void claw_open();
void claw_close();
void claw_release_both();   // both solenoids off

// Binds the manipulation states. Call once at startup.
void manipulator_init();
