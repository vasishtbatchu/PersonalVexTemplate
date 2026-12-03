// ============================================================================
// custom/include/manipulator.h -- cascade lift + manipulation state machine.
// Ported from 4610J_WPI.
//
// BACKGROUND BY DEFAULT: cascade_pid() and manip.set() start their work in a
// background task and return straight away, so an auton keeps driving while
// the lift moves or the claw cycles:
//
//     cascade_pid(300);                 // lift starts moving...
//     driveTo(24, 1500);                // ...while the robot drives
//     manip.set(ManipState::OPEN);      // claw/intake, also in the background
//
// To wait for one before the next step:
//
//     cascade_pid(300);  cascade_wait();          // or cascade_pid_wait(300)
//     manip.set(ManipState::FIELD_PICKUP);  manip.wait();
//
// Starting a new cascade_pid() cancels the one still running; the same goes
// for manip.set() with a different state. Nothing holds the lift once a move
// finishes, so the normal VEX motor commands still work:
//
//     CascadeLift.spin(fwd, 8, volt);
//     CascadeLift.stop(hold);
// ============================================================================
#pragma once

#include <functional>
#include <map>

// ===========================================================================
// Building blocks
// ===========================================================================

// Bind an action to each state once, then set() states from anywhere (driver
// loop, autons, macros). The action runs in a background task every time the
// state is entered.
//
// Do not call set() on the same machine from INSIDE one of its own actions:
// set() stops the running action first, which would stop the caller.
template <typename StateEnum>
class StateMachine {
 public:
  void onEnter(StateEnum s, std::function<void()> action) { actions_[s] = action; }

  // Start the state's action in the background and return at once.
  // Selecting the state whose action is still running does nothing;
  // selecting a different state stops the running action first.
  void set(StateEnum s) {
    if (running_ && s == current_) return;
    stop();
    current_ = s;
    typename std::map<StateEnum, std::function<void()> >::iterator it = actions_.find(s);
    if (it == actions_.end() || !it->second) return;
    pending_ = it->second;
    running_ = true;
    task_ = new vex::task(trampoline, this);
  }

  // Same as set(), but returns only once the action has finished.
  void setAndWait(StateEnum s) { set(s); wait(); }

  // Block until the running action (if any) finishes.
  void wait() const { while (running_) vex::task::sleep(10); }

  // True while an action is still running.
  bool busy() const { return running_; }

  // Stop the running action where it is (leaves the hardware as-is).
  void stop() {
    if (task_ != nullptr) {
      if (running_) task_->stop();   // never stop a finished task: its slot
      delete task_;                  // may already belong to another task
      task_ = nullptr;
    }
    running_ = false;
  }

  StateEnum get() const { return current_; }
  bool is(StateEnum s) const { return current_ == s; }

 private:
  static int trampoline(void* self) {
    StateMachine* m = (StateMachine*)self;
    std::function<void()> action = m->pending_;
    action();
    m->running_ = false;
    return 0;
  }

  std::map<StateEnum, std::function<void()> > actions_;
  std::function<void()> pending_;
  vex::task* task_ = nullptr;
  volatile bool running_ = false;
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

// Closed-loop move to an absolute position, IN THE BACKGROUND: starts the
// move and returns at once. Cancels any cascade_pid() still running. The move
// ends once settled within settle_error for settle_time ms, or after
// timeout_ms, then stops the motors with end_mode. Nothing holds position
// afterwards.
void cascade_pid(double target_deg,
                 double max_voltage  = 11,
                 double timeout_ms   = 3000,
                 double settle_error = 15,
                 double settle_time  = 100,
                 vex::brakeType end_mode = vex::hold);

// Same move, but returns only once it has finished.
void cascade_pid_wait(double target_deg,
                      double max_voltage  = 11,
                      double timeout_ms   = 3000,
                      double settle_error = 15,
                      double settle_time  = 100,
                      vex::brakeType end_mode = vex::hold);

// Block until the background cascade_pid() finishes.
void cascade_wait();

// True while a background cascade_pid() is running.
bool cascade_busy();

// Stop a background cascade_pid() where it is (motors keep their last
// command; the driver loop or the next call takes over).
void cascade_cancel();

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
