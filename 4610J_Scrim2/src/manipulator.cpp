// ============================================================================
// manipulator.cpp -- cascade lift PID + object manipulation states.
// See manipulator.h. No background task touches the lift motors.
// ============================================================================
/*Step 1: KG (gravity hold). Hold the lift partway up with CascadeLift.spin(fwd, v, volt) and find the smallest voltage that keeps it from sinking. Put that in CASCADE_KG. It must be positive if up is positive, and it should be small. This removes most of the sag, so kp doesn’t have to fight gravity.

Step 2: kp (speed and stiffness). Start with kd at 0 and raise kp until the lift gets to the target quickly.

What you see	Change
Slow, creeps toward the target	Raise kp
Overshoots, then oscillates back and forth	Lower kp, or add kd
Hums or buzzes at the target	Lower kp

Step 3: kd (damping). Add kd until the overshoot is gone. Your 0.6 is large compared to kp, so check it too.

What you see	Change
Overshoots the target	Raise kd
Jittery, stuttering, or noisy near the target	Lower kd
Slows down too early and crawls in	Lower kd

Step 4: ki (only if needed). Use it only if the lift always stops a few degrees short and never settles.

What you see	Change
Stops short, times out every call	Add a tiny ki (0.001, then 0.002...)
Overshoots on big moves	Lower ki, or lower starti (it’s 60 now, meaning the integral only runs within 60° of the target)

If KG is right, you usually won’t need ki.

Settling. settle_error and settle_time decide when cascade_pid returns. If the lift sits at the target but the call takes until the timeout, either the tolerance is too tight for the lift’s noise, or it’s sagging just outside it. Widening CASCADE_SETTLE_DEG or the settle_error argument helps, but fix sag with KG first.

Notes for your robot:

Tune with the load you’ll actually carry, since a lift with a stack on it needs a different KG.
Check that your four motors all lift the same direction before tuning. If they fight, no gains will work.
Tune the up move and the down move separately. Gravity helps on the way down, so down often overshoots more and wants a bit more kd.
Change only one number per test, and write down each result.*/









#include "vex.h"

// ===========================================================================
// A. Cascade lift
// ===========================================================================
//
// UP IS POSITIVE on this lift: 0 is stowed and larger numbers are higher,
// matching the values the autons already use (0 / 300 / 450).

PIDGains CASCADE_GAINS      = {0.11f, 0.02f, 0.6f, 60.0f};
float    CASCADE_MAX_VOLT   = 12.0f;
float    CASCADE_SETTLE_DEG = 12.0f;

// Constant volts added to fight gravity.
//
// LEFT AT ZERO ON PURPOSE. It must push the lift UP, so with up-is-positive
// it has to be POSITIVE -- the previous value was -0.6, left over from when
// this lift was assumed to be negative-up, which drove it DOWN into its stop.
// Zero is neutral and the PID still reaches the target; set it to the volts
// that just barely hold the lift still once you have measured that.
float    CASCADE_KG         = 0.0f;

double LIFT_LOAD_DEG  = 340.0;  // loading / matchload position
double LIFT_CARRY_DEG = 450.0;  // raised to carry and reorient

static const double LIFT_SIGN = -1.0;

// Voltage sign that RAISES the cascade. Negative on this robot, which is also
// the direction the ratchet on LCascade bites in. Everything that decides
// "is this command lifting or lowering" goes through this, so flipping it here
// flips the driver and cascade_pid() together.
//
// Plain double rather than const, to match the other tunables and to stay
// clear of the namespace-scope const linkage rules.
double CASCADE_UP_VOLT_SIGN = -1.0;

// Volts used to spin the active toggler through the slipping ratchet.
double CASCADE_TOGGLER_VOLT = 12.0;

// Travel limits, applied to every commanded target so a bad call cannot drive
// the lift into its hard stops. TODO: tighten MAX to the real top of travel.
static const double CASCADE_MIN_DEG = -1000;
static const double CASCADE_MAX_DEG = 3000;

// Lift position comes from the CascadeLift group, which holds only the three
// un-ratcheted motors. LCascade is excluded from that group precisely because
// its encoder stops tracking the lift the moment its ratchet slips -- folding
// it in would drift every reading by however far the toggler had been spun.
double cascade_position_deg() { return CascadeLift.position(degrees); }

bool cascade_at(double target_deg) {
  return fabs(target_deg - cascade_position_deg()) < CASCADE_SETTLE_DEG;
}

// ---------------------------------------------------------------------------
// The one place that decides which motors a cascade command is allowed to use.
//
// Raising: the three plus LCascade, so the ratcheted motor adds its torque.
// Lowering: the three only. Driving LCascade the other way would slip its
// ratchet and spin the ACTIVE TOGGLER instead -- the toggler would run every
// time the lift came down.
// ---------------------------------------------------------------------------
void cascade_drive(double volts) {
  if (fabs(volts) < 0.05) { cascade_hold(); return; }

  bool lifting = (volts * CASCADE_UP_VOLT_SIGN) > 0;
  CascadeLift.spin(fwd, volts, volt);
  if (lifting) {
    LCascade.spin(fwd, volts, volt);
  } else {
    // Coast, not hold: the lift is descending through this gearbox, so leave
    // it free rather than braked against the motion.
    LCascade.stop(coast);
  }
}

void cascade_hold() {
  CascadeLift.stop(hold);
  LCascade.stop(hold);
}

// Spin the active toggler. Forward slips the ratchet, so none of this reaches
// the lift; the other three motors brake-hold so the cascade cannot sag while
// the toggler runs.
void cascade_run_toggler(double volts) {
  CascadeLift.stop(hold);
  LCascade.spin(fwd, fabs(volts), volt);
}

void cascade_stop_toggler() {
  LCascade.stop(coast);
  CascadeLift.stop(hold);
}

void cascade_pid(double target_deg, float max_voltage, float timeout_ms,
                 float settle_error, float settle_time, vex::brakeType end_mode) {
  set_motion_label("cascade_pid");
  target_deg = clamp(LIFT_SIGN * target_deg, CASCADE_MIN_DEG, CASCADE_MAX_DEG);

  PID pid(target_deg - cascade_position_deg(),
          CASCADE_GAINS.kp, CASCADE_GAINS.ki, CASCADE_GAINS.kd,
          CASCADE_GAINS.starti, settle_error, settle_time, timeout_ms);

  while (!pid.is_settled()) {
    double error = target_deg - cascade_position_deg();
    double out = pid.compute(error) + CASCADE_KG;
    out = clamp(out, -(double)max_voltage, (double)max_voltage);
    // Routed so a downward correction never touches the ratchet motor.
    cascade_drive(out);
    task::sleep(10);
  }

  // Done: stop commanding the motors entirely so the built-in motor controls
  // (and the driver loop) own the lift again.
  CascadeLift.stop(end_mode);
  LCascade.stop(end_mode);
}

// ===========================================================================
// B. Object manipulation state machine
// ===========================================================================
StateMachine<ManipState> manip;

// Time allowed for a solenoid to finish moving before the step that depends on
// it. TODO: shorten/lengthen against the real cylinders.
static const int PISTON_ACTUATE_MS = 150;

// ---------------------------------------------------------------------------
// Load macro (driver Down button).
//
//   1. Loading pose -- claw open, claw assembly down, intake down, lift to
//      LIFT_LOAD_DEG.
//   2. Run the intake, clamp the claw 0.2 s later, stop the intake once the
//      claw has actually closed.
//   3. Raise to LIFT_CARRY_DEG, then raise the claw assembly.
//
// While this runs the driver control tasks stand down (see controls.cpp), so
// nothing fights it. Touching either lift button cancels it.
// ---------------------------------------------------------------------------
Macro loadMacro([]() {

});

void manipulator_init() {
  // Intake in, claw lowered.
  manip.onEnter(ManipState::IDLE, []() {
    Intake.stop(coast);
    ClawOpen.set(false);
    ClawClose.set(false);
    BackToggle.stop(coast);
  });
  manip.onEnter(ManipState::RELEASE, [](){
    Intake.spin(reverse,10*.12,voltageUnits::volt);
    ClawOpen.set(true);
    ClawClose.set(false);
  });
  manip.onEnter(ManipState::MATCHLOADING, [](){
    Intake.spin(fwd,12,voltageUnits::volt);
    ClawOpen.set(false);
    ClawClose.set(false);
    waitUntil(!Controller1.ButtonR2.pressing());
    Intake.spin(fwd,2,voltageUnits::volt);
    ClawOpen.set(false);
    ClawClose.set(true);
  });
  manip.onEnter(ManipState::FIELD_PICKUP, [](){
  Intake.spin(fwd, 12, voltageUnits::volt);
  ClawOpen.set(true);
  ClawClose.set(false);
  int waited = 0;
  while (ClawDistance.objectDistance(inches) > 1 && waited < 2000) {
    wait(10, msec);
    waited += 10;
  }
  Intake.spin(fwd, 2, voltageUnits::volt);
  ClawOpen.set(false);
  ClawClose.set(true);
});
  manip.onEnter(ManipState::CLOSED, [](){
    Intake.spin(fwd,2,voltageUnits::volt);
    ClawOpen.set(false);
    ClawClose.set(true);
  });
  manip.onEnter(ManipState::OPEN, [](){
    Intake.spin(fwd,2,voltageUnits::volt);
    ClawOpen.set(true);
    ClawClose.set(false);
  });
}

