// ============================================================================
// main.cpp -- competition entry points. Everything else lives in its module:
//
//   robot-config.*  devices, ports, robot constants        <- start here
//   tracking.*      odometry / EKF / MCL / wall+tag resets
//   motion.*        PID, odometry, trajectory, pursuit motions
//   controls.*      driver control, state machines, toggles, macros
//   ui.*            brain screen menu (auton selector, device tester, ...)
//   autons.*        the routines + selector table
// ============================================================================
#include "vex.h"

void pre_auton(void) {
  ClawPosPiston.set(CLAW_POS_DOWN);
  manip.set(ManipState::CLOSED);
  TogglePiston.set(true);

  Inertial.calibrate();
  DriveL.resetPosition();
  DriveR.resetPosition();
  HorizontalTracker.resetPosition();
  VerticalTracker.resetPosition();
  VerticalTracker2.resetPosition();
  // Lift zero is wherever it sits at power-on, so start the match with the
  // cascade fully retracted.
  CascadeLift.resetPosition();
  LCascade.resetPosition();   // standalone: not part of the group

  waitUntil(!Inertial.isCalibrating());
  Controller1.Screen.clearScreen();
  Controller1.Screen.setCursor(1, 1);
  Controller1.Screen.print("Calibrated");
  Controller1.rumble("-");

  // Dead-reckoning from power-on; autons set the real pose + localizer mode
  // through odom_reset_to()/startKalman(), and the SYSTEM tab can switch too.
  tracking_start(LocalizerMode::KALMAN);
}
void run_auton() {
  driver_tasks_stop();
  auton_hud_start();
  auton_6();   // or AUTON_TABLE[selectedAuton].run()
}

void autonomous(void) {
  run_auton();
  /*if (selectedAuton >= 0 && selectedAuton < AUTON_COUNT) {
    AUTON_TABLE[selectedAuton].run();
  }*/
}

void usercontrol(void) {
  ClawPiston.set(false);
  driver_tasks_start();
  while (true) {
    wait(100, msec);
  }
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  controls_init();      // driver-side bindings
  manipulator_init();   // manipulation state machine (no lift task)
  ui_start();           // brain screen menu runs from power-on

  pre_auton();

  while (true) {
    
    wait(100, msec);
  }
}
