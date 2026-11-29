// ============================================================================
// custom/src/user.cpp -- 4610J competition flow on RW.
//
// RW's src/vexcode/main.cpp calls these:
//   pre_auton  -> runPreAutonomous()
//   autonomous -> runAutonomous()
//   usercontrol-> runDriver()
// ============================================================================
#include "vex.h"
#include "motor-control.h"
#include "driver-control.h"
#include "drive-log.h"
#include "../include/autonomous.h"
#include "../include/robot-config.h"
#include "../include/field.h"
#include "../include/manipulator.h"
#include "../include/controls.h"
#include "../include/ui.h"

void runAutonomous() {
  driver_tasks_stop();
  auton_hud_start();
  run_selected_auton();   // picked on the brain screen AUTON tab
}

void runDriver() {
  auton_hud_stop();
  cancelMotion();              // in case auton left an async motion running
  stopChassis(coast);
  heading_correction = false;
  driver_tasks_start();        // manipulator/lift controls + controller HUD

  while (true) {
    drive_control_step();      // drive mode set in controls.cpp
    wait(10, msec);
  }
}

void runPreAutonomous() {
  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();

  manipulator_init();
  ui_start();                  // brain screen menu runs from power-on
  manip.set(ManipState::CLOSED);

  inertial_sensor.calibrate();
  // Lift zero is wherever it sits at power-on: start fully retracted.
  cascade_reset();
  horizontal_tracker.resetPosition();
  vertical_tracker.resetPosition();
  while (inertial_sensor.isCalibrating()) {
    wait(10, msec);
  }

  // RW odometry (setup picked by using_horizontal_tracker / using_vertical_tracker).
  startOdometry();
  // Until an auton calls field::setPose(), assume the field center facing +Y.
  field::setPose(72, 72, 0);

  if (use_mcl) field::startMclOnce();

  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("Calibrated");
  controller_1.rumble("-");
}
