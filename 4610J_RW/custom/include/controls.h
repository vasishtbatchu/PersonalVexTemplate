// ============================================================================
// custom/include/controls.h -- driver controls + controller HUDs.
// Ported from 4610J_WPI. Driving goes through RW's driverTank/driverArcade,
// which apply driver_curve and driver_deadband from robot-config.cpp.
// ============================================================================
#pragma once

enum class DriveMode { TANK, ARCADE, SPLIT_ARCADE };
extern DriveMode driveMode;

// One drive update from the sticks. Called every loop by runDriver().
void drive_control_step();

// Manipulator + lift controls and the driver controller HUD run as tasks.
void driver_tasks_start();
void driver_tasks_stop();
bool driver_tasks_running();

// Controller readout during auton: auton name, X/Y and heading (our frame).
void auton_hud_start();
void auton_hud_stop();
