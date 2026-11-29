// ============================================================================
// custom/include/ui.h -- 4610J brain screen menu (replaces RW's selector).
//
// Four touch tabs:
//   AUTON  -- tap a routine to preview its path on the field, pick RED/BLUE,
//             then CONFIRM. BACK discards. The AutonButton bumper also cycles.
//   DEVICE -- every device: installed + live value; tap a motor to spin-test
//   SYSTEM -- batteries, controller link, IMU + recalibrate, odometry/MCL
//             status + START MCL, drive motor temperatures
//   FIELD  -- live top-down view in our 0..144 frame: robot, lidar beams,
//             MCL estimate and spread
//
// RW's startAutonSelector() is NOT used: it would draw over this menu.
// ============================================================================
#pragma once

void ui_start();  // launches the UI task once; safe to call again
