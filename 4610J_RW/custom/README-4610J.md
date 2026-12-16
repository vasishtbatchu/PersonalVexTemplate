# 4610J on RW-Template

Everything 4610J-specific is in `custom/`. RW's updater (`tools/update.sh`) replaces the files outside `custom/` and leaves this folder alone.

| File | What it holds |
|---|---|
| `include/robot-config.h`, `src/robot-config.cpp` | Ports, the claw pistons, lidar offsets, tracker setup, every RW setting |
| `include/field.h`, `src/field.cpp` | Our field frame: (0,0) bottom-left corner, (144,144) far right |
| `include/manipulator.h`, `src/manipulator.cpp` | Cascade lift with the ratchet routing, `cascade_pid`, `ManipState` machine, `Macro`, `Toggle` |
| `include/controls.h`, `src/controls.cpp` | Driver bindings, drive mode, controller HUDs |
| `include/ui.h`, `src/ui.cpp` | Brain screen: AUTON / DEVICE / SYSTEM / FIELD tabs |
| `include/autonomous.h`, `src/autonomous.cpp` | Auton table and routines, written with RW calls |
| `src/user.cpp` | Pre-auton, auton and driver entry points |
| `reference/4610J_WPI_autons.txt` | The old routines, not compiled, for rewriting with RW |

## Coordinates

RW's odometry is centered on the field (walls at +/-70.25) because its distance resets and MCL need that. Our frame is that shifted by 72 on each axis. Headings are the same in both: 0 faces +Y, clockwise is positive.

Any RW call that takes an X/Y goes through `field::`:

```cpp
field::setPose(85.5, 10.4, 180);
field::moveToPoint(93.5, 22, 1, 2000);
field::turnToPoint(84, 48, 1, 1000);
field::boomerang(84, 48, -1, -90, 0.3, 2500);
field::waitUntilNear(84, 48, 4);
followPath(field::pathFromPoints({{60, 24}, {60, 48}, {84, 72}}), 4000);
double x = field::x(), y = field::y(), h = field::heading();
```

Calls with no position in them, like `driveTo`, `turnToAngle`, `swing`, `runAsync` and `waitForMotion`, are the same in both frames, so you call them directly. A bare `moveToPoint`, `setPose`, `x_pos` or `y_pos` uses RW's center frame and will be 72" off.

## Speed changes and ramps (`speed.h`)

RW takes max volts once, when a motion starts. `custom/include/speed.h` adds what Route Studio needs to change it part-way through, and to set a speed ramp for one motion:

```cpp
speed::mark();                                  // measure from here
driveTo(30, 2000, false, 12);                   // first 30" at 12 V (chains at full power)
driveTo(speed::to(48), 2000, true, 6);          // the rest of the 48" at 6 V
speed::reset();

speed::mark();
runAsync([] { turnToAngle(90, 1000, false); }); // turns, swings, arcs, odom moves:
speed::waitTurned(45);                          // after 45 deg...
speed::handoff();                               // ...end that piece
turnToAngle(90, 1000, true, 6);                 // and finish at 6 V
speed::reset();

speed::slew(0.4, 0.6);                          // volts per 10 ms up / down for the next move
driveTo(48, 2000);
speed::reset();                                 // back to robot-config.cpp values
```

`speed::minVolts()` sets RW's `min_output`; RW only uses it while a motion chains (`exit = false`). `speed::accel()` / `speed::turnAccel()` set the profiled-motion acceleration.

## Brain screen

RW's `startAutonSelector()` is not called because it would draw over our menu. `runAutonomous()` runs whatever was confirmed on the AUTON tab.
