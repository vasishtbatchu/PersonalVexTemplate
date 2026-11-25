# 4610J V5RC Template

Competition template for a 6-motor tank drive (2×11W + 1×5.5W per side, 480 rpm
on 2.75" wheels) with vertical + horizontal odometry wheels, 4 wall-facing
lidars, an intake, a PID-controlled cascade lift with a stack-facing claw
lidar, pneumatics, and an optional AI Vision sensor.
Built with VEXcode V5 (`gnu++11`, no exceptions).

## File map

| Module | What lives there |
|---|---|
| `include/robot-config.h` / `src/robot-config.cpp` | **Start here.** Every device, port, and robot measurement. |
| `tracking.h/.cpp` | Odometry (5 tracker layouts), EKF, MCL, `set_position`, distance-sensor resets, AprilTag resets. |
| `motion.h/.cpp` | PID motions, odometry motions, bezier trajectory follower, pure pursuit, condition-based drives. |
| `controls.h/.cpp` | Driver control: drive modes, `StateMachine<T>`, `Toggle`, `Macro`, driver task lifecycle. |
| `manipulator.h/.cpp` | Cascade lift PID + heights + lidar-guided raise, and the `ManipState` machine. |
| `ui.h/.cpp` | Brain-screen menu: auton selector, device tester, system panel, field view. |
| `autons.h/.cpp` | Auton routines + the selector table. |
| `PID.h/.cpp` | Generalized PID (error in → output out, settle/timeout exits built in). |
| `util.h/.cpp` | Angle reduction, clamps, voltage scaling helpers. |
| `main.cpp` | Competition callbacks only. |

## Conventions

* Field frame: X right, Y up, origin at the bottom-left corner, 0–144 in.
* Heading: 0° = +Y ("north"), **clockwise positive** — matches the V5 inertial.
* Robot frame: +y forward, +x right. Forward vector = `(sin θ, cos θ)`.
* `fieldInversion` odd mirrors every X coordinate and heading, so one auton
  file runs from both sides (`odom_reset_to(x, y, heading, 1)`).
* Voltages everywhere (12 V = full send). Timeouts in milliseconds.

## Spec → API map

### 1. Tracking
| Spec | API |
|---|---|
| 1.1 Set position (x, y, angle, inversion) | `set_position(x, y, heading_deg, inversion)` — `NAN`/`-1` keep current values. Legacy `odom_reset_to(...)` still works. |
| 1.2 Arc odometry, all tracker layouts | `ODOM_SETUP` in robot-config: `ZERO_TRACKER`, `HORIZONTAL_ONLY`, `VERTICAL_ONLY`, `HORIZONTAL_VERTICAL`, `HORIZONTAL_TWO_VERTICAL` (+`USE_WHEEL_HEADING`). |
| 1.3 EKF / MCL | `tracking_start(LocalizerMode::KALMAN)` or `::MCL` (150-particle filter). Switchable live from the SYSTEM tab. |
| 1.4 Distance resets w/ vector math | `distance_reset(resetX, resetY, maxDist, maxIncidence, gate)` — picks sensors by raycasting from the current estimate (quadrant + heading), max reliable distance, and incidence tolerance; applies via `set_position_raw`. Sensor count is driven by `DIST_SENSOR_COUNT` (4 on this robot; the claw lidar is deliberately excluded). |
| 1.5 AprilTag reset (AI Vision) | `apriltag_reset()` — set `ENABLE_AI_VISION 1`, fill `FIELD_TAGS` + `AIV_*` constants once the Override 26-27 field spec is out. |

### 2. Motion
| Spec | API |
|---|---|
| 2.1 PID drive / turn / swing | `drive(dist, heading, maxV, headingMaxV, timeout, settleErr, settleTime, chained, minV, gains…)`, `turn_to_angle(...)`, `swing_to_angle(angle, SwingSide::LEFT/RIGHT, ...)`. Generalized PID = `PID` class. |
| 2.2 Odometry motions | `drive_to_point`, `drive_to_pose` (boomerang), `turn_to_point`, `swing_to_point`. |
| 2.3 Trajectories | `drive_line(x, y, …)` (linear bezier) and `cubic_to_pose(dir, x, y, heading, chained, startControl, endControl, lookahead, …)`; both run through `follow_trajectory()` with an arc-length lookahead carrot. |
| 2.4 Pure pursuit | `pure_pursuit({{x,y,volts}, …}, lookahead)`. |
| 2.5 Condition-based | `drive_until(cond, dist, …)`, `turn_until(cond, angle, …)` — PID toward the target, exits **only** on the lambda or timeout: `drive_until([](){ return FrontDistance.objectDistance(inches) < 6; }, 48);` |

Chaining: pass `chained = true` (and usually a `min_voltage`) — the motion
exits on the perpendicular line through its target without braking so the next
motion blends in.

### 3. Drive controls
* `driveMode = DriveMode::TANK / ARCADE / SPLIT_ARCADE` (all voltage based,
  with deadband + curve exponent tunables).
* `StateMachine<Enum>` — bind an action per state, `set()` from anywhere;
  `manip` (see 3b) is the worked example, bound in `manipulator_init()`.
* `Toggle` + independent `toggle_control_task` — edge-detected pneumatic
  toggles; nothing blocks, and toggles re-sync with auton-set piston state.
* `Macro` — any lambda as a cancellable background routine
  (`exampleMacro.run()` on ButtonDown shows the pattern).

### 3b. Cascade lift + manipulator (`manipulator.h`)
A background PID task holds the lift at its target at all times, so it resists
sag and nothing blocks the caller.
```cpp
cascade_go_to(CascadeHeight::STACK_3);   // named height
cascade_go_to(742.0);                    // any position, motor degrees
cascade_wait_settled(2000);              // optional block
cascade_raise_until_clear();             // rise while the claw lidar sees the
                                         // stack, then ease off just past the top
cascade_manual(9.0);                     // driver jog; 0 hands back to the PID

manip.set(ManipState::INTAKING);         // intake in, claw down, lift stowed
manip.set(ManipState::MATCHLOADING);     // intake off, claw up, lift stowed
manip.set(ManipState::CLAMPED);          // close gripper, touch nothing else
manip_score(CascadeHeight::STACK_2);     // claw up + PID to that height
manip.set(ManipState::REJECTING);        // outtake; opens gripper only if claw is down
```

### 4. Brain screen UI (`ui_start()`, runs from power-on)
* **AUTON** — two-step touch selector:
  1. **List** — every routine with its name + description. A `>` marks the ones
     that have a path preview defined.
  2. **Preview** — tap a row and the field is drawn vectorially (tiles +
     perimeter, *no SD card image required*) with the route animating over it:
     the full path sits faint underneath, a bright trail draws in, and a cyan
     dot rides the head. Pick **RED** or **BLUE**, then **CONFIRM** to commit
     the routine *and* the alliance together (that sets the `alliance` global
     the colour-sort code reads). **BACK** discards, **REPLAY** restarts the
     animation. The physical bumper still cycles routines from the list view.

  To give a routine a preview, add an `AutonPathPoint[]` of field-inch
  waypoints in `autons.cpp` and reference it in `AUTON_TABLE` via
  `PATH_OF(...)`. See `PATH_1` for a worked example. Paths are display-only —
  the robot never follows them.
* **DEVICE** — every device with installed/missing status and a live value;
  tap a motor row to spin-test it and verify the encoder moves.
* **SYSTEM** — brain + controller battery, controller link, inertial heading /
  calibration status / recalibrate button, tracking-mode buttons, motor temps.
* **FIELD** — live pose, distance beams, EKF 3σ box, MCL particle cloud.

## Port map

| Port | Device | Notes |
|---|---|---|
| 1 / 2 / 3 | `LF` / `LC` / `LB` | left drive; LB is the 5.5W (18:1), others 6:1 |
| 4 / 5 / 6 | `RF` / `RC` / `RB` | right drive; RB is the 5.5W (18:1), others 6:1 |
| 7 | `Intake` | 6:1 |
| 8 / 9 | `LCascade` / `RCascade` | `CascadeLift` group, 18:1, RCascade reversed |
| 10 / 11 / 12 / 13 | `FrontDistance` / `BackDistance` / `RightDistance` / `LeftDistance` | wall lidars |
| 14 / 15 | `VerticalTracker` / `HorizontalTracker` | 2.75" tracking wheels |
| 16 | `ClawDistance` | stack-facing claw lidar (never used for localization) |
| 21 | `AIVision` | only compiled when `ENABLE_AI_VISION` is 1 |
| 17 | `Inertial` | **TODO** — not specified, placeholder |
| 18 | `VerticalTracker2` | **TODO** — unused; only for the H+2V odom setup |
| 3-wire A / B / H | `ClawPosPiston` / `ClawPiston` / `AutonButton` | **TODO** — confirm wiring |

## Driver controls (default bindings)

Hold-style (act only while held):

| Input | Action |
|---|---|
| Left stick Y / right stick X | split arcade drive (change with `driveMode`) |
| R2 | intake forward 100% |
| Left | intake reverse 100% |
| *(neither R2 nor Left)* | intake `stop(coast)` |
| R1 | `TogglePiston` energised (retracts on release) |
| L1 | raise the lift |
| L2 | lower the lift at 25% speed |
| *(neither L1 nor L2)* | lift `stop(hold)`, PID stood down |

Latching toggles (flip on each press, in their own loop):

| Input | Action |
|---|---|
| A | `ClawPiston` open / closed |
| B | `ClawPosPiston` up / down |
| X | `intakeLift` up / down |

Macro:

| Input | Action |
|---|---|
| Down | load macro (see below). Pressing L1 or L2 cancels it. |

**Load macro** (`loadMacro`, defined in `manipulator.cpp`):
1. Claw open, claw assembly down, intake down, lift to `LOADING_HEIGHT` (-340°).
2. Intake spins; 0.2 s later the claw closes; intake stops once the claw has
   actually closed (`PISTON_ACTUATE_MS`).
3. Lift rises to `LIFT_REORIENTATION_HEIGHT` (-540°), then the claw assembly
   raises. Manual control resumes immediately after.

While the macro runs, both driver tasks stand down so nothing fights it, and
the toggles re-sync to whatever state the macro left the pistons in.

> **Lift sign convention:** up is **negative** on this lift (`LOADING_HEIGHT`
> = -340, `LIFT_REORIENTATION_HEIGHT` = -540). Travel limits, the gravity
> feedforward `CASCADE_KG`, and the manual jog direction (`LIFT_UP_SIGN` in
> controls.cpp) all follow from that. If L1/L2 come out backwards on the real
> robot, flip `LIFT_UP_SIGN` and nothing else.

## Bring-up checklist (do these before trusting anything)

1. **Drive direction** — the reversal flags on the drive motors are a guess.
   Confirm that spinning both groups `fwd` moves the robot FORWARD, and that
   `get_leftdist()` / `get_rightdist()` both increase when it does, before
   running any auton.
2. **Unspecified ports** — tracker, inertial, and AI Vision ports are marked
   `TODO` in `robot-config.cpp`. Set them to the real wiring.
3. **Unknown measurements** — three values ship as placeholders and must be
   measured: `WHEEL_BASE` (unknown; unused by the active odom mode but used by
   pure pursuit), `HORIZ_TRACKER_FWD_OFFSET` and `VERT_TRACKER_RIGHT_OFFSET`
   (both 0 = "at the tracking center"). Zero offsets only skew tracking while
   TURNING — straight-line odometry is already correct.
4. **Distance mounts** — `DIST_SENSOR_MOUNT` values are guesses; measure them
   before trusting `distance_reset()`.
5. **Lift** — `CASCADE_HEIGHT_DEG[]`, `CASCADE_MAX_DEG`, `CASCADE_GAINS` and
   `CASCADE_KG` in manipulator.cpp are placeholders. Tune `CASCADE_KG` first
   (the volts that just barely hold the lift still), then kP/kD.
6. **Claw lidar** — tune `CLAW_DETECT_RANGE` against a real stack.
7. **Piston polarity** — flip `CLAW_POS_UP` / `CLAW_CLOSED` in robot-config.h
   if a solenoid is wired backwards; nothing else assumes a direction.
8. **Tune drive** — `DRIVE_GAINS`, `TURN_GAINS`, `SWING_GAINS`,
   `HEADING_GAINS`, `TURN_KS` in motion.cpp; EKF/MCL noise in tracking.cpp.

## ⚠ Behavior changes from the old template

* **Drive odometry uses only the 6:1 motors.** `LB`/`RB` are 18:1 cartridges
  on the same 480 rpm wheels, so their motor-degrees-per-inch differ from the
  6:1 motors; averaging all three would corrupt every distance. If all three
  share one ratio to the wheel, add them back in `get_leftdist()`.
* **Drive distances are real inches now.** The old `get_leftdist()` divided by
  the gear ratio instead of multiplying — every `drive(d, …)` physically moved
  ~0.56×`d`. Old tuned `drive()` distances in autons will now go ~1.78× as far,
  so re-verify each routine on a field. (Odometry-based moves like
  `drive_to_point` were already in true inches and are unaffected.)
* **Turning no longer teleports odometry.** The old arc math added +W/2 for
  *both* drive sides, which invented ~7.7 in of phantom forward travel per 90°
  turn. Fixed signs: left −W/2, right +W/2.
* `drive()` heading correction was hard-coded to 0 ("for tuning") — re-enabled.
* `cubic_to_pose` now mirrors the target heading too when `fieldInversion` is
  odd (control points used to bend the wrong way on mirrored sides).
* `cubic_to_pose` **reverse** heading control actually steers now — the old
  math left a constant ±180° heading error when driving backward, so reverse
  paths were mostly drive-PID luck. Re-verify every `cubic_to_pose(reverse, …)`.
* `set_position()` compensates `INERTIAL_SCALE` when writing the IMU rotation,
  so a set of 90° reads back as 90°.
* Removed dead/broken code: `Odom` class, `MotionChassis`/Ramsete profile
  (velocity math returned 0), `driveHeadingChange`, `driveChange`, old
  `swing()`, `turnToPoint` (→ `turn_to_point`), BMP-cycling auton selector.
  `pure_pursuit`'s `Point` struct is now `PathPoint`.

## Recommendations / future work

1. **Motion profiling + feedforward** — add trapezoidal velocity profiles with
   `kV/kA/kS` feedforward to the trajectory follower for repeatable fast paths
   (current follower is PID-on-distance).
2. **Slew-rate limit on driver control** to protect the 5.5W motors and reduce
   tipping (`DRIVE_RAMP_*` covers auton only).
3. **IMU scale auto-calibration routine** — spin 10× slowly, compute
   `INERTIAL_SCALE` automatically instead of hand-measuring.
4. **Wheel-diameter / tracker auto-cal** — drive a taped 96 in line, compare.
5. **SD-card logging** — log pose + motor temps + battery at 20 Hz to CSV for
   post-match debugging (`Brain.SDcard`).
6. **Color sort** — the alliance toggle is wired; add an optical sensor and a
   short state machine hooked into the lift/manipulator controls.
7. **Match timer + rumble cues** at 45/30/15 s in `controller_hud_task`.
8. **Angle-aware distance fusion for heading** — two sensors on one face can
   correct heading against a wall, not just x/y.
9. **Unit-test the math off-robot** — `tracking.cpp`'s odometry/raycast code is
   pure math; a tiny host-side test harness catches sign errors instantly.
10. When the Override field spec drops, fill in `FIELD_TAGS` and calibrate
    `AIV_FOCAL_PX` (image a tag at a known distance: `focal = px_width * dist / tag_size`).
