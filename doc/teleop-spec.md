# BIOBUZZ TeleOp spec

Current behavior of the TeleOp code (`TeleOp: Red` / `TeleOp: Blue`: `opmodes/teleop/MatchTeleOp`, `Robot.update()`, `controls/Controls`), for the team's programmers. AUTO is in `auto-design-spec.md`. Numbers marked CALIBRATE or placeholder have not been measured.

## Start

- **Pose:** if AUTO for the same alliance ran within `PoseHandoff.MAX_AGE_S` (60 s), TeleOp carries on from the pose AUTO ended at. Otherwise it assumes the robot is at the start preset last picked on the AUTO init menu (A unless changed), placed as for AUTO; telemetry says which.
- **Shooter:** the wheel is enabled at START and runs for the whole TeleOp at the target speed (below). There is no idle or pre-spin logic.
- The pose is in the shared red field frame (see `auto-design-spec.md`, "Field and frame"); everything that aims depends on it.

## Driving

- **Field-centric mecanum** from the driver's left stick (move) and right stick X (turn). Travel follows a power curve (`ControlsConstants.DRIVE_EXPONENT`, 1.5) for finer control at low stick. Blue's sticks are turned around, so "forward" is away from the drivers on both alliances.
- **Face-the-stick drive:** while the driver holds the right stick Y past `BUTTERFLY_THRESHOLD` (0.8), the robot turns to face the left stick's direction (stick up) or turns its back to it (stick down) and drives that way. Travel is scaled by the cosine of the heading error, so it slows while still turning. Settings: `DriveConstants.FACE_STICK_KP` (1.0, CALIBRATE), `FACE_STICK_MAX_TURN` (0.8), `FACE_STICK_DEADBAND` (0.2: inside it the robot keeps its heading). Despite the constant's name there are no butterfly pods; the mecanum wheels stay down.
- **Heading:** from the goBILDA Pinpoint, not the hub IMU.

## Butterfly pods (v2, `ButterflyConstants.ENABLED`, off)

On v2, while the driver holds face-the-stick drive (right stick Y) the pods go down and the robot drives as a tank: it turns to face the stick (or turns its back to it) and drives only along its own axis, scaled by the cosine of the heading error (`Drivetrain.driveTank`). Releasing raises them. They are also raised at init and at stop, so AUTO (which strafes) always has them up. Servo names (`leftButterfly` / `rightButterfly`) and positions are placeholders. Off, or servos not configured: face-the-stick drive with the mecanum wheels, as on v1.

## Pose resets

- **D-pad right / left (either gamepad):** the robot is at the reset spot on the drivers' right / left; the pose is set there (`ControlsConstants.RESET_RIGHT_*` (34.6, 9, 90) / `RESET_LEFT_*` (34.6, 135, 270), red; mirrored for blue). Use it when odometry has drifted and the aim is off.
- **Driver back / share:** the robot is squared up facing away from the drivers; only the heading is reset (`RESET_HEADING_H`, 0 for red), x and y are kept. Fixes field-centric drive without moving the pose.

## Aiming

- **Automatic (default):** `ShotSolver` aims from odometry only (no camera in TeleOp). It assumes the CELL on the robot's side of the HIVE (the nearer one, with hysteresis) is up and points the turret at it, with angular-velocity feedforward and a small lead (`TurretConstants.AIM_LEAD_SECONDS`, 0.03 s). Wheel speed (and hood, see below) come from the shot table for the distance; outside the table, `MANUAL_RPM` (3350). The table has one row (52.5 in, 3350 rpm), so today every distance gets 3350 rpm.
- **Turret trim:** `HOLD_TRIM_DEG` (2) always, plus `SHOOT_TRIM_DEG` (3) while feeding, against the servo gears sagging under load.
- **Manual:** the operator's right stick button toggles auto / manual. In manual the operator's right stick X turns the turret and the wheel runs at `MANUAL_RPM`.
- **RPM trim:** operator d-pad up / down adds / takes `MANUAL_RPM_STEP` (50) per press, in both modes. There is no limit on the trim.

## Shooting

- Hold either right trigger (tap, with `SHOOT_ON_TAP`, the default: see Shooting help). The sequence (`ShotController`) is IDLE until the wheel is at speed, then BLOCKER_OPEN for `BLOCKER_OPEN_TIME_MS` (200 ms), then SHOOTING: the transfer and intake feed at full power until the trigger is released. Releasing drops straight back to IDLE and closes the blocker.
- **Wheel at speed:** with `ShooterConstants.WAIT_FOR_SPEED` off (the current robot), it always counts as at speed, so the sequence never waits for the wheel. On, it waits until the wheel is within `READY_TOLERANCE_RPM` (50).
- **Hood:** with `HoodConstants.HOOD_ENABLED` off (the current robot), the hood is never moved. On (v2), it follows the shot table and the sequence also waits for it to settle (`HOOD_SETTLE_S`).
- With the shooting help on (below, the default) the robot decides when a shot goes; with it off, nothing else gates a shot.

## Shooting help (ShootGateConstants, on by default)

**Intended driving pattern (with the help on):** the driver drives to the UP side and intakes; the drive coach counts how many POLLEN the HIVE still needs and calls how many to pick up, so the robot never carries more than will be used; the robot decides when a shot can score and gets ready for it; the driver presses shoot (with `SHOOT_ON_TAP`, a single tap). The robot has no ball sensor: a burst empties whatever is on board.

The target design: the driver drives to the up side and intakes; the robot decides when a shot can score and gets ready for it; the driver only presses shoot. Which CELL is up is the driver's job: the robot always aims at the CELL on its side of the HIVE, and the camera is only used to veto a shot it can see would go into a CELL facing down (`CAMERA_VETO`). Every part is on by default, on the current robot too (decided 2026-12-20: run it, see how it works, find the gaps); each has its own flag to turn it off. The zone is only as big as the shot table's calibrated rows: with today's single row it is a ring 2 x `ShotTableConstants.OUT_OF_RANGE_MARGIN_IN` (12 in) wide around 52.5 in from the CELL, and with `ZONE_GATES_SHOT` shots only go from inside it. Raise that margin in Panels to try the help before the table is calibrated.

Everything is decided from the robot's own sensors and the fixed field geometry; the camera can only veto (below):

| Part of "ready" | From |
|---|---|
| In the shooting zone | odometry pose vs the CELL's known field position: distance inside the calibrated table range (+ margin) and the shot within `AutoConstants.ZONE_MAX_OFF_AXIS_DEG` of the CELL's opening, with hysteresis (same test as AUTO) |
| Wheel at speed | shooter encoder vs target, within `ShooterConstants.READY_TOLERANCE_RPM` |
| Turret on target | bearing from the pose vs the turret's commanded angle, within `AIM_READY_DEG` for `AIM_SETTLE_S` (servo has no feedback); manual aim always counts as on target |
| Hood settled (v2) | commanded position steady for `HoodConstants.HOOD_SETTLE_S` |
| Robot slow enough | odometry speed < `MAX_SPEED_IN_PER_S`, turn < `MAX_TURN_DEG_PER_S` |
| Loaded | no ball sensor: intake ran `REARM_INTAKE_S` since the last shot, or the robot left the zone |

All of it is only as good as the odometry pose; the reset buttons fix drift.

- **`FIRE_GATE`:** the blocker opens only when wheel, turret, hood and motion are OK, and the same check runs before every ball: if it fails mid-burst, feeding pauses until it passes.
- **`ZONE_ENABLED`:** the zone and the ready signal (above). Ready = in the zone, loaded and (with `FIRE_GATE`) set up. Rumble on both gamepads when it becomes ready (`READY_RUMBLE_MS`, cooldown), LED green ready / red not (`READY_LED`), telemetry "READY" or why not.
  - `ZONE_GATES_SHOT` (on): holding shoot before ready waits; the shot goes the moment the robot is ready. Off: shoot fires anywhere, as before.
  - `PRESPIN_IN_ZONE` (on): the wheel spins only in the zone or while shooting, and not while reloading. Off: it runs all TeleOp, as before.
- **`CAMERA_VETO` (acts only while `ZONE_ENABLED` or `FIRE_GATE` is on):** the camera never decides "ready", but if it sees the CELL we aim at facing down (or the other CELL up), the robot is on the down side: not ready, telemetry "camera sees our CELL down: drive to the other side", and with `FIRE_GATE` feeding pauses, which also stops a burst the moment the HIVE tips. With no camera view nothing changes. The camera is fixed to the chassis, so it only sees the HIVE when the robot faces it: it catches the mistake sometimes, not always. The veto holds `CAMERA_VETO_HOLD_S` (0.5 s) after the last such view; a clear view of our CELL up ends it. The Limelight is only read in TeleOp while the veto is active.
- **`SHOOT_ON_TAP`:** a tap of the shoot trigger (either gamepad) arms the shot; the robot fires the moment it is ready and finishes the burst by itself (`TAP_FEED_S` of feeding, 1 s placeholder, or `TAP_PULSES` pulses with `PULSE_FEED`). Another tap cancels; telemetry shows "Shot armed". Off: hold to shoot, release to stop, as before.
- **`PULSE_FEED`:** one ball per transfer pulse (`PULSE_ON_MS`, rest `PULSE_OFF_MS`), the next only once the wheel is back at speed. Off: continuous feed, as before.

AUTO is not affected by any of these.

## Intake and FLOWER arm

- **Either left trigger:** intake (roller full, transfer 0.6).
- **Either left bumper:** reverse (roller and transfer full reverse).
- **While a shot feeds:** the shot sequence takes over the intake and transfer; the requested intake is ignored until the trigger is released.
- **Y (either gamepad):** toggles the FLOWER arm up / down. It starts up.

## Controls

| Control | Driver (gamepad 1) | Operator (gamepad 2) |
|---|---|---|
| Drive (field-centric) | left stick move, right stick X turn | - |
| Face-the-stick drive (hold) | right stick Y up (face) / down (back to it) | - |
| Shoot (hold) | right trigger | right trigger |
| Intake (hold) | left trigger | left trigger |
| Reverse intake (hold) | left bumper | left bumper |
| FLOWER arm toggle | Y | Y |
| Auto / manual aim | - | right stick button |
| Manual turret | - | right stick X |
| RPM trim +/- 50 | - | d-pad up / down |
| Reset pose to right / left spot | d-pad right / left | d-pad right / left |
| Reset heading only | back / share | - |

## Free buttons (to agree with the drivers)

Not used by TeleOp today: driver A, B, X, right bumper, d-pad up / down, stick buttons; operator A, B, X, right bumper, left stick, stick buttons except the right one (auto / manual aim). `Test: Shot Calibration` uses operator A, B, X and right bumper for itself.

## Known gaps

- **Which CELL is up is never checked (by design):** the drivers drive to the up side; the turret aims at the CELL on the robot's side.
- **Shooting help on a one-row table:** the zone is a 12 in ring, so the help blocks most shots until the table is calibrated or `OUT_OF_RANGE_MARGIN_IN` is raised. `Test: Shot Calibration` bypasses the help so it can shoot anywhere.
- **Shot table:** one placeholder row; calibrate with `Test: Shot Calibration` (see `auto-design-spec.md`, "v2 robot features").
- **Reset spots:** `RESET_*` comments say they default to AUTO's start presets, but x is 34.6 while the presets are at x 60 / 61.5. Check which is right before relying on the reset.
- `IntakeConstants.FLOWER_SHIFT_IN_TELEOP` exists but nothing reads it.
