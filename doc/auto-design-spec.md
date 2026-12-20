# BIOBUZZ AUTO spec

Current behavior of the AUTO code, for the team's programmers. TeleOp is described in `teleop-spec.md`. Sources: the code; BIOBUZZ manual TU10 (Figures 9-2, 9-9, 9-10, 10-2, 11-1, G304, G402). Field positions are read off the manual figures, about ±2 in.

## Goals

1. One AUTO OpMode per alliance that works from either start, alone (SOLO) or with a partner (PAIR).
2. Auto adapts to the TeleOp subsystems: it aims with `ShotSolver` and fires with the `ShotController` shot sequence, like TeleOp, and uses the same shooting-zone geometry (`ShotZoneGeometry`). Only the camera is auto-only.
3. Always bank LEAVE and PARK. Shots are worth more, but they never put LEAVE/PARK at risk.

Non-goals (for now): scoring into FLOWERS (the robot collects POLLEN from FLOWERS, but has no mechanism to put NECTAR or POLLEN into a FLOWER at end game), NECTAR handling (robot cannot intake it), Limelight blob pipeline for POLLEN.

## AUTO

All numbers are placeholders until measured on the robot.

### Every shot, all slots

- **Shot spots:** with `FIXED_SHOT_SPOTS` (default) each CELL is shot from one fixed spot straight in front of it: the RIGHT CELL from start A, the LEFT CELL from start A mirrored onto the far wall (`SHOT_LEFT_*`, x 61.5 like start B to clear the back FLOWER). Off-axis zone points were not consistent enough. With it off, the zone logic below picks the spot.
- **Getting into the zone:** if the robot is already in the TeleOp shooting zone (distance ring + off-axis angle, `ShotZoneGeometry`), it does not drive. Otherwise it drives to the nearest point `ZONE_INSET_IN` (3 in) inside the zone edge (`ZoneTargets`). Those points are on our side of the middle line, at least `WALL_TURN_CLEAR_IN` from every wall, clear of FLOWERS, and in a pair at least `PARTNER_CLEAR_IN` (24 in) from the partner's start. The robot faces the CELL there so the fixed camera sees the HIVE.
- **Firing:** the TeleOp shot sequence (`ShotController`): the shot step first waits for the wheel to come within `SPINUP_TOLERANCE_RPM` of its target (at most `SPINUP_MAX_S`), then holds the shoot input, so the blocker opens and it feeds for `SHOOT_FEED_S`. It gives up if feeding has not started `SHOOT_TIMEOUT_S` after that. The turret aims from odometry (`ShotSolver`) at the CELL on the robot's side of the HIVE; zone points for a CELL are always on that CELL's side, so that is the CELL the auto means to hit. The wheel runs for the whole auto.
- **After a burst:** each HIVE tips at a slightly different speed, so there is no fixed wait. SOLO, when our balls should have tipped it (3 for the first tip, then 8), keeps watching until the camera sees the tip, at most `TIP_WATCH_S` (1.5 s), then plans the next trip. PAIR does not wait. The first burst always tips it (4 balls onto the 3 NECTAR), so after it the robot takes it that the CELL tipped whatever the camera shows (`ASSUME_FIRST_TIP`), and ignores the camera for `FIRST_TIP_CAMERA_GRACE_S` (3 s) while the HIVE swings. After later bursts, with no camera read since the burst, the robot goes by its ball count.
- **Tip mid-burst:** feeding stops at once and the shot step ends (the turret cannot swing across: `ShotSolver` aims at the CELL on the robot's side). SOLO finishes the burst at the other CELL's zone; PAIR holds the rest until its own CELL is up again. Balls are estimated from the feeding time: 4 x (time fed / `SHOOT_FEED_S`) went into the old CELL, and the finishing burst counts only the rest toward the next tip.
- **Time budget:** a cycle starts only if collecting, the shot, the drive to park and a margin all fit in the time left.
- **End of auto:** with `RESERVE_TIME_LEFT_S` (6 s) left, whatever is running is dropped and the robot parks.
- **Turning near walls:** the robot never turns with its centre closer than `WALL_TURN_CLEAR_IN` (13.5 in) to a wall. It moves straight off the wall first, or finishes the turn before moving in.
- **GARDEN off:** `GARDEN_ENABLED` is false (collecting there was unreliable), so the GARDEN is never chosen and the routes below skip it; the next source moves up. Turn it on to get the GARDEN steps back.
- **At a FLOWER:** the arm starts down `FLOWER_ARM_DELAY_S` after the robot sets off, so it lowers while driving to the line-up point `FLOWER_LINE_UP_IN` short of the FLOWER; there it only waits out what is left of that delay plus `FLOWER_ARM_DOWN_S`. It then pushes straight in under fixed power (`FLOWER_PUSH_POWER`, no Pedro path, so no easing in), sits `FLOWER_COLLECT_S` with the intake running, pushes back `FLOWER_BACK_ARM_DOWN_IN` with the arm still down, then raises the arm, which keeps rising while the robot drives to the shot. No side-to-side shake.
- **Between collecting and shooting:** after each collect (FLOWER or GARDEN) the intake switches to `INTAKE_ONLY` (roller at `IntakeConstants.INTAKE_ONLY_POWER`, 0.5; transfer stopped) until the shot feeds, and turns off after the burst. TeleOp never uses this mode.

### SOLO (start A)

1. Shoots the pre-loads from the start, in Zone A.
2. Before each later shot, collects at the nearest unused source, then shoots whichever CELL is up.
3. No tip: GARDEN, shoot in Zone A, wall FLOWER, shoot in Zone A, park.
4. Pre-loads tip: GARDEN, shoot in Zone B, back FLOWER, shoot in Zone B (that tips it), then the wall FLOWER and a shot in Zone A if it fits, otherwise park.

### SOLO routes (init menu X)

X cycles through three SOLO routes, by what the partner agreed to do in AUTO (`AutoSelection.SoloRoute`):

| Route | When | Sources |
|---|---|---|
| STANDARD | default; the section above | nearest unused source each cycle, GARDEN per `GARDEN_ENABLED` (off on the v1 robot) |
| PARTNER_STAYS | partner keeps its pre-loads and does not shoot | GARDEN, back FLOWER, wall FLOWER; GARDEN off: wall FLOWER, back FLOWER (fixed) |
| PARTNER_PILE | partner parks and leaves its 4 pre-loads for us; only while `GARDEN_ENABLED` | GARDEN, back FLOWER, partner POLLEN, wall FLOWER (fixed) |

Both partner routes use the camera check below and follow `GARDEN_ENABLED` (off on the v1 robot, whose GARDEN intake is unreliable; the v2 fix is not guaranteed). With it off, PARTNER_STAYS takes the wall FLOWER, then the back FLOWER (`PARTNER_STAYS_NO_GARDEN_SOURCES`; two tips), and PARTNER_PILE is not offered, since collecting the partner's POLLEN off the floor is the same intake job as the GARDEN (X skips it; one picked earlier falls back to PARTNER_STAYS). Picking a route sets the cycles to the length of its list.

**PARTNER_STAYS** (16 POLLEN: up to two tips): pre-loads at the RIGHT CELL (tip 1); GARDEN, shoot LEFT; back FLOWER, shoot LEFT (8: tip 2 assumed); wall FLOWER, drive to the RIGHT CELL, camera check (tip 2 seen: shoot RIGHT, 4 of 8; LEFT still up: drive back and shoot LEFT for tip 2); park.

**PARTNER_PILE**. The partner does not shoot in AUTO: it parks against our alliance wall (x 0) just beyond the wall FLOWER (about y 55..75) and leaves its 4 pre-load POLLEN on the far side of its robot. We then have all 20 POLLEN for three tips (3 + 8 + 8). Route (`PILE_SOURCES`, fixed order; offered only while `GARDEN_ENABLED`):

| Step | Does | Up CELL / count |
|---|---|---|
| 1 | Pre-loads at the RIGHT CELL (start A) | tip 1 (always, `ASSUME_FIRST_TIP`) |
| 2 | GARDEN, shoot the LEFT CELL | 4 of 8 |
| 3 | Back FLOWER, shoot the LEFT CELL | 8: tip 2 assumed |
| 4 | Partner's POLLEN (`PILE_*`: line up, drive over it, leave via `PILE_EXIT`), drive to the RIGHT CELL | |
| 5 | **Camera check** on arrival: tip 2 seen -> shoot RIGHT; LEFT still up -> drive back and shoot LEFT (tip 2) | |
| 6 | Wall FLOWER, shoot whichever CELL is up; park | tip 3 if all went in |

Cycles that do not fit in the time left are skipped (a cheaper later one may still run); the park is always banked.

**Camera check (`CAMERA_CHECK`, on; `USE_CAMERA` stays off).** The camera never changes the up CELL while driving or shooting; main turned the always-on camera off because a late read undid the first tip. Instead it is consulted once, when the robot arrives to shoot after a tip that was only assumed from the ball count (never the first tip). Once `CAMERA_CHECK_SETTLE_S` (1.5 s) has passed since the burst, so the HIVE has stopped moving, a camera view held steady for `CAMERA_CHECK_STEADY_S` (0.3 s) decides: the CELL we took to be down still up means the tip did not happen, so it is undone and the robot drives to that CELL to shoot; the new CELL up confirms it. With no clear view within `CAMERA_CHECK_WAIT_S` (0.6 s) the assumption stands. All three are placeholders. The check runs on the two partner routes and in PAIR (where it also tells a robot holding fire that its CELL is up again); `CAMERA_CHECK_ALL_ROUTES` turns it on for STANDARD too (off, so the routes tuned for Ottawa run exactly as before, without reading the camera).

**Placeholders and a tight spot.** The pile and exit poses come from a match photo, not a measurement: agree the spot with the partner and measure it. With them, the drive from the pile back to the RIGHT CELL bulges toward our wall around the HIVE (`AROUND_HIVE_X` 20) and passes about 1 in from a partner parked at x 0..18 near y 70. Check the real positions before using this in a match; the partner may need to park nearer the audience or further along the wall.

### PAIR (partner shoots too): each robot takes care of its own zone

The simplest safe option: we do not know the partner's auto, so we never drive into its zone. We shoot only our own CELL (start A: Zone A, start B: Zone B), collect only our side's sources, and hold fire while our CELL is facing down. The start is picked by hand: the stronger robot of the pair takes start A (it shoots first), the weaker takes start B. Every match starts with the RIGHT CELL up (manual 10.3.1), which is Zone A's: start A shoots at once, start B waits for the tip.

- **The partner's pre-loads are assumed reliable** (decided 2026-12-20): they always tip the HIVE, so the camera is not needed for that first tip. Every later wait for our CELL uses the camera.
- **From A (the stronger robot; owns tips 1 and 3, both in Zone A):** pre-loads in Zone A (tip 1, assumed); then our CELL is down. Collect at the GARDEN (if `GARDEN_ENABLED`; otherwise the wall FLOWER now and no tip 3), drive to Zone A and hold fire there until the camera shows our CELL up (the partner's tip 2) (camera check: steady for `CAMERA_CHECK_STEADY_S`, at least `CAMERA_CHECK_SETTLE_S` after our last burst); then shoot (4 of 8); wall FLOWER, shoot in Zone A (8: tip 3); park.
- **From B:** wait `PAIR_PARTNER_PRELOAD_S` (5 s, placeholder: the partner's spin-up, burst and tip) from the start, then take it that the partner's pre-loads tipped the HIVE and shoot ours into Zone B, without the camera. Back FLOWER, shoot in Zone B (8: the next tip is assumed); park. Any shot while our CELL is believed down waits for the camera as from A.
- **If our CELL never comes up:** the reserve window parks us with the balls on board for TeleOp.
- As a backstop, no shooting point is within `PARTNER_CLEAR_IN` of the other preset.

Tip 2 (Zone B, 8 balls) is the partner's: from B, its pre-loads and the back FLOWER. With a weak partner that may not come, and the robot at A then holds its GARDEN load until the park; balls stay on board for TeleOp. Two strong robots can make three tips (A: 3 + later 8, B: 8), if the time allows.

## v2 robot features (branch `bot-v2`)

`bot-v2` runs the current robot unchanged with every v2 feature off; turn them on one at a time as the hardware arrives. All flags are `@Configurable` (Panels).

| Feature | Flag (default) | What it does when on |
|---|---|---|
| Hood | `HoodConstants.HOOD_ENABLED` (false) | The hood follows the shot table (`ShotSolver.hoodAngle`) in TeleOp and Auto, and a shot waits until the commanded position has been steady for `HOOD_SETTLE_S`. Servo name `HOOD_SERVO_NAME` and the range `HOOD_DOWN_POSITION` / `HOOD_UP_POSITION` are placeholders: set them before turning it on. |
| Fire gate (wheel speed) | `ShooterConstants.WAIT_FOR_SPEED` (false) | The blocker opens only once the wheel is within `READY_TOLERANCE_RPM` of its target. Off: `Shooter.isAtTargetRpm()` is always true, as on `main`. |
| GARDEN in auto | `AutoConstants.GARDEN_ENABLED` (false) | The GARDEN is a cycle source (needs the v2 intake; not guaranteed). Off: skipped; SOLO PARTNER_PILE is not offered. |
| Butterfly pods | `ButterflyConstants.ENABLED` (false) | TeleOp: pods down and tank drive while face-the-stick drive is held (see `teleop-spec.md`). Raised at init and stop, so AUTO always has them up. Servo names and positions are placeholders. |
| Shoot anywhere in the zone | `AutoConstants.FIXED_SHOT_SPOTS` (true) | Set false: shoot from where the robot is if it is in the zone, else from the nearest zone point. The zone grows with the calibrated shot table rows (and the hood); measure `ZONE_MAX_OFF_AXIS_DEG` too. |

Not yet in code: free heading at zone points for routes without a camera check (useful with the 360 deg turret), shoot on the move.

Calibration: `Test: Shot Calibration` (Test group) runs the normal TeleOp plus operator d-pad (RPM trim), bumpers (hood, moved only with `HOOD_ENABLED`), A (record a row with distance, RPM, hood and off-axis angle; also in the robot log as "SHOT ROW") and X (back to the table). Distance is from odometry, so start at a start preset or reset the pose at a reset spot. Record rows at the nearest and farthest distances you want: they set the zone.

## Field and frame

- Frame = repo frame: origin at the lower-left corner, inches, +X toward blue, +Y away from the audience, heading 0 = +X, CCW positive. Bottom edge = audience wall (confirmed by the team). Red alliance area is on the left.
- All routines are written for RED. Blue = red rotated half a turn about the field centre:
  `x' = 144 - x`, `y' = 144 - y`, `heading' = heading + 180`.
- Verified against the manual figures (red frame):

| Item | Position |
|---|---|
| Red GARDEN | bottom-left corner on the audience wall, x about 0-23 |
| Red LOADING ZONE | red wall, x about 0-11, y about 96-119 |
| FLOWERS | (0,48), (48,144), (95.5,0), (144,95.5); each about 6 in. wide |
| Red HIVE cells | x about 59; y about 61 (RIGHT, near audience) and y about 88 (LEFT) |
| Red CELL up at start | RIGHT (y about 61) |

- Starting rules (G304): fully inside own columns (red x <= 72), touching the perimeter wall, not touching a FLOWER scoring volume, not in the LOADING ZONE, touching exactly 4 pre-load POLLEN, motionless after INIT.
- Both robots start at 0:00 and cannot talk to each other; the slot (SOLO or PAIR) and our start are agreed with the partner team before the match.
- Both robots shoot into the same alliance HIVE. A partner's shots can tip it, so the up-CELL can change at any moment.

## Start presets (red frame, robot 17 in. wide x 18 in. long)

`StartPreset`, poses in `AutoConstants` (red); blue is the half-turn above.

| Preset | Pose (x, y, deg) | Footprint | Notes |
|---|---|---|---|
| A | (60, 9, 90) | x 51.5-68.5, y 0-18 | audience wall, back to the wall, centred in the tile, facing the AUDIENCE (RIGHT) CELL 52 in away; clear of GARDEN and LOADING ZONE |
| B | (61.5, 135, 270) | x 53-70, y 126-144 | far wall, back to the wall, facing the FAR (LEFT) CELL 47 in away; FLOWER at x 45-51 and column C (<= 72) allow centre x 59.5-63.5 |

Blue: A -> (84, 135, 270); B -> (82.5, 9, 90). Both starts face the HIVE so the fixed camera watches it from the start, and both are inside the shooting zone for the CELL they face (B only just: 47 in against a 46.5 in edge with the current shot table).

## Init menu (gamepad 1, in `init_loop`)

The alliance is the OpMode (`Auto: Red` / `Auto: Blue`), so the right TeleOp is preselected.

| Input | Control | Default |
|---|---|---|
| Start preset | D-pad left/right (A / B) | A |
| Slot | A cycles SOLO / PAIR; SOLO also sets start A | SOLO |
| Cycles | D-pad up/down, 0-4 | `DEFAULT_CYCLES` (3) |
| SOLO route | X cycles STANDARD / PARTNER_STAYS / PARTNER_PILE; sets the cycles to the route's list | STANDARD |

There is no up-CELL override: which CELL is up at the start comes only from the camera (during init), else RIGHT as the manual sets up every match. Telemetry shows the selection, the exact coordinates to place the robot at for this alliance, what PAIR will do from this start, and warnings: a start that does not match the slot; a start outside the zone; a CELL with no usable zone point; poses past our side of the field (G402). Selections are statics in `AutoSelection`, so they persist between matches until the app restarts or code is deployed.

## Robot and camera

- Holds 4 balls; no NECTAR intake.
- One Limelight 3A, fixed on the chassis facing forward (`CAMERA_YAW_DEG` = 0, to confirm), no pan servo. Only the auto reads it (`AutoOpMode` builds its own `Vision`; it is not part of `Robot`), and only to learn which CELL is up. `USE_CAMERA` = false, or no Limelight in the configuration, runs the auto on the ball count alone. It sees the HIVE only while the chassis faces it: at the start and in the zone (before firing, during the burst, after it), not while collecting or driving. Redirecting mid-drive on a tip seen en route is not possible.

## Open items (measure on the robot)

- Shot table rows and the zone angle limit (`ZONE_MAX_OFF_AXIS_DEG`); they decide where the zone points are.
- Average drive speed (`AVG_SPEED_IN_PER_S`), `BURST_S`, `TURN_S`, FLOWER times: from the `AutoStep` log lines of a timed practice run.
- `TIP_WATCH_S`: above the slowest tip seen. `SHOOT_FEED_S`: long enough for 4 balls (it also sets the ball estimate after a cut-short burst).
- Blocker: measured about 0.25 s open on the old branch; TeleOp's `IntakeConstants.BLOCKER_OPEN_TIME_MS` is 200 ms.
- `WALL_TURN_CLEAR_IN` with the real bumpers; camera view of the CELL tags from both starts (Hive Vision test OpMode).
