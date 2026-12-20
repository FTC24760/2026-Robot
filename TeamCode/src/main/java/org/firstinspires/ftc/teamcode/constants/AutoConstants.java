package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.utils.CellSide;

/**
 * Every autonomous setting, including every robot pose the auto drives to.
 *
 * Coordinates, in inches, as in Figure 10-2 of the manual (red on the left, audience at
 * the bottom):
 *   origin  the corner between the red ALLIANCE AREA wall and the audience wall
 *   +X      across the field toward blue
 *   +Y      away from the audience
 *   heading degrees, 0 = facing +X (toward blue), counter-clockwise positive
 * Every routine is written for RED. The field is the same for blue turned half a circle
 * about its centre, so blue poses are worked out automatically.
 */
@Configurable
public class AutoConstants {
    // Aiming is from odometry, as in TeleOp (ShotSolver: turret at the CELL on the robot's
    // side of the HIVE, wheel speed from the shot table). The auto also reads the Limelight
    // itself (AutoOpMode) to learn which CELL is up: at the start, after a burst (tips), and
    // for PAIR at start B (wait until our CELL is up). false = no camera: the start default
    // and the ball count (BALLS_FIRST_TIP / BALLS_NEXT_TIP) are all it goes on.
    // OFF for now: a camera read after the first-tip grace could switch the auto back to the
    // RIGHT CELL and send it on the wrong drive. Without it the auto assumes each tip from
    // the ball count (ASSUME_FIRST_TIP, PREDICT_TIP_WHEN_BLIND).
    public static boolean USE_CAMERA = false;
    // Camera as a CHECK only (the partner-idle SOLO routes): the camera never changes
    // the up CELL while the robot drives or shoots. It is consulted once, when the robot
    // arrives to shoot after a tip it only ASSUMED from the ball count (never the first tip,
    // which always happens): if the camera has shown the CELL we took to be down still up,
    // steadily for CAMERA_CHECK_STEADY_S, at least CAMERA_CHECK_SETTLE_S after the burst
    // (the HIVE has stopped moving), the assumed tip is undone and the robot drives to the
    // other CELL to shoot there. It waits at most CAMERA_CHECK_WAIT_S for a read; with none,
    // the assumption stands. Independent of USE_CAMERA (which lets the camera rule all auto).
    // CALIBRATE the three times on the robot.
    public static boolean CAMERA_CHECK = true;
    // The check runs on the partner-idle SOLO routes only (PARTNER_STAYS, PARTNER_PILE),
    // unless this is on (then the standard SOLO and PAIR too; the Ottawa routes ran without it).
    public static boolean CAMERA_CHECK_ALL_ROUTES = false;
    // PAIR from start B: the partner's pre-load burst is assumed to happen and to tip the HIVE.
    // Our pre-loads wait this long from the start, then go into our CELL, without the camera.
    // PLACEHOLDER (CALIBRATE / agree with the partner): its spin-up plus burst plus the tip.
    public static double PAIR_PARTNER_PRELOAD_S = 5.0;
    public static double CAMERA_CHECK_SETTLE_S = 1.5;
    public static double CAMERA_CHECK_STEADY_S = 0.3;
    public static double CAMERA_CHECK_WAIT_S = 0.6;

    // ---- Which CELL of our HIVE is up at the start, as seen by our drivers. ----
    // By the manual (10.3.1 and Figure 10-2, TU08) every match starts with each
    // alliance's RIGHT CELL up. The camera overrides it during init if it sees otherwise.
    // ShotSolver also starts its aim on this CELL.
    public static CellSide START_UP_SIDE = CellSide.RIGHT;

    public static double FIELD_SIZE_IN = 144;
    // In AUTO we may not go onto the opposing side (G402): red is field columns A-C, i.e.
    // x <= 72 in the red frame. A pose centre must stay this far inside, about half the
    // robot's longest side, so the robot's body stays on our side too.
    public static double OWN_SIDE_MAX_X_IN = 72;
    public static double OWN_SIDE_MARGIN_IN = 9;

    // ==== ROBOT POSES for Auto: Red / Blue ====
    // Each is where the ROBOT CENTRE goes and which way the robot FRONT faces
    // (x, y in inches, heading in degrees; frame described at the top of this file).
    // Written for red; blue is worked out automatically. The shooter fires forward.
    // These are the only positions the auto uses. Defaults are read off the field
    // drawing and still need checking on a real field.

    // The robot is 17 in wide and 18 in deep, so against a wall its centre is 8.5 in
    // (side on) or 9 in (front or back on) from it.

    // Start presets, picked during init (see auto/StartPreset). Both are back against a
    // wall, front (and the fixed camera) facing the HIVE, so the camera can watch it from
    // the start and the pre-loads go from here (both are inside the shooting zone). Legal
    // starts (G304): touching the wall, inside our columns (red x <= 72), clear of the
    // GARDEN, LOADING ZONE and FLOWER volumes.
    // Both are in the TILE in front of our HIVE (column C, x 48..72, centre 60).
    // A: audience wall, facing the AUDIENCE (RIGHT) CELL. Tile centre: footprint
    // x 51.5..68.5, y 0..18.
    public static double START_A_X = 60, START_A_Y = 9, START_A_H = 90;
    // B: far wall, facing the FAR (LEFT) CELL. The FLOWER there spans x 45..51 (read off
    // the manual's figure, about +/-2 in), so at the tile centre the footprint would clear
    // it by only 0.5 in. 61.5 (footprint 53..70) leaves 2 in to the FLOWER and 2 in to
    // column D (x 72): place the robot 1.5 in right of the tile centre, as our drivers see it.
    public static double START_B_X = 61.5, START_B_Y = 135, START_B_H = 270;

    // ---- Where to shoot from. ----
    // FIXED_SHOT_SPOTS: each CELL is shot from one fixed spot, straight in front of it like
    // the start A pre-load shot (the most consistent one). RIGHT (audience) CELL: start A.
    // LEFT (far) CELL: start A mirrored onto the far wall, at x 61.5 like START_B so the
    // footprint clears the back FLOWER (x 45..51) by 2 in. Both are against a wall; the
    // drive there finishes its turn before moving in. false = the nearest zone point below.
    public static boolean FIXED_SHOT_SPOTS = true;
    public static double SHOT_RIGHT_X = 60, SHOT_RIGHT_Y = 9, SHOT_RIGHT_H = 90;
    public static double SHOT_LEFT_X = 61.5, SHOT_LEFT_Y = 135, SHOT_LEFT_H = 270;

    // Only with FIXED_SHOT_SPOTS off: anywhere in the shooting zone (auto/ZoneTargets).
    // The zone is the TeleOp one (ShotZoneGeometry: distance ring + off-axis angle). The
    // auto drives to the in-zone point nearest to it that is ZONE_INSET_IN inside the edge,
    // faces the up CELL there (so the fixed camera sees it), and fires there with the TeleOp
    // shot sequence (ShotController). Extra auto limits: not past the middle line (G402,
    // OWN_SIDE_*), WALL_TURN_CLEAR_IN from every wall (so it can turn there), SPOT_KEEP_OUT_IN
    // from FLOWERS, and in a pair PARTNER_CLEAR_IN from the partner's start (its auto is
    // unknown; it likely shoots from there). Searched on a ZONE_GRID_IN grid.
    public static double ZONE_INSET_IN = 3;
    public static double ZONE_GRID_IN = 2;
    public static double PARTNER_CLEAR_IN = 24;
    // If the up CELL changes before firing (camera saw a tip), go to the other CELL's point;
    // at most this many times per shot.
    public static int MAX_REDIRECTS = 2;

    // ---- Turning near walls. ----
    // The robot (17 x 18 in) sweeps its corners out to 12.4 in from its centre when it
    // turns, so it only turns where its centre is at least WALL_TURN_CLEAR_IN from every
    // wall. A drive that starts or ends nearer a wall with a turn of more than
    // WALL_TURN_MAX_DEG first moves straight off the wall / finishes turning before moving
    // straight in. PLACEHOLDER: check with the real bumpers.
    public static double WALL_TURN_CLEAR_IN = 13.5;
    public static double WALL_TURN_MAX_DEG = 2;

    // FLOWER poses are where the robot STOPS to collect, front facing the FLOWER. It first
    // stops FLOWER_LINE_UP_IN further back, lowers the arm there and waits
    // FLOWER_ARM_DOWN_S for it to come down, then creeps in. Gaps below are from the robot
    // FRONT to the FLOWER, taking the FLOWER as sticking out about 6 in from the wall
    // (CALIBRATE: measure it). If the robot still goes in too far, move these back
    // (away from the FLOWER).

    // In front of the FLOWER on our wall (x 0, y 48), facing it. Front at x 8: about
    // 2 in from the FLOWER at the stop, 12 in where the arm is lowered.
    public static double WALL_FLOWER_X = 17, WALL_FLOWER_Y = 48, WALL_FLOWER_H = 180;

    // In front of the FLOWER on the far wall (x 48, y 144), facing it. Front at y 136:
    // about 2 in from the FLOWER at the stop, 12 in where the arm is lowered.
    public static double BACK_FLOWER_X = 48, BACK_FLOWER_Y = 127, BACK_FLOWER_H = 90;

    // GARDEN: line up against the audience wall at GARDEN_LEAD_IN_X, then drive straight
    // along it with the intake running until the front reaches our wall.
    // OFF: collecting from it was unreliable. While off, the GARDEN is never chosen as a
    // cycle source (SOLO or PAIR); the next source in the list takes its place.
    public static boolean GARDEN_ENABLED = false;
    public static double GARDEN_X = 9, GARDEN_Y = 8.5, GARDEN_H = 180;
    public static double GARDEN_LEAD_IN_X = 32;

    // Park partly in the LOADING ZONE (worth PARK points in AUTO), only in its lower
    // (audience) half so the upper half stays free. The zone is x 0..12, y 97..119
    // (middle at y 108). Side on (heading 180) the robot is 17 in along Y, so with its
    // centre at y 98 it covers y 89.5..106.5: 9.5 in inside the zone and 1.5 in short of
    // the middle. Keep PARK_Y <= 99 or it reaches into the upper half. Facing the wall
    // (heading 180) the front is 9 in ahead of the centre: PARK_X 13 leaves 4 in to the wall
    // (at 10 it was 1 in, so any odometry error pushed it into the wall) and the footprint
    // (x 4..22) is still 8 in inside the zone.
    public static boolean PARK_ENABLED = true;
    public static double PARK_MIN_TIME_LEFT_S = 3;
    // Park this long after the last shot or cycle. 0 = at once; the rest
    // of the time goes to more cycles (see CYCLE_MIN_TIME_LEFT_S).
    public static double PARK_DELAY_S = 0;
    // SOLO, after a burst that brought our count to the tip threshold: keep watching the
    // HIVE until the camera sees it tip, at most this long, before planning the next trip.
    // It ends the moment the tip is seen (each HIVE tips at a slightly different speed, so
    // there is no fixed wait). Set it above the slowest tip seen. 0 = do not watch.
    public static double TIP_WATCH_S = 1.5;
    public static double PARK_X = 13, PARK_Y = 124, PARK_H = 180;
    // Second park spot, picked on the init menu (B): same PARK_X and PARK_H, this Y.
    public static double PARK_Y_ALT = 96;
    // Reserve window: when this many seconds are left and the normal route has not started
    // its park drive, whatever step is running is abandoned and the robot drives to PARK
    // (LEAVE + PARK are banked even if a step is stuck or a cycle ran long). Must cover the
    // drive from anywhere on the route: at least DRIVE_TIMEOUT_S plus a margin. PLACEHOLDER:
    // time the longest drive to PARK. Needs PARK_ENABLED.
    public static double RESERVE_TIME_LEFT_S = 6;

    // Shot points are kept this far from FLOWERS.
    public static double SPOT_KEEP_OUT_IN = 14;

    // Getting past the HIVE: a drive that crosses from the audience half to the far half
    // (or back) follows one smooth curve that bulges out toward our wall instead of going
    // straight through the HIVE. AROUND_HIVE_X sets how far it bulges: smaller = wider
    // berth. Checked clear of the HIVE for every drive in the auto at 20.
    public static double AROUND_HIVE_X = 20;

    // The turret aims in auto as in TeleOp (ShotSolver, from odometry). Set true to hold it
    // straight ahead and aim with the robot's heading instead.
    public static boolean LOCK_TURRET_FORWARD = false;
    // Where the turret aims: the middle of each CELL of our HIVE (as our drivers see them;
    // RIGHT is up at the start). TeleOp and Auto both aim at whichever CELL is on the
    // robot's side of the HIVE (the nearer one), assuming that one is up. The auto's zone
    // points for a CELL are always on that CELL's side, so this is the CELL it shoots into.
    public static double RIGHT_CELL_X = 59, RIGHT_CELL_Y = 61;
    public static double LEFT_CELL_X = 59, LEFT_CELL_Y = 81;
    // The aim only switches to the other CELL once it is this much nearer than the current
    // one, so the turret does not flick back and forth when the robot is level with the HIVE.
    public static double CELL_SWITCH_HYSTERESIS_IN = 3;

    // ---- Collection cycles after the pre-loads. ----
    public enum CycleSource {
        WALL_FLOWER,
        GARDEN,
        BACK_FLOWER,
        /** The 4 POLLEN a partner who agreed to it leaves by its parked robot (PILE_*). */
        PARTNER_PILE,
        /** No cycle: the slot has no more POLLEN to take. */
        NONE
    }

    // SOLO (decided with the team): keep shooting the CELL that is up (the other side once it
    // tips); before each shot after the pre-loads, collect from the unused source nearest to
    // the robot that still fits in the time left. Off: SOLO_SOURCES in order instead.
    // PAIR: only our side's sources: start A the GARDEN then the wall FLOWER, start B the back
    // FLOWER. The 20 POLLEN are 4 pre-loaded on each robot and one cycle (4) at each source.
    public static boolean SOLO_NEAREST_SOURCE = true;
    public static CycleSource[] SOLO_SOURCES = {CycleSource.GARDEN, CycleSource.WALL_FLOWER, CycleSource.BACK_FLOWER};
    // PAIR from A is the stronger robot and owns tips 1 and 3 (both Zone A): its pre-loads,
    // then the GARDEN and the wall FLOWER (8 for tip 3; with GARDEN_ENABLED off only the wall
    // FLOWER's 4, so no tip 3). PAIR never crosses into the
    // partner's zone, so tip 2 (Zone B, 8) is the partner's: from B, its pre-loads and the
    // back FLOWER.
    public static CycleSource[] PAIR_A_SOURCES = {CycleSource.GARDEN, CycleSource.WALL_FLOWER, CycleSource.NONE};
    public static CycleSource[] PAIR_B_SOURCES = {CycleSource.BACK_FLOWER, CycleSource.NONE, CycleSource.NONE};

    // How many the auto runs; the driver can change it during init with the d-pad.
    public static int DEFAULT_CYCLES = 3;
    public static int MAX_CYCLES = 4;

    // ---- SOLO routes for a partner that does not shoot (init menu X; AutoSelection.SoloRoute).
    // Both use the camera check (CAMERA_CHECK). With GARDEN_ENABLED off, PARTNER_STAYS uses
    // PARTNER_STAYS_NO_GARDEN_SOURCES, and PARTNER_PILE is not offered (collecting the
    // partner's POLLEN off the floor is the same intake job as the GARDEN).
    // PARTNER_STAYS: the partner keeps its pre-loads. 16 POLLEN: pre-loads at the RIGHT CELL
    // (tip 1); GARDEN, shoot LEFT; back FLOWER, shoot LEFT (8: tip 2 assumed); wall FLOWER,
    // drive to the RIGHT CELL, camera check (tip 2 seen: shoot RIGHT; LEFT still up: back to
    // LEFT for tip 2); park.
    public static CycleSource[] PARTNER_STAYS_SOURCES = {CycleSource.GARDEN,
            CycleSource.BACK_FLOWER, CycleSource.WALL_FLOWER};
    // With GARDEN_ENABLED off: the nearer wall FLOWER first (shoot LEFT), then the back FLOWER
    // next to the LEFT CELL's spot (shoot LEFT, 8: tip 2). 12 POLLEN, two tips.
    public static CycleSource[] PARTNER_STAYS_NO_GARDEN_SOURCES = {CycleSource.WALL_FLOWER,
            CycleSource.BACK_FLOWER};
    // PARTNER_PILE (only if the partner agreed):
    // The partner does not shoot in AUTO: it parks to the side and leaves its 4 pre-load POLLEN
    // by its robot. As team 18270's partner does: the partner parks against our alliance wall
    // (x 0) just beyond the wall FLOWER (about y 55..75), with its POLLEN on the far side of
    // it (larger y). We then have all 20 POLLEN for three tips
    // (3 + 8 + 8), like team 18270: pre-loads at the RIGHT CELL (tip 1); GARDEN, shoot the
    // LEFT CELL; back FLOWER, shoot LEFT (8: tip 2 assumed); partner pile, back to the RIGHT
    // CELL, where the camera check (CAMERA_CHECK) confirms tip 2 or sends us back to LEFT;
    // wall FLOWER, shoot; park. Cycles that do not fit in the time left are dropped, never
    // the park.
    public static CycleSource[] PILE_SOURCES = {CycleSource.GARDEN, CycleSource.BACK_FLOWER,
            CycleSource.PARTNER_PILE, CycleSource.WALL_FLOWER};
    // Where the robot stops after driving over the partner's 4 POLLEN with the intake
    // running, red frame, and the heading it drives in (270 = toward the audience, so it
    // comes from the far side and stops short of the partner's robot). It lines up
    // PILE_LEAD_IN_IN behind this pose first, then drives straight through, then leaves via
    // PILE_EXIT (away from the wall, clear of the partner) before driving to shoot.
    // PLACEHOLDERS (CALIBRATE): agree the spot with the partner and measure it.
    public static double PILE_X = 10, PILE_Y = 88, PILE_H = 270;
    public static double PILE_LEAD_IN_IN = 14;
    public static double PILE_EXIT_X = 40, PILE_EXIT_Y = 88;

    // A cycle (drive out, collect, drive back, burst) only starts if it fits in the time left
    // together with the park trip: trip times + BURST_S + park trip + CYCLE_MARGIN_S. The 30 s
    // does not hold every cycle, so later ones are dropped, never the park. Trip times are
    // worked out from the poses above: straight-line distance x CROSS_DETOUR when the drive
    // crosses between the audience and far halves (it bulges around the HIVE), at
    // AVG_SPEED_IN_PER_S, plus TURN_S per drive. PLACEHOLDERS at an assumed ~35 in/s: replace
    // with measured times from the "AutoStep" log lines (each step change is logged).
    public static double AVG_SPEED_IN_PER_S = 35;
    public static double TURN_S = 0.5;
    public static double CROSS_DETOUR = 1.25;
    // At a FLOWER, besides FLOWER_COLLECT_S and any arm wait left after the drive there:
    // pushing in and backing off.
    public static double FLOWER_ARM_S = 1.0;
    // One burst at the spot: spin-up, feed (SHOOT_FEED_S), tip settle.
    public static double BURST_S = 3.5;
    public static double CYCLE_MARGIN_S = 1.5;

    // ---- Following the HIVE when it tips. ----
    // The Limelight is the main way the auto knows which CELL is up. A tip needs balls in the
    // up CELL: the first only BALLS_FIRST_TIP (the CELL starts with 3 NECTAR in it), every
    // later one BALLS_NEXT_TIP. So the 20 POLLEN make at most three tips (3 + 8 + 8 = 19),
    // and each later tip takes two bursts. Our own balls are counted; the partner's are not. When the
    // camera cannot see the HIVE after a burst, believe the count and take it that the CELL
    // tipped; when it can, the camera wins.
    public static int BALLS_FIRST_TIP = 3;
    public static int BALLS_NEXT_TIP = 8;
    public static boolean PREDICT_TIP_WHEN_BLIND = true;
    // The first burst (4 balls onto the 3 NECTAR) always tips the HIVE, so after it the
    // auto takes it that the CELL tipped even if the camera still shows it up. For
    // FIRST_TIP_CAMERA_GRACE_S after that the camera may not change the up CELL (the HIVE is
    // still swinging, or the camera saw it before it moved); after that the camera rules
    // again. A large grace means the camera never undoes the first tip.
    public static boolean ASSUME_FIRST_TIP = true;
    public static double FIRST_TIP_CAMERA_GRACE_S = 3;
    // If the HIVE tips during a shot, feeding stops and the robot finishes the burst from
    // the other CELL's zone (the turret aims at the CELL on the robot's side).
    public static int BALLS_PER_SHOT = 4;

    // ---- FLOWER collection. ----
    // The arm starts down FLOWER_ARM_DELAY_S after the robot sets off for the FLOWER (leaves
    // the shot spot), so it lowers while driving to the line-up point FLOWER_LINE_UP_IN back from the FLOWER pose (keep the front
    // 8-10 in from the FLOWER there so the arm comes down clear of it). At the line-up it
    // only waits for whatever is left of the delay plus FLOWER_ARM_DOWN_S
    // (CALIBRATE: time it down and add a margin), then pushes straight in at
    // FLOWER_PUSH_POWER (no Pedro path, so no easing in), sits FLOWER_COLLECT_S with the
    // intake running, pushes back FLOWER_BACK_ARM_DOWN_IN with the arm still down, and only
    // then raises the arm, which keeps rising while the robot drives to the shot.
    public static double FLOWER_LINE_UP_IN = 10;
    public static double FLOWER_ARM_DELAY_S = 0;
    public static double FLOWER_ARM_DOWN_S = 1.5;
    public static double FLOWER_COLLECT_S = 1.5;
    public static double FLOWER_BACK_ARM_DOWN_IN = 4;
    // Straight pushes in and out: power (0..1), done this close to the target, give up
    // after this long, and how hard it steers back onto the line / heading.
    public static double FLOWER_PUSH_POWER = 0.5;
    public static double FLOWER_PUSH_DONE_IN = 0.5;
    public static double FLOWER_PUSH_TIMEOUT_S = 1.5;
    public static double FLOWER_PUSH_CORRECTION = 0.05;

    // ---- Shooting zone (ShotZoneGeometry): where a shot can score. ----
    // The zone is the area the shot table is calibrated for: target distance within the
    // measured rows (+ ShotTableConstants.OUT_OF_RANGE_MARGIN_IN). Once in, the robot
    // stays "in zone" until this much further out, so it does not flicker at the edge.
    public static double ZONE_HYSTERESIS_IN = 2;
    // The zone also needs a usable approach angle: the shot must be within this many degrees
    // of the up CELL's opening axis (0 = straight in, 90 = grazing, no entry). The opening
    // faces the audience wall (AUDIENCE cell) or the far wall (FAR cell), tilted 30 deg up.
    // PLACEHOLDER: find where shots stop going in. 180 turns the angle limit off.
    public static double ZONE_MAX_OFF_AXIS_DEG = 60;
    public static double ZONE_ANGLE_HYSTERESIS_DEG = 5;
    // The wheel runs the whole auto. A shot step holds fire until the wheel is within
    // SPINUP_TOLERANCE_RPM below its target (the pre-loads wait for the spin-up from rest),
    // but at most SPINUP_MAX_S, then fires anyway. CALIBRATE both on the robot.
    public static double SPINUP_TOLERANCE_RPM = 50;
    public static double SPINUP_MAX_S = 6.7;

    // ---- Step defaults. ----
    // A drive whose target is closer than this is skipped, so the robot stays still
    // (the pre-load shot starts at its shooting pose: only the turret moves).
    public static double ALREADY_THERE_IN = 3.0;
    public static double ALREADY_THERE_DEG = 8.0;
    // Give up on a path that has not finished after this long (stuck or pushed).
    public static double DRIVE_TIMEOUT_S = 5.0;
    // How long a shot step feeds (ShotController SHOOTING). Raise it if the last ball is
    // left behind. A burst a tip cuts short counts its balls as BALLS_PER_SHOT x the share
    // of this time it fed.
    public static double SHOOT_FEED_S = 1;
    // Give up on a shot that has not started feeding after this long, counted from the end
    // of the spin-up wait.
    public static double SHOOT_TIMEOUT_S = 4.0;

    public static double AUTO_LENGTH_S = 30.0;
}
