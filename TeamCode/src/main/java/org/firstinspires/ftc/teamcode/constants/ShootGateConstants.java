package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

/**
 * TeleOp shooting help (utils/ShootGate): the robot decides when a shot can score and gets
 * ready for it; the driver only presses shoot. ON by default on the current robot too
 * (decided 2026-12-20: run it, see how it works, find the gaps). Each part can be turned
 * off here. The shooting zone is only as big as the shot table's calibrated rows: with one
 * row it is a ring 2 x ShotTableConstants.OUT_OF_RANGE_MARGIN_IN (12 in) wide; raise that
 * margin to try the help before the table is calibrated. TeleOp only; AUTO has its own.
 */
@Configurable
public class ShootGateConstants {
    // ---- Fire gate: a ball is fed only when the shot is set up. ----
    // On: the wheel within READY_TOLERANCE_RPM (ShooterConstants) of its target, the turret
    // on target for AIM_SETTLE_S (auto aim only; manual aim is the operator's call), the
    // hood settled (v2), and the robot slower than MAX_SPEED_IN_PER_S and turning slower
    // than MAX_TURN_DEG_PER_S. Checked before the blocker opens and before every ball: if it
    // fails mid-burst, feeding pauses until it passes again. PLACEHOLDERS: tune on the robot.
    public static boolean FIRE_GATE = true;
    public static double AIM_READY_DEG = 2.0;
    public static double AIM_SETTLE_S = 0.15;
    public static double MAX_SPEED_IN_PER_S = 15;
    public static double MAX_TURN_DEG_PER_S = 60;

    // ---- Shooting zone and the ready signal. ----
    // On: the robot is "in the zone" when the CELL it aims at (the one on its side of the
    // HIVE) is inside the shot table's calibrated distance range (+ margin) and the shot is
    // within AutoConstants.ZONE_MAX_OFF_AXIS_DEG of the CELL's opening axis (same test as
    // AUTO, with hysteresis). Ready to fire = in the zone, loaded (below) and, with
    // FIRE_GATE, set up. The drivers get a rumble when it becomes ready and a gamepad LED:
    // green ready, red not.
    public static boolean ZONE_ENABLED = true;
    // With the zone on: holding shoot outside the zone (or before ready) waits; the shot
    // goes the moment the robot is ready. Off: the shoot button fires anywhere, as before.
    public static boolean ZONE_GATES_SHOT = true;
    // With the zone on: the wheel spins only in the zone (or while shooting), saving the
    // battery between shots. Off: it runs all TeleOp, as before.
    public static boolean PRESPIN_IN_ZONE = true;
    // After a shot that fed balls: not ready and no pre-spin until the intake has run this
    // long since the shot, or the robot left the zone. There is no ball sensor, so intake
    // time stands in for "reloaded". PLACEHOLDER: time a real reload. 0 = off.
    public static double REARM_INTAKE_S = 2.0;
    // Rumble both gamepads for this long when the robot becomes ready (0 = off), not more
    // often than the cooldown. LED: PS4/PS5-style pads only.
    public static int READY_RUMBLE_MS = 250;
    public static double READY_RUMBLE_COOLDOWN_S = 2.0;
    public static boolean READY_LED = true;

    // ---- Camera veto (only acts while ZONE_ENABLED or FIRE_GATE is on). ----
    // The camera never decides "ready": the driver drives to the up side. But if the camera
    // sees the CELL we aim at facing down (or the other CELL up), the robot is on the down
    // side: not ready, telemetry says so, and with FIRE_GATE feeding pauses (this also stops
    // a burst the moment the HIVE tips). No camera view: nothing changes. The camera is fixed
    // to the chassis, so it only sees the HIVE when the robot faces it. The Limelight is only
    // read in TeleOp while this is active. The veto holds CAMERA_VETO_HOLD_S after the last
    // such view, so a flicker does not let one shot through.
    public static boolean CAMERA_VETO = true;
    public static double CAMERA_VETO_HOLD_S = 0.5;

    // ---- Tap to shoot. ----
    // On: a tap of the shoot trigger arms the shot; the robot fires the moment it is ready
    // (with ZONE_ENABLED / FIRE_GATE) and finishes the burst by itself: TAP_FEED_S of feeding,
    // or TAP_PULSES pulses with PULSE_FEED. Another tap cancels. The pilot counts the POLLEN
    // to pick up; the burst empties whatever is on board (no ball sensor). Off: hold to
    // shoot, release to stop, as before. PLACEHOLDERS: set TAP_FEED_S to what empties 4 balls.
    public static boolean SHOOT_ON_TAP = true;
    public static double TAP_FEED_S = 1.0;
    public static int TAP_PULSES = 4;

    // ---- Pulse feeding. ----
    // On: while shooting, the transfer pushes one ball per pulse (PULSE_ON_MS), rests at
    // least PULSE_OFF_MS, and starts the next pulse only once the wheel is back at speed,
    // so each ball leaves at the table speed. Off: it feeds continuously, as before.
    public static boolean PULSE_FEED = true;
    public static double PULSE_ON_MS = 140;
    public static double PULSE_OFF_MS = 150;
}
