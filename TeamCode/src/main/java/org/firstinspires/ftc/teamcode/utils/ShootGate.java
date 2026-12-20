package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.constants.ShootGateConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

/**
 * TeleOp shooting help: is the robot in the shooting zone, loaded and set up, so a shot now
 * can score? ShotController asks it before the blocker opens and before each ball; Robot
 * uses it for pre-spin and the drivers' rumble / LED. Every part is off by default
 * (ShootGateConstants). Pure decisions from the robot's state; owns no hardware.
 *
 * The CELL is the one ShotSolver aims at: the one on the robot's side of the HIVE. Which
 * CELL is up is the driver's job (they drive to the up side).
 */
public class ShootGate {
    private final Robot robot;

    private boolean inZone;
    private boolean ready;
    private boolean setUp;
    private String notReadyReason = "";
    // Turret on target since (System.nanoTime()), or -1.
    private long aimOkSinceNs = -1;
    // After a shot that fed balls: not ready until the intake ran REARM_INTAKE_S or the
    // robot left the zone.
    private boolean reloading;
    private double intakeSinceShotS;
    // Camera veto: the CELL we aim at was seen facing down until this time (nowNs).
    private long cellDownUntilNs = Long.MIN_VALUE / 2;
    private boolean cellDown;

    public ShootGate(Robot robot) {
        this.robot = robot;
    }

    public boolean zoneOn() {
        return ShootGateConstants.ZONE_ENABLED;
    }

    /** True if any shooting help is on (ready signal or fire gate). */
    public static boolean helpOn() {
        return ShootGateConstants.ZONE_ENABLED || ShootGateConstants.FIRE_GATE;
    }

    /** True while the camera veto is active: help on and CAMERA_VETO. Robot then reads the camera. */
    public static boolean vetoOn() {
        return helpOn() && ShootGateConstants.CAMERA_VETO;
    }

    /** The camera saw the CELL we aim at facing down (recently): we are on the down side. */
    public boolean isCellDown() {
        return cellDown;
    }

    public boolean isInZone() {
        return inZone;
    }

    /** In the zone (when on), loaded, and set up (when the fire gate is on). */
    public boolean isReady() {
        return ready;
    }

    /** The fire-gate half: wheel, aim, hood and robot motion are OK for a ball now. */
    public boolean isSetUp() {
        return setUp;
    }

    /** True if the wheel should spin now (always, unless the zone and pre-spin are on). */
    public boolean wantsWheel(boolean shooting) {
        if (!zoneOn() || !ShootGateConstants.PRESPIN_IN_ZONE) {
            return true;
        }
        return shooting || (inZone && !reloading);
    }

    /** A shot that fed balls just ended: disarm until reloaded. */
    public void shotEnded() {
        if (zoneOn() && ShootGateConstants.REARM_INTAKE_S > 0) {
            reloading = true;
            intakeSinceShotS = 0;
        }
    }

    /** Work out the zone, reload and set-up state for this loop. Call before the shot sequence. */
    public void update(boolean intaking) {
        ShotSolver solver = robot.shotSolver;
        Pose cell = solver.target;
        Pose me = robot.drivetrain.getPose();

        if (zoneOn() && cell != null) {
            // The CELL's opening faces the nearer wall: audience side (y < 72) opens toward
            // the audience wall. Field frame, so this holds for both alliances.
            HiveSide side = cell.y() < AutoConstants.FIELD_SIZE_IN / 2 ? HiveSide.AUDIENCE : HiveSide.FAR;
            double off = ShotZoneGeometry.offAxisDeg(me.x(), me.y(), cell.x(), cell.y(), side);
            inZone = ShotZoneGeometry.inZone(solver.targetDistanceIn, off, inZone);
        } else {
            inZone = false;
        }
        if (!inZone) {
            reloading = false;
        }
        if (reloading && intaking) {
            intakeSinceShotS += robot.loopSeconds;
            if (intakeSinceShotS >= ShootGateConstants.REARM_INTAKE_S) {
                reloading = false;
            }
        }

        updateVeto();
        setUp = (!ShootGateConstants.FIRE_GATE || setUpNow()) && !cellDown;
        boolean zoneOk = !zoneOn() || (inZone && !reloading);
        ready = zoneOk && setUp;
        if (!ready) {
            notReadyReason = cellDown ? "camera sees our CELL down: drive to the other side"
                    : zoneOn() && !inZone ? "out of the zone"
                    : zoneOn() && reloading ? "reloading (run the intake or leave the zone)"
                    : notReadyReason;
        }
    }

    // Camera veto: a recent camera view showing the CELL we aim at down, or the other CELL up.
    private void updateVeto() {
        long now = robot.nowNs;
        Vision vision = robot.teleVision;
        if (!vetoOn() || vision == null) {
            cellDown = false;
            return;
        }
        Vision.HiveTarget t = vision.getTarget(now);
        if (t != null && t.cell.alliance == robot.alliance) {
            boolean seenIsOurs = CellSide.of(robot.alliance, t.cell.side) == robot.shotSolver.upSide;
            if (seenIsOurs != t.cellUp) {
                cellDownUntilNs = now + MathUtil.msToNs(ShootGateConstants.CAMERA_VETO_HOLD_S * 1000);
            } else {
                // A clear view of our CELL up (or the other down) ends the veto at once.
                cellDownUntilNs = Long.MIN_VALUE / 2;
            }
        }
        cellDown = now < cellDownUntilNs;
    }

    // Fire gate: wheel at speed, turret settled, hood settled, robot slow enough.
    private boolean setUpNow() {
        long now = robot.nowNs;
        double rpmError = Math.abs(robot.shooter.getActualRpm() - robot.shooter.getTargetRpm());
        if (rpmError > ShooterConstants.READY_TOLERANCE_RPM) {
            notReadyReason = String.format("wheel %.0f rpm off", rpmError);
            aimSettled(now);
            return false;
        }
        if (!aimSettled(now)) {
            notReadyReason = "turret settling";
            return false;
        }
        if (robot.hood.inUse() && !robot.hood.isSettled(now)) {
            notReadyReason = "hood settling";
            return false;
        }
        Velocity v = robot.follower.velocity();
        if (Math.hypot(v.vx, v.vy) > ShootGateConstants.MAX_SPEED_IN_PER_S) {
            notReadyReason = "moving too fast";
            return false;
        }
        if (Math.abs(Math.toDegrees(v.omega)) > ShootGateConstants.MAX_TURN_DEG_PER_S) {
            notReadyReason = "turning too fast";
            return false;
        }
        return true;
    }

    // Auto aim: the turret has been within AIM_READY_DEG of the bearing for AIM_SETTLE_S.
    // Manual aim: the operator decides, so always settled.
    private boolean aimSettled(long now) {
        if (!robot.shotController.automaticShot) {
            aimOkSinceNs = -1;
            return true;
        }
        double err = robot.shotSolver.turretAngle - robot.turret.getAngle();
        err = Math.atan2(Math.sin(err), Math.cos(err));
        if (Math.abs(Math.toDegrees(err)) > ShootGateConstants.AIM_READY_DEG) {
            aimOkSinceNs = -1;
            return false;
        }
        if (aimOkSinceNs < 0) {
            aimOkSinceNs = now;
        }
        return (now - aimOkSinceNs) * 1e-9 >= ShootGateConstants.AIM_SETTLE_S;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (!zoneOn() && !ShootGateConstants.FIRE_GATE) {
            return;
        }
        telemetry.addData("Shot", ready ? "READY - hold shoot"
                : "not ready: " + notReadyReason);
    }
}
