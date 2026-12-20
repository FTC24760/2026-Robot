package org.firstinspires.ftc.teamcode.utils;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.IntakeConstants;
import org.firstinspires.ftc.teamcode.constants.ShootGateConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/**
 * Aims the turret, sets the flywheel speed, and runs the shot sequence. Robot sets
 * automaticShot, shootPressed and the manual turret input, then calls update() once
 * per loop. Robot.runIntake() reads {@link #state} to open the blocker and feed.
 *
 * Aim modes (automaticShot):
 *   true   turret and wheel speed come from ShotSolver (odometry to the up CELL), with
 *          angular-velocity feedforward
 *   false  turret follows the operator's stick; wheel runs at ShooterConstants.MANUAL_RPM
 * Either way shooterRpmOffset is added to the wheel speed.
 */
public class ShotController {
    public enum State {
        /** Blocker closed, not feeding. Waiting for shootPressed and the wheel at speed. */
        IDLE,
        /** Blocker opening; feeding starts after IntakeConstants.BLOCKER_OPEN_TIME_MS. */
        BLOCKER_OPEN,
        /** Blocker open and the transfer feeding balls into the shooter. */
        SHOOTING
    }
    public State state = State.IDLE;
    // Set every loop from the shoot button. While true the shot sequence runs:
    // IDLE until the wheel is at speed -> BLOCKER_OPEN for BLOCKER_OPEN_TIME_MS -> SHOOTING.
    // Going false at any point drops straight back to IDLE.
    public boolean shootPressed;
    // System.nanoTime() when the state became BLOCKER_OPEN.
    long blockerOpenedNs;
    // True: aim from ShotSolver. False: manual turret and MANUAL_RPM. Starts true.
    public boolean automaticShot;
    // Added to the wheel speed in both aim modes, RPM. Robot copies it from the operator's
    // d-pad trim (Controls.shooterRPMOffset) every loop; Auto leaves it at 0.
    public double shooterRpmOffset;
    // TeleOp only (Robot.update sets it each loop; AUTO leaves it false): use the shooting
    // help (ShootGate) for when the shot may start and each ball may feed.
    public boolean teleop;
    // TeleOp: the intake is running this loop (counts as reloading, ShootGate).
    public boolean intaking;
    // Feed balls this loop (read by Robot.runIntake while SHOOTING). Always true in AUTO and
    // with the shooting help off; paused by the fire gate, or between pulses (PULSE_FEED).
    public boolean feedNow;
    private boolean fedThisShot;
    // This burst so far: seconds of feeding and pulses started (tap to shoot ends it).
    private double fedS;
    private int pulses;
    /** Tap to shoot: the burst has fed its TAP_FEED_S / TAP_PULSES; Robot then disarms it. */
    public boolean burstDone;
    private boolean pulsing;
    private long pulseStartNs;
    private long pulseEndNs = Long.MIN_VALUE / 2;
    Shooter shooter;
    Turret turret;
    ShotSolver shotSolver;
    // Manual turret stick input, -1 to 1; positive turns left.
    double manualTurretInput;
    Robot robot;
    public ShotController(Robot robot) {
        this.robot = robot;
        shooter = robot.shooter;
        turret = robot.turret;
        shotSolver = robot.shotSolver;
        automaticShot = true;
    }

    /** Run the solver, turret, shooter and shot sequence for this loop. */
    public void update() {
        shotSolver.update();
        runTurret(robot.loopSeconds);
        runShooter();
        if (teleop) {
            robot.shootGate.update(intaking);
        }
        runState();
        runFeed();
        if (state == State.SHOOTING) {
            if (feedNow) {
                fedS += robot.loopSeconds;
            }
        } else {
            fedS = 0;
            pulses = 0;
        }
        burstDone = state == State.SHOOTING && (ShootGateConstants.PULSE_FEED
                ? pulses >= ShootGateConstants.TAP_PULSES && !pulsing
                : fedS >= ShootGateConstants.TAP_FEED_S);
    }

    // Whether to feed this loop while SHOOTING: the fire gate (TeleOp) may pause it, and
    // pulse feeding (TeleOp) pushes one ball per pulse once the wheel is back at speed.
    private void runFeed() {
        boolean help = teleop && (ShootGateConstants.FIRE_GATE || ShootGateConstants.PULSE_FEED);
        if (state != State.SHOOTING || !help) {
            feedNow = state == State.SHOOTING;
            pulsing = false;
            fedThisShot |= feedNow;
            return;
        }
        boolean gateOk = !ShootGateConstants.FIRE_GATE || robot.shootGate.isSetUp();
        if (!ShootGateConstants.PULSE_FEED) {
            feedNow = gateOk;
        } else {
            long now = robot.nowNs;
            if (pulsing && now - pulseStartNs >= MathUtil.msToNs(ShootGateConstants.PULSE_ON_MS)) {
                pulsing = false;
                pulseEndNs = now;
            }
            boolean rested = now - pulseEndNs >= MathUtil.msToNs(ShootGateConstants.PULSE_OFF_MS);
            boolean wheelOk = Math.abs(shooter.getActualRpm() - shooter.getTargetRpm())
                    <= ShooterConstants.READY_TOLERANCE_RPM;
            if (!pulsing && rested && gateOk && wheelOk) {
                pulsing = true;
                pulseStartNs = now;
                pulses++;
            }
            feedNow = pulsing;
        }
        fedThisShot |= feedNow;
    }

    // Advance the shot sequence one step. Called after runShooter() so the speed check
    // uses this loop's wheel reading.
    private void runState() {
        if (!shootPressed) {
            if (state != State.IDLE && fedThisShot && teleop) {
                robot.shootGate.shotEnded();
            }
            fedThisShot = false;
            state = State.IDLE;
            return;
        }

        switch (state) {
            case IDLE:
                // v2 hood: also wait for it to reach the table position (no feedback).
                // TeleOp shooting help: in the zone and ready (zone gating), or set up
                // (fire gate alone).
                boolean helpOk = !teleop
                        || (ShootGateConstants.ZONE_ENABLED && ShootGateConstants.ZONE_GATES_SHOT
                        ? robot.shootGate.isReady()
                        : !ShootGateConstants.FIRE_GATE || robot.shootGate.isSetUp());
                if (shooter.isAtTargetRpm() && helpOk
                        && (!robot.hood.inUse() || robot.hood.isSettled(robot.nowNs))) {
                    state = State.BLOCKER_OPEN;
                    blockerOpenedNs = robot.nowNs;
                }
                break;
            case BLOCKER_OPEN:
                if (robot.nowNs - blockerOpenedNs >= MathUtil.msToNs(IntakeConstants.BLOCKER_OPEN_TIME_MS)) {
                    state = State.SHOOTING;
                }
                break;
            case SHOOTING:
                break;
        }
    }

    /** Manual turret speed for this loop, -1 to 1 of TurretConstants.MANUAL_RATE; positive turns left. */
    public void manualMoveTurret(double turretRotate) {
        manualTurretInput = turretRotate;
    }

    private void runTurret(double loopSeconds) {
        turret.shooting = state == State.SHOOTING;
        if (automaticShot) {
            turret.setFeedforward(shotSolver.getAngularVelocity());
            turret.pointAt(shotSolver.turretAngle, loopSeconds);
        } else {
            turret.setFeedforward(0);
            turret.move(manualTurretInput, loopSeconds);
        }
    }

    private void runShooter() {
        // v2 hood: follow the table (ShotSolver) in both aim modes. Off: never moved.
        if (robot.hood.inUse()) {
            robot.hood.setPosition(shotSolver.hoodAngle);
        }
        if (automaticShot) {
            shooter.shootRpmOverride = shotSolver.shooterTargetRPM + shooterRpmOffset;
        }
        else {
            shooter.shootRpmOverride = ShooterConstants.MANUAL_RPM + shooterRpmOffset;
        }
        shooter.update(robot.nowNs);
    }

    // Not called yet: Robot only stops and reports the subsystems in its list.
    public void stop() {

    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("State", state);
        telemetry.addData("Aim", automaticShot ? "auto (odometry)" : "manual");
        telemetry.addData("Aiming at CELL", shotSolver.upSide);
        telemetry.addData("Distance to CELL in", "%.1f", shotSolver.targetDistanceIn);
        telemetry.addData("Shooter RPM offset", "%+.0f", shooterRpmOffset);
    }
}
