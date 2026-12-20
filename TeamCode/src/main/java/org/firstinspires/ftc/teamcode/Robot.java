package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.utils.ShootGate;

import org.firstinspires.ftc.teamcode.constants.ShootGateConstants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ControlsConstants;
import org.firstinspires.ftc.teamcode.controls.Controls;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.*;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.FieldPoses;
import org.firstinspires.ftc.teamcode.utils.HubManager;
import org.firstinspires.ftc.teamcode.utils.ShotController;
import org.firstinspires.ftc.teamcode.utils.ShotSolver;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * The whole robot. An OpMode only has to forward its lifecycle:
 *
 *   init()  -> robot = new Robot(this);
 *   start() -> robot.start();     // enables the shooter
 *   loop()  -> robot.update();
 *   stop()  -> robot.stop();
 *
 * Each update() runs, in order:
 *   1. beginLoop(): clear the hubs' bulk cache, so this loop's sensor reads are fresh,
 *      then set nowNs, loopSeconds and voltageScale
 *   2. controls.update(): work out this loop's button presses
 *   3. runDrive(): field-centric drive from gamepad 1 (or face-the-stick drive while the
 *      right stick is held up / down), plus odometry
 *   4. runResetPose(): d-pad right / left (either gamepad) put the pose back to the reset
 *      spot on the drivers' right / left (ControlsConstants.RESET_*); driver back / share
 *      resets the heading only (robot squared up facing away from the drivers)
 *   5. runShotController(): shot mode, manual turret, shoot button -> ShotController
 *   6. runIntake(): intake roller, transfer and blocker from the trigger and shot state
 *   7. runFlowerArm(): Y toggles the flower arm up / down
 *   8. telemetry from every subsystem in the subsystems list
 *
 * An autonomous (auto/AutoOpMode) uses the same parts without the gamepads: beginLoop(),
 * drivetrain.update() to follow its path, shotController.update() with shootPressed set by
 * the routine, runIntake(state), flowerArm.update(), then updateTelemetry().
 *
 * Aiming is from odometry only (ShotSolver aims at the CELL on the robot's side of the
 * HIVE, from the pose), so the pose
 * must be in the field frame: AUTO hands its last pose to TeleOp, and the reset-pose
 * buttons put it back on a known spot if it drifts.
 *
 * Other classes read the loop timing from here (robot.nowNs, robot.loopSeconds) and
 * the battery compensation from Robot.voltageScale, rather than timing things themselves.
 * Hardware details live in the subsystems, tunable numbers in constants/, and button
 * bindings in Controls.
 */
public class Robot {
    OpMode opmode;
    HardwareMap hardwareMap;
    Telemetry telemetry;
    public Alliance alliance = Alliance.RED;
    HubManager hubManager;
    public Drivetrain drivetrain;
    public Intake intake;
    public FlowerArm flowerArm;
    public Turret turret;
    public Shooter shooter;
    // v2 hood; does nothing unless HoodConstants.HOOD_ENABLED and the servo is configured.
    public Hood hood;
    // v2 butterfly pods; do nothing unless ButterflyConstants.ENABLED and configured.
    public Butterfly butterfly;
    public Follower follower;
    List<Subsystem> subsystems;

    public ShotSolver shotSolver;
    public ShotController shotController;
    // TeleOp shooting help (zone, ready signal, fire gate); all off by default.
    public ShootGate shootGate;
    // True in Test: Shot Calibration: the shooting help (zone gate, fire gate, pre-spin, tap
    // to shoot, pulse feed, ready signal) is bypassed, so it can shoot from anywhere.
    public boolean calibrating;
    // TeleOp camera for the shooting help's veto (ShootGate); built on first need, null
    // without a Limelight. AUTO builds its own.
    public Vision teleVision;
    private boolean teleVisionTried;
    private boolean wasReady;
    // Tap to shoot: a tap arms the shot until the burst is done or another tap cancels it.
    private boolean shotArmed;
    private boolean shootWasDown;
    private boolean ledSet;
    private long lastRumbleNs = Long.MIN_VALUE / 2;

    public Controls controls;

    // True while the driver holds the right stick up or down past BUTTERFLY_THRESHOLD:
    // the robot turns to face the left stick (up) or away from it (down) as it drives.
    public boolean tankMode = false;

    // System.nanoTime() at the start of the current loop, or 0 before the first loop.
    public long nowNs;
    // Seconds between the start of the previous loop and this one; 0 on the first loop.
    public double loopSeconds;
    // Nominal voltage / battery voltage, from HubManager; 1.0 until the first loop.
    // Static so subsystems can read Robot.voltageScale without a Robot reference.
    public static double voltageScale = 1.0;

    public Robot(OpMode opMode) {
        hardwareMap = opMode.hardwareMap;
        telemetry = opMode.telemetry;
        voltageScale = 1.0;  // don't carry over the last OpMode's reading

        hubManager = new HubManager(hardwareMap);
        follower = Constants.create(hardwareMap);

        drivetrain = new Drivetrain(hardwareMap, follower);
        intake = new Intake(hardwareMap);
        flowerArm = new FlowerArm(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        hood = new Hood(hardwareMap);
        butterfly = new Butterfly(hardwareMap);
        subsystems = new ArrayList<>(Arrays.asList(drivetrain,
                intake, flowerArm, turret, shooter, hood, butterfly));

        shotSolver = new ShotSolver(this);
        shotController = new ShotController(this);
        shootGate = new ShootGate(this);

        controls = new Controls(opMode);
    }

    public void start() {
        shooter.state = Shooter.State.ENABLED;
    }
    public void update() {
        beginLoop();
        controls.update();
        runDrive();
        runResetPose();
        runShotController();
        runIntake();
        runFlowerArm();

        updateTelemetry();
    }

    /**
     * Start of every loop, TeleOp or Auto: clear the bulk cache so sensor reads are fresh,
     * then set the loop time and voltage. update() calls it; an auto calls it itself.
     */
    public void beginLoop() {
        hubManager.clearBulkCache();
        updateLoopTime();
    }

    // Called once at the top of each loop so every class sees the same time and voltage.
    private void updateLoopTime() {
        long now = System.nanoTime();
        loopSeconds = nowNs == 0 ? 0 : (now - nowNs) / 1e9;
        nowNs = now;
        voltageScale = hubManager.getVoltageScale(nowNs);
    }

    // Left stick drives (field-centric), right stick x turns. Holding the right stick up
    // past BUTTERFLY_THRESHOLD turns the robot to face the left stick's direction instead;
    // holding it down turns the back toward it. See Drivetrain.driveFacingStick.
    // The pose is in the shared (red) field frame, where red's drivers look along +X. Blue's
    // drivers stand at the other end looking along -X, so their sticks are turned around.
    private void runDrive() {
        double flip = alliance == Alliance.BLUE ? -1 : 1;
        double forward = controls.forward() * flip;
        double strafe = controls.strafe() * flip;
        double rotate = controls.rotate();

        tankMode = controls.butterflyEngage();
        // v2: pods down while face-the-stick drive is held, then tank drive (no strafing).
        butterfly.setDown(tankMode);
        if (tankMode && butterfly.isDown()) {
            drivetrain.driveTank(forward, strafe, controls.tankDirection() < 0);
        } else if (tankMode) {
            drivetrain.driveFacingStick(forward, strafe, controls.tankDirection() < 0);
        } else {
            drivetrain.driveFieldCentric(forward, strafe, rotate);
        }
        drivetrain.update();
    }

    // D-pad right / left on either gamepad: the robot is at the reset spot on the drivers'
    // right / left (ControlsConstants.RESET_RIGHT_* / RESET_LEFT_*), so put the pose back
    // there. Use it when odometry has drifted and the aim is off. Driver back / share only
    // fixes the heading (ControlsConstants.RESET_HEADING_H) for when field-centric drive is
    // off but the robot isn't at a reset spot.
    private void runResetPose() {
        if (controls.resetPoseRightPressed()) {
            drivetrain.setPose(FieldPoses.forAlliance(alliance, ControlsConstants.resetRight()));
        } else if (controls.resetPoseLeftPressed()) {
            drivetrain.setPose(FieldPoses.forAlliance(alliance, ControlsConstants.resetLeft()));
        } else if (controls.resetHeadingPressed) {
            // Robot is squared up, front away from the drivers: fix the heading, keep x / y.
            Pose now = drivetrain.getPose();
            double heading = FieldPoses.forAlliance(alliance,
                    new Pose(0, 0, Math.toRadians(ControlsConstants.RESET_HEADING_H))).heading();
            drivetrain.setPose(new Pose(now.x(), now.y(), heading));
        }
    }

    // Right stick button toggles auto/manual aim. In manual the operator's right stick
    // turns the turret. Either right trigger runs the shot sequence.
    private void runShotController() {
        if (controls.shotModeTogglePressed)
            shotController.automaticShot = !shotController.automaticShot;

        if (!shotController.automaticShot) {
            shotController.manualMoveTurret(controls.manualTurret());
        }
        boolean shootDown = controls.shoot();
        if (ShootGateConstants.SHOOT_ON_TAP && !calibrating) {
            if (shootDown && !shootWasDown) {
                shotArmed = !shotArmed;
            }
            if (shotController.burstDone) {
                shotArmed = false;
            }
            shotController.shootPressed = shotArmed;
        } else {
            shotArmed = false;
            shotController.shootPressed = shootDown;
        }
        shootWasDown = shootDown;
        shotController.shooterRpmOffset = controls.shooterRPMOffset;
        shotController.teleop = !calibrating;
        shotController.intaking = controls.intake();
        // Camera veto: read the Limelight only while it is active.
        if (ShootGate.vetoOn() && !calibrating) {
            if (!teleVisionTried) {
                teleVisionTried = true;
                try {
                    teleVision = new Vision(hardwareMap, alliance);
                } catch (IllegalArgumentException notConfigured) {
                    teleVision = null;
                }
            }
            if (teleVision != null) {
                teleVision.update(nowNs);
            }
        }
        // Pre-spin (zone + PRESPIN_IN_ZONE): the wheel only in the zone or while shooting.
        shooter.state = calibrating || shootGate.wantsWheel(shotController.shootPressed
                || shotController.state != ShotController.State.IDLE)
                ? Shooter.State.ENABLED : Shooter.State.DISABLED;
        shotController.update();
        readySignal();
    }

    // Rumble both gamepads when the robot becomes ready to fire, and show it on the LED.
    private void readySignal() {
        if (calibrating || (!shootGate.zoneOn() && !ShootGateConstants.FIRE_GATE)) {
            return;
        }
        boolean ready = shootGate.isReady();
        boolean shooting = shotController.state != ShotController.State.IDLE;
        if (ready && !wasReady && !shooting && ShootGateConstants.READY_RUMBLE_MS > 0
                && (nowNs - lastRumbleNs) * 1e-9 >= ShootGateConstants.READY_RUMBLE_COOLDOWN_S) {
            controls.rumble(ShootGateConstants.READY_RUMBLE_MS);
            lastRumbleNs = nowNs;
        }
        if (ShootGateConstants.READY_LED && (ready != wasReady || !ledSet)) {
            controls.setLed(ready);
            ledSet = true;
        }
        wasReady = ready;
    }

    // Either left trigger runs the intake roller and transfer; either left bumper runs
    // them backwards.
    private void runIntake() {
        Intake.State requested = Intake.State.OFF;
        if (controls.intake())
            requested = Intake.State.INTAKE;
        else if (controls.intakeReverse())
            requested = Intake.State.REVERSE;
        runIntake(requested);
    }

    /**
     * Run the intake for this loop. The shot sequence comes first: the blocker opens for
     * BLOCKER_OPEN and SHOOTING, and SHOOTING feeds. Otherwise the blocker is closed and the
     * intake does what was asked. Call after shotController.update(). Auto calls this directly.
     */
    public void runIntake(Intake.State requested) {
        intake.state = Intake.State.OFF;

        if (shotController.state == ShotController.State.BLOCKER_OPEN) {
            intake.blockerOpen = true;
        } else if (shotController.state == ShotController.State.SHOOTING) {
            intake.blockerOpen = true;
            // Paused between pulses or by the fire gate (TeleOp help); always on otherwise.
            intake.state = shotController.feedNow ? Intake.State.SHOOT : Intake.State.OFF;
        }
        else {
            intake.blockerOpen = false;
            intake.state = requested;
        }

        intake.update();
    }

    // Y on either gamepad toggles the flower arm. It starts up.
    private void runFlowerArm() {
        if (controls.flowerTogglePressed)
            flowerArm.down = !flowerArm.down;
        flowerArm.update();
    }

    public void updateTelemetry() {
        if (ShootGateConstants.SHOOT_ON_TAP && shotArmed) {
            telemetry.addLine("Shot armed: fires when ready (tap again to cancel)");
        }
        if (!calibrating) {
            shootGate.addTelemetry(telemetry);
        }
        shotController.addTelemetry(telemetry);
        for (Subsystem subsystem : subsystems) {
            subsystem.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    public void stop() {
        for (Subsystem subsystem : subsystems) {
            subsystem.stop();
        }
        if (teleVision != null) {
            teleVision.stop();
        }
    }
}