package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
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

@Configurable
public class Robot {
    public static double MAX_LOOP_SECONDS = 0.1;
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double VOLTAGE_READ_PERIOD_MS = 250;
    OpMode opmode;
    public HardwareMap hardwareMap;
    Telemetry telemetry;
    public Alliance alliance = Alliance.RED;
    HubManager hubManager;
    public Drivetrain drivetrain;
    public Intake intake;
    public FlowerArm flowerArm;
    public Turret turret;
    public Shooter shooter;
    public Follower follower;
    List<Subsystem> subsystems;
    public ShotSolver shotSolver;
    public ShotController shotController;
    Controls controls;
    public boolean tankMode = false;
    public long nowNs;
    public double loopSeconds;
    public static double voltageScale;

    public Robot(OpMode opMode) {
        hardwareMap = opMode.hardwareMap;
        telemetry = opMode.telemetry;
        voltageScale = 1.0;
        hubManager = new HubManager(hardwareMap);
        follower = Constants.create(hardwareMap);

        drivetrain = new Drivetrain(hardwareMap, follower);
        intake = new Intake(hardwareMap);
        flowerArm = new FlowerArm(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        subsystems = new ArrayList<>(Arrays.asList(drivetrain,
                intake, flowerArm, turret, shooter));

        shotSolver = new ShotSolver(this);
        shotController = new ShotController(this);

        controls = new Controls(opMode);
    }
    public void start() {
        shooter.state = Shooter.State.ENABLED;
    }
    public void update() {
        hubManager.clearBulkCache();
        updateLoopTime();
        controls.update();
        runDrive();
        runResetPose();
        runShotController();
        runIntake();
        runFlowerArm();

        updateTelemetry();
    }
    private void updateLoopTime() {
        long now = System.nanoTime();
        loopSeconds = nowNs == 0 ? 0 : (now - nowNs) / 1e9;
        loopSeconds = Math.min(loopSeconds, MAX_LOOP_SECONDS);
        nowNs = now;
        voltageScale = hubManager.getVoltageScale(nowNs);
    }
    private void runDrive() {
        double flip = alliance == Alliance.BLUE ? -1 : 1;
        double forward = controls.forward() * flip;
        double strafe = controls.strafe() * flip;
        double rotate = controls.rotate();

        tankMode = controls.butterflyEngage();
        if (tankMode) {
            drivetrain.driveFacingStick(forward, strafe, controls.tankDirection() < 0);
        } else {
            drivetrain.driveFieldCentric(forward, strafe, rotate);
        }
        drivetrain.update();
    }
    private void runResetPose() {
        if (controls.resetPoseRightPressed()) {
            drivetrain.setPose(FieldPoses.forAlliance(alliance, Controls.resetRight()));
        } else if (controls.resetPoseLeftPressed()) {
            drivetrain.setPose(FieldPoses.forAlliance(alliance, Controls.resetLeft()));
        } else if (controls.resetHeadingPressed) {
            // Robot is squared up, front away from the drivers: fix the heading, keep x / y.
            Pose now = drivetrain.getPose();
            double heading = FieldPoses.forAlliance(alliance,
                    new Pose(0, 0, Math.toRadians(Controls.RESET_HEADING_H))).heading();
            drivetrain.setPose(new Pose(now.x(), now.y(), heading));
        }
    }
    private void runShotController() {
        shotController.shootPressed = controls.shoot();
        shotController.shooterRpmOffset = controls.shooterRPMOffset;
        shotController.update();
    }

    // Either left trigger runs the intake roller and transfer; either left bumper runs
    // them backwards.
    private void runIntake() {
        intake.state = Intake.State.OFF;
        intake.blockerOpen = false;

        if (shotController.state == ShotController.State.BLOCKER_OPEN) {
            intake.blockerOpen = true;
        } else if (shotController.state == ShotController.State.SHOOTING) {
            intake.blockerOpen = true;
            intake.state = Intake.State.SHOOT;
        }
        else if (controls.intake()){
            intake.state = Intake.State.INTAKE;
        }
        if (controls.intakeReverse()) {
            intake.state = Intake.State.REVERSE;
        }

        intake.update();
    }
    private void runFlowerArm() {
        if (controls.flowerTogglePressed)
            flowerArm.down = !flowerArm.down;
        flowerArm.update();
    }

    public void updateTelemetry() {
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
    }
}