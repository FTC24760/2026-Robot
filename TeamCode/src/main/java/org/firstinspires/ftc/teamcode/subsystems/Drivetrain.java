package org.firstinspires.ftc.teamcode.subsystems;

import static java.lang.Math.atan2;
import static java.lang.Math.cos;
import static java.lang.Math.hypot;
import static java.lang.Math.pow;
import static java.lang.Math.sin;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Controls;
import org.firstinspires.ftc.teamcode.utils.MathUtil;

/**
 * Competition drive: mecanum through the Pedro follower, field-centric off the
 * localizer heading, holding position when the sticks are released.
 * Motor names, localizer and follower tuning live in pedro/Constants.
 */
@Configurable
public class Drivetrain implements Subsystem {
    public static String FRONT_LEFT_NAME = "lf";
    public static String FRONT_RIGHT_NAME = "rf";
    public static String BACK_LEFT_NAME = "lb";
    public static String BACK_RIGHT_NAME = "rb";
    public static final DcMotorSimple.Direction LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static double FACE_STICK_KP = 1.0;
    public static double FACE_STICK_MAX_TURN = 0.8;
    public static double FACE_STICK_DEADBAND = 0.2;

    private final Follower follower;
    private Pose pose = new Pose(0, 0, 0);
    private Velocity velocity = Velocity.zero();

    public Drivetrain(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
    }

    public void driveFieldCentric(double forward, double strafe, double rotate) {
        double driveHypot = hypot(forward, strafe);
        driveHypot = pow(driveHypot, Controls.DRIVE_EXPONENT);
        double driveAtan = atan2(forward, strafe);
        DrivePowers powers = ManualDrive.fieldCentric(
                driveHypot * sin(driveAtan),
                driveHypot * -cos(driveAtan),
                -rotate,
                follower.pose().heading()
        );
        follower.manual(powers);
    }

    public void driveFacingStick(double forward, double strafe, boolean faceAway) {
        if (hypot(forward, strafe) < FACE_STICK_DEADBAND) {
            driveFieldCentric(forward, strafe, 0);
            return;
        }

        double target = atan2(-strafe, forward);
        if (faceAway) {
            target += Math.PI;
        }
        double error = target - follower.pose().heading();
        error = atan2(sin(error), cos(error));

        double scale = Math.max(0, cos(error));
        double turn = MathUtil.clamp(FACE_STICK_KP * error,
                -FACE_STICK_MAX_TURN, FACE_STICK_MAX_TURN);
        driveFieldCentric(forward * scale, strafe * scale, -turn);
    }

    public void setPose(Pose pose) {
        moveOrigin(pose);
    }
    public void update() {
        follower.update();
    }
    public Pose getPose() {
        return follower.pose();
    }

    private void moveOrigin(Pose newPose) {
        follower.setPose(newPose);
        if (follower.holding()) {
            follower.hold(newPose);
        }
    }
    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Robot X", pose.x());
        telemetry.addData("Robot Y", pose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(pose.heading()));
    }
    @Override
    public void stop() {
    }
}
