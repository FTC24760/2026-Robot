package org.firstinspires.ftc.teamcode.subsystems;

import static java.lang.Math.atan2;
import static java.lang.Math.cos;
import static java.lang.Math.hypot;
import static java.lang.Math.pow;
import static java.lang.Math.sin;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ControlsConstants;
import org.firstinspires.ftc.teamcode.constants.DriveConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.utils.MathUtil;

/**
 * Competition drive: mecanum through the Pedro follower, field-centric off the
 * localizer heading, holding position when the sticks are released.
 * Motor names, localizer and follower tuning live in pedro/Constants.
 */
public class Drivetrain implements Subsystem {
    private final Follower follower;
    private Pose pose = new Pose(0, 0, 0);
    private Velocity velocity = Velocity.zero();
    // +1 or -1 while shifting side to side (auto FLOWER collection), 0 when not.
    private int shiftSide;
    private double shiftSideStartS;
    // System.nanoTime() when pose was last read from the localizer.
    private long poseNs = System.nanoTime();

    public Drivetrain(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
    }

    /**
     * Drive relative to the field, and update the localizer. Call once per loop.
     *
     * @param forward positive = away from the driver
     * @param strafe  positive = to the driver's right
     * @param rotate  positive = clockwise
     */
    public void driveFieldCentric(double forward, double strafe, double rotate) {
        double driveHypot = hypot(forward, strafe);
        driveHypot = pow(driveHypot, ControlsConstants.DRIVE_EXPONENT);
        double driveAtan = atan2(forward, strafe);
        // Field vector in the field frame (AutoConstants): +X is away from red's drivers,
        // +Y is to their left. So stick forward -> +X and stick right -> -Y. (It used to
        // pass strafe as X and -forward as Y: a quarter turn off, so after a heading reset
        // forward drove right and right drove forward.) Blue's sticks are flipped in Robot.
        // Pedro uses counter-clockwise-positive rotation.
        DrivePowers powers = ManualDrive.fieldCentric(
                driveHypot * sin(driveAtan),
                driveHypot * -cos(driveAtan),
                -rotate,
                follower.pose().heading()
        );
        follower.manual(powers);
    }

    /**
     * Drive toward the left stick while turning to face it (or face away from it). The
     * stick is field-centric, as in driveFieldCentric. Travel is scaled by the cosine of
     * the heading error, so the robot mostly turns while it is far off and drives at full
     * stick speed once it faces the right way; never backwards (below zero it stops).
     * Inside FACE_STICK_DEADBAND the stick has no direction: no turn. Call once per loop.
     *
     * @param forward  positive = away from the driver
     * @param strafe   positive = to the driver's right
     * @param faceAway false: the front faces the stick direction; true: the back does
     */
    public void driveFacingStick(double forward, double strafe, boolean faceAway) {
        if (hypot(forward, strafe) < DriveConstants.FACE_STICK_DEADBAND) {
            driveFieldCentric(forward, strafe, 0);
            return;
        }

        // Field direction of the stick in Pedro's frame: counter-clockwise from forward,
        // strafe positive to the left.
        double target = atan2(-strafe, forward);
        if (faceAway) {
            target += Math.PI;
        }
        double error = target - follower.pose().heading();
        error = atan2(sin(error), cos(error));

        double scale = Math.max(0, cos(error));
        // driveFieldCentric turns clockwise for positive rotate; the error is counter-clockwise.
        double turn = MathUtil.clamp(DriveConstants.FACE_STICK_KP * error,
                -DriveConstants.FACE_STICK_MAX_TURN, DriveConstants.FACE_STICK_MAX_TURN);
        driveFieldCentric(forward * scale, strafe * scale, -turn);
    }

    // ---- Autonomous ----

    /** Tell the localizer where the robot is. Call once at the start of an auto. */
    public void setPose(Pose pose) {
        moveOrigin(pose);
    }

    /** Run the follower and localizer for one loop of an auto. */
    public void update() {
        follower.update();
    }

    /** Where the localizer thinks the robot is, as of the last update(). */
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
