package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ButterflyConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Competition drive: mecanum through the Pedro follower, field-centric off the
 * localizer heading, holding position when the sticks are released.
 * Motor names, localizer and follower tuning live in pedro/Constants.
 */
public class Drivetrain implements Subsystem {
    private final Follower follower;
    private Pose pose = new Pose(0, 0, 0);
    // +1 or -1 while shifting side to side, 0 when not.
    private int shiftSide;
    private double shiftSideStartS;
    private Velocity velocity = Velocity.zero();
    // Heading tank drive is holding or turning to (radians, field frame).
    private double tankTargetHeading;
    // System.nanoTime() when pose was last read from the localizer.
    private long poseNs = System.nanoTime();

    public Drivetrain(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
    }

    /**
     * Drive relative to the field, and update the localizer. Call once per loop.
     *
     * @param forward positive = away from the driver
     * @param strafe  positive = to the driver's right
     * @param rotate  positive = clockwise
     */
    public void driveFieldCentric(double forward, double strafe, double rotate) {
        // Pedro uses left-positive strafe and counter-clockwise-positive rotation.
        DrivePowers powers = ManualDrive.fieldCentric(
                forward,
                -strafe,
                -rotate,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();
        readPose();
    }

    /**
     * Field-oriented tank drive, for when the butterfly pods are down and the robot cannot
     * strafe. The robot turns to face along the stick (or directly away from it) using
     * Pedro's tuned heading controller, and drives with the part of the stick that lies
     * along its forward axis, so it slows while it is still turning. Inputs are the same as
     * driveFieldCentric (the left stick), so the stick means the same direction in both
     * modes. Call resetTankHeading() when tank drive starts. Once per loop, like
     * driveFieldCentric.
     *
     * @param facingAway false: face the stick direction and drive forward;
     *                   true: face away from it and drive backward
     */
    public void driveTank(double forward, double strafe, boolean facingAway) {
        double heading = follower.pose().heading();
        // Field direction of the stick in Pedro's frame (left-positive, CCW angles).
        double fieldLeft = -strafe;
        double magnitude = Math.min(1.0, Math.hypot(forward, fieldLeft));
        double stickAngle = Math.atan2(fieldLeft, forward);

        if (magnitude > ButterflyConstants.TANK_STICK_DEADBAND) {
            tankTargetHeading = facingAway ? stickAngle + Math.PI : stickAngle;
        } else {
            magnitude = 0;
        }

        // The stick vector projected onto the robot's forward axis. Negative when facing
        // away, so the robot backs toward the stick direction.
        double drive = magnitude * Math.cos(stickAngle - heading);
        // Pedro's tuned heading controller, from the follower's foresight tuning.
        DrivePowers locked = ManualDrive.headingLock(
                follower,
                Constants.foresightConfig.headingFeedback.get(),
                new DrivePowers(drive, 0, 0),
                tankTargetHeading);
        double turn = Math.max(-1, Math.min(1, locked.turn() * ButterflyConstants.TANK_TURN_SCALE));
        follower.manual(new DrivePowers(locked.forward(), locked.strafe(), turn));
        follower.update();
        readPose();
    }

    /** Hold the current heading until the stick says otherwise (when tank drive starts). */
    public void resetTankHeading() {
        tankTargetHeading = follower.pose().heading();
    }

    // ---- Autonomous ----

    /** Tell the localizer where the robot is without commanding motor movement. */
    public void setPose(Pose pose) {
        moveOrigin(pose);
    }

    /** Start following a path. Keep calling update() every loop until isBusy() is false. */
    public void follow(Path path) {
        follower.follow(path);
    }

    /** Drive to a pose and hold it against being pushed. */
    public void hold(Pose pose) {
        follower.hold(pose);
    }

    /**
     * Shake side to side around {@code center}: strafe left under power until the robot is
     * half of {@code totalIn} left of it, then right until it is half to the right, and
     * so on. Switches early after {@code maxSideS} on one side. Call every loop; the
     * follower runs from update() or updateHold().
     */
    public void shiftAround(Pose center, double totalIn, double power, double maxSideS, double nowS) {
        double h = center.heading();
        // How far the robot is to the left of the centre, along its own left.
        double offset = -(pose.x() - center.x()) * Math.sin(h) + (pose.y() - center.y()) * Math.cos(h);
        double half = totalIn / 2.0;

        if (shiftSide == 0) {
            shiftSide = 1;
            shiftSideStartS = nowS;
        }
        boolean reached = shiftSide > 0 ? offset >= half : offset <= -half;
        if (reached || nowS - shiftSideStartS >= maxSideS) {
            shiftSide = -shiftSide;
            shiftSideStartS = nowS;
        }

        // Robot-centric; Pedro's strafe is positive to the left.
        follower.manual(new DrivePowers(0, shiftSide * power, 0));
    }

    /** Stop shifting; the next shiftAround() starts again from its first side. */
    public void endShift() {
        shiftSide = 0;
    }

    /** Run the follower for one loop without new stick input (holding or shifting). */
    public void updateHold() {
        follower.update();
        readPose();
    }

    /** True while a path is still being followed. */
    public boolean isBusy() {
        return follower.isBusy();
    }

    /** Run the follower and localizer for one loop of an auto. */
    public void update() {
        follower.update();
        readPose();
    }

    /** Make the robot's current position and heading the field origin. */
    public void resetPose() {
        moveOrigin(new Pose(0, 0, 0));
    }

    /** Pose as of the last driveFieldCentric or update call. */
    public Pose getPose() {
        return pose;
    }

    /** When {@link #getPose()} was read, in System.nanoTime() terms. */
    public long getPoseTimeNs() {
        return poseNs;
    }

    /** Field-frame velocity: inches per second and radians per second (CCW positive). */
    public Velocity getVelocity() {
        return velocity;
    }

    // Tell the localizer it is now at newPose. If the follower is holding position, move
    // the hold target too: it is stored in the old coordinates, so leaving it would make
    // the robot drive and spin back to "where it was" in the new frame.
    private void moveOrigin(Pose newPose) {
        follower.setPose(newPose);
        if (follower.holding()) {
            follower.hold(newPose);
        }
        pose = newPose;
        poseNs = System.nanoTime();
    }

    private void readPose() {
        pose = follower.pose();
        velocity = follower.velocity();
        poseNs = System.nanoTime();
    }

    @Override
    public void stop() {
        // The SDK cuts motor power when the OpMode stops.
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Robot X", pose.x());
        telemetry.addData("Robot Y", pose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(pose.heading()));
    }
}
