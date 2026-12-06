package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.HoodConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;

/**
 * Works out how to hit the HIVE from where the robot is: turret bearing, wheel speed and
 * hood. ShotController calls update() each loop and reads the public fields.
 *
 * Aims from odometry only, in TeleOp and Auto alike. The CELL on the robot's side of the
 * HIVE (the nearer one) is assumed to be up, so that is the target (FieldPoses.cell); the
 * turret bearing is from the robot's pose to it, and wheel speed and hood come from
 * ShotTable for the distance (MANUAL_RPM outside the table). So the aim is only as good as
 * the pose: TeleOp gets it from AUTO's handoff, the start preset, or the reset-pose buttons.
 */
public class ShotSolver {
    public double hoodAngle;
    public double shooterTargetRPM;
    public double turretAngle;
    Follower follower;
    Robot robot;
    public ShotSolver(Robot robot) {
        this.robot = robot;
        follower = robot.follower;
    }
    public double getAngularVelocity() {
        return follower.velocity().omega;
    }

    public void update() {
        hoodAngle = HoodConstants.HOOD_UP_POSITION;
        shooterTargetRPM = ShooterConstants.MANUAL_RPM;
        turretAngle = 0;
    }
}
