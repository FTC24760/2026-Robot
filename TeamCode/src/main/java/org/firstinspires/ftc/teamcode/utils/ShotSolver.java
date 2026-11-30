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
 * Without a target (TeleOp, for now) it is a placeholder: straight ahead at MANUAL_RPM
 * with the hood up, and never reports a shot as achievable.
 *
 * With a target (Auto sets it to the up CELL every loop) it aims from odometry: the turret
 * bearing to the target, and wheel speed and hood from ShotTable for the distance.
 */
public class ShotSolver {
    // Hood servo position (not an angle yet).
    public double hoodAngle;
    public double shooterTargetRPM;
    // Turret bearing to aim at, radians to the left of robot forward.
    public double turretAngle;
    // True when the target is in range and the solution can be trusted. Not checked yet.
    public boolean shotAchievable;
    // Field point to shoot at (Pedro frame, inches; heading unused), or null for the
    // placeholder aim. Auto sets it to the up CELL every loop.
    public Pose target;
    // With a target: false keeps the turret straight ahead (aim with the robot's heading)
    // and only sets wheel speed and hood from the distance.
    public boolean aimTurret = true;
    // Robot centre to target, inches; NaN without a target.
    public double targetDistanceIn = Double.NaN;
    Follower follower;
    HiveTracker hiveTracker;
    // Read the alliance as robot.alliance when needed; don't copy it here, because
    // MatchTeleOp sets it after the Robot (and this solver) is built.
    Robot robot;
    public ShotSolver(Robot robot) {
        this.robot = robot;
        follower = robot.follower;
    }

    /** Robot turn rate from odometry, rad/s counter-clockwise; used as turret feedforward. */
    public double getAngularVelocity() {
        return follower.velocity().omega;
    }

    public void update() {
        hoodAngle = HoodConstants.HOOD_UP_POSITION;
        shooterTargetRPM = ShooterConstants.MANUAL_RPM;
        turretAngle = 0;
        shotAchievable = false;
        targetDistanceIn = Double.NaN;
        if (target == null) {
            return;
        }

        Pose me = follower.pose();
        double dx = target.x() - me.x();
        double dy = target.y() - me.y();
        targetDistanceIn = Math.hypot(dx, dy);
        if (aimTurret) {
            double bearing = Math.atan2(dy, dx) - me.heading();
            turretAngle = Math.atan2(Math.sin(bearing), Math.cos(bearing));
        }

        ShotTable.Shot shot = ShotTable.lookup(targetDistanceIn);
        if (shot != null) {
            shooterTargetRPM = shot.rpm;
            hoodAngle = shot.hoodPosition;
            shotAchievable = shot.inRange;
        }
    }

}
