package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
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
    // Hood servo position (not an angle yet).
    public double hoodAngle;
    public double shooterTargetRPM;
    // Turret bearing to aim at, radians to the left of robot forward.
    public double turretAngle;
    // True when the target is in range and the solution can be trusted. Not checked yet.
    public boolean shotAchievable;
    // The CELL being aimed at: the one on the robot's side of the HIVE, with
    // CELL_SWITCH_HYSTERESIS_IN so it does not flick between them at the middle.
    public CellSide upSide = AutoConstants.START_UP_SIDE;
    // Field point being aimed at this loop: that CELL's middle (Pedro frame, inches; heading unused).
    public Pose target;
    // False keeps the turret straight ahead (aim with the robot's heading) and only sets
    // wheel speed and hood from the distance. Auto sets it from LOCK_TURRET_FORWARD.
    public boolean aimTurret = true;
    // Calibration only (Test: Shot Calibration): when not NaN, used instead of the table.
    public double hoodOverride = Double.NaN;
    // Robot centre to target, inches.
    public double targetDistanceIn = Double.NaN;
    Follower follower;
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
        Pose me = follower.pose();
        upSide = sideRobotIsOn(me);
        target = FieldPoses.cell(robot.alliance, upSide);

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
        if (!Double.isNaN(hoodOverride)) {
            hoodAngle = hoodOverride;
        }
    }

    // The CELL nearer the robot; the other one only once it is CELL_SWITCH_HYSTERESIS_IN nearer.
    private CellSide sideRobotIsOn(Pose me) {
        Pose current = FieldPoses.cell(robot.alliance, upSide);
        Pose other = FieldPoses.cell(robot.alliance, upSide.other());
        double toCurrent = Math.hypot(current.x() - me.x(), current.y() - me.y());
        double toOther = Math.hypot(other.x() - me.x(), other.y() - me.y());
        return toOther < toCurrent - AutoConstants.CELL_SWITCH_HYSTERESIS_IN ? upSide.other() : upSide;
    }

}
