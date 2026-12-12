package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.constants.HoodConstants;
import org.firstinspires.ftc.teamcode.constants.ShootOnMoveConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.constants.TurretConstants;

/**
 * Works out how to hit the HIVE from where the robot is: turret bearing, wheel speed and
 * hood. ShotController calls update() each loop and reads the public fields.
 *
 * Aims from odometry only, in TeleOp and Auto alike. The CELL on the robot's side of the
 * HIVE (the nearer one) is assumed to be up, so that is the target (FieldPoses.cell); the
 * turret bearing is from the robot's pose to it, and wheel speed and hood come from
 * ShotTable for the distance (MANUAL_RPM outside the table). So the aim is only as good as
 * the pose: TeleOp gets it from AUTO's handoff, the start preset, or the reset-pose buttons.
 *
 * Moving: the ball keeps the turret's velocity, so with ShootOnMoveConstants.ENABLED the
 * aim point is the CELL shifted back by that velocity x the flight time (the "virtual
 * target"); bearing, distance, RPM and hood all come from it. turretRate is how fast the
 * bearing is changing (from odometry velocity), which Turret uses to lead its servo lag.
 */
public class ShotSolver {
    // Hood servo position (not an angle yet).
    public double hoodAngle;
    public double shooterTargetRPM;
    // Turret bearing to aim at, radians to the left of robot forward.
    public double turretAngle;
    // How fast turretAngle is changing, rad/s (positive = left), from odometry velocity.
    public double turretRate;
    // True when the target is in range and the solution can be trusted. Not checked yet.
    public boolean shotAchievable;
    // The CELL being aimed at: the one on the robot's side of the HIVE, with
    // CELL_SWITCH_HYSTERESIS_IN so it does not flick between them at the middle.
    public CellSide upSide = AutoConstants.START_UP_SIDE;
    // Field point being aimed at this loop: that CELL's middle (Pedro frame, inches; heading unused).
    public Pose target;
    // Where the turret actually aims: target shifted back by velocity x flightS (the same
    // as target when still or with shoot on the move off).
    public Pose aimPoint;
    // Ball flight time used for the shift, seconds; 0 when shoot on the move is off.
    public double flightS;
    // False keeps the turret straight ahead (aim with the robot's heading) and only sets
    // wheel speed and hood from the distance. Auto sets it from LOCK_TURRET_FORWARD.
    public boolean aimTurret = true;
    // Robot centre to aimPoint, inches. ShotTable rows are measured from the robot centre.
    public double targetDistanceIn = Double.NaN;
    private static final double M_PER_IN = 0.0254;
    Follower follower;
    // Read the alliance as robot.alliance when needed; don't copy it here, because
    // MatchTeleOp sets it after the Robot (and this solver) is built.
    Robot robot;
    public ShotSolver(Robot robot) {
        this.robot = robot;
        follower = robot.follower;
    }

    public void update() {
        hoodAngle = HoodConstants.HOOD_UP_POSITION;
        shooterTargetRPM = ShooterConstants.MANUAL_RPM;
        turretAngle = 0;
        turretRate = 0;
        shotAchievable = false;
        Pose me = follower.pose();
        Velocity v = follower.velocity();  // field frame, in/s and rad/s counter-clockwise
        upSide = sideRobotIsOn(me);
        target = FieldPoses.cell(robot.alliance, upSide);

        // Turret pivot on the field, and its velocity (the pivot swings around the robot
        // centre as it turns). The ball leaves from here with this velocity.
        double h = me.heading();
        double pf = TurretConstants.PIVOT_FORWARD_M / M_PER_IN;
        double pl = TurretConstants.PIVOT_LEFT_M / M_PER_IN;
        double ox = pf * Math.cos(h) - pl * Math.sin(h);
        double oy = pf * Math.sin(h) + pl * Math.cos(h);
        double px = me.x() + ox;
        double py = me.y() + oy;
        double pvx = v.vx - v.omega * oy;
        double pvy = v.vy + v.omega * ox;

        // Virtual target. The flight time depends on the distance, which depends on the
        // shift, so iterate; three passes is plenty for robot speeds.
        double aimX = target.x();
        double aimY = target.y();
        flightS = 0;
        if (ShootOnMoveConstants.ENABLED) {
            for (int i = 0; i < 3; i++) {
                flightS = ShootOnMoveConstants.FLIGHT_TIME_BASE_S
                        + ShootOnMoveConstants.FLIGHT_TIME_PER_IN * Math.hypot(aimX - px, aimY - py);
                double sx = pvx * flightS;
                double sy = pvy * flightS;
                double shift = Math.hypot(sx, sy);
                double max = ShootOnMoveConstants.MAX_SHIFT_IN;
                if (shift > max && max > 0) {
                    sx *= max / shift;
                    sy *= max / shift;
                }
                aimX = target.x() - sx;
                aimY = target.y() - sy;
            }
        }
        aimPoint = new Pose(aimX, aimY, 0);

        targetDistanceIn = Math.hypot(aimX - me.x(), aimY - me.y());
        if (aimTurret) {
            double rx = aimX - px;
            double ry = aimY - py;
            double bearing = Math.atan2(ry, rx) - h;
            turretAngle = Math.atan2(Math.sin(bearing), Math.cos(bearing));

            // d/dt of the field direction to the aim point as the pivot moves, minus the
            // robot's own turn: how fast the turret has to turn to stay on target.
            double r2 = rx * rx + ry * ry;
            if (r2 > 1) {
                turretRate = (ry * pvx - rx * pvy) / r2 - v.omega;
            }
        }

        ShotTable.Shot shot = ShotTable.lookup(targetDistanceIn);
        if (shot != null) {
            shooterTargetRPM = shot.rpm;
            hoodAngle = shot.hoodPosition;
            shotAchievable = shot.inRange;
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
