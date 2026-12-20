package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoSelection;
import org.firstinspires.ftc.teamcode.auto.ZoneTargets;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.constants.HoodConstants;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.EdgeDetector;
import org.firstinspires.ftc.teamcode.utils.MathUtil;

import java.util.ArrayList;
import java.util.List;

/**
 * Fill ShotTableConstants with measured shots. Runs the normal TeleOp (drive, intake, shoot,
 * auto-aim from odometry, all the usual buttons in Controls) without the shooting help
 * (ShootGateConstants: no zone gate, fire gate or tap to shoot: hold shoot to fire anywhere),
 * plus:
 *
 *   operator d-pad up / down   wheel speed trim (the usual TeleOp RPM trim)
 *   operator B / X             hood + / - HOOD_STEP (only moves it with HoodConstants.HOOD_ENABLED)
 *   operator A                 record a row: distance, RPM and hood now
 *   operator right bumper      back to the table: trim 0, hood from the table
 * (Operator left bumper stays reverse intake, as in TeleOp.)
 *
 * How to use: start at a start preset (or press d-pad right / left at a reset spot) so the
 * pose is right; the distance comes from odometry, as in matches. Drive to a spot, shoot,
 * adjust until the shots score, press A. Repeat at several distances across the area you
 * want to shoot from, including the nearest and farthest (they set the shooting zone). Each
 * row is shown here and in the robot log ("SHOT ROW"), with the off-axis angle, which
 * helps set ShootGateConstants.ZONE_MAX_OFF_AXIS_DEG. Copy the rows into ShotTableConstants.
 *
 * Aims at the RED HIVE unless ALLIANCE is changed (Panels, before INIT).
 */
@Configurable
@TeleOp(name = "Test: Shot Calibration", group = "Test")
public class ShotCalibration extends OpMode {
    public static Alliance ALLIANCE = Alliance.RED;
    public static double HOOD_STEP = 0.01;

    private Robot robot;
    private final List<String> rows = new ArrayList<>();
    private final EdgeDetector hoodUp = new EdgeDetector();
    private final EdgeDetector hoodDown = new EdgeDetector();
    private final EdgeDetector record = new EdgeDetector();
    private final EdgeDetector reset = new EdgeDetector();

    @Override
    public void init() {
        robot = new Robot(this);
        robot.alliance = ALLIANCE;
        // Shoot from anywhere, hold to shoot: no zone gate or other TeleOp shooting help.
        robot.calibrating = true;
        robot.drivetrain.setPose(AutoSelection.preset.pose(ALLIANCE));
        telemetry.addData("Place the robot at", "start preset %s (%s), or reset the pose there",
                AutoSelection.preset, AutoSelection.preset.where);
    }

    @Override
    public void start() {
        robot.start();
    }

    @Override
    public void loop() {
        double table = robot.shotSolver.hoodAngle;
        if (hoodUp.rose(gamepad2.b)) {
            robot.shotSolver.hoodOverride = clampHood(currentHood(table) + HOOD_STEP);
        }
        if (hoodDown.rose(gamepad2.x)) {
            robot.shotSolver.hoodOverride = clampHood(currentHood(table) - HOOD_STEP);
        }
        if (reset.rose(gamepad2.right_bumper)) {
            robot.shotSolver.hoodOverride = Double.NaN;
            robot.controls.shooterRPMOffset = 0;
        }

        double distance = robot.shotSolver.targetDistanceIn;
        double rpm = robot.shotSolver.shooterTargetRPM + robot.controls.shooterRPMOffset;
        double hood = currentHood(table);
        double offAxis = offAxisDeg();
        if (record.rose(gamepad2.a)) {
            String row = Double.isNaN(distance) ? "no distance: not recorded"
                    : String.format("DIST_IN = %.1f, RPM = %.0f, HOOD = %.3f   (off axis %.0f deg)",
                    distance, rpm, hood, offAxis);
            rows.add(row);
            RobotLog.ii("SHOT ROW", row);
        }

        telemetry.addData("Distance to CELL", "%.1f in, %.0f deg off its axis", distance, offAxis);
        telemetry.addData("Trying", "%.0f RPM, hood %.3f%s", rpm, hood,
                robot.hood.inUse() ? "" : "  (hood not moved: HOOD_ENABLED off or no servo)");
        telemetry.addLine("Op: d-pad RPM | B/X hood +/- | A record | RB back to table");
        for (int i = 0; i < rows.size(); i++) {
            telemetry.addData("Row " + (i + 1), rows.get(i));
        }
        // Last: Robot.update() sends the telemetry.
        robot.update();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.shotSolver.hoodOverride = Double.NaN;
            robot.stop();
        }
    }

    private double currentHood(double table) {
        double o = robot.shotSolver.hoodOverride;
        return Double.isNaN(o) ? table : o;
    }

    private static double clampHood(double h) {
        double low = Math.min(HoodConstants.HOOD_DOWN_POSITION, HoodConstants.HOOD_UP_POSITION);
        double high = Math.max(HoodConstants.HOOD_DOWN_POSITION, HoodConstants.HOOD_UP_POSITION);
        return MathUtil.clamp(h, low, high);
    }

    // Off-axis angle of the shot into the CELL being aimed at, from the pose (red frame).
    private double offAxisDeg() {
        Pose p = robot.drivetrain.getPose();
        double size = AutoConstants.FIELD_SIZE_IN;
        boolean blue = ALLIANCE == Alliance.BLUE;
        double x = blue ? size - p.x() : p.x();
        double y = blue ? size - p.y() : p.y();
        return ZoneTargets.offAxisDeg(x, y, robot.shotSolver.upSide);
    }
}
