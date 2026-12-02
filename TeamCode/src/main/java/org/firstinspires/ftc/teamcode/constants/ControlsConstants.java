package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
/** Thresholds for turning analog gamepad inputs into on/off controls, and where the
 * TeleOp pose-reset buttons put the robot. */
public class ControlsConstants {
    public static double DRIVE_EXPONENT = 1.5;
    // A trigger counts as pressed above this (0 to 1).
    public static double TRIGGER_THRESHOLD = 0.2;
    // The driver's right stick y must pass this (0 to 1), up or down, for face-the-stick
    // drive (Drivetrain.driveFacingStick).
    public static double BUTTERFLY_THRESHOLD = 0.8;
    // Shooter RPM trim per operator d-pad up / down press (Controls.shooterRPMOffset).
    public static double MANUAL_RPM_STEP = 50;

    // Pose reset (d-pad right / left on either gamepad): where the ROBOT CENTRE is and which
    // way its FRONT faces when the robot is placed at the reset spot on the drivers' right /
    // left. Written for red in the field frame described in AutoConstants (inches, degrees);
    // blue is worked out automatically (FieldPoses), so right / left stay the drivers' own.
    // Defaults are AUTO's start presets A / B: side on against the wall, front facing our
    // alliance wall.
    public static double RESET_LEFT_X = 61.5, RESET_LEFT_Y = 135.5, RESET_LEFT_H = 180;
    public static double RESET_RIGHT_X = 59, RESET_RIGHT_Y = 8.5, RESET_RIGHT_H = 180;

    // Heading reset (driver back / share): the heading, degrees, red field frame, the robot
    // is given when its FRONT points straight away from the drivers. Only the heading is
    // reset (x / y are kept), so field-centric "forward" is fixed at once; aim stays right
    // only as far as the robot really was square. Blue adds 180 (FieldPoses).
    public static double RESET_HEADING_H = 0;

    // Red-side poses (heading converted to radians); Robot turns them for blue.
    public static Pose resetLeft() {
        return new Pose(RESET_LEFT_X, RESET_LEFT_Y, Math.toRadians(RESET_LEFT_H));
    }
    public static Pose resetRight() {
        return new Pose(RESET_RIGHT_X, RESET_RIGHT_Y, Math.toRadians(RESET_RIGHT_H));
    }
}
