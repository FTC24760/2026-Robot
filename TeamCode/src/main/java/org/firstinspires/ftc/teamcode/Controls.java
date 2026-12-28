package org.firstinspires.ftc.teamcode;

import static java.lang.Math.abs;
import static java.lang.Math.signum;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.utils.EdgeDetector;

@Configurable
public class Controls {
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
    // Defaults are AUTO's start presets A / B: back against the wall, front facing the HIVE.
    public static double RESET_LEFT_X = 34.6, RESET_LEFT_Y = 135, RESET_LEFT_H = 270;
    public static double RESET_RIGHT_X = 34.6, RESET_RIGHT_Y = 9, RESET_RIGHT_H = 90;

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
    Gamepad driver;
    Gamepad operator;

    private final EdgeDetector flowerToggle = new EdgeDetector();
    private final EdgeDetector resetPoseRight = new EdgeDetector();
    private final EdgeDetector resetPoseLeft = new EdgeDetector();
    private final EdgeDetector resetHeading = new EdgeDetector();
    private final EdgeDetector shotModeToggle = new EdgeDetector();
    private final EdgeDetector manualRpmUp = new EdgeDetector();
    private final EdgeDetector manualRpmDown = new EdgeDetector();
    // Wheel speed trim, RPM: operator d-pad up / down adds / takes MANUAL_RPM_STEP per press.
    // ShotController adds it to the target speed in both aim modes.
    public double shooterRPMOffset = 0;

    // True only on the loop a button goes down. Set by update().
    public boolean resetPoseRightPressed() {return driver.dpad_right || operator.dpad_right;}
    public boolean resetPoseLeftPressed() {return driver.dpad_left || operator.dpad_left;}
    public boolean resetHeadingPressed;
    public boolean flowerTogglePressed;
    public boolean shotModeTogglePressed;
    public double manualTurret() {return operator.right_stick_x;}
    public double forward() {return -driver.left_stick_y;}
    public double strafe() {return driver.left_stick_x;}
    public double rotate() {return driver.right_stick_x;}

    /** True while the driver's right stick y is past BUTTERFLY_THRESHOLD either way. */
    public boolean butterflyEngage() {
        return abs(driver.right_stick_y) > BUTTERFLY_THRESHOLD;
    }
    /** +1 with the right stick pushed up (face the left stick), -1 pulled down (face away). */
    public double tankDirection() {
        return signum(-driver.right_stick_y);
    }
    public boolean shoot() {return driver.right_trigger > TRIGGER_THRESHOLD ||
                                   operator.right_trigger > TRIGGER_THRESHOLD;}
    public boolean intake() {return driver.left_trigger > TRIGGER_THRESHOLD ||
                                    operator.left_trigger > TRIGGER_THRESHOLD;}
    public boolean intakeReverse() {return driver.left_bumper ||
                                           operator.left_bumper;}
    public Controls(OpMode opMode) {
        driver = opMode.gamepad1;
        operator = opMode.gamepad2;
    }

    public void update() {
        flowerTogglePressed = flowerToggle.rose(driver.y || operator.y);
        resetHeadingPressed = resetHeading.rose(driver.back || driver.share);
        shotModeTogglePressed = shotModeToggle.rose(operator.right_stick_button);
        if (manualRpmUp.rose(operator.dpad_up))
            shooterRPMOffset += MANUAL_RPM_STEP;
        if (manualRpmDown.rose(operator.dpad_down))
            shooterRPMOffset -= MANUAL_RPM_STEP;

    }
}
