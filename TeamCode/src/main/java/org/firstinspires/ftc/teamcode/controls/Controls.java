package org.firstinspires.ftc.teamcode.controls;

import static org.firstinspires.ftc.teamcode.constants.ControlsConstants.BUTTERFLY_THRESHOLD;
import static org.firstinspires.ftc.teamcode.constants.ControlsConstants.TRIGGER_THRESHOLD;

import static java.lang.Math.abs;
import static java.lang.Math.signum;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.constants.ControlsConstants;
import org.firstinspires.ftc.teamcode.utils.EdgeDetector;

/**
 * Both gamepads. Turns sticks and buttons into intents; Robot decides what they do.
 * Call update() once per loop, before reading any of the *Pressed fields.
 *
 * Driver (gamepad 1):
 *   left stick       drive (field-centric): up = forward, sideways = strafe
 *   right stick x    turn
 *   right stick y    hold up: turn to face the left stick; hold down: face away from it
 *                    (past BUTTERFLY_THRESHOLD; travel is cosine-scaled, see Drivetrain)
 *   left trigger     intake
 *   right trigger    shoot (hold)
 *   Y                flower arm toggle
 *   d-pad right/left robot is at the reset spot on our right / left (as the drivers see
 *                    it; ControlsConstants.RESET_*): reset the pose there
 *   back / share     robot is squared up facing away from us: reset the heading only
 *                    (ControlsConstants.RESET_HEADING_H); x / y stay as they are
 *
 * Operator (gamepad 2):
 *   right stick x    manual turret
 *   right stick btn  toggle auto / manual aim
 *   left trigger     intake
 *   right trigger    shoot (hold)
 *   Y                flower arm toggle
 *   d-pad up / down  shooter RPM trim +/- MANUAL_RPM_STEP
 *   d-pad right/left same as the driver's: reset the pose to the right / left spot
 */
public class Controls {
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
    /** Rumble both gamepads (the TeleOp ready signal). */
    public void rumble(int ms) {
        driver.rumble(ms);
        operator.rumble(ms);
    }

    /** Gamepad LED on both pads: green ready, red not (PS4/PS5-style pads only). */
    public void setLed(boolean ready) {
        double r = ready ? 0 : 1;
        double g = ready ? 1 : 0;
        driver.setLedColor(r, g, 0, Gamepad.LED_DURATION_CONTINUOUS);
        operator.setLedColor(r, g, 0, Gamepad.LED_DURATION_CONTINUOUS);
    }

    public Controls(OpMode opMode) {
        driver = opMode.gamepad1;
        operator = opMode.gamepad2;
    }

    public void update() {
        flowerTogglePressed = flowerToggle.rose(driver.y || operator.y);
        resetHeadingPressed = resetHeading.rose(driver.back || driver.share);
        shotModeTogglePressed = shotModeToggle.rose(operator.right_stick_button);
        if (manualRpmUp.rose(operator.dpad_up))
            shooterRPMOffset += ControlsConstants.MANUAL_RPM_STEP;
        if (manualRpmDown.rose(operator.dpad_down))
            shooterRPMOffset -= ControlsConstants.MANUAL_RPM_STEP;

    }
}
