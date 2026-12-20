package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Butterfly pods (v2 robot). With ENABLED off (the current robot) the servos are never
 * touched. On: the pods go down while the driver holds face-the-stick drive (right stick Y,
 * ControlsConstants.BUTTERFLY_THRESHOLD) and the robot drives as a tank (no strafing); they
 * go up again on release, at init and at stop, so AUTO (which strafes) always has them up.
 * Servo names and positions are PLACEHOLDERS (CALIBRATE on v2).
 */
@Configurable
public class ButterflyConstants {
    public static boolean ENABLED = false;
    // Read when the Robot is built (OpMode init): set in Panels before INIT.
    public static String LEFT_SERVO_NAME = "leftButterfly";
    public static String RIGHT_SERVO_NAME = "rightButterfly";
    public static double LEFT_UP_POSITION = 0.20;
    public static double LEFT_DOWN_POSITION = 0.80;
    public static double RIGHT_UP_POSITION = 0.80;
    public static double RIGHT_DOWN_POSITION = 0.20;
}
