package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Hood servo settings. The hood is a v2 robot feature: with HOOD_ENABLED off (the current
 * robot) nothing ever moves the servo and the shot table's hood column is ignored.
 */
@Configurable
public class HoodConstants {
    // v2: drive the hood from the shot table (ShotSolver.hoodAngle) in TeleOp and Auto, and
    // wait for it to settle before feeding. Off for the current robot (fixed hood).
    public static boolean HOOD_ENABLED = false;
    // PLACEHOLDER: the v2 hood servo's name in the robot configuration. Read when the Robot
    // is built (OpMode init), so set it in Panels before INIT. Missing from the configuration:
    // the hood does nothing and telemetry says so.
    public static String HOOD_SERVO_NAME = "rightHood";
    public static boolean HOOD_REVERSED = false;
    // Added to every position, to trim the hood without retuning the positions below.
    public static double HOOD_OFFSET = 0.0;
    // PLACEHOLDERS (CALIBRATE on v2): the usable servo range. Every position is clamped
    // between these two, so set them before enabling the hood. The table's hood values must
    // fall inside them.
    public static double HOOD_DOWN_POSITION = 0.7;
    public static double HOOD_UP_POSITION = 0.95;
    // No feedback from the servo: a shot waits until the commanded position has stayed within
    // HOOD_SETTLE_DEADBAND for HOOD_SETTLE_S. PLACEHOLDER: the hood's measured full-travel time.
    public static double HOOD_SETTLE_S = 0.3;
    public static double HOOD_SETTLE_DEADBAND = 0.005;
}
