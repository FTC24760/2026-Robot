package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

/**
 * The butterfly pods and tank drive (TeleOp only). Pods down = the robot cannot strafe, so
 * the driver holds the right stick Y past ENGAGE_THRESHOLD for field-oriented tank drive.
 * Servo positions come from the old Butterfly code (claudiddivy); confirm them on the robot
 * (Test: Butterfly Servos: triggers/bumpers nudge each pod, read the positions off telemetry). If the servos are missing from the robot configuration the pods
 * are simply not used and tank drive never engages.
 */
@Configurable
public class ButterflyConstants {
    // Off: the pods stay up and tank drive never engages.
    public static boolean ENABLED = true;
    public static String LEFT_SERVO_NAME = "leftButterfly";
    public static String RIGHT_SERVO_NAME = "rightButterfly";

    public static double LEFT_UP_POSITION = 0.20;
    public static double LEFT_DOWN_POSITION = 0.80;
    public static double RIGHT_UP_POSITION = 0.80;
    public static double RIGHT_DOWN_POSITION = 0.20;

    // Driver right stick Y beyond this (up or down) engages tank drive.
    public static double ENGAGE_THRESHOLD = 0.8;
    // Left stick below this magnitude counts as released, and the heading is held.
    public static double TANK_STICK_DEADBAND = 0.1;
    // Multiplies the turn power of Pedro's tuned heading controller (pedro/Constants
    // foresightConfig.headingFeedback) in tank drive: 1 = as tuned, lower = gentler turns.
    public static double TANK_TURN_SCALE = 1.0;
}
