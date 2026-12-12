package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConstants {
    public static String LEFT_SERVO_NAME = "leftturret";
    public static String RIGHT_SERVO_NAME = "rightturret";
    public static double LEFT_SERVO_OFFSET = 0.0;
    public static double RIGHT_SERVO_OFFSET = 0.0;

    public static double START_POSITION = 0.490;
    public static double MIN_POSITION = 0.0;
    public static double MAX_POSITION = 1.0;
    // Trim against the servos' gear slop: the turret's weight sits on the right, so under
    // load (shooting) the servo gears give a little and the turret sags right. These are
    // added to the servo command, in degrees, positive = left. HOLD_TRIM_DEG always;
    // SHOOT_TRIM_DEG on top while the shot sequence is feeding (SHOOTING). Tune in Panels:
    // shoot, watch where the turret ends up, and raise the trim until it stays on target.
    public static double HOLD_TRIM_DEG = 2.0;
    public static double SHOOT_TRIM_DEG = 3.0;
    // Manual aiming speed at full stick, in radians per second.
    // 1.3 rad/s (about 75 deg/s) matches the old 0.25 servo position per second.
    public static double MANUAL_RATE = 1.3;

    // ---- Auto-align with the Limelight. CALIBRATE all four. ----
    // Servo position at which the turret points straight ahead on the robot.
    public static double FORWARD_POSITION = 0.500;
    // How many degrees the turret turns between servo position 0 and position 1.
    public static double DEGREES_PER_FULL_TRAVEL = 355;
    // True if raising the servo position turns the turret to the left (seen from above).
    // If auto-align turns away from the HIVE, flip this.
    public static boolean INCREASING_POSITION_TURNS_LEFT = true;
    // Fastest the turret may move while auto-aligning, in servo position per second.
    // Raised from 1.0 so the command is never slower than the servo itself.
    public static double AUTO_MAX_RATE = 3.0;
    // Velocity lead for auto-aim, seconds: the turret is aimed where the target bearing
    // will be this long from now (bearing + bearing rate x this), to cancel the servos' lag
    // while the robot turns or drives. It replaces the old kF feedforward, which pushed the
    // turret the wrong way (left while the robot turned left) and so made it trail more.
    // Tune: spin the robot in place at a steady rate with auto-aim on. Turret trails the
    // target -> raise; turret runs ahead / overshoots when the robot stops -> lower.
    // 0 turns it off. Roughly the servos' response time plus one loop.
    public static double AIM_LEAD_SECONDS = 0.10;
    // Auto-aim leaves the turret alone until the aim point moves more than this, so it
    // does not buzz on noise. Raise it if it still jitters; lower it if aim is too coarse.
    public static double AIM_DEADBAND_DEG = 0.75;
    // The deadband only applies while the bearing changes slower than this (deg/s), i.e.
    // the robot is about still. Faster than this the turret follows every loop.
    public static double AIM_DEADBAND_MAX_RATE_DEG_PER_S = 5;
    // Where the turret's pivot is relative to the robot centre, metres. CALIBRATE.
    // Matters most up close, and for aim while turning (the pivot swings around the centre).
    public static double PIVOT_FORWARD_M = 0.0;
    public static double PIVOT_LEFT_M = 0.0;
    // Only used by Turret.track() (closed-loop on camera error), which auto-aim no longer
    // calls: aim now comes from odometry plus the HIVE's remembered field position.
    public static double TRACKING_GAIN = 4.0;
    public static double DEADBAND_DEG = 1.0;
}
