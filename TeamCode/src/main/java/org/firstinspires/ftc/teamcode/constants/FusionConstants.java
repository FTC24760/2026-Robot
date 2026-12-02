package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Vision + odometry fusion (utils/VisionLocalizer, Pedro's FusionLocalizer). The Pinpoint
 * keeps the heading; the Limelight corrects x and y whenever it sees our up CELL's tags.
 * Distances in inches, red field frame (see AutoConstants).
 */
@Configurable
public class FusionConstants {
    // Wrap the Pinpoint in Pedro's FusionLocalizer. Read when the Follower is built (INIT).
    // Off = plain Pinpoint, exactly as before. TeleOp feeds it camera fixes.
    public static boolean ENABLED = true;

    // Where the middle of each CELL's AprilTag cluster is on the field while that CELL is
    // UP (red frame; blue is mirrored). Only up-CELL sightings are used. CALIBRATE: measure
    // on the real HIVE; these start at the aim points (AutoConstants.*_CELL_*).
    public static double RIGHT_TAGS_X = 59, RIGHT_TAGS_Y = 61;
    public static double LEFT_TAGS_X = 59, LEFT_TAGS_Y = 88;

    // Only use a frame that shows at least this many of the CELL's 4 tags: with fewer, the
    // average of the visible tags is not the cluster's middle.
    public static int MIN_TAGS = 4;
    // Ignore a fix that would move the pose more than this (a misread, or the HIVE read as
    // up when it is down). A bigger drift still needs the reset-pose buttons.
    public static double MAX_CORRECTION_IN = 12;

    // ---- Filter tuning. Read when the Follower is built (INIT). ----
    // How far off one camera fix typically is (1 sigma). Higher = trust the camera less.
    public static double CAMERA_SIGMA_IN = 2;
    // How much odometry uncertainty grows per inch driven (variance, in^2 per in). Higher =
    // the camera pulls harder after the robot has moved.
    public static double ODOMETRY_VARIANCE_PER_IN = 0.02;
    // Uncertainty of the start pose (1 sigma).
    public static double START_SIGMA_IN = 2;
}
