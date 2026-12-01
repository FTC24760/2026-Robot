package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.localization.FusionLocalizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.FusionConstants;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

/**
 * Feeds Limelight fixes into Pedro's FusionLocalizer, so the odometry pose (and the aim
 * from it) is corrected whenever the camera sees our HIVE.
 *
 * Each frame of our up CELL's tag cluster says where the tags are from the robot (forward,
 * left). The tags' field position is known (FusionConstants), so with the robot's heading
 * at the moment the frame was captured, that gives the robot's field x, y. That goes to
 * the filter with the capture time; it applies it at that moment and replays the odometry
 * since, so camera lag does not matter. Heading is left to the Pinpoint (NaN).
 */
public class VisionLocalizer {
    private static final double IN_PER_M = 1 / 0.0254;
    private static final int HISTORY = 50;

    private final Robot robot;
    private final Vision vision;
    private final FusionLocalizer fusion;

    // Recent odometry poses, for the heading at a frame's capture time.
    private final long[] historyNs = new long[HISTORY];
    private final Pose[] historyPose = new Pose[HISTORY];
    private int historyNext;

    public int accepted, rejected;
    public double lastCorrectionIn = Double.NaN;

    private VisionLocalizer(Robot robot, Vision vision, FusionLocalizer fusion) {
        this.robot = robot;
        this.vision = vision;
        this.fusion = fusion;
    }

    /** A VisionLocalizer, or null if fusion is off or there is no Limelight configured. */
    public static VisionLocalizer create(Robot robot, HardwareMap hardwareMap) {
        if (!(robot.follower.localizer instanceof FusionLocalizer)) {
            return null;
        }
        try {
            Vision vision = new Vision(hardwareMap, robot.alliance);
            return new VisionLocalizer(robot, vision, (FusionLocalizer) robot.follower.localizer);
        } catch (IllegalArgumentException notConfigured) {
            return null;
        }
    }

    /** Call once per loop, after the drivetrain (and so the localizer) has updated. */
    public void update() {
        long now = robot.nowNs;
        historyNs[historyNext] = now;
        historyPose[historyNext] = robot.drivetrain.getPose();
        historyNext = (historyNext + 1) % HISTORY;

        vision.alliance = robot.alliance;
        vision.update(now);
        Vision.Fix fix = vision.fix;
        if (fix == null || !fix.cellUp || fix.sighting.cell.alliance != robot.alliance
                || fix.sighting.tagCount < FusionConstants.MIN_TAGS) {
            return;
        }
        Pose then = poseAt(fix.captureNs);
        if (then == null) {
            return;
        }

        Pose tags = tagPosition(CellSide.of(robot.alliance, fix.sighting.cell.side));
        double fwd = fix.sighting.forwardM * IN_PER_M;
        double left = fix.sighting.leftM * IN_PER_M;
        double h = then.heading();
        double x = tags.x() - (fwd * Math.cos(h) - left * Math.sin(h));
        double y = tags.y() - (fwd * Math.sin(h) + left * Math.cos(h));

        double correction = Math.hypot(x - then.x(), y - then.y());
        if (correction > FusionConstants.MAX_CORRECTION_IN) {
            rejected++;
            return;
        }
        fusion.addMeasurement(new Pose(x, y, Double.NaN), fix.captureNs);
        accepted++;
        lastCorrectionIn = correction;
    }

    // The middle of this CELL's tag cluster while it is up, for our alliance.
    private Pose tagPosition(CellSide side) {
        return side == CellSide.LEFT
                ? FieldPoses.forAlliance(robot.alliance, FusionConstants.LEFT_TAGS_X, FusionConstants.LEFT_TAGS_Y, 0)
                : FieldPoses.forAlliance(robot.alliance, FusionConstants.RIGHT_TAGS_X, FusionConstants.RIGHT_TAGS_Y, 0);
    }

    // The latest recorded pose at or before this time, or null if none is that old.
    private Pose poseAt(long ns) {
        Pose best = null;
        long bestNs = Long.MIN_VALUE;
        for (int i = 0; i < HISTORY; i++) {
            if (historyPose[i] != null && historyNs[i] <= ns && historyNs[i] > bestNs) {
                bestNs = historyNs[i];
                best = historyPose[i];
            }
        }
        return best;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Vision fixes", "%d used, %d rejected, last %.1f in",
                accepted, rejected, lastCorrectionIn);
    }

    public void stop() {
        vision.stop();
    }
}
