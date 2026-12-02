package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.constants.ControlsConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.EdgeDetector;
import org.firstinspires.ftc.teamcode.utils.FieldPoses;
import org.firstinspires.ftc.teamcode.utils.HubManager;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * Drive the robot to each AUTO / reset spot on a real field and record where odometry says
 * it is. Prints the recorded values as Java lines to paste into AutoConstants /
 * ControlsConstants, and also writes them to FIRST/pose_calibration.txt on the robot.
 *
 * Init: place the robot on the reference spot (default: red audience corner, see REF_*),
 *   d-pad up/down picks the reference, X / B picks red / blue (blue = you are on the blue
 *   half; values are converted back to the red frame the constants use).
 * Run (gamepad 1):
 *   left stick / right stick x  field-centric drive / turn; hold right bumper for slow
 *   d-pad up / down             pick which pose to record
 *   A                           record the current pose into it (also applied live to the
 *                               constant until the app restarts, so AUTO can be tried at once)
 *   Y                           put the robot back on the reference and press Y to re-zero
 *                               odometry there (if it drifted between spots)
 *
 * Each drive between spots adds a little odometry error, so re-zero on the reference now
 * and then, and check a recorded spot with a tape measure if it looks off.
 */
@Configurable
@TeleOp(name = "Test: Pose Calibrator", group = "Test")
public class PoseCalibrator extends OpMode {
    // Reference CORNER, red frame (AutoConstants axes): the robot in the corner between the
    // red alliance wall and the audience wall, back on the audience wall, front facing away
    // from the audience. The robot is 17 wide and 18 deep, so its centre is 8.5 in from the
    // alliance wall (side on) and 9 in from the audience wall (back on).
    public static double REF_X = 8.5, REF_Y = 9, REF_H = 90;
    // Stick scale while the right bumper is held.
    public static double SLOW_SCALE = 0.3;

    private enum Reference {
        CORNER, START_A, START_B;

        Pose redPose() {
            switch (this) {
                case START_A:
                    return deg(AutoConstants.START_A_X, AutoConstants.START_A_Y, AutoConstants.START_A_H);
                case START_B:
                    return deg(AutoConstants.START_B_X, AutoConstants.START_B_Y, AutoConstants.START_B_H);
                default:
                    return deg(REF_X, REF_Y, REF_H);
            }
        }
    }

    /** A pose that can be recorded: its constant names and where to apply it live. */
    private enum Slot {
        START_A("AutoConstants", "START_A", true),
        START_B("AutoConstants", "START_B", true),
        WALL_FLOWER("AutoConstants", "WALL_FLOWER", true),
        BACK_FLOWER("AutoConstants", "BACK_FLOWER", true),
        GARDEN("AutoConstants", "GARDEN", true),
        GARDEN_LEAD_IN("AutoConstants", "GARDEN_LEAD_IN", false),
        PARK("AutoConstants", "PARK", true),
        RESET_RIGHT("ControlsConstants", "RESET_RIGHT", true),
        RESET_LEFT("ControlsConstants", "RESET_LEFT", true);

        final String owner;
        final String prefix;
        /** false: only X is used (GARDEN_LEAD_IN_X). */
        final boolean fullPose;

        Slot(String owner, String prefix, boolean fullPose) {
            this.owner = owner;
            this.prefix = prefix;
            this.fullPose = fullPose;
        }

        String line(double x, double y, double h) {
            if (!fullPose) {
                return String.format(Locale.US, "public static double %s_X = %.1f;", prefix, x);
            }
            return String.format(Locale.US, "public static double %s_X = %.1f, %s_Y = %.1f, %s_H = %.1f;",
                    prefix, x, prefix, y, prefix, h);
        }

        void apply(double x, double y, double h) {
            switch (this) {
                case START_A: AutoConstants.START_A_X = x; AutoConstants.START_A_Y = y; AutoConstants.START_A_H = h; break;
                case START_B: AutoConstants.START_B_X = x; AutoConstants.START_B_Y = y; AutoConstants.START_B_H = h; break;
                case WALL_FLOWER: AutoConstants.WALL_FLOWER_X = x; AutoConstants.WALL_FLOWER_Y = y; AutoConstants.WALL_FLOWER_H = h; break;
                case BACK_FLOWER: AutoConstants.BACK_FLOWER_X = x; AutoConstants.BACK_FLOWER_Y = y; AutoConstants.BACK_FLOWER_H = h; break;
                case GARDEN: AutoConstants.GARDEN_X = x; AutoConstants.GARDEN_Y = y; AutoConstants.GARDEN_H = h; break;
                case GARDEN_LEAD_IN: AutoConstants.GARDEN_LEAD_IN_X = x; break;
                case PARK: AutoConstants.PARK_X = x; AutoConstants.PARK_Y = y; AutoConstants.PARK_H = h; break;
                case RESET_RIGHT: ControlsConstants.RESET_RIGHT_X = x; ControlsConstants.RESET_RIGHT_Y = y; ControlsConstants.RESET_RIGHT_H = h; break;
                case RESET_LEFT: ControlsConstants.RESET_LEFT_X = x; ControlsConstants.RESET_LEFT_Y = y; ControlsConstants.RESET_LEFT_H = h; break;
            }
        }
    }

    private HubManager hubManager;
    private Drivetrain drivetrain;

    private Alliance alliance = Alliance.RED;
    private Reference reference = Reference.CORNER;
    private int selected;
    // Recorded red-frame lines, by slot ordinal; null = not recorded yet.
    private final String[] recorded = new String[Slot.values().length];

    private final EdgeDetector upEdge = new EdgeDetector();
    private final EdgeDetector downEdge = new EdgeDetector();
    private final EdgeDetector aEdge = new EdgeDetector();
    private final EdgeDetector yEdge = new EdgeDetector();

    @Override
    public void init() {
        hubManager = new HubManager(hardwareMap);
        Follower follower = Constants.create(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap, follower);
    }

    @Override
    public void init_loop() {
        Reference[] refs = Reference.values();
        if (upEdge.rose(gamepad1.dpad_up)) {
            reference = refs[(reference.ordinal() + refs.length - 1) % refs.length];
        }
        if (downEdge.rose(gamepad1.dpad_down)) {
            reference = refs[(reference.ordinal() + 1) % refs.length];
        }
        if (gamepad1.x) {
            alliance = Alliance.RED;
        } else if (gamepad1.b) {
            alliance = Alliance.BLUE;
        }

        Pose ref = reference.redPose();
        telemetry.addLine("Place the robot on the reference, then press START.");
        telemetry.addData("Alliance (X red / B blue)", alliance);
        telemetry.addData("Reference (d-pad)", reference);
        telemetry.addData("  red-frame pose", fmt(ref));
        if (reference == Reference.CORNER) {
            telemetry.addLine("  corner: red alliance wall + audience wall, back on the audience wall");
            telemetry.addLine("  (on blue: the mirrored corner, back on the far wall)");
        }
        telemetry.update();
    }

    @Override
    public void start() {
        rezero();
    }

    @Override
    public void loop() {
        hubManager.clearBulkCache();

        // Same stick handling as TeleOp: the pose is in the red frame, blue drivers look along -X.
        double flip = alliance == Alliance.BLUE ? -1 : 1;
        double scale = gamepad1.right_bumper ? SLOW_SCALE : 1;
        drivetrain.driveFieldCentric(
                -gamepad1.left_stick_y * flip * scale,
                gamepad1.left_stick_x * flip * scale,
                gamepad1.right_stick_x * scale);
        drivetrain.update();

        Slot[] slots = Slot.values();
        if (upEdge.rose(gamepad1.dpad_up)) {
            selected = (selected + slots.length - 1) % slots.length;
        }
        if (downEdge.rose(gamepad1.dpad_down)) {
            selected = (selected + 1) % slots.length;
        }
        if (yEdge.rose(gamepad1.y)) {
            rezero();
        }

        // FieldPoses.forAlliance is its own inverse: a blue-field pose turned back to red.
        Pose red = FieldPoses.forAlliance(alliance, drivetrain.getPose());
        double x = red.x(), y = red.y(), h = normDeg(Math.toDegrees(red.heading()));

        if (aEdge.rose(gamepad1.a)) {
            Slot slot = slots[selected];
            slot.apply(x, y, h);
            recorded[selected] = slot.line(x, y, h);
            RobotLog.ii("PoseCalibrator", slot.owner + ": " + recorded[selected]);
            save();
        }

        telemetry.addData("Pose (red frame)", "x %.1f  y %.1f  h %.1f", x, y, h);
        telemetry.addLine("d-pad pick, A record, Y re-zero on " + reference + ", RB slow");
        telemetry.addLine();
        for (int i = 0; i < slots.length; i++) {
            telemetry.addLine((i == selected ? ">> " : "   ") + slots[i].prefix
                    + (recorded[i] != null ? "  (recorded)" : ""));
        }
        telemetry.addLine();
        telemetry.addLine("---- paste into constants ----");
        for (int i = 0; i < slots.length; i++) {
            if (recorded[i] != null) {
                telemetry.addLine("// " + slots[i].owner);
                telemetry.addLine(recorded[i]);
            }
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        save();
    }

    private void rezero() {
        drivetrain.setPose(FieldPoses.forAlliance(alliance, reference.redPose()));
    }

    // Write every recorded line to FIRST/pose_calibration.txt (overwritten each time).
    private void save() {
        StringBuilder text = new StringBuilder();
        Slot[] slots = Slot.values();
        for (int i = 0; i < slots.length; i++) {
            if (recorded[i] != null) {
                text.append("// ").append(slots[i].owner).append('\n')
                        .append(recorded[i]).append('\n');
            }
        }
        if (text.length() == 0) {
            return;
        }
        File file = new File(AppUtil.FIRST_FOLDER, "pose_calibration.txt");
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(text.toString());
        } catch (IOException e) {
            RobotLog.ee("PoseCalibrator", e, "could not write " + file);
        }
    }

    private static Pose deg(double x, double y, double hDeg) {
        return new Pose(x, y, Math.toRadians(hDeg));
    }

    private static double normDeg(double deg) {
        double d = deg % 360;
        return d < 0 ? d + 360 : d;
    }

    private static String fmt(Pose p) {
        return String.format(Locale.US, "x %.1f  y %.1f  h %.1f",
                p.x(), p.y(), normDeg(Math.toDegrees(p.heading())));
    }
}
