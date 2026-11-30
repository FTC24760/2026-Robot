package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.constants.VisionConstants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.CellSide;
import org.firstinspires.ftc.teamcode.utils.EdgeDetector;
import org.firstinspires.ftc.teamcode.utils.PoseHandoff;

/**
 * Base for every autonomous OpMode. A subclass only names its alliance and its routine:
 *
 *   @Autonomous(name = "Auto: Rapid Fire Red")
 *   public class RapidFireRedAuto extends AutoOpMode {
 *       public RapidFireRedAuto() { super(Alliance.RED); }
 *       protected AutoRoutine buildRoutine(AutoContext ctx) { return RapidFire.build(ctx); }
 *   }
 *
 * During init, before the match countdown starts (gamepad 1):
 *   d-pad left / right  start preset (where the robot is placed; see StartPreset)
 *   A                   our slot: SOLO / FIRST / SECOND (agreed with the partner)
 *   bumpers             start delay for the SECOND slot, down / up
 *   d-pad up / down     more / fewer collection cycles after the pre-loads
 *   X / B               our LEFT / RIGHT CELL is up (override)
 *   Y                   back to automatic (Limelight if it sees the HIVE, else RIGHT,
 *                       which is how the manual sets up every match)
 * The alliance is the OpMode (Auto: Red / Auto: Blue), so the right TeleOp is preselected.
 *
 * Each loop runs the Robot's parts without the gamepads: the routine sets the background
 * jobs in AutoContext (spin-up, intake, flower arm, shooting), ShotSolver aims at the up
 * CELL from odometry, and ShotController / Robot.runIntake() do the shooting as in TeleOp.
 * Choices are kept for the next match (AutoSelection).
 * The rules (G401) forbid touching the controls once the countdown begins.
 */
public abstract class AutoOpMode extends OpMode {
    private final Alliance alliance;

    private Robot robot;
    // Only used to see which CELL is up; null without a Limelight or with USE_AUTO_AIM off.
    private Vision vision;
    private AutoContext ctx;
    private AutoRoutine routine;
    private boolean routineStarted;

    // Driver's choice during init; null means "let the Limelight decide".
    private CellSide chosenSide;
    private CellSide seenSide;

    private final EdgeDetector moreCycles = new EdgeDetector();
    private final EdgeDetector fewerCycles = new EdgeDetector();
    private final EdgeDetector nextPreset = new EdgeDetector();
    private final EdgeDetector previousPreset = new EdgeDetector();
    private final EdgeDetector nextSlot = new EdgeDetector();
    private final EdgeDetector moreDelay = new EdgeDetector();
    private final EdgeDetector lessDelay = new EdgeDetector();

    protected AutoOpMode(Alliance alliance) {
        this.alliance = alliance;
    }

    /** Build this OpMode's routine. Called once from init(). */
    protected abstract AutoRoutine buildRoutine(AutoContext ctx);

    @Override
    public void init() {
        robot = new Robot(this);
        robot.alliance = alliance;
        if (AutoConstants.USE_AUTO_AIM
                && hardwareMap.tryGet(Limelight3A.class, VisionConstants.LIMELIGHT_NAME) != null) {
            vision = new Vision(hardwareMap, alliance);
        }

        ctx = new AutoContext(robot, alliance, defaultSide());
        ctx.hasCamera = vision != null;
        routine = buildRoutine(ctx);
        robot.drivetrain.setPose(routine.startPose(ctx));
        ctx.checkRouteConstants();
    }

    @Override
    public void init_loop() {
        if (moreCycles.rose(gamepad1.dpad_up)) {
            ctx.cycles = Math.min(ctx.cycles + 1, AutoConstants.MAX_CYCLES);
        }
        if (fewerCycles.rose(gamepad1.dpad_down)) {
            ctx.cycles = Math.max(ctx.cycles - 1, 0);
        }
        AutoSelection.cycles = ctx.cycles;

        boolean presetChanged = false;
        if (nextPreset.rose(gamepad1.dpad_right)) {
            AutoSelection.preset = AutoSelection.preset.next();
            presetChanged = true;
        }
        if (previousPreset.rose(gamepad1.dpad_left)) {
            AutoSelection.preset = AutoSelection.preset.previous();
            presetChanged = true;
        }
        if (presetChanged) {
            robot.drivetrain.setPose(routine.startPose(ctx));
        }

        if (nextSlot.rose(gamepad1.a)) {
            AutoSelection.slot = AutoSelection.slot.next();
        }
        if (moreDelay.rose(gamepad1.right_bumper)) {
            AutoSelection.startDelayS = Math.min(
                    AutoSelection.startDelayS + AutoConstants.START_DELAY_STEP_S,
                    AutoConstants.MAX_START_DELAY_S);
        }
        if (lessDelay.rose(gamepad1.left_bumper)) {
            AutoSelection.startDelayS = Math.max(
                    AutoSelection.startDelayS - AutoConstants.START_DELAY_STEP_S, 0);
        }

        if (gamepad1.x) {
            chosenSide = CellSide.LEFT;
        } else if (gamepad1.b) {
            chosenSide = CellSide.RIGHT;
        } else if (gamepad1.y) {
            chosenSide = null;
        }

        // Only read the camera here: nothing may move until the match starts.
        if (vision != null) {
            vision.update(System.nanoTime());
            CellSide seen = seenUpSide(System.nanoTime());
            if (seen != null) {
                seenSide = seen;
            }
        }

        telemetry.addLine(routine.getName() + " (" + alliance + ")");
        Pose start = AutoSelection.preset.pose(ctx);
        telemetry.addData("Start", "%s, %s: x %.1f  y %.1f  heading %.0f   (d-pad left / right)",
                AutoSelection.preset, AutoSelection.preset.where,
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("Slot", "%s   (A)", AutoSelection.slot);
        telemetry.addData("Start delay", AutoSelection.slot == AutoSelection.Slot.SECOND
                ? String.format("%.1f s   (bumpers)", AutoSelection.startDelayS)
                : "none (only for SECOND)");
        telemetry.addData("Cycles after pre-loads", "%d   (d-pad up / down)", ctx.cycles);
        addWarnings();
        telemetry.addData("Up CELL", "%s  [%s]", startSide(), sideSource());
        telemetry.addLine("X = LEFT CELL up, B = RIGHT CELL up, Y = automatic");
        telemetry.addLine("Hands off the controller once the countdown starts (G401)");
        for (String w : ctx.zoneWarnings(AutoSelection.preset, startSide())) {
            telemetry.addLine("!! Outside the shooting zone: " + w);
        }
        if (!ctx.sideWarnings().isEmpty()) {
            telemetry.addLine("!! Route goes past our side of the field (G402): " + ctx.sideWarnings());
        }
        telemetry.addData("Limelight sees", seenSide == null ? "nothing" : seenSide + " up");
        telemetry.addLine(vision != null ? "Limelight on: it tracks which CELL is up"
                : "No Limelight: up CELL from the default / driver choice");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.start();
        ctx.setUpSide(startSide());
        robot.drivetrain.setPose(routine.startPose(ctx));
    }

    @Override
    public void loop() {
        robot.beginLoop();
        robot.drivetrain.update();
        if (vision != null) {
            vision.update(robot.nowNs);
        }
        trackUpSide();

        if (!routineStarted) {
            ctx.markStart(ctx.now());
            routine.start(ctx);
            routineStarted = true;
        }

        routine.update(ctx);

        // Background jobs. Shooter before intake, so the intake sees this loop's shot state.
        // The wheel is off (not idling) whenever we are not shooting, e.g. while driving,
        // to save battery.
        robot.shooter.state = ctx.spinUp || ctx.shooting
                ? Shooter.State.ENABLED : Shooter.State.DISABLED;
        // Turret, wheel speed and hood aim at the CELL we believe is up, from odometry.
        robot.shotSolver.target = upCellPose();
        robot.shotSolver.aimTurret = !AutoConstants.LOCK_TURRET_FORWARD;
        robot.shotController.shootPressed = ctx.shooting;
        robot.shotController.update();
        robot.runIntake(ctx.intakeState);
        robot.flowerArm.down = ctx.flowerDown;
        robot.flowerArm.update();

        // For TeleOp to start from (the auto can be stopped at any loop).
        PoseHandoff.save(robot.drivetrain.getPose(), alliance);

        telemetry.addData("Auto step", routine.currentStep());
        telemetry.addData("Up CELL", "%s%s", ctx.upSide, vision != null ? " (Limelight)" : "");
        telemetry.addData("Distance to CELL in", "%.1f", robot.shotSolver.targetDistanceIn);
        telemetry.addData("Time left s", "%.1f", ctx.timeLeft());
        robot.updateTelemetry();
    }

    @Override
    public void stop() {
        if (routine != null && routineStarted) {
            routine.stop(ctx);
        }
        if (robot != null && routineStarted) {
            PoseHandoff.save(robot.drivetrain.getPose(), alliance);
        }
        if (robot != null) {
            robot.stop();
        }
        if (vision != null) {
            vision.stop();
        }
    }

    // Selections that look like a mistake.
    private void addWarnings() {
        if (AutoSelection.slot == AutoSelection.Slot.SECOND && AutoSelection.startDelayS <= 0) {
            telemetry.addLine("!! SECOND slot with no delay: we will shoot at the same time as the partner");
        }
        // Rough budget: delay, one pre-load burst, the wait before parking, and the park
        // drive itself. If it does not fit, FullAuto skips the park drive.
        double burstS = AutoConstants.SHOOT_TIMEOUT_S / 2 + AutoConstants.SHOOT_FEED_S;
        double needS = AutoSelection.effectiveDelayS() + burstS
                + AutoConstants.PARK_DELAY_S + AutoConstants.PARK_MIN_TIME_LEFT_S;
        if (AutoConstants.PARK_ENABLED && needS > AutoConstants.AUTO_LENGTH_S) {
            telemetry.addLine(String.format(
                    "!! Delay too long: about %.0f s needed of %.0f, PARK may be skipped",
                    needS, AutoConstants.AUTO_LENGTH_S));
        }
    }

    private CellSide defaultSide() {
        return AutoConstants.START_UP_SIDE;
    }

    private CellSide startSide() {
        if (chosenSide != null) {
            return chosenSide;
        }
        if (AutoConstants.DETECT_UP_SIDE && seenSide != null) {
            return seenSide;
        }
        return defaultSide();
    }

    private String sideSource() {
        if (chosenSide != null) {
            return "driver";
        }
        if (AutoConstants.DETECT_UP_SIDE && seenSide != null) {
            return "Limelight";
        }
        return "default";
    }

    // Follow the HIVE during the auto, e.g. after we or a partner tip it.
    private void trackUpSide() {
        if (!AutoConstants.DETECT_UP_SIDE || vision == null) {
            return;
        }
        CellSide seen = seenUpSide(System.nanoTime());
        if (seen != null) {
            ctx.setUpSide(seen);
        }
    }

    // The aim point (middle) of the CELL we believe is up.
    private Pose upCellPose() {
        return ctx.upSide == CellSide.LEFT
                ? ctx.pose(AutoConstants.LEFT_CELL_X, AutoConstants.LEFT_CELL_Y, 0)
                : ctx.pose(AutoConstants.RIGHT_CELL_X, AutoConstants.RIGHT_CELL_Y, 0);
    }

    private CellSide seenUpSide(long nowNs) {
        Vision.HiveTarget target = vision.getTarget(nowNs);
        if (target == null || !target.cellUp || target.cell.alliance != alliance) {
            return null;
        }
        return CellSide.of(alliance, target.cell.side);
    }
}
