package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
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
 *   Y                   back to the default, AutoConstants.START_UP_SIDE (RIGHT, which is
 *                       how the manual sets up every match)
 * The alliance is the OpMode (Auto: Red / Auto: Blue), so the right TeleOp is preselected.
 *
 * Each loop runs the Robot's parts without the gamepads: the routine sets the background
 * jobs in AutoContext (spin-up, intake, flower arm, shooting), ShotSolver aims from
 * odometry at the CELL on the robot's side of the HIVE, and ShotController /
 * Robot.runIntake() do the shooting as in TeleOp. There is no camera: the up CELL is the
 * init choice, changed only by the BALLS_TO_TIP guess (AutoContext.recordShot), and it only
 * decides where the routine drives to shoot.
 * Choices are kept for the next match (AutoSelection).
 * The rules (G401) forbid touching the controls once the countdown begins.
 */
public abstract class AutoOpMode extends OpMode {
    private final Alliance alliance;

    private Robot robot;
    private AutoContext ctx;
    private AutoRoutine routine;
    private boolean routineStarted;

    // Driver's choice during init; null means the default (START_UP_SIDE).
    private CellSide chosenSide;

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

        ctx = new AutoContext(robot, alliance, defaultSide());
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
        // Turret, wheel speed and hood aim from odometry at the CELL on the robot's side of
        // the HIVE (ShotSolver); ctx.upSide only decides where the routine drives to shoot.
        robot.shotSolver.aimTurret = !AutoConstants.LOCK_TURRET_FORWARD;
        robot.shotController.shootPressed = ctx.shooting;
        robot.shotController.update();
        robot.runIntake(ctx.intakeState);
        robot.flowerArm.down = ctx.flowerDown;
        robot.flowerArm.update();

        // For TeleOp to start from (the auto can be stopped at any loop).
        PoseHandoff.save(robot.drivetrain.getPose(), alliance);

        telemetry.addData("Auto step", routine.currentStep());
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
        return chosenSide != null ? chosenSide : defaultSide();
    }

    private String sideSource() {
        return chosenSide != null ? "driver" : "default";
    }
}
