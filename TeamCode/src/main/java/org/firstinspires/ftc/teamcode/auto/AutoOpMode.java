package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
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
 *   A                   our slot: SOLO (sets start A) / PAIR (each robot its own zone)
 *   d-pad up / down     more / fewer collection cycles after the pre-loads
 *   B                   park at PARK_Y / PARK_Y_ALT
 * Which CELL is up at the start comes only from the camera (else RIGHT, which is how the
 * manual sets up every match); there is no driver override.
 * The alliance is the OpMode (Auto: Red / Auto: Blue), so the right TeleOp is preselected.
 *
 * Each loop runs the Robot's parts without the gamepads: the routine sets the background
 * jobs in AutoContext (intake, flower arm, shooting; the wheel always runs), ShotSolver aims from
 * odometry at the CELL on the robot's side of the HIVE, and ShotController /
 * Robot.runIntake() do the shooting as in TeleOp. The auto owns the Limelight (not part of
 * Robot): it reads it only to learn which CELL is up (AutoConstants.USE_CAMERA).
 * Choices are kept for the next match (AutoSelection).
 * The rules (G401) forbid touching the controls once the countdown begins.
 */
public abstract class AutoOpMode extends OpMode {
    private String lastLoggedStep = "";

    private final Alliance alliance;

    private Robot robot;
    // The auto's own Limelight, only for which CELL is up; null without one.
    private Vision vision;
    private AutoContext ctx;
    private AutoRoutine routine;
    private boolean routineStarted;

    // Which CELL the Limelight last saw up during init; null = nothing seen.
    private CellSide seenSide;

    private final EdgeDetector moreCycles = new EdgeDetector();
    private final EdgeDetector fewerCycles = new EdgeDetector();
    private final EdgeDetector nextPreset = new EdgeDetector();
    private final EdgeDetector previousPreset = new EdgeDetector();
    private final EdgeDetector nextSlot = new EdgeDetector();
    private final EdgeDetector togglePark = new EdgeDetector();
    private final EdgeDetector togglePile = new EdgeDetector();

    protected AutoOpMode(Alliance alliance) {
        this.alliance = alliance;
    }

    /** Build this OpMode's routine. Called once from init(). */
    protected abstract AutoRoutine buildRoutine(AutoContext ctx);

    @Override
    public void init() {
        robot = new Robot(this);
        robot.alliance = alliance;
        if (AutoConstants.USE_CAMERA || AutoConstants.CAMERA_CHECK) {
            try {
                vision = new Vision(hardwareMap, alliance);
            } catch (IllegalArgumentException notConfigured) {
                vision = null;
            }
        }

        ctx = new AutoContext(robot, alliance, defaultSide());
        // USE_CAMERA: the camera rules the up CELL all auto. CAMERA_CHECK alone: it is only
        // looked at for the check before a shot (AutoContext.tipAssumed, Steps.toZone).
        ctx.hasCamera = vision != null && AutoConstants.USE_CAMERA;
        ctx.cameraCheck = vision != null && !AutoConstants.USE_CAMERA && AutoConstants.CAMERA_CHECK;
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
            // SOLO starts at A; PAIR keeps whichever start the driver picked.
            StartPreset forSlot = AutoSelection.presetForSlot();
            if (forSlot != AutoSelection.preset) {
                AutoSelection.preset = forSlot;
                robot.drivetrain.setPose(routine.startPose(ctx));
            }
        }

        if (togglePark.rose(gamepad1.b)) {
            AutoSelection.parkAlt = !AutoSelection.parkAlt;
        }
        if (togglePile.rose(gamepad1.x) && !AutoSelection.pair()) {
            AutoSelection.soloRoute = AutoSelection.soloRoute.next();
            // A partner-idle route runs its whole source list.
            AutoConstants.CycleSource[] list = AutoSelection.idleRouteSources();
            ctx.cycles = list != null ? list.length : AutoConstants.DEFAULT_CYCLES;
            AutoSelection.cycles = ctx.cycles;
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
        if (AutoSelection.pair()) {
            telemetry.addLine(AutoSelection.preset == StartPreset.A
                    ? "PAIR from A (stronger robot, tips 1 and 3): Zone A only; GARDEN, wall FLOWER; holds fire while our CELL is down"
                    : String.format("PAIR from B: Zone B only; pre-loads after %.1f s (partner's pre-loads assumed to tip)",
                            AutoConstants.PAIR_PARTNER_PRELOAD_S));
        }
        telemetry.addData("Cycles after pre-loads", "%d   (d-pad up / down)%s", ctx.cycles,
                AutoConstants.GARDEN_ENABLED ? "" : "   GARDEN off");
        telemetry.addData("Park", "y %.0f   (B)", AutoSelection.parkY());
        if (!AutoSelection.pair()) {
            AutoSelection.SoloRoute r = AutoSelection.soloRoute;
            telemetry.addData("SOLO route", "%s   (X)  %s", r,
                    r == AutoSelection.SoloRoute.PARTNER_PILE
                            ? String.format("partner parks, leaves its POLLEN at x %.0f y %.0f",
                                    AutoConstants.PILE_X, AutoConstants.PILE_Y)
                            : r == AutoSelection.SoloRoute.PARTNER_STAYS
                            ? "partner keeps its pre-loads: GARDEN, back FLOWER, wall FLOWER"
                            : "nearest source each cycle");
            if (AutoSelection.partnerIdleRoute() && !AutoConstants.GARDEN_ENABLED) {
                telemetry.addLine("   uses the GARDEN although GARDEN_ENABLED is off");
            }
            if (AutoSelection.partnerIdleRoute() && !ctx.cameraCheck && !ctx.hasCamera) {
                telemetry.addLine("!! No camera: tip 2 is only assumed, a miss is not caught");
            }
        } else if (AutoSelection.preset == StartPreset.A && !AutoConstants.GARDEN_ENABLED) {
            telemetry.addLine("   PAIR from A uses the GARDEN although GARDEN_ENABLED is off");
        }
        addWarnings();
        telemetry.addData("Up CELL", "%s  [%s]", startSide(), sideSource());
        telemetry.addLine("Hands off the controller once the countdown starts (G401)");
        for (String w : ctx.zoneWarnings(AutoSelection.preset, startSide())) {
            telemetry.addLine("!! Outside the shooting zone: " + w);
        }
        if (!ctx.sideWarnings().isEmpty()) {
            telemetry.addLine("!! Route goes past our side of the field (G402): " + ctx.sideWarnings());
        }
        if (vision != null) {
            telemetry.addData("Limelight sees", seenSide == null ? "nothing" : seenSide + " up");
        } else {
            telemetry.addLine(AutoConstants.USE_CAMERA
                    ? "!! No Limelight configured: up CELL from the ball count only"
                    : "Camera off (USE_CAMERA): up CELL from the ball count only");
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
        // The check-only camera is read only on the routes that use it, so the others run
        // exactly as before (no Limelight polling in the loop).
        boolean checkRoute = ctx.cameraCheck && AutoSelection.cameraCheckRoute();
        if (vision != null && (ctx.hasCamera || checkRoute)) {
            vision.update(robot.nowNs);
            if (ctx.hasCamera) {
                trackUpSide();
            } else {
                watchForCheck();
            }
        }

        if (!routineStarted) {
            ctx.markStart(ctx.now());
            routine.start(ctx);
            routineStarted = true;
        }

        routine.update(ctx);

        // Background jobs. Shooter before intake, so the intake sees this loop's shot state.
        // The wheel runs the whole auto, at the table speed for where the robot is, so it is
        // (nearly) at speed whenever a shot starts.
        robot.shooter.state = Shooter.State.ENABLED;
        // Turret, wheel speed and hood aim from odometry at the CELL on the robot's side of
        // the HIVE (ShotSolver), as in TeleOp.
        robot.shotSolver.aimTurret = !AutoConstants.LOCK_TURRET_FORWARD;
        robot.shotController.shootPressed = ctx.shooting;
        robot.shotController.update();
        robot.runIntake(ctx.intakeState);
        ctx.updateFlowerArm();
        robot.flowerArm.down = ctx.flowerDown;
        robot.flowerArm.update();

        // For TeleOp to start from (the auto can be stopped at any loop).
        PoseHandoff.save(robot.drivetrain.getPose(), alliance);

        String stepName = routine.currentStep();
        // Log each step change once; numbers in a name (live RPM) do not count as a change.
        String stepKey = stepName.replaceAll("[0-9.]+", "#");
        if (!stepKey.equals(lastLoggedStep)) {
            // Times to fill in the planned durations in AutoConstants (AVG_SPEED_IN_PER_S, BURST_S ...).
            RobotLog.ii("AutoStep", "%5.1f s left: %s", ctx.timeLeft(), stepName);
            lastLoggedStep = stepKey;
        }
        telemetry.addData("Auto step", stepName);
        telemetry.addData("Up CELL", "%s (camera read %s)", ctx.upSide,
                ctx.lastCellReadS < 0 ? "never"
                        : String.format("%.0f s ago", ctx.now() - ctx.lastCellReadS));
        telemetry.addData("Zone", ctx.inZoneNow(ctx.shotSide()) ? "in zone" : "out of zone");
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
        StartPreset forSlot = AutoSelection.presetForSlot();
        if (forSlot != AutoSelection.preset) {
            telemetry.addLine("!! " + AutoSelection.slot + " normally starts at " + forSlot
                    + ", not " + AutoSelection.preset);
        }
    }

    private CellSide defaultSide() {
        return AutoConstants.START_UP_SIDE;
    }

    // The start side comes from the camera only when it rules the auto (USE_CAMERA); the
    // check-only camera leaves it at the default, as without a camera.
    private CellSide startSide() {
        return ctx.hasCamera && seenSide != null ? seenSide : defaultSide();
    }

    private String sideSource() {
        return ctx.hasCamera && seenSide != null ? "Limelight" : "default";
    }

    // Follow the HIVE during the auto, e.g. after we or a partner tip it.
    private void trackUpSide() {
        // Just after the assumed first tip (AutoContext.settleTipBelief) the camera may still
        // see the old CELL up; do not let it undo the tip yet.
        if (ctx.now() < ctx.cameraIgnoredUntilS) {
            return;
        }
        // A fresh frame of one of our CELLS, up or down, counts as a read. The two CELLS
        // are joined, so seeing one facing down also says the other is up.
        Vision.Fix fix = vision.fix;
        if (fix != null && fix.sighting.cell.alliance == alliance) {
            ctx.lastCellReadS = ctx.now();
            if (!fix.cellUp) {
                ctx.setUpSide(CellSide.of(alliance, fix.sighting.cell.side).other());
            }
        }
        CellSide seen = seenUpSide(robot.nowNs);
        if (seen != null) {
            ctx.setUpSide(seen);
        }
    }

    // Camera check mode: only note which CELL the camera shows up, and since when; the up
    // CELL itself is left alone (Steps.toZone does the check before a shot).
    private void watchForCheck() {
        CellSide seen = seenUpSide(robot.nowNs);
        Vision.Fix fix = vision.fix;
        if (seen == null && fix != null && fix.sighting.cell.alliance == alliance && !fix.cellUp) {
            seen = CellSide.of(alliance, fix.sighting.cell.side).other();
        }
        if (seen != ctx.cameraUpSide) {
            ctx.cameraUpSide = seen;
            ctx.cameraUpSinceS = ctx.now();
        }
    }

    private CellSide seenUpSide(long nowNs) {
        Vision.HiveTarget target = vision.getTarget(nowNs);
        if (target == null || !target.cellUp || target.cell.alliance != alliance) {
            return null;
        }
        return CellSide.of(alliance, target.cell.side);
    }
}
