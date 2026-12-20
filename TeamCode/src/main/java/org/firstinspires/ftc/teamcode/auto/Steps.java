package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.curve;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.utils.CellSide;
import org.firstinspires.ftc.teamcode.utils.ShotController;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.Predicate;

/**
 * Ready-made steps. A routine is a list of these:
 *
 *   driveTo("to shot", ctx -> ctx.pose(48, 96, 135)),
 *   shoot(),
 *   intake(Intake.State.INTAKE),
 *   follow("collect", (ctx, from) -> curve(from, ctx.pose(30, 60, 0), ctx.pose(20, 40, 180))
 *           .linear(from.heading(), Math.toRadians(180))),
 *   ...
 */
public final class Steps {
    private Steps() {
    }

    /** Builds a path at the moment its step starts, from wherever the robot is then. */
    public interface PathFactory {
        Path build(AutoContext ctx, Pose from);
    }

    // Several paths driven one after the other, built when the step starts.
    private interface LegsFactory {
        List<Path> build(AutoContext ctx, Pose from);
    }

    // ---- Driving ----

    /** Drive a path. The path is built when the step starts, so it begins at the robot. */
    public static AutoStep follow(String name, PathFactory path) {
        return follow(name, path, AutoConstants.DRIVE_TIMEOUT_S);
    }

    public static AutoStep follow(String name, PathFactory path, double timeoutS) {
        return new FollowStep(name, (ctx, from) -> Collections.singletonList(path.build(ctx, from)),
                timeoutS);
    }

    /**
     * Drive to a pose. Straight there when the HIVE is not in the way. A drive that
     * crosses from the audience half of the field to the far half (or back) follows one
     * smooth curve bulging out toward our wall (AROUND_HIVE_X) instead, so it never
     * touches the HIVE. Any turn is spread over the drive, the shortest way round, but
     * never done near a wall (WALL_TURN_CLEAR_IN): a drive that starts against a wall with
     * a turn first moves straight off it, and one that ends against a wall finishes its
     * turn first and then moves straight in.
     *
     * Already there (within ALREADY_THERE_IN / _DEG): the drivetrain is not touched at
     * all. A tiny path makes Pedro jerk the robot while it corrects odometry noise.
     */
    public static AutoStep driveTo(String name, Function<AutoContext, Pose> target) {
        return when(name, ctx -> !alreadyAt(ctx, target.apply(ctx)), drivePath(name, target), null);
    }

    private static boolean alreadyAt(AutoContext ctx, Pose to) {
        Pose from = ctx.robot.drivetrain.getPose();
        double turn = Math.atan2(Math.sin(to.heading() - from.heading()),
                Math.cos(to.heading() - from.heading()));
        return Math.hypot(to.x() - from.x(), to.y() - from.y()) < AutoConstants.ALREADY_THERE_IN
                && Math.abs(turn) < Math.toRadians(AutoConstants.ALREADY_THERE_DEG);
    }

    private static AutoStep drivePath(String name, Function<AutoContext, Pose> target) {
        return new FollowStep(name, (ctx, from) -> legs(ctx, from, target.apply(ctx)),
                AutoConstants.DRIVE_TIMEOUT_S);
    }

    private static List<Path> legs(AutoContext ctx, Pose from, Pose to) {
        double turn = Math.atan2(Math.sin(to.heading() - from.heading()),
                Math.cos(to.heading() - from.heading()));
        boolean turns = Math.abs(turn) > Math.toRadians(AutoConstants.WALL_TURN_MAX_DEG);
        List<Path> out = new ArrayList<>();

        Pose a = from;
        if (turns) {
            Pose off = clearOfWalls(from);
            if (Math.hypot(off.x() - from.x(), off.y() - from.y()) > 0.5) {
                out.add(line(from, off).constant(from.heading()));
                a = off;
            }
        }
        Pose b = to;
        if (turns) {
            Pose in = clearOfWalls(to);
            if (Math.hypot(in.x() - to.x(), in.y() - to.y()) > 0.5) {
                b = in;
            }
        }
        if (Math.hypot(b.x() - a.x(), b.y() - a.y()) > 0.5 || out.isEmpty()) {
            out.add(mainLeg(ctx, a, b));
        }
        if (b != to) {
            out.add(line(b, to).constant(to.heading()));
        }
        return out;
    }

    // The pose moved straight away from any wall it is nearer than WALL_TURN_CLEAR_IN to.
    private static Pose clearOfWalls(Pose p) {
        double c = AutoConstants.WALL_TURN_CLEAR_IN;
        double size = AutoConstants.FIELD_SIZE_IN;
        double x = Math.min(Math.max(p.x(), c), size - c);
        double y = Math.min(Math.max(p.y(), c), size - c);
        return new Pose(x, y, p.heading());
    }

    private static Path mainLeg(AutoContext ctx, Pose from, Pose to) {
        double middle = AutoConstants.FIELD_SIZE_IN / 2;
        boolean crossesHive = (ctx.redY(from) - middle) * (ctx.redY(to) - middle) < 0;

        Path path;
        if (crossesHive) {
            double x = ctx.pose(AutoConstants.AROUND_HIVE_X, 0, 0).x();
            path = curve(from, new Pose(x, from.y(), 0), new Pose(x, to.y(), 0), to);
        } else {
            path = line(from, to);
        }
        return headingAlong(path, from.heading(), to.heading());
    }

    // Hold the heading when there is no real turn (so the robot does not hunt), otherwise
    // turn steadily; Pedro takes the shortest way round.
    private static Path headingAlong(Path path, double fromH, double toH) {
        double turn = Math.atan2(Math.sin(toH - fromH), Math.cos(toH - fromH));
        return Math.abs(turn) < Math.toRadians(3) ? path.constant(toH) : path.linear(fromH, toH);
    }

    // ---- Shooting ----

    /**
     * Fire with the TeleOp shot sequence (ShotController: wait for the wheel, open the
     * blocker, feed) for SHOOT_FEED_S of feeding.
     */
    public static AutoStep shoot() {
        return shoot(AutoConstants.SHOOT_FEED_S);
    }

    public static AutoStep shoot(double feedS) {
        return new ShootStep(feedS);
    }

    // ---- FLOWERS ----

    /**
     * Collect from a FLOWER. The arm starts down FLOWER_ARM_DELAY_S after the robot sets
     * off, so it lowers while driving to the line-up point FLOWER_LINE_UP_IN back from the FLOWER pose. There it
     * waits only for whatever is left of FLOWER_ARM_DOWN_S, then pushes straight in under
     * fixed power (no path easing), sits FLOWER_COLLECT_S, pushes back
     * FLOWER_BACK_ARM_DOWN_IN with the arm still down, and starts raising the arm: it keeps
     * rising while the robot drives on to the shot. The intake runs throughout and is left
     * running.
     *
     * @param approach the robot pose in front of the FLOWER where it stops to collect
     */
    public static AutoStep collectFromFlower(String name, Function<AutoContext, Pose> approach) {
        return sequence(name,
                intake(Intake.State.INTAKE),
                flowerArmDownAfter(AutoConstants.FLOWER_ARM_DELAY_S),
                driveTo("line up at " + name, c -> backOff(approach.apply(c), AutoConstants.FLOWER_LINE_UP_IN)),
                awaitArmDown("arm down at " + name),
                pushTo("into " + name, approach),
                waitSeconds(AutoConstants.FLOWER_COLLECT_S),
                pushTo("back off " + name, c -> backOff(approach.apply(c), AutoConstants.FLOWER_BACK_ARM_DOWN_IN)),
                flowerArm(false));
    }

    // A pose moved straight back (opposite to where it faces) by the given distance.
    private static Pose backOff(Pose pose, double inches) {
        double h = pose.heading();
        return new Pose(pose.x() - Math.cos(h) * inches, pose.y() - Math.sin(h) * inches, h);
    }

    // ---- Background jobs (finish at once; the job keeps running) ----

    public static AutoStep intake(Intake.State state) {
        return instant("intake " + state, ctx -> ctx.intakeState = state);
    }

    public static AutoStep flowerArm(boolean down) {
        return instant("flower arm " + (down ? "down" : "up"), ctx -> {
            if (down && !ctx.flowerDown) {
                ctx.flowerLoweredS = ctx.now();
            }
            ctx.flowerDown = down;
            ctx.flowerDownAtS = Double.NaN;
        });
    }

    /**
     * Lower the flower arm {@code delayS} from now, in the background (the next steps,
     * e.g. a drive, run meanwhile). awaitArmDown() waits for it.
     */
    public static AutoStep flowerArmDownAfter(double delayS) {
        return instant("flower arm down in " + delayS + " s", ctx -> {
            if (!ctx.flowerDown) {
                ctx.flowerDownAtS = ctx.now() + delayS;
            }
        });
    }

    /** Wait until the flower arm is down and has had FLOWER_ARM_DOWN_S since it was lowered. */
    public static AutoStep awaitArmDown(String name) {
        return new AutoStep() {
            @Override
            public void start(AutoContext ctx) {
            }

            @Override
            public boolean update(AutoContext ctx) {
                return ctx.flowerDown && Double.isNaN(ctx.flowerDownAtS)
                        && ctx.now() - ctx.flowerLoweredS >= AutoConstants.FLOWER_ARM_DOWN_S;
            }

            @Override
            public String name() {
                return name;
            }
        };
    }

    /**
     * Drive straight (forward or backward along the target's heading) to a pose close by
     * under fixed power FLOWER_PUSH_POWER: no path, so no easing in at the end. Small
     * corrections keep it on the line and at the heading. Stops once the target is reached
     * (or after FLOWER_PUSH_TIMEOUT_S) and holds the target pose.
     */
    public static AutoStep pushTo(String name, Function<AutoContext, Pose> target) {
        return new AutoStep() {
            private Pose to;
            private double startS;
            private double sign;

            // Distance to the target along its heading (positive = ahead).
            private double along(Pose p) {
                double h = to.heading();
                return (to.x() - p.x()) * Math.cos(h) + (to.y() - p.y()) * Math.sin(h);
            }

            @Override
            public void start(AutoContext ctx) {
                to = target.apply(ctx);
                startS = ctx.now();
                sign = Math.signum(along(ctx.robot.drivetrain.getPose()));
            }

            @Override
            public boolean update(AutoContext ctx) {
                Pose p = ctx.robot.drivetrain.getPose();
                if (sign == 0 || sign * along(p) <= AutoConstants.FLOWER_PUSH_DONE_IN
                        || ctx.now() - startS > AutoConstants.FLOWER_PUSH_TIMEOUT_S) {
                    return true;
                }
                double h = p.heading();
                double dx = to.x() - p.x();
                double dy = to.y() - p.y();
                // Off the line, in the robot's frame (left positive), and heading error.
                double left = -dx * Math.sin(h) + dy * Math.cos(h);
                double turn = Math.atan2(Math.sin(to.heading() - h), Math.cos(to.heading() - h));
                double k = AutoConstants.FLOWER_PUSH_CORRECTION;
                ctx.robot.drivetrain.driveRobotCentric(
                        sign * AutoConstants.FLOWER_PUSH_POWER,
                        Math.max(-0.3, Math.min(0.3, k * left)),
                        Math.max(-0.3, Math.min(0.3, 4 * k * turn)));
                return false;
            }

            @Override
            public void end(AutoContext ctx) {
                ctx.robot.drivetrain.hold(to);
            }

            @Override
            public String name() {
                return name;
            }
        };
    }

    // ---- Timing and choices ----

    public static AutoStep waitSeconds(double seconds) {
        return new WaitStep(seconds);
    }

    /** Run some steps in order, as one step. */
    public static AutoStep sequence(String name, AutoStep... steps) {
        return new SequenceStep(name, Arrays.asList(steps));
    }

    /** Run {@code steps} only if at least {@code seconds} of the auto are left. */
    public static AutoStep ifTimeLeft(double seconds, AutoStep... steps) {
        return when("if " + seconds + " s left", ctx -> ctx.timeLeft() >= seconds,
                sequence("", steps), null);
    }

    /**
     * Do one thing if our LEFT CELL is up and another if our RIGHT one is (as our drivers
     * see it). Decided when this step starts, from the latest Limelight view, the
     * driver's choice, or the start default.
     */
    public static AutoStep byUpSide(AutoStep leftUp, AutoStep rightUp) {
        return when("by shot CELL", ctx -> ctx.shotSide() == CellSide.LEFT, leftUp, rightUp);
    }

    /**
     * Get to the shooting zone for the CELL we shoot next. Already in the zone: no drive.
     * Otherwise drive to the nearest usable zone point (ZoneTargets), facing the CELL. If the
     * camera sees the up CELL change on the way, go to the other CELL's zone (at most
     * MAX_REDIRECTS times). PAIR: wait there while our CELL is down. Follow it with shoot(),
     * which waits for the wheel to reach speed before firing.
     */
    public static AutoStep toZone() {
        return new ZoneApproachStep();
    }

    /** The zone target for the CELL that is up now, from where the robot is, as a pose. */
    static Pose zoneTargetPose(AutoContext ctx, CellSide cell) {
        Pose me = ctx.robot.drivetrain.getPose();
        double[] t = ZoneTargets.target(cell, ctx.redX(me), ctx.redY(me), AutoSelection.pair());
        return t == null ? null : ctx.pose(t[0], t[1], t[2]);
    }

    /** Choose between two steps when this step starts. Either may be null (skip). */
    public static AutoStep when(String name, Predicate<AutoContext> test, AutoStep ifTrue,
                                AutoStep ifFalse) {
        return new ChoiceStep(name, test, ifTrue, ifFalse);
    }

    /**
     * After a burst that should have tipped the HIVE: keep watching until the camera sees the
     * tip, at most {@code maxS}. Ends the moment the tip is seen, so a HIVE that tips a little
     * faster or slower costs only its own time. Ends at once without a camera.
     */
    public static AutoStep awaitTip(String name, double maxS) {
        return new AutoStep() {
            private double startS;
            private int tipsAtStart;

            @Override
            public void start(AutoContext ctx) {
                startS = ctx.now();
                tipsAtStart = ctx.tips;
            }

            @Override
            public boolean update(AutoContext ctx) {
                return !ctx.hasCamera
                        || ctx.tips > tipsAtStart || ctx.now() - startS >= maxS;
            }

            @Override
            public String name() {
                return name;
            }
        };
    }

    /** A step that does something once and finishes immediately. */
    public static AutoStep instant(String name, Consumer<AutoContext> action) {
        return new AutoStep() {
            @Override
            public void start(AutoContext ctx) {
                action.accept(ctx);
            }

            @Override
            public boolean update(AutoContext ctx) {
                return true;
            }

            @Override
            public String name() {
                return name;
            }
        };
    }

    // ---- Implementations ----

    private static final class FollowStep implements AutoStep {
        private final String name;
        private final LegsFactory legs;
        private final double timeoutS;
        private double startS;
        private List<Path> paths;
        private int index;

        FollowStep(String name, LegsFactory legs, double timeoutS) {
            this.name = name;
            this.legs = legs;
            this.timeoutS = timeoutS;
        }

        @Override
        public void start(AutoContext ctx) {
            startS = ctx.now();
            paths = legs.build(ctx, ctx.robot.drivetrain.getPose());
            index = 0;
            ctx.robot.drivetrain.follow(paths.get(0));
        }

        @Override
        public boolean update(AutoContext ctx) {
            if (ctx.now() - startS > timeoutS) {
                return true;
            }
            if (ctx.robot.drivetrain.isBusy()) {
                return false;
            }
            index++;
            if (index >= paths.size()) {
                return true;
            }
            ctx.robot.drivetrain.follow(paths.get(index));
            return false;
        }

        @Override
        public String name() {
            return name;
        }
    }

    private static final class ZoneApproachStep implements AutoStep {
        private AutoContext ctx0;
        private AutoStep drive;
        private boolean driving;
        private int redirects;
        // Camera check (AutoConstants.CAMERA_CHECK): done once per approach.
        private boolean checked;
        private double checkStartS;

        @Override
        public void start(AutoContext ctx) {
            ctx0 = ctx;
            redirects = 0;
            checked = false;
            checkStartS = -1;
            plan(ctx);
        }

        /**
         * PAIR, holding fire because our CELL is down: once the HIVE has settled since our
         * last burst, a camera view held steady for CAMERA_CHECK_STEADY_S of our CELL up
         * means it tipped (the partner's shots, or our assumed tip did not happen): take it.
         */
        private void watchForOwnCell(AutoContext ctx) {
            if (!ctx.cameraCheck || !AutoSelection.cameraCheckRoute()) {
                return;
            }
            double now = ctx.now();
            double settledS = ctx.lastBurstEndS() + AutoConstants.CAMERA_CHECK_SETTLE_S;
            CellSide own = ctx.shotSide();
            if (ctx.cameraUpSide == own && now >= settledS
                    && now - Math.max(ctx.cameraUpSinceS, settledS)
                    >= AutoConstants.CAMERA_CHECK_STEADY_S) {
                if (ctx.tipAssumed) {
                    ctx.undoAssumedTip();
                } else {
                    ctx.setUpSide(own);
                }
            }
        }

        /**
         * The camera check before a shot that follows an ASSUMED tip. Returns true while it
         * is still waiting. Undoes the tip if, once the HIVE has settled, the camera steadily
         * shows the CELL we took to be down still up; confirms it if it shows the new one.
         */
        private boolean checking(AutoContext ctx) {
            if (checked || !ctx.cameraCheck || !ctx.tipAssumed
                    || !AutoSelection.cameraCheckRoute()) {
                return false;
            }
            double now = ctx.now();
            if (checkStartS < 0) {
                checkStartS = now;
            }
            double settledS = ctx.lastBurstEndS() + AutoConstants.CAMERA_CHECK_SETTLE_S;
            CellSide seen = ctx.cameraUpSide;
            boolean steady = seen != null && now >= settledS
                    && now - Math.max(ctx.cameraUpSinceS, settledS)
                    >= AutoConstants.CAMERA_CHECK_STEADY_S;
            if (steady && seen != ctx.upSide) {
                // Still up: the tip did not happen. Shoot that CELL again (redirect below).
                ctx.undoAssumedTip();
                checked = true;
                return false;
            }
            if (steady) {
                ctx.tipAssumed = false;
                checked = true;
                return false;
            }
            if (now >= Math.max(checkStartS, settledS) + AutoConstants.CAMERA_CHECK_WAIT_S) {
                // No clear read: keep the assumption.
                checked = true;
                return false;
            }
            return true;
        }

        private void plan(AutoContext ctx) {
            ctx.plannedSide = ctx.shotSide();
            ctx.tripStartS = ctx.now();
            // Fixed spots: always go to the spot (driveTo skips it if already there).
            Pose target = !AutoConstants.FIXED_SHOT_SPOTS && ctx.inZoneNow(ctx.plannedSide)
                    ? null : zoneTargetPose(ctx, ctx.plannedSide);
            if (target == null) {
                // In the zone already, or no usable point: shoot from here.
                drive = null;
                driving = false;
                return;
            }
            drive = driveTo("to zone (" + ctx.plannedSide + " CELL)", c -> target);
            drive.start(ctx);
            driving = true;
        }

        @Override
        public boolean update(AutoContext ctx) {
            if (driving) {
                if (!drive.update(ctx)) {
                    return false;
                }
                drive.end(ctx);
                driving = false;
            }
            if (checking(ctx)) {
                return false;
            }
            if (ctx.shotSide() != ctx.plannedSide && redirects < AutoConstants.MAX_REDIRECTS) {
                redirects++;
                plan(ctx);
                return false;
            }
            // PAIR only shoots its own CELL: while it faces down, wait until the camera shows
            // it up (the reserve window parks us, balls kept, if it never does).
            if (ctx.waitsForCell()) {
                watchForOwnCell(ctx);
                return false;
            }
            return true;
        }

        @Override
        public void end(AutoContext ctx) {
            if (driving) {
                drive.end(ctx);
                driving = false;
            }
        }

        @Override
        public String name() {
            return driving ? drive.name()
                    : ctx0 != null && !checked && ctx0.cameraCheck && ctx0.tipAssumed
                    && AutoSelection.cameraCheckRoute()
                    ? "camera check: did it tip?"
                    : ctx0 != null && ctx0.waitsForCell() ? "wait for our CELL to tip up"
                    : "in zone";
        }
    }

    /**
     * Shoots for feedS seconds of actual feeding. It holds ctx.shooting, which AutoOpMode
     * passes to ShotController as the shoot button: the TeleOp sequence waits for the wheel,
     * opens the blocker, then feeds (SHOOTING). Gives up if feeding has not started after
     * SHOOT_TIMEOUT_S.
     *
     * If the HIVE tips part-way (the up CELL changes), feeding stops at once so no ball goes
     * into the CELL that is now facing down, and the step ends with ctx.shotInterrupted set,
     * so the routine drives to the other CELL's zone to finish. (The turret cannot swing
     * across from here: ShotSolver aims at the CELL on the robot's side of the HIVE.)
     *
     * Balls are counted from the feeding time, as a share of feedS: BALLS_PER_SHOT x fed / feedS.
     */
    private static final class ShootStep implements AutoStep {
        private final double feedS;
        private double startS;
        // Holding fire until the wheel is at speed (ShotController does not check it yet:
        // Shooter.isAtTargetRpm() is a placeholder).
        private boolean spinningUp;
        private double fedS;
        private double lastS;
        private CellSide aimedAt;
        private AutoContext ctx0;
        // Balls fed when the HIVE tipped mid-burst, estimated from the feeding time (-1 = it
        // did not tip).
        private int fedAtTip;

        ShootStep(double feedS) {
            this.feedS = feedS;
        }

        @Override
        public void start(AutoContext ctx) {
            ctx0 = ctx;
            startS = ctx.now();
            lastS = startS;
            fedS = 0;
            aimedAt = ctx.upSide;
            ctx.shotInterrupted = false;
            fedAtTip = -1;
            spinningUp = true;
            ctx.shooting = false;
        }

        private static boolean wheelReady(AutoContext ctx) {
            double target = ctx.robot.shooter.getTargetRpm();
            return target > 0
                    && ctx.robot.shooter.getActualRpm() >= target - AutoConstants.SPINUP_TOLERANCE_RPM;
        }

        @Override
        public boolean update(AutoContext ctx) {
            double now = ctx.now();
            double dt = now - lastS;
            lastS = now;

            // The HIVE tipped: stop feeding; the routine finishes at the other CELL.
            if (ctx.upSide != aimedAt) {
                fedAtTip = ballsFed();
                ctx.shooting = false;
                ctx.shotInterrupted = true;
                return true;
            }

            // Wait for the wheel (at most SPINUP_MAX_S, then fire anyway). The give-up
            // timeout counts from when we start firing.
            if (spinningUp) {
                if (!wheelReady(ctx) && now - startS < AutoConstants.SPINUP_MAX_S) {
                    return false;
                }
                spinningUp = false;
                startS = now;
                ctx.shooting = true;
            }

            if (ctx.robot.shotController.state == ShotController.State.SHOOTING) {
                fedS += dt;
                return fedS >= feedS;
            }
            // Not feeding yet (wheel or blocker): give up rather than burn the auto. Only
            // before the first ball.
            return fedS == 0 && now - startS > AutoConstants.SHOOT_TIMEOUT_S;
        }

        // Balls fed so far, from the feeding time.
        private int ballsFed() {
            double share = feedS > 0 ? Math.min(1, fedS / feedS) : 1;
            return (int) Math.round(AutoConstants.BALLS_PER_SHOT * share);
        }

        @Override
        public void end(AutoContext ctx) {
            ctx.shooting = false;
            if (fedS <= 0) {
                return;
            }
            // A tip restarts the count for the new up CELL, so only the balls shot after it
            // count: the rest of a burst the tip cut short, carried to the finishing burst.
            if (ctx.shotInterrupted) {
                ctx.leftoverBalls = AutoConstants.BALLS_PER_SHOT - fedAtTip;
                ctx.leftoverPending = true;
            } else if (ctx.leftoverPending) {
                ctx.recordShot(ctx.leftoverBalls);
                ctx.leftoverPending = false;
            } else {
                ctx.recordShot(AutoConstants.BALLS_PER_SHOT);
            }
        }

        @Override
        public String name() {
            // Shows on the "Auto step" telemetry line where the shot is waiting.
            if (ctx0 == null) {
                return "shoot";
            }
            if (spinningUp) {
                return String.format("shoot: spinning up %.0f / %.0f RPM",
                        ctx0.robot.shooter.getActualRpm(), ctx0.robot.shooter.getTargetRpm());
            }
            return "shoot: " + ctx0.robot.shotController.state;
        }
    }

    private static final class WaitStep implements AutoStep {
        private final double seconds;
        private double startS;

        WaitStep(double seconds) {
            this.seconds = seconds;
        }

        @Override
        public void start(AutoContext ctx) {
            startS = ctx.now();
        }

        @Override
        public boolean update(AutoContext ctx) {
            return ctx.now() - startS >= seconds;
        }

        @Override
        public String name() {
            return "wait " + seconds + " s";
        }
    }

    /** Runs a list of steps in order. Also what a whole routine is. */
    static class SequenceStep implements AutoStep {
        private final String name;
        private final List<AutoStep> steps;
        private int index;
        private boolean started;

        SequenceStep(String name, List<AutoStep> steps) {
            this.name = name;
            this.steps = steps;
        }

        @Override
        public void start(AutoContext ctx) {
            index = 0;
            started = false;
        }

        @Override
        public boolean update(AutoContext ctx) {
            // Several instant steps may finish in the same loop.
            while (index < steps.size()) {
                AutoStep step = steps.get(index);
                if (!started) {
                    step.start(ctx);
                    started = true;
                }
                if (!step.update(ctx)) {
                    return false;
                }
                step.end(ctx);
                index++;
                started = false;
            }
            return true;
        }

        @Override
        public void end(AutoContext ctx) {
            if (started && index < steps.size()) {
                steps.get(index).end(ctx);
            }
        }

        @Override
        public String name() {
            if (index < steps.size() && started) {
                String inner = steps.get(index).name();
                return name.isEmpty() ? inner : name + " > " + inner;
            }
            return name;
        }
    }

    private static final class ChoiceStep implements AutoStep {
        private final String name;
        private final Predicate<AutoContext> test;
        private final AutoStep ifTrue;
        private final AutoStep ifFalse;
        private AutoStep chosen;

        ChoiceStep(String name, Predicate<AutoContext> test, AutoStep ifTrue, AutoStep ifFalse) {
            this.name = name;
            this.test = test;
            this.ifTrue = ifTrue;
            this.ifFalse = ifFalse;
        }

        @Override
        public void start(AutoContext ctx) {
            chosen = test.test(ctx) ? ifTrue : ifFalse;
            if (chosen != null) {
                chosen.start(ctx);
            }
        }

        @Override
        public boolean update(AutoContext ctx) {
            return chosen == null || chosen.update(ctx);
        }

        @Override
        public void end(AutoContext ctx) {
            if (chosen != null) {
                chosen.end(ctx);
            }
        }

        @Override
        public String name() {
            return chosen == null ? name + " (skipped)" : chosen.name();
        }
    }
}
