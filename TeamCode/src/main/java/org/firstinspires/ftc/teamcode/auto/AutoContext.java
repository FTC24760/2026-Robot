package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.CellSide;
import org.firstinspires.ftc.teamcode.utils.FieldPoses;

/**
 * What steps can see and change while an auto runs: the robot, the alliance, which CELL
 * of our HIVE is up, the clock, and the background jobs (intake, flower
 * arm) that keep running underneath whatever step is active.
 */
public class AutoContext {
    public final Robot robot;
    public final Alliance alliance;

    /** True if AutoOpMode is reading the Limelight (AutoConstants.USE_CAMERA and it is configured). */
    public boolean hasCamera;

    /** Which CELL of our HIVE is up, as our drivers see it. Change it with setUpSide(). */
    public CellSide upSide;

    /**
     * How many tips the camera (or a broken-off burst) has shown since the routine started.
     * A count, not a comparison with the starting side, so two tips are not read as none.
     */
    public int tips;

    /** Which sources a cycle has already emptied, by CycleSource ordinal. */
    public final boolean[] sourceUsed = new boolean[AutoConstants.CycleSource.values().length];
    /** The source of the cycle running now. */
    public AutoConstants.CycleSource chosenSource;

    /** Cycles started so far (0, 1, 2); the next one uses this index. */
    public int cycleIndex;

    /**
     * The CELL to shoot into next. SOLO: whichever is up, whoever tipped it. PAIR: always our
     * own CELL (the zone by our start), so we never drive into the partner's zone; we wait
     * there until the camera shows it up (waitsForCell).
     */
    public CellSide shotSide() {
        return AutoSelection.pair() ? AutoSelection.ownSide(alliance) : upSide;
    }

    /** True while the CELL we shoot into is facing down: hold fire and wait for a tip. */
    public boolean waitsForCell() {
        return shotSide() != upSide;
    }

    /** True if the last shot step stopped early because the HIVE tipped part-way. */
    public boolean shotInterrupted;

    /**
     * Balls still to shoot after a burst that the HIVE's tip cut short (4 minus the balls
     * pushed before the tip, from the feed pulses). The finishing burst at the other CELL
     * counts only these toward the next tip (valid while leftoverPending).
     */
    public int leftoverBalls;
    public boolean leftoverPending;

    /** How many collection cycles to run after the pre-loads (chosen during init). */
    public int cycles = AutoSelection.cycles;

    // Balls we have shot into the current up CELL, for guessing when it tips.
    private int ballsSinceTip;
    private double burstEndS;

    // Background jobs, applied every loop by AutoOpMode.
    public Intake.State intakeState = Intake.State.OFF;
    public boolean flowerDown;
    // When the flower arm was last lowered (ctx.now() seconds), and when it is due to be
    // lowered if that is scheduled (NaN = nothing scheduled; see updateFlowerArm()).
    public double flowerLoweredS;
    public double flowerDownAtS = Double.NaN;
    // Held true by a shot step while it wants to fire: AutoOpMode passes it to
    // ShotController.shootPressed, which runs the TeleOp shot sequence (wait for the wheel,
    // open the blocker, feed).
    public boolean shooting;

    // Set when the route's own park drive starts; the reserve window then stays out of it.
    public boolean parkStarted;

    private double startS;

    // Poses written past our side of the field (G402), found while the routine was built.
    private final List<String> sideWarnings = new ArrayList<>();

    public AutoContext(Robot robot, Alliance alliance, CellSide upSide) {
        this.robot = robot;
        this.alliance = alliance;
        this.upSide = upSide;
    }

    /** Record which CELL is up. A change means the HIVE tipped. */
    public void setUpSide(CellSide side) {
        if (side != upSide) {
            upSide = side;
            tips++;
            ballsSinceTip = 0;
            tipAssumed = false;
        }
    }

    // ---- Camera check (AutoConstants.CAMERA_CHECK) ----
    /** True while the last tip was only assumed from the ball count, not seen or checked. */
    public boolean tipAssumed;
    // Balls in the CELL before the assumed tip, to put back if the check undoes it.
    private int ballsBeforeAssumedTip;
    /** The CELL the camera shows up right now (check mode), null = none; and since when. */
    public CellSide cameraUpSide;
    public double cameraUpSinceS;
    /** True if AutoOpMode reads the Limelight for the camera check. */
    public boolean cameraCheck;

    /** Take it that the up CELL tipped, without having seen it (ball count). */
    private void assumeTip() {
        int before = ballsSinceTip;
        setUpSide(upSide.other());
        tipAssumed = true;
        ballsBeforeAssumedTip = before;
    }

    /**
     * The camera check: the camera has shown the CELL we took to be down still up. Undo the
     * assumed tip (the balls missed or the HIVE did not tip), so the next shot goes there.
     */
    public void undoAssumedTip() {
        upSide = upSide.other();
        tips--;
        ballsSinceTip = Math.min(ballsBeforeAssumedTip, ballsToTip() - 1);
        tipAssumed = false;
    }

    /** When the last burst ended (ctx.now()), 0 = none yet. */
    public double lastBurstEndS() {
        return burstEndS;
    }

    /** Balls needed in the up CELL for the next tip: 3 for the first, then 8. */
    public int ballsToTip() {
        return tips == 0 ? AutoConstants.BALLS_FIRST_TIP : AutoConstants.BALLS_NEXT_TIP;
    }

    /** Record a finished burst: our balls count toward the next tip. */
    public void recordShot(int balls) {
        ballsSinceTip += balls;
        burstEndS = now();
    }

    /** SOLO: our balls in the up CELL have reached the tip threshold (3, then 8). */
    public boolean tipExpected() {
        return !AutoSelection.pair() && ballsSinceTip >= ballsToTip();
    }

    /**
     * After a burst (and the tip watch). The first burst that reaches BALLS_FIRST_TIP is
     * always taken as a tip (ASSUME_FIRST_TIP), whatever the camera shows, and the camera is
     * ignored for FIRST_TIP_CAMERA_GRACE_S. Later: if the camera read the HIVE after the
     * burst, it decides; a CELL it still shows up means the balls missed, so the count is
     * capped below the threshold. With no read since the burst, believe the count and take
     * it that the CELL tipped. A seen tip has already reset the count (setUpSide).
     */
    public void settleTipBelief() {
        if (AutoConstants.ASSUME_FIRST_TIP && tips == 0
                && ballsSinceTip >= AutoConstants.BALLS_FIRST_TIP) {
            setUpSide(upSide.other());
            cameraIgnoredUntilS = now() + AutoConstants.FIRST_TIP_CAMERA_GRACE_S;
            return;
        }
        boolean read = lastCellReadS > burstEndS && burstEndS > 0;
        if (read) {
            if (ballsSinceTip >= ballsToTip()) {
                ballsSinceTip = ballsToTip() - 1;
            }
        } else if (AutoConstants.PREDICT_TIP_WHEN_BLIND && ballsSinceTip >= ballsToTip()) {
            assumeTip();
        }
    }

    void markStart(double nowS) {
        leftoverBalls = 0;
        leftoverPending = false;
        startS = nowS;
        tips = 0;
        ballsSinceTip = 0;
        burstEndS = 0;
        cameraIgnoredUntilS = -1;
        tipAssumed = false;
        cameraUpSide = null;
        cycleIndex = 0;
        java.util.Arrays.fill(sourceUsed, false);
        chosenSource = null;
    }

    /** Until this time (ctx.now()) the camera may not change upSide (after ASSUME_FIRST_TIP). */
    public double cameraIgnoredUntilS = -1;

    /** When (ctx.now()) the camera last read one of our CELLS, up or down; -1 = never. */
    public double lastCellReadS = -1;
    /** When the current trip into the zone started, and which CELL it was planned for. */
    public double tripStartS;
    public CellSide plannedSide;

    /** True if the HIVE has tipped since the routine started (the camera saw it). */
    public boolean tippedSinceStart() {
        return tips > 0;
    }

    /** This loop's time, seconds (from Robot.nowNs). */
    public double now() {
        return robot.nowNs * 1e-9;
    }

    /** Lower the flower arm once its scheduled time comes. AutoOpMode calls it every loop. */
    void updateFlowerArm() {
        if (!Double.isNaN(flowerDownAtS) && now() >= flowerDownAtS) {
            flowerDown = true;
            flowerLoweredS = flowerDownAtS;
            flowerDownAtS = Double.NaN;
        }
    }

    /** Seconds since the auto started. */
    public double elapsed() {
        return now() - startS;
    }

    /** Seconds left in the autonomous period. */
    public double timeLeft() {
        return AutoConstants.AUTO_LENGTH_S - elapsed();
    }

    /**
     * A pose written for red (inches, degrees; see AutoConstants for the axes), converted
     * to this alliance. Write every pose in a routine through this.
     *
     * The blue side is the red side turned half a circle about the field centre (Figure
     * 10-2), so "our left" and "our right" stay the same for both alliances.
     */
    public Pose pose(double x, double y, double headingDeg) {
        if (x > AutoConstants.OWN_SIDE_MAX_X_IN - AutoConstants.OWN_SIDE_MARGIN_IN
                && sideWarnings.size() < 5) {
            sideWarnings.add(String.format("x %.0f y %.0f", x, y));
        }
        return FieldPoses.forAlliance(alliance, x, y, headingDeg);
    }

    /**
     * Run the fixed route poses through pose() so any that are past our side of the field
     * are reported at init (the routine's own poses are only computed as each step starts).
     */
    public void checkRouteConstants() {
        pose(AutoConstants.START_A_X, AutoConstants.START_A_Y, 0);
        pose(AutoConstants.START_B_X, AutoConstants.START_B_Y, 0);
        pose(AutoConstants.GARDEN_LEAD_IN_X, AutoConstants.GARDEN_Y, 0);
        pose(AutoConstants.WALL_FLOWER_X, AutoConstants.WALL_FLOWER_Y, 0);
        pose(AutoConstants.BACK_FLOWER_X, AutoConstants.BACK_FLOWER_Y, 0);
        pose(AutoConstants.GARDEN_X, AutoConstants.GARDEN_Y, 0);
        pose(AutoConstants.PARK_X, AutoConstants.PARK_Y, 0);
        pose(AutoConstants.PARK_X, AutoConstants.PARK_Y_ALT, 0);
        pose(AutoConstants.SHOT_RIGHT_X, AutoConstants.SHOT_RIGHT_Y, 0);
        pose(AutoConstants.SHOT_LEFT_X, AutoConstants.SHOT_LEFT_Y, 0);
        pose(AutoConstants.PILE_X, AutoConstants.PILE_Y, 0);
        pose(AutoConstants.PILE_EXIT_X, AutoConstants.PILE_EXIT_Y, 0);
    }

    /**
     * Problems with the shooting zone, as text for the init screen (red frame, where our
     * RIGHT cell is the AUDIENCE one): the chosen start is outside the zone for the CELL up
     * at the start (the robot drives in first), or a CELL has no usable zone point at all
     * (e.g. the shot table is empty, or the limits leave nothing).
     */
    public List<String> zoneWarnings(StartPreset preset, CellSide upAtStart) {
        List<String> out = new ArrayList<>();
        boolean startB = preset == StartPreset.B;
        double sx = startB ? AutoConstants.START_B_X : AutoConstants.START_A_X;
        double sy = startB ? AutoConstants.START_B_Y : AutoConstants.START_A_Y;
        if (!AutoConstants.FIXED_SHOT_SPOTS && !ZoneTargets.inZone(sx, sy, upAtStart)) {
            out.add(String.format("start %s -> %s CELL: %.0f in, %.0f deg off the opening (drives in first)",
                    preset, upAtStart, ZoneTargets.distanceIn(sx, sy, upAtStart),
                    ZoneTargets.offAxisDeg(sx, sy, upAtStart)));
        }
        for (CellSide cell : CellSide.values()) {
            if (ZoneTargets.target(cell, sx, sy, AutoSelection.pair()) == null) {
                out.add("no usable zone point for the " + cell + " CELL");
            }
        }
        return out;
    }

    /** Poses the routine uses that are past our side of the field in AUTO (red frame). */
    public List<String> sideWarnings() {
        return sideWarnings;
    }

    /** A pose's x as red sees it, for either alliance. */
    public double redX(Pose pose) {
        return alliance == Alliance.BLUE ? AutoConstants.FIELD_SIZE_IN - pose.x() : pose.x();
    }

    /** True if the robot is where a shot into the up CELL can score (shooting zone). */
    public boolean inZoneNow(CellSide cell) {
        Pose p = robot.drivetrain.getPose();
        return ZoneTargets.inZone(redX(p), redY(p), cell);
    }

    /** A pose's distance from the audience wall as red sees it, for either alliance. */
    public double redY(Pose pose) {
        return alliance == Alliance.BLUE ? AutoConstants.FIELD_SIZE_IN - pose.y() : pose.y();
    }
}
