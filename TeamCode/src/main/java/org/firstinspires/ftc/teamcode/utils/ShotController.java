package org.firstinspires.ftc.teamcode.utils;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

public class ShotController {
    public enum State {
        IDLE,
        BLOCKER_OPEN,
        SHOOTING
    }
    public State state = State.IDLE;
    public boolean shootPressed;
    long blockerOpenedNs;
    public double shooterRpmOffset;
    Shooter shooter;
    Turret turret;
    ShotSolver shotSolver;
    Robot robot;
    public ShotController(Robot robot) {
        this.robot = robot;
        shooter = robot.shooter;
        turret = robot.turret;
        shotSolver = robot.shotSolver;
    }
    public void update() {
        shotSolver.update();
        runTurret(robot.loopSeconds);
        runShooter();
        runState();
    }

    private void runTurret(double loopSeconds) {
        turret.shooting = state == State.SHOOTING;
        turret.setFeedforward(shotSolver.getAngularVelocity());
        turret.pointAt(shotSolver.turretAngle, loopSeconds);
    }
    private void runShooter() {
        shooter.shootRpm = shotSolver.shooterTargetRPM + shooterRpmOffset;
        shooter.update();
    }
    private void runState() {
        if (!shootPressed) {
            state = State.IDLE;
            return;
        }

        switch (state) {
            case IDLE:
                if (shooter.isAtTargetRpm()) {
                    state = State.BLOCKER_OPEN;
                    blockerOpenedNs = robot.nowNs;
                }
                break;
            case BLOCKER_OPEN:
                if (robot.nowNs - blockerOpenedNs >= MathUtil.msToNs(IntakeConstants.BLOCKER_OPEN_TIME_MS)) {
                    state = State.SHOOTING;
                }
                break;
            case SHOOTING:
                break;
        }
    }

    public void stop() {}

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("State", state);
        telemetry.addData("Shooter RPM offset", "%+.0f", shooterRpmOffset);
    }
}
