package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.utils.MathUtil.rpmToTicksPerSecond;
import static org.firstinspires.ftc.teamcode.utils.MathUtil.ticksPerSecondToRpm;

import static java.lang.Math.abs;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.utils.FlywheelController;

public class Shooter implements Subsystem {
    public enum State {
        ENABLED,
        DISABLED
    }

    private final DcMotorEx motor;
    private final FlywheelController controller = new FlywheelController();

    public State state = State.DISABLED;
    private double targetTicksPerSecond;
    private double actualTicksPerSecond;
    public double power;
    public double shootRpm = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, ShooterConstants.MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setDirection(ShooterConstants.direction);
    }
    public void clearShootRpm() {
        shootRpm = Double.NaN;
    }

    public double getShootRpm() {
        if (!Double.isNaN(shootRpm)) {
            return shootRpm;
        }
        return ShooterConstants.MANUAL_RPM;
    }

    public void update() {
        actualTicksPerSecond = motor.getVelocity();

        if (state == State.DISABLED) {
            targetTicksPerSecond = 0.0;
            power = 0.0;
        } else {
            double targetRpm = getStateTargetRpm();

            targetTicksPerSecond = rpmToTicksPerSecond(targetRpm, ShooterConstants.TICKS_PER_REV);

            power = controller.calculate(
                    targetTicksPerSecond,
                    actualTicksPerSecond,
                    Robot.voltageScale
            );

        }
        motor.setPower(power);
    }

    public double getTargetRpm() {
        return ticksPerSecondToRpm(targetTicksPerSecond, ShooterConstants.TICKS_PER_REV);
    }

    public double getActualRpm() {
        return ticksPerSecondToRpm(actualTicksPerSecond, ShooterConstants.TICKS_PER_REV);
    }

    /** True when the wheel is at shooting speed, close enough to feed the next ball. */
    public boolean isAtTargetRpm() {
        return abs(targetTicksPerSecond - actualTicksPerSecond) <= 20;
    }

    @Override
    public void stop() {
        state = State.DISABLED;
        motor.setPower(0);
    }
    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Target RPM", getTargetRpm());
        telemetry.addData("Actual RPM", "%.1f", getActualRpm());
        telemetry.addData("Shooter power", "%.3f", power);
        telemetry.addData("Feedforward", ShooterConstants.kF);
    }
    private double getStateTargetRpm() {
        if (state == State.ENABLED) {
            return getShootRpm();
        }
        else return 0;
    }
}
