package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.utils.MathUtil.rpmToTicksPerSecond;
import static org.firstinspires.ftc.teamcode.utils.MathUtil.ticksPerSecondToRpm;

import static java.lang.Math.abs;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;

@Configurable
public class Shooter implements Subsystem {
    public static String MOTOR_NAME = "shooter";
    public static DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;
    public static final double TICKS_PER_REV = 28.0;
    public static double MANUAL_RPM = 3350;
    public static double kV = 0.000385;
    public static double kS = 0.08;
    public static double kP = 0.009;
    public static double BANG_BANG_ACTIVATION = 80;

    public enum State {
        ENABLED,
        DISABLED
    }

    private final DcMotorEx motor;

    public State state = State.DISABLED;
    private double targetTicksPerSecond;
    private double actualTicksPerSecond;
    public double power;
    public double shootRpm = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setDirection(direction);
    }
    public void clearShootRpm() {
        shootRpm = Double.NaN;
    }

    public double getShootRpm() {
        if (!Double.isNaN(shootRpm)) {
            return shootRpm;
        }
        return MANUAL_RPM;
    }

    public void update() {
        actualTicksPerSecond = motor.getVelocity();

        if (state == State.DISABLED) {
            targetTicksPerSecond = 0.0;
            power = 0.0;
        } else {
            double targetRpm = getStateTargetRpm();

            targetTicksPerSecond = rpmToTicksPerSecond(targetRpm, TICKS_PER_REV);

            power = calculate(
                    targetTicksPerSecond,
                    actualTicksPerSecond,
                    Robot.voltageScale
            );

        }
        motor.setPower(power);
    }
    public double calculate(double target, double actual, double voltageScale) {
        if (target - actual >= BANG_BANG_ACTIVATION) {
            return 1;
        }
        if (actual - target >= BANG_BANG_ACTIVATION) {
            return -0.1;
        }
        return voltageScale * (kS +
                kV * target +
                kP * (target - actual));
    }

    public double getTargetRpm() {
        return ticksPerSecondToRpm(targetTicksPerSecond, TICKS_PER_REV);
    }

    public double getActualRpm() {
        return ticksPerSecondToRpm(actualTicksPerSecond, TICKS_PER_REV);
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
        telemetry.addData("Feedforward", kV);
    }
    private double getStateTargetRpm() {
        if (state == State.ENABLED) {
            return getShootRpm();
        }
        else return 0;
    }
}
