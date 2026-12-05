package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.IntakeConstants;
import org.firstinspires.ftc.teamcode.utils.MathUtil;

/**
 * Intake roller, transfer, and the blocker servo that gates the path into the shooter.
 * Set intakeOn, transferOn and blockerOpen, then call update() once per loop; nothing
 * moves until update(). Transfer power is scaled by Robot.voltageScale.
 */
public class Intake implements Subsystem {
    public State state;

    public enum State {
        OFF,
        INTAKE,
        // Roller only, transfer stopped (IntakeConstants.INTAKE_ONLY_POWER). The auto uses
        // it between collecting and shooting.
        INTAKE_ONLY,
        SHOOT,
        REVERSE
    }
    private final DcMotor intakeMotor;
    private final DcMotor transferMotor;
    private final Servo blockerServo;

    // What the intake should do. Set these, then call update() to apply them.
    public boolean blockerOpen;
    private double transferPower;
    private double intakePower;
    // Transfer power at nominal voltage, for example a slower feed while shooting.
    // NaN means use IntakeConstants.TRANSFER_POWER.
    public double transferPowerOverride = Double.NaN;

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, IntakeConstants.INTAKE_MOTOR_NAME);
        transferMotor = hardwareMap.get(DcMotor.class, IntakeConstants.TRANSFER_MOTOR_NAME);
        blockerServo = hardwareMap.get(Servo.class, IntakeConstants.BLOCKER_SERVO_NAME);

        transferMotor.setDirection(IntakeConstants.TRANSFER_DIRECTION);
        intakeMotor.setDirection(IntakeConstants.INTAKE_DIRECTION);

        blockerServo.setPosition(IntakeConstants.BLOCKER_CLOSED_POSITION);
    }

    /** Apply intakeOn, transferOn and blockerOpen to the motors and servo. Call every loop. */
    public void update() {
        blockerServo.setPosition(blockerOpen
                ? IntakeConstants.BLOCKER_OPEN_POSITION
                : IntakeConstants.BLOCKER_CLOSED_POSITION);

        switch (state){

            case OFF:
                setIntakePower(0);
                setTransferPower(0);
                break;
            case INTAKE:
                setIntakePower(IntakeConstants.INTAKE_INTAKE_POWER);
                setTransferPower(IntakeConstants.TRANSFER_INTAKE_POWER);
                break;
            case INTAKE_ONLY:
                setIntakePower(IntakeConstants.INTAKE_ONLY_POWER);
                setTransferPower(0);
                break;
            case SHOOT:
                setIntakePower(IntakeConstants.INTAKE_SHOOT_POWER);
                setTransferPower(IntakeConstants.TRANSFER_SHOOT_POWER);
                break;
            case REVERSE:
                setIntakePower(IntakeConstants.INTAKE_REVERSE_POWER);
                setTransferPower(IntakeConstants.TRANSFER_REVERSE_POWER);
                break;
        }
    }

    public void setTransferPower(double transferPower) {
        double scale = Robot.voltageScale;
        transferMotor.setPower(MathUtil.clamp(transferPower * scale, -1.0, 1.0));
        this.transferPower = transferPower;
    }
    public void setIntakePower(double intakePower) {
        double scale = Robot.voltageScale;
        intakeMotor.setPower(MathUtil.clamp(intakePower * scale, -1.0, 1.0));
        this.intakePower = intakePower;
    }

    @Override
    public void stop() {
        state = State.OFF;
        update();
    }
    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("State", state);
        telemetry.addData("Intake power", "%.2f", intakePower);
        telemetry.addData("Transfer power", "%.2f", transferPower);
        telemetry.addData("Blocker open", blockerOpen ? "yes" : "no");
    }
}
