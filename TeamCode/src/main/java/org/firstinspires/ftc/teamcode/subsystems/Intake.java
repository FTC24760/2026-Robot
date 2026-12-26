package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.MathUtil;

@Configurable
public class Intake implements Subsystem {
    public static double TRANSFER_REVERSE_POWER = -1;
    public static double INTAKE_REVERSE_POWER = -1;
    public static double INTAKE_SHOOT_POWER = 1;
    public static double TRANSFER_SHOOT_POWER = 1;
    public static double TRANSFER_INTAKE_POWER = 0.6;
    public static double INTAKE_INTAKE_POWER = 1;
    public static double INTAKE_ONLY_POWER = 0.5;
    public static String INTAKE_MOTOR_NAME = "intake";
    public static String TRANSFER_MOTOR_NAME = "transfer";
    public static String BLOCKER_SERVO_NAME = "blocker";
    public static final DcMotorSimple.Direction TRANSFER_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.FORWARD;

    public static double BLOCKER_OPEN_POSITION = 0.032;
    public static double BLOCKER_CLOSED_POSITION = 0.0;
    public static double BLOCKER_OPEN_TIME_MS = 200;
    public static String FLOWER_SERVO_NAME = "flower";
    public static double FLOWER_UP_POSITION = 0.7234;
    public static double FLOWER_DOWN_POSITION = 0.5802;
    public State state;
    public enum State {
        OFF,
        INTAKE,
        INTAKE_ONLY,
        SHOOT,
        REVERSE
    }
    private final DcMotor intakeMotor;
    private final DcMotor transferMotor;
    private final Servo blockerServo;

    public boolean blockerOpen;
    private double transferPower;
    private double intakePower;
    public Intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, INTAKE_MOTOR_NAME);
        transferMotor = hardwareMap.get(DcMotor.class, TRANSFER_MOTOR_NAME);
        blockerServo = hardwareMap.get(Servo.class, BLOCKER_SERVO_NAME);

        transferMotor.setDirection(TRANSFER_DIRECTION);
        intakeMotor.setDirection(INTAKE_DIRECTION);

        blockerServo.setPosition(BLOCKER_CLOSED_POSITION);
    }

    public void update() {
        blockerServo.setPosition(blockerOpen
                ? BLOCKER_OPEN_POSITION
                : BLOCKER_CLOSED_POSITION);

        switch (state){

            case OFF:
                setIntakePower(0);
                setTransferPower(0);
                break;
            case INTAKE:
                setIntakePower(INTAKE_INTAKE_POWER);
                setTransferPower(TRANSFER_INTAKE_POWER);
                break;
            case INTAKE_ONLY:
                setIntakePower(INTAKE_ONLY_POWER);
                setTransferPower(0);
                break;
            case SHOOT:
                setIntakePower(INTAKE_SHOOT_POWER);
                setTransferPower(TRANSFER_SHOOT_POWER);
                break;
            case REVERSE:
                setIntakePower(INTAKE_REVERSE_POWER);
                setTransferPower(TRANSFER_REVERSE_POWER);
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
