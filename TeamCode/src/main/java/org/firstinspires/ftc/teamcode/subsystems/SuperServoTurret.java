package org.firstinspires.ftc.teamcode.subsystems;

import static java.lang.Math.PI;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;

@Configurable
public class SuperServoTurret implements Subsystem {
    public static String SUPER_SERVO_1_NAME = "ss1";
    public static String SUPER_SERVO_2_NAME = "ss2";
    public static String ENCODER_NAME = "encoder";
    public static double TURRET_OFFSET = 0;
    public static double kAngle = 0;
    public static double kVelocity = 0;
    public static double kFeedforward = 0;

    CRServo SuperServo1;
    CRServo SuperServo2;
    AnalogInput encoder;
    public double targetAngle;
    public double targetVelocity;
    public double velocity;

    double previousAngle;
    Robot robot;
    HardwareMap hardwareMap;
    SuperServoTurret(Robot robot) {
        this.robot = robot;
        hardwareMap = robot.hardwareMap;
        SuperServo1 = hardwareMap.get(CRServo.class, SUPER_SERVO_1_NAME);
        SuperServo1 = hardwareMap.get(CRServo.class, SUPER_SERVO_2_NAME);
        encoder = hardwareMap.get(AnalogInput.class, ENCODER_NAME);
    }
    void update() {
        double angle = readEncoder();
        double loopSeconds = robot.loopSeconds;
        if (loopSeconds > 0)
            velocity = signedAngle(angle - previousAngle) / loopSeconds;
        else
            velocity = 0;

        double angleError = signedAngle(targetAngle - angle);
        double velocityError = targetVelocity - velocity;
        double power = angleError * kAngle +
                       velocityError * kVelocity +
                       targetVelocity * kFeedforward;
        SuperServo1.setPower(power);
        SuperServo2.setPower(power);
    }

    double readEncoder() {
        double angle = encoder.getVoltage()/3.2 * 2;
        angle += TURRET_OFFSET;
        return unsignedAngle(angle);
    }
    double signedAngle(double a) {
        while (a >= PI)
            a -= 2 * PI;
        while (a < -PI)
            a += 2 * PI;
        return a;
    }

    double unsignedAngle(double a) {
        while (a >= 2 * PI)
            a -= 2 * PI;
        while (a < 0)
            a += 2 * PI;
        return a;
    }

    @Override
    public void stop() {
        SuperServo1.setPower(0);
        SuperServo2.setPower(0);
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {

    }

}
