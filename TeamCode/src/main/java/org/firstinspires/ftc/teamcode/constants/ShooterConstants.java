package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Configurable
public class ShooterConstants {
    public static String MOTOR_NAME = "shooter";
    public static DcMotorSimple.Direction direction = DcMotorSimple.Direction.REVERSE;
    public static final double TICKS_PER_REV = 28.0;
    public static double MANUAL_RPM = 3350;
    public static double kF = 0.0004;
    public static double kS = 0.13;
    public static double kP = 0.009;
    public static double BANG_BANG_ACTIVATION = 80;

}
