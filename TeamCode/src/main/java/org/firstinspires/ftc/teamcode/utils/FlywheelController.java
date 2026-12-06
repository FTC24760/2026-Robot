package org.firstinspires.ftc.teamcode.utils;

import static com.sun.tools.javac.jvm.ByteCodes.error;
import static org.firstinspires.ftc.teamcode.constants.ShooterConstants.BANG_BANG_ACTIVATION;
import static org.firstinspires.ftc.teamcode.constants.ShooterConstants.kF;
import static org.firstinspires.ftc.teamcode.constants.ShooterConstants.kP;
import static org.firstinspires.ftc.teamcode.constants.ShooterConstants.kS;

public class FlywheelController {
    public double calculate(double current, double target, double voltageScale) {
        double bangBang = (target - current >= BANG_BANG_ACTIVATION)? 1 : 0;
        return voltageScale * (kS +
                               kF * target +
                               kP * (target - current) +
                               bangBang);
    }
}
