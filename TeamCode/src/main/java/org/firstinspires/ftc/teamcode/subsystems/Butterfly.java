package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ButterflyConstants;

/**
 * Butterfly modules: servos that raise or lower the drive pods. Raised in the constructor
 * and in stop(), so the auto (which strafes) always starts with them up. If the servos are
 * not in the robot configuration, or ButterflyConstants.ENABLED is off, the subsystem is
 * unavailable and does nothing.
 */
public class Butterfly implements Subsystem {

    public enum State {
        UP,
        DOWN
    }

    private Servo leftServo;
    private Servo rightServo;
    private State state;
    private String problem;

    public Butterfly(HardwareMap hardwareMap) {
        if (!ButterflyConstants.ENABLED) {
            problem = "off (ButterflyConstants.ENABLED)";
            return;
        }
        try {
            leftServo = hardwareMap.get(Servo.class, ButterflyConstants.LEFT_SERVO_NAME);
            rightServo = hardwareMap.get(Servo.class, ButterflyConstants.RIGHT_SERVO_NAME);
        } catch (IllegalArgumentException e) {
            leftServo = null;
            rightServo = null;
            problem = "servos not in the robot configuration";
            return;
        }
        setUp();
    }

    /** True if the pods can be moved (servos found and enabled). */
    public boolean isAvailable() {
        return leftServo != null && rightServo != null;
    }

    public void setDown() {
        setDown(true);
    }

    public void setUp() {
        setDown(false);
    }

    public void setDown(boolean down) {
        if (!isAvailable()) {
            return;
        }
        State requested = down ? State.DOWN : State.UP;
        if (state == requested) {
            return;
        }
        if (down) {
            leftServo.setPosition(clip(ButterflyConstants.LEFT_DOWN_POSITION));
            rightServo.setPosition(clip(ButterflyConstants.RIGHT_DOWN_POSITION));
        } else {
            leftServo.setPosition(clip(ButterflyConstants.LEFT_UP_POSITION));
            rightServo.setPosition(clip(ButterflyConstants.RIGHT_UP_POSITION));
        }
        state = requested;
    }

    public boolean isDown() {
        return state == State.DOWN;
    }

    @Override
    public void stop() {
        setUp();
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Butterfly", isAvailable() ? state : "unavailable: " + problem);
    }

    private static double clip(double position) {
        return Range.clip(position, 0.0, 1.0);
    }
}
