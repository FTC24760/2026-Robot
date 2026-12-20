package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ButterflyConstants;

/**
 * Butterfly pods (v2): two servos that lower the drive pods for tank drive. Does nothing
 * unless ButterflyConstants.ENABLED is on and both servos are in the configuration. Raised
 * when built and on stop, so AUTO starts with them up.
 */
public class Butterfly implements Subsystem {
    private final Servo left;
    private final Servo right;
    private Boolean down;

    public Butterfly(HardwareMap hardwareMap) {
        left = hardwareMap.tryGet(Servo.class, ButterflyConstants.LEFT_SERVO_NAME);
        right = hardwareMap.tryGet(Servo.class, ButterflyConstants.RIGHT_SERVO_NAME);
        setDown(false);
    }

    /** True when the pods are enabled and both servos are configured (v2). */
    public boolean inUse() {
        return ButterflyConstants.ENABLED && left != null && right != null;
    }

    public boolean isDown() {
        return Boolean.TRUE.equals(down);
    }

    public void setDown(boolean wantDown) {
        if (!inUse() || (down != null && down == wantDown)) {
            return;
        }
        left.setPosition(Range.clip(wantDown ? ButterflyConstants.LEFT_DOWN_POSITION
                : ButterflyConstants.LEFT_UP_POSITION, 0, 1));
        right.setPosition(Range.clip(wantDown ? ButterflyConstants.RIGHT_DOWN_POSITION
                : ButterflyConstants.RIGHT_UP_POSITION, 0, 1));
        down = wantDown;
    }

    @Override
    public void stop() {
        setDown(false);
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (ButterflyConstants.ENABLED) {
            telemetry.addData("Butterfly", inUse() ? (isDown() ? "DOWN (tank)" : "up")
                    : "servos not in the configuration");
        }
    }
}
