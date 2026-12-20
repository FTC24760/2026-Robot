package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.HoodConstants;
import org.firstinspires.ftc.teamcode.utils.MathUtil;

/**
 * Shooter hood: one servo that sets the launch angle.
 *
 * If the servo is missing from the robot configuration every call does nothing and
 * telemetry says so, so auto-aim still works on a fixed hood.
 */
public class Hood implements Subsystem {
    private final Servo servo;
    private double position = Double.NaN;
    // System.nanoTime() when the commanded position last moved by more than the deadband.
    private long lastMoveNs;

    /** Does not move the servo; it first moves on the first call to setPosition. */
    public Hood(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(Servo.class, HoodConstants.HOOD_SERVO_NAME);
    }

    public void setPosition(double position) {
        double low = Math.min(HoodConstants.HOOD_DOWN_POSITION, HoodConstants.HOOD_UP_POSITION);
        double high = Math.max(HoodConstants.HOOD_DOWN_POSITION, HoodConstants.HOOD_UP_POSITION);
        double clamped = MathUtil.clamp(position, low, high);
        if (Double.isNaN(this.position)
                || Math.abs(clamped - this.position) > HoodConstants.HOOD_SETTLE_DEADBAND) {
            lastMoveNs = System.nanoTime();
            this.position = clamped;
        }

        if (servo != null) {
            // Direction is set every call so a change made live in Panels takes effect.
            servo.setDirection(HoodConstants.HOOD_REVERSED
                    ? Servo.Direction.REVERSE
                    : Servo.Direction.FORWARD);
            servo.setPosition(MathUtil.clamp(this.position + HoodConstants.HOOD_OFFSET, 0, 1));
        }
    }

    public void setDown() {
        setPosition(HoodConstants.HOOD_DOWN_POSITION);
    }

    public boolean isInstalled() {
        return servo != null;
    }

    /** True when the hood is enabled and its servo is in the configuration (v2). */
    public boolean inUse() {
        return HoodConstants.HOOD_ENABLED && servo != null;
    }

    /** True once the commanded position has been steady for HOOD_SETTLE_S. */
    public boolean isSettled(long nowNs) {
        return !Double.isNaN(position)
                && (nowNs - lastMoveNs) * 1e-9 >= HoodConstants.HOOD_SETTLE_S;
    }

    public double getPosition() {
        return position;
    }
    @Override
    public void stop() {
        // The servo holds its last position; nothing to power down.
    }
    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (!HoodConstants.HOOD_ENABLED) {
            return;
        }
        if (servo == null) {
            telemetry.addData("Hood", "NO SERVO \"%s\" in the configuration", HoodConstants.HOOD_SERVO_NAME);
        } else {
            telemetry.addData("Hood position", "%.3f", position);
        }
    }
}
