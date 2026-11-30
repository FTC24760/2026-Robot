package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

// Heading comes from the goBILDA Pinpoint (pedro/Constants: PinpointLocalizer), not the
// Control Hub IMU: every heading read (field-centric drive, face-the-stick, auto paths,
// aiming) goes through follower.pose().
@Configurable
public class DriveConstants {
    public static String FRONT_LEFT_NAME = "lf";
    public static String FRONT_RIGHT_NAME = "rf";
    public static String BACK_LEFT_NAME = "lb";
    public static String BACK_RIGHT_NAME = "rb";

    public static final DcMotorSimple.Direction LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ---- Face-the-stick drive (TeleOp: driver's right stick y pushed past
    // ControlsConstants.BUTTERFLY_THRESHOLD; see Drivetrain.driveFacingStick). ----
    // Turn power per radian of heading error. CALIBRATE: raise until the turn is quick,
    // lower if the robot overshoots and wobbles.
    public static double FACE_STICK_KP = 1.0;
    // Most turn power the heading correction may use (0 to 1).
    public static double FACE_STICK_MAX_TURN = 0.8;
    // Below this left-stick deflection (0 to 1) the stick has no direction: the robot
    // keeps its heading instead of chasing stick noise.
    public static double FACE_STICK_DEADBAND = 0.2;
}
