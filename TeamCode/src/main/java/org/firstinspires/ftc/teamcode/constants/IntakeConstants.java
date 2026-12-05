package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/** Intake roller, transfer, and the blocker servo that gates the shooter. */
@Configurable
public class IntakeConstants {
    public static double TRANSFER_REVERSE_POWER = -1;
    public static double INTAKE_REVERSE_POWER = -1;
    public static double INTAKE_SHOOT_POWER = 1;
    public static double TRANSFER_SHOOT_POWER = 1;
    public static double TRANSFER_INTAKE_POWER = 0.6;
    public static double INTAKE_INTAKE_POWER = 1;
    // Intake.State.INTAKE_ONLY: roller at this power, transfer stopped.
    public static double INTAKE_ONLY_POWER = 0.5;

    public static String INTAKE_MOTOR_NAME = "intake";
    public static String TRANSFER_MOTOR_NAME = "transfer";
    public static String BLOCKER_SERVO_NAME = "blocker";

    public static final DcMotorSimple.Direction TRANSFER_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.FORWARD;
    // Scale transfer power by battery voltage so balls reach the shooter at the same
    // speed on a fresh battery as on a tired one.

    public static double BLOCKER_OPEN_POSITION = 0.032;
    public static double BLOCKER_CLOSED_POSITION = 0.0;
    // How long the blocker is open before the transfer starts feeding, so it is fully
    // out of the way first.
    public static double BLOCKER_OPEN_TIME_MS = 200;

    // Flower arm: a servo that lowers for collecting from a FLOWER. Y toggles it in
    // TeleOp. Positions taken from main (Configurables).
    public static String FLOWER_SERVO_NAME = "flower";
    public static double FLOWER_UP_POSITION = 0.7234;
    public static double FLOWER_DOWN_POSITION = 0.5802;

    // Getting POLLEN out of a FLOWER: with the arm down, the robot strafes side to side
    // under motor power to work the POLLEN out of the Retrieval Opening at the bottom.
    // Total sideways travel (one side to the other), in inches.
    public static double FLOWER_SHIFT_IN = 3.0;
    // Strafe power while shifting. Raise it if the shake is too gentle.
    public static double FLOWER_SHIFT_POWER = 0.6;
    // Longest time on one side before switching, in case it cannot reach (e.g. pressed
    // against the FLOWER).
    public static double FLOWER_SHIFT_PERIOD_S = 0.25;
    // TeleOp: shift automatically while the arm is down and the drive sticks are still.
    // Touching a stick stops it at once.
    public static boolean FLOWER_SHIFT_IN_TELEOP = true;
}
