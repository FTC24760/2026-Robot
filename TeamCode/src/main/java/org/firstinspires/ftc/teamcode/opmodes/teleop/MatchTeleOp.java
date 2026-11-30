package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.PoseHandoff;

/**
 * The competition TeleOp. TeleOp Red and TeleOp Blue differ only in the alliance they
 * give the Robot, which picks the HIVE to aim at. Button bindings are listed in Controls.
 *
 * If AUTO for the same alliance ran just before, odometry carries on from the pose AUTO
 * ended at (PoseHandoff), so field-centric drive keeps AUTO's field frame. Otherwise the
 * robot's pose at INIT is the origin, as before.
 */
public abstract class MatchTeleOp extends RobotTeleOp {
    private final Alliance alliance;

    protected MatchTeleOp(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    protected Robot createRobot() {
        Robot robot = new Robot(this);
        robot.alliance = this.alliance;
        Pose fromAuto = PoseHandoff.take(alliance);
        if (fromAuto != null) {
            robot.drivetrain.setPose(fromAuto);
        }
        telemetry.addData("Start pose from", fromAuto != null ? "end of AUTO" : "INIT (origin)");
        return robot;
    }
}