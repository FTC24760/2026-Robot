package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoSelection;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.PoseHandoff;

/**
 * The competition TeleOp. TeleOp Red and TeleOp Blue differ only in the alliance they
 * give the Robot, which picks the HIVE to aim at. Button bindings are listed in Controls.
 *
 * Aiming is from odometry, so the pose must be in the field frame from the start:
 *   - AUTO for the same alliance ran just before: carry on from the pose AUTO ended at
 *     (PoseHandoff).
 *   - Otherwise: the robot is assumed to be at the start preset last picked on the AUTO
 *     init menu (A, on the drivers' right, unless changed), placed as for AUTO.
 * D-pad right / left on either gamepad resets the pose to the reset spot on the drivers'
 * right / left (ControlsConstants.RESET_*). While the Limelight sees our up CELL, the pose
 * is also corrected from it (Robot.enableVisionFusion). The turret aims at
 * the CELL on the robot's side of the HIVE (ShotSolver).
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
        robot.enableVisionFusion();
        Pose fromAuto = PoseHandoff.take(alliance);
        if (fromAuto != null) {
            robot.drivetrain.setPose(fromAuto);
            telemetry.addData("Start pose from", "end of AUTO");
        } else {
            robot.drivetrain.setPose(AutoSelection.preset.pose(alliance));
            telemetry.addData("Start pose from", "start preset %s (%s): place the robot there",
                    AutoSelection.preset, AutoSelection.preset.where);
        }
        return robot;
    }
}
