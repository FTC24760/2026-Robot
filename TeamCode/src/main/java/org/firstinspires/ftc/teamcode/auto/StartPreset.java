package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.FieldPoses;

/**
 * Where the robot is placed before the match, picked during init. The poses are in
 * AutoConstants, written for red; ctx.pose() turns them half a circle for blue, so A and B
 * mean the same place relative to our drivers on either alliance. TeleOp also starts from
 * the last-picked preset when AUTO did not run before it.
 */
public enum StartPreset {
    // Labels are as the drivers see it: the same for both alliances (for red, A is the
    // audience wall; for blue, the far wall).
    A("our right wall"),
    B("our left wall");

    /** Shown on telemetry so the drive team knows where to put the robot. */
    public final String where;

    StartPreset(String where) {
        this.where = where;
    }

    /** This preset's robot pose for our alliance. */
    public Pose pose(AutoContext ctx) {
        return this == A
                ? ctx.pose(AutoConstants.START_A_X, AutoConstants.START_A_Y, AutoConstants.START_A_H)
                : ctx.pose(AutoConstants.START_B_X, AutoConstants.START_B_Y, AutoConstants.START_B_H);
    }

    /** This preset's robot pose for an alliance, outside an auto (TeleOp). */
    public Pose pose(Alliance alliance) {
        return this == A
                ? FieldPoses.forAlliance(alliance, AutoConstants.START_A_X, AutoConstants.START_A_Y, AutoConstants.START_A_H)
                : FieldPoses.forAlliance(alliance, AutoConstants.START_B_X, AutoConstants.START_B_Y, AutoConstants.START_B_H);
    }

    public StartPreset next() {
        StartPreset[] all = values();
        return all[(ordinal() + 1) % all.length];
    }

    public StartPreset previous() {
        StartPreset[] all = values();
        return all[(ordinal() + all.length - 1) % all.length];
    }
}
