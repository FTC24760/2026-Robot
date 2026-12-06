package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.constants.PoseConstants;

public final class FieldPoses {
    private FieldPoses() {}
    // Original poses are red.
    public static Pose forAlliance(Alliance alliance, Pose red) {
        if (alliance != Alliance.BLUE) {
            return red;
        }
        return new Pose(141.5 - red.x(), 141.5 - red.y(), red.heading() + Math.PI);
    }
    public static Pose cell(Alliance alliance, CellSide side) {
        if (side == CellSide.LEFT) return forAlliance(alliance, PoseConstants.LEFT_CELL);
        return forAlliance(alliance, PoseConstants.RIGHT_CELL);
    }
}