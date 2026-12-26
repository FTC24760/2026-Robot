package org.firstinspires.ftc.teamcode.utils;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

@Configurable
public class FieldPoses {
    public static Pose RIGHT_CELL = new Pose(58, 86.5);
    public static Pose LEFT_CELL = new Pose(58, 55);
    private FieldPoses() {}
    // Original poses are red.
    public static Pose forAlliance(Alliance alliance, Pose red) {
        if (alliance != Alliance.BLUE) {
            return red;
        }
        return new Pose(141.5 - red.x(), 141.5 - red.y(), red.heading() + Math.PI);
    }
    public static Pose cell(Alliance alliance, CellSide side) {
        if (side == CellSide.LEFT) return forAlliance(alliance, LEFT_CELL);
        return forAlliance(alliance, RIGHT_CELL);
    }
}