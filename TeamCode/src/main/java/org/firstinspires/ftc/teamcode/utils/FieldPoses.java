package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.constants.AutoConstants;

/**
 * Field positions shared by TeleOp and Auto. Every position is written for red (inches,
 * degrees; axes described in AutoConstants). Blue's side is red's turned half a circle
 * about the field centre (Figure 10-2), so "our left" and "our right" stay the same for
 * both alliances.
 */
public final class FieldPoses {
    private FieldPoses() {
    }

    /** A pose written for red, converted to this alliance. */
    public static Pose forAlliance(Alliance alliance, double x, double y, double headingDeg) {
        return forAlliance(alliance, new Pose(x, y, Math.toRadians(headingDeg)));
    }

    /** A red pose (heading in radians), converted to this alliance. */
    public static Pose forAlliance(Alliance alliance, Pose red) {
        if (alliance != Alliance.BLUE) {
            return red;
        }
        double size = AutoConstants.FIELD_SIZE_IN;
        return new Pose(size - red.x(), size - red.y(), red.heading() + Math.PI);
    }

    /** The aim point (middle) of our CELL on this side, for this alliance; heading unused. */
    public static Pose cell(Alliance alliance, CellSide side) {
        return side == CellSide.LEFT
                ? forAlliance(alliance, AutoConstants.LEFT_CELL_X, AutoConstants.LEFT_CELL_Y, 0)
                : forAlliance(alliance, AutoConstants.RIGHT_CELL_X, AutoConstants.RIGHT_CELL_Y, 0);
    }
}
