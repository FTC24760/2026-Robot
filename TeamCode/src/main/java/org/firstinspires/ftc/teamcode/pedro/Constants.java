package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lb");
        c.backRightName.set("rb");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-6.848137923113005);
        c.yPodOffset.set(-0.2972928745540108);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.1557012497611887);
                Controller secondaryTranslationalForward = Controller.proportional(0.05752745137274218);
                Controller primaryTranslationalLateral = Controller.proportional(0.20566004994730316);
                Controller secondaryTranslationalLateral = Controller.proportional(0.07598589311778484);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010202670210823361));
                c.brake.set(Controller.proportionalFeedforward(0.008672269679199856));

                c.headingFeedback.set(Controller.proportional(2.2862998252104343));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04937833572813058, 0.004655243029153229));

                c.linearBrakeCoefficients.set(Matrix.diag(0.34728489606179996, 0.03110562747185684));
                c.quadraticBrakeCoefficients.set(Matrix.diag(-0.002876987482766406, 0.0021836156262616405));

                c.maxAchievableForwardVelocity.set(97.52595594394934);
                c.maxAchievableStrafeVelocity.set(82.38465643850478);
                c.naturalForwardDeceleration.set(28.45539601663808);
                c.naturalStrafeDeceleration.set(342.01650632294064);
            }
    );
/*
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-1.2250817666842242);
        c.yPodOffset.set(0.3147509342103492);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.25462657311070164);
                Controller secondaryTranslationalForward = Controller.proportional(0.09407771501706436);
                Controller primaryTranslationalLateral = Controller.proportional(0.30280215188061377);
                Controller secondaryTranslationalLateral = Controller.proportional(0.11187730409737405);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013546872456000832));
                c.brake.set(Controller.proportionalFeedforward(0.011514841587600707));

                c.headingFeedback.set(Controller.proportional(3.188944164178273));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05778702087367934, 0.002601829548054988));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09991670716477709, 0.08877315130946971));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010771959293550575, 0.0010540152075967082));

                c.maxAchievableForwardVelocity.set(77.79012905075938);
                c.maxAchievableStrafeVelocity.set(63.295409733143245);
                c.naturalForwardDeceleration.set(50.14281829952508);
                c.naturalStrafeDeceleration.set(73.91924142881953);
            }
    );*/
}