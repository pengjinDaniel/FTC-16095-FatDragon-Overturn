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
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveConstants;

import java.util.OptionalDouble;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(DriveConstants.leftFrontMotorName);
        c.backLeftName.set(DriveConstants.leftBackMotorName);
        c.frontRightName.set(DriveConstants.rightFrontMotorName);
        c.backRightName.set(DriveConstants.rightBackMotorName);
        c.frontLeftDirection.set(DriveConstants.leftFrontMotorDirection);
        c.backLeftDirection.set(DriveConstants.leftBackMotorDirection);
        c.frontRightDirection.set(DriveConstants.rightFrontMotorDirection);
        c.backRightDirection.set(DriveConstants.rightBackMotorDirection);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(DriveConstants.pinpointName);
        c.xPodOffset.set(DriveConstants.pinpointXOffsetMm);
        c.yPodOffset.set(DriveConstants.pinpointYOffsetMm);
        c.offsetUnits.set(DistanceUnit.MM);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodDirection.set(DriveConstants.pinpointForwardPodDirection);
        c.yPodDirection.set(DriveConstants.pinpointStrafePodDirection);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.33001565429296503);
                Controller secondaryTranslationalForward = Controller.proportional(0.12193196608056112);
                Controller primaryTranslationalLateral = Controller.proportional(0.47778822362436196);
                Controller secondaryTranslationalLateral = Controller.proportional(0.17652998189273816);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011476663756553455));
                c.brake.set(Controller.proportionalFeedforward(0.009755164193070437));

                c.headingFeedback.set(Controller.proportional(4.415461501615791));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04711407571537183, 0.007330023904863682));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11550216612678368, 0.06745445067327303));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001669808938305527, 0.0019589338831066255));

                c.maxAchievableForwardVelocity.set(84.61297190638763);
                c.maxAchievableStrafeVelocity.set(68.39064511244369);
                c.naturalForwardDeceleration.set(31.19956627833314);
                c.naturalStrafeDeceleration.set(67.19960784881616);
            }
    );

    public static Foresight createAlgorithm() {
        if (foresightConfig == null) {
            throw new IllegalStateException(
                    "Run AutoTune > Foresight Tuner, then paste its Java export into pedro/Constants.java");
        }
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap hardwareMap) {
        Foresight algorithm = createAlgorithm();
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                algorithm);
    }
}
