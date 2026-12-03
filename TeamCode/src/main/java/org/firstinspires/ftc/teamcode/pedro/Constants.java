package org.firstinspires.ftc.teamcode.pedro;

import android.graphics.Point;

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

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl_motor");
        c.frontRightName.set("fr_motor");
        c.backLeftName.set("bl_motor");
        c.backRightName.set("br_motor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.003785200945035);
        c.yPodOffset.set(-2.6033506618710014);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.183556113026675);
            Controller secondaryTranslationalForward = Controller.proportional(0.067819079053685);
            Controller primaryTranslationalLateral = Controller.proportional(0.2967928371745504);
            Controller secondaryTranslationalLateral = Controller.proportional(0.10965702288532986);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.011285461188735647));
            c.brake.set(Controller.proportionalFeedforward(0.0095926420104253));

            c.headingFeedback.set(Controller.proportional(3.1822177540158503));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05436458473962914, 0.005342478308397895));

            c.linearBrakeCoefficients.set(Matrix.diag(0.10121480828918726, 0.07096258605708497));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010063178950741318, 0.0013059788644227007));

            c.maxAchievableForwardVelocity.set(61.52475247294916);
            c.maxAchievableStrafeVelocity.set(56.804931158228634);
            c.naturalForwardDeceleration.set(37.32838212682568);
            c.naturalStrafeDeceleration.set(41.724470187971);
        }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}