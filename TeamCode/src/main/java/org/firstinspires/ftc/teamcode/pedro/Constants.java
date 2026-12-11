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
    // global cap on path following speed (fraction of max), applies to every auto path
    public static double autoPathSpeed = 0.6;

    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("fl");
                c.backLeftName.set("bl");
                c.frontRightName.set("fr");
                c.backRightName.set("br");
                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.manualBrakeMode.set(true);
            }
    );
    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint");
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                c.xPodOffset.set(1.9);
                c.yPodOffset.set(-3.5);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            }
    );
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5061104391471792);
                Controller secondaryTranslationalForward = Controller.proportional(0.18699428374488253);
                Controller primaryTranslationalLateral = Controller.proportional(0.7146251236965958);
                Controller secondaryTranslationalLateral = Controller.proportional(0.33792954397248315);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012181531155916414));
                c.brake.set(Controller.proportionalFeedforward(0.010354301482528952));

                c.headingFeedback.set(Controller.proportional(3.81751809950211));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07561034173005027, 0.005720554331448939));

                c.linearBrakeCoefficients.set(Matrix.diag(0.15371502560519593, 0.06578015978649797));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012451685943633986, 0.0018746473291023514));

                c.maxAchievableForwardVelocity.set(79.04200223887526);
                c.maxAchievableStrafeVelocity.set(60.26560382481206);
                c.naturalForwardDeceleration.set(20.327275674149064);
                c.naturalStrafeDeceleration.set(57.704887469585536);

                c.maxPathSpeed.set(autoPathSpeed);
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