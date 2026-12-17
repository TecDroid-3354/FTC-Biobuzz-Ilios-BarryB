package org.firstinspires.ftc.teamcode.autonomous.pedroPathing;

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
import org.firstinspires.ftc.teamcode.subsystems.mecanum.MecanumConstants;
import org.firstinspires.ftc.teamcode.autonomous.pedroPathing.tuning.Tuning;
import org.firstinspires.ftc.teamcode.utils.autonomous.PedroPathing;
import org.firstinspires.ftc.teamcode.utils.units.Distance;
import org.firstinspires.ftc.teamcode.utils.units.LinearVelocity;

import java.util.Optional;

/**
 * Pedro Pathing 3.0 constants. The values below are placeholders: run the AutoTune procedures in
 * {@link Tuning} (see https://pedropathing.com/docs/pathing/tuning) and paste the generated configs here.
 * If you use a different drivetrain or localizer, swap the config classes and {@link #createFollower} to match.
 */
public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName       .set(MecanumConstants.Identification.FRONT_LEFT_MOTOR_NAME);
                c.backLeftName        .set(MecanumConstants.Identification.BACK_LEFT_MOTOR_NAME);
                c.frontRightName      .set(MecanumConstants.Identification.FRONT_RIGHT_MOTOR_NAME);
                c.backRightName       .set(MecanumConstants.Identification.BACK_RIGHT_MOTOR_NAME);

                c.frontLeftDirection  .set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection   .set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection .set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection  .set(DcMotorSimple.Direction.REVERSE);

                c.manualBrakeMode.set(MecanumConstants.Control.IS_BRAKE_MODE);

                c.powerThreshold.set(0.01);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set(MecanumConstants.Identification.PINPOINT_NAME);
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
                c.xPodOffset.set(7.095777256282296);
                c.yPodOffset.set(-0.9259914788674183);
            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.33275359262081344);
                Controller secondaryTranslationalForward = Controller.proportional(0.12294356113364158);
                Controller primaryTranslationalLateral = Controller.proportional(1.1030474512437447);
                Controller secondaryTranslationalLateral = Controller.proportional(0.40754655926383654);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01680604184983132));
                c.brake.set(Controller.proportionalFeedforward(0.014285135572356621));

                c.headingFeedback.set(Controller.proportional(6.965430836201905));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05454450607408763, 0.008230440165558498));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0849219900361919, 0.03309249752645619));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001950887222206796, 0.002387070752296738));

                c.maxAchievableForwardVelocity.set(62.60724832870443);
                c.maxAchievableStrafeVelocity.set(43.98435441220354);
                c.naturalForwardDeceleration.set(34.11441584875012);
                c.naturalStrafeDeceleration.set(94.25093018750059);
            }
    );

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
