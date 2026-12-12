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
import org.firstinspires.ftc.teamcode.subsystems.MotorDirections;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftMotor");
        c.frontRightName.set("frontRightMotor");
        c.backLeftName.set("backLeftMotor");
        c.backRightName.set("backRightMotor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });


    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.19415663921926907);
        c.yPodOffset.set(-7.562896848663571);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    /** Team-provided hardware tuning; simulator cycles use their separate SimPedro model. */
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.2795358945049081);
            Controller secondaryTranslationalForward = Controller.proportional(0.10328104368289763);
            Controller primaryTranslationalLateral = Controller.proportional(0.3605235586369851);
            Controller secondaryTranslationalLateral = Controller.proportional(0.13320382154945895);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
            c.coast.set(Controller.proportionalFeedforward(0.01701058647677865));
            c.brake.set(Controller.proportionalFeedforward(0.01445899850526185));
            c.headingFeedback.set(Controller.proportional(4.4994436615929985));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.043235925697541616, 0.004939459903069004));
            c.linearBrakeCoefficients.set(Matrix.diag(0.07594877596139049, 0.045901038157680575));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012450739683930474, 0.0016868437246532948));
            c.maxAchievableForwardVelocity.set(62.95637942396337);
            c.maxAchievableStrafeVelocity.set(53.04377996760094);
            c.naturalForwardDeceleration.set(28.44134393345841);
            c.naturalStrafeDeceleration.set(61.808656886703105);
    });

    /**
     * TeleOp position hold only: multiplies the translational hold correction. 1.0 = the autonomous strength;
     * raise it to resist pushes harder, lower it if the robot shakes while holding. Autonomous never uses this
     * config, so its path endings and holds keep their tuning.
     */
    public static double TELEOP_HOLD_STIFFNESS = 2.5;

    /** TeleOp tuning plus a hold-point stiffness multiplier. */
    public static ForesightConfig holdConfig(double translationalScaling) {
        return new ForesightConfig(c -> {
            applyForesight(c);
            c.holdPointTranslationalScaling.set(translationalScaling);
        });
    }

    /** Follower for the TeleOp position hold: shared hardware and TeleOp-specific tuning. */
    public static Follower createTeleOpHold(HardwareMap h) {
        org.firstinspires.ftc.teamcode.subsystems.BulkReads.enable(h);
        return new Follower(new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrain()), new Foresight(holdConfig(TELEOP_HOLD_STIFFNESS)));
    }

    /** Team-provided tuning for TeleOp position hold. */
    public static void applyForesight(ForesightConfig c) {
        Controller primaryTranslationalForward = Controller.proportional(0.30024079620465516);
        Controller secondaryTranslationalForward = Controller.proportional(0.11093095161579151);
        Controller primaryTranslationalLateral = Controller.proportional(0.4587871728667344);
        Controller secondaryTranslationalLateral = Controller.proportional(0.1695096013552218);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
        c.coast.set(Controller.proportionalFeedforward(0.013344395361087693));
        c.brake.set(Controller.proportionalFeedforward(0.011342736056924539));
        c.headingFeedback.set(Controller.proportional(4.993589337321498));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05153506843112024, 0.0041538205190538215));
        c.linearBrakeCoefficients.set(Matrix.diag(0.08004254048686771, 0.060005110933381595));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014483123800480356, 0.001590024294588757));
        c.maxAchievableForwardVelocity.set(74.57640736619945);
        c.maxAchievableStrafeVelocity.set(60.78246577619209);
        c.naturalForwardDeceleration.set(29.473446284393383);
        c.naturalStrafeDeceleration.set(58.541903035672625);
    }

    /**
     * {@link #drivetrainConfig} with the motor directions from Robot Settings > Motor directions. Use this, not
     * the field, when building a Mecanum.
     */
    public static MecanumConfig drivetrain() {
        drivetrainConfig.frontLeftDirection.set(MotorDirections.frontLeft());
        drivetrainConfig.frontRightDirection.set(MotorDirections.frontRight());
        drivetrainConfig.backLeftDirection.set(MotorDirections.backLeft());
        drivetrainConfig.backRightDirection.set(MotorDirections.backRight());
        return drivetrainConfig;
    }

    public static Follower create(HardwareMap h) {
        org.firstinspires.ftc.teamcode.subsystems.BulkReads.enable(h);
        return new Follower(new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrain()), new Foresight(foresightConfig));
    }
}
