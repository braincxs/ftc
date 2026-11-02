package org.firstinspires.ftc.teamcode.decode.pedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(11.5)
            .headingPIDFCoefficients(new PIDFCoefficients(0.6, 0, 0.1, 0.025))
            .forwardZeroPowerAcceleration(-49.69657017470343)
            .lateralZeroPowerAcceleration(-92.1699612856421)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.09, 0, 0.01, 0.040))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.01,0.0,0.0003,0.6,0.01))
            .centripetalScaling(0.001);
//            .predictiveBrakingCoefficients(new PredictiveBrakingCoefficients(kP, kLinear, kQuadratic));


    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pinpointLocalizer(localizerConstants)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .build();
    }
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("frm")
            .rightRearMotorName("brm")
            .leftRearMotorName("blm")
            .leftFrontMotorName("flm")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(71.4786194328248)
            .yVelocity(48.54917078694021);


    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(2.75)
            .strafePodX(0)
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);

}