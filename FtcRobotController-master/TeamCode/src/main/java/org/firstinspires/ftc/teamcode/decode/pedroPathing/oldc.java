package org.firstinspires.ftc.teamcode.decode.pedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.Encoder;

import com.pedropathing.ftc.localization.constants.TwoWheelConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class oldc {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(10) // MUST IN KILOGRAMS
            .translationalPIDFCoefficients(new PIDFCoefficients(0.2,0,0.05,0.04))
            .forwardZeroPowerAcceleration(-57.2048193821971)//-54.1529916242699 -61.262608721618776
            .lateralZeroPowerAcceleration(-77.61423689161137)// -65.25169126178625 -79.77194854152053
            .headingPIDFCoefficients(new PIDFCoefficients(0.7, 0, 0.05,0.057 ))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.6, 0, 0.0008,0.6, 0.02))
            .centripetalScaling(0.0001)
            ;

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 0.6, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .twoWheelLocalizer(localizerConstants)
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

            .xVelocity(68.71920726963995)//70.35515526585655 68.71920726963995//64.33568746314906 //61.66057599956353
            .yVelocity( 44.25015362074542)// 46.33770267917737 41.18068501609665
            ;


    public static TwoWheelConstants localizerConstants = new TwoWheelConstants()
            .forwardPodY(-4)
            .strafePodX(0)
            .forwardEncoderDirection(Encoder.FORWARD)
            .strafeEncoderDirection(Encoder.REVERSE)
            .forwardTicksToInches(0.001950415294854615)//0.045973267924548894//0.012797973598281278//0.26325147888942774// 0.0019600782381978656 1.0215072332541350.001874733352385683
            .strafeTicksToInches(0.0019467161880436517)//0.001957994050495847  0.001959807360781319 0.0019707008338427793

            .forwardEncoder_HardwareMapName("int2")
            .strafeEncoder_HardwareMapName("int")
            .IMU_HardwareMapName("imu")
            .IMU_Orientation(
                    new RevHubOrientationOnRobot(
                            RevHubOrientationOnRobot.LogoFacingDirection.UP,
                            RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
                    )
            )


            ;


}