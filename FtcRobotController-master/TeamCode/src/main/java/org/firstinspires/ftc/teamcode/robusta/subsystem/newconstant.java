package org.firstinspires.ftc.teamcode.robusta.subsystem;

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

public class newconstant {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(11)
            // Cleaned up tuning values for readability
            .headingPIDFCoefficients(new PIDFCoefficients(0.87, 0, 0.00011, 0.032))
            .forwardZeroPowerAcceleration(-56.65)
            .lateralZeroPowerAcceleration(-72.92)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.06, 0, 0.001, 0.032))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.011, 0, 0.0001, 0.6, 0.02))
            .centripetalScaling(0.0005);

    // 10/10 Tip: Set tValue to 0.99 so the robot transitions states smoothly
    // without "stuttering" at the very end of a path.
    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }

    public static MecanumConstants driveConstants = new MecanumConstants()
            .yVelocity(60.11)
            .xVelocity(74.88)
            .maxPower(1.0)
            .rightFrontMotorName("rf")
            .rightRearMotorName("rr")
            .leftRearMotorName("lr")
            .leftFrontMotorName("lf")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD);

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(5.9)               // Converted 60mm to Inches
            .strafePodX(-16.95)               // Converted -165.6mm to Inches
            .distanceUnit(DistanceUnit.CM) // MUST BE INCHES FOR PEDRO
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);
}