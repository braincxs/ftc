package org.firstinspires.ftc.teamcode.decode;


import android.util.Size;


import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;


import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;


import java.util.ArrayList;
import java.util.List;
import com.arcrobotics.ftclib.controller.PIDFController;

/**
 * CombinedRobotHardware
 * This class combines the motor control logic from 'decodemotor' and
 * the AprilTag vision functionality from 'AprilTagWebcam'.
 */

public class decodemotor {

    // --- Motor Hardware Declarations (from decodemotor) ---
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private DcMotor intake;
    private DcMotorEx shooterT,shooterB;
    private IMU imu;
    private Servo adj, lift1,lift2;




    // --- AprilTag Vision Declarations (from AprilTagWebcam) ---
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private List<AprilTagDetection> detectedTags = new ArrayList<>();
    private Telemetry telemetry; // Telemetry object for reporting data


    // --- Constants for AprilTag Lens Intrinsics ---
    // These values are often specific to the webcam being used.

    public static double P_valueT,P_valueB;
    public static double F_valueT,F_valueB;


    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;


        // --- 1. Motor and Sensor Initialization (from decodemotor) ---
        frontLeftMotor = hwMap.get(DcMotor.class, "flm");
        backLeftMotor = hwMap.get(DcMotor.class, "blm");
        frontRightMotor = hwMap.get(DcMotor.class, "frm");
        backRightMotor = hwMap.get(DcMotor.class, "brm");

        shooterB = hwMap.get(DcMotorEx.class, "shtB");
        shooterT = hwMap.get(DcMotorEx.class, "shtT");
        intake = hwMap.get(DcMotor.class, "int");

        adj = hwMap.get(Servo.class,"adj");
        lift1 = hwMap.get(Servo.class,"lift1");
        lift2 = hwMap.get(Servo.class,"lift2");



        // Set Motor Run Modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);



        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        shooterT.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterB.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        PIDFCoefficients shtt = new PIDFCoefficients(150,0,0,21.2);// // 200 0,0,25
        PIDFCoefficients shtb = new PIDFCoefficients(150,0,0,15.672);
//
//        PIDFCoefficients shtt = new PIDFCoefficients(150,0,0,16.61998);// // 200 0,0,25
//        PIDFCoefficients shtb = new PIDFCoefficients(150,0,0,16.61998);//6.0,   // P0.0,   // I0.5,   // D11.712.0,   // P  ↑ faster acceleration
        //0.0,    // I  OFF
              //  0.8,    // D  stabilizes at speed
              //  11.7

        shooterT.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shtt);
        shooterB.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shtb);



        // Set Motor Directions
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterB.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterT.setDirection(DcMotorSimple.Direction.FORWARD);



        // Initialize IMU
        imu = hwMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT);
        imu.initialize(new IMU.Parameters(orientation));


        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                // Intrinsics for C922 at 640x480 (standard calibration)
                .setLensIntrinsics(953.414, 953.414, 657.613, 381.892)

                // 2. ADUST FOR OFF-CENTER CAMERA HERE
                // Measure from the center of your robot (in CM)
                .setCameraPose(
                        new Position(DistanceUnit.INCH, -2.25, 1.0, 14.0, 0), // Forward 5, Right 10, Up 15
                        new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0)
                )
                .build();
        // 2. Set Decimation (Crucial for 60fps processing)
        aprilTagProcessor.setDecimation(3);

        // 3. Build the Portal
        visionPortal = new VisionPortal.Builder()
                .setCamera(hwMap.get(WebcamName.class, "Webcam1"))
                .setCameraResolution(new Size(1280, 720))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTagProcessor)
                .build();
    }

    /**
     * Resets the IMU's Yaw angle to 0 degrees.
     */
    public void setImu() {
        imu.resetYaw();
    }
    /**
     * Sets the power for the main intake motor.
     * @param power The motor power (-1.0 to 1.0).
     */
    public void setIntake(double power) {
        intake.setPower(power);
    }
    public void setadj(double angle){
        adj.setPosition(angle);
    }
    public void getP1(double p1){lift1.getPosition();}
    public void getP2(double p2){lift2.getPosition();}



    public void setShooterT(double CV) {
        shooterT.setVelocity(CV);
    }
    public void setShooterB(double CV) {
        shooterB.setVelocity(CV);
    }



    /**
     * Mecanum drive method based on robot perspective.
     * @param forward The forward/backward movement power.
     * @param strafe The left/right strafing movement power.
     * @param rotate The turning power.
     */
    public void drive(double forward, double strafe, double rotate) {
        double fl = forward + strafe + rotate;
        double bl = forward - strafe + rotate;
        double fr = forward - strafe - rotate;
        double br = forward + strafe - rotate;


        // Calculate the maximum value for normalization
        double max = Math.max(0.5, Math.abs(fl));
        max = Math.max(max, Math.abs(bl));
        max = Math.max(max, Math.abs(fr));
        max = Math.max(max, Math.abs(br));


        // Apply a 0.5 multiplier to cap the speed at 50%
        final double speedCap = 0.6;


        frontLeftMotor.setPower((fl / max) * speedCap);
        backLeftMotor.setPower((bl / max) * speedCap);
        frontRightMotor.setPower((fr / max) * speedCap);
        backRightMotor.setPower((br / max) * speedCap);
    }
    public void lift1(double L1ang){
        lift1.setPosition(L1ang);
    }
    public void lift2(double L2ang){
        lift2.setPosition(L2ang);
    }
    public void Hdrive(double forward, double strafe, double rotate) {
        double fl = forward + strafe + rotate;
        double bl = forward - strafe + rotate;
        double fr = forward - strafe - rotate;
        double br = forward + strafe - rotate;


        // Calculate the maximum value for normalization
        double max = Math.max(0.5, Math.abs(fl));
        max = Math.max(max, Math.abs(bl));
        max = Math.max(max, Math.abs(fr));
        max = Math.max(max, Math.abs(br));


        // Apply a 0.5 multiplier to cap the speed at 50%
        final double speedCap = 1;


        frontLeftMotor.setPower((fl / max) * speedCap);
        backLeftMotor.setPower((bl / max) * speedCap);
        frontRightMotor.setPower((fr / max) * speedCap);
        backRightMotor.setPower((br / max) * speedCap);
    }


    /**
     * Mecanum drive method based on field perspective, using IMU for rotation.
     * @param forward The field-relative forward/backward power.
     * @param strafe The field-relative left/right strafing power.
     * @param rotate The robot turning power.
     */
    public void driveFieldRelative(double forward, double strafe, double rotate) {
        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);
        // Adjust the angle based on the robot's current yaw
        theta -= imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);


        // Convert field-relative coordinates back to robot-relative
        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);
        drive(newForward, newStrafe, rotate);
    }
    public void HdriveFieldRelative(double forward, double strafe, double rotate) {
        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);
        // Adjust the angle based on the robot's current yaw
        theta -= imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);


        // Convert field-relative coordinates back to robot-relative
        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);
        Hdrive(newForward, newStrafe, rotate);
    }


    //Z
    // =======================================================
    // --- Vision/AprilTag Methods (from AprilTagWebcam) ---
    // =======================================================


    /**
     * Updates the list of detected AprilTags.
     */
    public void updateAprilTagDetections() {
        detectedTags = aprilTagProcessor.getDetections();
    }
    public double vct(){shooterT.getVelocity();
        return shooterT.getVelocity();
    }
    public double vcb(){shooterB.getVelocity();
    return shooterB.getVelocity();}



    /**
     * Gets the current list of all detected AprilTags.
     * @return A List of AprilTagDetection objects.
     */
    public List<AprilTagDetection> getDetectedTags() {
        return detectedTags;
    }



    /**
     * Displays detailed telemetry for a single AprilTag detection.
     * @param detectedId The AprilTagDetection object to display.
     */
    public void displayDetectionTelemetry(AprilTagDetection detectedId) {
        if (detectedId == null) {
            return;
        }
        if (detectedId.metadata != null) {
            telemetry.addLine(String.format("\n==== (ID %d) %s", detectedId.id, detectedId.metadata.name));
            telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (cm)", detectedId.ftcPose.x, detectedId.ftcPose.y, detectedId.ftcPose.z));
            telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detectedId.ftcPose.pitch, detectedId.ftcPose.roll, detectedId.ftcPose.yaw));
            telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (cm, deg, deg)", detectedId.ftcPose.range, detectedId.ftcPose.bearing, detectedId.ftcPose.elevation));
        } else {
            telemetry.addLine(String.format("\n==== (ID %d) Unknown", detectedId.id));
            telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", detectedId.center.x, detectedId.center.y));
        }
    }
    public double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }


    /**
     * Searches the list of detected tags for a tag with a specific ID.
     * @param id The ID of the AprilTag to find.
     * @return The AprilTagDetection object if found, otherwise null.
     */
    public AprilTagDetection getTagBySpecificId(int id) {
        for (AprilTagDetection detection : detectedTags) {
            if (detection.id == id) {
                return detection;
            }
        }
        return null;
    }


    /**
     * Shuts down the Vision Portal when the OpMode is stopped.
     */
    public void stopVision() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
