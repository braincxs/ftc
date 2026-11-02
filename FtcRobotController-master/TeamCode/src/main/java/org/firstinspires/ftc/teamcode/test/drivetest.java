package org.firstinspires.ftc.teamcode.test;

import android.util.Size;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;

/**
 * CombinedRobotHardware
 * This class combines the motor control logic from 'decodemotor' and
 * the AprilTag vision functionality from 'AprilTagWebcam'.
 */
public class drivetest {

    // --- Motor Hardware Declarations (from decodemotor) ---
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private DcMotor shooter, intake, intakeTwo;
    private IMU imu;
    private Servo adj; // Assuming 'adj' is a Servo based on the original structure

    // --- AprilTag Vision Declarations (from AprilTagWebcam) ---
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private List<AprilTagDetection> detectedTags = new ArrayList<>();
    private Telemetry telemetry; // Telemetry object for reporting data

    // --- Constants for AprilTag Lens Intrinsics ---
    // These values are often specific to the webcam being used.
    // They are copied directly from AprilTagWebcam.
    /**
     * Initializes all hardware components, including motors, IMU, and Vision Portal.
     * @param hwMap The FTC HardwareMap object.
     * @param telemetry The FTC Telemetry object.
     */
    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // --- 1. Motor and Sensor Initialization (from decodemotor) ---
        frontLeftMotor = hwMap.get(DcMotor.class, "flm");
        backLeftMotor = hwMap.get(DcMotor.class, "blm");
        frontRightMotor = hwMap.get(DcMotor.class, "frm");
        backRightMotor = hwMap.get(DcMotor.class, "brm");

        shooter = hwMap.get(DcMotor.class, "sht");
        intake = hwMap.get(DcMotor.class, "int");
        intakeTwo = hwMap.get(DcMotor.class, "int2");

        // Set Motor Run Modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeTwo.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Set Motor Directions
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeTwo.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        // Note: The original AprilTagWebcam had REVERSE on frm and brm,
        // but decodemotor did not. Using decodemotor's setup for the full drive system.

        // Initialize IMU
        imu = hwMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD);
        imu.initialize(new IMU.Parameters(orientation));

        // --- 2. Vision Initialization (from AprilTagWebcam) ---
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .setLensIntrinsics(953.414,953.414,657.613,381.892)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hwMap.get(WebcamName.class, "Webcam1"));
        builder.setCameraResolution(new Size(640, 480));
        builder.addProcessor(aprilTagProcessor);

        visionPortal = builder.build();
    }

    // =======================================================
    // --- Motor Control Methods (from decodemotor) ---
    // =======================================================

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

    /**
     * Sets the power for the second intake motor.
     * @param power The motor power (-1.0 to 1.0).
     */
    public void setIntakeTwo(double power) {
        intakeTwo.setPower(power);
    }

    /**
     * Sets the power for the shooter motor.
     * @param power The motor power (-1.0 to 1.0).
     */
    public void setShooter(double power) {
        shooter.setPower(power);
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
        final double speedCap = 0.5;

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
    double clamp(double v, double min, double max) {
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