package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.arcrobotics.ftclib.controller.PIDController;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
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

/**
 * CombinedRobotHardware
 * This class combines the motor control logic from 'decodemotor' and
 * the AprilTag vision functionality from 'AprilTagWebcam'.
 */
public class jplibV3 {
    // --- Motor Hardware Declarations ---
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private DcMotor intake;
    private DcMotorEx shooterT, shooterB;
    public IMU imu;
    private PIDController headingPID;
    public static double p, d, i;
    Servo gate, up, kick;
    private Servo angle;

    // --- AprilTag Vision Declarations ---
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private List<AprilTagDetection> detectedTags = new ArrayList<>();
    private Telemetry telemetry;


    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // --- 1. Motor and Sensor Initialization ---
        frontLeftMotor = hwMap.get(DcMotor.class, "flm");
        backLeftMotor = hwMap.get(DcMotor.class, "blm");
        frontRightMotor = hwMap.get(DcMotor.class, "frm");
        backRightMotor = hwMap.get(DcMotor.class, "brm");
        shooterB = hwMap.get(DcMotorEx.class, "shtB");
        shooterT = hwMap.get(DcMotorEx.class, "shtT");
        intake = hwMap.get(DcMotor.class, "int");
        gate = hwMap.get(Servo.class, "gate");
        up = hwMap.get(Servo.class, "hood");
        kick = hwMap.get(Servo.class, "kick");

        // Set Motor Run Modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterT.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterB.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Set Motor Directions
        frontLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        shooterB.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterT.setDirection(DcMotorSimple.Direction.FORWARD);

        // Initialize IMU
        imu = hwMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP);
        imu.initialize(new IMU.Parameters(orientation));

        // --- 2. Vision Initialization ---
        initAprilTag(hwMap);

        headingPID = new PIDController(p, i, d);
    }

    private void initAprilTag(HardwareMap hwMap) {
        // Create the AprilTag processor
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(false)
                .setDrawTagOutline(false)
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                // Intrinsics for C922 at 640x480 (standard calibration)
                .setLensIntrinsics(953.414, 953.414, 657.613, 381.892)
                .setCameraPose(
                        new Position(DistanceUnit.INCH, -2.25, 1.0, 14.0, 0),
                        new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0)
                )
                .build();

        // Set Decimation (Crucial for 60fps processing)
        aprilTagProcessor.setDecimation(3);

        // Create the vision portal
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Use a webcam if available, otherwise use the back camera
        List<WebcamName> webcams = hwMap.getAll(WebcamName.class);
        if (!webcams.isEmpty()) {
            builder.setCamera(webcams.get(0));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }

        builder.setCameraResolution(new Size(1280, 720));
        builder.setStreamFormat(VisionPortal.StreamFormat.MJPEG);
        builder.addProcessor(aprilTagProcessor);
        visionPortal = builder.build();
    }

    public void setImu() {
        imu.resetYaw();
    }

    public void setIntake(double power) {
        intake.setPower(power);
    }

    public void gate(double angle){
        gate.setPosition(angle);
    }

    public void up(double angle1){
        up.setPosition(angle1);
    }

    public void kick(double upPos){
        kick.setPosition(upPos);
    }

    public void setShooterT(double CV) {
        shooterT.setVelocity(CV);
        shooterB.setVelocity(CV);
    }

    public void drive(double forward, double strafe, double rotate) {
        double fl = forward + strafe + rotate;
        double bl = forward - strafe + rotate;
        double fr = forward - strafe - rotate;
        double br = forward + strafe - rotate;

        double max = Math.max(0.5, Math.abs(fl));
        max = Math.max(max, Math.abs(bl));
        max = Math.max(max, Math.abs(fr));
        max = Math.max(max, Math.abs(br));

        final double speedCap = 1;
        frontLeftMotor.setPower((fl / max) * speedCap);
        backLeftMotor.setPower((bl / max) * speedCap);
        frontRightMotor.setPower((fr / max) * speedCap);
        backRightMotor.setPower((br / max) * speedCap);
    }

    public void driveFieldRelative(double forward, double strafe, double rotate) {
        // Get current robot heading from IMU in radians
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // Rotate field coordinates (forward, strafe) into robot-relative coordinates.
        // This applies R(-botHeading) to the field-frame stick vector so that
        // "forward" on the stick always maps to "downfield" regardless of the
        // robot's current heading.
        double newForward =  forward * Math.cos(botHeading) + strafe * Math.sin(botHeading);
        double newStrafe  = -forward * Math.sin(botHeading) + strafe * Math.cos(botHeading);

        // Pass transformed inputs to the standard drive method
        drive(newForward, newStrafe, rotate);
    }

    public AprilTagProcessor getAprilTagProcessor() {
        return aprilTagProcessor;
    }

    public VisionPortal getVisionPortal() {
        return visionPortal;
    }

    public AprilTagDetection getTagBySpecificId(int id) {
        for (AprilTagDetection detection : detectedTags) {
            if (detection.id == id) {
                return detection;
            }
        }
        return null;
    }

    public List<AprilTagDetection> getDetectedTags() {
        return detectedTags;
    }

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
    public double getHeadingDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
    double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }

    public void stopVision() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}