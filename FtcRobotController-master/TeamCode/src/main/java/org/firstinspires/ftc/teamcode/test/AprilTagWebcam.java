package org.firstinspires.ftc.teamcode.test;

import android.util.Size;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;



public class AprilTagWebcam {
    DcMotor flm,frm,blm,brm;
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private List<AprilTagDetection> detectedTags = new ArrayList<>();
    private Telemetry telemetry;
    public void init(HardwareMap hwMap, Telemetry telemetry){
        this.telemetry = telemetry;
        flm = hwMap.get(DcMotor.class, "flm");
        frm= hwMap.get(DcMotor.class, "frm");
        blm = hwMap.get(DcMotor.class, "blm");
        brm = hwMap.get(DcMotor.class, "brm");
        frm.setDirection(DcMotor.Direction.REVERSE);
        brm.setDirection(DcMotor.Direction.REVERSE);


        aprilTagProcessor= new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .setLensIntrinsics(953.414,953.414,657.613,381.892)
                .build();
        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hwMap.get(WebcamName.class,"Webcam1"));
        builder.setCameraResolution(new Size(640,480));
        builder.addProcessor(aprilTagProcessor);

        visionPortal = builder.build();

    }
    public void update(){
        detectedTags = aprilTagProcessor.getDetections();
    }

    void drive(double forward, double turn) {
        double left =turn;
        double right =- turn;

        flm.setPower(left);
        blm.setPower(left);
        frm.setPower(right);
        brm.setPower(right);
    }

    public List<AprilTagDetection> getDetectedTags() {
        return detectedTags;
    }
    public void displayDetectionTelemetry(AprilTagDetection detectedId) {
        if (detectedId == null) {return;}
        if (detectedId.metadata != null) {
            telemetry.addLine(String.format("\n==== (ID %d) %s", detectedId.id, detectedId.metadata.name));
            telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", detectedId.ftcPose.x, detectedId.ftcPose.y, detectedId.ftcPose.z));
            telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detectedId.ftcPose.pitch, detectedId.ftcPose.roll, detectedId.ftcPose.yaw));
            telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", detectedId.ftcPose.range, detectedId.ftcPose.bearing, detectedId.ftcPose.elevation));
        } else {
            telemetry.addLine(String.format("\n==== (ID %d) Unknown", detectedId.id));
            telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", detectedId.center.x, detectedId.center.y));
        }
    }
    public AprilTagDetection getTagBySpecificId(int id){
        for(AprilTagDetection detection : detectedTags){
            if (detection.id== id){
                return detection;
            }
        }
        return null;
    }

    public void stop(){
        if (visionPortal != null){
            visionPortal.close();
        }
    }
    double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}