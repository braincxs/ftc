package org.firstinspires.ftc.teamcode.decode;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp
public class decodeOpmodeBlue extends OpMode {

    private decodemotor robot = new decodemotor();

    // Tag follow toggle
    boolean tagFollowMode = false;

    double vct,vcb;




    // AprilTag settings
    final int followID = 20;
    double TARGET_DISTANCE_CM = 480; // Desired distance CAMERA → TAG
    final double DISTANCE_DEADBAND_CM = 5.0;

    // Rotation proportional gain (NO PIDF)
    final double ROTATE_P = 0.001;
    private ElapsedTime timer = new ElapsedTime();

    // Intake / Shooter
    double shooterVelocityT = 0;
    double shooterVelocityB = 0;
    double intakePower = 0;
    double targetT = 0;
    double targetB = 0;

    double angle;


    // Drive commands
    double forwardCmd = 0;
    double strafeCmd = 0;
    double rotateCmd = 0;
    double powerT = 1000;
    double powerB=1000;
//     -------- ROTATE PIDF (NO TIMER) --------
    double rotP = 0.005;
    double rotI =0;
    double rotD = 0.005;
    double rotF = 0.00005;   // feedforward bias
    double rotIntegral = 0;
    double lastRotError = 0;
    double currentState;
    double aangle;
    double camAngle=640;
    double p1;
    double p2;


    private VisionPortal visionPortal;
    private ExposureControl exposureControl;


    @Override
    public void init() {
        robot.init(hardwareMap, telemetry);
        telemetry.addLine("Ready");
        telemetry.update();
    }


    @Override
    public void loop() {

        // ----------------------------
        // TAG FOLLOW TOGGLE
        // ----------------------------
//        if (gamepad1.aWasPressed()) tagFollowMode = true;
//        if (gamepad1.bWasPressed()) tagFollowMode = false;



        tagFollowMode = false;
        if (gamepad1.a || gamepad2.a) {
            tagFollowMode = true;
        }

        vct = robot.vct();
        vcb = robot.vcb();

//        if (visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {
//            exposureControl = visionPortal.getCameraControl(ExposureControl.class);
//
//            if (exposureControl != null) {
//                // Try-catch block can help if the driver isn't behaving
//                try {
//                    exposureControl.setAePriority(false);
//                } catch (Exception e) {
//                    telemetry.addData("Camera Error", "Could not set AE Priority");
//                }
//            }
//        }



        // ----------------------------
        // APRILTAG FOLLOW MODE
        // ----------------------------
//        if (tagFollowMode) {
//            robot.updateAprilTagDetections();
//            AprilTagDetection tag = robot.getTagBySpecificId(followID);
//
//            forwardCmd = -gamepad2.left_stick_y;
//            strafeCmd  =  gamepad2.left_stick_x;
//            rotateCmd  =  gamepad2.right_stick_x;
//
//            if (tag != null) {
//                robot.displayDetectionTelemetry(tag);
//
//                // ---------- ROTATION (NO PIDF) ----------
//                double xError = tag.center.x - 370;
//                rotateCmd = xError * ROTATE_P;
//                rotateCmd = robot.clamp(rotateCmd, -0.5, 0.5);
//
//
//                // ---------- FORWARD DISTANCE HOLD ----------
//                // Correct measured distance by adding offset if needed
//                double measuredDistance = tag.ftcPose.range; // camera → tag distance
//                double distanceError = measuredDistance - TARGET_DISTANCE_CM;
//                telemetry.addData("distance",measuredDistance);
//
//                if (Math.abs(distanceError) > DISTANCE_DEADBAND_CM) {
//                    forwardCmd = -distanceError * 0.015; // drive forward/back to correct
//                    forwardCmd = gamepad2.left_stick_y;//robot.clamp(forwardCmd, -0.55, 0.55);
//                } else {
//                    forwardCmd =  gamepad2.left_stick_y;
//                }
//            }
//
//            robot.drive(-gamepad2.left_stick_y, gamepad2.left_stick_x, rotateCmd);
//
//        } else {
//            // ----------------------------
//            // MANUAL FIELD-CENTRIC MODE
//            // ----------------------------
//            forwardCmd = -gamepad2.left_stick_y;
//            strafeCmd  =  gamepad2.left_stick_x;
//            rotateCmd  =  gamepad2.right_stick_x;
//
//            robot.driveFieldRelative(forwardCmd, strafeCmd, rotateCmd);
//        }
//        if (tagFollowMode) {
//            robot.updateAprilTagDetections();
//            AprilTagDetection tag = robot.getTagBySpecificId(followID);
//
//            forwardCmd = gamepad2.left_stick_y;
//            strafeCmd  = -gamepad2.left_stick_x;
//            rotateCmd  = -gamepad2.right_stick_x;
//
//            if (tag != null) {
//                robot.displayDetectionTelemetry(tag);
//
//                // ---------- ROTATION (NO PIDF) ----------
//                double xError = tag.center.x - 320;
//
//                double ROTATE_GAIN = 0.004;   // controls speed
//                double ROTATE_DEADBAND = 4;   // pixels
//
//                if (Math.abs(xError) > ROTATE_DEADBAND) {
//                    rotateCmd = xError * ROTATE_GAIN;
//                } else {
//                    rotateCmd = 0;
//                }
//
//                rotateCmd = robot.clamp(rotateCmd, -0.15, 0.15);
//
//                // ---------- FORWARD DISTANCE HOLD (UNCHANGED) ----------
//                double measuredDistance = tag.ftcPose.range;
//                double distanceError = measuredDistance - TARGET_DISTANCE_CM;
//                telemetry.addData("distance", measuredDistance);
//
//                if (Math.abs(distanceError) > DISTANCE_DEADBAND_CM) {
//                    forwardCmd = -distanceError * 0.015;
//                    forwardCmd = gamepad2.left_stick_y;
//                } else {
//                    forwardCmd = gamepad2.left_stick_y;
//                }
//
//            }
//
//            robot.drive(forwardCmd, strafeCmd, -rotateCmd);
//
//        } else {
//            forwardCmd = gamepad2.left_stick_y;
//            strafeCmd  = -gamepad2.left_stick_x;
//            rotateCmd  = -gamepad2.right_stick_x;
//
//            robot.driveFieldRelative(forwardCmd, strafeCmd, rotateCmd);
//        }
        if (tagFollowMode) {
            robot.updateAprilTagDetections();
            AprilTagDetection tag = robot.getTagBySpecificId(followID);

            forwardCmd = -gamepad2.left_stick_y;
            strafeCmd  = gamepad2.left_stick_x;
            rotateCmd  = gamepad2.right_stick_x;

            if (tag != null) {
                robot.displayDetectionTelemetry(tag);

                // ---------- ROTATION PIDF ----------
                double xError = tag.center.x - camAngle;//320def -= right +=left
                rotIntegral += xError;
                double derivative = xError - lastRotError;
                lastRotError = xError;

                rotateCmd =
                        (xError * rotP) +
                                (rotIntegral * rotI) +
                                (derivative * rotD) +
                                (Math.signum(xError) * rotF);

                rotateCmd = robot.clamp(rotateCmd, -0.075, 0.075);

                // ---------- FORWARD DISTANCE HOLD (UNCHANGED) ----------
                double measuredDistance = tag.ftcPose.range;
                double distanceError = measuredDistance - TARGET_DISTANCE_CM;
                telemetry.addData("distance", measuredDistance);

                if (Math.abs(distanceError) > DISTANCE_DEADBAND_CM) {
                    forwardCmd = distanceError * 0.01;

                } else {
                    forwardCmd = gamepad2.left_stick_y;
                }

            } else {
                // Reset PIDF when tag lost
                rotIntegral = 0;
                lastRotError = 0;
            }

            robot.drive(forwardCmd, strafeCmd, rotateCmd);

        } else {
            forwardCmd = -gamepad2.left_stick_y;
            strafeCmd  = gamepad2.left_stick_x;
            rotateCmd  = gamepad2.right_stick_x;

            robot.driveFieldRelative(forwardCmd, strafeCmd, rotateCmd);
        }
        // ----------------------------
        // INTAKE / SHOOTER
        // ----------------------------
        intakePower = 0;


        if (gamepad2.left_bumper) {
            robot.HdriveFieldRelative(forwardCmd, strafeCmd, rotateCmd); // Toggle the state
        }



        if (gamepad1.right_trigger > 0.5) {
            // While the button is held:
            angle = 1.0;

            // Check if it has been held for 1 second to start intake
            if (timer.milliseconds() < 750) {
                intakePower = 0;   // Still moving the arm
            } else {
                intakePower = 0.6; // Arm is likely down, start spinning
            }
        } else {
            // As soon as the button is released:
            angle = 0.32

            ;        // Reset to default angle
            intakePower = 0;     // Stop the motor
            timer.reset();       // Keep the timer at 0 so it's ready for the next press
        }

        ;
        if (gamepad1.right_bumper){
            intakePower=0.6;
        }
        // Define shooter logic in one clear block
        String shooterState = "OFF";

        if (gamepad1.left_bumper) {
            shooterState = "MANUAL";
            shooterVelocityT = powerT;
            shooterVelocityB = powerB;
        } else if (gamepad1.left_trigger > 0.5) {
            shooterState = "ACTIVE";

            // Top Motor Logic: Boost if too slow, Cap if too fast
            if ((gamepad1.right_trigger > 0.5||gamepad1.left_trigger>0.5) && vct < targetT - 100) {
                shooterVelocityT = targetT + 800;
                shooterState = "BOOSTING_T";
            } else if (vct > targetT + 500) {
                shooterVelocityT = targetT; // Stop adding velocity (return to target)
            } else {
                shooterVelocityT = targetT;
            }

            // Bottom Motor Logic: Boost if too slow, Cap if too fast
            if ((gamepad1.right_trigger > 0.5||gamepad1.left_trigger>0.5) && vcb < targetB - 100) {
                shooterVelocityB = targetB + 800;
                shooterState = "BOOSTING_B";
            } else if (vcb > targetB + 400) {
                shooterVelocityB = targetB; // Stop adding velocity (return to target)
            } else {
                shooterVelocityB = targetB;
            }

        } else {
            shooterState = "OFF";
            shooterVelocityT = 0;
            shooterVelocityB = 0;
        }


        telemetry.addData("Shooter Mode", shooterState);

// Apply the values once at the end
        robot.setShooterT(shooterVelocityT);
        robot.setShooterB(shooterVelocityB);
        if (gamepad2.right_trigger > 0.5) {
            intakePower = 1;
        }
        if (gamepad2.left_trigger>0.5){
            intakePower=-1;
        }


        if (gamepad1.dpadDownWasPressed()){
            powerB +=100;
        }
        if (gamepad1.dpadUpWasPressed()){
            powerB -=100;
        }if (gamepad1.dpadRightWasPressed()){
            powerT +=100;
        }if (gamepad1.dpadLeftWasPressed()){
            powerT -=100;
        }
        if (gamepad2.dpadLeftWasPressed()){
            camAngle += 10;
        }
        if (gamepad2.dpadRightWasPressed()){
            camAngle -= 10;
        }



        if (gamepad1.left_stick_button|| gamepad2.left_stick_button){
            targetT = 600;
            targetB = 1200;
            currentState = 1;
            TARGET_DISTANCE_CM = 230;
            camAngle = 640;
        }
        if (gamepad1.right_stick_button|| gamepad2.right_stick_button){
            targetT = 600;
            targetB = 1300;
            TARGET_DISTANCE_CM=330;
            currentState = 2;
            camAngle = 720;
        }
        robot.setIntake(intakePower);
        robot.setadj(angle);

        // ----------------------------
        // IMU RESET
        // ----------------------------
        if (gamepad2.y) robot.setImu();
        robot.getP1(p1);
        robot.getP2(p2);


        // ----------------------------
        // ----------------------------

        telemetry.addData("power top",powerT);
        telemetry.addData("power Bottom", powerB);
        telemetry.addData("Tag Foll                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  ow", tagFollowMode);
        telemetry.addData("Target distance",TARGET_DISTANCE_CM);
        telemetry.addData("vct",vct);
        telemetry.addData("vcb",vcb);
        telemetry.addData("current state", currentState);
        telemetry.addData("cam angle", camAngle);
        telemetry.addData("Target top motor", targetT);
        telemetry.addData("Target bottom motor", targetB);
        telemetry.update();
        telemetry.addData("p1",p1);
        telemetry.addData("p2",p2);

    }

    @Override
    public void stop() {
        robot.stopVision();
    }
}
