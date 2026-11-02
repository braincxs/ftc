//package org.firstinspires.ftc.teamcode.decode;
//
//
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.robotcore.external.Telemetry;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;8//40
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
//
//@TeleOp
//public class testdecode extends OpMode {
//
//    private testdecodemotor robot = new testdecodemotor();
//
//    // Tag follow toggle
//    boolean tagFollowMode = false;
//
//    double vct,vcb;
//
//
//
//
//    // AprilTag settings
//    final int followID = 20;
//    double TARGET_DISTANCE_CM = 480; // Desired distance CAMERA → TAG
//    final double DISTANCE_DEADBAND_CM = 5.0;
//
//    // Rotation proportional gain (NO PIDF)
//
//    private ElapsedTime timer = new ElapsedTime();
//
//    // Intake / Shooter
//    double shooterVelocityT = 0;
//    double shooterVelocityB = 0;
//    double intakePower = 0;
//    double targetT = 0;
//
//
//    double angle;
//
//
//    // Drive commands
//    double forwardCmd = 0;
//    double strafeCmd = 0;
//    double rotateCmd = 0;
//    double powerT = 1000;
//    //     -------- ROTATE PIDF (NO TIMER) --------
//    public static double rotP = 0.005;
//    public static double rotI =0;
//    public static double rotD = 0.005;
//    public static double rotF = 0.00005;   // feedforward bias
//    double rotIntegral = 0;
//    double lastRotError = 0;
//    double currentState;
//    double aangle;
//    double camAngle=640;
//    double p1;
//    double p2;
//
//
//    private VisionPortal visionPortal;
//    private ExposureControl exposureControl;
//
//
//    @Override
//    public void init() {
//        robot.init(hardwareMap, telemetry);
//        telemetry.addLine("Ready");
//        telemetry.update();
//    }
//
//
//    @Override
//    public void loop() {
//
//
//        // ----------------------------
//        // TAG FOLLOW TOGGLE
//        // ----------------------------
////        if (gamepad1.aWasPressed()) tagFollowMode = true;
////        if (gamepad1.bWasPressed()) tagFollowMode = false;
//
//
//
//        tagFollowMode = false;
//        if (gamepad1.a || gamepad2.a) {
//            tagFollowMode = true;
//        }
//
////        vct = robot.vct();
//
////        if (visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING) {
////            exposureControl = visionPortal.getCameraControl(ExposureControl.class);
////
////            if (exposureControl != null) {
////                // Try-catch block can help if the driver isn't behaving
////                try {
////                    exposureControl.setAePriority(false);
////                } catch (Exception e) {
////                    telemetry.addData("Camera Error", "Could not set AE Priority");
////                }
////            }
////        }
//
//
//
//        // ----------------------------
//        // APRILTAG FOLLOW MODE
//        // ----------------------------
////        if (tagFollowMode) {
////            robot.updateAprilTagDetections();
////            AprilTagDetection tag = robot.getTagBySpecificId(followID);
////
////            forwardCmd = -gamepad2.left_stick_y;
////            strafeCmd  =  gamepad2.left_stick_x;
////            rotateCmd  =  gamepad2.right_stick_x;
////
////            if (tag != null) {
////                robot.displayDetectionTelemetry(tag);
////
////                // ---------- ROTATION (NO PIDF) ----------
////                double xError = tag.center.x - 370;
////                rotateCmd = xError * ROTATE_P;
////                rotateCmd = robot.clamp(rotateCmd, -0.5, 0.5);
////
////
////                // ---------- FORWARD DISTANCE HOLD ----------
////                // Correct measured distance by adding offset if needed
////                double measuredDistance = tag.ftcPose.range; // camera → tag distance
////                double distanceError = measuredDistance - TARGET_DISTANCE_CM;
////                telemetry.addData("distance",measuredDistance);
////
////                if (Math.abs(distanceError) > DISTANCE_DEADBAND_CM) {
////                    forwardCmd = -distanceError * 0.015; // drive forward/back to correct
////                    forwardCmd = gamepad2.left_stick_y;//robot.clamp(forwardCmd, -0.55, 0.55);
////                } else {
////                    forwardCmd =  gamepad2.left_stick_y;
////                }
////            }
////
////            robot.drive(-gamepad2.left_stick_y, gamepad2.left_stick_x, rotateCmd);
////
////        } else {
////            // ----------------------------
////            // MANUAL FIELD-CENTRIC MODE
////            // ----------------------------
////            forwardCmd = -gamepad2.left_stick_y;
////            strafeCmd  =  gamepad2.left_stick_x;
////            rotateCmd  =  gamepad2.right_stick_x;
////
////            robot.driveFieldRelative(forwardCmd, strafeCmd, rotateCmd);
////        }
////        if (tagFollowMode) {
////            robot.updateAprilTagDetections();
////            AprilTagDetection tag = robot.getTagBySpecificId(followID);
////
////            forwardCmd = gamepad2.left_stick_y;
////            strafeCmd  = -gamepad2.left_stick_x;
////            rotateCmd  = -gamepad2.right_stick_x;
////
////            if (tag != null) {
////                robot.displayDetectionTelemetry(tag);
////
////                // ---------- ROTATION (NO PIDF) ----------
////                double xError = tag.center.x - 320;
////
////                double ROTATE_GAIN = 0.004;   // controls speed
////                double ROTATE_DEADBAND = 4;   // pixels
////
////                if (Math.abs(xError) > ROTATE_DEADBAND) {
////                    rotateCmd = xError * ROTATE_GAIN;
////                } else {
////                    rotateCmd = 0;
////                }
////
////                rotateCmd = robot.clamp(rotateCmd, -0.15, 0.15);
////
////                // ---------- FORWARD DISTANCE HOLD (UNCHANGED) ----------
////                double measuredDistance = tag.ftcPose.range;
////                double distanceError = measuredDistance - TARGET_DISTANCE_CM;
////                telemetry.addData("distance", measuredDistance);
////
////                if (Math.abs(distanceError) > DISTANCE_DEADBAND_CM) {
////                    forwardCmd = -distanceError * 0.015;
////                    forwardCmd = gamepad2.left_stick_y;
////                } else {
////                    forwardCmd = gamepad2.left_stick_y;
////                }
////
////            }
////
////            robot.drive(forwardCmd, strafeCmd, -rotateCmd);
////
////        } else {
////            forwardCmd = gamepad2.left_stick_y;
////            strafeCmd  = -gamepad2.left_stick_x;
////            rotateCmd  = -gamepad2.right_stick_x;
////
////            robot.driveFieldRelative(forwardCmd, strafeCmd, rotateCmd);
////        }
//        if (tagFollowMode) {
//            robot.updateAprilTagDetections();
//            AprilTagDetection tag = robot.getTagBySpecificId(followID);
//
//            forwardCmd = -gamepad2.left_stick_y;
//            strafeCmd  = gamepad2.left_stick_x;
//            rotateCmd  = gamepad2.right_stick_x;
//
//            if (tag != null) {
//                robot.displayDetectionTelemetry(tag);
//
//                // ---------- ROTATION PIDF ----------
//                double xError = tag.center.x - camAngle;//320def -= right +=left
//                rotIntegral += xError;
//                double derivative = xError - lastRotError;
//                lastRotError = xError;
//
//                rotateCmd =
//                        (xError * rotP) +
//                                (rotIntegral * rotI) +
//                                (derivative * rotD) +
//                                (Math.signum(xError) * rotF);
//
//                rotateCmd = robot.clamp(rotateCmd, -0.075, 0.075);
//
//                // ---------- FORWARD DISTANCE HOLD (UNCHANGED) ----------
//                double measuredDistance = tag.ftcPose.range;
//                double distanceError = measuredDistance - TARGET_DISTANCE_CM;
//                telemetry.addData("distance", measuredDistance);
//
//                if (Math.abs(distanceError) > DISTANCE_DEADBAND_CM) {
//                    forwardCmd = distanceError * 0.01;
//
//                } else {
//                    forwardCmd = gamepad2.left_stick_y;
//                }
//
//            } else {
//                // Reset PIDF when tag lost
//                rotIntegral = 0;
//                lastRotError = 0;
//            }
//
//            robot.drive(forwardCmd, strafeCmd, rotateCmd);
//
//        } else {
//            forwardCmd = -gamepad2.left_stick_y;
//            strafeCmd  = gamepad2.left_stick_x;
//            rotateCmd  = gamepad2.right_stick_x;
//
//            robot.driveFieldRelative(forwardCmd, strafeCmd, rotateCmd);
//        }
//        // ----------------------------
//        // INTAKE / SHOOTER
//        // ----------------------------
//        intakePower = 0;
//
//
//        if (gamepad2.left_bumper) {
//            robot.HdriveFieldRelative(forwardCmd, strafeCmd, rotateCmd); // Toggle the state
//        }
//
//
//
//        if (gamepad1.right_trigger > 0.5) {
//            // While the button is held:
//            angle = 1.0;
//
//            // Check if it has been held for 1 second to start intake
//            if (timer.milliseconds() < 750) {
//                intakePower = 0;   // Still moving the arm
//            } else {
//                intakePower = 1; // Arm is likely down, start spinning
//            }
//        } else {
//            // As soon as the button is released:
//            angle = 0.32
//
//            ;        // Reset to default angle
//            intakePower = 0;     // Stop the motor
//            timer.reset();       // Keep the timer at 0 so it's ready for the next press
//        }
//
//        ;
//        if (gamepad1.right_bumper){
//            intakePower=0.6;
//        }
//        // Define shooter logic in one clear block
//        String shooterState = "OFF";
//
//
//
//
//        telemetry.addData("Shooter Mode", shooterState);
//
//// Apply the values once at the end
//        if (gamepad1.left_trigger>0.5){
//            robot.setShooterT(powerT);
//        }else {
//            robot.setShooterT(0);
//        }
//        if (gamepad2.right_trigger > 0.5) {
//            intakePower = 1;
//        }
//        if (gamepad2.left_trigger>0.5){
//            intakePower=-1;
//        }
//
//
//        if (gamepad1.dpadRightWasPressed()){
//            powerT +=100;
//        }if (gamepad1.dpadLeftWasPressed()){
//            powerT -=100;
//        }
//        if (gamepad2.dpadLeftWasPressed()){
//            camAngle += 10;
//        }
//        if (gamepad2.dpadRightWasPressed()){
//            camAngle -= 10;
//        }
//
//
//
//        if (gamepad1.left_stick_button|| gamepad2.left_stick_button){
//            targetT = 1000;
//            currentState = 1;
//            TARGET_DISTANCE_CM = 230;
//            camAngle = 640;
//        }
//        if (gamepad1.right_stick_button|| gamepad2.right_stick_button){
//            targetT = 2000;
//            TARGET_DISTANCE_CM=330;
//            currentState = 2;
//            camAngle = 720;
//        }
//        robot.setIntake(intakePower);
//        robot.setadj(angle);
//
//        // ----------------------------
//        // IMU RESET
//        // ----------------------------
//        if (gamepad2.y) robot.setImu();
//
//        // ----------------------------
//        // ----------------------------
//
//        telemetry.addData("power top",powerT);
//        telemetry.addData("Tag Foll                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  ow", tagFollowMode);
//        telemetry.addData("Target distance",TARGET_DISTANCE_CM);
//        telemetry.addData("vct",vct);
//        telemetry.addData("vcb",vcb);
//        telemetry.addData("current state", currentState);
//        telemetry.addData("cam angle", camAngle);
//        telemetry.addData("Target top motor", targetT);
//        telemetry.update();
//        telemetry.addData("p1",p1);
//        telemetry.addData("p2",p2);
//
//    }
//
//    @Override
//    public void stop() {
//        robot.stopVision();
//    }
//}
