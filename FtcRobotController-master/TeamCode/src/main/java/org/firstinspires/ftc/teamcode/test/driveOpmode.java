package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.util.Timer;
import org.firstinspires.ftc.teamcode.decode.decodemotor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp
public class driveOpmode extends OpMode {
    public decodemotor robot = new decodemotor();

    // Toggle logic
    boolean tagFollowMode = false;
    boolean lastA = false;
    double angle = 0.3;
    boolean lastB = false;
    double powerT=1000;
    double powerB=1000;

    // Shooting logic
    long shootStartTime = 0;
    boolean shooting = false;

    // AprilTag settings
    final int followID = 24;
    final double TARGET_DISTANCE_CM = 260.0;
    final double DISTANCE_DEADBAND_CM = 5.0;
    final double ROTATE_P = 0.005; // Adjusted: Pixels are large, keep this small

    @Override
    public void init() {
        robot.init(hardwareMap, telemetry);
        telemetry.addLine("Ready");
        telemetry.update();

    }

    @Override
    public void loop() {
        // --- TOGGLE LOGIC ---
        if (gamepad1.aWasPressed() ||  gamepad2.aWasPressed() ) tagFollowMode = true;
        if (gamepad1.bWasPressed() || gamepad2.bWasPressed() ) tagFollowMode = false;


        // --- SHOOTER VELOCITY CALCULATION ---
        double baseShooterT;
        double baseShooterB;
        double intakePower = 0;



        // Determine Base Speed based on buttons
        if (gamepad1.left_trigger > 0.5) {
            baseShooterT = powerT;
            baseShooterB = powerB;
        } else if (gamepad1.left_bumper) {
            baseShooterT = 1000;
            baseShooterB = 1000;
        }else{
            baseShooterT=0;
            baseShooterB=0;}

        // Handle Ramping
        // 1. Determine if the motor should be on at all
        boolean triggerHeld = gamepad1.left_trigger > 0.5;
        boolean bumperHeld = gamepad1.right_bumper;

        if (triggerHeld) {
            double extraPower = 0;

            if (bumperHeld) {
                if (!shooting) {
                    shooting = true;
                    shootStartTime = System.currentTimeMillis();
                }

                long timeShooting = System.currentTimeMillis() - shootStartTime;

                // 1. Wait for 0.2 seconds (200ms)
                if (timeShooting > 200) {
                    // 2. Subtract 200 so the ramp starts at 0 power after the delay
                    double timeAfterDelay = timeShooting - 200;

                    // 3. Ramp logic: Increase by 150 every 200ms (0.75 per 1ms)
                    double rampFactor = 0.75;
                    double maxExtraPower = 2000;

                    extraPower = Math.min(rampFactor * timeAfterDelay, maxExtraPower);
                }
            } else {
                shooting = false;
            }

            robot.setShooterT(baseShooterT + extraPower);
            robot.setShooterB(baseShooterB + extraPower);

        } else {
            shooting = false;
            robot.setShooterT(0);
            robot.setShooterB(0);
        }
        // --- INTAKE & ANGLE ---
        if (gamepad2.right_trigger > 0.25) {
            intakePower = 1;}
        if (gamepad1.right_bumper){
            intakePower =0.5;
        }

        if (gamepad1.right_trigger>0.25) {angle = 1;
        }else{angle=0.3;}

        robot.setIntake(intakePower);
        robot.setadj(angle);

        // --- DRIVE LOGIC ---
        double forwardCmd = gamepad2.left_stick_y;
        double strafeCmd = -gamepad2.left_stick_x;
        double rotateCmd = gamepad2.right_stick_x;

        if (tagFollowMode) {

            robot.updateAprilTagDetections();
            AprilTagDetection tag = robot.getTagBySpecificId(followID);


            if (tag != null && tag.ftcPose != null) {
                robot.displayDetectionTelemetry(tag);

                // Rotation: Aim at target center (assuming 640x480 resolution)
                double xError = tag.center.x - 380;
                rotateCmd = xError * ROTATE_P;

                // Distance: Move toward/away from tag
                double measuredDistance = tag.ftcPose.range;
                double distanceError = measuredDistance - TARGET_DISTANCE_CM;
                telemetry.addData("distance",measuredDistance);

                if (Math.abs(distanceError) > DISTANCE_DEADBAND_CM) {
                    // Overwrite manual forward if tag is found and we are outside deadband
                    forwardCmd = -distanceError * 0.002;
                } else {
                    forwardCmd = gamepad2.left_stick_y;
                }

                // Clamp values for safety
                rotateCmd = robot.clamp(rotateCmd, -0.5, 0.5);
                forwardCmd = robot.clamp(forwardCmd, -0.5, 0.5);
                strafeCmd = -gamepad2.left_stick_x;
                // Drive robot-centric during tracking
                robot.drive(forwardCmd, strafeCmd, rotateCmd);
            } else {
                // If tag lost, allow manual drive
                robot.driveFieldRelative(gamepad2.left_stick_y, -gamepad2.left_stick_x, gamepad2.right_stick_x);
            }
        } else {
            // Standard Field Centric
            robot.driveFieldRelative(forwardCmd, strafeCmd, rotateCmd);
        }

        if (gamepad2.y) robot.setImu();

        // --- TELEMETRY ---
        telemetry.addData("Mode", tagFollowMode ? "AprilTag Follow" : "Manual");
        telemetry.addData("Shooting", shooting);
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stopVision();
    }
}



