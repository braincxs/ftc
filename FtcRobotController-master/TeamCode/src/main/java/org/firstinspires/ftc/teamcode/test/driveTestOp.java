package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@TeleOp
public class driveTestOp extends OpMode {

    // Use the combined hardware class
    private drivetest robot = new drivetest();

    boolean tagFollowMode = false; // Renamed 'y' for clarity
    boolean aLast = false;
    boolean bLast = false;

    // Default tag follow parameters
    final int followID = 20;
    final double targetDistanceCM = 50.0; // Reduced for typical FTC robot operation (e.g., 50cm is ~20in)

    double servoAngle = 0;
    double shooterPower = 0;
    double intakePower = 0;
    double intakeTwoPower = 0;

    @Override
    public void init() {
        // Pass both hardwareMap and telemetry to the init method
        robot.init(hardwareMap, telemetry);
        telemetry.addLine("Combined Hardware Initialized!");
        telemetry.update();
    }

    @Override
    public void loop() {

        // ----------------------------
        // BUTTON TOGGLE FOR TAG FOLLOW
        // ----------------------------
        // Toggle Tag Follow mode using gamepad2.a and gamepad2.b
        if (gamepad2.a && !aLast) tagFollowMode = true;
        if (gamepad2.b && !bLast) tagFollowMode = false;
        aLast = gamepad2.a;
        bLast = gamepad2.b;

        // ----------------------------
        // APRILTAG AUTO-FOLLOW MODE
        // ----------------------------
        if (tagFollowMode) {

            // Corrected method call
            robot.updateAprilTagDetections();
            AprilTagDetection tag = robot.getTagBySpecificId(followID);

            if (tag != null) {

                robot.displayDetectionTelemetry(tag);

                // --- Calculate Control Inputs ---
                // X-axis error: How far the tag is off-center (in pixels)
                double xOffset = tag.center.x - 320;
                // Z-axis distance: The distance from the robot to the tag (in CM)
                double distance = tag.ftcPose.range;

                // 1. ROTATE (Turn) to center the tag
                double rotate = xOffset * 0.002;
                // Clamp rotation speed
                rotate = robot.clamp(rotate, -0.25, 0.25);
//                double rotate = xOffset * 0.005;
//                // Clamp rotation speed
//                rotate = robot.clamp(rotate, -0.1, 0.1);

                // 2. FORWARD/BACK to maintain distance
                double forward = (distance - targetDistanceCM) * 0.015; // Increased gain slightly
                // Clamp forward/backward speed
                forward = robot.clamp(forward, -0.35, 0.35);


                // 3. STRAFE (No strafe control in this simple follow loop)
                double strafe = gamepad2.left_stick_x;

                // Use the Mecanum drive method: drive(forward, strafe, rotate)
                robot.drive(forward,strafe,rotate);

            } else {
                telemetry.addLine("NO TAG FOUND - STOPPING");
                // Stop the robot if the tag is lost
                robot.drive(0, 0, 0);
            }
        }

        // ----------------------------
        // MANUAL FIELD-CENTRIC MODE
        // ----------------------------
        if (!tagFollowMode) {

            double forward = -gamepad2.left_stick_y;
            double strafe = gamepad2.left_stick_x;
            double rotate = gamepad2.right_stick_x;

            robot.driveFieldRelative(forward, strafe, rotate);
        }

        // ----------------------------
        // Intake / Shooter Controls (Using gamepad1 for these to spread controls)
        // ----------------------------
        // Using Gamepad 1 for shooter/intake as in the original code, but fixing gamepad2.a
        // to not conflict with the tag follow toggle if gamepad2 is controlling both
        intakePower = gamepad1.a ? 1.0 : 0.0; // Use gamepad1.a
        intakeTwoPower = gamepad1.right_trigger > 0.5 ? 1.0 : 0.0;
        shooterPower = gamepad1.left_trigger > 0.5 ? 1.0 : 0.0;

        robot.setIntake(intakePower);
        robot.setIntakeTwo(intakeTwoPower);
        robot.setShooter(shooterPower);

        // Note: Servo control is commented out as the Servo object 'adj' was not initialized
        // in the combined class (or its value was not controlled).

        // ----------------------------
        // Reset IMU (gamepad2.y)
        // ----------------------------
        if (gamepad2.y){
            // Corrected method call
            robot.setImu();
            telemetry.addLine("IMU Yaw Reset!");
        }

        // ----------------------------
        // TELEMETRY
        // ----------------------------
        telemetry.addData("TAG FOLLOW ON?", tagFollowMode);
        telemetry.addData("Target ID", followID);
        telemetry.addData("Intake1 Power", intakePower);
        telemetry.addData("Intake2 Power", intakeTwoPower);
        telemetry.addData("Shooter Power", shooterPower);

        telemetry.update();
    }

    @Override
    public void stop() {
        // Ensure the vision portal is closed when the OpMode stops
        robot.stopVision();
    }
}