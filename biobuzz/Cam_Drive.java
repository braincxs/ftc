package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Drive + PIDF", group = "Competition")
public class Cam_Drive extends LinearOpMode {

    private basic_testLib robot;

    // ================= DRIVE SETTINGS =================

    private static final double DRIVE_DEADZONE = 0.05;
    private static final double DRIVE_SPEED_STEP = 0.1;

    // ================= SHOOTER SETTINGS =================

    private static final double SHOOTER_VEL_STEP = 50.0;

    // ================= BUTTON EDGE DETECTION =================

    private boolean previousG1DpadUp = false;
    private boolean previousG1DpadDown = false;
    private boolean previousG1Y = false;
    private boolean previousG1LB = false;

    private boolean previousG2DpadUp = false;
    private boolean previousG2DpadDown = false;
    private boolean previousG2A = false;
    private boolean previousG2B = false;

    // ================= OTHER SETTINGS =================

    private boolean intakeForward = true;

    private final ElapsedTime runtime = new ElapsedTime();

    // ================= MAIN =================

    @Override
    public void runOpMode() {

        robot = new basic_testLib();
        robot.init(hardwareMap);

        telemetry.addLine("Robot initialized");
        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();

        runtime.reset();

        while (opModeIsActive()) {

            // Update shooter velocity control
            robot.update();

            // Process controller inputs
            teleOpControls();

            // Update telemetry
            updateTelemetry();

            telemetry.update();
        }

        // Runs when the OpMode ends
        stopRobot();
    }

    // ================= CONTROLS =================

    private void teleOpControls() {

        // ------------------------------------------
        // GAMEPAD 1: DRIVETRAIN
        // ------------------------------------------

        double forward = gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        // Joystick deadzone
        if (Math.abs(forward) < DRIVE_DEADZONE) {
            forward = 0;
        }

        if (Math.abs(strafe) < DRIVE_DEADZONE) {
            strafe = 0;
        }

        if (Math.abs(rotate) < DRIVE_DEADZONE) {
            rotate = 0;
        }

        // Increase drive speed
        if (gamepad1.dpad_up && !previousG1DpadUp) {

            robot.setMaxDriveSpeed(
                    robot.getMaxDriveSpeed() + DRIVE_SPEED_STEP
            );
        }

        // Decrease drive speed
        if (gamepad1.dpad_down && !previousG1DpadDown) {

            robot.setMaxDriveSpeed(
                    robot.getMaxDriveSpeed() - DRIVE_SPEED_STEP
            );
        }

        previousG1DpadUp = gamepad1.dpad_up;
        previousG1DpadDown = gamepad1.dpad_down;

        // Reset IMU
        if (gamepad1.y && !previousG1Y) {
            robot.resetIMU();
        }

        previousG1Y = gamepad1.y;

        // Toggle intake direction
        if (gamepad1.left_bumper && !previousG1LB) {
            intakeForward = !intakeForward;
        }

        previousG1LB = gamepad1.left_bumper;

        // Field-relative driving
        robot.drive(
                forward,
                strafe,
                rotate
        );

        // ------------------------------------------
        // INTAKE / TRANSFER
        // Hold Gamepad 1 Right Trigger
        // Forward: transfer stops + latches when 3 balls detected,
        //          intake keeps running for the 4th ball.
        // Reverse: clears the latch.
        // ------------------------------------------

        if (gamepad1.right_trigger > 0.2) {

            if (intakeForward) {
                robot.power_intake_transfer(1.0);
            } else {
                robot.power_intake_transfer(-1.0);
            }

        } else {
            robot.power_intake_transfer(0.0);
        }

        // ------------------------------------------
        // GAMEPAD 2: SHOOTER
        // ------------------------------------------

        // Toggle shooter ON / OFF
        if (gamepad2.a && !previousG2A) {
            robot.toggleShooter();
        }

        previousG2A = gamepad2.a;

        // Release the transfer latch (use when ready to shoot)
        if (gamepad2.b && !previousG2B) {
            robot.releaseTransfer();
        }

        previousG2B = gamepad2.b;

        // Increase shooter target velocity
        if (gamepad2.dpad_up && !previousG2DpadUp) {

            robot.setShooterTarget(
                    robot.getShooterTarget() + SHOOTER_VEL_STEP
            );
        }

        // Decrease shooter target velocity
        if (gamepad2.dpad_down && !previousG2DpadDown) {

            robot.setShooterTarget(
                    robot.getShooterTarget() - SHOOTER_VEL_STEP
            );
        }

        previousG2DpadUp = gamepad2.dpad_up;
        previousG2DpadDown = gamepad2.dpad_down;
    }

    // ================= TELEMETRY =================

    private void updateTelemetry() {

        // ------------------------------------------
        // DRIVETRAIN
        // ------------------------------------------

        telemetry.addLine("========== DRIVE ==========");

        telemetry.addData(
                "Runtime",
                "%.1f sec",
                runtime.seconds()
        );

        telemetry.addData(
                "Heading",
                "%.1f degrees",
                robot.getHeadingDegrees()
        );

        telemetry.addData(
                "Drive Speed",
                "%.0f%%",
                robot.getMaxDriveSpeed() * 100
        );

        // ------------------------------------------
        // INTAKE / TRANSFER
        // ------------------------------------------

        telemetry.addLine();
        telemetry.addLine("========== INTAKE / TRANSFER ==========");

        telemetry.addData(
                "Intake RPM",
                "%.0f",
                robot.getIntakeRPM()
        );

        telemetry.addData(
                "Transfer RPM",
                "%.0f",
                robot.getTransferRPM()
        );

        telemetry.addData(
                "Intake Status",
                robot.isIntakeRunning() ? "RUNNING" : "STOPPED"
        );

        telemetry.addData(
                "Transfer Status",
                robot.isTransferStopped()
                        ? "3 BALLS HELD - LATCHED OFF"
                        : "READY"
        );

        telemetry.addData(
                "Intake Direction",
                intakeForward ? "FORWARD" : "REVERSE"
        );

        // ------------------------------------------
        // SHOOTER
        // ------------------------------------------

        telemetry.addLine();
        telemetry.addLine("========== SHOOTER ==========");

        telemetry.addData(
                "Shooter",
                robot.isShooterEnabled() ? "ON" : "OFF"
        );

        telemetry.addData(
                "Target Velocity",
                "%.0f ticks/sec",
                robot.getShooterTarget()
        );

        telemetry.addData(
                "Current Velocity",
                "%.0f ticks/sec",
                robot.getShooterVelocity()
        );
    }

    // ================= STOP =================

    private void stopRobot() {

        if (robot != null) {
            robot.stopAll();
        }
    }
}