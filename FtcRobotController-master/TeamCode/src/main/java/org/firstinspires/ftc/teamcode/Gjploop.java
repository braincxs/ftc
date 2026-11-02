package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

@Config
@TeleOp
public class Gjploop extends OpMode {
    private Gjplib robot = new Gjplib();

    // Movement and Mode Variables
    private boolean wasBPressed = false;

    // Control Variables
    public static double targetRpm = 1500;
    private double hoodPos = 0.0;
    private double forwardCmd;
    private double strafeCmd;
    private double rotateCmd;
    boolean tagFollowMode = false;
    public static int followID = 20;
    public static double TARGET_DISTANCE_CM = 200;
    final double DISTANCE_DEADBAND_CM = 5.0;

    // PID State
    public static double RkP = 0.012;
    public static double RkD = 0;
    public static double PD = -0.007;
    public static double intP = 0.35;

    double lastError = 0;
    double lastTime = 0;
    double forwardDistance;
    public static double error;
    public static double camangle = 0; // Keeping your variable, defaulting to 0

    // Corrected tag variable type
    public AprilTagDetection tag = null;

    // Timing and State
    private ElapsedTime holdTimer = new ElapsedTime();
    private boolean wasTriggerPressed = false;

    @Override
    public void init() {
        // Setup MultipleTelemetry (Dashboard + Driver Station)
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        robot.init(hardwareMap, telemetry);

        // Start camera stream to Dashboard
        VisionPortal portal = robot.getVisionPortal();
        if (portal != null) {
            FtcDashboard.getInstance().startCameraStream(portal, 0);
        }

        telemetry.addLine("Ready - Dashboard Connected");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ----------------------------
        // VISION: Fetch Tags
        // ----------------------------
        tag = null; // Reset every loop
        if (robot.getAprilTagProcessor() != null) {
            List<AprilTagDetection> currentDetections = robot.getAprilTagProcessor().getDetections();
            for (AprilTagDetection detection : currentDetections) {
                if (detection.metadata != null && detection.id == followID) {
                    tag = detection;
                    break;
                }
            }
        }

        // ----------------------------
        // MODE TOGGLE (Gamepad 1 'B')
        // ----------------------------

        wasBPressed = gamepad1.b;
        if (gamepad1.x){
            robot.setImu();
        }
        // ----------------------------
        // MOVEMENT LOGIC
        // ----------------------------
        if ((gamepad1.left_bumper) && tag != null) {
            // Auto-align logic using AprilTags
            forwardDistance = tag.ftcPose.range;
            error = -(tag.ftcPose.bearing - camangle);

            double currentTime = getRuntime();
            double dT = currentTime - lastTime;
            double dTerm = (dT > 0) ? ((error - lastError) / dT) * RkD : 0;

            rotateCmd = -Range.clip((error * RkP) + dTerm, -0.7, 0.7);
            lastError = error;
            lastTime = currentTime;

            double distanceError = tag.ftcPose.range - TARGET_DISTANCE_CM;
            if (Math.abs(distanceError) > DISTANCE_DEADBAND_CM) {
                forwardCmd = Range.clip(distanceError * PD, -0.5, 0.5);
            } else {
                forwardCmd = 0;
            }

            strafeCmd = -gamepad1.left_stick_x; // Prevent strafing while auto-aligning
            robot.drive(forwardCmd, strafeCmd, rotateCmd);

        } else {
            // Manual Joystick Control when not holding 'A'
            // Negative Y because gamepads read negative when pushed UP
            forwardCmd = gamepad1.left_stick_y;
            strafeCmd = gamepad1.left_stick_x;
            rotateCmd = -gamepad1.right_stick_x;

            robot.drive(forwardCmd, strafeCmd, rotateCmd);

            lastError = 0; // Reset PID error if we let go of 'A'
        }

        // ----------------------------
        // MECHANISMS (GATE / INTAKE)
        // ----------------------------
        if (gamepad1.right_trigger > 0.5) {
            if (!wasTriggerPressed) {
                wasTriggerPressed = true;
                holdTimer.reset();
            }
            robot.gate(0.15);
            if (holdTimer.milliseconds() >= 500) {
                robot.setIntake(1.0);
            }
        } else if (gamepad1.y) {
            robot.setIntake(1.0);
            robot.gate(0.35);
        } else {
            robot.gate(0.35);
            robot.setIntake(0.0);
            wasTriggerPressed = false;
        }

        // ----------------------------
        // SHOOTER / HOOD / KICKER
        // ----------------------------
        if (gamepad1.left_trigger > 0.5) {
            robot.setShooterT(targetRpm);
        } else {
            robot.setShooterT(0);
        }

        if (gamepad1.a) { // Changed to 'X' so it doesn't conflict with drive logic on 'A'
            robot.kick(0.66);
        } else {
            robot.kick(0.43);
        }
        if (gamepad1.left_stick_button){
            targetRpm=1450;
            hoodPos = 0.45;
            TARGET_DISTANCE_CM=200;
            camangle=0;
        } else if (gamepad1.right_stick_button) {
            targetRpm=1700;
            hoodPos=0.6;
            TARGET_DISTANCE_CM=320;
            camangle=0.5;
        }
        // ----------------------------
        // ADJUSTMENTS (DPAD)
        // ----------------------------
        if (gamepad1.dpadLeftWasPressed())  hoodPos += 0.1;
        if (gamepad1.dpadRightWasPressed()) hoodPos -= 0.1;
        if (gamepad1.dpadUpWasPressed())    targetRpm += 100;
        if (gamepad1.dpadDownWasPressed())  targetRpm -= 100;

        hoodPos = Range.clip(hoodPos, 0.0, 0.7);
        robot.up(hoodPos);

        // ----------------------------
        // TELEMETRY
        // ----------------------------
        telemetry.addData("Mode", tagFollowMode ? "FIELD RELATIVE" : "ROBOT RELATIVE");
        telemetry.addData("Tracking Tag?", (tag != null) ? "Yes" : "No");
        telemetry.addData("Hood Pos", String.format("%.3f", hoodPos));
        telemetry.addData("Target RPM", targetRpm);

        telemetry.addData("forwardCmd", forwardCmd);
        telemetry.addData("strafeCmd", strafeCmd);
        telemetry.addData("rotateCmd", rotateCmd);

        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stopVision();
    }
}