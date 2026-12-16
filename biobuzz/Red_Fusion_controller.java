package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.tracking_lib;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp
public class Red_Fusion_controller extends OpMode {

    // ---- Start pose, in YOUR field X/Y (the same numbers the "Robot X / Robot Y" telemetry shows) ----
    private static final double START_X = 58;
    private static final double START_Y = 9; // reset point hive 1 red 58/133
    private static final double START_HEADING_DEG = 90;
    private static final boolean TRACK_IN_INIT = true;

    // ---- Which point to track, chosen by the robot's Y position ----
    private static final double SWITCH_Y      = 72;
    private static final double LOW_TARGET_X  = 58;
    private static final double LOW_TARGET_Y  = 56;
    private static final double HIGH_TARGET_X = 58;
    private static final double HIGH_TARGET_Y = 88;

    private boolean intakeForward = true;
    private boolean AMPSOVER1;
    private boolean previousG1LB = false;
    private static final double GATE_DELAY_MS   = 1200;
    private static final double INTAKE_DELAY_MS = 1200;

    // Gate servo positions (0..1)
    private static final double GATE_OPEN   = 0;
    private static final double GATE_CLOSED = 0.432;

    private final ElapsedTime shootTimer = new ElapsedTime();

    private Follower follower;
    private final tracking_lib turret = new tracking_lib();
    private final Pose startPose = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

    private boolean trackingEnabled = true;
    private final neutral_lib robot = new neutral_lib();
    private boolean aWasDown = false;

    // ---- Targets ----
    private int lowTarget, highTarget;
    private boolean autoTarget = true;

    public static boolean status = true;
    private double cal_servo;
    private double servoOffset = 0.0;
    private double velOffset = 1400.0; // Target flywheel speed in RPM

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        FtcDashboard dashboard = FtcDashboard.getInstance();
        dashboard.setTelemetryTransmissionInterval(25); // ~40 Hz for smooth dashboard graphs
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        robot.init(hardwareMap, telemetry);
        robot.setShooterTargetRpm(velOffset);

        turret.init(hardwareMap);

        // ---- Points the turret can track: name, X, Y ----
        lowTarget  = turret.addTarget("Low-Y target",  LOW_TARGET_X,  LOW_TARGET_Y);   // (58, 56)
        highTarget = turret.addTarget("High-Y target", HIGH_TARGET_X, HIGH_TARGET_Y);  // (58, 88)

        turret.selectTarget(startPose.y() > SWITCH_Y ? highTarget : lowTarget);

        telemetry.addLine("Ready. Gamepad 2: A = tracking on/off, B = reset pose to the start pose,");
        telemetry.addLine("X = auto/manual target, d-pad up/down = next/previous target,");
        telemetry.addLine("d-pad right/left = turret zero offset +5 / -5 deg.");
    }

    @Override
    public void init_loop() {
        follower.update();
        robot.updateShooter(); // reads live flywheel RPM and battery voltage while disabled

        if (TRACK_IN_INIT) {
            turret.update(startPose);
        }
        telemetry.addData("Target reachable", turret.isTargetReachable());
        telemetry.addData("Current RPM", robot.getShooterCurrentRpm());
        telemetry.addData("Battery V", robot.getBatteryVoltage());
    }

    @Override
    public void start() {
        follower.setPose(startPose);
        follower.update();
        robot.start();
    }

    @Override
    public void loop() {
        AMPSOVER1 = robot.getIntakeAmps() > 1.25;

        // ---- Tracking ----
        follower.update();
        Pose pose = follower.pose();

        boolean aDown = gamepad2.a;
        if (aDown && !aWasDown) trackingEnabled = !trackingEnabled;
        aWasDown = aDown;

        if (gamepad2.xWasPressed()) autoTarget = !autoTarget;
        if (gamepad2.dpadUpWasPressed())   { autoTarget = false; turret.nextTarget(); }
        if (gamepad2.dpadDownWasPressed()) { autoTarget = false; turret.previousTarget(); }
        if (autoTarget) {
            turret.selectTarget(pose.y() > SWITCH_Y ? highTarget : lowTarget);
        }

        if (trackingEnabled) {
            turret.update(
                    pose,
                    follower.velocity().vx,
                    follower.velocity().vy,
                    follower.velocity().omega
            );
        } else {
            turret.center();
        }

        // Reset tracking position
        if (gamepad2.b) {
            robot.setImu();
            turret.update(startPose);
            follower.setPose(startPose);
            follower.update();
        }

        robot.driveFieldRelative(gamepad2.left_stick_y, -gamepad2.left_stick_x, gamepad2.right_stick_x);

        // ---- Shooter (PIDF + Bang-Bang Fusion in neutral_lib) ----
        double dist = Math.max(turret.getDistanceRobotEndToHiveEnd(pose), 1);

        // Uncomment when ready for distance-based RPM and hood angle (verify formula outputs RPM):
        // 136.96985\cdot\sin\left(0.124632x+1.56663\right)+3096.06296
        double targetRpm = 136.96985 * Math.sin(0.124632 * dist + 1.56663) + 3096.06296;
        cal_servo = -(6.71533e-7) * Math.pow(dist, 4)
                 + 0.000119449 * Math.pow(dist, 3)
                 - 0.00744974 * Math.pow(dist, 2)
                 + 0.185954 * dist
                 - 1.37405;
        robot.setHoodPosition(cal_servo + servoOffset);
        robot.setShooterTargetRpm(targetRpm);
//
//        robot.setHoodPosition(servoOffset);
//        robot.setShooterTargetRpm(velOffset);

        if (gamepad1.dpadRightWasPressed())     servoOffset += 0.01;
        else if (gamepad1.dpadLeftWasPressed()) servoOffset -= 0.01;
        if (gamepad1.dpadUpWasPressed())        velOffset += 10;
        if (gamepad1.dpadDownWasPressed())      velOffset -= 10;

        boolean shootHeld = gamepad1.right_trigger > 0.5;
        if (shootHeld && !robot.isShooterEnabled()) {
            robot.setShooterEnabled(true); // t = 0: flywheel starts
            // robot.releaseTransfer();    // uncomment to clear the 3-ball latch automatically when shooting
            shootTimer.reset();
        } else if (!shootHeld && robot.isShooterEnabled()) {
            robot.setShooterEnabled(false);
        }

        double shootMs = shootTimer.milliseconds();
        boolean gateOpen = shootHeld && shootMs >= GATE_DELAY_MS;
        boolean feedIntake = shootHeld && shootMs >= GATE_DELAY_MS + INTAKE_DELAY_MS;
        if (gateOpen || gamepad1.y) {
            robot.gate(GATE_OPEN);
        } else {
            robot.gate(GATE_CLOSED);
        }

        robot.updateShooter();

        // ---- Intake / Transfer ----
        if (gamepad1.left_bumper && !previousG1LB) {
            intakeForward = !intakeForward;
        }
        previousG1LB = gamepad1.left_bumper;

        if (gamepad1.right_trigger > 0.2) {
            if (intakeForward) {
                robot.power_intake_transfer(1.0);
            } else {
                robot.power_intake_transfer(-1.0);
            }
        } else {
            robot.power_intake_transfer(0.0);
        }

        if (gamepad2.dpadRightWasPressed()) {
            tracking_lib.TURRET_ZERO_OFFSET_DEG += 5;
        } else if (gamepad2.dpadLeftWasPressed()) {
            tracking_lib.TURRET_ZERO_OFFSET_DEG -= 5;
        }

        // ---- Graphable Numeric Telemetry (FTC Dashboard) ----
        telemetry.addData("Target RPM", robot.getShooterTargetRpm());
        telemetry.addData("Current RPM", robot.getShooterCurrentRpm());
        telemetry.addData("Error RPM", robot.getShooterError());
        telemetry.addData("Shooter Power", robot.getShooterOutputPower());
        telemetry.addData("Shooter Power x1000", robot.getShooterOutputPower() * 1000.0);
        telemetry.addData("Battery V", robot.getBatteryVoltage());

        // ---- Status Telemetry ----
        telemetry.addData("Shooter Mode", robot.getShooterMode());
        telemetry.addData("Fusion Enabled", neutral_lib.fusionEnabled);
        telemetry.addData("At Speed", robot.isShooterReady() ? "READY" : "SPINNING UP");
        telemetry.addData("Shooter Offset", velOffset);
        telemetry.addData("Servo Offset", servoOffset);
        telemetry.addData("cal_servo", cal_servo);

        telemetry.addData("Tracking", trackingEnabled ? "ON" : "OFF");
        telemetry.addData("Tracking target", String.format("%s  (%d of %d, %s)",
                turret.getTargetName(), turret.getTargetIndex() + 1, turret.getTargetCount(),
                autoTarget ? "AUTO" : "MANUAL"));
        telemetry.addData("Target X, Y (in)",
                String.format("%.1f, %.1f", turret.getTargetX(), turret.getTargetY()));
        telemetry.addData("Robot X (in)", pose.x());
        telemetry.addData("Robot Y (in)", pose.y());
        telemetry.addData("Robot heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addData("Target reachable", turret.isTargetReachable());
        telemetry.addData("Distance robot end to target (in)", dist);
        telemetry.addData("Turret offset", tracking_lib.TURRET_ZERO_OFFSET_DEG);
        telemetry.addData("AMPS OVER 1.25", AMPSOVER1);
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
