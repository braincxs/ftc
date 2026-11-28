package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Change this import to wherever your Pedro 3 Constants class lives.
import org.firstinspires.ftc.teamcode.biobuzz.neutral_lib;
import org.firstinspires.ftc.teamcode.biobuzz.test.tracking_lib;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Drive the robot around; the turret keeps aiming at TARGET_X / TARGET_Y.
 * All the loops are here, the turret logic is in Turret.java.
 *
 * Gamepad 1: left stick = drive, right stick X = turn, A = turn tracking on/off.
 */
@TeleOp(name = "Turret Tracking", group = "Turret")
public class tracking extends OpMode {

    // ---- Where the robot starts (Pedro coordinates: inches, degrees) ----
    // These MUST match where you physically place the robot before pressing INIT.
    // If they don't, the turret will aim wrong from the very first loop (and stay off by that much).
    private static final double START_X = 58;
    private static final double START_Y = 30;
    private static final double START_HEADING_DEG = 0;

    // Aim at the target during INIT (before play) so the turret is already pointing the right way
    // when the match starts. Set to false if you don't want any servo movement during INIT.
    private static final boolean TRACK_IN_INIT = true;

    // ---- Coordinate the turret aims at (Pedro coordinates, inches) - CHANGE ME ----
    private static final double TARGET_X = 58;
    private static final double TARGET_Y = 60;

    private Follower follower;

    private final tracking_lib turret = new tracking_lib();

    private final Pose startPose = new Pose(START_Y, START_X, Math.toRadians(START_HEADING_DEG));

    private boolean trackingEnabled = true;
    private neutral_lib robot = new neutral_lib();
    private boolean aWasDown = false;
    private Pidfone pidftop;
    private boolean backWasDown = false;
    public static boolean status = true;
    public static double servo_abjust;

    private boolean wasRunning = false;
    private boolean lastA;
    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        pidftop = new Pidfone(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap, telemetry);

        turret.init(hardwareMap);
        turret.setTarget(TARGET_Y, TARGET_X);

        telemetry.addLine("Ready. A = tracking on/off, BACK = reset pose to the start pose.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        follower.update();
        Pose live = follower.pose(); // shown for diagnosis only, NOT used to aim during INIT

        // During INIT the localizer pose is not trustworthy yet (it can still be starting up or
        // holding the last run's position), so aiming from it sends the turret somewhere
        // different every time. Aim from the fixed start pose instead: same answer every INIT.
        if (TRACK_IN_INIT) {
            turret.update(startPose);
        }

        telemetry.addLine("INIT aims from the START pose in the code, not the localizer.");
        telemetry.addData("Start pose (x, y, deg)",
                String.format("%.1f, %.1f, %.1f", START_X, START_Y, START_HEADING_DEG));
        telemetry.addData("Localizer pose (x, y, deg)",
                String.format("%.1f, %.1f, %.1f", live.x(), live.y(), Math.toDegrees(live.heading())));
        telemetry.addData("Aim angle wanted (deg)", turret.getDesiredAngleDeg());
        telemetry.addData("Turret angle sent (deg)", turret.getCommandedAngleDeg());
        telemetry.addData("Target reachable", turret.isTargetReachable());
        telemetry.update();
    }

    @Override
    public void start() {
        // Apply the start pose fresh now that the localizer has had time to settle.
        // The robot must be sitting still on its start pose when you press play.
        follower.setPose(startPose);
        follower.update();
        robot.start();
    }

    @Override
    public void loop() {


        if (gamepad1.right_bumper && !lastA) status = !status;
        lastA = gamepad1.right_bumper;

        // Only call start()/stop() when the state actually changes
        if (status != wasRunning) {
            if (status) pidftop.start(); else pidftop.stop();
            wasRunning = status;
        }
        if (gamepad1.dpadUpWasPressed()){
            Pidfone.TARGET_VEL += 50;
        } else if (gamepad1.dpadDownWasPressed()) {
            Pidfone.TARGET_VEL -= 50;
        }
        pidftop.turn(servo_abjust);
        if (gamepad1.dpadRightWasPressed()){
            servo_abjust += 0.01;
        } else if (gamepad1.dpadLeftWasPressed()) {
            servo_abjust -= 0.01;
        }
        if (gamepad2.dpadRightWasPressed()){
            tracking_lib.TURRET_ZERO_OFFSET_DEG+= 5;
        } else if (gamepad2.dpadLeftWasPressed()) {
            tracking_lib.TURRET_ZERO_OFFSET_DEG -= 5;
        }


        robot.driveFieldRelative(gamepad1.left_stick_y, -gamepad1.left_stick_x, gamepad1.right_stick_x);


        if (gamepad1.b) {
            robot.setImu();
            turret.update(startPose);
            follower.setPose(startPose);
            follower.update();
        }
        if (gamepad1.x){
            robot.setIntake(1);
        } else if (gamepad1.y) {
            robot.setIntake(-1);
        }else {
            robot.setIntake(0);
        }

        // ---- BACK: re-set the pose to the start pose (robot must be physically sitting there) ----
        boolean backDown = gamepad1.left_bumper;
        if (backDown && !backWasDown) follower.setPose(startPose);
        backWasDown = backDown;

        // ---- Drive (robot-centric) ----
        follower.update();

        // ---- Toggle tracking with A ----
        boolean aDown = gamepad1.a;
        if (aDown && !aWasDown) trackingEnabled = !trackingEnabled;
        aWasDown = aDown;

        // ---- Turret ----
        Pose pose = follower.pose();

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

        // ---- Telemetry ----
        telemetry.addData("Tracking", trackingEnabled ? "ON" : "OFF");
        telemetry.addData("Robot X (in)", pose.x());
        telemetry.addData("Robot Y (in)", pose.y());
        telemetry.addData("Target reachable", turret.isTargetReachable());
        telemetry.addData("Goal distance from robot center (in)", turret.getDistanceFromRobotCenter(pose));
        telemetry.addData("turret_angle", tracking_lib.TURRET_ZERO_OFFSET_DEG);
        telemetry.update();

    }
    @Override
    public void stop() {
        robot.stop();
    }
}