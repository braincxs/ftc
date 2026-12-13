package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

// Change this import to wherever your Pedro 3 Constants class lives.
import org.firstinspires.ftc.teamcode.biobuzz.neutral_lib;
import org.firstinspires.ftc.teamcode.pedro.Constants;


@TeleOp(name = "Blue", group = "Turret")
public class tracking_blue extends OpMode {

    private static final double START_X = 3.5;
    private static final double START_Y = 8;//reset point hive 1 red 58/133
    private static final double START_HEADING_DEG = 0;
    private static final boolean TRACK_IN_INIT = true;
    // The hive end (where the turret aims and what the distance is measured to) now lives in
    // tracking_lib: HIVE_CELL_OFFSET_IN / HIVE_LANE_Y_IN. The robot end (where the distance is
    // measured from) is ROBOT_END_FORWARD_IN / ROBOT_END_LEFT_IN in tracking_lib - edit those.
    // turret.setHiveEnd(1) = the cell at Pedro X 88, turret.setHiveEnd(2) = the cell at Pedro X 56.
    private static final double GATE_DELAY_MS   = 400;
    private static final double INTAKE_DELAY_MS = 1000;
    // Gate servo positions (0..1). If the gate opens/closes the wrong way, swap them or tune them.
    private static final double GATE_OPEN   = 1.0;
    private static final double GATE_CLOSED = 0.0;

    private final ElapsedTime shootTimer = new ElapsedTime();

    private Follower follower;

    private final tracking_lib turret = new tracking_lib();

    // NOTE: X and Y are deliberately swapped here to match
    // the localizer, which reports X/Y the other way round.
    private final Pose startPose = new Pose(START_Y, START_X, Math.toRadians(START_HEADING_DEG));

    private boolean trackingEnabled = true;
    private neutral_lib robot = new neutral_lib();
    private boolean aWasDown = false;

    private Pidfone pidftop;
    public static boolean status = true;

    private boolean wasRunning = false;

    private double cal_servo, cal_sht;
    private double servoOffset = 0, velOffset = 0;
    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap, telemetry);
        pidftop = new Pidfone(hardwareMap);

        turret.init(hardwareMap);
        turret.setHiveEnd(2);

        telemetry.addLine("Ready. Gamepad 2: A = tracking on/off, B = reset pose to the start pose.");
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
        // Print what is really sent to the follower (X and Y are swapped, see startPose above).
        telemetry.addData("Start pose (x, y, deg)",
                String.format("%.1f, %.1f, %.1f", startPose.x(), startPose.y(), START_HEADING_DEG));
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


        //tracking
        follower.update();
        // ---- Toggle tracking with A ----
        boolean aDown = gamepad2.a;
        Pose pose = follower.pose();
        if (aDown && !aWasDown) trackingEnabled = !trackingEnabled;
        aWasDown = aDown;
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
        //reset tracking position
        if (gamepad2.b) {
            robot.setImu();
            turret.update(startPose);
            follower.setPose(startPose);
            follower.update();
        }



        robot.driveFieldRelative(gamepad2.left_stick_y, -gamepad2.left_stick_x, gamepad2.right_stick_x);
//        if (gamepad2.y){
//            robot.turngate(0.84);
//        }else {robot.turngate(0);}//flower ramp
        if (gamepad1.left_trigger>0.5){
            robot.gate(1);
        }else {robot.gate(0);}

        if (pose.y()>72){
            turret.setHiveEnd(1);
        }else {
            turret.setHiveEnd(2);
        }



        //Shooter
        // Distance from the robot end (ROBOT_END_* in tracking_lib) to the hive end (the CELL opening).
        double dist = Math.max(turret.getDistanceRobotEndToHiveEnd(pose), 1); // avoids log(0)
        Pidfone.TARGET_VEL = 1327.39304 * Math.pow(1.00263, dist) + velOffset;
        cal_servo          = 0.44724 * Math.pow(0.970655, dist);
        pidftop.turn(cal_servo + servoOffset);
        if (gamepad1.dpadRightWasPressed())     servoOffset += 0.01;
        else if (gamepad1.dpadLeftWasPressed()) servoOffset -= 0.01;
        if (gamepad1.dpadUpWasPressed())   velOffset += 25;
        if (gamepad1.dpadDownWasPressed()) velOffset -= 25;
        boolean shootHeld = gamepad1.right_trigger > 0.5;
        if (shootHeld && !pidftop.isSpinning()) {
            pidftop.start();       // t = 0: flywheel starts
            shootTimer.reset();
        } else if (!shootHeld && pidftop.isSpinning()) {
            pidftop.stop();
        }
        double shootMs = shootTimer.milliseconds();
        boolean gateOpen = shootHeld && shootMs >= GATE_DELAY_MS;                      // 500 ms
        boolean feedIntake = shootHeld && shootMs >= GATE_DELAY_MS + INTAKE_DELAY_MS;  // 700 ms
        robot.gate(gateOpen ? GATE_OPEN : GATE_CLOSED);
        pidftop.update();

        // ---- Intake: set once per loop so the gamepads and the shoot sequence don't fight ----
        if (feedIntake || gamepad2.right_trigger > 0.5 || gamepad1.left_trigger > 0.5) {
            robot.setIntake(1);
        } else if (gamepad2.right_bumper||gamepad1.right_bumper) {
            robot.setIntake(-1);
        } else {
            robot.setIntake(0);
        }



        // ---- Telemetry ----
        telemetry.addData("Tracking", trackingEnabled ? "ON" : "OFF");
        telemetry.addData("Robot X (in)", pose.x());
        telemetry.addData("Robot Y (in)", pose.y());
        telemetry.addData("Target reachable", turret.isTargetReachable());
        telemetry.addData("Distance robot end to hive end (in)", dist);
        telemetry.addData("At Speed", pidftop.isAtSpeed() ? "READY" : "SPINNING UP");
        telemetry.addData("Shooter Offset", velOffset);
        telemetry.addData("servo offset",servoOffset);

        telemetry.addData("Turret offest", tracking_lib.TURRET_ZERO_OFFSET_DEG);
        telemetry.update();
    }
    @Override
    public void stop() {
        robot.stop();
        pidftop.stop();
    }
}