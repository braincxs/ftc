package org.firstinspires.ftc.teamcode.biobuzz.test;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.biobuzz.neutral_lib;
import org.firstinspires.ftc.teamcode.pedro.Constants;


@TeleOp(name = "Red", group = "Turret")
public class tracking extends OpMode {

    // ---- Start pose, in YOUR field X/Y (the same numbers the "Robot X / Robot Y" telemetry shows) ----
    private static final double START_X = 58;
    private static final double START_Y = 9;//reset point hive 1 red 58/133

    // The robot starts facing +Y (into the field). Pedro measures heading from +X, so facing +Y is
    // 90 deg. THIS is what fixes the X/Y swap: with 0 here, Pedro thought "forward" was +X, so
    // driving forward raised X instead of Y. No X/Y swapping is needed anywhere now.
    // Check: drive forward -> Robot Y goes up. Strafe right -> Robot X goes up.
    // If Robot Y goes DOWN when you drive forward, the robot starts facing -Y: use -90.
    private static final double START_HEADING_DEG = 90;
    private static final boolean TRACK_IN_INIT = true;

    // ---- Which point to track, chosen by the robot's Y position ----
    // Robot Y lower than SWITCH_Y  -> track (LOW_TARGET_X, LOW_TARGET_Y)   = (58, 56)
    // Robot Y higher than SWITCH_Y -> track (HIGH_TARGET_X, HIGH_TARGET_Y) = (58, 88)
    // Same X/Y frame as the start pose and the "Robot X / Robot Y" telemetry lines.
    // The shooter distance is measured to whichever point is being tracked. The robot end (where the
    // distance is measured from) is ROBOT_END_FORWARD_IN / ROBOT_END_LEFT_IN in tracking_lib.
    private static final double SWITCH_Y      = 72;
    private static final double LOW_TARGET_X  = 58;
    private static final double LOW_TARGET_Y  = 56;
    private static final double HIGH_TARGET_X = 58;
    private static final double HIGH_TARGET_Y = 88;

    private static final double GATE_DELAY_MS   = 500;
    private static final double INTAKE_DELAY_MS = 1200;
    // Gate servo positions (0..1). If the gate opens/closes the wrong way, swap them or tune them.
    private static final double GATE_OPEN   = 0;
    private static final double GATE_CLOSED = 0.5;

    private final ElapsedTime shootTimer = new ElapsedTime();

    private Follower follower;

    private final tracking_lib turret = new tracking_lib();

    // X and Y go in the normal order. The 90 deg heading above is what lines Pedro up with the field.
    private final Pose startPose = new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));

    private boolean trackingEnabled = true;
    private neutral_lib robot = new neutral_lib();
    private boolean aWasDown = false;

    // ---- Targets ----
    // Index of each target in the turret's list (filled in init()).
    private int lowTarget, highTarget;
    // true  = the code picks the target from the robot's Y (rule in loop()).
    // false = the driver picks it with gamepad 2 d-pad up/down.
    private boolean autoTarget = true;

    private Pidfone pidftop;
    public static boolean status = true;

    private boolean wasRunning = false;

    private double cal_servo, cal_sht;
    private double servoOffset = 0, velOffset = 1000;
    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap, telemetry);
        pidftop = new Pidfone(hardwareMap);

        turret.init(hardwareMap);

        // ---- Points the turret can track: name, X, Y ----
        lowTarget  = turret.addTarget("Low-Y target",  LOW_TARGET_X,  LOW_TARGET_Y);   // (58, 56)
        highTarget = turret.addTarget("High-Y target", HIGH_TARGET_X, HIGH_TARGET_Y);  // (58, 88)

        // Start on the target that matches the start pose.
        turret.selectTarget(startPose.y() > SWITCH_Y ? highTarget : lowTarget);

        telemetry.addLine("Ready. Gamepad 2: A = tracking on/off, B = reset pose to the start pose,");
        telemetry.addLine("X = auto/manual target, d-pad up/down = next/previous target,");
        telemetry.addLine("d-pad right/left = turret zero offset +5 / -5 deg.");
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
                String.format("%.1f, %.1f, %.1f", startPose.x(), startPose.y(), START_HEADING_DEG));
        telemetry.addData("Localizer pose (x, y, deg)",
                String.format("%.1f, %.1f, %.1f", live.x(), live.y(), Math.toDegrees(live.heading())));
        telemetry.addData("Tracking target", turret.getTargetName());
        telemetry.addData("Target X, Y (in)",
                String.format("%.1f, %.1f", turret.getTargetX(), turret.getTargetY()));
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

        // ---- Pick the target BEFORE aiming, so the turret uses it this same loop ----
        // Gamepad 2: X = switch auto/manual, d-pad up/down = next/previous target (goes to manual).
        if (gamepad2.xWasPressed()) autoTarget = !autoTarget;
        if (gamepad2.dpadUpWasPressed())   { autoTarget = false; turret.nextTarget(); }
        if (gamepad2.dpadDownWasPressed()) { autoTarget = false; turret.previousTarget(); }
        if (autoTarget) {
            // Robot Y higher than 72 -> (58, 88), otherwise -> (58, 56)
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


        //Shooter
        // Distance from the robot end (ROBOT_END_* in tracking_lib) to the selected target.
        double dist = Math.max(turret.getDistanceRobotEndToHiveEnd(pose), 1); // avoids log(0)
        Pidfone.TARGET_VEL = 0.000155305 * dist * dist * dist
                - 0.0686419 * dist * dist
                + 8.47187 * dist
                + 1229.73052;
        cal_servo          = -0.00000236917 * dist * dist * dist
                + 0.000334967 * dist * dist
                - 0.0177421 * dist
                + 0.411754;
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
        boolean gateOpen = shootHeld && shootMs >= GATE_DELAY_MS;
        boolean feedIntake = shootHeld && shootMs >= GATE_DELAY_MS + INTAKE_DELAY_MS;
        if (gateOpen || gamepad1.y) {
            robot.gate(GATE_OPEN);
        } else {
            robot.gate(GATE_CLOSED);
        }
        pidftop.update();

        // ---- Intake: set once per loop so the gamepads and the shoot sequence don't fight ----
        if (feedIntake || gamepad2.right_trigger > 0.5 || gamepad1.left_trigger > 0.5) {
            robot.setIntake(1);
        } else if (gamepad2.right_bumper||gamepad1.right_bumper) {
            robot.setIntake(-1);
        } else {
            robot.setIntake(0);
        }

        if (gamepad2.dpadRightWasPressed()){
            tracking_lib.TURRET_ZERO_OFFSET_DEG += 5;
        } else if (gamepad2.dpadLeftWasPressed()) {
            tracking_lib.TURRET_ZERO_OFFSET_DEG -= 5;
        }


        // ---- Telemetry ----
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
        telemetry.addData("At Speed", pidftop.isAtSpeed() ? "READY" : "SPINNING UP");
        telemetry.addData("Shooter Offset", velOffset);
        telemetry.addData("shooter vel",pidftop.getTopVel());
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