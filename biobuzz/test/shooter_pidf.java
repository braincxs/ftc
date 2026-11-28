package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.neutral_lib;
import org.firstinspires.ftc.teamcode.biobuzz.test.Pidfone;

@Config
@TeleOp
public class shooter_pidf extends OpMode {

    private Pidfone pidftop;
    public static boolean status = true;
    public static double servo_abjust;

    private boolean wasRunning = false;
    private boolean lastA, lastUp, lastDown;
    private neutral_lib robot = new neutral_lib();

    private final tracking_lib turret = new tracking_lib();


    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        pidftop = new Pidfone(hardwareMap);
        telemetry.addLine("Ready — press START");
        robot.init(hardwareMap, telemetry);
        telemetry.update();
    }

    @Override
    public void loop() {
        // A toggles the flywheel; "status" can also be flipped from Dashboard
        if (gamepad1.a && !lastA) status = !status;
        lastA = gamepad1.a;
        // Only call start()/stop() when the state actually changes
        if (status != wasRunning) {
            if (status) pidftop.start(); else pidftop.stop();
            wasRunning = status;
        }
        pidftop.turn(servo_abjust);
        if (gamepad1.dpadRightWasPressed()){
            servo_abjust += 0.01;
        } else if (gamepad1.dpadLeftWasPressed()) {
            servo_abjust -= 0.01;
        }
// delete this line:
// pidftop.setTarget(Pidfone.TARGET_VEL);

        if (gamepad1.dpad_up && !lastUp)     pidftop.setTarget(Pidfone.TARGET_VEL + 50);
        if (gamepad1.dpad_down && !lastDown) pidftop.setTarget(Pidfone.TARGET_VEL - 50);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        if (gamepad1.x){
            robot.setIntake(1);
        } else if (gamepad1.y) {
            robot.setIntake(-1);
        }else {
            robot.setIntake(0);
        }

        pidftop.update();

        telemetry.addData("State", pidftop.isSpinning() ? "RUNNING" : "STOPPED");
        telemetry.addData("At Speed", pidftop.isAtSpeed() ? "READY" : "SPINNING UP");
        telemetry.addData("Velocity", "%.0f", pidftop.getTopVel());
        telemetry.addData("Target", "%.0f", Pidfone.TARGET_VEL);
        telemetry.addData("Servo", pidftop.getServoPosition());

        telemetry.update();
        // shooter_pidf.loop()

    }

    @Override
    public void stop() {
        pidftop.stop();
    }
}