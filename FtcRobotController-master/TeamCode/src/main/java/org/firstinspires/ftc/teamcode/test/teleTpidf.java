package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class teleTpidf extends OpMode {

    private Pidfone pidftop;


    public static boolean lastRightBumper = true;

    @Override
    public void init() {
        pidftop = new Pidfone(hardwareMap);
        pidftop.setTarget(org.firstinspires.ftc.teamcode.test.Pidfone.TARGET_VEL);


        telemetry.addLine("Ready — press START");
        telemetry.update();
    }

    @Override
    public void loop() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Toggle shooter
        boolean rb = gamepad1.right_bumper;
        if (rb && !lastRightBumper) {
            pidftop.toggle();
        }
        lastRightBumper = rb;
        // Manual tuning
        if (gamepad1.dpad_up) org.firstinspires.ftc.teamcode.test.Pidfone.TARGET_VEL += 50;
        if (gamepad1.dpad_down) org.firstinspires.ftc.teamcode.test.Pidfone.TARGET_VEL -= 50;
        pidftop.update();
        telemetry.addLine("──── Shooter ────");
        telemetry.addData("State", pidftop.isSpinning() ? "RUNNING" : "STOPPED");
        telemetry.addData("At Speed", pidftop.isAtSpeed() ? "READY ✓" : "SPINNING UP");
        telemetry.addData("Recovering", pidftop.isRecovering() ? "YES" : "NO");
        telemetry.addLine("──── Velocity ────");
        telemetry.addData("Left", "%.0f", pidftop.getTopVel());
        telemetry.addData("Target", "%.0f", org.firstinspires.ftc.teamcode.test.Pidfone.TARGET_VEL);
        telemetry.update();
    }

    @Override
    public void stop() {
        pidftop.stop();
    }
}