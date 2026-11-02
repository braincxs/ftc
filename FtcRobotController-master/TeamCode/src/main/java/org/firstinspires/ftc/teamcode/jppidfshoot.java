package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.test.Shooter;

@TeleOp
public class jppidfshoot extends OpMode {

    private jpshoot2 shooter;

    public static boolean lastRightBumper = true;

    @Override
    public void init() {
        shooter = new jpshoot2(hardwareMap);
        shooter.setTarget(Shooter.TARGET_VEL);

        telemetry.addLine("Ready — press START");
        telemetry.update();
    }

    @Override
    public void loop() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Toggle shooter
        boolean rb = gamepad1.right_bumper;
        if (rb && !lastRightBumper) {
            shooter.toggle();
        }
        lastRightBumper = rb;
        if (gamepad1.a) {shooter.start();
        }else {shooter.stop();}

        // Manual tuning
        if (gamepad1.dpad_up) Shooter.TARGET_VEL += 50;
        if (gamepad1.dpad_down) Shooter.TARGET_VEL -= 50;

        shooter.update();

        telemetry.addLine("──── Shooter ────");
        telemetry.addData("State", shooter.isSpinning() ? "RUNNING" : "STOPPED");
        telemetry.addData("At Speed", shooter.isAtSpeed() ? "READY ✓" : "SPINNING UP");
        telemetry.addData("Recovering", shooter.isRecovering() ? "YES" : "NO");

        telemetry.addLine("──── Velocity ────");
        telemetry.addData("Left", "%.0f", shooter.getLeftVel());
        telemetry.addData("Right", "%.0f", shooter.getRightVel());
        telemetry.addData("Target", "%.0f", Shooter.TARGET_VEL);

        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
    }
}