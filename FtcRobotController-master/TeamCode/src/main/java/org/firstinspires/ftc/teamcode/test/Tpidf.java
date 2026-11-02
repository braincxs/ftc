package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.arcrobotics.ftclib.controller.PIDFController;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;

@Config
@TeleOp
public class Tpidf extends LinearOpMode {

    private DcMotorEx flywheel;
    private PIDFController controller;

    // 🔧 LIVE tunable values (edit in dashboard)
    public static double kP = 0.0005;
    public static double kI = 0.0;
    public static double kD = 0.00025;
    public static double kF = 0.0004095;

    public static double targetVelocity = 1900;

    @Override
    public void runOpMode() {

        flywheel = hardwareMap.get(DcMotorEx.class, "shtT");

        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        controller = new PIDFController(kP, kI, kD, kF);

        // 📡 Send telemetry to both Driver Hub + Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();

        while (opModeIsActive()) {

            // Update PIDF live from dashboard
            controller.setPIDF(kP, kI, kD, kF);

            double currentVelocity = flywheel.getVelocity();

            double power = controller.calculate(currentVelocity, targetVelocity);

            // Clamp power (important)
            power = Math.max(-1, Math.min(1, power));

            flywheel.setPower(power);

            telemetry.addData("Target Velocity", targetVelocity);
            telemetry.addData("Current Velocity", currentVelocity);
            telemetry.addData("Power", power);
            telemetry.update();
        }
    }
}