package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.arcrobotics.ftclib.hardware.motors.MotorGroup;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Config
@TeleOp(name = "Flywheel PIDF Dashboard", group = "Test")
public class pidf extends CommandOpMode {

    private MotorEx motor1, motor2;
    private MotorGroup flywheel;

    // 🔥 TUNABLE VALUES (edit live in dashboard)
    public static double targetRPM = 4000;

    public static double kP = 0;
    public static double kI = 0.0;
    public static double kD = 0;

    public static double kS = 0;
    public static double kV = 0;

    @Override
    public void initialize() {

        motor1 = new MotorEx(hardwareMap, "shtL");
        motor2 = new MotorEx(hardwareMap, "shtR");

        motor2.setInverted(true);

        flywheel = new MotorGroup(motor1, motor2);

        flywheel.setRunMode(MotorEx.RunMode.VelocityControl);
        flywheel.setZeroPowerBehavior(MotorEx.ZeroPowerBehavior.FLOAT);

        // Combine Driver Station + Dashboard telemetry
        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.addLine("Dashboard Tuning Ready");
        telemetry.update();
    }

    @Override
    public void run() {

        // 🔥 Apply updated PID + FF EVERY LOOP (live tuning)
        flywheel.setVeloCoefficients(kP, kI, kD);
        flywheel.setFeedforwardCoefficients(kS, kV);

        // A = start flywheel

        flywheel.set(targetRPM);


        // B = stop
        if (gamepad1.b) {
            flywheel.stopMotor();
        }

        // Read velocity
        double velocity = flywheel.getVelocity();
        double rpm = (velocity * 60) / 28.0;

        telemetry.addData("Target RPM", targetRPM);
        telemetry.addData("Current RPM", rpm);
        telemetry.addData("Error", targetRPM - rpm);

        if (Math.abs(rpm - targetRPM) < 50) {
            telemetry.addLine("READY TO SHOOT");
        } else {
            telemetry.addLine("SPINNING UP...");
        }

        telemetry.update();
    }
}