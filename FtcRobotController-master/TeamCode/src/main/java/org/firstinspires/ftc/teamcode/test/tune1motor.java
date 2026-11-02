package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@Config
@TeleOp(name="Flywheel Constant Tuning")
public class tune1motor extends LinearOpMode {

    // PIDF Constants - Tune these in FTC Dashboard
    public static double kP = 0.0005;
    public static double kI = 0.0;
    public static double kD = 0.0001;
    public static double kF = 0.004;
    public static double targetVelocity = 2500; // Ticks per second

    private Motor flywheelMotor;
    private PIDFController controller;
    private VoltageSensor batteryVoltageSensor;

    @Override
    public void runOpMode() throws InterruptedException {
        // Link Telemetry to both Driver Station and Web Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Initialize Motor (Name must match your Configuration)
        // 28 ticks per rev is standard for REV HD Hex / UltraPlanetary
        flywheelMotor = new Motor(hardwareMap, "shtT", 28, 6000);

        // Use RawPower because we are calculating the PID manually in the loop
        flywheelMotor.setRunMode(Motor.RunMode.RawPower);
        flywheelMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);

        // Initialize Voltage Sensor for compensation
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Initialize the PIDF Controller
        controller = new PIDFController(kP, kI, kD, kF);

        telemetry.addLine("Ready! Check Dashboard at http://192.168.43.1:8080");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Live update constants from Dashboard
            controller.setPIDF(kP, kI, kD, kF);

            // Get current speed from encoder
            double currentVelocity = flywheelMotor.getCorrectedVelocity();

            double motorOutput;

            // Safety: If B is pressed, emergency stop. Otherwise, run the loop.
            if (gamepad1.b) {
                motorOutput = 0;
                controller.reset();
            } else {
                // Calculate PIDF power requirement
                motorOutput = controller.calculate(currentVelocity, targetVelocity);

                // Voltage Compensation: Keeps speed consistent as battery drains
                double currentVoltage = batteryVoltageSensor.getVoltage();
                motorOutput *= (12.0 / currentVoltage);

                // Range Clipping: Flywheels should only spin forward (0.0 to 1.0)
                motorOutput = Math.max(0, Math.min(1.0, motorOutput));
            }

            // Apply power to the motor
            flywheelMotor.set(motorOutput);

            // Data for the Dashboard Graph
            telemetry.addData("01 - Target Velocity", targetVelocity);
            telemetry.addData("02 - Measured Velocity", currentVelocity);
            telemetry.addData("03 - Motor Power", motorOutput);
            telemetry.addData("04 - Error", targetVelocity - currentVelocity);
            telemetry.addData("05 - Battery Voltage", batteryVoltageSensor.getVoltage());
            telemetry.update();
        }
    }
}