package org.firstinspires.ftc.teamcode.decode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.arcrobotics.ftclib.controller.PIDController;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Config
public class decodeAutoalignment {

    private IMU imu;
    private PIDController pid;

    private double targetHeading = 0;
    private boolean enabled = false;

    // PID (TUNE THESE)
    public static double kP = 0.01;
    public static double kI = 0.0;
    public static double kD = 0.001;

    public decodeAutoalignment(HardwareMap hardwareMap) {

        // IMU INIT HERE (moved inside)
        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));

        pid = new PIDController(kP, kI, kD);
    }

    // ---------------- TARGET ----------------
    public void setTarget(double angle) {
        targetHeading = angle;
        enabled = true;
    }


    public void disable() {
        enabled = false;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public double getTarget() {
        return targetHeading;
    }

    // ---------------- MAIN UPDATE ----------------
    public double update() {

        double heading = getHeading();

        if (!enabled) return 0;

        double error = normalizeAngle(targetHeading - heading);

        pid.setPID(kP, kI, kD);
        double output = pid.calculate(error, 0);

        // deadband
        if (Math.abs(error) < 2) {
            return 0;
        }

        return output;
    }

    // ---------------- HEADING ----------------
    public double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    // ---------------- UTIL ----------------
    private double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }
}