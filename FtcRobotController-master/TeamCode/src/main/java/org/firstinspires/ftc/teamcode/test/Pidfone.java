package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class Pidfone {

    // ── Tunable ─────────────────────────────────────────────────────────────
    public static double TARGET_VEL= 1000; // ticks/sec

    public static double kP = 0.0002;
    public static double kI = 0;
    public static double kD = 0.00035;
    public static double kF = 0.00042;

    public static double VEL_TOLERANCE      = 60;
    public static double AT_SPEED_DEBOUNCE  = 0.08;

    public static double RECOVERY_THRESHOLD = 100;
    public static double RECOVERY_BOOST     = 400;

    public static double ALPHA              = 0.25;

    // ── Motor Loop ──────────────────────────────────────────────────────────
    private static class MotorLoop {

        DcMotorEx motor;
        PIDFController controller;

        double filteredVel = 0;
        boolean recovering = false;

        MotorLoop(DcMotorEx m, DcMotorSimple.Direction dir) {
            motor = m;
            motor.setDirection(dir);
            motor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

            controller = new PIDFController(kP, kI, kD, kF);
        }

        void update(double target) {

            double rawVel = motor.getVelocity();
            filteredVel = ALPHA * rawVel + (1 - ALPHA) * filteredVel;

            double error = target - filteredVel;

            // Recovery logic
            if (error > RECOVERY_THRESHOLD) recovering = true;
            if (error < VEL_TOLERANCE / 2.0) recovering = false;

            double targetVel = recovering ? target + RECOVERY_BOOST : target;

            controller.setPIDF(kP, kI, kD, kF);

            double power = controller.calculate(filteredVel, targetVel);

            // Clamp power
            power = Math.max(-1, Math.min(1, power));

            motor.setPower(power);
        }

        boolean atSpeed(double target) {
            return Math.abs(filteredVel - target) < VEL_TOLERANCE;
        }

        void reset() {
            motor.setPower(0);
            filteredVel = 0;
            recovering = false;
            controller.reset();
        }
    }

    // ── Fields ──────────────────────────────────────────────────────────────
    private MotorLoop top;

    private ElapsedTime timer = new ElapsedTime();

    private boolean spinning = false;
    private boolean atSpeedStable = false;

    // ── Constructor ─────────────────────────────────────────────────────────
    public Pidfone(HardwareMap hardwareMap) {

        top = new MotorLoop(
                hardwareMap.get(DcMotorEx.class, "sht"),
                DcMotorSimple.Direction.REVERSE
        );

    }

    // ── Loop ────────────────────────────────────────────────────────────────
    public void update() {

        if (!spinning) return;

        top.update(TARGET_VEL);

        if (!top.atSpeed(TARGET_VEL)) {
            timer.reset();
            atSpeedStable = false;
        } else if (timer.seconds() > AT_SPEED_DEBOUNCE) {
            atSpeedStable = true;
        }
    }

    // ── Control ─────────────────────────────────────────────────────────────
    public void start() {
        spinning = true;
        timer.reset();
        atSpeedStable = false;
    }

    public void stop() {
        spinning = false;
        atSpeedStable = false;
        top.reset();
    }

    public void toggle() {
        if (spinning) stop();
        else start();
    }

    public void setTarget(double vel) {
        TARGET_VEL = vel;
        timer.reset();
        atSpeedStable = false;
    }

    // ── Telemetry ───────────────────────────────────────────────────────────
    public boolean isAtSpeed() { return spinning && atSpeedStable; }
    public boolean isRecovering() { return top.recovering; }
    public double getTopVel() { return top.filteredVel; }
    public boolean isSpinning() { return spinning; }
}