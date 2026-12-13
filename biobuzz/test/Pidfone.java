package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class Pidfone {

    // ── Tunable (flywheel) ──────────────────────────────────────────────────
    public static double TARGET_VEL = 1600; // ticks/sec

    public static double kP = 0.007;
    public static double kI = 0.0006;
    public static double kD = 0.001;
    public static double kF = 0.0004;

    public static double VEL_TOLERANCE      = 50;
    public static double AT_SPEED_DEBOUNCE  = 0.08;

    public static double RECOVERY_THRESHOLD = 50;
    public static double RECOVERY_BOOST     = 400;

    public static double ALPHA              = 0.25;

    // ── Tunable (servo) ─────────────────────────────────────────────────────
    // SERVO_POS is the single source of truth: editing it in FTC Dashboard
    // and calling setServoPosition()/turn() both end up here.
    public static double SERVO_POS  = 0;     // 0.0 - 1.0
    public static double SERVO_MIN  = 0.0;   // lower travel limit
    public static double SERVO_MAX  = 0.2;   // upper travel limit (max for turn())


    // ── Motor Loop ──────────────────────────────────────────────────────────
    private static class MotorLoop {

        DcMotorEx motor;
        PIDFController controller;

        double filteredVel = 0;
        boolean recovering = false;

        MotorLoop(DcMotorEx m, DcMotorSimple.Direction dir) {
            motor = m;
            motor.setDirection(dir);
            motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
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
    private Servo servo;

    private ElapsedTime timer = new ElapsedTime();

    private boolean spinning = false;
    private boolean atSpeedStable = false;

    // Last position actually sent to the servo (NaN = nothing sent yet),
    // so we only write to the hardware when the value changes.
    private double lastServoPos = Double.NaN;

    // ── Constructor ─────────────────────────────────────────────────────────
    public Pidfone(HardwareMap hardwareMap) {

        top = new MotorLoop(
                hardwareMap.get(DcMotorEx.class, "sht"),
                DcMotorSimple.Direction.REVERSE
        );

        servo = hardwareMap.get(Servo.class, "sservo");
        servo.setDirection(Servo.Direction.FORWARD);
        applyServo(); // move to SERVO_POS right away
    }

    // ── Loop ────────────────────────────────────────────────────────────────
    public void update() {

        // Servo is applied even when the flywheel is off, so you can aim first
        applyServo();

        if (!spinning) return;

        top.update(TARGET_VEL);

        if (!top.atSpeed(TARGET_VEL)) {
            timer.reset();
            atSpeedStable = false;
        } else if (timer.seconds() > AT_SPEED_DEBOUNCE) {
            atSpeedStable = true;
        }
    }

    // ── Servo control ───────────────────────────────────────────────────────

    /**
     * Move the servo to a position. The value is a fraction of the servo's
     * travel (0.0 - 1.0, NOT degrees) and is clipped to SERVO_MIN..SERVO_MAX
     * (0.0 - 0.2), so anything above 0.2 becomes 0.2.
     * Moves immediately, no need to wait for update().
     */
    public void turn(double angle) {
        setServoPosition(angle);
        applyServo();
    }

    /** Set an absolute position (clamped to SERVO_MIN..SERVO_MAX). Applied on the next update(). */
    public void setServoPosition(double pos) {
        SERVO_POS = clampServo(pos);
    }

    public double getServoPosition() {
        return SERVO_POS;
    }

    private double clampServo(double pos) {
        return Math.max(SERVO_MIN, Math.min(SERVO_MAX, pos));
    }

    private void applyServo() {
        // Also catches edits made in FTC Dashboard that are out of range
        SERVO_POS = clampServo(SERVO_POS);

        if (Double.isNaN(lastServoPos) || SERVO_POS != lastServoPos) {
            servo.setPosition(SERVO_POS);
            lastServoPos = SERVO_POS;
        }
    }

    // ── Flywheel control ────────────────────────────────────────────────────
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