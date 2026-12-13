package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

/**
 * FUSION SHOOTER CONTROLLER  (file 1 of 2: motor names, variables, functions)
 *
 * How it works:
 *   - If the flywheel is MORE than bangBangEnterRpm away from the target
 *       below target -> bang-bang HIGH (full power, fastest spin-up / recovery after a shot)
 *       above target -> bang-bang LOW  (power cut, flywheel coasts down)
 *   - Once it is back within pidfReturnRpm of the target -> PIDF takes over
 *       FTCLib PIDFController: power = kP*error + kI*integral + kD*derivative + kF*target
 *
 * Units: RPM everywhere. PIDF output is motor power (0..1), so gains are "power per RPM".
 *
 * Usage (see ShooterFusionTeleOp.java):
 *   init(hardwareMap) once, setTargetRpm()/setEnabled() as needed, update() every loop.
 */
@Config   // shows the TUNABLE VALUES below in FTC Dashboard (192.168.43.1:8080/dash -> Configuration)
public class fusionController_lib {

    // =====================================================================
    //  MODES
    // =====================================================================
    public enum Mode { OFF, BANG_BANG_HIGH, BANG_BANG_LOW, PIDF }

    // =====================================================================
    //  MOTOR NAMES (must match the names in your Robot Configuration)
    // =====================================================================
    public static final String SHOOTER_1_NAME = "sht";   // the shooter motor (its encoder gives the RPM)

    public static final DcMotorSimple.Direction SHOOTER_1_DIRECTION = DcMotorSimple.Direction.REVERSE;

    // =====================================================================
    //  MOTOR / ENCODER CONSTANTS
    // =====================================================================
    // Encoder ticks per revolution of whatever you want to read RPM of.
    // goBILDA 5203 6000 RPM (1:1) = 28. If the encoder is on the motor but you gear up/down to the
    // flywheel, multiply: ticks per FLYWHEEL rev = 28 * (motor revs per flywheel rev).
    public static final double TICKS_PER_REV = 28.0;
    public static final double MAX_RPM = 6000.0;             // free speed of the flywheel
    public static final double NOMINAL_VOLTAGE = 12.0;       // battery voltage kF was tuned at

    // =====================================================================
    //  TUNABLE VALUES (edit in code, in FTC Dashboard, or live from the gamepad)
    //
    //  Dashboard can only edit fields that are "public static" and NOT "final",
    //  so keep them that way. Gamepad and Dashboard edit the same values.
    //  Values changed live are lost when the Robot Controller app restarts,
    //  so copy your final numbers back into this section.
    // =====================================================================
    // PIDF gains (output is motor power 0..1, error is in RPM).
    // They are copied into the FTCLib PIDFController every loop, so changing them live
    // (gamepad or FTC Dashboard) takes effect immediately.
    public static double kP = 0;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 1.0 / MAX_RPM;     // ~0.000167: power needed per RPM of target

    // Fusion switching thresholds (RPM)
    public static double bangBangEnterRpm = 100.0;   // PIDF -> bang-bang when |error| is bigger than this
    public static double pidfReturnRpm = 100.0;      // bang-bang -> PIDF when |error| is at or below this
    // (set slightly lower than enter value for hysteresis)

    // Bang-bang output levels
    public static double bangBangHighPower = 1.0;    // used when RPM is too low
    public static double bangBangLowPower = 0.0;     // used when RPM is too high

    // Extras
    public static double integralMaxPower = 0.15;    // max power the I term is allowed to contribute
    public static double rpmFilterAlpha = 0.7;       // 1.0 = raw reading, lower = smoother but laggier
    public static boolean voltageCompensation = true;// scales the kF term by NOMINAL_VOLTAGE / battery
    public static double readyToleranceRpm = 30.0;   // "ready to shoot" window
    public static double readyTimeSec = 0.15;        // must stay inside the window this long

    // Gamepad live-tuning support
    public static final int PARAM_COUNT = 6;
    private static final String[] PARAM_NAMES =
            {"kP", "kI", "kD", "kF", "BangBang enter (RPM)", "PIDF return (RPM)"};
    private static final double[] PARAM_BASE_STEPS =
            {0.0001, 0.00001, 0.00001, 0.000005, 10.0, 10.0};

    // =====================================================================
    //  HARDWARE + STATE
    // =====================================================================
    private DcMotorEx shooter1;
    private VoltageSensor voltageSensor;

    private Mode mode = Mode.OFF;
    private boolean enabled = false;
    private boolean fusionEnabled = true;

    private double targetRpm = 0.0;
    private double currentRpm = 0.0;
    private double error = 0.0;
    private double outputPower = 0.0;
    private double batteryVoltage = NOMINAL_VOLTAGE;

    // FTCLib does the PIDF math and measures its own loop time
    private final PIDFController pidf = new PIDFController(kP, kI, kD, kF);

    private long lastVoltageReadNs = 0;
    private boolean inTolerance = false;
    private long inToleranceSinceNs = 0;

    // =====================================================================
    //  SETUP
    // =====================================================================
    public void init(HardwareMap hardwareMap) {
        // Faster, cached reads of encoders / voltage
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        shooter1 = hardwareMap.get(DcMotorEx.class, SHOOTER_1_NAME);
        shooter1.setDirection(SHOOTER_1_DIRECTION);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // we do our own velocity control
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        batteryVoltage = safeVoltage(voltageSensor.getVoltage());

        stop();
    }

    // =====================================================================
    //  CONTROL API
    // =====================================================================
    /** Spin the shooter up (true) or let it coast to a stop (false). */
    public void setEnabled(boolean on) {
        enabled = on;
        if (!on) {
            applyPower(0.0);
            mode = Mode.OFF;
            outputPower = 0.0;
        }
    }

    public boolean isEnabled() { return enabled; }

    public void setTargetRpm(double rpm) {
        targetRpm = Range.clip(rpm, 0.0, MAX_RPM);
    }

    public double getTargetRpm() { return targetRpm; }

    /** false = pure PIDF (use this to tune kF/kP first), true = bang-bang + PIDF fusion. */
    public void setFusionEnabled(boolean on) { fusionEnabled = on; }

    public boolean isFusionEnabled() { return fusionEnabled; }

    public void stop() {
        enabled = false;
        mode = Mode.OFF;
        outputPower = 0.0;
        resetPid();
        applyPower(0.0);
    }

    // =====================================================================
    //  MAIN UPDATE: call once every loop
    // =====================================================================
    public void update() {
        long now = System.nanoTime();

        refreshVoltage(now);

        // Measure (and lightly filter) flywheel speed
        double rawRpm = ticksPerSecToRpm(shooter1.getVelocity());
        currentRpm = rpmFilterAlpha * rawRpm + (1.0 - rpmFilterAlpha) * currentRpm;
        error = targetRpm - currentRpm;

        // Shooter off -> no power, nothing to control
        if (!enabled || targetRpm <= 0.0) {
            mode = Mode.OFF;
            outputPower = 0.0;
            inTolerance = false;
            resetPid();
            applyPower(0.0);
            return;
        }

        // ---- Choose controller (the fusion part) ----
        Mode nextMode;
        if (!fusionEnabled) {
            nextMode = Mode.PIDF;
        } else {
            // Leave PIDF only when outside the enter window; re-enter only when inside the return window.
            double limit = (mode == Mode.PIDF) ? bangBangEnterRpm : pidfReturnRpm;
            if (Math.abs(error) > limit) {
                nextMode = (error > 0) ? Mode.BANG_BANG_HIGH : Mode.BANG_BANG_LOW;
            } else {
                nextMode = Mode.PIDF;
            }
        }

        // Clean PIDF start every time we hand control back to it (no stale integral / D kick)
        if (nextMode == Mode.PIDF && mode != Mode.PIDF) {
            resetPid();
        }
        mode = nextMode;

        // ---- Compute output ----
        double power;
        switch (mode) {
            case BANG_BANG_HIGH:
                power = bangBangHighPower;
                break;
            case BANG_BANG_LOW:
                power = bangBangLowPower;
                break;
            case PIDF:
            default:
                power = calculatePidf();
                break;
        }

        outputPower = Range.clip(power, 0.0, 1.0);
        applyPower(outputPower);

        // ---- "Ready to shoot" tracking ----
        boolean within = (mode == Mode.PIDF) && Math.abs(error) <= readyToleranceRpm;
        if (within && !inTolerance) {
            inToleranceSinceNs = now;
        }
        inTolerance = within;
    }

    // =====================================================================
    //  PIDF MATH
    // =====================================================================
    private double calculatePidf() {
        // Battery compensation: scale only the feedforward term (kF) with voltage
        double voltageScale = voltageCompensation ? (NOMINAL_VOLTAGE / batteryVoltage) : 1.0;

        // Push the current gains in every loop so live tuning always takes effect
        pidf.setPIDF(kP, kI, kD, kF * voltageScale);

        // Anti-windup. FTCLib's integral is in RPM*seconds and is limited to +/-1.0 by default,
        // which would make a small kI useless, so set the limit from integralMaxPower instead.
        // (kI = 0 -> limit 0, which also keeps the integral from piling up while I is switched off)
        if (kI > 0.0) {
            double maxSum = integralMaxPower / kI;
            pidf.setIntegrationBounds(-maxSum, maxSum);
        } else {
            pidf.setIntegrationBounds(0.0, 0.0);
        }

        // returns kP*error + kI*integral + kD*d(error)/dt + kF*targetRpm
        return pidf.calculate(currentRpm, targetRpm);
    }

    /** Clears the integral and loop timer so PIDF starts fresh (no stale I term or D spike). */
    private void resetPid() {
        pidf.reset();
    }

    // =====================================================================
    //  HELPERS
    // =====================================================================
    private void applyPower(double power) {
        shooter1.setPower(power);
    }

    private static double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / TICKS_PER_REV;
    }

    private void refreshVoltage(long now) {
        if (now - lastVoltageReadNs > 500_000_000L) {   // every 0.5 s is plenty
            batteryVoltage = safeVoltage(voltageSensor.getVoltage());
            lastVoltageReadNs = now;
        }
    }

    private static double safeVoltage(double v) {
        return (v < 6.0) ? NOMINAL_VOLTAGE : v;   // ignore garbage readings
    }

    // =====================================================================
    //  GETTERS (for telemetry)
    // =====================================================================
    public Mode getMode() { return mode; }
    public double getCurrentRpm() { return currentRpm; }
    public double getError() { return error; }
    public double getOutputPower() { return outputPower; }
    public double getBatteryVoltage() { return batteryVoltage; }

    /** True once the flywheel has been inside the PIDF window around the target for readyTimeSec. */
    public boolean isReady() {
        return enabled && inTolerance
                && (System.nanoTime() - inToleranceSinceNs) / 1.0e9 >= readyTimeSec;
    }

    // =====================================================================
    //  LIVE TUNING (used by the gamepad in the OpMode)
    // =====================================================================
    public String getParamName(int index) { return PARAM_NAMES[index]; }

    public double getParam(int index) {
        switch (index) {
            case 0: return kP;
            case 1: return kI;
            case 2: return kD;
            case 3: return kF;
            case 4: return bangBangEnterRpm;
            default: return pidfReturnRpm;
        }
    }

    public void setParam(int index, double value) {
        value = Math.max(0.0, value);
        switch (index) {
            case 0: kP = value; break;
            case 1: kI = value; break;
            case 2: kD = value; break;
            case 3: kF = value; break;
            case 4: bangBangEnterRpm = value; break;
            default: pidfReturnRpm = value; break;
        }
    }

    /** direction = +1 or -1, stepMultiplier scales the parameter's built-in step size. */
    public void adjustParam(int index, int direction, double stepMultiplier) {
        setParam(index, getParam(index) + direction * PARAM_BASE_STEPS[index] * stepMultiplier);
    }
}