package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * SHOOTER FUSION TELEOP  (file 2 of 2: all the loops, iterative OpMode)
 *
 * The FTC SDK calls these for you:
 *   init()       once when you press INIT
 *   init_loop()  repeatedly after INIT, until you press PLAY
 *   start()      once when you press PLAY
 *   loop()       repeatedly after PLAY, until you press STOP
 *   stop()       once when you press STOP
 *
 * Gamepad 1 controls
 *   A ............ shooter ON / OFF
 *   B ............ fusion ON (bang-bang + PIDF) / OFF (PIDF only, for tuning)
 *   D-pad UP/DOWN  target RPM +100 / -100
 *   D-pad LEFT/RIGHT  select tuning parameter (kP, kI, kD, kF, thresholds)
 *   Right bumper . increase selected parameter
 *   Left bumper .. decrease selected parameter
 *   X ............ cycle tuning step size (x0.1, x1, x10)
 *
 * Values changed with the gamepad are NOT saved. When you are happy, copy the numbers shown in
 * telemetry into the "TUNABLE VALUES" section of ShooterController.java.
 *
 * Note: in an iterative OpMode the SDK calls telemetry.update() for you after every loop.
 */
@TeleOp(name = "Shooter Fusion Tuner", group = "Shooter")
public class fusionController extends OpMode {

    private static final double START_TARGET_RPM = 1800.0;
    private static final double TARGET_STEP_RPM = 100.0;
    private static final double[] STEP_MULTIPLIERS = {0.1, 1.0, 10.0};

    private fusionController_lib shooter;

    private int selectedParam = 0;
    private int stepIndex = 1;

    // previous button states (for "just pressed" detection between loop() calls)
    private boolean prevA = false, prevB = false, prevX = false;
    private boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;
    private boolean prevLB = false, prevRB = false;

    // =================================================================
    //  INIT (runs once when INIT is pressed)
    // =================================================================
    @Override
    public void init() {
        shooter = new fusionController_lib();
        shooter.init(hardwareMap);
        shooter.setTargetRpm(START_TARGET_RPM);

        telemetry.addLine("Shooter fusion tuner initialized.");
    }

    // =================================================================
    //  INIT LOOP (repeats before PLAY): reads RPM, shooter stays off
    // =================================================================
    @Override
    public void init_loop() {
        shooter.update();

        telemetry.addLine("Shooter fusion tuner ready. Press PLAY.");
        telemetry.addData("Current RPM", "%.0f", shooter.getCurrentRpm());
        telemetry.addData("Battery", "%.2f V", shooter.getBatteryVoltage());
        telemetry.addLine("A on/off | B fusion on/off | DPad U/D target | DPad L/R select");
        telemetry.addLine("RB/LB change value | X step size");
    }

    // =================================================================
    //  START (runs once when PLAY is pressed)
    // =================================================================
    @Override
    public void start() {
        // Ignore any buttons already held down when PLAY was pressed
        prevA = gamepad1.a;
        prevB = gamepad1.b;
        prevX = gamepad1.x;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
        prevLeft = gamepad1.dpad_left;
        prevRight = gamepad1.dpad_right;
        prevLB = gamepad1.left_bumper;
        prevRB = gamepad1.right_bumper;
    }

    // =================================================================
    //  MAIN LOOP (repeats after PLAY)
    // =================================================================
    @Override
    public void loop() {

        // ---- Buttons ----
        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean x = gamepad1.x;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean lb = gamepad1.left_bumper;
        boolean rb = gamepad1.right_bumper;

        if (a && !prevA) {
            shooter.setEnabled(!shooter.isEnabled());
        }
        if (b && !prevB) {
            shooter.setFusionEnabled(!shooter.isFusionEnabled());
        }
        if (x && !prevX) {
            stepIndex = (stepIndex + 1) % STEP_MULTIPLIERS.length;
        }

        if (up && !prevUp) {
            shooter.setTargetRpm(shooter.getTargetRpm() + TARGET_STEP_RPM);
        }
        if (down && !prevDown) {
            shooter.setTargetRpm(shooter.getTargetRpm() - TARGET_STEP_RPM);
        }

        if (right && !prevRight) {
            selectedParam = (selectedParam + 1) % fusionController_lib.PARAM_COUNT;
        }
        if (left && !prevLeft) {
            selectedParam = (selectedParam + fusionController_lib.PARAM_COUNT - 1)
                    % fusionController_lib.PARAM_COUNT;
        }

        if (rb && !prevRB) {
            shooter.adjustParam(selectedParam, +1, STEP_MULTIPLIERS[stepIndex]);
        }
        if (lb && !prevLB) {
            shooter.adjustParam(selectedParam, -1, STEP_MULTIPLIERS[stepIndex]);
        }

        prevA = a; prevB = b; prevX = x;
        prevUp = up; prevDown = down; prevLeft = left; prevRight = right;
        prevLB = lb; prevRB = rb;

        // ---- Controller update (runs every loop) ----
        shooter.update();

        // ---- Telemetry ----
        telemetry.addLine("=== SHOOTER FUSION ===");
        telemetry.addData("Shooter", shooter.isEnabled() ? "ON" : "OFF");
        telemetry.addData("Fusion", shooter.isFusionEnabled()
                ? "ON (bang-bang + PIDF)" : "OFF (PIDF only)");
        telemetry.addData("Active controller", shooter.getMode());
        telemetry.addData("Target RPM", "%.0f", shooter.getTargetRpm());
        telemetry.addData("Current RPM", "%.0f", shooter.getCurrentRpm());
        telemetry.addData("Error RPM", "%.0f", shooter.getError());
        telemetry.addData("Power", "%.3f", shooter.getOutputPower());
        telemetry.addData("Battery", "%.2f V", shooter.getBatteryVoltage());
        telemetry.addData("READY TO SHOOT", shooter.isReady() ? "YES" : "no");

        telemetry.addLine("--- Tuning (RB/LB change, X step, DPad L/R select) ---");
        for (int i = 0; i < fusionController_lib.PARAM_COUNT; i++) {
            String marker = (i == selectedParam) ? ">> " : "   ";
            String format = (i < 4) ? "%.7f" : "%.0f";
            telemetry.addData(marker + shooter.getParamName(i), format, shooter.getParam(i));
        }
        telemetry.addData("Step multiplier", "x%.1f", STEP_MULTIPLIERS[stepIndex]);
    }

    // =================================================================
    //  STOP (runs once when STOP is pressed)
    // =================================================================
    @Override
    public void stop() {
        shooter.stop();
    }
}