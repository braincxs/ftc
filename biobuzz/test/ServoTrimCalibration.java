package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Lines up the two turret servos so the same position command gives the same angle on both.
 *
 * Do this with BOTH servos OFF the turret gear. Tape a pointer on each horn so you can see
 * which way it points.
 *
 * Gamepad 1:
 *   A = position 0.0     B = position 0.5     Y = position 1.0   (both servos get the same position)
 *   X = choose which servo's trim you are editing (LEFT / RIGHT)
 *   D-pad up / down    = selected trim +1 / -1 us
 *   D-pad right / left = selected trim +10 / -10 us
 *   Left bumper        = reset the selected trim to 0
 *
 * Part 1 - find where each servo really starts and stops moving (no protractor needed):
 *   1. Select a servo with X and press A (position 0.0). The telemetry shows the pulse sent.
 *   2. Raise that servo's trim with the D-pad until the horn JUST starts to move.
 *      Write down the "pulse sent" number. That is the real low end of the servo.
 *   3. Press Y (position 1.0) and lower the trim until the horn JUST starts to move.
 *      Write down the pulse. That is the real high end.
 *   4. Reset the trim (left bumper) and repeat for the other servo.
 *   Real sweep of a servo = (high end - low end) x 0.15 deg.
 *
 * Part 2 - line the two servos up:
 *   5. Press B. Change one servo's trim until both pointers face the same way.
 *   6. Copy LEFT_TRIM_US and RIGHT_TRIM_US from the telemetry into tracking_lib.java.
 */
@TeleOp(name = "Servo Trim Calibration", group = "Turret")
public class ServoTrimCalibration extends LinearOpMode {

    private static final String SERVO_LEFT_NAME  = "sl";
    private static final String SERVO_RIGHT_NAME = "sr";
    private static final double PWM_MIN_US = 500;
    private static final double PWM_MAX_US = 2500;
    private static final double DEG_PER_US = 0.15;
    private static final String[] SERVO_NAMES = {"LEFT", "RIGHT"};

    @Override
    public void runOpMode() {
        ServoImplEx left  = hardwareMap.get(ServoImplEx.class, SERVO_LEFT_NAME);
        ServoImplEx right = hardwareMap.get(ServoImplEx.class, SERVO_RIGHT_NAME);

        PwmControl.PwmRange range = new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US);
        left.setPwmRange(range);
        right.setPwmRange(range);

        double position = 0.5;
        double[] trimUs = {0, 0};   // [0] = left, [1] = right
        int selected = 0;

        boolean xWas = false, upWas = false, downWas = false;
        boolean leftWas = false, rightWas = false, bumperWas = false;

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) position = 0.0;
            if (gamepad1.b) position = 0.5;
            if (gamepad1.y) position = 1.0;

            boolean x = gamepad1.x;
            if (x && !xWas) selected = (selected + 1) % SERVO_NAMES.length;
            xWas = x;

            boolean up = gamepad1.dpad_up;
            if (up && !upWas) trimUs[selected] += 1;
            upWas = up;

            boolean down = gamepad1.dpad_down;
            if (down && !downWas) trimUs[selected] -= 1;
            downWas = down;

            boolean r = gamepad1.dpad_right;
            if (r && !rightWas) trimUs[selected] += 10;
            rightWas = r;

            boolean l = gamepad1.dpad_left;
            if (l && !leftWas) trimUs[selected] -= 10;
            leftWas = l;

            boolean bumper = gamepad1.left_bumper;
            if (bumper && !bumperWas) trimUs[selected] = 0;
            bumperWas = bumper;

            double usPerUnit = PWM_MAX_US - PWM_MIN_US;
            double leftPos  = clip(position + trimUs[0] / usPerUnit);
            double rightPos = clip(position + trimUs[1] / usPerUnit);
            left.setPosition(leftPos);
            right.setPosition(rightPos);

            telemetry.addData("Editing trim of", SERVO_NAMES[selected]);
            telemetry.addData("Position sent", position);
            telemetry.addData("LEFT pulse sent (us)", PWM_MIN_US + leftPos * usPerUnit);
            telemetry.addData("RIGHT pulse sent (us)", PWM_MIN_US + rightPos * usPerUnit);
            telemetry.addLine("--- paste into tracking_lib.java ---");
            telemetry.addData("LEFT_TRIM_US", trimUs[0]);
            telemetry.addData("RIGHT_TRIM_US", trimUs[1]);
            telemetry.addData("Angle between servos from trims (deg)", (trimUs[0] - trimUs[1]) * DEG_PER_US);
            telemetry.update();
        }
    }

    private static double clip(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}