package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Moves the turret servos to raw positions 0, 0.5 and 1 so you can measure how far they
 * really turn. Take the servos OFF the turret gear first so nothing else limits them.
 *
 * Gamepad 1:  A = position 0.0   B = position 0.5   Y = position 1.0
 *             X = which servo moves (BOTH / LEFT / RIGHT)
 *             Right bumper = switch between the 500-2500 us range and the SDK default 600-2400 us
 *
 * Expected sweep from 0.0 to 1.0: 500-2500 us -> 300 deg, 600-2400 us -> 270 deg
 * (the goBILDA 25-2 travels 0.15 deg per us).
 *
 * Tip: stick a piece of tape on the horn, mark where it points at 0.0 and at 1.0,
 * then measure the angle between the two marks.
 */
@TeleOp(name = "Servo Range Test", group = "Turret")
public class ServoRangeTest extends LinearOpMode {

    private static final String SERVO_LEFT_NAME  = "sl";
    private static final String SERVO_RIGHT_NAME = "sr";
    private static final double DEG_PER_US = 0.15;
    private static final String[] WHICH_NAMES = {"BOTH", "LEFT", "RIGHT"};

    @Override
    public void runOpMode() {
        ServoImplEx left  = hardwareMap.get(ServoImplEx.class, SERVO_LEFT_NAME);
        ServoImplEx right = hardwareMap.get(ServoImplEx.class, SERVO_RIGHT_NAME);

        boolean wide = true;          // true = 500-2500 us, false = 600-2400 us
        int which = 0;                // 0 = both, 1 = left, 2 = right
        double position = 0.5;
        boolean xWasDown = false;
        boolean bumperWasDown = false;

        applyRange(left, right, wide);

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) position = 0.0;
            if (gamepad1.b) position = 0.5;
            if (gamepad1.y) position = 1.0;

            boolean xDown = gamepad1.x;
            if (xDown && !xWasDown) which = (which + 1) % WHICH_NAMES.length;
            xWasDown = xDown;

            boolean bumperDown = gamepad1.right_bumper;
            if (bumperDown && !bumperWasDown) {
                wide = !wide;
                applyRange(left, right, wide);
            }
            bumperWasDown = bumperDown;

            if (which == 0 || which == 1) left.setPosition(position);
            if (which == 0 || which == 2) right.setPosition(position);

            double lo = wide ? 500 : 600;
            double hi = wide ? 2500 : 2400;
            telemetry.addData("Servo moving", WHICH_NAMES[which]);
            telemetry.addData("Pulse range (us)", lo + " - " + hi);
            telemetry.addData("Position sent", position);
            telemetry.addData("Expected sweep 0 to 1 (deg)", (hi - lo) * DEG_PER_US);
            telemetry.update();
        }
    }

    private static void applyRange(ServoImplEx left, ServoImplEx right, boolean wide) {
        PwmControl.PwmRange range = wide
                ? new PwmControl.PwmRange(500, 2500)
                : new PwmControl.PwmRange(600, 3000);
        left.setPwmRange(range);
        right.setPwmRange(range);
    }
}