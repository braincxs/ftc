package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp
public class gate extends LinearOpMode {
    @Override
    public void runOpMode() {
        Servo gate = hardwareMap.get(Servo.class, "gate");
        gate.setDirection(Servo.Direction.FORWARD);
        double pos = 0.5;
        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.dpadLeftWasPressed())   pos += 0.005;//0.35; 0.18
            if (gamepad1.dpadRightWasPressed()) pos -= 0.005;
            pos = Range.clip(pos, 0, 1);
            gate.setPosition(pos);
            telemetry.addData("gate pos", "%.3f", pos);
            telemetry.update();
        }
    }
}