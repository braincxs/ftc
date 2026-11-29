package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Full Range Servo Test", group = "Test")
public class servo_test extends OpMode {

    private final servo_lib robot = new servo_lib();

    @Override
    public void init() {
        robot.init(hardwareMap);

        telemetry.addData("Status", "Initialized. Press Play.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Hold A = active position, release = rest position
        if (gamepad1.a) {
            robot.active();
        } else {
            robot.rest();
        }

        telemetry.addData("Servo Left (sl)", robot.getLeftPosition());
        telemetry.addData("Servo Right (sr)", robot.getRightPosition());
        telemetry.update();
    }


}