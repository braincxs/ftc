package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@Config
@TeleOp
public class template extends OpMode {
    private template_lib robot = new template_lib();
    boolean status = false;


    @Override
    public void init() {
        // Setup MultipleTelemetry (Dashboard + Driver Station)
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        robot.driveFieldRelative(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        // ^ THIS IS FEILD ORIENTATED DRIVE CODE

        //robot.drive(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        //// ^ THIS IS ROBOT ORIENTATED DRIVE CODE
        //// USE ROBOT ORIENTATED FOR EMERGENCY ONLY


        if (gamepad1.b) {
            robot.setImu();
        }
        // RESET THE ORIENTATION OF THE DRIVE FIELD RELATIVE OF THE ROBOT


        if (gamepad1.b) {
            robot.intake(0.5);
        } else if (gamepad1.y) {
            robot.turn(0.1);
        } else {
            robot.turn(0);
            robot.intake(0.0);
        }
        ////For servo

        telemetry.addData("forward", gamepad1.left_stick_x);
        telemetry.addData("strafe", gamepad1.left_stick_y);
        telemetry.addData("rotate", gamepad1.right_stick_x);

        telemetry.update();
    }
}