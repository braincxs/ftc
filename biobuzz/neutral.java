package org.firstinspires.ftc.teamcode.biobuzz;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@Config
@TeleOp
public class neutral extends OpMode {
    private neutral_lib robot = new neutral_lib();

    boolean lastA = false;


    @Override
    public void init() {
        // Setup MultipleTelemetry (Dashboard + Driver Station)
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot.init(hardwareMap, telemetry);
    }

    @Override
    public void start() {
        robot.start();
    }

    @Override
    public void loop() {

        // PRESS A TO SWITCH BETWEEN MANUAL AND LIMELIGHT TRACKING

        if (gamepad1.b){
            robot.setIntake(1);
        } else if (gamepad1.x) {
            robot.setIntake(-1);
        }else {
            robot.setIntake(0);
        }


        //robot.drive(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        //// ^ THIS IS ROBOT ORIENTATED DRIVE CODE
        //// USE ROBOT ORIENTATED FOR EMERGENCY ONLY


        if (gamepad1.b) {
            robot.setImu();
        }
        // RESET THE ORIENTATION OF THE DRIVE FIELD RELATIVE OF THE ROBOT
        ////For servo

        telemetry.addData("forward", gamepad1.left_stick_x);
        telemetry.addData("strafe", gamepad1.left_stick_y);
        telemetry.addData("rotate", gamepad1.right_stick_x);

        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
