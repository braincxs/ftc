package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

@Config
@TeleOp
public class basic_test extends OpMode {
    private basic_testLib robot = new basic_testLib();
    boolean status = false;


    @Override
    public void init() {
        // Setup MultipleTelemetry (Dashboard + Driver Station)
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        robot.init(hardwareMap, telemetry);
    }

    @Override
    public void loop() {


        robot.drive(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        // ^ THIS IS ROBOT ORIENTATED DRIVE CODE
        // USE ROBOT ORIENTATED FOR EMERGENCY ONLY
        if (gamepad1.a) {
            robot.intake(1,status = true);
        } else if (gamepad1.b) {
            robot.intake(-1,status=true);
        }
        {robot.intake(0,status=false);}


        telemetry.addData("forward", gamepad1.left_stick_x);
        telemetry.addData("strafe", gamepad1.left_stick_y);
        telemetry.addData("rotate", gamepad1.right_stick_x);
        telemetry.addData("intake status:", status);

        telemetry.update();
    }

}