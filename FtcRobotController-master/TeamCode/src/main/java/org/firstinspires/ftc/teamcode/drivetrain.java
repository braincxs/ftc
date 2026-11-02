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
public class drivetrain extends OpMode {
    private drivetrain_lib robot = new drivetrain_lib();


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

        if (gamepad1.a) {
           robot.setImu();
       }
       // RESET THE ORIENTATION OF THE DRIVE FIELD RELATIVE OF THE ROBOT

//       if (gamepad1.x){
//           robot.setServo(1);
//       }
//       else if (gamepad1.y){
//           robot.setServo(0.5);
//       }
//       else {
//           robot.setServo(0);
//       }
       ////For servo

       telemetry.addData("forward", gamepad1.left_stick_x);
       telemetry.addData("strafe", gamepad1.left_stick_y);
       telemetry.addData("rotate", gamepad1.right_stick_x);

       telemetry.update();
    }

}