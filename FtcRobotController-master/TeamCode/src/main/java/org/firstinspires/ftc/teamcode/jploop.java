package org.firstinspires.ftc.teamcode;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.jplib;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

@Config
@TeleOp
public class jploop extends OpMode {
    private jplib robot = new jplib();
    double rpm=1500;
    public static double open=0;
    double up = 0;;//change
    double forwardCmd;
    double strafeCmd;
    double rotateCmd;
    private ElapsedTime holdTimer = new ElapsedTime();
    private boolean wasPressed = false;
    @Override
    public void init() {
        robot.init(hardwareMap, telemetry);
        telemetry.addLine("Ready");
        telemetry.update();
    }


    @Override
    public void loop() {
        forwardCmd = gamepad1.left_stick_y;
        strafeCmd  =  gamepad1.left_stick_x;
        rotateCmd  =  -gamepad1.right_stick_x;


        robot.drive(forwardCmd, strafeCmd, rotateCmd);
        if (gamepad1.right_trigger>0.5) {

            // Detect the exact frame button 'A' was first pressed
            if (!wasPressed) {
                wasPressed = true;
                holdTimer.reset(); // Reset timer to 0s right as press begins
            }

            // 1. Motor 1 runs immediately when 'A' is held
            robot.gate(open);

            // 2. Motor 2 turns on only after 'A' has been held for 2.0 seconds
            if (holdTimer.milliseconds() >= 500) {
                robot.setIntake(1);
            } else {
                robot.setIntake(0);
            }

        } else if (gamepad1.y) {
            robot.setIntake(1);
        } else {
            // 3. When button 'A' is RELEASED (or not pressed):
            robot.gate(0.35);
            robot.setIntake(0);
            wasPressed = false;   // Reset button state tracker
        }

        // ----------------------------
        // INTAKE / SHOOTER
        // ----------------------------
        robot.up(up);

        if (gamepad1.left_trigger > 0.5) {
            robot.setShooterT(rpm);
        } else {
            robot.setShooterT(0);
        }
        if (gamepad1.a){
            robot.kick(0.66);
        }else {robot.kick(0.43);}
        // ----------------------------
        // IMU RESET
        // ----------------------------
        up = Range.clip(up, 0.0, 0.7);
        if (gamepad1.dpadRightWasPressed()){
            up-=0.1;
        }
        if (gamepad1.dpadLeftWasPressed()){
            up+=0.1;
        }
        if (gamepad1.dpadDownWasPressed()){
            rpm-=100;
        }
        if (gamepad1.dpadUpWasPressed()){
            rpm+=100;
        }
        if (gamepad1.left_stick_button){
            rpm=1200;
            up = 0.3;
        } else if (gamepad1.right_stick_button) {
            rpm=1600;
            up=0.7;
        }

        // ----------------------------
        // TELEMETRY
        telemetry.addData("hood",robot.up.getPosition());
        telemetry.addData("rpm",rpm);
        telemetry.update();
    }

}



