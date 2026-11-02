package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Config
@TeleOp
public class opid extends OpMode {
    private DcMotorEx motor,motor2;
    private DcMotor motorint;
    public static double targetVelocity, velocity;
    public static double P,kV,kS;
    @Override
    public void init() {
        //TODO: Set motor name and direction
        motor = hardwareMap.get(DcMotorEx.class, "int2");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor2 = hardwareMap.get(DcMotorEx.class, "shtB");
        motor2.setDirection(DcMotorSimple.Direction.FORWARD);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        motorint = hardwareMap.get(DcMotor.class,"int");

    }

    @Override
    public void loop() {
        velocity = motor.getVelocity();
        telemetry.addData("TargetVel", targetVelocity);
        telemetry.addData("CurrentVel", velocity);
        double error = targetVelocity - velocity;
        double feedback = error * P;
        double feedforward = kV * targetVelocity + kS;
        motor.setPower(feedback + feedforward);
        motor2.setPower(feedback + feedforward);

        if (gamepad1.right_trigger>0.5){
            motorint.setPower(-1);
        }else motorint.setPower(0);
    }
}