package org.firstinspires.ftc.teamcode.biobuzz.test;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class vitrox_lib {
    // --- Motor Hardware Declarations ---
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor,intakeMotor,transfer;
    private IMU imu;
    private Servo servo;

    private Telemetry telemetry;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // --- 1. Motor and Sensor Initialization ---
        frontLeftMotor = hwMap.get(DcMotor.class, "fl");
        backLeftMotor = hwMap.get(DcMotor.class, "bl");
        frontRightMotor = hwMap.get(DcMotor.class, "fr");
        backRightMotor = hwMap.get(DcMotor.class, "br");
        intakeMotor = hwMap.get(DcMotor.class, "int1");
        transfer = hwMap.get(DcMotor.class,"trans");


        ////^^ ALWAYS CHECK THE CONFIGURATION IN THE DRIVER HUB AND MAKE SURE MOTOR ARE CONNECTED CORRECTLY


        // Set Motor Run Modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        // Set Motor Directions
        frontLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        //// ^^ ALWAYS CHECK THE DIRECTION OF THE MOTORS

        // Initialize IMU
        imu = hwMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP, // < ALWAYS REMEMBER TO CHANGE THIS
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT);   // < THIS TOO
        imu.initialize(new IMU.Parameters(orientation));
        // ^ THIS IS FOR SERVO

    }

    public void setImu() {
        imu.resetYaw();
    }



    public void drive(double forward, double strafe, double rotate) {
        double fl = forward + strafe + rotate;
        double bl = forward - strafe + rotate;
        double fr = forward - strafe - rotate;
        double br = forward + strafe - rotate;

        double max = Math.max(0.5, Math.abs(fl));
        max = Math.max(max, Math.abs(bl));
        max = Math.max(max, Math.abs(fr));
        max = Math.max(max, Math.abs(br));

        final double speedCap = 1;
        //// ^^ SET MAX SPEED

        frontLeftMotor.setPower((fl / max) * speedCap);
        backLeftMotor.setPower((bl / max) * speedCap);
        frontRightMotor.setPower((fr / max) * speedCap);
        backRightMotor.setPower((br / max) * speedCap);

    }
    public void intake(double power){
        intakeMotor.setPower(power);
        transfer.setPower(power);
    }


    public void driveFieldRelative(double forward, double strafe, double rotate) {
        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);
        theta -= imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);
        drive(-newForward, -newStrafe, rotate);
    }

    public void turn(double angle ){
        double max_angle = Range.clip(angle, 0.0, 0.7); //set the max angle of the servo
        //NOTE: SERVO ONLY CAN GO 0 TO 1. CANNOT GO OVER OR UNDER THAT.
        servo.setPosition(max_angle);
    }
//     this is for servo

}