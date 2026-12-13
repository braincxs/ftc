package org.firstinspires.ftc.teamcode.biobuzz;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Config
public class neutral_lib {


    // --- Motor Hardware Declarations ---
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor,intake,transfer;
    private IMU imu;

    // One field per servo. Before, both servos shared a single "servo" variable, so the
    // second hardwareMap.get() overwrote the first and "floramp" could never be moved.
    private Servo floRampL,floRampR;
    private Servo gateServo;
    public static double speedCap = 1;



    private Telemetry telemetry;

    private final ElapsedTime loopTimer = new ElapsedTime();

    // PIDF internal state

    // Allowed travel for floramp / gate. Was 0.0-0.2 (copied from the shooter servo), which
    // made turngate(1) and turngate(0.6) both end up at 0.2. Narrow these if you want a limit.
    private static final double SERVO_MIN = 0;
    private static final double SERVO_MAX = 1;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // --- 1. Motor and Sensor Initialization ---
        frontLeftMotor = hwMap.get(DcMotor.class, "fl");
        backLeftMotor = hwMap.get(DcMotor.class, "bl");
        frontRightMotor = hwMap.get(DcMotor.class, "fr");
        backRightMotor = hwMap.get(DcMotor.class, "br");
        intake = hwMap.get(DcMotor.class,"int");
        transfer = hwMap.get(DcMotor.class, "trans");

        ////^^ ALWAYS CHECK THE CONFIGURATION IN THE DRIVER HUB AND MAKE SURE MOTOR ARE CONNECTED CORRECTLY


        // Set Motor Run Modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);



        // Set Motor Directions
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);


        //// ^^ ALWAYS CHECK THE DIRECTION OF THE MOTORS

        // Initialize IMU
        imu = hwMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT, // < ALWAYS REMEMBER TO CHANGE THIS
                RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD);   // < THIS TOO
        imu.initialize(new IMU.Parameters(orientation));

//        floRampL = hwMap.get(Servo.class, "rampL");
//        floRampL.setDirection(Servo.Direction.FORWARD);
//        floRampR = hwMap.get(Servo.class, "rampR");
//        floRampR.setDirection(Servo.Direction.FORWARD);
        gateServo = hwMap.get(Servo.class, "gate");
        gateServo.setDirection(Servo.Direction.FORWARD);

    }

    public void start() {
        loopTimer.reset();
    }
    //// ^ CALL THIS FROM OpMode.start()

    public void stop() {
        drive(0, 0, 0);
    }
    //// ^ CALL THIS FROM OpMode.stop()

    public void setImu() {
        imu.resetYaw();
    }
    public void setIntake(double power){
        intake.setPower(power);
        transfer.setPower(power);
    }


    public void drive(double forward, double strafe, double rotate) {
        double fl = forward + strafe + rotate;
        double bl = forward - strafe + rotate;
        double fr = forward - strafe - rotate;
        double br = forward + strafe - rotate;

        // Normalize only when something would go over 100% power. The floor used to be 0.5,
        // which divided every command by 0.5 and made the robot hit full power at half stick.
        double max = Math.max(1.0, Math.abs(fl));
        max = Math.max(max, Math.abs(bl));
        max = Math.max(max, Math.abs(fr));
        max = Math.max(max, Math.abs(br));


        //// ^^ SET MAX SPEED

        frontLeftMotor.setPower((fl / max) * speedCap);
        backLeftMotor.setPower((bl / max) * speedCap);
        frontRightMotor.setPower((fr / max) * speedCap);
        backRightMotor.setPower((br / max) * speedCap);
    }
    public void driveFieldRelative(double forward, double strafe, double rotate) {
        double theta = Math.atan2(forward, strafe);
        double r = Math.hypot(strafe, forward);
        theta -= imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        double newForward = r * Math.sin(theta);
        double newStrafe = r * Math.cos(theta);
        drive(-newForward, -newStrafe, rotate);
    }

    /** Flower ramp servo ("floramp"). */
//    public void turnflo(double position) {
//        floRampR.setPosition(Range.clip(position, SERVO_MIN, SERVO_MAX));
//        floRampL.setPosition(Range.clip(position, SERVO_MIN, SERVO_MAX));
//    }

    /** Gate servo ("gate"). */
    public void gate(double position) {
        gateServo.setPosition(Range.clip(position, SERVO_MIN, SERVO_MAX));
    }

}