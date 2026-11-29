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
    // --- Dashboard Tunable Variables ---
    //// ^^ MUST BE PUBLIC STATIC AND NOT FINAL TO SHOW UP IN THE DASHBOARD

    // PIDF
    public static double KP = 0;  // proportional: power per degree of error
    public static double KI = 0;  // integral: removes steady-state error (start at 0)
    public static double KD = 0;  // derivative: damps overshoot / oscillation
    public static double KF = 0;  // feedforward: static power to overcome friction

    // Tracking behaviour
    public static double DEADZONE_DEG = 2;     // stop turning inside this error
    public static double MAX_TURN_POWER = 0.3;   // limits max rotation speed
    public static double INTEGRAL_LIMIT = 0.2;   // anti-windup clamp (in output units)
    public static double DERIVATIVE_ALPHA = 0.4; // 0..1 D-term smoothing, higher = less smoothing

    // Target lost behaviour
    public static boolean SEARCH_WHEN_LOST = true; // keep spinning toward last seen side
    public static double SEARCH_POWER = 0.2;

    // --- Motor Hardware Declarations ---
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor,intake,transfer;
    private IMU imu;
    private Servo servo;
    private ServoImplEx myServo;
    private Limelight3A limelight;


    private Telemetry telemetry;

    // --- Tracking State ---
    private boolean tracking = false;
    private double lastTx = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // PIDF internal state
    private double integral = 0;
    private double lastError = 0;
    private double filteredDerivative = 0;
    private boolean hasLastError = false;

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
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);


        //// ^^ ALWAYS CHECK THE DIRECTION OF THE MOTORS

        // Initialize IMU
        imu = hwMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT, // < ALWAYS REMEMBER TO CHANGE THIS
                RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD);   // < THIS TOO
        imu.initialize(new IMU.Parameters(orientation));
//
//        servo = hwMap.get(Servo.class, "servo");
//        servo.setDirection(Servo.Direction.FORWARD);
        // ^ THIS IS FOR SERVO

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

    // --- PIDF Math ---

    /**
     * @param setpoint    where you want to be
     * @param measurement where you are now
     * @param dt          time since last call, in seconds
     * @return control output (same sign as error)
     */


    /** Clears integral and derivative history. Call when the controller was idle. */
    public void reset() {
        integral = 0;
        lastError = 0;
        filteredDerivative = 0;
        hasLastError = false;
    }

}
