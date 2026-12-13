package org.firstinspires.ftc.teamcode.biobuzz;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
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
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private DcMotorEx intake, transfer;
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

    public static double TRANSFER_SPINUP_RPM = 150.0;

    // RPM below this value (after spin-up) starts the drop timer.
    // Set BELOW the RPM with 2 balls, ABOVE the RPM with 3 balls.
    public static double TRANSFER_FULL_RPM_THRESHOLD = 100.0;

    // RPM must stay below the threshold for this long to count as "3 balls".
    public static double TRANSFER_DROP_DEBOUNCE_MS = 200.0;

    private double intakeTicksPerRev;
    private double transferTicksPerRev;

    // Persists across trigger release. True = 3 balls held, transfer locked off.
    private boolean transferLatched = false;

    // Per-run detection state (cleared every time the trigger is released)
    private boolean transferSpunUp = false;
    private boolean transferDropTiming = false;

    private boolean intakeRunning = false;

    private final ElapsedTime transferDropTimer = new ElapsedTime();

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // --- 1. Motor and Sensor Initialization ---
        frontLeftMotor = hwMap.get(DcMotor.class, "fl");
        backLeftMotor = hwMap.get(DcMotor.class, "bl");
        frontRightMotor = hwMap.get(DcMotor.class, "fr");
        backRightMotor = hwMap.get(DcMotor.class, "br");
        intake = hwMap.get(DcMotorEx.class,"int");
        transfer = hwMap.get(DcMotorEx.class, "trans");

        ////^^ ALWAYS CHECK THE CONFIGURATION IN THE DRIVER HUB AND MAKE SURE MOTOR ARE CONNECTED CORRECTLY


        // Set Motor Run Modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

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

        intakeTicksPerRev = intake.getMotorType().getTicksPerRev();
        transferTicksPerRev = transfer.getMotorType().getTicksPerRev();
        transferLatched = false;
        resetTransferRunState();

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

    // ================= INTAKE / TRANSFER =================

    /*
     * power > 0 : forward intake
     * power < 0 : reverse / eject (also clears the 3-ball latch)
     * power = 0 : stop both motors (latch is KEPT)
     *
     * Forward intake:
     * 1. Intake and transfer run together.
     * 2. Wait for transfer to spin up.
     * 3. Detect a sustained RPM drop (3 balls loaded).
     * 4. Stop transfer and LATCH it off.
     * 5. Keep intake running so it can take the 4th ball.
     * 6. Latch stays set after releasing the trigger, until
     *    reverse/eject or releaseTransfer() is called.
     */

    public void power_intake_transfer(double power) {

        // Trigger released: stop motors, but KEEP the latch
        if (power == 0.0) {

            intake.setPower(0);
            transfer.setPower(0);

            intakeRunning = false;
            resetTransferRunState();

            return;
        }

        // Reverse / eject mode: clear the latch
        if (power < 0.0) {

            intake.setPower(-power);
            transfer.setPower(power);

            intakeRunning = true;
            transferLatched = false;
            resetTransferRunState();

            return;
        }

        // Forward intake: intake always runs (to pick up the 4th ball)
        intake.setPower(-power);
        intakeRunning = true;

        // 3 balls already held: transfer stays off
        if (transferLatched) {
            transfer.setPower(0);
            return;
        }

        double transferRPM = getTransferRPM();

        // Wait until transfer has reached spin-up RPM
        if (!transferSpunUp && transferRPM >= TRANSFER_SPINUP_RPM) {
            transferSpunUp = true;
        }

        // Monitor RPM only after spin-up
        if (transferSpunUp) {

            if (transferRPM < TRANSFER_FULL_RPM_THRESHOLD) {

                if (!transferDropTiming) {
                    transferDropTimer.reset();
                    transferDropTiming = true;
                }

                // Confirm sustained RPM drop
                if (transferDropTimer.milliseconds()
                        >= TRANSFER_DROP_DEBOUNCE_MS) {

                    transferLatched = true;   // 3 balls detected
                    transfer.setPower(0);
                    return;
                }

            } else {
                // RPM recovered; cancel the timer
                transferDropTiming = false;
            }
        }

        // Keep transfer running until drop is confirmed
        transfer.setPower(power);
    }

    // Resets only the per-run detection, NOT the latch
    private void resetTransferRunState() {

        transferSpunUp = false;
        transferDropTiming = false;

        transferDropTimer.reset();
    }

    // Call this when ready to feed the held balls out (e.g. before shooting)
    public void releaseTransfer() {

        transferLatched = false;
        resetTransferRunState();
    }

    public double getIntakeRPM() {

        if (intakeTicksPerRev <= 0) {
            return 0;
        }

        return Math.abs(
                intake.getVelocity() / intakeTicksPerRev * 60.0
        );
    }

    public double getTransferRPM() {

        if (transferTicksPerRev <= 0) {
            return 0;
        }

        return Math.abs(
                transfer.getVelocity() / transferTicksPerRev * 60.0
        );
    }

    public boolean isTransferStopped() {
        return transferLatched;
    }

    public boolean isIntakeRunning() {
        return intakeRunning;
    }

}