package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Drivetrain + Int + Transfer + IMU +

public class basic_testLib {

    // ================= HARDWARE =================

    private DcMotorEx flm, blm, frm, brm;
    private DcMotorEx intake, transfer;
    private DcMotorEx shooter;

    private IMU imu;

    // ================= DRIVE SETTINGS =================

    private double maxDriveSpeed = 1.0;

    // ================= INTAKE / TRANSFER SETTINGS =================

    // Transfer must reach this RPM before drop detection starts.
    // Set a little BELOW the RPM you see when the transfer runs empty.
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

    // ================= SHOOTER SETTINGS =================

    // Target velocity in encoder ticks per second.
    public static double SHOOTER_TARGET_VELOCITY = 1800.0;

    private boolean shooterEnabled = false;

    // ================= INITIALIZATION =================

    public void init(HardwareMap hardwareMap) {

        // Drivetrain
        flm = hardwareMap.get(DcMotorEx.class, "fl");
        blm = hardwareMap.get(DcMotorEx.class, "bl");
        frm = hardwareMap.get(DcMotorEx.class, "fr");
        brm = hardwareMap.get(DcMotorEx.class, "br");

        // Intake and transfer
        intake = hardwareMap.get(DcMotorEx.class, "int");
        transfer = hardwareMap.get(DcMotorEx.class, "trans");

        // Shooter
        shooter = hardwareMap.get(DcMotorEx.class, "sht");

        // IMU
        imu = hardwareMap.get(IMU.class, "imu");

        // Drivetrain directions
        flm.setDirection(DcMotor.Direction.REVERSE);
        blm.setDirection(DcMotor.Direction.REVERSE);
        frm.setDirection(DcMotor.Direction.FORWARD);
        brm.setDirection(DcMotor.Direction.FORWARD);

        // Intake and transfer directions
        intake.setDirection(DcMotor.Direction.FORWARD);
        transfer.setDirection(DcMotor.Direction.FORWARD);

        // Shooter direction
        shooter.setDirection(DcMotor.Direction.REVERSE);

        // Drivetrain motor modes
        setMotorMode(flm);
        setMotorMode(blm);
        setMotorMode(frm);
        setMotorMode(brm);

        // Intake and transfer motor modes
        setMotorMode(intake);
        setMotorMode(transfer);

        // Shooter uses encoder-based velocity control
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Zero power behaviour
        flm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        blm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        brm.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flm.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frm.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        blm.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        brm.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Encoder ticks per revolution for RPM calculations
        intakeTicksPerRev = intake.getMotorType().getTicksPerRev();
        transferTicksPerRev = transfer.getMotorType().getTicksPerRev();

        // IMU orientation
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
                )
        );

        imu.initialize(parameters);
        imu.resetYaw();

        // Ensure shooter starts OFF
        shooter.setPower(0);
        shooterEnabled = false;

        transferLatched = false;
        resetTransferRunState();
    }

    private void setMotorMode(DcMotorEx motor) {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    // ================= DRIVETRAIN =================

    public void drive(double forward, double strafe, double rotate) {
        forward = -forward;
        double flPower = forward + strafe + rotate;
        double blPower = forward - strafe + rotate;
        double frPower = forward - strafe - rotate;
        double brPower = forward + strafe - rotate;

        double denominator = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(flPower), Math.abs(blPower)),
                        Math.max(Math.abs(frPower), Math.abs(brPower))
                )
        );

        flPower /= denominator;
        blPower /= denominator;
        frPower /= denominator;
        brPower /= denominator;

        flm.setPower(flPower * maxDriveSpeed);
        blm.setPower(blPower * maxDriveSpeed);
        frm.setPower(frPower * maxDriveSpeed);
        brm.setPower(brPower * maxDriveSpeed);
    }

    public void driveFieldRelative(
            double forward,
            double strafe,
            double rotate
    ) {
        forward = -forward;
        double heading = imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.RADIANS);

        double cosHeading = Math.cos(heading);
        double sinHeading = Math.sin(heading);

        double robotStrafe =
                strafe * cosHeading + forward * sinHeading;

        double robotForward =
                -strafe * sinHeading + forward * cosHeading;

        drive(robotForward, robotStrafe, rotate);
    }

    public void resetIMU() {
        imu.resetYaw();
    }

    public double getHeadingDegrees() {
        return imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);
    }

    public void setMaxDriveSpeed(double speed) {
        maxDriveSpeed = Math.max(0.1, Math.min(1.0, speed));
    }

    public double getMaxDriveSpeed() {
        return maxDriveSpeed;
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

    // ================= SHOOTER =================

    public void startShooter() {

        shooterEnabled = true;

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
    }

    public void stopShooter() {

        shooterEnabled = false;

        shooter.setVelocity(0);
        shooter.setPower(0);
    }

    public void toggleShooter() {

        if (shooterEnabled) {
            stopShooter();
        } else {
            startShooter();
        }
    }

    public void setShooterTarget(double target) {

        SHOOTER_TARGET_VELOCITY = Math.max(0, target);

        if (shooterEnabled) {
            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
        }
    }

    public double getShooterTarget() {
        return SHOOTER_TARGET_VELOCITY;
    }

    public double getShooterVelocity() {
        return shooter.getVelocity();
    }

    public boolean isShooterEnabled() {
        return shooterEnabled;
    }

    // ================= UPDATE =================

    public void update() {

        // Keep the requested velocity applied while enabled
        if (shooterEnabled) {
            shooter.setVelocity(SHOOTER_TARGET_VELOCITY);
        }
    }

    // ================= STOP ALL =================

    public void stopAll() {

        flm.setPower(0);
        blm.setPower(0);
        frm.setPower(0);
        brm.setPower(0);

        intake.setPower(0);
        transfer.setPower(0);

        intakeRunning = false;
        transferLatched = false;
        resetTransferRunState();

        stopShooter();
    }
}