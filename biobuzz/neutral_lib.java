package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class neutral_lib {

    // =====================================================================
    //  SHOOTER MODES & HARDWARE CONSTANTS
    // =====================================================================
    public enum ShooterMode { OFF, BANG_BANG_HIGH, BANG_BANG_LOW, PIDF }

    public static final String SHOOTER_1_NAME = "sht";
    public static final DcMotorSimple.Direction SHOOTER_1_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final double SHOOTER_TICKS_PER_REV = 28.0;
    public static final double SHOOTER_MAX_RPM = 6000.0;
    public static final double SHOOTER_NOMINAL_VOLTAGE = 12.0;

    // TODO: Match HOOD_SERVO_NAME and travel limits to your Robot Config / old Pidfone.java
    public static final String HOOD_SERVO_NAME = "hood";
    public static double HOOD_SERVO_MIN = 0.0;
    public static double HOOD_SERVO_MAX = 0.2;

    // =====================================================================
    //  SHOOTER TUNABLE VALUES (editable live in FTC Dashboard -> neutral_lib)
    // =====================================================================
    // false = pure PIDF (for tuning kF/kP), true = bang-bang + PIDF fusion
    public static boolean fusionEnabled = true;

    // PIDF gains (output is motor power 0..1, error is in RPM)
    public static double kP = 0.006;
    public static double kI = 0.0;
    public static double kD = 0.0000;
    public static double kF = 0.00019473;
    private ElapsedTime intaketimer = new ElapsedTime();
    private boolean waiting = false;

    // Fusion switching thresholds (RPM)
    public static double bangBangEnterRpm = 100.0;   // PIDF -> bang-bang when |error| > this
    public static double pidfReturnRpm = 100.0;      // bang-bang -> PIDF when |error| <= this

    // Bang-bang output levels
    public static double bangBangHighPower = 1.0;
    public static double bangBangLowPower = 0.0;

    // Shooter extras
    public static double integralMaxPower = 0.15;
    public static double rpmFilterAlpha = 0.7;
    public static boolean voltageCompensation = true;
    public static double readyToleranceRpm = 50.0;
    public static double readyTimeSec = 0.15;

    // Optional gamepad live-tuning metadata
    public static final int SHOOTER_PARAM_COUNT = 6;
    private static final String[] SHOOTER_PARAM_NAMES =
            {"kP", "kI", "kD", "kF", "BangBang enter (RPM)", "PIDF return (RPM)"};
    private static final double[] SHOOTER_PARAM_BASE_STEPS =
            {0.0001, 0.00001, 0.00001, 0.000005, 10.0, 10.0};

    // =====================================================================
    //  DRIVETRAIN, INTAKE, TRANSFER & GATE TUNABLES
    // =====================================================================
    public static double GATE_PWM_MIN_US = 500;
    public static double GATE_PWM_MAX_US = 2500;
    public static double speedCap = 1;

    private static final double SERVO_MIN = 0;
    private static final double SERVO_MAX = 1;

    public static double TRANSFER_SPINUP_RPM = 150.0;
    public static double TRANSFER_FULL_RPM_THRESHOLD = 100.0;
    public static double TRANSFER_DROP_DEBOUNCE_MS = 200.0;

    // =====================================================================
    //  HARDWARE DECLARATIONS
    // =====================================================================
    private DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;
    private DcMotorEx intake, transfer;
    private DcMotorEx shooter1;
    private VoltageSensor voltageSensor;
    private IMU imu;

    private Servo floRampL, floRampR;
    private Servo hoodServo;
    private ServoImplEx gateServo;

    private Telemetry telemetry;
    private final ElapsedTime loopTimer = new ElapsedTime();

    // =====================================================================
    //  INTAKE / TRANSFER STATE
    // =====================================================================
    private double amps;
    private double intakeTicksPerRev;
    private double transferTicksPerRev;

    private boolean transferLatched = false;
    private boolean transferSpunUp = false;
    private boolean transferDropTiming = false;
    private boolean intakeRunning = false;
    private final ElapsedTime transferDropTimer = new ElapsedTime();

    // =====================================================================
    //  SHOOTER STATE
    // =====================================================================
    private ShooterMode shooterMode = ShooterMode.OFF;
    private boolean shooterEnabled = false;

    private double targetRpm = 0.0;
    private double currentRpm = 0.0;
    private double shooterError = 0.0;
    private double shooterOutputPower = 0.0;
    private double batteryVoltage = SHOOTER_NOMINAL_VOLTAGE;

    private final PIDFController pidf = new PIDFController(kP, kI, kD, kF);

    private long lastVoltageReadNs = 0;
    private boolean inTolerance = false;
    private long inToleranceSinceNs = 0;

    // =====================================================================
    //  INIT / START / STOP
    // =====================================================================
    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // Enable AUTO bulk caching only if a hub is still OFF (avoids overriding Pedro Pathing's MANUAL mode)
        for (LynxModule hub : hwMap.getAll(LynxModule.class)) {
            if (hub.getBulkCachingMode() == LynxModule.BulkCachingMode.OFF) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        }

        // --- 1. Motor Initialization ---
        frontLeftMotor = hwMap.get(DcMotor.class, "fl");
        backLeftMotor = hwMap.get(DcMotor.class, "bl");
        frontRightMotor = hwMap.get(DcMotor.class, "fr");
        backRightMotor = hwMap.get(DcMotor.class, "br");
        intake = hwMap.get(DcMotorEx.class, "int");
        transfer = hwMap.get(DcMotorEx.class, "trans");
        shooter1 = hwMap.get(DcMotorEx.class, SHOOTER_1_NAME);

        // Set Motor Run Modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // fusion PIDF controls velocity

        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Set Motor Directions
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter1.setDirection(SHOOTER_1_DIRECTION);

        // --- 2. Sensors ---
        voltageSensor = hwMap.voltageSensor.iterator().next();
        batteryVoltage = safeVoltage(voltageSensor.getVoltage());

        imu = hwMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD);
        imu.initialize(new IMU.Parameters(orientation));

        // --- 3. Servos ---
//        floRampL = hwMap.get(Servo.class, "rampL");
//        floRampL.setDirection(Servo.Direction.FORWARD);
//        floRampR = hwMap.get(Servo.class, "rampR");
//        floRampR.setDirection(Servo.Direction.FORWARD);

        gateServo = hwMap.get(ServoImplEx.class, "gate");
        gateServo.setPwmRange(new PwmControl.PwmRange(GATE_PWM_MIN_US, GATE_PWM_MAX_US));
        gateServo.setDirection(Servo.Direction.FORWARD);

        hoodServo = hwMap.get(Servo.class, HOOD_SERVO_NAME);

        // --- 4. State Reset ---
        intakeTicksPerRev = intake.getMotorType().getTicksPerRev();
        transferTicksPerRev = transfer.getMotorType().getTicksPerRev();
        transferLatched = false;
        resetTransferRunState();

        stopShooter();
    }

    public void start() {
        loopTimer.reset();
    }

    public void stop() {
        drive(0, 0, 0);
        setIntake(0);
        stopShooter();
    }

    public void setImu() {
        imu.resetYaw();
    }

    public void setIntake(double power) {
        intake.setPower(power);
        transfer.setPower(power);
    }

    // =====================================================================
    //  DRIVETRAIN & SERVOS
    // =====================================================================
    public void drive(double forward, double strafe, double rotate) {
        double fl = forward + strafe + rotate;
        double bl = forward - strafe + rotate;
        double fr = forward - strafe - rotate;
        double br = forward + strafe - rotate;

        double max = Math.max(1.0, Math.abs(fl));
        max = Math.max(max, Math.abs(bl));
        max = Math.max(max, Math.abs(fr));
        max = Math.max(max, Math.abs(br));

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

    /** Gate servo ("gate"). */
    public void gate(double position) {
        gateServo.setPosition(Range.clip(position, SERVO_MIN, SERVO_MAX));
    }

    /** Shooter hood / deflector servo (replaces Pidfone.turn). */
    public void setHoodPosition(double position) {
        hoodServo.setPosition(Range.clip(position, HOOD_SERVO_MIN, HOOD_SERVO_MAX));
    }

    // =====================================================================
    //  SHOOTER (BANG-BANG + PIDF FUSION)
    // =====================================================================
    /** Spin the shooter up (true) or let it coast to a stop (false). */
    public void setShooterEnabled(boolean on) {
        shooterEnabled = on;
        if (!on) {
            shooterMode = ShooterMode.OFF;
            shooterOutputPower = 0.0;
            inTolerance = false;
            resetShooterPid();
            applyShooterPower(0.0);
        }
    }

    public boolean isShooterEnabled() {
        return shooterEnabled;
    }

    public void setShooterTargetRpm(double rpm) {
        targetRpm = Range.clip(rpm, 0.0, SHOOTER_MAX_RPM);
    }

    public double getShooterTargetRpm() {
        return targetRpm;
    }

    public void setShooterFusionEnabled(boolean on) {
        fusionEnabled = on;
    }

    public boolean isShooterFusionEnabled() {
        return fusionEnabled;
    }

    public void stopShooter() {
        shooterEnabled = false;
        shooterMode = ShooterMode.OFF;
        shooterOutputPower = 0.0;
        inTolerance = false;
        resetShooterPid();
        applyShooterPower(0.0);
    }

    /** Call once every loop() to update flywheel RPM, bang-bang/PIDF fusion, and ready state. */
    public void updateShooter() {
        long now = System.nanoTime();

        refreshVoltage(now);

        // Measure and lightly filter flywheel speed
        double rawRpm = ticksPerSecToRpm(shooter1.getVelocity());
        currentRpm = rpmFilterAlpha * rawRpm + (1.0 - rpmFilterAlpha) * currentRpm;
        shooterError = targetRpm - currentRpm;

        if (!shooterEnabled || targetRpm <= 0.0) {
            shooterMode = ShooterMode.OFF;
            shooterOutputPower = 0.0;
            inTolerance = false;
            resetShooterPid();
            applyShooterPower(0.0);
            return;
        }

        // Choose controller (fusion)
        ShooterMode nextMode;
        if (!fusionEnabled) {
            nextMode = ShooterMode.PIDF;
        } else {
            double limit = (shooterMode == ShooterMode.PIDF) ? bangBangEnterRpm : pidfReturnRpm;
            if (Math.abs(shooterError) > limit) {
                nextMode = (shooterError > 0) ? ShooterMode.BANG_BANG_HIGH : ShooterMode.BANG_BANG_LOW;
            } else {
                nextMode = ShooterMode.PIDF;
            }
        }

        // Clean PIDF start when handing back from bang-bang
        if (nextMode == ShooterMode.PIDF && shooterMode != ShooterMode.PIDF) {
            resetShooterPid();
        }
        shooterMode = nextMode;

        // Compute output power
        double power;
        switch (shooterMode) {
            case BANG_BANG_HIGH:
                power = bangBangHighPower;
                break;
            case BANG_BANG_LOW:
                power = bangBangLowPower;
                break;
            case PIDF:
            default:
                power = calculateShooterPidf();
                break;
        }

        shooterOutputPower = Range.clip(power, 0.0, 1.0);
        applyShooterPower(shooterOutputPower);

        // "Ready to shoot" tracking
        boolean within = (shooterMode == ShooterMode.PIDF) && Math.abs(shooterError) <= readyToleranceRpm;
        if (within && !inTolerance) {
            inToleranceSinceNs = now;
        }
        inTolerance = within;
    }

    private double calculateShooterPidf() {
        double voltageScale = voltageCompensation ? (SHOOTER_NOMINAL_VOLTAGE / batteryVoltage) : 1.0;

        pidf.setPIDF(kP, kI, kD, kF * voltageScale);

        if (kI > 0.0) {
            double maxSum = integralMaxPower / kI;
            pidf.setIntegrationBounds(-maxSum, maxSum);
        } else {
            pidf.setIntegrationBounds(0.0, 0.0);
        }

        return pidf.calculate(currentRpm, targetRpm);
    }

    private void resetShooterPid() {
        pidf.reset();
    }

    private void applyShooterPower(double power) {
        shooter1.setPower(power);
    }

    private static double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / SHOOTER_TICKS_PER_REV;
    }

    private void refreshVoltage(long now) {
        if (now - lastVoltageReadNs > 500_000_000L) {
            batteryVoltage = safeVoltage(voltageSensor.getVoltage());
            lastVoltageReadNs = now;
        }
    }

    private static double safeVoltage(double v) {
        return (v < 6.0) ? SHOOTER_NOMINAL_VOLTAGE : v;
    }

    // ---- Shooter getters (for telemetry / gate logic) ----
    public ShooterMode getShooterMode() { return shooterMode; }
    public double getShooterCurrentRpm() { return currentRpm; }
    public double getShooterError() { return shooterError; }
    public double getShooterOutputPower() { return shooterOutputPower; }
    public double getBatteryVoltage() { return batteryVoltage; }

    public boolean isShooterReady() {
        return shooterEnabled && inTolerance
                && (System.nanoTime() - inToleranceSinceNs) / 1.0e9 >= readyTimeSec;
    }

    // ---- Optional gamepad live-tuning helpers ----
    public String getShooterParamName(int index) { return SHOOTER_PARAM_NAMES[index]; }

    public double getShooterParam(int index) {
        switch (index) {
            case 0: return kP;
            case 1: return kI;
            case 2: return kD;
            case 3: return kF;
            case 4: return bangBangEnterRpm;
            default: return pidfReturnRpm;
        }
    }

    public void setShooterParam(int index, double value) {
        value = Math.max(0.0, value);
        switch (index) {
            case 0: kP = value; break;
            case 1: kI = value; break;
            case 2: kD = value; break;
            case 3: kF = value; break;
            case 4: bangBangEnterRpm = value; break;
            default: pidfReturnRpm = value; break;
        }
    }

    public void adjustShooterParam(int index, int direction, double stepMultiplier) {
        setShooterParam(index, getShooterParam(index) + direction * SHOOTER_PARAM_BASE_STEPS[index] * stepMultiplier);
    }

    // =====================================================================
    //  INTAKE / TRANSFER
    // =====================================================================
    public double getIntakeAmps() {
        amps = intake.getCurrent(CurrentUnit.AMPS);
        return amps;
    }

    public void power_intake_transfer(double power) {
        intake.setPower(power);
        transfer.setPower(power);
//        if (getIntakeAmps() > 1.25 && !waiting) {
//            transfer.setPower(power);
//            intaketimer.reset();
//            waiting = true;
//        } else if (waiting && intaketimer.seconds() >= 0.2) {
//            transfer.setPower(0);
//            waiting = false;
//        }
    }

    private void resetTransferRunState() {
        transferSpunUp = false;
        transferDropTiming = false;
        transferDropTimer.reset();
    }

    public void releaseTransfer() {
        transferLatched = false;
        resetTransferRunState();
    }

    public double getIntakeRPM() {
        if (intakeTicksPerRev <= 0) {
            return 0;
        }
        return Math.abs(intake.getVelocity() / intakeTicksPerRev * 60.0);
    }

    public double getTransferRPM() {
        if (transferTicksPerRev <= 0) {
            return 0;
        }
        return Math.abs(transfer.getVelocity() / transferTicksPerRev * 60.0);
    }

    public boolean isTransferStopped() {
        return transferLatched;
    }

    public boolean isIntakeRunning() {
        return intakeRunning;
    }
}
