//package org.firstinspires.ftc.teamcode.robusta.subsystem;
//
//import com.acmerobotics.dashboard.config.Config;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.geometry.Pose;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.VoltageSensor;
//import com.qualcomm.robotcore.util.ElapsedTime;
//import com.qualcomm.robotcore.util.Range;
//
//@Config
//public class AutoTurret {
//
//    // =========================================================================
//    //  TUNING — adjustable live in FTC Dashboard
//    // =========================================================================
//    public static double kP              = 0.035;
//    public static double kD              = 0.0005;
//    public static double kF              = 0.07;
//    public static double NOMINAL_VOLTAGE = 12.0;
//
//    private static final double MOTOR_TICKS_PER_REV = 145.1;
//    private static final double GEAR_RATIO          = 94.0 / 28.0;
//    private static final double TICKS_PER_DEGREE    = (MOTOR_TICKS_PER_REV * GEAR_RATIO) / 360.0;
//
//    private double encoderZeroOffsetDeg = 0;
//
//    public static double HEADING_SCALE   = 1.0;
//    public static double MAX_POWER       = 0.7;
//    public static double DEADZONE_DEG    = 0.4;
//    public static double ON_TARGET_DEG   = 2.5;   // error band considered locked
//
//    public static double TURRET_X_OFFSET = 2.0;
//    public static double LOOK_AHEAD      = 0.05;
//
//    public static double MIN_ANGLE_DEG   = -115.0;
//    public static double MAX_ANGLE_DEG   =  115.0;
//
//    public static double COORD_OFFSET_DEG = 0;
//
//    // =========================================================================aa
//    //  HARDWARE & STATE
//    // =========================================================================
//    private final DcMotorEx     turretMotor;
//    private final VoltageSensor voltageSensor;
//    private final ElapsedTime   timer = new ElapsedTime();
//
//    private Pose   lastPose       = null;
//    private double lastUpdateSecs = 0;
//    private double lastError      = 0;
//    private double lastTargetDeg  = 0;
//
//    // Dashboard telemetry — read-only
//    public static double debugAngleToGoal = 0;
//    public static double debugHeading     = 0;
//    public static double debugTarget      = 0;
//    public static double debugError       = 0;
//
//    // =========================================================================
//    //  CONSTRUCTOR
//    // =========================================================================
//    public AutoTurret(HardwareMap hardwareMap) {
//        turretMotor   = hardwareMap.get(DcMotorEx.class, "turretMotor");
//        voltageSensor = hardwareMap.voltageSensor.iterator().next();
//
//        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//        timer.reset();
//    }
//
//    // =========================================================================
//    //  INIT — call AFTER waitForStart() + follower.startTeleopDrive()
//    // =========================================================================
//    public void init(Follower follower) {
//        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        lastError = 0;
//        lastPose  = null;
//        timer.reset();
//
//        if (follower == null) return;
//
//        Pose   goalPose   = TurretConstants.getGoalPose();
//        double headingRad = follower.getPose().getHeading();
//        double robotX     = follower.getPose().getX();
//        double robotY     = follower.getPose().getY();
//
//        double worldTurretX = robotX + Math.cos(headingRad) * TURRET_X_OFFSET;
//        double worldTurretY = robotY + Math.sin(headingRad) * TURRET_X_OFFSET;
//
//        double dx             = goalPose.getX() - worldTurretX;
//        double dy             = goalPose.getY() - worldTurretY;
//        double angleToGoalDeg = Math.toDegrees(Math.atan2(dy, dx));
//        double headingDeg     = Math.toDegrees(headingRad);
//
//        encoderZeroOffsetDeg = normalizeAngle(
//                -(angleToGoalDeg + COORD_OFFSET_DEG) + headingDeg * HEADING_SCALE
//        );
//
//        lastTargetDeg = normalizeAngle(
//                (angleToGoalDeg + COORD_OFFSET_DEG) - headingDeg * HEADING_SCALE
//        );
//    }
//
//    // =========================================================================
//    //  MAIN UPDATE
//    // =========================================================================
//    public void update(Follower follower) {
//        if (follower == null) return;
//
//        Pose   currentPose = follower.getPose();
//        double currentSecs = timer.seconds();
//        double dt          = currentSecs - lastUpdateSecs;
//
//        if (lastPose == null || dt < 0.002) {
//            lastPose       = currentPose;
//            lastUpdateSecs = currentSecs;
//            return;
//        }
//
//        double velX = (currentPose.getX() - lastPose.getX()) / dt;
//        double velY = (currentPose.getY() - lastPose.getY()) / dt;
//
//        double headingDiff = currentPose.getHeading() - lastPose.getHeading();
//        while (headingDiff >  Math.PI) headingDiff -= 2 * Math.PI;
//        while (headingDiff < -Math.PI) headingDiff += 2 * Math.PI;
//        double velHeading = headingDiff / dt;
//
//        lastPose       = currentPose;
//        lastUpdateSecs = currentSecs;
//
//        double predX       = currentPose.getX()       + velX       * LOOK_AHEAD;
//        double predY       = currentPose.getY()       + velY       * LOOK_AHEAD;
//        double predHeading = currentPose.getHeading() + velHeading * LOOK_AHEAD;
//
//        runPD(predX, predY, predHeading, dt);
//    }
//
//    // =========================================================================
//    //  PD CONTROLLER — voltage-normalised output
//    // =========================================================================
//    private void runPD(double robotX, double robotY, double headingRad, double dt) {
//
//        // ── 1. Active goal pose ───────────────────────────────────────────────
//        Pose   goalPose = TurretConstants.getGoalPose();
//        double goalX    = goalPose.getX();
//        double goalY    = goalPose.getY();
//
//        // ── 2. Turret pivot world position ────────────────────────────────────
//        double worldTurretX = robotX + Math.cos(headingRad) * TURRET_X_OFFSET;
//        double worldTurretY = robotY + Math.sin(headingRad) * TURRET_X_OFFSET;
//
//        // ── 3. Field-frame angle to goal ──────────────────────────────────────
//        double dx             = goalX - worldTurretX;
//        double dy             = goalY - worldTurretY;
//        double angleToGoalDeg = Math.toDegrees(Math.atan2(dy, dx));
//
//        // ── 4. Robot-relative target ──────────────────────────────────────────
//        double headingDeg       = Math.toDegrees(headingRad);
//        double rawRelativeDeg   = (angleToGoalDeg + COORD_OFFSET_DEG) - headingDeg * HEADING_SCALE;
//        double normalizedTarget = normalizeAngle(rawRelativeDeg);
//
//        // ── 5. Current position ───────────────────────────────────────────────
//        double currentDeg = (turretMotor.getCurrentPosition() / TICKS_PER_DEGREE) - encoderZeroOffsetDeg;
//
//        // ── 6. Target with soft limits + wrap avoidance ───────────────────────
//        double targetDeg;
//        if (normalizedTarget > MAX_ANGLE_DEG) {
//            targetDeg = MAX_ANGLE_DEG;
//        } else if (normalizedTarget < MIN_ANGLE_DEG) {
//            targetDeg = MIN_ANGLE_DEG;
//        } else {
//            double diff = normalizeAngle(normalizedTarget - (currentDeg % 360));
//            targetDeg = currentDeg + diff;
//        }
//        targetDeg     = Range.clip(targetDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
//        lastTargetDeg = targetDeg;
//
//        // ── 7. Error ──────────────────────────────────────────────────────────
//        double error = targetDeg - currentDeg;
//
//        debugAngleToGoal = angleToGoalDeg;
//        debugHeading     = headingDeg;
//        debugTarget      = targetDeg;
//        debugError       = error;
//
//        // ── 8. Deadzone ───────────────────────────────────────────────────────
//        if (Math.abs(error) < DEADZONE_DEG) {
//            turretMotor.setPower(0);
//            lastError = error;
//            return;
//        }
//
//        // ── 9. Hard limit stops ───────────────────────────────────────────────
//        if (currentDeg >= MAX_ANGLE_DEG && error > 0) { lastError = error; turretMotor.setPower(0); return; }
//        if (currentDeg <= MIN_ANGLE_DEG && error < 0) { lastError = error; turretMotor.setPower(0); return; }
//
//        // ── 10. PD terms ──────────────────────────────────────────────────────
//        double derivative = (error - lastError) / dt;
//        lastError = error;
//
//        double pTerm = error              * kP;
//        double dTerm = derivative         * kD;
//        double fTerm = Math.signum(error) * kF;
//
//        double rawPower = Range.clip(pTerm + dTerm + fTerm, -MAX_POWER, MAX_POWER);
//
//        // ── 11. Voltage normalisation ─────────────────────────────────────────
//        // Scale so the turret behaves consistently at any battery level.
//        double voltage          = Math.max(voltageSensor.getVoltage(), 1.0);
//        double compensatedPower = Range.clip(
//                rawPower * (NOMINAL_VOLTAGE / voltage),
//                -MAX_POWER,
//                MAX_POWER
//        );
//
//        turretMotor.setPower(compensatedPower);
//    }
//
//    // =========================================================================
//    //  HELPERS
//    // =========================================================================
//    private double normalizeAngle(double deg) {
//        while (deg >  180) deg -= 360;
//        while (deg < -180) deg += 360;
//        return deg;
//    }
//
//    /** True when turret error is within ON_TARGET_DEG — safe to fire. */
//    public boolean isOnTarget() {
//        return Math.abs(debugError) < ON_TARGET_DEG;
//    }
//
//    public void   setManualPower(double power) { turretMotor.setPower(power); }
//    public double getCurrentAngle()            { return (turretMotor.getCurrentPosition() / TICKS_PER_DEGREE) - encoderZeroOffsetDeg; }
//    public int    getRawTicks()                { return turretMotor.getCurrentPosition(); }
//}
