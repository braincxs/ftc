package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Turret driven by two goBILDA 2000 Series Torque servos (25-2) through a 32:35 gear stage.
 * Every loop it takes the robot pose from Pedro Pathing 3.0 and points at a fixed
 * field coordinate (Pedro coordinates, inches), no matter how the robot drives or spins.
 *
 * Conventions (all angles CCW-positive, same as Pedro):
 *  - Turret angle 0 = the direction the turret points when both servos sit at CENTER_POSITION
 *    (robot forward if TURRET_ZERO_OFFSET_DEG = 0).
 *  - Robot offsets: forward = +X of the robot, left = +Y of the robot.
 *
 * This file holds the hardware names, tunable variables and functions.
 * The loops live in TurretTrackingTeleOp.java.
 */
public class tracking_lib{

    // ============================== HARDWARE NAMES ==============================
    public static String SERVO_LEFT_NAME  = "sl";
    public static String SERVO_RIGHT_NAME = "sr";

    // ================================== GEARING =================================
    // 32:35 -> 32-tooth gear on the servo drives a 35-tooth gear on the turret.
    // If your 32:35 is the other way around, swap these two numbers.
    public static double SERVO_GEAR_TEETH  = 32;
    public static double TURRET_GEAR_TEETH = 35;

    // ================================== SERVOS ==================================
    // goBILDA 25-2 Torque: 300 deg of travel over a 500-2500 u s pulse.
    public static double SERVO_RANGE_DEG = 300.0;
    public static double PWM_MIN_US = 500;
    public static double PWM_MAX_US = 2500;

    // Servo position (0..1) at which the turret sits at its zero angle.
    public static double CENTER_POSITION = 0.5;

    // Both servos should get the SAME position command. If one is mounted flipped so it
    // would fight the other, set its reverse flag to true.
    public static boolean REVERSE_LEFT  = false;
    public static boolean REVERSE_RIGHT = false;

    // Flip this if the turret turns away from the target instead of toward it.
    public static boolean INVERT_TURRET_DIRECTION = false;

    // ================================= GEOMETRY =================================
    // Direction (relative to robot forward, degrees CCW) the turret faces at turret angle 0.
    public static double TURRET_ZERO_OFFSET_DEG = -70;

    // Turret pivot position relative to the robot's center (the tracking point), inches.
    public static double TURRET_OFFSET_FORWARD_IN = 0;
    public static double TURRET_OFFSET_LEFT_IN    = 0;

    // ================================== TUNING ==================================
    // Stay this far (deg of turret) inside the servo's hard stops.
    public static double LIMIT_MARGIN_DEG = 3;

    // Predict the robot pose this far ahead so the servo lag does not show up as aim error.
    // Set to 0 to turn the prediction off.
    public static double LOOKAHEAD_SEC = 0.3;//0.2

    // Ignore position changes smaller than this (the servo's own deadband is ~4 us = 0.002).
    public static double MIN_POSITION_STEP = 0.002;

    // Closer than this to the target the aim angle is unstable, so the turret just holds.
    public static double MIN_TARGET_DISTANCE_IN = 2.0;

    // ================================== STATE ===================================
    private ServoImplEx servoLeft;
    private ServoImplEx servoRight;

    private double targetX = 0;
    private double targetY = 0;

    private double minAngleRad;
    private double maxAngleRad;

    private double lastPosition = Double.NaN;
    private double lastCommandedRad = 0;

    private double desiredAngleDeg   = 0;
    private double commandedAngleDeg = 0;
    private double distanceToTarget  = 0;
    private boolean targetReachable  = true;
    private boolean poseValid        = true;

    // ================================ FUNCTIONS =================================

    /** Call once in init(). Sets up both servos and parks the turret at its zero angle. */
    public void init(HardwareMap hardwareMap) {
        servoLeft  = hardwareMap.get(ServoImplEx.class, SERVO_LEFT_NAME);
        servoRight = hardwareMap.get(ServoImplEx.class, SERVO_RIGHT_NAME);

        PwmControl.PwmRange range = new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US);
        servoLeft.setPwmRange(range);
        servoRight.setPwmRange(range);

        servoLeft.setDirection(REVERSE_LEFT ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        servoRight.setDirection(REVERSE_RIGHT ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        double halfRangeDeg = getTurretRangeDeg() / 2.0 - LIMIT_MARGIN_DEG;
        minAngleRad = -Math.toRadians(halfRangeDeg);
        maxAngleRad =  Math.toRadians(halfRangeDeg);

        center();
    }

    /** Total turret travel the servos allow: 300 deg * 32/35 = about 274 deg. */
    public double getTurretRangeDeg() {
        return SERVO_RANGE_DEG * SERVO_GEAR_TEETH / TURRET_GEAR_TEETH;
    }

    /** Narrow the allowed turret angles (e.g. to protect cables). Never widens past the servo limits. */
    public void setLimitsDeg(double minDeg, double maxDeg) {
        double half = Math.toRadians(getTurretRangeDeg() / 2.0 - LIMIT_MARGIN_DEG);
        minAngleRad = Math.max(-half, Math.toRadians(minDeg));
        maxAngleRad = Math.min(half, Math.toRadians(maxDeg));
    }

    /** Field coordinate to aim at (Pedro coordinates, inches). */
    public void setTarget(double y, double x) {
        targetY = x;
        targetX = y;
    }

    /** Park the turret at its zero angle. */
    public void center() {
        writePosition(CENTER_POSITION, true);
        desiredAngleDeg = 0;
        commandedAngleDeg = 0;
        lastCommandedRad = 0;
    }

    /** Track using position only (no motion prediction). */
    public void update(Pose robotPose) {
        update(robotPose, 0, 0, 0);
    }

    /**
     * Call every loop AFTER follower.update().
     *
     * @param robotPose Pedro pose (inches, radians)
     * @param vx        robot velocity along field X (in/s)
     * @param vy        robot velocity along field Y (in/s)
     * @param omega     robot angular velocity (rad/s)
     */
    public void update(Pose robotPose, double vx, double vy, double omega) {
        // A NaN/infinite pose (localizer not ready) would send garbage to the servos.
        // Hold the last command instead.
        poseValid = Double.isFinite(robotPose.x()) && Double.isFinite(robotPose.y())
                && Double.isFinite(robotPose.heading());
        if (!poseValid) return;
        if (!Double.isFinite(vx)) vx = 0;
        if (!Double.isFinite(vy)) vy = 0;
        if (!Double.isFinite(omega)) omega = 0;

        // Where the robot will be by the time the servos get there.
        double heading = robotPose.heading() + omega * LOOKAHEAD_SEC;
        double robotX  = robotPose.x() + vx * LOOKAHEAD_SEC;
        double robotY  = robotPose.y() + vy * LOOKAHEAD_SEC;

        // Turret pivot in field coordinates (robot offset rotated by robot heading).
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double pivotX = robotX + TURRET_OFFSET_FORWARD_IN * cos - TURRET_OFFSET_LEFT_IN * sin;
        double pivotY = robotY + TURRET_OFFSET_FORWARD_IN * sin + TURRET_OFFSET_LEFT_IN * cos;

        double dx = targetX - pivotX;
        double dy = targetY - pivotY;
        distanceToTarget = Math.hypot(dx, dy);
        if (distanceToTarget < MIN_TARGET_DISTANCE_IN) {
            return; // too close to aim, hold the last command
        }

        // Field angle to the target, converted into the turret's own frame.
        double fieldAngle = Math.atan2(dy, dx);
        double desired = wrap(fieldAngle - heading - Math.toRadians(TURRET_ZERO_OFFSET_DEG));

        double commanded = fitToRange(desired);
        lastCommandedRad = commanded;
        targetReachable = Math.abs(wrap(desired - commanded)) < 1e-6;

        desiredAngleDeg = Math.toDegrees(desired);
        commandedAngleDeg = Math.toDegrees(commanded);

        setTurretAngle(commanded);
    }

    /** Turret angle (rad, CCW from zero) -> servo position through the 32:35 gearing. */
    private void setTurretAngle(double turretAngleRad) {
        double turretDeg = Math.toDegrees(turretAngleRad);
        if (INVERT_TURRET_DIRECTION) turretDeg = -turretDeg;

        // The turret turns slower than the servo, so the servo must turn 35/32 as far.
        double servoDeg = turretDeg * TURRET_GEAR_TEETH / SERVO_GEAR_TEETH;
        double position = CENTER_POSITION + servoDeg / SERVO_RANGE_DEG;

        writePosition(clip(position, 0.0, 1.0), false);
    }

    /** Send the same position to both servos. */
    private void writePosition(double position, boolean force) {
        if (!force && !Double.isNaN(lastPosition)
                && Math.abs(position - lastPosition) < MIN_POSITION_STEP) {
            return;
        }
        servoLeft.setPosition(position);
        servoRight.setPosition(position);
        lastPosition = position;
    }

    /**
     * Pick the turret angle that points at the target and fits inside the travel range.
     * If the target is in the blind zone behind the turret, stay at whichever limit is
     * closest to where the turret already is, so a target sitting right behind the robot
     * cannot make the turret flip between the two limits.
     */
    private double fitToRange(double angleRad) {
        double[] candidates = { angleRad, angleRad - 2 * Math.PI, angleRad + 2 * Math.PI };
        for (double c : candidates) {
            if (c >= minAngleRad && c <= maxAngleRad) return c;
        }
        double travelToMin = Math.abs(lastCommandedRad - minAngleRad);
        double travelToMax = Math.abs(lastCommandedRad - maxAngleRad);
        return travelToMax <= travelToMin ? maxAngleRad : minAngleRad;
    }

    /** Wrap an angle to (-pi, pi]. */
    public static double wrap(double angleRad) {
        return Math.atan2(Math.sin(angleRad), Math.cos(angleRad));
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    // ================================ TELEMETRY =================================
    public double getDesiredAngleDeg()   { return desiredAngleDeg; }
    public double getCommandedAngleDeg() { return commandedAngleDeg; }
    public double getDistanceToTarget()  { return distanceToTarget; }
    public double getServoPosition()     { return lastPosition; }
    /** False when the target is in the blind zone and the turret is pinned at a limit. */
    public boolean isTargetReachable()   { return targetReachable; }
    /** False when the last pose given to update() was NaN/infinite and was ignored. */
    public boolean isPoseValid()         { return poseValid; }
    public double getDistanceFromRobotCenter(Pose robotPose) {
        return distanceBetween(robotPose, targetX, targetY);
    }

    public static double distanceBetween(Pose robotPose, double x, double y) {
        return Math.hypot(x - robotPose.x(), y - robotPose.y());
    }
}