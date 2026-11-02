//package org.firstinspires.ftc.teamcode.robusta.subsystem;
//
//import com.acmerobotics.dashboard.config.Config;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.geometry.Pose;
//import com.pedropathing.math.Vector;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.Servo;
//import com.qualcomm.robotcore.util.Range;
//
//import org.firstinspires.ftc.teamcode.robusta.subsystem.ShooterConstant;
//
//@Config
//public class AutoShooter {
//    public static double kS = 0.013, kV = 0.0015, kP = 0.5, kD = 0.0;
//    public static double TICKS_PER_REV = 28.0, EMA_ALPHA = 0.6;
//
//    // ── VELOCITY COMPENSATION SCALE ──
//    // Higher value = stronger compensation for moving toward/away from goal.
//    public static double VEL_COMP_SCALE = 50.0;
//
//    public static double RPM_OFFSET = 0.0;
//    public static double HOOD_OFFSET = 0.0;
//
//    private final DcMotorEx leftFly, rightFly;
//    private final Servo hoodServo;
//    private double targetRPM = 0.0, filteredRPM = 0.0, lastRPMError = 0.0;
//    private boolean isSpinning = false;
//
//    public AutoShooter(HardwareMap hwMap) {
//        leftFly = hwMap.get(DcMotorEx.class, "shooterLeft");
//        rightFly = hwMap.get(DcMotorEx.class, "shooterRight");
//        hoodServo = hwMap.get(Servo.class, "hood");
//        leftFly.setDirection(DcMotorSimple.Direction.FORWARD);
//        rightFly.setDirection(DcMotorSimple.Direction.REVERSE);
//    }
//
//    public void init() { hoodServo.setPosition(0.0); }
//
//    public void update(Follower follower) {
//        Pose currentPose = follower.getPose();
//        Vector velocity = follower.poseTracker.getVelocity();
//        Pose goal = ShooterConstant.getGoalPose();
//
//        double dx = goal.getX() - currentPose.getX();
//        double dy = goal.getY() - currentPose.getY();
//        double dist = Math.hypot(dx, dy);
//
//        ShooterTable.ShooterParams params = ShooterTable.lookup(dist);
//        hoodServo.setPosition(Range.clip(params.hood + HOOD_OFFSET, 0.0, 1.0));
//
//        // ── RADIAL VELOCITY COMPENSATION ──
//        // Dot product of robot velocity and direction to goal
//        double radialVel = (velocity.getXComponent() * dx + velocity.getYComponent() * dy) / dist;
//        targetRPM = params.rpm - (radialVel * VEL_COMP_SCALE) + RPM_OFFSET;
//
//        if (isSpinning) runPIDF();
//        else { leftFly.setPower(0); rightFly.setPower(0); filteredRPM = 0; lastRPMError = 0; }
//    }
//
//    private void runPIDF() {
//        double currentRPM = (leftFly.getVelocity() / TICKS_PER_REV) * 60.0;
//        filteredRPM = (EMA_ALPHA * currentRPM) + ((1 - EMA_ALPHA) * filteredRPM);
//        double error = targetRPM - filteredRPM;
//        double derivative = error - lastRPMError;
//        lastRPMError = error;
//
//        double power = Range.clip((kS * Math.signum(targetRPM)) + (kV * targetRPM) + (kP * error) + (kD * derivative), 0, 1.0);
//        leftFly.setPower(power);
//        rightFly.setPower(power);
//    }
//
//    public void setSpinning(boolean spinning) { this.isSpinning = spinning; }
//    public double getTargetRPM() { return targetRPM; }
//    public double getCurrentRPM() { return filteredRPM; }
//}