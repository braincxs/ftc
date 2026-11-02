package org.firstinspires.ftc.teamcode.decode;


import static java.lang.Math.abs;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.test.Pidfone;
import org.firstinspires.ftc.teamcode.test.Shooter;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;


@Config
@TeleOp
public class redtest extends OpMode {

    private bluemotor robot = new bluemotor();

    private Pidfone onemotor;

    boolean tagFollowMode = false;
    public static int followID = 24;
    public static double TARGET_DISTANCE_CM = 480;
    final double DISTANCE_DEADBAND_CM = 5.0;
    private ElapsedTime timer = new ElapsedTime();
    double intakePower = 0;
    double angle;
    // Drive commands
    double forwardCmd = 0;
    double strafeCmd = 0;
    double rotateCmd = 0;
    public static double RkP =  0.012;
    double lastError = 0;
    public static double RkD =0,PD=0;
    double curTime = 0;
    double lastTime = 0;
    double forwardDistance;
    public static double intP=0.5;
    boolean lastTargetVelT;
    boolean targetVelT;
    public static double error;
    private Shooter shooter;
    boolean lastRightBumper;
    boolean triggerWasActive = false;
    public static double triggervalue;
    boolean triggeractive = triggervalue >0.5;
    boolean currenttrigger;
    boolean lasttrigger;
    boolean intakeS;
    public static double camangle=-1;
    boolean hasBliped = false;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        onemotor = new Pidfone(hardwareMap);
        robot.init(hardwareMap, telemetry);
        telemetry.addLine("Ready");
        telemetry.update();
        tagFollowMode=true;
        // 📡 Send telemetry to both Driver Hub + Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        shooter.setTarget(Shooter.TARGET_VEL);
        onemotor.setTarget(Pidfone.TARGET_VEL);
    }
    public void start(){
        resetRuntime();
        curTime=getRuntime();
    }


    @Override
    public void loop() {
        if (triggeractive && !triggerWasActive) {
            gamepad1.rumbleBlips(2);
        }
        if (!triggeractive) {
            gamepad1.stopRumble();
        }
        triggerWasActive = triggeractive;
        forwardCmd = -gamepad2.left_stick_y;
        strafeCmd  = gamepad2.left_stick_x;
        rotateCmd  = gamepad2.right_stick_x;
        robot.updateAprilTagDetections();
        shooter.setTarget(bluemotor.flywheelSpeedT(forwardDistance));
        onemotor.setTarget(bluemotor.flywheelSpeedB(forwardDistance));

        AprilTagDetection tag = robot.getTagBySpecificId(followID);
        targetVelT = (shooter.getRightVel() > Shooter.TARGET_VEL-150);
        lastTargetVelT = targetVelT;

        if ((gamepad1.a || gamepad2.a) && tag != null) {

            forwardDistance = tag.ftcPose.range;
            // ROTATION: Use Bearing (degrees) instead of pixels
            error = tag.ftcPose.bearing-camangle;
            double currentTime = getRuntime();
            double dT = currentTime - lastTime;

            double dTerm = (dT > 0) ? ((error - lastError) / dT) * RkD : 0;
            rotateCmd = -Range.clip((error * RkP) + dTerm, -0.7, 0.7);
            lastError = error;
            lastTime = currentTime;

            // DISTANCE: Use Range
            double distanceError = tag.ftcPose.range - TARGET_DISTANCE_CM;
            robot.drive(forwardCmd,strafeCmd,rotateCmd);
            if (abs(distanceError) > DISTANCE_DEADBAND_CM) {
                forwardCmd = Range.clip(distanceError * PD, -0.5, 0.5);
            } else {
                // If tag lost while holding A, reset PID vars
                lastError = 0;
            }
        }
        else {robot.driveFieldRelative(forwardCmd,strafeCmd,rotateCmd);}
        shooter.update();
        onemotor.update();

        if (gamepad1.left_trigger>0.3){
            shooter.start();
            onemotor.start();
        }else {
            shooter.stop();
            onemotor.stop();}

        if (gamepad1.right_trigger > 0.5) {
            angle = 0.8;
            if (timer.milliseconds() < 500) {
                intakePower = 0;
            } else {
                intakePower = intP;
            }
        } else if (gamepad1.right_bumper) {
            intakePower = -0.5; // Outtake G1
            angle = 0.5;
        } else if (gamepad2.right_trigger > 0.5) {
            intakePower = 1.0; // Full power intake G2

        } else if (gamepad2.right_bumper) {
            intakePower = -0.5; // Full power outtake G2
            angle = 0.5;
        } else {
            // ONLY reset to zero if NO buttons are pressed
            intakePower = 0;
            angle = 0.5;
            timer.reset();
        }

        if (gamepad1.dpadDownWasPressed()){
            bluemotor.flywheeloffsetT +=50;
        }
        if (gamepad1.dpadUpWasPressed()){
            bluemotor.flywheeloffsetT -=50;
        }if (gamepad1.dpadRightWasPressed()){
            bluemotor.flywheeloffsetB +=50;
        }if (gamepad1.dpadLeftWasPressed()){
            bluemotor.flywheeloffsetB -=50;
        }

        if (gamepad2.dpadRightWasPressed()){
            camangle += 2;
        }
        if (gamepad2.dpadLeftWasPressed()){
            camangle -= 2;
        }



        robot.setIntake(intakePower);
        robot.setadj(angle);

        // ----------------------------
        // IMU RESET
        // ----------------------------
        if (gamepad2.y) robot.setImu();
        if (Math.abs(error) < 5) {
            if (!hasBliped) {
                gamepad2.rumbleBlips(2);
                hasBliped = true;
            }
        } else {
            // If we move out of the "target zone," stop rumbling and reset the flag
            gamepad2.stopRumble();
            hasBliped = false;
        }

        if (shooter.getRightVel()>Shooter.TARGET_VEL-200){
            gamepad1.rumble(2000);
        }else {
            gamepad1.stopRumble();
        }
        // Manual tuning

        telemetry.addData("current distance",forwardDistance);
        telemetry.addData("error",error);
        telemetry.addData("At Speed", shooter.isAtSpeed() ? "READY ✓" : "SPINNING UP");
        telemetry.addData("top motor vel", "%.0f", shooter.getRightVel());
        telemetry.addData("bottom motor vel", "%.0f", onemotor.getTopVel());
        telemetry.addData("Target Top", "%.0f", Pidfone.TARGET_VEL);
        telemetry.addData("Target Bottom", "%.0f",Shooter.TARGET_VEL);
//        telemetry.addData("Target Top", "%.0f", powerT);
//        telemetry.addData("Target Bottom", "%.0f",powerB);
        // ----------------------------
        // ----------------------------
        telemetry.addData("Tag Follow", tagFollowMode);
        telemetry.addData("Target top motor",bluemotor.flywheeloffsetT);
        telemetry.addData("Target bottom motor", bluemotor.flywheeloffsetB);
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stopVision();
        shooter.stop();
    }

}
