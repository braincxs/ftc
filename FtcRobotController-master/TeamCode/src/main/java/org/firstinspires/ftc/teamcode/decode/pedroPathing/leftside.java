package org.firstinspires.ftc.teamcode.decode.pedroPathing;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.decode.decodemotor;

@Autonomous
@Configurable // Panels
public class leftside extends OpMode {

    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    public Follower follower; // Pedro Pathing follower instance
    private int pathState; // Current autonomous path state (state machine)
    private Paths paths; // Paths defined in the Paths class
    private ElapsedTime timer = new ElapsedTime();
    double vct;
    double vcb;
    double angle;
    double IntP;

    decodemotor drive = new decodemotor();


    @Override
    public void init() {
        // Initialize Panels Telemetry
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        drive.init(hardwareMap, telemetry);
        telemetry.addLine("Ready");
        telemetry.update();
        timer.reset();

        // Initialize Pedro Pathing Follower and set starting pose
        follower = oldc.createFollower(hardwareMap);
        // Note: The starting pose (72, 8, 90 deg) is likely on the field wall.
        // Ensure this matches your robot's starting position for this path set.
        follower.setStartingPose(new Pose(20.9, 121.5,Math.toRadians(144)));


        paths = new Paths(follower); // Build paths

        // Set initial state
        pathState = 0;

        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
        follower.setMaxPower(1);


    }

    @Override
    public void loop() {
        // Must update the follower every loop iteration for movement
        follower.update();



        // Run the state machine and update the current state
        pathState = autonomousPathUpdate();

        // Log values to Panels and Driver Station
        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.debug("X", follower.getPose().getX());
        panelsTelemetry.debug("Y", follower.getPose().getY());
        panelsTelemetry.debug("Heading (deg)", Math.toDegrees(follower.getPose().getHeading()));
        panelsTelemetry.update(telemetry);


    }

    public static class Paths {
        public PathChain strsht;
        public PathChain int1;
        public PathChain int1d;
        public PathChain int1sht;
        public PathChain int2;
        public PathChain int2d;
        public PathChain int2sht;
        public PathChain end;

        public Paths(Follower follower) {
            strsht = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(57.400, 9.300),

                                    new Pose(59.500, 17.500)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(115))

                    .build();

            int1 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(59.500, 17.500),

                                    new Pose(51.500, 36.000)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(115), Math.toRadians(0))

                    .build();

            int1d = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(51.500, 36.000),

                                    new Pose(20.000, 36.000)
                            )
                    ).setConstantHeadingInterpolation(Math.toRadians(0))

                    .build();

            int1sht = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(20.000, 36.000),

                                    new Pose(59.500, 17.500)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(105))

                    .build();

            int2 = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(59.500, 17.500),

                                    new Pose(51.500, 59.500)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(105), Math.toRadians(0))

                    .build();

            int2d = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(51.500, 59.500),

                                    new Pose(20.000, 59.500)
                            )
                    ).setConstantHeadingInterpolation(Math.toRadians(0))

                    .build();

            int2sht = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(20.000, 59.500),

                                    new Pose(59.500, 17.500)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(115))

                    .build();

            end = follower.pathBuilder().addPath(
                            new BezierLine(
                                    new Pose(59.500, 17.500),

                                    new Pose(32.000, 63.000)
                            )
                    ).setLinearHeadingInterpolation(Math.toRadians(115), Math.toRadians(180))

                    .build();
        }
    }



    // State machine to execute the paths sequentially
    public int autonomousPathUpdate() {

        drive.setIntake(IntP);
        drive.setShooterT(vct);
        drive.setShooterB(vcb);
        drive.setadj(angle);
        telemetry.addData("time",timer.seconds());
        switch (pathState) {

            case 0:
                // Initial state: Start following the first path
                follower.followPath(paths.strsht);
                panelsTelemetry.debug("shooting");
                // Move to next state
                follower.setMaxPower(0.8);
                vct = 0;
                vcb = 0;
                angle = 0.35;
                pathState++;
                break;
            case 1:
                panelsTelemetry.debug("State 1");
                if (!follower.isBusy()) {
                    timer.reset();
                    pathState++;
                }
                break;

            case 2:
                if (timer.milliseconds() < 2500) {
                    // Phase 1: spin shooters
                    vct = 700;
                    vcb = 1100;
                    angle=0.35 ;
                    IntP=0;
                }

                else if (timer.milliseconds() < 3000) {
                    // Phase 2: angle + intake
                    angle = 1;

                }else if (timer.milliseconds() < 8000) {
                    // Phase 2: angle + intake
                    IntP = 0.6;
                }
                else {
                    // Phase 3: reset and move on
                    angle = 0.35;
                    vct = 0;
                    vcb = 0;
                    IntP = 0;

                    pathState++;   // OR pathState++; choose ONE
                    timer.reset();
                }
                break;
//            case 2:
//                double time = timer.milliseconds(); // Capture time once per loop for consistency
//
//                if (time < 2500) {
//                    // Phase 1: Prep Shooters
//                    vct = 700;
//                    vcb = 1100;
//                    angle = 1;
//                    IntP = 0;
//                }
//                else if (time < 8000) {
//                    // Phase 2: Shooting & Intaking (Angle MUST be 1 here)
//                    vct = 700;
//                    vcb = 1100;
//                    angle = 1.0; // This will now stay 1.0 from 2500ms to 8000ms
//
//                    // Use a nested if to trigger intake slightly later (at 3500ms)
//                    if (time > 3500) {
//                        IntP = 0.5;
//                    } else {
//                        IntP = 0;
//                    }
//                }
//                else {
//                    // Phase 3: Cleanup and Exit
//                    vct = 0;
//                    vcb = 0;
//                    angle = 0.35;
//                    IntP = 0;
//                    pathState++;
//                    timer.reset();
//                }
//                break;
//            case 2:
//                if (!follower.isBusy()) {
//                    // Phase 1: spin shooter
//                    vct = 700;
//                    vcb = 1100;
//                    angle=0.35;
//                    IntP=0;
//                    pathState++;
//                    timer.reset();
//                }break;
//            case 3:
//                if (timer.milliseconds() < 500) {
//                    // Phase 2: angle + intake
//                    angle = 1;
//                    vct = 700;
//                    vcb = 1100;
//
//                }else if (timer.milliseconds() < 3000) {
//                    // Phase 2: angle + intake
//                    IntP = 0.5;
//                    angle =1;
//                }
//                else {
//                    // Phase 3: reset and move on
//                    angle = 0.35;
//                    vct = 0;
//                    vcb = 0;
//                    IntP = 0;
//
//                    pathState ++;   // OR pathState++; choose ONE
//                    timer.reset();
//                }
//                break;
//            case 2:
//
//
//                if (timer.milliseconds() < 2500) {
//                    // Phase 1: Spin up shooters, keep intake off, keep angle low
//                    vct = 700;
//                    vcb = 1100;
//                    angle = 0.35;
//                    IntP = 0;
//                }
//                else if (timer.milliseconds() < 8000) {
//                    // Phase 2: Maintain shooter speed, change angle AND start intake
//                    // Combined the 3500 and 8000 blocks for smoother performance
//                    vct = 700;
//                    vcb = 1100;
//                    drive.setadj(1);
//
//                    // Only start intake after 3.5 seconds
//                    if (timer.milliseconds() > 3500) {
//                        IntP = 0.5;
//                    }
//                }
//                else {
//                    // Phase 3: Final Reset and Transition
//                    angle = 0.35;
//                    vct = 0;
//                    vcb = 0;
//                    IntP = 0;
//
//                    pathState++;
//                    timer.reset(); // Prepare timer for Case 3
//                }
//                break;

//            case 3:
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 5", "Path 5 Complete. Starting Path 6 (Parking/Cycle).");
//                    follower.followPath(paths.int1);
//                    angle=0.35;
//                    pathState++; // Move to next state
//                }
//                break;


//            case 4:
//
//                // Wait for Path 2 to finish, then start Path 3.
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 2", "Path 2 Complete. Starting Path 3.");
//                    follower.followPath(paths.int1d);
//                    follower.setMaxPower(0.4);
//                    IntP = 1;
//                    angle=0.35;
//                    timer.reset();
//                    pathState++; // Move to next state
//                }
//                break;
//
//
//            case 5:
//                // Wait for Path 3 to finish, then start Path 4 (for parking or cycling).
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 3", "Path 3 Complete. Starting Path 4 (Parking/Cycle).");
//                    follower.followPath(paths.int1sht);
//                    follower.setMaxPower(1);
//                    IntP=0;
//                    vct = 500;
//                    vcb = 500;
//                    angle=0.35;
//                    pathState++; // Move to next state
//                }
//                break;
//            case 6:
//                if (!follower.isBusy()){
//                    timer.reset();
//                    pathState++;
//                }
//
//            case 7:
//                if (timer.milliseconds() < 2000 &&! follower.isBusy()) {
//                    // Phase 1: spin shooters
//                    vct = 700;
//                    vcb = 1100;
//                    angle=0.35;
//                    IntP=0;
//                }
//                else if (timer.milliseconds() < 3000) {
//                    // Phase 2: angle + intake
//                    angle = 1;
//                    IntP = 0.5;
//                }
//                else {
//                    // Phase 3: reset and move on
//                    angle = 0.35;
//                    vct = 0;
//                    vcb = 0;
//                    IntP = 0;
//
//                    pathState++;   // OR pathState++; choose ONE
//                    timer.reset();
//                }
//                break;
//            case 8:
//                // Wait for Path 3 to finish, then start Path 4 (for parking or cycling).
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 5", "Path 5 Complete. Starting Path 6 (Parking/Cycle).");
//                    follower.followPath(paths.int2);
//                    angle=0.35;
//                    pathState++; // Move to next state
//                }
//                break;
//            case 9:
//                // Wait for Path 3 to finish, then start Path 4 (for parking or cycling).
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 6", "Path 6 Complete. Starting Path 7 (Parking/Cycle).");
//                    follower.followPath(paths.int2d);
//                    follower.setMaxPower(0.4);
//                    angle=0.35;
//                    IntP=1;
//                    pathState++; // Move to next state
//                }
//                break;
//            case 10:
//                // Wait for Path 3 to finish, then start Path 4 (for parking or cycling).
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 7", "Path 7 Complete. Starting Path 8 (Parking/Cycle).");
//                    follower.followPath(paths.int2sht);
//                    follower.setMaxPower(1);
//                    IntP=0;
//                    vct=500;
//                    vcb=500;
//                    pathState++; // Move to next state
//                }
//                break;
//
//            case 11:
//                if (!follower.isBusy()){
//                    timer.reset();
//                    pathState++;
//                }
//                break;
//
//            case 12:
//                if (timer.milliseconds() < 2000 &&! follower.isBusy()) {
//                    // Phase 1: spin shooters
//                    vct = 870;
//                    vcb = 1100;
//                    angle=0.35;
//                    IntP=0;
//                }
//                else if (timer.milliseconds() < 3000) {
//                    // Phase 2: angle + intake
//                    angle = 1;
//                    IntP = 0.5;
//                }
//                else {
//                    // Phase 3: reset and move on
//                    angle = 0.35;
//                    vct = 0;
//                    vcb = 0;
//                    IntP = 0;
//
//                    pathState++;
//                    timer.reset();
//                }
//                break;
//
//            case 13:
//                // Wait for Path 3 to finish, then start Path 4 (for parking or cycling).
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 8", "Path 8 Complete. Starting Path 9 (Parking/Cycle).");
//                    follower.followPath(paths.int2sht);
//                    angle=0.35;
//                    pathState++; // Move to next state
//                }
//                break;
//
//            case 14:
//                // Wait for Path 3 to finish, then start Path 4 (for parking or cycling).
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 9", "Path 9 Complete. Starting Path 10 (Parking/Cycle).");
//                    follower.followPath(paths.int3d);
//                    follower.setMaxPower(0.4);
//                    angle=0.35;
//                    IntP=1;
//                    pathState++; // Move to next state
//                }
//                break;
//
//            case 15:
//                // Wait for Path 3 to finish, then start Path 4 (for parking or cycling).
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 10", "Path 10 Complete. Starting Path 11 (Parking/Cycle).");
//                    follower.followPath(paths.int3sht);
//                    follower.setMaxPower(1);
//                    IntP=0;
//                    angle=0.35;
//                    pathState++; // Move to next state
//                    timer.reset();
//                }
//                break;
//            case 16:
//                if (!follower.isBusy()){
//                    timer.reset();
//                    pathState++;
//                }//a
//                break;
//
//            case 17:
//                if (timer.milliseconds() < 2000 &&! follower.isBusy()) {
//                    // Phase 1: spin shooters
//                    vct = 800;
//                    vcb = 1100;
//                    angle=0.35;//c
//                    IntP=0;
//                }
//                else if (timer.milliseconds() < 3000) {
//                    // Phase 2: angle + intake
//                    angle = 1;
//                    IntP = 0.5;
//                }
//                else {
//                    // Phase 3: reset and move on
//                    angle = 0.35;
//                    vct = 0;
//                    vcb = 0;
//                    IntP = 0;
//
//                    pathState++;
//                    timer.reset();
//                }
//                break;
//
//            case 18:
//                // Wait for Path 3 to finish, then start Path 4 (for parking or cycling).
//                if (!follower.isBusy()) {
//                    // Add subsystem actions here
//                    panelsTelemetry.debug("State 11", "Path 11 Complete. Starting Path  (Parking/Cycle).");
//                    follower.followPath(paths.end);
//                    follower.setMaxPower(1);
//                    angle=0.35;
//                    IntP=0;
//                    pathState++; // Move to next state
//                }
//                break;
//            case 19:
//                // Wait for Path 4 to finish.
//                if (!follower.isBusy()) {
//                    // Final action complete. Stop OpMode.
//                    panelsTelemetry.debug("State 11", "Path 11 Complete. Autonomous Finished.");
//                    pathState++; // Set to DONE state
//                }
//                break;
//
//
//
            case 20:
                // DONE state
                requestOpModeStop();
                break;

            default:
                // Should not happen, but good practice to handle.
                panelsTelemetry.debug("State Error", "Entered undefined state " + pathState);
                requestOpModeStop();
                break;
        }

        return pathState;
    }
}