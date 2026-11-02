package org.firstinspires.ftc.teamcode.decode.pedroPathing;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.bylazar.telemetry.PanelsTelemetry;

import org.firstinspires.ftc.teamcode.decode.bluemotor;
import org.firstinspires.ftc.teamcode.test.Pidfone;
import org.firstinspires.ftc.teamcode.test.Shooter;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.PathChain;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous()
@Configurable // Panels
public class blueall extends OpMode {
    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    public Follower follower; // Pedro Pathing follower instance
    private int pathState; // Current autonomous path state (state machine)
    private Paths paths; // Paths defined in the Paths class
    private Shooter shooter;
    private Pidfone botmotor;
    private bluemotor robot;
    double angle,intpower;
    public static double topvel,botvel;
    int state;
    private ElapsedTime timer = new ElapsedTime();


    @Override
    public void init() {

        shooter = new Shooter(hardwareMap);
        botmotor = new Pidfone(hardwareMap);
        robot = new bluemotor();
        robot.init(hardwareMap,telemetry);
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(57.1, 9.3, Math.toRadians(90)));

        paths = new Paths(follower); // Build paths
        timer.reset();

        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void loop() {
        follower.update(); // Update Pedro Pathing
        pathState = autonomousPathUpdate(); // Update autonomous state machine

        // Log values to Panels and Driver Station
        panelsTelemetry.debug("Path State", pathState);
        panelsTelemetry.debug("X", follower.getPose().getX());
        panelsTelemetry.debug("Y", follower.getPose().getY());
        panelsTelemetry.debug("Heading", follower.getPose().getHeading());
        panelsTelemetry.update(telemetry);
        shooter.update();
        botmotor.update();
    }

    @Override
    public void start() {
        state = 0;
        follower.followPath(paths.strsht);
    }

    public static class Paths {
        public PathChain strsht;
        public PathChain int1;
        public PathChain int1d;
        public PathChain sht1;
        public PathChain int2;
        public PathChain int2d;
        public PathChain sht2;
        public PathChain int3;
        public PathChain int3d;
        public PathChain sht3;
        public PathChain end;

        public Paths(Follower follower) {
            strsht = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(57.100, 9.300),
                                    new Pose(56.000, 14.000)
                            )
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(90), Math.toRadians(113))
                    .build();

            int1 = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(56.000, 14.000),
                                    new Pose(45.500, 35.500)
                            )
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(113), Math.toRadians(0))
                    .build();

            int1d = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(45.500, 35.500),
                                    new Pose(18.500, 35.500)
                            )
                    )
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            sht1 = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(18.500, 35.500),
                                    new Pose(56.800, 19.500)
                            )
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(117))
                    .build();

            int2 = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(56.800, 19.500),
                                    new Pose(45.500, 59.500)
                            )
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(117), Math.toRadians(0))
                    .build();

            int2d = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(45.500, 59.500),
                                    new Pose(18.600, 59.500)
                            )
                    )
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            sht2 = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(18.600, 59.500),
                                    new Pose(56.800, 19.500)
                            )
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(117))
                    .build();

            int3 = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(56.800, 19.500),
                                    new Pose(45.500, 84.000)
                            )
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(117), Math.toRadians(0))
                    .build();

            int3d = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(45.500, 84.000),
                                    new Pose(18.500, 84.000)
                            )
                    )
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            sht3 = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(18.500, 84.000),
                                    new Pose(55.000, 79.100)
                            )
                    )
                    .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(140))
                    .build();

            end = follower.pathBuilder()
                    .addPath(
                            new BezierLine(
                                    new Pose(55.000, 79.100),
                                    new Pose(42.600, 79.800)
                            )
                    )
                    .setConstantHeadingInterpolation(Math.toRadians(135))
                    .build();
        }
    }


    public int autonomousPathUpdate() {
        shooter.setTarget(topvel);
        botmotor.setTarget(botvel);
        robot.setadj(angle);
        robot.setIntake(intpower);
        switch (pathState) {


            // ================= START =================
            case 0:
                follower.followPath(paths.strsht);
                pathState++;
                angle=0.5;
                topvel = 600;
                botvel = 1600;
                shooter.start();
                botmotor.start();
                timer.reset();
                break;
            // ================= PATH 2 =================

            case 1:
                if (!follower.isBusy()) {
                    if (timer.milliseconds() < 1500) {
                        angle=1;
                    } else if (timer.milliseconds() < 3000) {
                        intpower=0.5;
                    } else {
                        intpower=0;
                        angle=0.5;
                        shooter.stop();
                        botmotor.stop();
                        pathState++;
                    }
                }
                break;
            case 2:
                if (!follower.isBusy()) {
                    follower.followPath(paths.int1);
                    pathState++;

                }
                break;

            case 3:
                if (!follower.isBusy()) {
                    follower.followPath(paths.int1d);
                    pathState++;
                    follower.setMaxPower(0.8);
                    intpower=0.8;
                }
                break;
            case 4:
                if (!follower.isBusy()) {
                    follower.followPath(paths.sht1);
                    follower.setMaxPower(1);
                    intpower=0;
                    topvel = 600;
                    botvel = 1550;
                    shooter.start();
                    botmotor.start();
                    timer.reset();
                    pathState++;
                }
                break;
            case 5:
                if(!follower.isBusy()){
                    timer.reset();
                    pathState++;
                }
                break;

            case 6:
                if (!follower.isBusy()) {
                    if (timer.milliseconds() < 1000) {
                        angle=1;
                    } else if (timer.milliseconds() < 3500) {
                        intpower=0.5;
                    } else {
                        intpower=0;
                        angle=0.5;
                        shooter.stop();
                        botmotor.stop();
                        pathState++;
                    }
                }
                break;

            case 7:
                if (!follower.isBusy()) {
                    follower.followPath(paths.int2);
                    pathState++;
                }
                break;
            case 8:
                if (!follower.isBusy()) {
                    follower.followPath(paths.int2d);
                    intpower=0.8;
                    pathState++;
                }
                break;


            case 9:
                if (!follower.isBusy()) {
                    follower.followPath(paths.sht2);
                    shooter.start();
                    botmotor.start();
                    intpower=0;
                    topvel=600;
                    botvel=1600;
                    pathState++;

                }
                break;

            case 10:
                if (!follower.isBusy()){
                    timer.reset();
                    pathState++;//a
                }
                break;
            case 11:
                if (!follower.isBusy()) {
                    if (timer.milliseconds() < 1000) {
                        angle=1;
                    } else if (timer.milliseconds() < 3500) {
                        intpower=0.5;
                    } else {
                        intpower=0;//a
                        angle=0.5;
                        shooter.stop();
                        botmotor.stop();
                        pathState++;
                    }
                }
                break;

            case 12:
                if (!follower.isBusy()) {
                    follower.followPath(paths.int3);
                    pathState++;
                }
                break;

            case 13:
                if (!follower.isBusy()) {
                    follower.followPath(paths.int3d);
                    intpower=0.8;
                    follower.setMaxPower(0.8);
                    pathState++;
                }
                break;

            case 14:
                if (!follower.isBusy()) {
                    follower.setMaxPower(1);
                    robot.setIntake(0);
                    follower.followPath(paths.sht3);
                    shooter.start();
                    botmotor.start();
                    intpower=0;
                    topvel=2000;
                    botvel=0;
                    pathState++;
                }
                break;
            case 15:
                if (!follower.isBusy()){
                    timer.reset();//a
                    pathState++;
                }
                break;

            case 16:
                if (!follower.isBusy()) {
                    if (timer.milliseconds() < 1000) {
                        angle=1;
                    } else if (timer.milliseconds() < 3500) {
                        intpower=0.5;
                    } else {
                        intpower=0;
                        angle=0.5;//a
                        shooter.stop();
                        botmotor.stop();
                        pathState++;
                    }
                }
                break;
            case 17:
                if (!follower.isBusy()) {
                    follower.followPath(paths.end);
                    pathState++;
                }
                break;

        }
            return pathState;

        }

    }
