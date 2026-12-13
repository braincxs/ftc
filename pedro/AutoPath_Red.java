package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath_Red", group = "Autonomous")
public class AutoPath_Red extends OpMode {

    private Follower follower;

    private final PoseFactory p = PoseFactory.degrees();

    // ---------- Poses ----------
    private final Pose startPose = p.of(56, 8, 90);

    private final Pose path1End = p.of(8.8506, 9.2059, 180);

    private final Pose point2Start = p.of(8.8506, 9.2059, 180);
    private final Pose point2 = p.of(45.9961, 130.7143, 90);
    private final Pose point2Control1 = p.of(17.7537, 47.3543, 0);

    private final Pose point3Start = p.of(45.9961, 130.7143, 90);
    private final Pose point3 = p.of(10.6281, 46.2185, 180);
    private final Pose point3Control1 = p.of(31.0427, 116.7942, 0);
    private final Pose point3Control2 = p.of(20.5699, 50.554, 0);

    private final Pose point4Start = p.of(10.6281, 46.2185, 180);
    private final Pose point4 = p.of(61.8237, 6.5963, 270);
    private final Pose point4Control1 = p.of(31.9906, 31.0268, 0);

    private final Pose point5 = p.of(58.0296, 107.3801, 270);
    private final Pose point5Control1 = p.of(82.3917, 43.0872, 0);
    private final Pose point5Control2 = p.of(75.8377, 90.8915, 0);

    private final Pose point6 = p.of(62.6414, 8.2316, 270);
    private final Pose point6Control1 = p.of(85.0069, 80.5939, 0);
    private final Pose point6Control2 = p.of(72.8015, 36.5527, 0);

    // ---------- Paths ----------
    private Path path1() {
        return line(startPose, path1End).constant(path1End);
    }

    private Path path2() {
        return curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    private Path path3() {
        return curve(point3Start, point3Control1, point3Control2, point3).linear(point3Start, point3);
    }

    private Path path4() {
        return curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    private Path path5() {
        return curve(point4, point5Control1, point5Control2, point5).constant(point5);
    }

    private Path path6() {
        return curve(point5, point6Control1, point6Control2, point6).constant(point6);
    }

    private Command waitSec(double seconds) {
        return waitMs((long) (seconds * 1000));
    }

    // ---------- Routine ----------
    private Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                waitSec(2),/*
                intake starts here
                */
                follow(follower, path2()),
                waitSec(4),
                follow(follower, path3()),
                waitSec(2),/*
                intake stops here
                */
                follow(follower, path4()),
                waitSec(2),
                follow(follower, path5()),
                follow(follower, path6())
        );
    }

    // ---------- OpMode ----------
    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());

        if (follower.currentPath() != null) {
            telemetry.addData("Distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }

        telemetry.update();
    }
}