package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;


@Autonomous(name="AprilTag Follow Auto")
public class AprilTagFollowAuto extends LinearOpMode {


    DcMotor LF, RF, LB, RB;
    AprilTagWebcam camera;

    int followID = 21 ; // <<--- SET YOUR TAG ID HERE
    double targetDistanceCM = 100; // Robot will try to keep 50cm away from tag

    @Override
    public void runOpMode() {

        // ======= DRIVE TRAIN SETUP =======


        // ======= CAMERA SYSTEM =======
        camera = new AprilTagWebcam();
        camera.init(hardwareMap, telemetry);

        telemetry.addLine(">>> Ready - press START");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {



            camera.update();
            AprilTagDetection tag = camera.getTagBySpecificId(followID);

            if (tag != null) { // tag seen
                camera.displayDetectionTelemetry(tag);
                double xOffset = tag.center.x - 320;     // image center = 640/2
                double distance = tag.ftcPose.range;

                // ---------------- CONTROL LOGIC ----------------
                   // distance in cm


                // 1. TURN to center tag
                double turn = xOffset * 0.002;  // Tune this gain
                turn = clamp(turn, -0.3, 0.3);

                // 2. MOVE forward/back to maintain distance
                double forward = (distance - targetDistanceCM) * 0.01;
                forward = clamp(forward, -0.35, 0.35);

                drive(forward, turn);

            } else {
                telemetry.addLine("No Tag Found > Stopping");
                telemetry.update();
                camera.drive(0, 0);

            }
        }

        camera.stop(); // stop stream after OpMode ends
    }

    // ======================== HELPER FUNCTIONS ========================
    void drive(double forward, double turn) {
        double left = forward + turn;
        double right = forward - turn;

        LF.setPower(left);
        LB.setPower(left);
        RF.setPower(right);
        RB.setPower(right);
    }

    double clamp(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}