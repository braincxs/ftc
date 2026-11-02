package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;


@TeleOp
public class CameraOpmode extends OpMode {

    AprilTagWebcam camera = new AprilTagWebcam();
    boolean y = false;


    int followID = 20; // <<--- SET YOUR TAG ID HERE
    double targetDistanceCM = 100; // Robot will try to keep 50cm away from tag

    public void init(){

        camera.init(hardwareMap, telemetry);
    }
    @Override
    public void loop(){
        telemetry.update();
        if (gamepad1.yWasPressed()){
            y = true;
        }
        else if (gamepad1.xWasPressed()) {
            y = false;
        }

        if (y == true) {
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
                turn = camera.clamp(turn, -0.3, 0.3);

                // 2. MOVE forward/back to maintain distance
                double forward = (distance - targetDistanceCM) * 0.01;
                forward = camera.clamp(forward, -0.35, 0.35);

                camera.drive(forward, turn);

            } else {
                telemetry.addLine("No Tag Found > Stopping");
                telemetry.update();
                camera.drive(0, 0);

            }
        }else if (y == false){
            camera.stop();
        }
        else{
            camera.stop();
        }
    }



    }



    // ======================== HELPER FUNCTIONS ========================



