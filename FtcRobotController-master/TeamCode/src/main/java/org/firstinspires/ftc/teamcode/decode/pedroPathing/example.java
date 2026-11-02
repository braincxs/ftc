package org.firstinspires.ftc.teamcode.decode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.JavaUtil;

@TeleOp(name = "testcontrol (Blocks to Java)")
public class example extends LinearOpMode {

    private DcMotor motor3, motor4, motor6, motor0, motor7, motor1, motor5;
    private Servo servo9, servo6, servo5, servo3, servo0, servo11, servo4, servo8, servo7;
    private CRServo motor8;

    private enum ServoSequence {
        NONE,
        RUNNING_SAMPLE_PICKUP,
        OUTAKE_RESET,
        SCORE_SEQUENCE_Y,
        RESET_ARMS_A,
        SCORE_SEQUENCE_START,
        DROP_SEQUENCE_B,
        INTAKE_SCORE_UP
    }

    private ServoSequence currentSequence = ServoSequence.NONE;
    private int sequenceStage = 0;
    private ElapsedTime sequenceTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        motor3 = hardwareMap.get(DcMotor.class, "motor 3");
        motor4 = hardwareMap.get(DcMotor.class, "motor 4");
        motor6 = hardwareMap.get(DcMotor.class, "motor 6");
        motor0 = hardwareMap.get(DcMotor.class, "motor 0");
        motor7 = hardwareMap.get(DcMotor.class, "motor 7");
        motor1 = hardwareMap.get(DcMotor.class, "motor 1");
        motor5 = hardwareMap.get(DcMotor.class, "motor 5");

        servo9 = hardwareMap.get(Servo.class, "servo 9");
        servo6 = hardwareMap.get(Servo.class, "servo 6");
        servo5 = hardwareMap.get(Servo.class, "servo 5");
        servo3 = hardwareMap.get(Servo.class, "servo 3");
        servo0 = hardwareMap.get(Servo.class, "servo 0");
        servo11 = hardwareMap.get(Servo.class, "servo 11");
        servo4 = hardwareMap.get(Servo.class, "servo 4");
        servo8 = hardwareMap.get(Servo.class, "servo 8");
        servo7 = hardwareMap.get(Servo.class, "servo 7");

        motor8 = hardwareMap.get(CRServo.class, "motor 8");

        motor3.setDirection(DcMotor.Direction.REVERSE);
        motor4.setDirection(DcMotor.Direction.REVERSE);
        motor6.setDirection(DcMotor.Direction.REVERSE);
        servo9.setDirection(Servo.Direction.REVERSE);
        servo6.setDirection(Servo.Direction.REVERSE);
        motor6.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor6.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();

        if (opModeIsActive()) {
            servo5.setPosition(0.12);
            servo6.setPosition(0.12);
            servo9.setPosition(0.9);
            servo3.setPosition(0.9);
            servo0.setPosition(0);
            servo11.setPosition(0);
            servo4.setPosition(0.3);

            while (opModeIsActive()) {
                telementry();
                turn_intake();
                horizontal_lift();
                movement();
                sets();                 // triggers sequence
                updateServoSequence(); // processes sequence over time
                vertical_lift();
                telemetry.update();
            }
        }
    }

    private void sets() {
        if (gamepad1.y && currentSequence == ServoSequence.NONE) {
            currentSequence = ServoSequence.RUNNING_SAMPLE_PICKUP;
            sequenceStage = 0;
            sequenceTimer.reset();
        }

        if ((gamepad2.a || gamepad1.dpad_down) && currentSequence == ServoSequence.NONE) {
            currentSequence = ServoSequence.OUTAKE_RESET;
            sequenceStage = 0;
            sequenceTimer.reset();
        }

        if (gamepad2.y && currentSequence == ServoSequence.NONE) {
            currentSequence = ServoSequence.SCORE_SEQUENCE_Y;
            sequenceStage = 0;
            sequenceTimer.reset();
        }

        if (gamepad1.a && currentSequence == ServoSequence.NONE) {
            currentSequence = ServoSequence.RESET_ARMS_A;
            sequenceStage = 0;
            sequenceTimer.reset();
        }

        if (gamepad2.start && currentSequence == ServoSequence.NONE) {
            currentSequence = ServoSequence.SCORE_SEQUENCE_START;
            sequenceStage = 0;
            sequenceTimer.reset();
        }

        if (gamepad2.b && currentSequence == ServoSequence.NONE) {
            currentSequence = ServoSequence.DROP_SEQUENCE_B;
            sequenceStage = 0;
            sequenceTimer.reset();
        }

        if (gamepad1.dpad_up && currentSequence == ServoSequence.NONE) {
            currentSequence = ServoSequence.INTAKE_SCORE_UP;
            sequenceStage = 0;
            sequenceTimer.reset();
        }

        if (gamepad2.dpad_right) {
            servo4.setPosition(0.45);
        }

        if (gamepad2.x) {
            servo4.setPosition(0.63);
            servo3.setPosition(0.58);
            servo9.setPosition(0.58);
            servo11.setPosition(1);
        }

        if (gamepad2.left_bumper) {
            servo3.setPosition(0.7);
            servo9.setPosition(0.7);
        }
    }

    private void updateServoSequence() {
        switch (currentSequence) {
            case RUNNING_SAMPLE_PICKUP:
                switch (sequenceStage) {
                    case 0:
                        servo7.setPosition(0.45);
                        sequenceTimer.reset();
                        sequenceStage++;
                        break;
                    case 1:
                        if (sequenceTimer.milliseconds() > 500) {
                            servo8.setPosition(0);
                            sequenceTimer.reset();
                            sequenceStage++;
                        }
                        break;
                    case 2:
                        if (sequenceTimer.milliseconds() > 100) {
                            servo6.setPosition(0.12);
                            servo5.setPosition(0.12);
                            servo0.setPosition(0);
                            currentSequence = ServoSequence.NONE;
                        }
                        break;
                }
                break;

            case OUTAKE_RESET:
                if (sequenceStage == 0) {
                    servo11.setPosition(0);
                    servo4.setPosition(0.3);
                    sequenceTimer.reset();
                    sequenceStage++;
                } else if (sequenceStage == 1 && sequenceTimer.milliseconds() > 500) {
                    servo3.setPosition(0.9);
                    servo9.setPosition(0.9);
                    currentSequence = ServoSequence.NONE;
                }
                break;

            case SCORE_SEQUENCE_Y:
                switch (sequenceStage) {
                    case 0:
                        servo11.setPosition(0);
                        servo4.setPosition(0.3);
                        servo3.setPosition(0.9);
                        servo9.setPosition(0.9);
                        sequenceTimer.reset();
                        sequenceStage++;
                        break;
                    case 1:
                        if (sequenceTimer.milliseconds() > 500) {
                            servo4.setPosition(0.63);
                            sequenceTimer.reset();
                            sequenceStage++;
                        }
                        break;
                    case 2:
                        if (sequenceTimer.milliseconds() > 300) {
                            servo7.setPosition(1);
                            sequenceTimer.reset();
                            sequenceStage++;
                        }
                        break;
                    case 3:
                        if (sequenceTimer.milliseconds() > 100) {
                            servo3.setPosition(0.3);
                            servo9.setPosition(0.3);
                            currentSequence = ServoSequence.NONE;
                        }
                        break;
                }
                break;

            case RESET_ARMS_A:
                if (sequenceStage == 0) {
                    servo5.setPosition(0.95);
                    servo6.setPosition(0.95);
                    sequenceTimer.reset();
                    sequenceStage++;
                } else if (sequenceStage == 1 && sequenceTimer.milliseconds() > 100) {
                    servo7.setPosition(1);
                    currentSequence = ServoSequence.NONE;
                }
                break;

            case SCORE_SEQUENCE_START:
                if (sequenceStage == 0) {
                    servo4.setPosition(0.25);
                    servo3.setPosition(0.02);
                    servo9.setPosition(0.02);
                    servo11.setPosition(1);
                    sequenceTimer.reset();
                    sequenceStage++;
                } else if (sequenceStage == 1 && sequenceTimer.milliseconds() > 50) {
                    servo4.setPosition(0.45);
                    currentSequence = ServoSequence.NONE;
                }
                break;

            case DROP_SEQUENCE_B:
                switch (sequenceStage) {
                    case 0:
                        servo4.setPosition(0.63);
                        sequenceTimer.reset();
                        sequenceStage++;
                        break;
                    case 1:
                        if (sequenceTimer.milliseconds() > 500) {
                            servo3.setPosition(0.2);
                            servo9.setPosition(0.2);
                            sequenceTimer.reset();
                            sequenceStage++;
                        }
                        break;
                    case 2:
                        if (sequenceTimer.milliseconds() > 500) {
                            servo11.setPosition(0);
                            currentSequence = ServoSequence.NONE;
                        }
                        break;
                }
                break;

            case INTAKE_SCORE_UP:
                switch (sequenceStage) {
                    case 0:
                        servo11.setPosition(0);
                        servo4.setPosition(0.3);
                        servo3.setPosition(0.9);
                        servo9.setPosition(0.9);
                        sequenceTimer.reset();
                        sequenceStage++;
                        break;
                    case 1:
                        if (sequenceTimer.milliseconds() > 500) {
                            servo4.setPosition(0.63);
                            sequenceTimer.reset();
                            sequenceStage++;
                        }
                        break;
                    case 2:
                        if (sequenceTimer.milliseconds() > 300) {
                            servo7.setPosition(1);
                            sequenceTimer.reset();
                            sequenceStage++;
                        }
                        break;
                    case 3:
                        if (sequenceTimer.milliseconds() > 100) {
                            servo3.setPosition(0.02);
                            servo9.setPosition(0.02);
                            sequenceTimer.reset();
                            sequenceStage++;
                        }
                        break;
                    case 4:
                        if (sequenceTimer.milliseconds() > 100) {
                            servo11.setPosition(1);
                            currentSequence = ServoSequence.NONE;
                        }
                        break;
                }
                break;

            case NONE:
            default:
                break;
        }
    }

    private void turn_intake() {
        if (gamepad1.dpad_right) {
            servo8.setPosition(0);
        } else if (gamepad1.dpad_left) {
            servo8.setPosition(0.3);
        }
    }

    private void horizontal_lift() {
        if (gamepad1.left_bumper) {
            servo0.setPosition(servo0.getPosition() + 0.1);
        } else if (gamepad1.right_bumper) {
            servo0.setPosition(servo0.getPosition() - 0.1);
        } else if (gamepad1.back) {
            servo0.setPosition(0);
        }
    }

    private void vertical_lift() {
        motor6.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (gamepad1.b) {
            if (motor6.getCurrentPosition() < 2300) {
                motor8.setPower(0.9);
                motor6.setPower(0.9);
            }
        } else if (gamepad1.x) {
            if (motor6.getCurrentPosition() > 100) {
                motor8.setPower(-0.7);
                motor6.setPower(-0.7);
            }
        } else {
            motor8.setPower(0);
            motor6.setPower(0);
        }
    }

    private void movement() {
        float axial = -gamepad2.left_stick_y;
        float lateral = gamepad2.left_stick_x;
        float yaw = gamepad2.right_stick_x;

        float leftFrontPower = axial + lateral + yaw;
        float rightFrontPower = (axial - lateral) - yaw;
        float leftBackPower = (axial - lateral) + yaw;
        float rightBackPower = (axial + lateral) - yaw;

        double max = JavaUtil.maxOfList(JavaUtil.createListWith(
                Math.abs(leftFrontPower), Math.abs(rightFrontPower),
                Math.abs(leftBackPower), Math.abs(rightBackPower)));

        if (max > 1) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        motor0.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor4.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor3.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor7.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (gamepad2.right_bumper || gamepad2.dpad_left) {
            ((DcMotorEx) motor0).setVelocity(leftBackPower * 3000);
            ((DcMotorEx) motor4).setVelocity(rightBackPower * 3000);
            ((DcMotorEx) motor3).setVelocity(leftFrontPower * 3000);
            ((DcMotorEx) motor7).setVelocity(rightFrontPower * 3000);
        } else {
            ((DcMotorEx) motor0).setVelocity(leftBackPower * 1000);
            ((DcMotorEx) motor4).setVelocity(rightBackPower * 1000);
            ((DcMotorEx) motor3).setVelocity(leftFrontPower * 1000);
            ((DcMotorEx) motor7).setVelocity(rightFrontPower * 1000);
        }

        telemetry.addData("Front left/Right", ((DcMotorEx) motor0).getVelocity() + ", " + ((DcMotorEx) motor1).getVelocity());
        telemetry.addData("Back  left/Right", ((DcMotorEx) motor4).getVelocity() + ", " + ((DcMotorEx) motor5).getVelocity());
    }

    private void telementry() {
        telemetry.addData("turn intake", servo8.getPosition());
        telemetry.addData("intake", servo7.getPosition());
        telemetry.addData("intake arm", servo6.getPosition());
        telemetry.addData("outake", servo4.getPosition());
        telemetry.addData("outake arm", servo3.getPosition());
        telemetry.addData("turn outake", servo11.getPosition());
        telemetry.addData("horizontal lift", servo0.getPosition());
        telemetry.addData("vertical lift", motor6.getCurrentPosition());
        telemetry.addData("sequence", currentSequence);
        telemetry.addData("stage", sequenceStage);
    }
}

