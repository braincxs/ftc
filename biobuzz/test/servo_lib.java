
package org.firstinspires.ftc.teamcode.biobuzz.test;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Holds the hardware names and all servo functions for the servo test.
 * The OpMode only calls the methods in here.
 */
public class servo_lib {

    // ---- Hardware names (must match the Robot Configuration on the Driver Station) ----
    public static final String SERVO_LEFT_NAME = "sl";
    public static final String SERVO_RIGHT_NAME = "sr";

    // ---- Settings ----
    // Expanded PWM range to unlock the full 300 degree range of the servo
    public static final double PWM_MIN_US = 500;
    public static final double PWM_MAX_US = 2500;

    // Set to true if the two servos are mounted mirrored and one spins the wrong way
    public static final boolean REVERSE_LEFT = false;
    public static final boolean REVERSE_RIGHT = false;

    public static final double POS_ACTIVE = 1.0;
    public static final double POS_REST = 0.0;

    // ---- Hardware ----
    private ServoImplEx sl,sr;


    /** Call once from the OpMode's init(). */
    public void init(HardwareMap hardwareMap) {
        sl = hardwareMap.get(ServoImplEx.class, SERVO_LEFT_NAME);
        sr = hardwareMap.get(ServoImplEx.class, SERVO_RIGHT_NAME);

        sl.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        sr.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));

        sl.setDirection(REVERSE_LEFT ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        sr.setDirection(REVERSE_RIGHT ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    /** Move both servos to the same position (0.0 - 1.0). */
    public void setBoth(double position) {
        sl.setPosition(position);
        sr.setPosition(position);
    }

    public void setLeft(double position) {
        sl.setPosition(position);
    }

    public void setRight(double position) {
        sr.setPosition(position);
    }

    public void active() {
        setBoth(POS_ACTIVE);
    }

    public void rest() {
        setBoth(POS_REST);
    }

    public double getLeftPosition() {
        return sl.getPosition();
    }

    public double getRightPosition() {
        return sr.getPosition();
    }
}
 