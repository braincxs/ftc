package org.firstinspires.ftc.teamcode.robusta.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class BallKicker {

    // Config variables allow you to tune these live in FTC Dashboard
    public static double RESET_POS = 0.43;
    public static double KICK_POS = 0.66;

    private final Servo kickerServo;

    public BallKicker(HardwareMap hwMap) {
        // Make sure your servo is named exactly "ballKicker" in the Robot Controller configuration
        kickerServo = hwMap.get(Servo.class, "ballKicker");
    }

    /**
     * Initializes the kicker to the retracted/reset position.
     * Call this during your OpMode's initialization phase.
     */
    public void init() {
        reset();
    }

    /**
     * Moves the servo to the kicking position.
     */
    public void kick() {
        kickerServo.setPosition(KICK_POS);
    }

    /**
     * Retracts the servo back to the reset position.
     */
    public void reset() {
        kickerServo.setPosition(RESET_POS);
    }

    /**
     * Optional: Allows manual position setting if you need intermediate angles.
     */
    public void setPosition(double position) {
        kickerServo.setPosition(position);
    }
}