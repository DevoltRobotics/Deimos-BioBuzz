package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class TurretServo {

    private final Servo left;
    private final Servo right;

    // TEST ON ROBOT: the three numbers we can't know yet
    private static final double CENTER = 0.5;            // dial position where the turret points straight ahead
    private static final double DEGREES_PER_DIAL = 300;  // degrees the turret turns when the dial goes 0.0 -> 1.0
    private static final double MIN_ANGLE = -180;         // limits, in degrees
    private static final double MAX_ANGLE = 90;

    private double angle = 0;   // where the turret is now, in degrees

    public TurretServo(HardwareMap hardwareMap) {
        left = hardwareMap.get(Servo.class, "turretL");
        right = hardwareMap.get(Servo.class, "turretR");
    }

    public void turnToDegrees(double degrees) {
        angle = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, degrees));   // never pass the limits
        double dial = CENTER + angle / DEGREES_PER_DIAL;             // degrees -> dial position
        left.setPosition(dial);
        right.setPosition(dial);
    }

    public void nudge(double degrees) {      // "a little more this way"
        turnToDegrees(angle + degrees);
    }

    public double getPosition() {
        return angle;
    }
}
