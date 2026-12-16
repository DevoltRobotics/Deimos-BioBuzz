package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;

public class Turret extends SubsystemBase {

    private DcMotor turret;
    private static final double turretgearratio = 33.0 / 100;
    private static final double TICKS_PER_DEGREE = (537/turretgearratio)/ 360;
    private static final double MIN_ANGLE = -180;      // NEW: was -90
    private static final double MAX_ANGLE = 35;       // NEW: was 90
    private static final double STOP_MARGIN = 15;       // NEW

    // measured 2026-11-03: a positive power makes the angle go UP
    private static final double POWER_SIGN = 1;

    public void resetZero() {
        // the STOP_AND_RESET_ENCODER line from the constructor
        // the RUN_WITHOUT_ENCODER line from the constructor
    }

    public static PIDFCoefficients coefficients = new PIDFCoefficients(0.008, 0, 0, 0);
    private static final PIDFController controller = new PIDFController(coefficients);

    public Turret(HardwareMap hardwareMap) {
        turret = hardwareMap.get(DcMotor.class, "Turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // NEW
    }

    public void turnToDegrees(double degrees) {
        double safe = Math.max(MIN_ANGLE, Math.min(MAX_ANGLE, degrees));

        controller.setSetPoint(safe);
        double out = controller.calculate(getPosition());
        out = Math.max(-0.3, Math.min(0.3, out));
        manual(out * POWER_SIGN);
    }

    public void manual(double power) {        int position = getPosition();
        double angleDirection = power * POWER_SIGN;

        if (position >= MAX_ANGLE - STOP_MARGIN && angleDirection > 0) {   // NEW
            power = 0;
        }
        if (position <= MIN_ANGLE + STOP_MARGIN && angleDirection < 0) {   // NEW
            power = 0;
        }

        turret.setPower(power);
    }

    private int degreesToTicks(double degrees) {
        return (int) Math.round(degrees * TICKS_PER_DEGREE);
    }

    private int ticksToDegrees(double ticks) {
        return (int) Math.round(ticks / TICKS_PER_DEGREE);
    }

    public int getPosition() {
        return ticksToDegrees(turret.getCurrentPosition());
    }

    public int getTicks() {
        return turret.getCurrentPosition();
    }
}