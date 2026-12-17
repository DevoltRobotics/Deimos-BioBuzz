package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.util.InterpLUT;

@Configurable
public class Shooter {

    Servo paraverity;
    DcMotorEx shooter;
    DcMotorEx shooter2;

    public static double kV = 0.000195;
    public static PIDFCoefficients coefficients = new PIDFCoefficients(0.0005, 0.018, 0, 0);

    PIDFController controller = new PIDFController(coefficients);

    private double targetVelocity;

    static InterpLUT lut = new InterpLUT();

    static {
        // tunear lut
        lut.add(0, 3050);
        lut.add(32, 3050);
        lut.add(37, 3100);
        lut.add(44.9, 3300);

        lut.add(99, 3300);

        lut.createLUT();
    }

    public Shooter(HardwareMap hardwareMap) {
        shooter = (DcMotorEx) hardwareMap.get(DcMotor.class, "Shooter");
        shooter2 = (DcMotorEx) hardwareMap.get(DcMotor.class, "Shooter2");
        shooter2.setDirection(DcMotorSimple.Direction.REVERSE);

        paraverity = hardwareMap.get(Servo.class, "PV");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void update() {
        if(targetVelocity == 0) {
            shooter.setPower(0);
        } else {
            controller.setCoefficients(coefficients);
            shooter.setPower((kV * targetVelocity) + controller.calculate(getCurrentVelocity(), targetVelocity));
        }

        shooter2.setPower(shooter.getPower());

        PanelsTelemetry.INSTANCE.getTelemetry().addData("shooter target", targetVelocity);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("shooter current", getCurrentVelocity());
        PanelsTelemetry.INSTANCE.getTelemetry().addData("shooter power", shooter2.getPower());
    }

    public boolean setTargetVelocity(double targetVelocity) {
        this.targetVelocity = targetVelocity;
        controller.calculate(getCurrentVelocity(), targetVelocity);

        return Math.abs(controller.getPositionError()) < 150;
    }

    public boolean setTargetDistance(double distance) {
        return setTargetVelocity(lut.get(Math.abs(distance)));
    }

    public double getCurrentVelocity() {
        return (shooter2.getVelocity() / 24d) * 60;
    }

    public void openParaverity() {
        paraverity.setPosition(0.7);
    }

    public void closeParaverity() {
        paraverity.setPosition(1);
    }
}
