package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake_Passive {

    private static final double IDLE_POWER = 0.2;
    private DcMotor intake;

    public Intake_Passive(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
    }

    public void run()  { intake.setPower(1); }
    public void idle() { intake.setPower(IDLE_POWER); }

    public void reverse() { intake.setPower(-1); }
    public void stop() { intake.setPower(0); }
}
