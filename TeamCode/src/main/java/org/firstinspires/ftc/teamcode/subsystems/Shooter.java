package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Shooter_SubSystem {
    DcMotor Trans;
    DcMotorEx shooter;


    public Shooter_SubSystem(HardwareMap hardwareMap) {
        shooter = (DcMotorEx) hardwareMap.get(DcMotor.class, "Shooter");
        Trans = (DcMotor) hardwareMap.get(DcMotor.class, "trans");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

    }

    public void spinUP() {
        shooter.setVelocity(TARGET_VELOCITY);
    }

    public void idle() {

    }

    public void feed() {
        Trans.setPower(TRANSFER_POWER);
    }

    public void stop(){
        Trans.setPower(0);
    }

    private static final boolean WAIT_FOR_READY = true;     // placeholder: test on the robot

    public void shoot() {
        spinUP();                         
        if (!WAIT_FOR_READY || isReady()) {                     
            feed();                   
        } else {
            Trans.setPower(0);
        }
    }

    public static final double TARGET_VELOCITY = 800;

    private static final double TRANSFER_POWER = 0.2;
    private static final double READY_GAP = 50;

    public static final double IDLE_VELOCITY = 500;
    public boolean isReady() {
        double actual = shooter.getVelocity();
        double gap = Math.abs(TARGET_VELOCITY - actual);
        return gap < READY_GAP;
    }

    public void TARGET_VELOCITY() {
        
    }

    public void IDLE_VELOCITY() {
    }
}
