package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDCoefficients;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.controller.PIDFController;
//import org.firstinspires.ftc.teamcode.subsystems.TurretServo;

@TeleOp(name = "LimelightTest")
public class Limelighttest extends OpMode {

    Limelight3A limelight;

    DcMotorEx shooter;
    DcMotorEx shooter2;


    DcMotor trans;
   // ElapsedTime timer;

    DcMotor intake;

    Servo paraverities;
    boolean shooterOn = false;
    double shooterkv = 0.00053;
    private static final double AIM_GAIN = 0.02;
    private static final double MAX_AIM_POWER = 0.3;
    private static final double READY_MARGIN = 120;
    private static final double TRANS_SLOW = 0.3;
    //TurretServo turret;

    double target =0;

    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
        shooter = hardwareMap.get(DcMotorEx.class, "shootermega");
        shooter2 = hardwareMap.get(DcMotorEx.class, "Shooter2");
        trans = hardwareMap.get(DcMotor.class, "trans");
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        paraverities = hardwareMap.get(Servo.class, "PV");
        //turret = new TurretServo(hardwareMap);

    }

    @Override
    public void loop() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            telemetry.addData("Limelight", "target found");
            telemetry.addData("tx", result.getTx());
            telemetry.addData("ty", result.getTy());
            telemetry.addData("ta", result.getTa());

            double power = AIM_GAIN * result.getTx();
            power = Math.max(-MAX_AIM_POWER, Math.min(MAX_AIM_POWER, power));
            telemetry.addData("Would turn", power);
        } else {
            telemetry.addData("Limelight", "no target");
        }

        if (gamepad2.dpad_up){
            target += 5;
        } else if (gamepad2.dpad_down) {
            target -= 5;
        }
        double power;
        double error = target - shooter.getVelocity();
        boolean wheelReady = error < READY_MARGIN;

        if (gamepad2.b) {
            intake.setPower(1);
            if (wheelReady) {
                trans.setPower(0.8);
            } else {
                trans.setPower(TRANS_SLOW);
            }
        } else {
            intake.setPower(0);
            trans.setPower(0);
        }


        telemetry.addData("target", target);
        telemetry.addData("error", error);
        telemetry.addData("power", shooter.getPower());
        telemetry.addData("moterV", shooter.getVelocity());
        power = target * shooterkv;

        if(error<-50) {
            power = 0;
        } else if (error>50) {
            power = 1;
        }

        if (gamepad2.y) {
            shooter.setPower(power);
        }else if (gamepad2.a) {
            shooter.setPower(0);
        }
        if (gamepad2.y) shooterOn = true;
        if (gamepad2.a) shooterOn = false;

        if (shooterOn) {
            shooter.setPower(power);
            shooter2.setPower(shooter.getPower());

        } else {
            shooter.setPower(0);
        }


        if(gamepad2.x){
            trans.setPower(-1);
            intake.setPower(-1);
        }

        if (gamepad2.dpad_left) {
            paraverities.setPosition(0.6);
        }



        if (gamepad2.dpad_right) {
            paraverities.setPosition(1);
        }
        boolean stickMoved = Math.abs(gamepad2.right_stick_x) > 0.1;
        telemetry.addData("moterV2", shooter2.getVelocity());


        /*if (stickMoved) {
            turret.nudge(-gamepad2.right_stick_x * 2);        // stick: up to 2 degrees per loop
        } else if (result != null && result.isValid()) {
            turret.nudge(-AIM_GAIN * result.getTx());         // camera: move toward the tag
            timer.reset();
        } else if (timer.seconds() < 0.5) {
            // just a blink: do nothing, the servo holds its place
        */}

    }
