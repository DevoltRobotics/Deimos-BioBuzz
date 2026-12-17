package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;


@TeleOp(name = "Mecanum TeleOp")
public class Chasis extends LinearOpMode {
    public DcMotor Motortopright;
    public DcMotor Motortopleft;
    public DcMotor Motorbottomright;
    public DcMotor Motorbottomleft;

    @Override
    public void runOpMode() {

        Motortopright = hardwareMap.get(DcMotor.class, "Motortopright");
        Motortopleft = hardwareMap.get(DcMotor.class, "Motortopleft");
        Motorbottomright = hardwareMap.get(DcMotor.class, "Motorbottomright");
        Motorbottomleft = hardwareMap.get(DcMotor.class, "Motorbottomleft");


        Motortopleft.setDirection(DcMotor.Direction.REVERSE);
        Motorbottomleft.setDirection(DcMotor.Direction.REVERSE);
        Motortopright.setDirection(DcMotor.Direction.FORWARD);
        Motorbottomright.setDirection(DcMotor.Direction.FORWARD);


        Motortopright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Motortopleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Motorbottomright.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Motorbottomleft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        waitForStart();

        while (opModeIsActive()) {

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;


            double rx = gamepad1.right_stick_x;

            driveMecanum(y, x, rx);


            telemetry.addData("y (forward)", y);
            telemetry.addData("x (strafe)", x);
            telemetry.addData("rx (turn)", rx);
            telemetry.update();
        }
    }

    /**
     * Standard mecanum drive math. Called every loop with the joystick
     * values and it moves the whole robot accordingly.
     *
     * @param y  forward/backward, -1 (back) to 1 (forward)
     * @param x  strafe left/right, -1 (left) to 1 (right)
     * @param rx rotate left/right, -1 (counter-clockwise) to 1 (clockwise)
     */
    private void driveMecanum(double y, double x, double rx) {

        double frontLeftPower = y + x + rx;
        double backLeftPower = y - x + rx;
        double frontRightPower = y - x - rx;
        double backRightPower = y + x - rx;


        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

        Motortopleft.setPower(frontLeftPower / denominator);
        Motorbottomleft.setPower(backLeftPower / denominator);
        Motortopright.setPower(frontRightPower / denominator);
        Motorbottomright.setPower(backRightPower / denominator);
    }
}
