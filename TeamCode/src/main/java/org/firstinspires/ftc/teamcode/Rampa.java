package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

    @TeleOp(name = "rampa")
    @Disabled
    public class Rampa extends OpMode {
        Servo servoPos;

        @Override
        public void init() {
            servoPos = hardwareMap.get(Servo.class, "PV");
        }

        @Override
        public void loop() {

            if (gamepad1.y) {
                servoPos.setPosition(0.4);
            }



            if (gamepad1.x) {
                servoPos.setPosition(0.1);
            }

        }
    }

