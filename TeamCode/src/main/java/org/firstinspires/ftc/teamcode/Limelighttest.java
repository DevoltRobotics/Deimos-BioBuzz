package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

public class Limelight {


    @TeleOp(name = "LimelightTest")
    public class LimelightTest extends OpMode {

        Limelight3A limelight;

        @Override
        public void init() {
            Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0);
            limelight.start();
        }

        @Override
        public void loop() {
        }
    }


}
