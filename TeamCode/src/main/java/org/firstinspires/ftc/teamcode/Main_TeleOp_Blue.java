package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp BLUE")
public class Main_TeleOp_Blue extends Main_TeleOp {

    @Override
    public void init() {
        pipeline = 1;
        allianceAngleOffset = 180;
        resetPose = new Pose(132, 132, Math.toRadians(180));
        super.init();
    }

    @Override
    public Pose getHivePose() {
        if(follower.pose().y() > 70) {
            return new Pose(84, 81);
        } else {
            return new Pose(84, 55);
        }
    }
}
