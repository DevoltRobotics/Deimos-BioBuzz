package org.firstinspires.ftc.teamcode.Autonomus;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake_Passive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

// Simple auto: shoot from the wall, then drive two paths and park.
// Built from Diego's export of 2026-12-17. NOT TESTED ON THE ROBOT.
@Autonomous(name = "Blue Simple", group = "Autonomous")
public class Blue_shoot6767 extends LinearOpMode {

    private Follower follower;
    Shooter shooter;
    Intake_Passive intake;
    DcMotor trans;

    double SHOOT_SPEED = 3150;      // TUNE: from the wall, per the mentor's table
    double SHOOT_TIME = 3.0;        // TUNE: seconds of feeding
    double SPIN_UP_TIME = 1.5;      // TUNE: wait for the wheel before feeding

    // Which way the robot FACES on the start spot. Must match the real robot.


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(89.0942, 133.4001, 90);
    private final Pose path1 = poseFactory.of(115.9273, 119.0038, 90);
    private final Pose point2Start = poseFactory.of(115.9273, 119.0038, 90);
    private final Pose point2 = poseFactory.of(131.3006, 48.766, 90);

    void drive(Path path) {
        follower.follow(path);
        do {
            follower.update();
            shooter.update();
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.update();
        } while (opModeIsActive() && follower.isBusy());
    }

    void pause(double seconds) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < seconds) {
            shooter.update();
            follower.update();
        }
    }

    void shoot(double seconds) {
        ElapsedTime t = new ElapsedTime();
        shooter.openParaverity();
        while (opModeIsActive() && t.seconds() < seconds) {
            if (t.seconds() > 0.06) {       // the gate has had time to open
                intake.run();
                trans.setPower(-1);
            }
            shooter.update();
            follower.update();
        }
        trans.setPower(0);
        intake.stop();
        shooter.closeParaverity();
    }

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        shooter = new Shooter(hardwareMap);
        intake = new Intake_Passive(hardwareMap);
        trans = hardwareMap.get(DcMotor.class, "trans");
        trans.setDirection(DcMotorSimple.Direction.REVERSE);   // same as in the TeleOp

        waitForStart();
        shooter.closeParaverity();                  // gate closed from the first moment
        shooter.setTargetVelocity(SHOOT_SPEED);     // wheel on

        pause(SPIN_UP_TIME);       // let the wheel get to speed
        shoot(SHOOT_TIME);         // shoot from the wall

        drive(path1());
        drive(path2());            // park

        shooter.setTargetVelocity(0);               // wheel off
        shooter.update();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }
}