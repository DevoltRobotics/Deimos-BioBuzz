package org.firstinspires.ftc.teamcode.Autonomus;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.Intake_Passive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous(name = "reddd", group = "Autonomous")
public class Auto_Red_Near_Corner extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.2035, 133.579, 90);
    private final Pose point1 = poseFactory.of(59.63, 123.3666, 90);
    private final Pose point2Start = poseFactory.of(59.63, 123.3666, 90);
    private final Pose point2 = poseFactory.of(116.7298, 121.447, 90);
    private final Pose point3Start = poseFactory.of(116.7298, 121.447, 90);
    private final Pose point3 = poseFactory.of(116.7035, 45.7378, 90);
    private final Pose point4Start = poseFactory.of(116.7035, 45.7378, 90);
    private final Pose point4 = poseFactory.of(131.4941, 45.5318, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        Shooter shooter = new Shooter(hardwareMap);
        Intake_Passive intake = new Intake_Passive(hardwareMap);
        DcMotor trans = hardwareMap.get(DcMotor.class, "trans");
        trans.setDirection(DcMotorSimple.Direction.REVERSE);       // same as in your TeleOp
        double SHOOT_SPEED = 2800;

        waitForStart();

        // A. drive path 1
        follower.follow(path1());
        do {
            follower.update();
        } while (opModeIsActive() && follower.isBusy());

        // B. shoot: 5 seconds at most
        ElapsedTime shootTimer = new ElapsedTime();
        ElapsedTime gateTimer = new ElapsedTime();
        boolean latch = false;
        while (opModeIsActive() && shootTimer.seconds() < 5) {
            shooter.setTargetVelocity(SHOOT_SPEED);
            boolean ready = Math.abs(SHOOT_SPEED - shooter.getCurrentVelocity()) < 150;
            if (ready || latch) {
                latch = true;
                shooter.openParaverity();
                if (gateTimer.seconds() > 0.8) {                    // the gate has had time to open
                    intake.run();
                    trans.setPower(1);
                }
            } else {
                gateTimer.reset();
            }
            shooter.update();
            follower.update();
        }

        // C. everything off, then the other paths
        shooter.setTargetVelocity(0);
        shooter.update();
        shooter.closeParaverity();
        intake.stop();
        trans.setPower(0);

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }
}
