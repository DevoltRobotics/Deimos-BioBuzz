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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake_Passive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous(name = "Red Shoot", group = "Autonomous")
public class Red_Shoot extends LinearOpMode {

    private Follower follower;

    Shooter shooter;
    Intake_Passive intake;
    DcMotor trans;
    Servo rampa;

    double SHOOT_SPEED = 3300;      // TUNE: flywheel target at the shooting spots
    double SHOOT_TIME = 2.5;        // TUNE: seconds of feeding per round
    double RAMP_UP = 0.85;             // Diego's values
    double RAMP_DOWN = 0.35;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(26.1258, 23.6568, 270);
    private final Pose point2Start = poseFactory.of(26.1258, 23.6568, 270);
    private final Pose point2 = poseFactory.of(8.0471, 92.5934, 270);


    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2())
        );
    }

    void drive(Path path) {
        follower.follow(path);
        do {
            follower.update();
            shooter.update();
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading (deg)", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        } while (opModeIsActive() && follower.isBusy());
    }

    // open the gate, wait a moment, then feed for `seconds`
    void shoot(double seconds) {
        ElapsedTime t = new ElapsedTime();
        shooter.openParaverity();
        while (opModeIsActive() && t.seconds() < seconds) {
            if (t.seconds() > 0.07) {       // the gate has had time to open
                intake.run();
                trans.setPower(1);
            }
            shooter.update();
            follower.update();
        }
        trans.setPower(0);
        intake.stop();
        shooter.closeParaverity();
    }

    // wait without freezing the wheel control
    void pause(double seconds) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < seconds) {
            shooter.update();
            follower.update();
        }
    }

    void raiseRamp() {
        rampa.setPosition(RAMP_UP);
    }

    void lowerRamp() {
        rampa.setPosition(RAMP_DOWN);
    }

    void intakeOn() {
        shooter.closeParaverity();
        intake.run();
        trans.setPower(1);
    }

    void intakeOff() {
        intake.stop();
        trans.setPower(0);
    }

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        shooter = new Shooter(hardwareMap);
        intake = new Intake_Passive(hardwareMap);
        trans = hardwareMap.get(DcMotor.class, "trans");
        trans.setDirection(DcMotorSimple.Direction.REVERSE);
        rampa = hardwareMap.get(Servo.class, "rampa");

        waitForStart();
        shooter.closeParaverity();                  // gate closed from the first moment
        shooter.setTargetVelocity(SHOOT_SPEED);     // wheel on

        pause(1.0);                // let the wheel get to speed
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