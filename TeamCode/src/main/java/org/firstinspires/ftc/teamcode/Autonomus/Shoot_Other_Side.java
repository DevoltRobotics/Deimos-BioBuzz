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
import org.firstinspires.ftc.teamcode.subsystems.Intake_Passive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Autonomous(name = "Shoot Flor", group = "Autonomous")
public class Shoot_Other_Side extends LinearOpMode {

    private Follower follower;    private final PoseFactory poseFactory = PoseFactory.degrees();

    Shooter shooter;
    Intake_Passive intake;
    DcMotor trans;
    Servo rampa;

    double SHOOT_SPEED = 2700;      // TUNE: flywheel target at the shooting spots
    double SHOOT_TIME = 1.5;        // TUNE: seconds of feeding per round
    double RAMP_UP = 1;             // Diego's values
    double RAMP_DOWN = 0.2;

    private final Pose start = poseFactory.of(57.7889, 133.7579, 90);
    private final Pose path1 = poseFactory.of(57.9678, 123.6549, 90);
    private final Pose point2Start = poseFactory.of(57.9678, 123.6549, 90);
    private final Pose point2 = poseFactory.of(46.6379, 123.8193, 90);
    private final Pose point3Start = poseFactory.of(46.6379, 123.8193, 90);
    private final Pose point3 = poseFactory.of(46.9726, 132.1483, 90);
    private final Pose point4 = poseFactory.of(46.6542, 124.0806, 87.7401);
    private final Pose point5Start = poseFactory.of(46.6542, 124.0806, 90);
    private final Pose point5 = poseFactory.of(46.9622, 132.4916, 90);
    private final Pose point6Start = poseFactory.of(46.9622, 132.4916, 90);
    private final Pose point6 = poseFactory.of(58.128, 123.8016, 90);
    private final Pose point7Start = poseFactory.of(58.128, 123.8016, 90);
    private final Pose point7 = poseFactory.of(8.3487, 120.6031, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7())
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
            if (t.seconds() > 0.2) {       // the gate has had time to open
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
        shooter.closeParaverity();     // make sure the gate is closed before feeding toward it
        intake.run();
        trans.setPower(1);
    }

    void intakeOff() {
        intake.stop();
        trans.setPower(0);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        shooter = new Shooter(hardwareMap);
        intake = new Intake_Passive(hardwareMap);
        trans = hardwareMap.get(DcMotor.class, "trans");
        trans.setDirection(DcMotorSimple.Direction.REVERSE);
        rampa = hardwareMap.get(Servo.class, "rampa");

        waitForStart();
        shooter.setTargetVelocity(SHOOT_SPEED);

        drive(path1());
        shoot(SHOOT_TIME);
        drive(path2());
        lowerRamp();
        intakeOn();
        drive(path2());
        drive(path3());
        drive(path4());
        drive(path5());
        intakeOff();
        raiseRamp();
        drive(path6());
        shoot(SHOOT_TIME);
        drive(path7());




        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }
}
