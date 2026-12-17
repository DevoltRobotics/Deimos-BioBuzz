package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake_Passive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@Configurable
@TeleOp (name = "TeleOp RED")
public class Main_TeleOp extends OpMode {

    Drivetrain DriveTrain;
    Intake_Passive intake;
    Shooter shooter;

    Follower follower;

    DcMotor Trans;
    boolean robotCentric = false;

    ElapsedTime intakeRollbackTimer;
    ElapsedTime gateTimer;
    boolean gateLatch = false;

    private static final double AIM_TURN_GAIN = 0.5;
    public static double GATE_WAIT = 0.5;   // seconds the gate gets to open before feeding

    public static double CONSTANT_SHOOTER_SPEED = 3100;

    // TEST: how hard it turns

    double allianceAngleOffset = 0;
    Pose resetPose = new Pose(7,7,Math.toRadians(0));

    public static double Rupos =  0.85;
    public static double Rdownpos = 0.35;

    PIDFController PIDcontroller_s;

    PIDFCoefficients PIDFCoems = new PIDFCoefficients(0.0001, 0, 0, 0);

    Servo rampa;
    protected int pipeline = 0;

    FieldManager field = PanelsField.INSTANCE.getField();
    Style robotStyle = new Style("", "#3F51B5", 0.75);

    @Override
    public void init() {
        DriveTrain = new Drivetrain(hardwareMap);
        intake = new Intake_Passive(hardwareMap);
        shooter = new Shooter(hardwareMap);

        Trans = hardwareMap.get(DcMotor.class, "trans");
        rampa = hardwareMap.get(Servo.class, "rampa");


        follower = Constants.create(hardwareMap);

        PIDcontroller_s = new PIDFController(PIDFCoems);

        rampa.setPosition(Rupos);

        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());

        intakeRollbackTimer = new ElapsedTime();
        gateTimer = new ElapsedTime();
    }

    @Override
    public void loop() {
        double x = follower.pose().x();
        double y = follower.pose().y();
        double h = follower.pose().heading();

        field.setStyle(robotStyle);
        field.moveCursor(x, y);
        field.circle(9);
        field.line(x + 9 * Math.cos(h), y + 9 * Math.sin(h));
        field.update();

        telemetry.addData("x", x);
        telemetry.addData("y", y);
        telemetry.addData("heading (deg)", h);

        double turbo;

        if (gamepad1.right_trigger > 0.5) {
            turbo = 0.5;
        } else {
            turbo = 1;
        }

        Pose hivePose = getHivePose();

        double targetAngle = Math.atan2(hivePose.y() - y, hivePose.x() - x);              // direction to the hive
        double angleError = AngleUnit.normalizeRadians(targetAngle - h - Math.toRadians(180));


        if (gamepad1.left_bumper) robotCentric = true;          // emergency: drive from the robot's view
        if (gamepad1.right_bumper) {                             // position reset: back to field view
            follower.setPose(resetPose);
            robotCentric = false;
        }
        double driveHeading = robotCentric ? 0 : AngleUnit.normalizeRadians(h - Math.toRadians(allianceAngleOffset));
        telemetry.addData("Robot centric", robotCentric);

        if (gamepad1.left_trigger > 0.3) {
            double turnPower = AIM_TURN_GAIN * angleError;
            turnPower = Math.max(-0.5, Math.min(0.5, turnPower));           // never spin too fast
            if (Math.abs(angleError) < Math.toRadians(3)) turnPower = 0;    // close enough: stop

            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y * turbo,
                    -gamepad1.left_stick_x * turbo,
                    turnPower,
                    driveHeading
            );

            follower.manual(powers);
        } else {
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y * turbo,
                    -gamepad1.left_stick_x * turbo,
                    -gamepad1.right_stick_x * turbo,
                    driveHeading
            );

            follower.manual(powers);

            if (gamepad1.right_bumper){
                follower.setPose(resetPose);
            }

            telemetry.addData("heading", follower.pose().heading());
        }

        telemetry.addData("Aim error (deg)", Math.toDegrees(angleError));

        double hiveDx = hivePose.x() - follower.pose().x();
        double hiveDy = hivePose.y() - follower.pose().y();
        double hiveDist = Math.hypot(hiveDx, hiveDy);

        if(gamepad2.a) {
            boolean shooterAtTarget = gamepad2.a ? shooter.setTargetDistance(hiveDist) : shooter.setTargetVelocity(CONSTANT_SHOOTER_SPEED);

            if(shooterAtTarget || gateLatch)  {
                shooter.openParaverity();
                if (gateTimer.seconds() > GATE_WAIT) {      // the gate has had time to open
                    intake.run();
                    Trans.setPower(1);
                }

                gateLatch = true;
            } else {
                gateTimer.reset();                           // not ready: stopwatch back to zero
                shooter.closeParaverity();
                Trans.setPower(0);
            }
        } else {
            gateTimer.reset();
            intakeRollbackTimer.reset();

            shooter.setTargetVelocity(0);

            if (gamepad2.b) {
                intake.run();
                Trans.setPower(1);
            } else if (gamepad2.x) {
                intake.reverse();
                Trans.setPower(-1);
            } else {
                intake.stop();
                Trans.setPower(0);
            }

            if(gamepad2.dpad_left) {
                shooter.openParaverity();
            } else if(gamepad2.dpad_right || gateLatch) {
                shooter.closeParaverity();
            }

            gateLatch = false;
        }

        telemetry.addData("Flywheel speed", shooter.getCurrentVelocity());


        telemetry.addData("intake power", intake.intake.getPower());

        telemetry.addData("Hive distance", hiveDist);

        boolean stickMoved = Math.abs(gamepad2.right_stick_x) > 0.1;

        telemetry.addData("Stick moved", stickMoved);

        if (gamepad2.dpad_down) {
            rampa.setPosition(Rdownpos);
        } else if (gamepad2.dpad_up) {
            rampa.setPosition(Rupos);
        }

        shooter.update();
        follower.update();
        PanelsTelemetry.INSTANCE.getTelemetry().update();
    }

    public Pose getHivePose() {
        if(follower.pose().y() < 70) {
            return new Pose(57.5, 56);
        } else {
            return new Pose(57.5, 82);
        }
    }
}

