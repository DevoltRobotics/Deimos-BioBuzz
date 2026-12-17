package org.firstinspires.ftc.teamcode.commands.turret;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.TurretServo;

public class TurretToPosCmd extends CommandBase {

    TurretServo turretS;
    double targetAngle;

    public TurretToPosCmd(TurretServo turret, double targetAngle) {
        this.turretS = turret;
        this.targetAngle = targetAngle;
    }

    @Override
    public void initialize() {
    }

    @Override
    public void execute() {
        turretS.turnToDegrees(targetAngle);
    }

    @Override
    public void end(boolean isInterrupted) {
    }
}