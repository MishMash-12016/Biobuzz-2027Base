package org.firstinspires.ftc.teamcode.Commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.Subsystem.Intake;

public class IntakeActivate extends CommandBase {

    Intake intake;

    public IntakeActivate(Intake intake){
        this.intake= intake;
    }

    @Override
    public void initialize() {
        intake.collect();
    }

    @Override
    public void execute() {

    }

    @Override
    public boolean isFinished() {
        return true;
    }

    @Override
    public void end(boolean interrupted) {

    }

}
