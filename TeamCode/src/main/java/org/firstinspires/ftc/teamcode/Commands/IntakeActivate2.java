package org.firstinspires.ftc.teamcode.Commands;

import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.Subsystem.Intake;

public class IntakeActivate2 extends InstantCommand {
    public IntakeActivate2(Intake intake) {
        super(() -> intake.collect());
    }
}
