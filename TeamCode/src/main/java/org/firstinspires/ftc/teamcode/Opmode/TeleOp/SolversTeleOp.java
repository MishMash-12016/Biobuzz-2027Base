package org.firstinspires.ftc.teamcode.Opmode.TeleOp;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Subsystem.Intake;

public class SolversTeleOp extends CommandOpMode {
    GamepadEx gamepadEx1;
    Intake intake;

    @Override
    public void initialize() {
        gamepadEx1 = new GamepadEx(gamepad1);

        intake = new Intake();
        intake.init(hardwareMap);

        gamepadEx1.getGamepadButton(GamepadKeys.Button.Y).toggleWhenPressed(
                new InstantCommand(() -> intake.collect()),
                new InstantCommand(()-> intake.stop())
        );

    }
}
