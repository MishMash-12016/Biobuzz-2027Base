package org.firstinspires.ftc.teamcode.Opmode.TeleOp.test;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Subsystem.FlowerIntake;
import org.firstinspires.ftc.teamcode.Subsystem.Stopper;
@Disabled

@TeleOp(name = "Servo Calibration Test", group = "Test")
public class ServoTestTeleOp extends LinearOpMode {
    private static final double JOG_UNITS_PER_SECOND = 0.25;

    @Override
    public void runOpMode() {
        FlowerIntake stopper = new FlowerIntake();
        stopper.init(hardwareMap);

        telemetry.addLine("Stopper (stopper) | Gamepad 1");
        telemetry.addLine("A: test DOWN | B: test UP");
        telemetry.update();
        waitForStart();

        double position = 0.50;
        boolean hasCommand = false;
        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = Math.min(loopTimer.seconds(), 0.1);
            loopTimer.reset();
            double step = 0;
            if (gamepad1.yWasPressed()) step += 0.10;
            if (gamepad1.xWasPressed()) step -= 0.10;
            if (gamepad1.dpadUpWasPressed()) step += 0.01;
            if (gamepad1.dpadDownWasPressed()) step -= 0.01;

            boolean forward = gamepad1.right_trigger > 0.1;
            boolean backward = gamepad1.left_trigger > 0.1;
            if (forward != backward) {
                step += (forward ? 1 : -1) * JOG_UNITS_PER_SECOND * dt;
            }

            if (gamepad1.aWasPressed()) {
                position = Stopper.down;
                stopper.down();
                hasCommand = true;
            } else if (gamepad1.bWasPressed()) {
                position = Stopper.up;
                stopper.up();
                hasCommand = true;
            } else if (step != 0) {
                position = Range.clip(position + step, 0.0, 1.0);
                stopper.setPosition(position);
                hasCommand = true;
            }

            if (gamepad1.rightBumperWasPressed() && hasCommand) Stopper.up = position;
            if (gamepad1.leftBumperWasPressed() && hasCommand) Stopper.down = position;

            if (hasCommand) telemetry.addData("Commanded position", "%.3f", position);
            else telemetry.addLine("Ready | Manual adjustment starts at 0.50");
            telemetry.addData("DOWN / UP", "%.3f / %.3f", Stopper.down, Stopper.up);
            telemetry.addLine("A: test DOWN | B: test UP");
            telemetry.addLine("Y/X: +/-0.10 | D-pad up/down: +/-0.01");
            telemetry.addLine("Hold R2/L2 to move | R1: save UP | L1: save DOWN");
            telemetry.update();
            idle();
        }
    }
}
